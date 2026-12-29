#include "planner_interface.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace scan_planner
{
    namespace {
    std::vector<Eigen::Vector3d> uniformReference(
        const std::vector<Eigen::Vector3d> &input, double spacing)
    {
        std::vector<Eigen::Vector3d> points;
        for (const auto &p : input) {
            if (!p.allFinite()) return {};
            if (points.empty() || (p - points.back()).norm() > 1e-6) points.push_back(p);
        }
        if (points.size() < 2) return {};
        std::vector<double> distances(points.size(), 0.0);
        for (size_t i = 1; i < points.size(); ++i)
            distances[i] = distances[i - 1] + (points[i] - points[i - 1]).norm();
        const int intervals = std::max(4, static_cast<int>(std::ceil(distances.back() / spacing)));
        std::vector<Eigen::Vector3d> result;
        size_t segment = 1;
        for (int i = 0; i <= intervals; ++i) {
            const double distance = distances.back() * i / intervals;
            while (segment + 1 < points.size() && distances[segment] < distance) ++segment;
            const double ratio = (distance - distances[segment - 1]) /
                (distances[segment] - distances[segment - 1]);
            result.push_back(points[segment - 1] + ratio * (points[segment] - points[segment - 1]));
        }
        result.front() = points.front();
        result.back() = points.back();
        return result;
    }
    }  // namespace


    PlannerInterface::PlannerInterface()
    {

    }

    PlannerInterface::~PlannerInterface()
    {

    }

    void PlannerInterface::initParam(double max_vel,double max_acc,double max_jerk)
    {
        pp_.max_vel_ = max_vel;
        pp_.max_acc_ = max_acc;
        pp_.max_jerk_ = max_jerk;
        pp_.feasibility_tolerance_ = 0.05;
        pp_.ctrl_pt_dist = 0.2;
        pp_.planning_horizen_ = 7.0;
    }

    void PlannerInterface::setGridMapPos(PathPoint& cur_pose)
    {
        cur_pose_  = cur_pose;
        current_position_[0] = cur_pose.x;
        current_position_[1] = cur_pose.y;
        current_position_[2] = cur_pose.z;
    }

    void PlannerInterface::setVelocity(const Eigen::Vector3d &velocity)
    {
        current_velocity_ = velocity;
    }


    void PlannerInterface::applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z, const double target_z)
    {
      if (points.empty())
        return;

      if (points.size() == 1)
      {
        points.front()(2) = start_z;
        return;
      }

      std::vector<double> accumulated_xy_length(points.size(), 0.0);
      for (size_t i = 1; i < points.size(); ++i)
      {
        accumulated_xy_length[i] = accumulated_xy_length[i - 1] +
                                   (points[i].head<2>() - points[i - 1].head<2>()).norm();
      }

      const double total_xy_length = accumulated_xy_length.back();
      for (size_t i = 0; i < points.size(); ++i)
      {
        const double ratio = total_xy_length > 1e-6
                                 ? accumulated_xy_length[i] / total_xy_length
                                 : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        points[i](2) = start_z + ratio * (target_z - start_z);
      }

      points.front()(2) = start_z;
      points.back()(2) = target_z;
    }

    void PlannerInterface::initEsdfMap(double x_size,double y_size,double z_size,double resolution, Eigen::Vector3d origin,double inflate_values, double cylinder_offset)
    {
        std::cout << "x_size =" << x_size << " y_size =" << y_size << " z_size" << z_size << std::endl;
        std::cout << "resolution =" << resolution << std::endl;
        std::cout << "origin =" << origin << std::endl;
        std::cout << "inflate_values =" << inflate_values << std::endl;

        // 1. 配置局部地图和障碍物膨胀形状。
        plan_env::GridMapConfig config;
        config.resolution = resolution;                         // 米 / 体素
        config.local_map_size = Eigen::Vector3d(x_size,y_size, z_size);
        config.ground_height = 0.0;                      // 局部地图最小 z
        config.follow_robot_z = true;
        config.inflation_radius = inflate_values;                   // XY 平面圆柱半径
        config.inflation_z_up = 0.4;                     // 从障碍物体素向上膨胀高度
        config.inflation_z_down = 0.2;                   // 从障碍物体素向下膨胀高度
        config.double_cylinder_offset = cylinder_offset;            // 前后圆柱中心偏移距离

        grid_map_ = std::make_shared<plan_env::GridMap>(config);


        bspline_optimizer_rebound_.reset(new BsplineOptimizer);
        bspline_optimizer_rebound_->setParam();
        bspline_optimizer_rebound_->setEnvironment(grid_map_);
        bspline_optimizer_rebound_->a_star_.reset(new AStar);
        bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
    }

    void PlannerInterface::setPathPoint(std::vector<PathPoint> &plan_traj)
    {
        _global_plan_traj_.clear();
        _global_plan_traj_ = plan_traj;
    }

    void PlannerInterface::setObstacles(std::vector<ObstacleInfo> &obstacle)
    {
        global_cloud_.clear();
        for(int i = 0; i < obstacle.size();i++)
        {
            Eigen::Vector3d obstacle_pos;
            obstacle_pos[0] = obstacle[i].x;
            obstacle_pos[1] = obstacle[i].y;
            obstacle_pos[2] = obstacle[i].z;
            global_cloud_.push_back(obstacle_pos);
        }
        // Terminal collision checks also run when the reference is too short
        // for optimization, so refresh occupancy as soon as observations change.
        if (grid_map_) grid_map_->updateLocalMap(current_position_, global_cloud_);
    }

    void PlannerInterface::makePlan()
    {
        _plan_traj_results_.clear();
        a_star_pathes_.clear();
        // Cubic optimization fixes three control points at each end. With
        // four input points, parameterization yields six control points and
        // no free variables for the optimizer.
        if (_global_plan_traj_.size() < 5) {
            return;
        }
        grid_map_->updateLocalMap(current_position_, global_cloud_);
        if (grid_map_->queryDoubleCylinder(current_position_, cur_pose_.theta)
            != plan_env::GridMap::CellState::kFree) {
            return;
        }

        Eigen::Vector3d start_pt;
        Eigen::Vector3d start_vel;
        Eigen::Vector3d start_acc;
        Eigen::Vector3d local_target_pt;
        Eigen::Vector3d local_target_vel;
        vector<Eigen::Vector3d> point_set;
        vector<Eigen::Vector3d> traj_pts;

        for(int i = 0; i< _global_plan_traj_.size();i++)
        {
            Eigen::Vector3d plan_pt(_global_plan_traj_[i].x,_global_plan_traj_[i].y,_global_plan_traj_[i].z);
            point_set.push_back(plan_pt);
        }

        // B-spline knots represent uniform time intervals. Normalize spatial
        // sampling so a dense global path cannot stretch the trajectory time
        // while retaining a much larger measured start-velocity boundary.
        point_set = uniformReference(point_set, pp_.ctrl_pt_dist);
        if (point_set.size() < 5) return;

        start_pt[0] = _global_plan_traj_[0].x;
        start_pt[1] = _global_plan_traj_[0].y;
        start_pt[2] = _global_plan_traj_[0].z;

        local_target_pt[0] = _global_plan_traj_[_global_plan_traj_.size()-1].x;
        local_target_pt[1] = _global_plan_traj_[_global_plan_traj_.size()-1].y;
        local_target_pt[2] = _global_plan_traj_.back().z;

        if ((local_target_pt - start_pt).norm() < 0.05) return;
        start_vel = current_velocity_;

        local_target_vel[0] = 0;//根据实际需求修改接入
        local_target_vel[1] = 0;
        local_target_vel[2] = 0;

        start_acc.setZero();

        auto start = std::chrono::system_clock::now();

        bool plan_success = reboundReplan(start_pt,start_vel, start_acc,local_target_pt,local_target_vel, point_set);
        if (plan_success)
           getTraj();

        // A reference reconnecting to the global route can point into a wall.
        // The first three spline control points are fixed, so repeating that
        // same seed cannot recover. Search a free geometric fallback instead.
        if (!trajectoryIsCollisionFree(_plan_traj_results_)) {
            _plan_traj_results_.clear();
            auto &search = *bspline_optimizer_rebound_->a_star_;
            for (const double lead : {0.0, 0.3, 0.6}) {
                const Eigen::Vector3d search_start = start_pt + lead *
                    Eigen::Vector3d(std::cos(cur_pose_.theta), std::sin(cur_pose_.theta), 0.0);
                if (search.AstarSearch(grid_map_->resolution(), search_start, local_target_pt)
                    != ASTAR_RET::SUCCESS) continue;
                std::vector<PathPoint> route{cur_pose_};
                if (lead > 0.0) {
                    auto p = cur_pose_;
                    p.x = search_start.x(); p.y = search_start.y();
                    route.push_back(p);
                }
                for (const auto &p : search.getPath()) {
                    const auto &last = route.back();
                    if ((p - Eigen::Vector3d(last.x, last.y, last.z)).norm() < 1e-6) continue;
                    PathPoint point{};
                    point.x = p.x(); point.y = p.y(); point.z = p.z();
                    route.push_back(point);
                }
                PathPoint target{};
                target.x = local_target_pt.x(); target.y = local_target_pt.y(); target.z = local_target_pt.z();
                route.push_back(target);
                if (!trajectoryIsCollisionFree(route)) continue;
                double previous_yaw = cur_pose_.theta;
                bool turns_free = true;
                for (size_t i = 1; i < route.size(); ++i) {
                    const double dx = route[i].x - route[i - 1].x;
                    const double dy = route[i].y - route[i - 1].y;
                    if (std::hypot(dx, dy) < 1e-6) continue;
                    const double yaw = std::atan2(dy, dx);
                    if (!rotationIsCollisionFree(route[i - 1], previous_yaw, yaw)) {
                        turns_free = false; break;
                    }
                    previous_yaw = yaw;
                }
                if (!turns_free) continue;
                // Preserve this validated geometry instead of forcing the failed spline.
                // The controller still checks every requested braking arc.
                _plan_traj_results_ = std::move(route);
                break;
            }
        }


        auto end = std::chrono::system_clock::now();

        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        printf("MotionPlanner Total Running Time: %ld  ms \n", elapsed.count());
    }

    void PlannerInterface::getLocalPlanTrajResults(std::vector<PathPoint> &plan_traj_results)
    {
        plan_traj_results = _plan_traj_results_;
    }

    bool PlannerInterface::trajectoryIsCollisionFree(const std::vector<PathPoint> &trajectory) const
    {
        if (!grid_map_ || trajectory.size() < 2) return false;
        for (size_t i = 1; i < trajectory.size(); ++i) {
            const auto &a = trajectory[i - 1];
            const auto &b = trajectory[i];
            if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
                !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.z)) return false;
            const Eigen::Vector3d start(a.x, a.y, a.z), end(b.x, b.y, b.z);
            const Eigen::Vector3d delta = end - start;
            const double yaw = delta.head<2>().norm() > 1e-6 ? std::atan2(delta.y(), delta.x()) : cur_pose_.theta;
            const int steps = std::max(1, static_cast<int>(std::ceil(delta.norm() / (grid_map_->resolution() * 0.5))));
            for (int j = 0; j <= steps; ++j) {
                const Eigen::Vector3d sample = start + delta * (static_cast<double>(j) / steps);
                const auto state = grid_map_->queryDoubleCylinder(sample, yaw);
                if (state != plan_env::GridMap::CellState::kFree) {
                    std::cerr << "SCAN trajectory rejected: state=" << static_cast<int>(state)
                              << " sample=" << sample.transpose() << " robot="
                              << current_position_.transpose() << " yaw=" << yaw << std::endl;
                    return false;
                }
            }
        }
        return true;
    }

    bool PlannerInterface::rotationIsCollisionFree(
        const PathPoint &position, double start_yaw, double end_yaw) const
    {
        if (!grid_map_ || !std::isfinite(start_yaw) || !std::isfinite(end_yaw)) return false;
        const double turn = std::atan2(std::sin(end_yaw - start_yaw), std::cos(end_yaw - start_yaw));
        const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(turn) / 0.05)));
        for (int i = 0; i <= steps; ++i) {
            const double yaw = start_yaw + turn * static_cast<double>(i) / steps;
            if (grid_map_->queryDoubleCylinder(Eigen::Vector3d(position.x, position.y, position.z), yaw)
                != plan_env::GridMap::CellState::kFree) return false;
        }
        return true;
    }

    bool PlannerInterface::commandIsCollisionFree(
        const PathPoint &start, double vx, double vy, double yaw_rate,
        const std::vector<PathPoint> &height_reference, double reaction_time,
        double linear_deceleration, double angular_deceleration) const
    {
        if (!grid_map_ || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(yaw_rate) ||
            !std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
            !std::isfinite(start.theta) || !std::isfinite(reaction_time) || reaction_time < 0.0 ||
            !std::isfinite(linear_deceleration) || linear_deceleration <= 0.0 ||
            !std::isfinite(angular_deceleration) || angular_deceleration <= 0.0) return false;
        for (const auto &p : height_reference)
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
        const double braking_time = std::max(std::hypot(vx, vy) / linear_deceleration,
                                             std::abs(yaw_rate) / angular_deceleration);
        const double duration = reaction_time + braking_time;
        if (!std::isfinite(duration) || duration > 10.0) return false;
        auto height_at = [&](double x, double y) {
            double closest = std::numeric_limits<double>::infinity();
            double height = start.z;
            for (size_t i = 1; i < height_reference.size(); ++i) {
                const auto &a = height_reference[i - 1];
                const auto &b = height_reference[i];
                const double dx = b.x - a.x, dy = b.y - a.y;
                const double length2 = dx * dx + dy * dy;
                const double t = length2 > 1e-12 ?
                    std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
                const double distance = std::hypot(x - a.x - t * dx, y - a.y - t * dy);
                if (distance < closest) { closest = distance; height = a.z + t * (b.z - a.z); }
            }
            return height;
        };
        const double z_offset = start.z - height_at(start.x, start.y);
        Eigen::Vector3d position(start.x, start.y, start.z);
        double yaw = start.theta;
        if (grid_map_->queryDoubleCylinder(position, yaw) != plan_env::GridMap::CellState::kFree)
            return false;
        const double sample_dt = std::min({0.05, grid_map_->resolution() * 0.25 /
            std::max(0.01, std::hypot(vx, vy)), 0.05 / std::max(0.01, std::abs(yaw_rate))});
        for (double time = 0.0; time < duration; ) {
            const double dt = std::min(sample_dt, duration - time);
            const double mid_time = time + dt * 0.5;
            const double scale = mid_time <= reaction_time ? 1.0 :
                std::max(0.0, 1.0 - (mid_time - reaction_time) / std::max(braking_time, 1e-6));
            const double mid_yaw = yaw + yaw_rate * scale * dt * 0.5;
            position.x() += (std::cos(mid_yaw) * vx - std::sin(mid_yaw) * vy) * scale * dt;
            position.y() += (std::sin(mid_yaw) * vx + std::cos(mid_yaw) * vy) * scale * dt;
            position.z() = height_at(position.x(), position.y()) + z_offset;
            yaw += yaw_rate * scale * dt;
            if (grid_map_->queryDoubleCylinder(position, yaw) != plan_env::GridMap::CellState::kFree)
                return false;
            time += dt;
        }
        return true;
    }

    std::vector<PathPoint> PlannerInterface::trajectoryPrefix(
        const std::vector<PathPoint> &trajectory, double max_length)
    {
        std::vector<PathPoint> result;
        if (trajectory.size() < 2 || !std::isfinite(max_length) || max_length <= 0.0) return result;
        for (const auto &p : trajectory) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return {};
        }
        result.push_back(trajectory.front());
        double length = 0.0;
        for (size_t i = 1; i < trajectory.size(); ++i) {
            const auto &a = trajectory[i - 1];
            const auto &b = trajectory[i];
            const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const double segment = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (segment < 1e-6) continue;
            if (length + segment > max_length) {
                const double ratio = (max_length - length) / segment;
                PathPoint end = b;
                end.x = a.x + ratio * dx;
                end.y = a.y + ratio * dy;
                end.z = a.z + ratio * dz;
                result.push_back(end);
                break;
            }
            result.push_back(b);
            length += segment;
        }
        if (result.size() < 2) return {};
        return result;
    }

    void PlannerInterface::getAStarPath(vector<vector<Eigen::Vector3d>>& a_star_path)
    {
        a_star_path = a_star_pathes_;
    }

    void PlannerInterface::getObstacles(std::vector<Eigen::Vector3d>& obstacle) const
    {
       obstacle = grid_map_->inflatedCloud();
    }


    bool PlannerInterface::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel,vector<Eigen::Vector3d> point_set)
    {
        vector<Eigen::Vector3d> start_end_derivatives;
        double reference_length = 0.0;
        for (size_t i = 1; i < point_set.size(); ++i)
            reference_length += (point_set[i] - point_set[i - 1]).norm();
        double ts = std::max(0.02, reference_length / (point_set.size() - 1) / pp_.max_vel_ * 1.2);
        start_end_derivatives.push_back(start_vel);
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(start_acc);
        start_end_derivatives.push_back(start_acc);

        Eigen::MatrixXd ctrl_pts;
        UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

        bspline_optimizer_rebound_->ref_pts_ = point_set;
        a_star_pathes_ = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

        static int vis_id = 0;

        /*** STEP 2: OPTIMIZE ***/
        bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
        cout << "first_optimize_step_success=" << flag_step_1_success << endl;
        if (!flag_step_1_success)
        {
            continous_failures_count_++;
            return false;
        }

        /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
        UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
        pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

        double ratio;
        bool flag_step_2_success = true;
        if (!pos.checkFeasibility(ratio, false))
        {
            cout << "Need to reallocate time." << endl;

            Eigen::MatrixXd optimal_control_points;
            flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
            if (flag_step_2_success)
                pos = UniformBspline(optimal_control_points, 3, ts);
        }

        if (!flag_step_2_success)
        {
            printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
            continous_failures_count_++;
            return false;
        }

        updateTrajInfo(pos);

        continous_failures_count_ = 0;

        return true;
    }

    bool PlannerInterface::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
    {
        double t_inc;

        Eigen::MatrixXd ctrl_pts;

        reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

        traj = UniformBspline(ctrl_pts, 3, ts);

        double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);

        bspline_optimizer_rebound_->ref_pts_.clear();

        for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
            bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

        bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

        return success;
    }

    void PlannerInterface::updateTrajInfo(const UniformBspline &position_traj)
    {
        local_data_.position_traj_ = position_traj;
        local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
        local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
        local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
        local_data_.duration_ = local_data_.position_traj_.getTimeSum();
        local_data_.traj_id_ += 1;
    }

    void PlannerInterface::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                            Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
    {
        double time_origin = bspline.getTimeSum();
        int seg_num = bspline.getControlPoint().cols() - 3;

        bspline.lengthenTime(ratio);
        double duration = bspline.getTimeSum();
        dt = duration / double(seg_num);
        time_inc = duration - time_origin;

        vector<Eigen::Vector3d> point_set;
        for (double time = 0.0; time <= duration + 1e-4; time += dt)
        {
            point_set.push_back(bspline.evaluateDeBoorT(time));
        }

        UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
    }

    void PlannerInterface::getTraj()
    {
        auto info = &local_data_;

        scan_planner::Bspline bspline;
        bspline.order = 3;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());

        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.getKnot();
        bspline.knots.reserve(knots.rows());

        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        vector<scan_planner::UniformBspline> traj_;
        double traj_duration_;

        scan_planner::UniformBspline pos_traj(pos_pts, bspline.order, 0.1);
        pos_traj.setKnot(knots);
        traj_.clear();
        traj_.push_back(pos_traj);
        traj_.push_back(traj_[0].getDerivative());
        traj_.push_back(traj_[1].getDerivative());
        traj_.push_back(traj_[2].getDerivative());

        traj_duration_ = traj_[0].getTimeSum();


        Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
        _plan_traj_results_.clear();
        for (double t_cur = 0; t_cur <= traj_duration_; t_cur += 0.1)
        {
            pos = traj_[0].evaluateDeBoorT(t_cur);
            vel = traj_[1].evaluateDeBoorT(t_cur);
            acc = traj_[2].evaluateDeBoorT(t_cur);
            PathPoint tempPath;
            tempPath.x = pos(0);
            tempPath.y = pos(1);
            tempPath.z = pos(2);
            _plan_traj_results_.push_back(tempPath);
        }
    }

}
