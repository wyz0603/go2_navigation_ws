#include <gtest/gtest.h>
#include "plan_env/grid_map.h"
#include "planner_interface.h"
#include "path_searching/dyn_a_star.h"

TEST(ScanGrid, TracksRobotFloorAndKeepsObstacleHeight)
{
  plan_env::GridMapConfig config;
  config.resolution = 0.1;
  config.local_map_size = Eigen::Vector3d(4.0, 4.0, 4.0);
  config.follow_robot_z = true;
  plan_env::GridMap grid(config);
  const Eigen::Vector3d robot(0.0, 0.0, 6.35);
  const Eigen::Vector3d obstacle(0.4, 0.0, 6.5);
  grid.updateLocalMap(robot, {obstacle});
  EXPECT_EQ(grid.queryRaw(obstacle), plan_env::GridMap::CellState::kOccupied);
  EXPECT_EQ(grid.queryRaw(Eigen::Vector3d(0.4, 0.0, 0.2)),
            plan_env::GridMap::CellState::kOutOfMap);
}

TEST(ScanPlanner, EmptyOrShortPathDoesNotPlan)
{
  scan_planner::PlannerInterface planner;
  std::vector<scan_planner::PathPoint> result;
  planner.makePlan();
  planner.getLocalPlanTrajResults(result);
  EXPECT_TRUE(result.empty());
  EXPECT_FALSE(planner.trajectoryIsCollisionFree(result));
  std::vector<scan_planner::PathPoint> short_path(3);
  planner.setPathPoint(short_path);
  planner.makePlan();
  planner.getLocalPlanTrajResults(result);
  EXPECT_TRUE(result.empty());
  short_path.resize(4);
  planner.setPathPoint(short_path);
  planner.makePlan();
  planner.getLocalPlanTrajResults(result);
  EXPECT_TRUE(result.empty());
}

TEST(ScanPlanner, TrajectoryPrefixPreservesHeightAndCapsLength)
{
  std::vector<scan_planner::PathPoint> input(3);
  input[0].x = 0.0; input[0].y = 0.0; input[0].z = 3.0;
  input[1].x = 1.0; input[1].y = 0.0; input[1].z = 3.0;
  input[2].x = 2.0; input[2].y = 0.0; input[2].z = 4.0;
  auto result = scan_planner::PlannerInterface::trajectoryPrefix(input, 1.5);
  ASSERT_EQ(result.size(), 3u);
  EXPECT_NEAR(result.back().x, 1.0 + 0.5 / std::sqrt(2.0), 1e-5);
  EXPECT_NEAR(result.back().z, 3.0 + 0.5 / std::sqrt(2.0), 1e-5);
  EXPECT_TRUE(scan_planner::PlannerInterface::trajectoryPrefix(input, 0.0).empty());
}

TEST(ScanAStar, SameVoxelEndpointsProduceUsablePath)
{
  plan_env::GridMapConfig config;
  config.resolution = 0.1;
  config.local_map_size = Eigen::Vector3d(4.0, 4.0, 4.0);
  config.follow_robot_z = true;
  auto grid = std::make_shared<plan_env::GridMap>(config);
  grid->updateLocalMap(Eigen::Vector3d(0, 0, 0.35), {});
  AStar search;
  search.initGridMap(grid, Eigen::Vector3i(20, 20, 20));
  EXPECT_EQ(search.AstarSearch(0.1, Eigen::Vector3d(0, 0, 0.35),
                               Eigen::Vector3d(0.01, 0, 0.35)), ASTAR_RET::SUCCESS);
  EXPECT_GE(search.getPath().size(), 2u);
}

TEST(ScanAStar, RejectsOutsideLocalMap)
{
  plan_env::GridMapConfig config;
  config.local_map_size = Eigen::Vector3d(2.0, 2.0, 2.0);
  config.follow_robot_z = true;
  auto grid = std::make_shared<plan_env::GridMap>(config);
  grid->updateLocalMap(Eigen::Vector3d(0, 0, 0.35), {});
  AStar search;
  search.initGridMap(grid, Eigen::Vector3i(20, 20, 20));
  EXPECT_EQ(search.AstarSearch(0.1, Eigen::Vector3d(3, 0, 0.35),
                               Eigen::Vector3d(3.2, 0, 0.35)), ASTAR_RET::INIT_ERR);
}

TEST(ScanPlanner, OccupiedStartStopsWithoutOptimizing)
{
  scan_planner::PlannerInterface planner;
  planner.initParam(0.5, 1.0, 2.0);
  planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  planner.setGridMapPos(robot);
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.0f, 0.0f, 0.35f}};
  planner.setObstacles(obstacles);
  std::vector<scan_planner::PathPoint> path(21, robot);
  for (size_t i = 0; i < path.size(); ++i) path[i].x = 0.1 * i;
  planner.setPathPoint(path);
  planner.makePlan();
  std::vector<scan_planner::PathPoint> result;
  planner.getLocalPlanTrajResults(result);
  EXPECT_TRUE(result.empty());
  EXPECT_FALSE(planner.trajectoryIsCollisionFree(path));
}

TEST(ScanPlanner, TerminalCollisionChecksUseLatestObservation)
{
  scan_planner::PlannerInterface planner;
  planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  planner.setGridMapPos(robot);
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.0f, 0.0f, 0.35f}};
  planner.setObstacles(obstacles);
  EXPECT_FALSE(planner.rotationIsCollisionFree(robot, 0.0, 0.5));
  std::vector<scan_planner::PathPoint> stationary(2, robot);
  EXPECT_FALSE(planner.trajectoryIsCollisionFree(stationary));
  obstacles.clear();
  planner.setObstacles(obstacles);
  EXPECT_TRUE(planner.rotationIsCollisionFree(robot, 0.0, 0.5));
  EXPECT_TRUE(planner.trajectoryIsCollisionFree(stationary));
}

TEST(ScanPlanner, ReferenceDensityDoesNotChangeTrajectoryTiming)
{
  auto plan = [](int intervals) {
    scan_planner::PlannerInterface planner;
    planner.initParam(0.6, 1.0, 2.0);
    planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
    scan_planner::PathPoint robot{};
    robot.z = 0.35;
    planner.setGridMapPos(robot);
    planner.setVelocity(Eigen::Vector3d(0.4, 0.0, 0.0));
    std::vector<scan_planner::ObstacleInfo> obstacles;
    planner.setObstacles(obstacles);
    std::vector<scan_planner::PathPoint> path(intervals + 1, robot);
    for (int i = 0; i <= intervals; ++i) path[i].x = 2.0 * i / intervals;
    planner.setPathPoint(path);
    planner.makePlan();
    std::vector<scan_planner::PathPoint> result;
    planner.getLocalPlanTrajResults(result);
    return result;
  };
  const auto sparse = plan(10);
  const auto dense = plan(40);
  ASSERT_FALSE(sparse.empty());
  ASSERT_FALSE(dense.empty());
  ASSERT_NEAR(static_cast<double>(sparse.size()), static_cast<double>(dense.size()), 1.0);
  for (size_t i = 0; i < std::min(sparse.size(), dense.size()); ++i) {
    EXPECT_NEAR(sparse[i].x, dense[i].x, 0.01);
    EXPECT_NEAR(sparse[i].y, dense[i].y, 0.01);
  }
}

TEST(ScanPlanner, CommandRolloutBrakesBeforeObstacle)
{
  scan_planner::PlannerInterface planner;
  planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  planner.setGridMapPos(robot);
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.7f, 0.0f, 0.35f}};
  planner.setObstacles(obstacles);
  EXPECT_TRUE(planner.rotationIsCollisionFree(robot, 0.0, 0.0));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, 0.6, 0.0, 0.0));
  EXPECT_TRUE(planner.commandIsCollisionFree(robot, 0.2, 0.0, 0.0));
  EXPECT_TRUE(planner.commandIsCollisionFree(robot, -0.2, 0.0, 0.0));
}

TEST(ScanPlanner, CommandRolloutChecksTurningFootprintAndBlockedStart)
{
  scan_planner::PlannerInterface planner;
  planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  planner.setGridMapPos(robot);
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.35f, 0.25f, 0.35f}};
  planner.setObstacles(obstacles);
  EXPECT_TRUE(planner.commandIsCollisionFree(robot, 0.0, 0.0, 0.0));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, 0.6, 0.0, 0.6));
  obstacles = {{0.0f, 0.0f, 0.35f}};
  planner.setObstacles(obstacles);
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, -0.1, 0.0, 0.0));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, 0.0, 0.0, 0.0));
}

TEST(ScanPlanner, CommandRolloutUsesReferenceHeightAndRejectsInvalidInput)
{
  scan_planner::PlannerInterface planner;
  planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25, 0.15);
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  planner.setGridMapPos(robot);
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.55f, 0.0f, 0.75f}};
  planner.setObstacles(obstacles);
  std::vector<scan_planner::PathPoint> ramp(2, robot);
  ramp.back().x = 1.0; ramp.back().z = 1.35;
  EXPECT_TRUE(planner.commandIsCollisionFree(robot, 0.6, 0.0, 0.0));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, 0.6, 0.0, 0.0, ramp));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, NAN, 0.0, 0.0));
  EXPECT_FALSE(planner.commandIsCollisionFree(robot, 0.1, 0.0, 0.0, {}, 0.3, 0.0));
}

TEST(ScanPlanner, SafetyMarginProtectsPathTurnAndCommand)
{
  scan_planner::PathPoint robot{};
  robot.z = 0.35;
  std::vector<scan_planner::ObstacleInfo> obstacles{{0.0f, 0.4f, 0.35f}};
  std::vector<scan_planner::PathPoint> path(2, robot);
  path.back().x = 0.5;
  for (const double margin : {0.0, 0.2}) {
    scan_planner::PlannerInterface planner;
    planner.initEsdfMap(6, 6, 4, 0.1, Eigen::Vector3d::Zero(), 0.25 + margin, 0.15);
    planner.setGridMapPos(robot);
    planner.setObstacles(obstacles);
    EXPECT_EQ(planner.trajectoryIsCollisionFree(path), margin == 0.0);
    EXPECT_EQ(planner.rotationIsCollisionFree(robot, 0.0, 0.2), margin == 0.0);
    EXPECT_EQ(planner.commandIsCollisionFree(robot, 0.1, 0.0, 0.0), margin == 0.0);
  }
}

TEST(ScanGrid, RecenteringDoesNotMoveStaticObstacleBoundaries)
{
  plan_env::GridMapConfig config;
  config.resolution = 0.1;
  config.local_map_size = Eigen::Vector3d(6, 6, 4);
  config.follow_robot_z = true;
  config.inflation_radius = 0.45;
  config.double_cylinder_offset = 0.15;
  plan_env::GridMap grid(config);
  const std::vector<Eigen::Vector3d> obstacles{{0.33, 0.27, 0.35}};
  grid.updateLocalMap(Eigen::Vector3d(0, 0, 0.35), obstacles);
  std::vector<plan_env::GridMap::CellState> baseline;
  for (int x = -10; x <= 10; ++x)
    for (int y = -10; y <= 10; ++y)
      baseline.push_back(grid.queryDoubleCylinder(Eigen::Vector3d(x * 0.05, y * 0.05, 0.35), 0.6));
  for (int shift = 1; shift <= 12; ++shift) {
    grid.updateLocalMap(Eigen::Vector3d(shift * 0.013, shift * 0.017, 0.35), obstacles);
    size_t index = 0;
    for (int x = -10; x <= 10; ++x)
      for (int y = -10; y <= 10; ++y)
        EXPECT_EQ(grid.queryDoubleCylinder(Eigen::Vector3d(x * 0.05, y * 0.05, 0.35), 0.6),
                  baseline[index++]);
  }
}

TEST(ScanPlanner, RecoversWhenGlobalReconnectionBlocksSplineStart)
{
  scan_planner::PlannerInterface planner;
  planner.initParam(0.6, 1.0, 2.0);
  planner.initEsdfMap(12, 12, 4, 0.1, Eigen::Vector3d::Zero(), 0.45, 0.15);
  scan_planner::PathPoint robot{};
  robot.x = 0.068; robot.y = 0.298; robot.z = 0.337; robot.theta = -0.518;
  planner.setGridMapPos(robot);
  planner.setVelocity(Eigen::Vector3d::Zero());
  std::vector<scan_planner::ObstacleInfo> obstacles;
  for (int i = 0; i <= 40; ++i) {
    obstacles.push_back({float(-1.1 + i * 0.02), -0.12f, 0.5f});
    obstacles.push_back({-0.35f, float(-0.12 - i * 0.025), 0.5f});
  }
  planner.setObstacles(obstacles);
  std::vector<scan_planner::PathPoint> reference{robot};
  auto point = robot; point.x = -0.7; point.y = 0.2;
  reference.push_back(point);
  for (int i = 1; i <= 24; ++i) { point.y = 0.2 - i * 0.1; reference.push_back(point); }
  planner.setPathPoint(reference);
  planner.makePlan();
  std::vector<scan_planner::PathPoint> result;
  planner.getLocalPlanTrajResults(result);
  ASSERT_GE(result.size(), 2u);
  EXPECT_TRUE(planner.trajectoryIsCollisionFree(result));
  EXPECT_NEAR(result.front().x, robot.x, 1e-6);
  EXPECT_NEAR(result.back().x, reference.back().x, 1e-6);
  EXPECT_NEAR(result.back().y, reference.back().y, 1e-6);
}
