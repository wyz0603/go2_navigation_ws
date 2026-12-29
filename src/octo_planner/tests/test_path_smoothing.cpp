#include <gtest/gtest.h>
#include "path_smoothing.hpp"

using octo_planner::PathPoints;
using octomap::point3d;

namespace
{
bool freeSegment(const point3d &, const point3d &) { return true; }

double maximumTurn(const PathPoints & points)
{
  double maximum = 0.0;
  for (std::size_t i = 1; i + 1 < points.size(); ++i) {
    const auto a = points[i] - points[i - 1];
    const auto b = points[i + 1] - points[i];
    if (a.norm() < 1e-6 || b.norm() < 1e-6) continue;
    const double cosine = a.dot(b) / (a.norm() * b.norm());
    maximum = std::max(maximum, std::acos(std::clamp(cosine, -1.0, 1.0)));
  }
  return maximum;
}
}  // namespace

TEST(PathSmoothing, EmptySingleAndRepeatedPoints)
{
  EXPECT_TRUE(octo_planner::smoothPath({}, 0.35, 0.05, 2.0, freeSegment).empty());
  const PathPoints single{point3d(1, 2, 3)};
  EXPECT_EQ(octo_planner::smoothPath(single, 0.35, 0.05, 2.0, freeSegment), single);
  const PathPoints repeated{single.front(), single.front(), single.front()};
  const auto result = octo_planner::smoothPath(repeated, 0.35, 0.05, 2.0, freeSegment);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result.front(), single.front());
}

TEST(PathSmoothing, RoundsCornerAndPreservesEndpoints)
{
  const PathPoints input{point3d(0, 0, 0.3), point3d(1, 0, 0.3), point3d(1, 1, 0.3)};
  const auto result = octo_planner::smoothPath(input, 0.35, 0.05, 0.5, freeSegment);
  EXPECT_EQ(result.front(), input.front());
  EXPECT_EQ(result.back(), input.back());
  EXPECT_LT(maximumTurn(result), 0.20);
  for (std::size_t i = 1; i < result.size(); ++i) {
    EXPECT_LE((result[i] - result[i - 1]).norm(), 0.05001);
    EXPECT_FLOAT_EQ(result[i].z(), 0.3f);
  }
}

TEST(PathSmoothing, ShortcutsGridStaircase)
{
  const PathPoints input{point3d(0, 0, 0), point3d(0.2, 0, 0),
    point3d(0.4, 0.2, 0), point3d(0.6, 0.2, 0), point3d(0.8, 0.4, 0)};
  const auto result = octo_planner::smoothPath(input, 0.35, 0.05, 2.0, freeSegment);
  for (const auto & p : result) EXPECT_NEAR(p.y(), p.x() * 0.5, 1e-6);
}

TEST(PathSmoothing, RejectedShortcutsAndCornersRetainCorridor)
{
  const PathPoints input{point3d(0, 0, 0), point3d(1, 0, 0), point3d(1, 1, 0)};
  auto corridor = [](const point3d & a, const point3d & b) {
      // A zero-width supported walkway requires preserving the original corner.
      return (std::abs(a.y()) < 1e-7 && std::abs(b.y()) < 1e-7) ||
             (std::abs(a.x() - 1.0) < 1e-7 && std::abs(b.x() - 1.0) < 1e-7);
    };
  const auto result = octo_planner::smoothPath(input, 0.35, 0.05, 3.0, corridor);
  EXPECT_EQ(result.front(), input.front());
  EXPECT_EQ(result.back(), input.back());
  for (std::size_t i = 1; i < result.size(); ++i) {
    EXPECT_TRUE(corridor(result[i - 1], result[i]));
  }
}

TEST(PathSmoothing, KeepsRampHeightAndLevelEndpoints)
{
  const PathPoints input{point3d(0, 0, 3), point3d(1, 0, 3.5), point3d(1, 1, 4)};
  const auto result = octo_planner::smoothPath(input, 0.35, 0.05, 0.5, freeSegment);
  EXPECT_EQ(result.front(), input.front());
  EXPECT_EQ(result.back(), input.back());
  for (std::size_t i = 1; i < result.size(); ++i) {
    EXPECT_GE(result[i].z(), result[i - 1].z());
    EXPECT_NEAR(result[i].z(), 3.0 + 0.5 * (result[i].x() + result[i].y()), 1e-5);
  }
}
