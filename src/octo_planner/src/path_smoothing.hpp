#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include <octomap/octomap_types.h>

namespace octo_planner
{
using PathPoints = std::vector<octomap::point3d>;
using SegmentValidator = std::function<bool(const octomap::point3d &, const octomap::point3d &)>;

inline void appendSegment(
  PathPoints & output, const octomap::point3d & end, double spacing)
{
  const auto start = output.back();
  const double length = (end - start).norm();
  if (length < 1.0e-6) return;
  const int count = std::max(1, static_cast<int>(std::ceil(length / spacing)));
  for (int i = 1; i <= count; ++i) {
    output.push_back(start + (end - start) * (static_cast<float>(i) / count));
  }
  output.back() = end;
}

// Shortcuts and quadratic corner arcs must pass the caller's map checks.
// Rejected corners retain the original polyline, including height transitions.
inline PathPoints smoothPath(
  const PathPoints & input, double radius, double spacing, double shortcut_distance,
  const SegmentValidator & valid_segment)
{
  if (input.size() < 2) return input;

  PathPoints simplified{input.front()};
  std::size_t anchor = 0;
  while (anchor + 1 < input.size()) {
    std::size_t next = anchor + 1;
    double length = (input[next] - input[anchor]).norm();
    for (std::size_t i = next + 1; i < input.size(); ++i) {
      length += (input[i] - input[i - 1]).norm();
      if (length > shortcut_distance) break;
      if (valid_segment(input[anchor], input[i])) next = i;
    }
    simplified.push_back(input[next]);
    anchor = next;
  }

  PathPoints output{simplified.front()};
  for (std::size_t i = 1; i + 1 < simplified.size(); ++i) {
    const auto & previous = simplified[i - 1];
    const auto & corner = simplified[i];
    const auto & following = simplified[i + 1];
    const double incoming = (corner - previous).norm();
    const double outgoing = (following - corner).norm();
    double cut = std::min({radius, incoming * 0.45, outgoing * 0.45});
    bool accepted = false;
    // Reduce the rounding distance when the full arc would leave the corridor.
    for (int attempt = 0; attempt < 5 && cut > 1.0e-5; ++attempt, cut *= 0.5) {
      const auto entry = corner + (previous - corner) * static_cast<float>(cut / incoming);
      const auto exit = corner + (following - corner) * static_cast<float>(cut / outgoing);
      PathPoints arc{entry};
      const int samples = std::max(4, static_cast<int>(std::ceil(2.0 * cut / spacing)));
      bool valid = valid_segment(output.back(), entry);
      for (int j = 1; j <= samples && valid; ++j) {
        const float t = static_cast<float>(j) / samples;
        const auto point = entry * ((1 - t) * (1 - t)) +
          corner * (2 * (1 - t) * t) + exit * (t * t);
        valid = valid_segment(arc.back(), point);
        arc.push_back(point);
      }
      if (!valid || !valid_segment(exit, following)) continue;
      appendSegment(output, entry, spacing);
      output.insert(output.end(), arc.begin() + 1, arc.end());
      accepted = true;
      break;
    }
    if (!accepted) appendSegment(output, corner, spacing);
  }
  appendSegment(output, simplified.back(), spacing);
  output.back() = input.back();
  return output;
}
}  // namespace octo_planner
