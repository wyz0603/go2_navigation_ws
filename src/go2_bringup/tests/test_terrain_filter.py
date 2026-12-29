import importlib.util
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

spec = importlib.util.spec_from_file_location(
    'obstacle_height_filter', Path(__file__).parents[1] / 'scripts/obstacle_height_filter.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_display_marker_decodes_support_voxel_not_display_bottom():
    marker = Marker()
    marker.scale.x = marker.scale.y = 0.2
    marker.scale.z = 0.05
    marker.points = [Point(x=0.0, y=0.0, z=0.23)]
    terrain = module.terrain_from_traversable_marker(marker, 0.0)
    np.testing.assert_allclose(terrain.points[0], [0.0, 0.0, 0.1])
    marker.scale.z = 0.01
    other = module.terrain_from_traversable_marker(marker, 0.0)
    np.testing.assert_allclose(terrain.points, other.points)


def test_stair_treads_and_voxel_edges_are_ground_but_box_remains():
    terrain = module.TerrainSurfaceGrid(0.2, [[0, 0, 0.1], [0.2, 0, 0.3]], 0.15)
    points = np.array([[0.05, 0, 0.1], [0.21, 0, 0.23], [0.21, 0, 0.4],
                       [0.21, 0, 0.7], [2, 2, 0.1]])
    assert terrain.ground_mask(points, 0.35, 0.35, 0.45, 0.08).tolist() == [
        True, True, True, False, False]


def test_upper_floor_is_not_removed_as_current_ground():
    terrain = module.TerrainSurfaceGrid(0.2, [[0, 0, 0.1], [0, 0, 3.1]], 0.0)
    points = np.array([[0, 0, 0.1], [0, 0, 3.1], [0, 0, 0.8]])
    assert terrain.ground_mask(points, 0.35, 0.35, 0.45, 0.08).tolist() == [True, False, False]
    assert terrain.ground_mask(points, 3.35, 0.35, 0.45, 0.08).tolist() == [False, True, False]


def test_sparse_fallback_matches_nearby_stair_layers():
    terrain = module.TerrainSurfaceGrid(
        0.2, [[0, 0, 0.1], [0.2, 0, 0.3], [1000, 1000, 0.1]], 0.15)
    points = np.array([[0.21, 0, 0.23], [0.21, 0, 0.7], [2, 2, 0.1]])
    assert terrain.ground_mask(points, 0.35, 0.35, 0.45, 0.08).tolist() == [True, False, False]


def test_missing_terrain_keeps_all_obstacles():
    terrain = module.TerrainSurfaceGrid(0.2, [], 0.15)
    assert not terrain.ground_mask(np.array([[0, 0, 0.1]]), 0.35, 0.35, 0.45, 0.08).any()
