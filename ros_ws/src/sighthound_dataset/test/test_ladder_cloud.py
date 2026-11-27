"""A ladder's size from points, the back-projection and the PLY, without ROS."""

import numpy as np

from sighthound_dataset.ladder_cloud import back_project, measure, quat_matrix, voxel, write_ply


def test_a_box_on_the_floor_measures_its_height_and_footprint():
    rng = np.random.default_rng(0)
    floor = np.c_[rng.uniform(-1, 1, 2000), rng.uniform(-1, 1, 2000), np.zeros(2000)]
    # A 1.8 m ladder, 0.6 m wide along x and 0.2 m deep, turned 30 degrees about z.
    box = np.c_[
        rng.uniform(-0.3, 0.3, 5000), rng.uniform(-0.1, 0.1, 5000), rng.uniform(0.0, 1.8, 5000)
    ]
    turn = quat_matrix([0.0, 0.0, np.sin(np.pi / 12), np.cos(np.pi / 12)])
    size = measure(np.vstack([floor, box @ turn.T]))
    assert abs(size['height_m'] - 1.8) < 0.03
    assert abs(size['length_m'] - 0.6) < 0.03 and abs(size['width_m'] - 0.2) < 0.03


def test_depth_back_projects_through_the_pinhole():
    depth = np.zeros((4, 4), np.uint16)
    depth[2, 2] = 2000  # 2 m, two pixels right and down of a centre at (1, 1)
    points, pixels = back_project(depth, [100, 0, 1, 0, 100, 1, 0, 0, 1], step=1)
    assert pixels.tolist() == [[2, 2]]
    np.testing.assert_allclose(points[0], [0.02, 0.02, 2.0])


def test_voxels_keep_one_point_each_and_the_ply_has_them(tmp_path):
    pts = np.array([[0.001, 0, 0], [0.002, 0, 0], [0.5, 0, 0]])
    cols = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], np.uint8)
    p, c = voxel(pts, cols, 0.01)
    assert len(p) == 2
    write_ply(tmp_path / 'a.ply', p, c)
    data = (tmp_path / 'a.ply').read_bytes()
    assert b'element vertex 2' in data and data.endswith(c[-1].tobytes())


def test_a_tree_chains_static_and_moving_transforms():
    from types import SimpleNamespace as N

    from sighthound_dataset.ladder_cloud import Tree

    def tf(parent, child, xyz, sec=0, nanosec=0):
        return N(
            header=N(frame_id=parent, stamp=N(sec=sec, nanosec=nanosec)),
            child_frame_id=child,
            transform=N(
                translation=N(x=xyz[0], y=xyz[1], z=xyz[2]), rotation=N(x=0.0, y=0.0, z=0.0, w=1.0)
            ),
        )

    tree = Tree()
    tree.add(tf('base_link', 'lidar', [0.1, 0, 0.5]), static=True)
    tree.add(tf('odom', 'base_link', [1.0, 0, 0], sec=10), static=False)
    tree.add(tf('odom', 'base_link', [2.0, 0, 0], sec=11), static=False)
    m = tree.to('odom', 'lidar', 10.95)
    np.testing.assert_allclose(m[:3, 3], [2.1, 0, 0.5])
    assert tree.to('odom', 'lidar', 20.0) is None
    assert tree.to('map', 'lidar', 10.0) is None
