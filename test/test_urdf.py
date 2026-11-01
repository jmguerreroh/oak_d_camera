"""Checks the URDF (with and without the printable stand) and the stand STL."""
import os
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro

SHARE = get_package_share_directory('oak_d_camera')
URDF = os.path.join(SHARE, 'urdf', 'base_descr.urdf.xacro')
STL = os.path.join(SHARE, 'meshes', 'oak_d_lite_stand.stl')


def _robot(use_stand):
    doc = xacro.process_file(URDF, mappings={
        'camera_model': 'OAK-D-LITE', 'camera_name': 'oak', 'use_stand': use_stand})
    return ET.fromstring(doc.toxml())


def _parents(robot):
    return {j.find('child').get('link'): j.find('parent').get('link') for j in robot.iter('joint')}


@pytest.mark.parametrize('use_stand', ['true', 'false'])
def test_urdf_is_a_single_tree_ending_in_the_optical_frames(use_stand):
    robot = _robot(use_stand)
    parents = _parents(robot)
    links = {link.get('name') for link in robot.iter('link')}
    roots = links - set(parents)
    assert roots == {'oak_parent_frame'}
    for frame in ('oak_rgb_camera_optical_frame', 'oak_left_camera_optical_frame',
                  'oak_right_camera_optical_frame', 'oak_imu_frame'):
        node = frame
        while node in parents:
            node = parents[node]
        assert node == 'oak_parent_frame'


def test_stand_adds_a_table_frame_and_the_exact_camera_pose():
    robot = _robot('true')
    parents = _parents(robot)
    assert parents['oak_stand_base'] == 'oak_parent_frame'
    assert parents['oak_mount'] == 'oak_stand_base'
    joint = [j for j in robot.iter('joint') if j.get('name') == 'oak_stand_camera_joint'][0]
    origin = joint.find('origin')
    xyz = [float(v) for v in origin.get('xyz').split()]
    rpy = [float(v) for v in origin.get('rpy').split()]
    assert xyz == pytest.approx([0.027186, 0.0, 0.063987])
    assert rpy == pytest.approx([0.0, np.radians(15.0), 0.0], abs=1e-6)


def test_camera_pose_applies_without_the_stand():
    doc = xacro.process_file(URDF, mappings={
        'camera_model': 'OAK-D-LITE', 'use_stand': 'false', 'cam_pos_x': '0.1', 'cam_yaw': '0.5'})
    robot = ET.fromstring(doc.toxml())
    joint = [j for j in robot.iter('joint') if j.get('name') == 'oak_mount_joint'][0]
    assert joint.find('origin').get('xyz').split()[0] == '0.1'
    assert joint.find('origin').get('rpy').split()[2] == '0.5'


def test_stand_stl_is_in_millimeters_on_the_table_plane():
    with open(STL, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0]
    assert len(data) == 84 + 50 * n, 'binary STL expected'
    tri = np.frombuffer(data[84:], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    v = tri['v'].reshape(-1, 3)
    assert v[:, 2].min() == pytest.approx(0.0, abs=1e-3)        # bottom of the stand on z = 0
    assert abs(v[:, 0].min() + v[:, 0].max()) < 1.0             # centered in x
    assert abs(v[:, 1].min() + v[:, 1].max()) < 1.0             # and in y
    extents = v.max(0) - v.min(0)
    assert 90 < extents[0] < 110 and 100 < extents[1] < 120 and 70 < extents[2] < 90
