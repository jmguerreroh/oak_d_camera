"""Checks the launch file, the parameters YAML file and the rules between parameters."""
import importlib.util
import os
import re

from ament_index_python.packages import get_package_share_directory
import pytest

SHARE = get_package_share_directory('oak_d_camera')
PARAMS_FILE = os.path.join(SHARE, 'config', 'camera_params.yaml')
NODE_SOURCE = os.path.join(os.path.dirname(__file__), '..', 'src', 'camera_publisher.cpp')


def _load_launch():
    path = os.path.join(SHARE, 'launch', 'camera.launch.py')
    spec = importlib.util.spec_from_file_location('camera_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


launch_module = _load_launch()


def _params(**overrides):
    return launch_module.load_params(PARAMS_FILE, overrides)


def test_camera_launch_generates():
    ld = launch_module.generate_launch_description()
    assert len(ld.entities) > 0


def test_yaml_has_exactly_the_parameters_of_the_launch():
    params = _params()
    assert set(params) == set(launch_module.ALL_PARAMS)
    with open(PARAMS_FILE) as f:
        text = f.read()
    for name in launch_module.ALL_PARAMS:
        assert re.search(r'^\s+%s:' % name, text, re.M), f'{name} missing in the YAML'


@pytest.mark.skipif(not os.path.exists(NODE_SOURCE), reason='node source not available')
def test_node_reads_exactly_the_node_parameters():
    """The names the node requires must be the ones of the YAML (single source of defaults)."""
    with open(NODE_SOURCE) as f:
        source = f.read()
    read = set(re.findall(r'(?:flag|integer|text)\("(\w+)"\)', source))
    assert read == set(launch_module.NODE_PARAMS)
    assert 'declare_parameter("' not in source.replace('node.declare_parameter(name, type)', '')


def test_yaml_defaults():
    params = _params()
    assert params['color_resolution'] == '720p' and params['fps'] == 30
    assert params['use_color'] and params['use_depth']
    assert not (params['use_rect'] or params['use_disparity'])
    assert params['camera_model'] == 'OAK-D-LITE'


def test_command_line_overrides_yaml():
    params = _params(color_resolution='360p', fps='15', use_depth='false', cam_pos_x='0.25')
    assert params['color_resolution'] == '360p' and params['fps'] == 15
    assert params['use_depth'] is False and params['cam_pos_x'] == 0.25
    assert params['use_color'] is True  # untouched


def test_missing_parameter_is_an_error(tmp_path):
    incomplete = tmp_path / 'p.yaml'
    incomplete.write_text('/**:\n  ros__parameters:\n    fps: 30\n')
    with pytest.raises(RuntimeError, match='Missing parameters'):
        launch_module.load_params(str(incomplete))


def test_pointcloud_components():
    assert launch_module.cloud_components(_params(use_pointcloud='true')) == [
        'convert_metric_node', 'point_cloud_xyzrgb_node']
    assert launch_module.cloud_components(_params(use_pointcloud='false')) == []


@pytest.mark.parametrize('value', ['true', 'True', '1'])
def test_any_boolean_spelling_is_accepted(value):
    assert _params(use_raw=value)['use_raw'] is True


@pytest.mark.parametrize('overrides', [
    {'use_depth': 'false'},                     # point cloud without depth
    {'use_color': 'false'},                     # point cloud without color
    {'camera_model': 'OAK-1'},                  # unknown model
    {'use_stand': 'true', 'camera_model': 'OAK-D'},   # the stand is only for the OAK-D Lite
    {'use_imu': 'false', 'use_imu_orientation': 'true'},   # the orientation needs the IMU
    {'stand_tilt': '30'},                       # there is no such stand
])
def test_invalid_combinations_are_errors(overrides):
    with pytest.raises(RuntimeError):
        launch_module.check_params(_params(**{'use_pointcloud': 'true', **overrides}))


def test_namespace():
    assert launch_module._namespace(_params()) == 'oak'
    assert launch_module._namespace(_params(namespace='/')) is None
    assert launch_module._namespace(_params(namespace='/robot/oak/')) == 'robot/oak'
    with pytest.raises(RuntimeError):
        launch_module.check_params(_params(namespace='bad name'))


def test_valid_combinations_pass():
    launch_module.check_params(_params())
    launch_module.check_params(_params(use_pointcloud='false', use_color='false'))
    launch_module.check_params(_params(use_stand='true'))
    launch_module.check_params(_params(use_stand='true', stand_tilt='0'))
