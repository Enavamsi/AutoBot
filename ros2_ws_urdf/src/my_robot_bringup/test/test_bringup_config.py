"""Static/config validation tests for AutoBot bringup launch files and frames."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

WS_SRC = Path(__file__).resolve().parents[2]
BRINGUP = WS_SRC / 'my_robot_bringup'
DESCRIPTION = WS_SRC / 'my_robot_description'
SLLIDAR = WS_SRC / 'sllidar_ros2'


def test_ekf_launch_has_no_duplicate_static_tf_publishers():
    src = (BRINGUP / 'launch' / 'ekf_launch.launch.py').read_text()
    assert 'static_transform_publisher' not in src
    assert "'use_sim_time': False" in src


def test_mapping_bringup_uses_real_clock():
    src = (BRINGUP / 'launch' / 'mapping_bringup.launch.py').read_text()
    assert "'use_sim_time': 'false'" in src
    assert "'use_sim_time': False" in src
    assert 'respawn=True' in src


def test_navigation_launch_defaults_exist():
    for name in ('nav_bringup.launch.py', 'autobot_navigation.launch.py'):
        src = (BRINGUP / 'launch' / name).read_text()
        assert 'burhan.yaml' in src
        assert 'nav2_params.yaml' in src
        assert 'office_test_map_imu.yaml' not in src
        assert 'respawn=True' in src

    assert (Path.home() / 'burhan.yaml').is_file()
    assert (BRINGUP / 'config' / 'nav2_params.yaml').is_file()
    assert (BRINGUP / 'config' / 'ekf.yaml').is_file()


def test_frames_are_consistent_across_urdf_ekf_and_nav2():
    xacro = (DESCRIPTION / 'urdf' / 'mobile_base.xacro').read_text()
    root = ET.fromstring(xacro)
    links = {el.attrib['name'] for el in root.findall('link')}
    assert {'base_footprint', 'base_link', 'imu_link', 'lidar_link'}.issubset(links)

    ekf = yaml.safe_load((BRINGUP / 'config' / 'ekf.yaml').read_text())['ekf_filter_node']['ros__parameters']
    assert ekf['odom_frame'] == 'odom'
    assert ekf['base_link_frame'] == 'base_footprint'
    assert ekf['world_frame'] == 'odom'

    nav2 = yaml.safe_load((BRINGUP / 'config' / 'nav2_params.yaml').read_text())
    assert nav2['amcl']['ros__parameters']['global_frame_id'] == 'map'
    assert nav2['amcl']['ros__parameters']['odom_frame_id'] == 'odom'
    assert nav2['amcl']['ros__parameters']['base_frame_id'] in links
    assert nav2['local_costmap']['local_costmap']['ros__parameters']['global_frame'] == 'odom'
    assert nav2['local_costmap']['local_costmap']['ros__parameters']['robot_base_frame'] in links
    assert nav2['global_costmap']['global_costmap']['ros__parameters']['global_frame'] == 'map'
    assert nav2['global_costmap']['global_costmap']['ros__parameters']['robot_base_frame'] in links


def test_sllidar_launch_passes_scan_mode_and_respawns():
    src = (SLLIDAR / 'launch' / 'sllidar_a1_launch.py').read_text()
    assert "'scan_mode': scan_mode" in src
    assert 'respawn=True' in src
