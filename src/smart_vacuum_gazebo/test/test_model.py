"""Run via colcon test --packages-select smart_vacuum_gazebo in ROS 2 Jazzy."""
from math import isclose, pi
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
import yaml

ROOT = Path(__file__).resolve().parents[1]


def model(**args):
    doc = xacro.process_file(str(ROOT / 'urdf/vacuum.urdf.xacro'), mappings=args)
    return ET.fromstring(doc.toxml())


def test_frames():
    robot = model()
    mounts = {
        'base_link': ('base_footprint', [0, 0, 0.045]),
        'laser_link': ('base_link', [0, 0, 0.065]),
        'camera_link': ('base_link', [0.18, 0, 0]),
        'camera_optical_link': ('camera_link', [0, 0, 0]),
    }
    assert {link.get('name') for link in robot.findall('link')} == set(mounts) | {'base_footprint'}
    assert len(robot.findall('joint')) == len(mounts)
    for joint in robot.findall('joint'):
        child = joint.find('child').get('link')
        parent, xyz = mounts.pop(child)
        assert joint.get('type') == 'fixed' and joint.find('parent').get('link') == parent
        origin = joint.find('origin')
        assert all(isclose(a, b) for a, b in zip(map(float, origin.get('xyz').split()), xyz))
        if child == 'camera_optical_link':
            assert list(map(float, origin.get('rpy').split())) == [-pi/2, 0, -pi/2]


def test_rigid_bodies():
    robot = model()
    expected = {
        'base_link': (3.0, [0.0237, 0.0237, 0.04335]),
        'laser_link': (0.1, [0.0000439583333333, 0.0000439583333333, 0.00006125]),
        'camera_link': (0.05, [0.0000141666666667, 0.0000054166666667, 0.0000120833333333]),
    }
    for link in robot.findall('link'):
        if link.get('name') not in expected:
            assert link.find('inertial') is None
            continue
        mass, diagonal = expected[link.get('name')]
        assert float(link.find('inertial/mass').get('value')) == mass
        inertia = link.find('inertial/inertia')
        for key, target in zip(('ixx', 'iyy', 'izz'), diagonal):
            assert isclose(float(inertia.get(key)), target)
        assert link.find('visual/material/color') is not None
        assert link.find('visual/geometry')[0].attrib == link.find('collision/geometry')[0].attrib


def test_sensors():
    robot = model()
    lidar = robot.find("./gazebo[@reference='laser_link']/sensor")
    assert lidar.get('type') == 'gpu_lidar' and lidar.findtext('gz_frame_id') == 'laser_link'
    assert lidar.findtext('lidar/scan/horizontal/samples') == '360'
    assert [float(lidar.findtext('lidar/range/'+k)) for k in ('min', 'max')] == [0.12, 8]
    assert lidar.findtext('topic') == '/scan' and lidar.findtext('update_rate') == '10'
    cam = robot.find("./gazebo[@reference='camera_link']/sensor")
    assert cam.findtext('gz_frame_id') == 'camera_optical_link'
    assert cam.findtext('topic') == '/camera/image_raw'
    assert cam.findtext('camera/camera_info_topic') == '/camera/camera_info'
    assert [cam.findtext('camera/image/'+k) for k in ('width', 'height')] == ['640', '480']
    assert cam.findtext('update_rate') == '15' and float(cam.findtext('camera/horizontal_fov')) == 1.047
    bare = model(use_camera='false')
    assert len(bare.findall('link')) == 3 and len(bare.findall('joint')) == 2
    assert 'camera' not in ET.tostring(bare, encoding='unicode')


def test_world_and_bridge():
    world = ET.parse(ROOT / 'worlds/empty.sdf').getroot().find('world')
    assert world.get('name') == 'empty' and world.find('light') is not None
    assert [m.get('name') for m in world.findall('model')] == ['ground_plane']
    assert world.find("plugin[@name='gz::sim::systems::Sensors']") is not None
    plugins = {p.get('name').split('::')[-1]: p for p in model().findall('gazebo/plugin')}
    assert set(plugins) == {'VelocityControl', 'OdometryPublisher'}
    assert plugins['VelocityControl'].findtext('topic') == '/cmd_vel'
    odom = plugins['OdometryPublisher']
    assert [odom.findtext(k) for k in ('odom_frame', 'robot_base_frame', 'odom_topic')] == [
        'odom', 'base_footprint', '/odom']
    rules = yaml.safe_load((ROOT / 'config/bridge.yaml').read_text())
    assert len(rules) == 6
    assert {r['ros_topic_name'] for r in rules} == {
        '/clock', '/cmd_vel', '/odom', '/scan', '/camera/image_raw', '/camera/camera_info'}
    for rule in rules:
        assert rule['ros_topic_name'] == rule['gz_topic_name']
        assert rule['direction'] == ('ROS_TO_GZ' if rule['ros_topic_name'] == '/cmd_vel' else 'GZ_TO_ROS')
    view = yaml.safe_load((ROOT / 'rviz/vacuum.rviz').read_text())['Visualization Manager']
    assert view['Global Options']['Fixed Frame'] == 'odom'
