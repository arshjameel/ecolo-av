"""
teleop.launch.py's joystick driver: stock unless asked, ours a drop-in (1 Dec).

joy_teleop:=stock starts teleop_twist_joy on its yaml; joy_teleop:=ackermann starts
aav_joy_teleop_rs under the same name, namespace and remap, with the yaml's values and
vehicle.yaml's steering limit and wheelbase. Needs ROS's launch packages: `colcon test`.
"""

import importlib.util
import os

import pytest

try:
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
except ImportError:
    LaunchContext = None

pytestmark = pytest.mark.skipif(LaunchContext is None, reason='needs ROS sourced: colcon test')


def teleop_node(**args):
    path = os.path.join(get_package_share_directory('aav_teleop'), 'launch', 'teleop.launch.py')
    spec = importlib.util.spec_from_file_location('teleop_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for declared in module.generate_launch_description().get_launch_arguments():
        context.launch_configurations[declared.name] = perform_substitutions(
            context, declared.default_value)
    context.launch_configurations.update(args)
    (node,) = module.teleop(context)
    return node


def text(value):
    """Return a launch value as plain text or a number (substitutions performed)."""
    if isinstance(value, (list, tuple)):
        return perform_substitutions(LaunchContext(), list(value))
    return value


def remaps(node):
    return [(text(a), text(b)) for a, b in node._Node__remappings]


def where(node):
    return (node.node_package, node.node_executable, node._Node__node_name,
            node._Node__node_namespace)


def test_the_stock_driver_by_default():
    node = teleop_node()
    assert where(node) == ('teleop_twist_joy', 'teleop_node', 'teleop_twist_joy_node',
                           '/drivers/joy')
    assert remaps(node) == [('joy', 'joy_checked')]


def test_ours_is_a_drop_in_with_the_yamls_values_and_the_cars():
    from aav_description import vehicle
    node = teleop_node(joy_teleop='ackermann')
    # The same name and place as stock: nothing that looks for it changes.
    assert where(node) == ('aav_joy_teleop_rs', 'teleop_ackermann', 'teleop_twist_joy_node',
                           '/drivers/joy')
    assert remaps(node) == [('joy', 'joy_checked')]   # only what joy_alive passes
    given = {text(k): text(v) for k, v in node._Node__parameters[0].items()}
    car = vehicle.load()['vehicle']
    assert given['max_steering_angle'] == float(car['max_steering_angle'])
    assert given['wheelbase'] == float(car['wheelbase'])
    # The yaml's deadman and axes, under the names the Rust node declares.
    assert given['require_enable_button'] is True and given['publish_stamped_twist'] is True
    for key in ('enable_button', 'axis_linear.x', 'axis_angular.yaw', 'scale_linear.x'):
        assert key in given, key
    with pytest.raises(ValueError, match='joy_teleop'):
        teleop_node(joy_teleop='angle')
