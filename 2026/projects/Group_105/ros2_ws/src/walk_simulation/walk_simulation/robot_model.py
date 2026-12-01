"""
The simulated TurtleBot3 Burger, with the LiDAR of the lab robot.

The model of turtlebot3_gazebo has another LiDAR: 5 scans per second, up to
3.5 m. Here it gets the values measured on the lab robot's LDS-02, and
publishes where the robot really is, next to the odometry.

This module has no ROS imports, so it can be tested without ROS.
"""

import xml.etree.ElementTree as ElementTree

# Measured in the recordings of 2026-11-27 and 2026-11-12: 9.3-9.6 scans per
# second, 239-247 beams, 1-2 cm of noise within 4 m, points up to 12-16 m.
LIDAR = {
    'update_rate': '9.3',
    'lidar/scan/horizontal/samples': '245',
    'lidar/scan/horizontal/max_angle': '6.2575',
    'lidar/range/min': '0.16',
    'lidar/range/max': '12.0',
    'lidar/noise/stddev': '0.015',
}
TRUTH_TOPIC = 'simulation/robot'


def lab_robot(sdf):
    """Return the SDF text of the Burger with the lab robot's LiDAR; raise ValueError if not it."""
    root = ElementTree.fromstring(sdf)
    model = root.find('model')
    sensor = root.find(".//sensor[@type='gpu_lidar']")
    if model is None or sensor is None:
        raise ValueError('the SDF is not a robot model with a LiDAR')
    for path, value in LIDAR.items():
        element = sensor.find(path)
        if element is None:
            raise ValueError(f'the LiDAR in the SDF has no {path}')
        element.text = value
    truth = ElementTree.SubElement(model, 'plugin', {
        'filename': 'gz-sim-odometry-publisher-system',
        'name': 'gz::sim::systems::OdometryPublisher',
    })
    for name, value in (('odom_frame', 'world'), ('robot_base_frame', 'base_footprint'),
                        ('odom_topic', TRUTH_TOPIC), ('tf_topic', TRUTH_TOPIC + '/tf'),
                        ('odom_publish_frequency', '20')):
        ElementTree.SubElement(truth, name).text = value
    return ElementTree.tostring(root, encoding='unicode')
