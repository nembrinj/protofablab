import xml.etree.ElementTree as ElementTree

import pytest
from walk_simulation.robot_model import lab_robot, LIDAR

BURGER = """<sdf version="1.8"><model name="turtlebot3_burger"><link name="base_scan">
<sensor name="lds" type="gpu_lidar"><update_rate>5</update_rate><lidar>
<scan><horizontal><samples>360</samples><max_angle>6.28</max_angle></horizontal></scan>
<range><min>0.12</min><max>3.5</max></range><noise><stddev>0.01</stddev></noise>
</lidar></sensor></link></model></sdf>"""


def test_gets_the_lidar_of_the_lab_robot():
    sensor = ElementTree.fromstring(lab_robot(BURGER)).find('.//sensor')
    assert {path: sensor.find(path).text for path in LIDAR} == LIDAR


def test_publishes_where_the_robot_really_is():
    plugin = ElementTree.fromstring(lab_robot(BURGER)).find('model/plugin')
    assert plugin.get('name') == 'gz::sim::systems::OdometryPublisher'


@pytest.mark.parametrize('sdf', [
    '<sdf/>',
    '<sdf><model name="box"/></sdf>',
    BURGER.replace('<max>3.5</max>', ''),
])
def test_another_model_is_refused(sdf):
    with pytest.raises(ValueError):
        lab_robot(sdf)
