# Copyright 2026 Cesar Olivares Lavalovich
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""El bridge de Gazebo debe cubrir cada sensor que declara el URDF."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
import yaml

BRIDGE_FILE = os.path.join(os.path.dirname(__file__), '..', 'config', 'gz_bridge.yaml')


def test_bridge_covers_every_sensor_topic():
    xacro_file = os.path.join(get_package_share_directory('kr4_description'),
                              'urdf', 'robot.xacro')
    doc = xacro.process_file(xacro_file,
                             mappings={'controllers_file': '/tmp/controllers.yaml'})
    urdf_root = ET.fromstring(doc.toxml())
    with open(BRIDGE_FILE) as f:
        bridged = {entry['gz_topic_name'] for entry in yaml.safe_load(f)}
    for sensor in urdf_root.iter('sensor'):
        topic = '/' + sensor.find('topic').text.lstrip('/')
        assert topic in bridged, f'sensor {sensor.get("name")}: {topic} sin bridge'
    assert '/clock' in bridged
