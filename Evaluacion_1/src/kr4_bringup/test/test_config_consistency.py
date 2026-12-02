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

"""
Consistencia entre el URDF y los archivos de configuración.

Los nombres de articulaciones y tópicos aparecen en varios archivos
(URDF, controllers.yaml, teleop.yaml, gz_bridge.yaml). Si uno se escribe
distinto, el error solo aparecería al ejecutar. Estos tests lo detectan
con colcon test, sin abrir Gazebo.
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from kr4_bringup.arm_logic import parse_joint_limits, soft_limits
import pytest
import xacro
import yaml

CONFIG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')
FIRMWARE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'firmware',
                        'kr4_joystick', 'kr4_joystick.ino')


def load_yaml(name):
    with open(os.path.join(CONFIG_DIR, name)) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def urdf_root():
    xacro_file = os.path.join(get_package_share_directory('kr4_description'),
                              'urdf', 'robot.xacro')
    doc = xacro.process_file(xacro_file,
                             mappings={'controllers_file': '/tmp/controllers.yaml'})
    return ET.fromstring(doc.toxml())


@pytest.fixture(scope='module')
def limits(urdf_root):
    return parse_joint_limits(ET.tostring(urdf_root, encoding='unicode'))


@pytest.fixture(scope='module')
def controllers():
    return load_yaml('controllers.yaml')


@pytest.fixture(scope='module')
def teleop():
    return load_yaml('teleop.yaml')['arm_commander']['ros__parameters']


def ros2_control_command_joints(urdf_root):
    """Juntas que declaran una interfaz de comando en <ros2_control>."""
    return {j.get('name') for j in urdf_root.iter('joint')
            if j.find('command_interface') is not None}


def test_robot_has_six_axes_and_a_two_finger_gripper(limits, teleop):
    # 6 ejes del brazo + la pinza (2 juntas, un solo GDL)
    assert len(teleop['arm_joints']) == 6
    assert len(limits) == len(teleop['arm_joints']) + len(teleop['gripper_joints'])


def test_controller_joints_exist_and_are_commandable(urdf_root, limits,
                                                     controllers):
    commandable = ros2_control_command_joints(urdf_root)
    # pid_controller (brazo) nombra sus ejes en dof_names; la pinza, en joints
    nombres = {'pid_controller': 'dof_names', 'gripper_controller': 'joints'}
    for name, clave in nombres.items():
        for joint in controllers[name]['ros__parameters'][clave]:
            assert joint in limits, f'{name}: {joint} no existe en el URDF'
            assert joint in commandable, \
                f'{name}: {joint} no tiene command_interface en <ros2_control>'


def test_teleop_arm_joints_match_controller_order(controllers, teleop):
    # arm_commander publica los ángulos en este orden: debe ser el mismo
    # que espera pid_controller.
    assert teleop['arm_joints'] == \
        controllers['pid_controller']['ros__parameters']['dof_names']


def test_teleop_input_joints_are_arm_joints(teleop):
    for joint in teleop['joystick_joints'] + teleop['keyboard_joints']:
        assert joint in teleop['arm_joints']
    assert len(teleop['joystick_axis_sign']) == len(teleop['joystick_joints'])


def test_limit_margin_fits_every_arm_joint(limits, teleop):
    for joint in teleop['arm_joints']:
        lower, upper = limits[joint]
        assert 2 * teleop['limit_margin'] < upper - lower


def test_gripper_joints_match_controller(controllers, teleop):
    assert teleop['gripper_joints'] == \
        controllers['gripper_controller']['ros__parameters']['joints']


def test_gripper_values_within_limits(limits, teleop):
    for joint in teleop['gripper_joints']:
        lower, upper = limits[joint]
        assert lower <= teleop['gripper_closed'] <= upper
        assert lower <= teleop['gripper_open'] <= upper


def test_bridge_covers_every_sensor_topic(urdf_root):
    bridged = {entry['gz_topic_name'] for entry in load_yaml('gz_bridge.yaml')}
    for sensor in urdf_root.iter('sensor'):
        topic = '/' + sensor.find('topic').text.lstrip('/')
        assert topic in bridged, f'sensor {sensor.get("name")}: {topic} sin bridge'
    assert '/clock' in bridged


def test_every_axis_has_exactly_one_input(teleop):
    # A1 y A2 con el joystick; A3 a A6 con el teclado; ninguno repetido.
    moved = teleop['joystick_joints'] + teleop['keyboard_joints']
    assert sorted(moved) == sorted(teleop['arm_joints'])


def test_home_pose_is_inside_the_soft_limits(limits, teleop):
    assert len(teleop['home_pose']) == len(teleop['arm_joints'])
    for joint, home in zip(teleop['arm_joints'], teleop['home_pose']):
        lower, upper = soft_limits(limits[joint], teleop['limit_margin'])
        assert lower <= home <= upper, f'{joint}: HOME fuera de los límites blandos'


def test_home_pose_matches_the_initial_position_of_the_simulation(urdf_root, teleop):
    # El robot arranca en la pose que declara ros2_control.xacro; la tecla h
    # debe devolverlo exactamente ahí.
    # La posición inicial va en el ESTADO "position" (el comando es torque).
    initial = {j.get('name'): float(j.find('state_interface[@name="position"]/param').text)
               for j in urdf_root.iter('joint')
               if j.find('command_interface') is not None}
    for joint, home in zip(teleop['arm_joints'], teleop['home_pose']):
        assert initial[joint] == pytest.approx(home, abs=1e-6)


@pytest.mark.skipif(not os.path.exists(FIRMWARE), reason='no está el firmware')
def test_firmware_publishes_the_topic_the_commander_listens_to(teleop):
    # El firmware escribe el tópico sin "/" inicial; arm_commander escucha
    # /kr4/joystick con tantos ejes como juntas mueve el joystick.
    with open(FIRMWARE, encoding='utf-8') as f:
        source = f.read()
    assert '"kr4/joystick"' in source
    assert f'msg.axes.size = {len(teleop["joystick_joints"])};' in source
    with open(os.path.join(CONFIG_DIR, '..', 'kr4_bringup', 'arm_commander.py'),
              encoding='utf-8') as f:
        assert "'/kr4/joystick'" in f.read()


def ros2_control_joints(urdf_root):
    """Junta → interfaz de comando declarada en <ros2_control>."""
    return {j.get('name'): j.find('command_interface').get('name')
            for j in urdf_root.iter('joint')
            if j.find('command_interface') is not None}


def test_arm_joints_are_commanded_by_effort_and_gripper_by_position(urdf_root, teleop):
    # El brazo se controla con un PID que manda torque; la pinza, por posición.
    interfaces = ros2_control_joints(urdf_root)
    for joint in teleop['arm_joints']:
        assert interfaces[joint] == 'effort', f'{joint}: debe ser effort'
    for joint in teleop['gripper_joints']:
        assert interfaces[joint] == 'position', f'{joint}: debe ser position'


def test_pid_has_positive_gains_for_every_arm_joint(controllers, teleop):
    params = controllers['pid_controller']['ros__parameters']
    assert params['command_interface'] == 'effort'
    for joint in teleop['arm_joints']:
        gains = params['gains'][joint]
        assert gains['p'] > 0 and gains['i'] >= 0 and gains['d'] >= 0, joint


def test_pid_output_is_clamped_to_the_urdf_effort_limit(urdf_root, controllers, teleop):
    # Pedir más torque que el límite del motor no tiene sentido: la salida del
    # PID se satura en el "effort" de cada eje (datos del KUKA).
    esfuerzo = {j.get('name'): float(j.find('limit').get('effort'))
                for j in urdf_root.findall('joint') if j.find('limit') is not None}
    gains = controllers['pid_controller']['ros__parameters']['gains']
    for joint in teleop['arm_joints']:
        assert gains[joint]['u_clamp_max'] == pytest.approx(esfuerzo[joint], abs=0.05)
        assert gains[joint]['u_clamp_min'] == pytest.approx(-esfuerzo[joint], abs=0.05)


def test_commander_publishes_where_the_pid_listens(controllers, teleop):
    # El PID escucha en /<nombre del controlador>/reference y arm_commander
    # debe publicar ahí, con los mismos ejes en el mismo orden.
    assert 'pid_controller' in controllers['controller_manager']['ros__parameters']
    with open(os.path.join(CONFIG_DIR, '..', 'kr4_bringup', 'arm_commander.py'),
              encoding='utf-8') as f:
        fuente = f.read()
    assert "'/pid_controller/reference'" in fuente
    assert '/arm_controller/' not in fuente
    assert teleop['arm_joints'] == \
        controllers['pid_controller']['ros__parameters']['dof_names']
