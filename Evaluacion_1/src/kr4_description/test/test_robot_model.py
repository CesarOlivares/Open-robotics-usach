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
Comprueba el modelo del KR 4 R600 contra la hoja de datos de KUKA.

Procesa robot.xacro y verifica rangos de ejes, altura del pedestal y la
posición del TCP en la pose HOME, sin abrir RViz ni Gazebo.
"""

import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro

# Rangos de la hoja de datos KR 4 R600 (V6.1) [grados]
DATASHEET_RANGES = {
    'joint_1': (-170, 170), 'joint_2': (-195, 40), 'joint_3': (-115, 150),
    'joint_4': (-185, 185), 'joint_5': (-120, 120), 'joint_6': (-350, 350),
}
# HOME de KUKA: A1..A6 en grados
HOME_DEG = (0, -90, 90, 0, 0, 0)
PEDESTAL_HEIGHT = 0.585  # pedestal.xacro: 0.02 + 0.55 + 0.015


@pytest.fixture(scope='module')
def urdf_root():
    xacro_file = os.path.join(get_package_share_directory('kr4_description'),
                              'urdf', 'robot.xacro')
    return ET.fromstring(xacro.process_file(xacro_file).toxml())


def rotation_rpy(roll, pitch, yaw):
    """Matriz de rotación del URDF: rotaciones fijas X, luego Y, luego Z."""
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz @ ry @ rx


def link_position(urdf_root, target, angles):
    """Posición [m] del origen de `target` en el frame world, dados los ángulos."""
    joints = {j.find('child').get('link'): j for j in urdf_root.findall('joint')}
    chain = []
    link = target
    while link in joints:
        chain.append(joints[link])
        link = joints[link].find('parent').get('link')
    pose = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find('origin')
        if origin is None:   # sin <origin>: el hijo coincide con el padre
            origin = ET.Element('origin')
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
        step = np.eye(4)
        step[:3, :3] = rotation_rpy(*rpy)
        step[:3, 3] = xyz
        pose = pose @ step
        if joint.get('type') == 'revolute':
            turn = np.eye(4)
            turn[:3, :3] = rotation_rpy(0, 0, angles[joint.get('name')])
            pose = pose @ turn
    return pose[:3, 3]


def test_six_revolute_joints_with_datasheet_ranges(urdf_root):
    revolute = {j.get('name'): j for j in urdf_root.findall('joint')
                if j.get('type') == 'revolute'}
    assert set(revolute) == set(DATASHEET_RANGES)
    for name, (low, high) in DATASHEET_RANGES.items():
        limit = revolute[name].find('limit')
        assert math.degrees(float(limit.get('lower'))) == pytest.approx(low, abs=0.1)
        assert math.degrees(float(limit.get('upper'))) == pytest.approx(high, abs=0.1)


def test_arm_stands_on_the_pedestal(urdf_root):
    base = link_position(urdf_root, 'base_link', {})
    assert base == pytest.approx([0, 0, PEDESTAL_HEIGHT])


def test_tcp_at_home_matches_the_viewer(urdf_root):
    angles = {f'joint_{i + 1}': math.radians(d) for i, d in enumerate(HOME_DEG)}
    tcp = link_position(urdf_root, 'tool0', angles)
    # (385, 0, 640) mm sobre la base del brazo
    assert tcp == pytest.approx([0.385, 0.0, PEDESTAL_HEIGHT + 0.640], abs=1e-3)


def test_reach_matches_datasheet(urdf_root):
    # Con todo en 0 la muñeca queda estirada: distancia eje A2 → centro de
    # muñeca (link_5) ≈ 601 mm de la hoja de datos.
    zero = {f'joint_{i}': 0.0 for i in range(1, 7)}
    a2 = link_position(urdf_root, 'link_2', zero)
    wrist = link_position(urdf_root, 'link_5', zero)
    reach = math.hypot(wrist[0] - a2[0], wrist[2] - a2[2])
    assert reach == pytest.approx(0.601, abs=0.005)


def test_gripper_fingers_are_mirrored_prismatic_joints(urdf_root):
    fingers = {j.get('name'): j for j in urdf_root.findall('joint')
               if j.get('type') == 'prismatic'}
    assert set(fingers) == {'gripper_left_joint', 'gripper_right_joint'}
    axes = {n: j.find('axis').get('xyz') for n, j in fingers.items()}
    assert axes['gripper_left_joint'] == '0 1 0'
    assert axes['gripper_right_joint'] == '0 -1 0'


def test_gripper_hangs_from_the_flange(urdf_root):
    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in urdf_root.findall('joint')}
    assert parents['gripper_base_link'] == 'tool0'
    assert parents['camera_link'] == 'gripper_base_link'
    assert parents['imu_link'] == 'gripper_base_link'


def test_end_tooling_is_well_under_the_rated_payload(urdf_root):
    # La carga nominal del KR 4 R600 es 3 kg (hoja de datos)
    tooling = {'gripper_base_link', 'finger_left_link', 'finger_right_link',
               'camera_link', 'imu_link'}
    mass = sum(float(link.find('inertial/mass').get('value'))
               for link in urdf_root.iter('link') if link.get('name') in tooling)
    assert 0 < mass < 0.5


def test_camera_sits_on_the_side_of_the_gripper_base(urdf_root):
    # En HOME la pinza apunta a +x (eje z de tool0). Los dedos salen hacia +x
    # desde la base; la cámara queda a media altura de la base (z/2 = 20 mm)
    # y por debajo de ella, pegada a su cara +x local.
    angles = {f'joint_{i + 1}': math.radians(d) for i, d in enumerate(HOME_DEG)}
    base = link_position(urdf_root, 'gripper_base_link', angles)
    finger = link_position(urdf_root, 'finger_left_link', angles)
    camera = link_position(urdf_root, 'camera_optical_link', angles)
    assert finger[0] == pytest.approx(base[0] + 0.040)
    assert camera[0] == pytest.approx(base[0] + 0.020)
    assert camera[2] == pytest.approx(base[2] - 0.040)


def test_sensor_topics_use_the_kr4_namespace(urdf_root):
    topics = {s.find('topic').text for s in urdf_root.iter('sensor')}
    assert topics == {'kr4/camera/image', 'kr4/imu'}


def test_closed_gripper_is_not_on_the_joint_limit(urdf_root):
    # En Gazebo (DART) una junta que parte exactamente sobre su límite queda
    # trabada: la pinza cerrada (0) debe caer dentro del recorrido.
    for joint in urdf_root.findall('joint'):
        if joint.get('type') == 'prismatic':
            assert float(joint.find('limit').get('lower')) < 0.0


def test_home_is_the_initial_value_of_every_commanded_joint(urdf_root):
    # El estado inicial de posición es donde Gazebo coloca la junta al crear
    # el robot: debe ser HOME (el comando de los ejes es torque, parte en 0).
    initial = {}
    for joint in urdf_root.iter('joint'):
        if joint.find('command_interface') is not None:
            estado = joint.find('state_interface[@name="position"]/param')
            initial[joint.get('name')] = float(estado.text)
    for i, degrees in enumerate(HOME_DEG):
        assert initial[f'joint_{i + 1}'] == pytest.approx(math.radians(degrees),
                                                          abs=1e-6)


def test_fingers_have_enough_damping_for_the_fast_pid_arm(urdf_root):
    # Con el brazo por PID, las aceleraciones de A6 empujan los dedos a lo largo
    # de su eje: con poco amortiguamiento chocan con el tope y la junta queda
    # trabada (pasó con 0,5 N·s/m). Se pide al menos 5.
    for joint in urdf_root.findall('joint'):
        if joint.get('type') == 'prismatic':
            amortiguamiento = float(joint.find('dynamics').get('damping'))
            assert amortiguamiento >= 5.0, joint.get('name')
