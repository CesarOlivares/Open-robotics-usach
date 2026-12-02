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

"""Pruebas del estudio de dimensiones (E8)."""

from dataclasses import replace
import math

from hexapod_control.description import load_params
from hexapod_control.design_study import (CLEARANCE, Components, Design, evaluate,
                                          FEMUR_TORQUE, foot_load, hexagon_contains,
                                          joint_torques, min_body_radius,
                                          min_coxa_length, min_femur_length,
                                          servo_extent, torque_safety)
import pytest

# Servos centrados en su eje, como en la Evaluación 2 (validación de E4)
CENTRADO = replace(Components(), femur_servo_side=0.0, tibia_servo_side=0.0)


def test_modelo_de_torque_igual_a_gazebo():
    """Con la geometría de partida, el modelo da lo que midió Gazebo en E4 (3 patas)."""
    f, t = joint_torques(Design(0.045, 0.080, 0.120, 0.100, 0.070, 0.090), 0.070, -0.090,
                         CENTRADO)
    assert f == pytest.approx(0.375, abs=0.003)
    assert t == pytest.approx(0.025, abs=0.003)


def test_carga_por_pie():
    """F = M g / 3 con la masa del modelo."""
    assert foot_load(Components()) == pytest.approx(1.876 * 9.81 / 3)


def test_hexagono():
    """El hexágono tiene el lado plano al frente: (apotema, 0) está en el borde."""
    assert hexagon_contains(0.1, 0.0999, 0.0)
    assert not hexagon_contains(0.1, 0.1001, 0.0)
    assert hexagon_contains(0.1, 0.0, 0.1 / math.cos(math.radians(30)) - 1e-4)


def test_empaque():
    """L1 y R mínimos salen de las medidas reales (servo, placa, batería, PCA)."""
    c = Components()
    toward_body = 0.010 if c.femur_servo_side > 0 else 0.030
    assert min_coxa_length(c) == pytest.approx(0.015 + toward_body + 0.005)
    assert 0.075 < min_body_radius() < 0.085


def test_diseno_de_partida_no_cumple():
    """El diseño de E0–E7 pasa el torque de diseño del fémur y le falta altura libre."""
    r = evaluate(Design(0.045, 0.080, 0.120, 0.100, 0.070, 0.090))
    assert not r[FEMUR_TORQUE][2]
    assert not r[CLEARANCE][2]


def test_modelo_actual_cumple_todo():
    """Las medidas de hexapod_params.xacro y la postura de gait.yaml cumplen todo."""
    p = load_params()
    d = Design(p['coxa_length'], p['femur_length'], p['tibia_length'], p['body_radius'],
               0.060, 0.100)
    r = evaluate(d)
    fallas = [k for k, v in r.items() if k != 'feasible' and not v[2]]
    assert r['feasible'], f'no cumple: {fallas}'
    assert torque_safety(r) >= 2.0


def test_eje_del_servo_a_10_mm_de_un_extremo():
    """Con las tapas (40 mm, eje a 10 mm), la carcasa mide 10 mm a un lado y 30 al otro."""
    c = Components()
    assert servo_extent(c, 1.0) == pytest.approx((0.010, 0.030))
    assert servo_extent(c, -1.0) == pytest.approx((0.030, 0.010))
    assert servo_extent(c, 0.0) == pytest.approx((0.020, 0.020))


@pytest.mark.parametrize('femur, tibia, l2_min', [
    (1.0, 1.0, 0.045), (-1.0, -1.0, 0.045), (-1.0, 1.0, 0.025), (1.0, -1.0, 0.065)])
def test_fémur_mínimo_según_orientación(femur, tibia, l2_min):
    """Carcasas enfrentadas (fémur hacia el pie, rodilla hacia el cuerpo) piden 60 mm + holgura."""
    c = replace(Components(), femur_servo_side=femur, tibia_servo_side=tibia)
    assert min_femur_length(c) == pytest.approx(l2_min)


def test_desfase_cambia_poco_el_torque():
    """El servo de la rodilla corrido 10 mm cambia el torque del fémur en ~5 mN·m (1 %)."""
    d = Design(0.045, 0.060, 0.115, 0.080, 0.060, 0.100)
    base = joint_torques(d, 0.090, -0.100, CENTRADO)[0]
    for side in (-1.0, 1.0):
        comp = replace(CENTRADO, tibia_servo_side=side)
        assert abs(joint_torques(d, 0.090, -0.100, comp)[0] - base) < 0.007


def test_lados_del_servo_iguales_en_urdf_y_estudio():
    """hexapod_params.xacro y Components usan la misma orientación y medidas de servo."""
    p, c = load_params(), Components()
    assert p['femur_servo_side'] == c.femur_servo_side
    assert p['tibia_servo_side'] == c.tibia_servo_side
    for name in ('servo_x', 'servo_y', 'servo_z', 'servo_shaft_offset'):
        assert p[name] == pytest.approx(getattr(c, name)), name
    assert c.battery_below_base == pytest.approx(
        p['body_plate_gap'] / 2 + p['body_plate_thick'] + p['battery_z'])
