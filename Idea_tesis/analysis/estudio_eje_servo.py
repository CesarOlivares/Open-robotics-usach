#!/usr/bin/env python3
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
Fase 1: efecto del eje desplazado del MG996R sobre el diseño actual.

El eje del servo está a 10 mm de un extremo de la planta de 40 mm, así que
la carcasa queda corrida 10 mm respecto del eje. Este script compara, para
el diseño actual (coxa 45, fémur 60, tibia 115 mm, R 80 mm, postura
d 60 / H 100 mm):
    - el modelo de la Evaluación 2 (servos centrados en su eje, medidas de hoja);
    - las cuatro orientaciones posibles de los servos del fémur y la rodilla
      con las medidas de las tapas (CAD).
Para cada caso: largos mínimos de coxa y fémur, torques en los extremos del
paso, factor de seguridad y qué restricciones fallan.

Uso (con el workspace sourceado):
    python3 analysis/estudio_eje_servo.py
"""

from dataclasses import replace
import json
import os

from hexapod_control.design_study import (Components, Design, evaluate, FEMUR_TORQUE,
                                          joint_torques, min_coxa_length,
                                          min_femur_length, Requirements, servo_extent,
                                          TIBIA_TORQUE, torque_safety)

HERE = os.path.dirname(os.path.abspath(__file__))
CURRENT = Design(L1=0.045, L2=0.060, L3=0.115, R=0.080, d=0.060, H=0.100)

# Modelo de la Evaluación 2: medidas de hoja y servos centrados en su eje
E2 = replace(Components(), servo_x=0.0407, servo_y=0.0197, servo_z=0.0429,
             femur_servo_side=0.0, tibia_servo_side=0.0,
             battery_below_base=0.045 / 2 + 0.003 + 0.022)

SIDE_NAME = {1.0: 'pie', -1.0: 'cuerpo', 0.0: 'centro'}


def cases():
    """Modelo E2 y las 4 orientaciones (lado de la carcasa del fémur y de la rodilla)."""
    yield 'E2 (centrado, hoja)', E2
    base = Components()
    for femur in (-1.0, 1.0):
        for tibia in (-1.0, 1.0):
            name = f'fémur→{SIDE_NAME[femur]}, rodilla→{SIDE_NAME[tibia]}'
            yield name, replace(base, femur_servo_side=femur, tibia_servo_side=tibia)


def analyze(comp, req=Requirements()):
    """Largos mínimos, torques y restricciones del diseño actual con estos componentes."""
    res = evaluate(CURRENT, comp, req)
    inner = joint_torques(CURRENT, CURRENT.d - req.stride / 2, -CURRENT.H, comp)
    outer = joint_torques(CURRENT, CURRENT.d + req.stride / 2, -CURRENT.H, comp)
    return {
        'L1_min_mm': min_coxa_length(comp) * 1000,
        'L2_min_mm': min_femur_length(comp) * 1000,
        'femur_extension_mm': [x * 1000 for x in servo_extent(comp, comp.femur_servo_side)],
        'rodilla_extension_mm': [x * 1000 for x in servo_extent(comp, comp.tibia_servo_side)],
        'torque_femur_interior': inner[0], 'torque_femur_exterior': outer[0],
        'torque_tibia_interior': inner[1], 'torque_tibia_exterior': outer[1],
        'torque_femur_max': res[FEMUR_TORQUE][0], 'torque_tibia_max': res[TIBIA_TORQUE][0],
        'fs_torque': torque_safety(res, comp),
        'altura_libre_mm': res['altura libre [m]'][0] * 1000,
        'servos_vecinos_mm': res['servos vecinos [m]'][0] * 1000,
        'fallan': [k for k, v in res.items() if k != 'feasible' and not v[2]],
    }


def main():
    """Imprime la tabla de comparación y la guarda en JSON."""
    out = {}
    print(f'Diseño actual: L1 {CURRENT.L1 * 1000:.0f}, L2 {CURRENT.L2 * 1000:.0f}, '
          f'L3 {CURRENT.L3 * 1000:.0f}, R {CURRENT.R * 1000:.0f} mm; '
          f'd {CURRENT.d * 1000:.0f}, H {CURRENT.H * 1000:.0f} mm\n')
    head = (f'{"caso":34s} {"L1min":>6s} {"L2min":>6s} {"τfém int":>9s} {"τfém ext":>9s} '
            f'{"τtib ext":>9s} {"FS":>5s}  fallan')
    print(head)
    print('-' * len(head))
    for name, comp in cases():
        r = analyze(comp)
        out[name] = r
        print(f'{name:34s} {r["L1_min_mm"]:6.1f} {r["L2_min_mm"]:6.1f} '
              f'{r["torque_femur_interior"]:9.4f} {r["torque_femur_exterior"]:9.4f} '
              f'{r["torque_tibia_exterior"]:9.4f} {r["fs_torque"]:5.2f}  '
              f'{", ".join(r["fallan"]) or "—"}')
    print('\nTorques en N·m (pie apoyado en el extremo interior y exterior del paso).')
    path = os.path.join(HERE, 'resultado_eje_servo.json')
    with open(path, 'w') as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    print(f'Resultados en {os.path.relpath(path)}')


if __name__ == '__main__':
    main()
