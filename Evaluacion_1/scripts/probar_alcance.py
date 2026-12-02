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
Lleva la pinza a cada objeto de la mesa con el PID y mide si lo toca.

Con la simulación en marcha SIN arm_commander (solo Gazebo y los
controladores):

    ros2 launch kr4_bringup gazebo_launch.py headless:=true use_rviz:=false
    python3 scripts/probar_alcance.py              # los tres objetos
    python3 scripts/probar_alcance.py red_cube     # solo uno, con el desplazamiento
                                                   # del objeto tras cada punto

Para cada objeto va HOME → sobre el objeto → a la altura del objeto → sobre el
objeto → HOME. Las poses salen de cinemática inversa numérica (pinza hacia
abajo, dedos alineados con el eje Y, ver DOCUMENTACION.md, tabla 11). En cada
punto compara el ángulo medido con el pedido, y al final lee la posición de
los objetos con `gz topic`: si cambió, la pinza lo tocó.

La referencia se manda cada 50 ms durante todo el movimiento (un publicador
recién creado tarda en conectarse con el controlador) y **en rampa**: de una
pose a la siguiente los 6 ejes avanzan juntos y a la vez durante 2 s. Con un
salto brusco, cada eje llega a su ritmo (el PID de la muñeca es más rápido que
el del hombro), la pinza se inclina antes de subir y arrastra el objeto.
"""

import math
import re
import subprocess
import sys

import rclpy
from control_msgs.msg import MultiDOFCommand
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
HOME = [0.0, -90.0, 90.0, 0.0, 0.0, 0.0]          # grados
OBJETOS = {
    'red_cube': ('cubo rojo', [-15.9, -47.1, 108.4, 0, 28.7, -15.9],
                 [-15.9, -23.3, 98.7, 0, 14.6, -15.9]),
    'green_cube': ('cubo verde', [-35.0, -30.0, 80.0, 0, 37.2, -35.0],
                   [-35.0, -10.9, 63.6, 0, 37.2, -35.0]),
    'blue_cylinder': ('cilindro azul', [31.0, -45.0, 110.0, 0, 13.0, 31.0],
                      [31.0, -26.1, 103.1, 0, 13.0, 31.0]),
}
SEGUNDOS_RAMPA = 2.0
SEGUNDOS_POR_PUNTO = 4.0
TOLERANCIA_GRADOS = 1.0


def posiciones_de_objetos():
    """Posición (x, y, z) de cada objeto del mundo, leída de Gazebo."""
    salida = subprocess.run(
        ['gz', 'topic', '-e', '-t', '/world/workcell/pose/info', '-n', '1'],
        capture_output=True, text=True, timeout=30).stdout
    resultado = {}
    for bloque in salida.split('pose {'):
        for nombre in OBJETOS:
            if f'name: "{nombre}"' in bloque:
                posicion = bloque.split('position')[1]
                valores = []
                for eje in 'xyz':
                    m = re.search(eje + r': (-?[\d.e+-]+)', posicion)
                    valores.append(float(m.group(1)) if m else 0.0)
                resultado[nombre] = valores
    return resultado


def main() -> int:
    """Recorre los tres objetos y cuenta cuántos puntos y objetos fallan."""
    rclpy.init()
    nodo = rclpy.create_node(
        'probar_alcance',
        parameter_overrides=[Parameter('use_sim_time', value=True)])
    medido = {}
    nodo.create_subscription(
        JointState, '/joint_states',
        lambda m: medido.update(zip(m.name, m.position)), 50)
    pid = nodo.create_publisher(MultiDOFCommand, '/pid_controller/reference', 10)
    pinza = nodo.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)

    def ahora() -> float:
        return nodo.get_clock().now().nanoseconds * 1e-9

    actual = list(HOME)   # última referencia mandada, en grados

    def esperar(segundos, referencia=None):
        """Va a `referencia` en rampa y se queda ahí hasta cumplir `segundos`."""
        inicio = ahora()
        origen = list(actual)
        while ahora() < inicio + segundos:
            if referencia is not None:
                avance = min(1.0, (ahora() - inicio) / SEGUNDOS_RAMPA)
                actual[:] = [o + (r - o) * avance for o, r in zip(origen, referencia)]
                pid.publish(MultiDOFCommand(
                    dof_names=ARM, values=[math.radians(g) for g in actual]))
            rclpy.spin_once(nodo, timeout_sec=0.02)

    while pid.get_subscription_count() == 0 or ahora() == 0.0 or not medido:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    esperar(1.0, HOME)
    pinza.publish(Float64MultiArray(data=[0.025, 0.025]))
    antes = posiciones_de_objetos()

    puntos_mal = 0
    objetivo = sys.argv[1] if len(sys.argv) > 1 else None   # p. ej. red_cube
    for clave, (nombre, sobre, bajo) in OBJETOS.items():
        if objetivo and clave != objetivo:
            continue
        for etiqueta, pose in (('HOME', HOME), ('sobre', sobre), ('abajo', bajo),
                               ('sobre', sobre), ('HOME', HOME)):
            esperar(SEGUNDOS_POR_PUNTO, pose)
            error = max(abs(math.degrees(medido[j]) - g) for j, g in zip(ARM, pose))
            bien = error < TOLERANCIA_GRADOS
            puntos_mal += 0 if bien else 1
            mov = 1000 * math.dist(antes[clave], posiciones_de_objetos()[clave])
            print(f'{nombre:14s} {etiqueta:6s} error máximo {error:5.2f}°  '
                  f'{"OK" if bien else "BLOQUEADO":9s} objeto movido {mov:5.1f} mm')
    despues = posiciones_de_objetos()

    movidos = 0
    for clave, (nombre, _, _) in OBJETOS.items():
        if objetivo and clave != objetivo:
            continue
        desplazamiento = 1000 * math.dist(antes[clave], despues[clave])
        movidos += desplazamiento > 2.0
        print(f'{nombre:14s} desplazado {desplazamiento:6.1f} mm')
    nodo.destroy_node()
    rclpy.shutdown()
    print(f'\nPuntos fuera de tolerancia: {puntos_mal}; objetos movidos: {movidos}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
