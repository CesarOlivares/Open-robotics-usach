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
Respuesta al escalón de cada eje del brazo.

Con la simulación en marcha SIN arm_commander (solo Gazebo y los
controladores):

    ros2 launch kr4_bringup gazebo_launch.py headless:=true use_rviz:=false

manda, eje por eje, un escalón desde HOME, graba /joint_states y calcula:

    sobrepaso      cuánto se pasa del objetivo, en % del escalón
    asentamiento   desde el escalón hasta quedar dentro de la banda de ±2 %
                   del escalón y no volver a salir
    error final    |objetivo − medido| al final de la ventana, en grados
    subida         tiempo para llegar del 10 % al 90 % del escalón

Todo se mide en tiempo simulado (use_sim_time), igual que el resto del
proyecto. La referencia se manda con --modo:

    posicion   /arm_controller/commands, Float64MultiArray con 6 ángulos
               (control por posición: la entrega original; ya no existe tras
               el cambio a PID, queda para la comparación)
    pid        /pid_controller/reference, MultiDOFCommand con 6 ángulos
               (control PID por esfuerzo)

--pose elige desde dónde parte el escalón: home (por defecto) o estirado, el
peor caso de gravedad (todo en 0).

Uso:
    python3 scripts/prueba_escalon.py --salida docs/evidencia/escalon_posicion.json
    python3 scripts/prueba_escalon.py --modo pid --pose estirado
    python3 scripts/prueba_escalon.py --escalon 0.2 --ventana 3.0
"""

import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from control_msgs.msg import MultiDOFCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
HOME = [0.0, -math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0]


class PruebaEscalon:
    """Manda escalones, graba la respuesta y calcula las métricas."""

    def __init__(self, modo: str, base, con_velocidad: bool = False) -> None:
        self.modo = modo
        self.con_velocidad = con_velocidad
        self.base = list(base)
        rclpy.init()
        self.node = rclpy.create_node(
            'prueba_escalon',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.muestras = []   # (t, [6 posiciones])
        self.grabando = False
        self.node.create_subscription(JointState, '/joint_states', self.al_recibir, 50)
        if modo == 'posicion':
            self.publicador = self.node.create_publisher(
                Float64MultiArray, '/arm_controller/commands', 10)
        else:
            self.publicador = self.node.create_publisher(
                MultiDOFCommand, '/pid_controller/reference', 10)

    def ahora(self) -> float:
        """Tiempo simulado en segundos."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def al_recibir(self, msg: JointState) -> None:
        """Guarda las posiciones de los 6 ejes mientras se graba."""
        if not self.grabando:
            return
        posiciones = dict(zip(msg.name, msg.position))
        if all(j in posiciones for j in ARM):
            self.muestras.append((self.ahora(), [posiciones[j] for j in ARM]))

    def esperar(self, segundos: float) -> None:
        """Gira ROS durante `segundos` de tiempo simulado."""
        fin = self.ahora() + segundos
        while self.ahora() < fin:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def mandar(self, angulos) -> None:
        """Publica los 6 ángulos de referencia."""
        if self.modo == 'posicion':
            self.publicador.publish(Float64MultiArray(data=list(angulos)))
            return
        msg = MultiDOFCommand()
        msg.dof_names = ARM
        msg.values = list(angulos)
        if self.con_velocidad:
            msg.values_dot = [0.0] * len(ARM)   # velocidad de referencia: 0
        self.publicador.publish(msg)

    def esperar_listo(self) -> None:
        """Espera /joint_states, reloj de simulación y al controlador."""
        while not self.muestras_vistas() or self.publicador.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.esperar(1.0)

    def muestras_vistas(self) -> bool:
        self.grabando = True
        rclpy.spin_once(self.node, timeout_sec=0.1)
        return len(self.muestras) > 0 and self.ahora() > 0.0

    def escalon(self, eje: int, tamano: float, ventana: float) -> dict:
        """Escalón en un eje desde HOME; vuelve a HOME al terminar."""
        self.mandar(self.base)
        self.esperar(max(3.0, ventana))
        self.muestras.clear()
        t0 = self.ahora()
        objetivo = list(self.base)
        objetivo[eje] += tamano
        self.mandar(objetivo)
        self.esperar(ventana)
        datos = [(t - t0, q[eje]) for t, q in self.muestras if t >= t0]
        self.mandar(self.base)
        self.esperar(ventana)
        self.curva = datos
        return metricas(datos, self.base[eje], objetivo[eje])

    def cerrar(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()


def metricas(datos, inicio: float, objetivo: float) -> dict:
    """
    Calcula las métricas de una respuesta al escalón.

    `datos` es una lista de (tiempo desde el escalón, posición).
    """
    t = np.array([d[0] for d in datos])
    q = np.array([d[1] for d in datos])
    escalon = objetivo - inicio
    avance = (q - inicio) / escalon          # 0 al partir, 1 al llegar
    banda = 0.02
    fuera = np.where(np.abs(avance - 1.0) > banda)[0]
    asentamiento = float(t[fuera[-1]]) if len(fuera) else 0.0
    if len(fuera) and fuera[-1] == len(t) - 1:
        asentamiento = float('nan')           # nunca se asentó en la ventana
    def cruce(nivel):
        i = np.where(avance >= nivel)[0]
        return float(t[i[0]]) if len(i) else float('nan')
    return {
        'escalon_rad': float(escalon),
        'sobrepaso_pct': float(max(0.0, (avance.max() - 1.0) * 100)),
        'asentamiento_s': asentamiento,
        'error_final_grados': float(abs(math.degrees(objetivo - q[-20:].mean()))),
        'subida_10_90_s': cruce(0.9) - cruce(0.1),
        'muestras': int(len(t)),
    }


def main() -> int:
    """Corre los 6 escalones y guarda el resultado."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--modo', default='posicion', choices=['posicion', 'pid'])
    ap.add_argument('--pose', default='home', choices=['home', 'estirado'])
    ap.add_argument('--velocidad', action='store_true',
                    help='manda también la velocidad de referencia (PID con posición y velocidad)')
    ap.add_argument('--escalon', type=float, default=0.2, help='tamaño [rad]')
    ap.add_argument('--ventana', type=float, default=3.0, help='segundos simulados')
    ap.add_argument('--salida', default='', help='archivo JSON de salida')
    args = ap.parse_args()

    prueba = PruebaEscalon(args.modo, HOME if args.pose == 'home' else [0.0] * 6,
                           args.velocidad)
    prueba.esperar_listo()
    resultado = {}
    curvas = {}
    for eje, nombre in enumerate(ARM):
        resultado[nombre] = prueba.escalon(eje, args.escalon, args.ventana)
        curvas[nombre] = [[round(t, 4), round(q, 6)] for t, q in prueba.curva]
        m = resultado[nombre]
        print(f'A{eje + 1}: sobrepaso {m["sobrepaso_pct"]:5.1f} %  '
              f'asentamiento {m["asentamiento_s"]:5.2f} s  '
              f'error final {m["error_final_grados"]:5.2f}°  '
              f'subida {m["subida_10_90_s"]:5.2f} s')
    prueba.cerrar()
    if args.salida:
        with open(args.salida, 'w', encoding='utf-8') as f:
            json.dump({'modo': args.modo, 'pose': args.pose,
                       'fecha': time.strftime('%Y-%m-%d'),
                       'escalon_rad': args.escalon, 'ejes': resultado,
                       'curvas': curvas}, f,
                      indent=2, ensure_ascii=False)
        print(f'Guardado en {args.salida}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
