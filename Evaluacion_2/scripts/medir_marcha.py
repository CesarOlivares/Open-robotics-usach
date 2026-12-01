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
Evidencia D10–D11: el robot camina a la velocidad pedida (error < 20 %).

Para cada prueba: pide una velocidad en /hexapod/cmd_vel, deja pasar el
arranque y mide durante N segundos simulados el desplazamiento y el giro
reales (odometría de referencia /hexapod/odom). También registra el torque
máximo de cada tipo de articulación y la altura mínima del cuerpo.

Uso (con la simulación corriendo y el robot de pie):
    python3 scripts/medir_marcha.py                      # todas las pruebas
    python3 scripts/medir_marcha.py --pruebas adelante giro_izq --segundos 10
"""

import argparse
import math

from comun import ALTURA_DE_PIE_MIN, in_body, stamp, yaw_of, YawAccumulator
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# nombre → (vx [m/s], vy [m/s], wz [rad/s])
PRUEBAS = {
    'adelante': (0.08, 0.0, 0.0),
    'atras': (-0.08, 0.0, 0.0),
    'lateral_izq': (0.0, 0.06, 0.0),
    'giro_izq': (0.0, 0.0, 0.4),
    'giro_der': (0.0, 0.0, -0.4),
}
ERROR_MAX = 0.20          # D11: error de velocidad aceptado
QUIETO = (0.0, 0.0, 0.0)


class Medidor(Node):
    """Publica el comando y guarda odometría y torques."""

    def __init__(self):
        """Crea publicador y suscripciones."""
        super().__init__('medir_marcha')
        self.pub = self.create_publisher(Twist, '/hexapod/cmd_vel', 10)
        self.create_subscription(Odometry, '/hexapod/odom', self.on_odom, 50)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.odom = None
        self.yaw = YawAccumulator()
        self.effort = {}
        self.zmin = math.inf
        self.record = False

    def on_odom(self, m):
        """Guarda la última pose (t, x, y, z, giro acumulado)."""
        p = m.pose.pose.position
        self.odom = (stamp(m), p.x, p.y, p.z, self.yaw.update(yaw_of(m.pose.pose.orientation)))
        if self.record:
            self.zmin = min(self.zmin, p.z)

    def on_js(self, m):
        """Guarda los torques de cada articulación mientras se registra."""
        if self.record:
            for name, e in zip(m.name, m.effort):
                self.effort.setdefault(name, []).append(abs(e))

    def send(self, vx, vy, wz):
        """Publica un Twist."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self.pub.publish(msg)

    def wait_sim(self, seconds, cmd):
        """Publica cmd a 20 Hz durante `seconds` de tiempo simulado."""
        while self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        t_end = self.odom[0] + seconds
        while self.odom[0] < t_end:
            self.send(*cmd)
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_standing(self):
        """Espera a que el robot termine de pararse."""
        while self.odom is None or self.odom[3] < ALTURA_DE_PIE_MIN:
            rclpy.spin_once(self, timeout_sec=0.1)

    def measure(self, cmd, seconds):
        """Registra `seconds` con cmd; devuelve la velocidad medida (vx, vy, wz) del cuerpo."""
        t0, x0, y0, _, yaw0 = self.odom
        self.record, self.effort, self.zmin = True, {}, math.inf
        self.wait_sim(seconds, cmd)
        self.record = False
        t1, x1, y1, _, yaw1 = self.odom
        dt = t1 - t0
        fwd, side = in_body(x1 - x0, y1 - y0, yaw0)
        return fwd / dt, side / dt, (yaw1 - yaw0) / dt


def velocity_error(cmd, meas):
    """Error relativo de la velocidad medida y el texto de pedido y medido."""
    if cmd[2] != 0.0:
        err = abs(meas[2] - cmd[2]) / abs(cmd[2])
        return err, f'wz={cmd[2]:+.3f} rad/s', f'wz={meas[2]:+.3f} rad/s'
    v_cmd = math.hypot(cmd[0], cmd[1])
    v_along = (meas[0] * cmd[0] + meas[1] * cmd[1]) / v_cmd   # componente en la dirección pedida
    err = abs(v_along - v_cmd) / v_cmd
    return err, f'v={v_cmd:.3f} m/s', f'v={v_along:.3f} m/s'


def torque_stats(effort):
    """Torque máximo y percentil 95 de coxa, fémur y tibia [N·m]."""
    peaks, p95 = [], []
    for seg in ('coxa', 'femur', 'tibia'):
        vals = sorted(v for name, lst in effort.items() if f'_{seg}_' in name for v in lst)
        peaks.append(vals[-1])
        p95.append(vals[int(0.95 * (len(vals) - 1))])
    return peaks, p95


def main():
    """Corre las pruebas e imprime la tabla de resultados."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--pruebas', nargs='+', default=list(PRUEBAS), choices=list(PRUEBAS))
    ap.add_argument('--segundos', type=float, default=10.0)
    ap.add_argument('--arranque', type=float, default=2.0)
    args = ap.parse_args()

    rclpy.init()
    n = Medidor()
    n.get_logger().info('esperando que el robot esté de pie...')
    n.wait_standing()
    n.wait_sim(2.0, QUIETO)

    print(f'\n{"prueba":12s} {"pedido":>22s} {"medido":>22s} {"error":>7s}  '
          f'{"z mín":>7s}  torque coxa/fémur/tibia [N·m]: máximo y percentil 95')
    resultados = []
    for name in args.pruebas:
        cmd = PRUEBAS[name]
        n.wait_sim(args.arranque, cmd)
        meas = n.measure(cmd, args.segundos)
        err, pedido, medido = velocity_error(cmd, meas)
        peaks, p95 = torque_stats(n.effort)
        resultados.append(err < ERROR_MAX)
        print(f'{name:12s} {pedido:>22s} {medido:>22s} {err * 100:6.1f}%  '
              f'{n.zmin * 1000:5.1f}mm  máx {peaks[0]:.2f}/{peaks[1]:.2f}/{peaks[2]:.2f}  '
              f'p95 {p95[0]:.2f}/{p95[1]:.2f}/{p95[2]:.2f}')
        n.wait_sim(2.0, QUIETO)

    print('\nD11:', 'CUMPLE' if all(resultados) else 'NO CUMPLE',
          f'(error de velocidad < {ERROR_MAX:.0%} en todas las pruebas)')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
