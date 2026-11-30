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
Evidencia D15: el joystick (simulado) mueve al hexápodo con control suave.

Hace lo mismo que hará la ESP32: publica sensor_msgs/Joy en /hexapod/joystick
a 20 Hz. Mueve la palanca de a poco (eje Y de 0 a 1 en `--segundos`), la
mantiene al tope y la suelta. Registra:
    - la posición de la palanca,
    - la velocidad que pide joy_to_twist (/hexapod/cmd_vel),
    - la velocidad real del cuerpo (odometría de referencia, media móvil de
      un ciclo de marcha para quitar el vaivén de cada paso).
Guarda el gráfico en docs/img/joystick_gradiente.png.

Uso (con bringup_launch.py corriendo, que incluye joy_to_twist):
    python3 scripts/probar_joystick.py
"""

import argparse
import math
import os

from comun import ALTURA_DE_PIE_MIN, stamp
from geometry_msgs.msg import Twist
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Joy  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img',
                   'joystick_gradiente.png')


PUBLISH_PERIOD = 0.05   # [s] 20 Hz, como la ESP32
VENTANA = 1.0           # [s] un ciclo de marcha: ventana para la velocidad real


class Prueba(Node):
    """Joystick simulado + registro."""

    def __init__(self):
        """Publicador del joystick y suscripciones."""
        super().__init__('probar_joystick')
        self.pub = self.create_publisher(Joy, '/hexapod/joystick', 10)
        self.cmd = 0.0
        self.odom = None
        self.create_subscription(Twist, '/hexapod/cmd_vel',
                                 lambda m: setattr(self, 'cmd', m.linear.x), 10)
        self.create_subscription(Odometry, '/hexapod/odom',
                                 lambda m: setattr(self, 'odom', m), 50)

    def t(self):
        """Tiempo simulado."""
        return stamp(self.odom)

    def publish_stick(self, y):
        """Publica la palanca con el eje Y en `y` y el botón suelto."""
        self.pub.publish(Joy(axes=[0.0, y], buttons=[0]))


def stick_profile(t, rise, hold):
    """Posición de la palanca: sube de 0 a 1 en `rise` s, se queda `hold` s y se suelta."""
    if 0.0 <= t < rise:
        return t / rise
    if rise <= t < rise + hold:
        return 1.0
    return 0.0


def record(n, rise, hold, rest):
    """Mueve la palanca según el perfil y registra (t, palanca, v pedida, x, y)."""
    t0 = n.t() + 1.0
    rows = []
    next_pub = 0.0
    while n.t() < t0 + rise + hold + rest:
        rclpy.spin_once(n, timeout_sec=0.01)
        t = n.t() - t0
        y = stick_profile(t, rise, hold)
        if n.t() >= next_pub:
            n.publish_stick(y)
            next_pub = n.t() + PUBLISH_PERIOD
        p = n.odom.pose.pose.position
        rows.append((t, y, n.cmd, p.x, p.y))
    a = np.array(rows)
    return a[a[:, 0] >= 0]


def window_velocity(t, x):
    """Velocidad real: avance en una ventana de un ciclo de marcha (NaN al inicio)."""
    v = np.full_like(t, np.nan)
    j = 0
    for i in range(len(t)):
        while t[i] - t[j] > VENTANA:
            j += 1
        if t[i] - t[j] > 0.9 * VENTANA:
            v[i] = (x[i] - x[j]) / (t[i] - t[j])
    return v


def plot(a, v):
    """Gráfico palanca, velocidad pedida y velocidad real."""
    fig, ax1 = plt.subplots(figsize=(10, 4.8))
    ax1.plot(a[:, 0], a[:, 1], color='#9EA3AB', lw=1.5, label='palanca (eje Y, 0 a 1)')
    ax1.set_ylabel('posición de la palanca')
    ax1.set_xlabel('tiempo [s]')
    ax2 = ax1.twinx()
    ax2.plot(a[:, 0], a[:, 2] * 100, color='#EA7600', lw=2,
             label='velocidad pedida (joy_to_twist)')
    ax2.plot(a[:, 0] - VENTANA / 2, v * 100, color='#002F6C', lw=2,
             label='velocidad real (media de 1 ciclo)')
    ax2.set_ylabel('velocidad de avance [cm/s]')
    ax2.set_ylim(-3, 11)
    ax1.set_ylim(-0.3, 1.1)
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc='upper left', fontsize=9)
    ax1.grid(alpha=0.25)
    ax1.set_title('Joystick → velocidad del hexápodo: zona muerta 8 %, curva expo 0,5',
                  color='#002F6C')
    fig.tight_layout()
    fig.savefig(OUT, dpi=150)


def report(a, v, rise, hold):
    """Imprime avance, velocidad con la palanca al tope y retroceso al soltar."""
    t, x = a[:, 0], a[:, 3]
    at_top = (t > rise + 2) & (t < rise + hold)
    total = math.hypot(a[-1, 3] - a[0, 3], a[-1, 4] - a[0, 4])
    print(f'avance total: {total * 100:.1f} cm')
    print(f'palanca al tope: pedido {a[at_top, 2].mean() * 100:.2f} cm/s, '
          f'real {np.nanmean(v[at_top]) * 100:.2f} cm/s')
    after = t > rise + hold
    x_rel = x[after][np.argmax(a[after, 2] < 1e-6):]
    back = (x_rel.max() - x_rel[-1]) * 100 if len(x_rel) else 0.0
    print(f'palanca suelta: pedido {a[-1, 2] * 100:.2f} cm/s; tras soltar el cuerpo '
          f'retrocede {back:.2f} cm mientras los pies vuelven a su lugar')
    print(f'gráfico: {os.path.abspath(OUT)}')
    print('D15:', 'CUMPLE' if total > 0.3 and abs(a[-1, 2]) < 1e-6 else 'NO CUMPLE')


def main():
    """Barrido de la palanca y gráfico."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--segundos', type=float, default=20.0, help='duración de la subida')
    args = ap.parse_args()
    rise, hold, rest = args.segundos, 6.0, 4.0

    rclpy.init()
    n = Prueba()
    while n.odom is None or n.odom.pose.pose.position.z < ALTURA_DE_PIE_MIN:
        rclpy.spin_once(n, timeout_sec=0.1)
    a = record(n, rise, hold, rest)
    v = window_velocity(a[:, 0], a[:, 3])
    plot(a, v)
    report(a, v, rise, hold)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
