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
Graba un ciclo de movimiento y dibuja las figuras de la documentación.

Con la simulación COMPLETA en marcha (incluye arm_commander):

    ros2 launch kr4_bringup bringup_launch.py headless:=true use_rviz:=false
    python3 scripts/figuras_ciclo.py grabar      # escribe docs/evidencia/ciclo_pid.json
    python3 scripts/figuras_ciclo.py graficar    # escribe docs/img/grafico_*.png

El ciclo: joystick en A1 (X = +1 durante 2 s), teclado en A3 (10 pulsaciones
de w), A6 (8 de e) y A5 (6 de t), y vuelta a HOME con h. Graba la referencia
que arm_commander manda al PID, la posición medida y la IMU.
"""

import json
import sys
import time

import numpy as np

RUTA = 'docs/evidencia/ciclo_pid.json'
NARANJA, AZUL, GRIS = '#EA7600', '#002F6C', '#8a8a8a'


def grabar() -> None:
    """Corre el ciclo y guarda los datos."""
    import rclpy
    from control_msgs.msg import MultiDOFCommand
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Imu, JointState, Joy

    rclpy.init()
    nodo = rclpy.create_node(
        'figuras_ciclo', parameter_overrides=[Parameter('use_sim_time', value=True)])
    datos = {'js': [], 'ref': [], 'imu': []}

    def t():
        return nodo.get_clock().now().nanoseconds * 1e-9

    contador = [0]

    def al_recibir_estado(m):
        contador[0] += 1
        if contador[0] % 10:      # /joint_states llega a 1 kHz: se guarda 1 de cada 10
            return
        d = dict(zip(m.name, m.position))
        datos['js'].append([t()] + [d[f'joint_{i}'] for i in range(1, 7)])

    nodo.create_subscription(JointState, '/joint_states', al_recibir_estado, 50)
    nodo.create_subscription(
        MultiDOFCommand, '/pid_controller/reference',
        lambda m: datos['ref'].append([t()] + list(m.values)), 50)
    nodo.create_subscription(
        Imu, '/kr4/imu',
        lambda m: datos['imu'].append([t(), m.angular_velocity.x, m.angular_velocity.y,
                                       m.angular_velocity.z, m.linear_acceleration.x,
                                       m.linear_acceleration.y,
                                       m.linear_acceleration.z]), 200)
    teclado = nodo.create_publisher(Joy, '/kr4/keyboard', 10)
    joystick = nodo.create_publisher(Joy, '/kr4/joystick', 10)

    def girar(segundos):
        fin = time.time() + segundos
        while time.time() < fin:
            rclpy.spin_once(nodo, timeout_sec=0.01)

    def girar_simulado(segundos):
        fin = t() + segundos
        while t() < fin:
            rclpy.spin_once(nodo, timeout_sec=0.02)

    def pulsar(ejes, veces):
        for _ in range(veces):
            teclado.publish(Joy(axes=ejes, buttons=[0, 0]))
            girar(0.1)

    while teclado.get_subscription_count() == 0:
        girar(0.2)
    girar(3)
    t0 = t()
    girar_simulado(2)
    inicio_joystick = t()
    while t() - inicio_joystick < 2.0:
        joystick.publish(Joy(axes=[1.0, 0.0]))
        girar(0.05)
    girar_simulado(2)
    pulsar([1.0, 0.0, 0.0, 0.0], 10)
    girar_simulado(2)
    pulsar([0.0, 0.0, 0.0, 1.0], 8)
    girar_simulado(2)
    pulsar([0.0, 0.0, 1.0, 0.0], 6)
    girar_simulado(2)
    teclado.publish(Joy(axes=[0.0] * 4, buttons=[0, 1]))
    girar_simulado(8)
    salida = {k: [[fila[0] - t0] + fila[1:] for fila in v] for k, v in datos.items()}
    with open(RUTA, 'w', encoding='utf-8') as f:
        json.dump(salida, f)
    print({k: len(v) for k, v in salida.items()}, '->', RUTA)


def graficar() -> None:
    """Dibuja la respuesta articular y la IMU a partir del JSON."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.rcParams.update({'font.size': 9, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.grid': True,
                         'grid.alpha': .25, 'figure.dpi': 150})
    d = json.load(open(RUTA, encoding='utf-8'))
    js = np.array([f for f in d['js'] if f[0] >= -1])
    ref = np.array([f for f in d['ref'] if f[0] >= -1])
    imu = np.array([f for f in d['imu'] if f[0] >= -1])

    fig, ax = plt.subplots(2, 2, figsize=(8, 4.6), sharex=True)
    paneles = [(0, 'A1 (joystick, X = +1 por 2 s)'), (2, 'A3 (teclado, 10 pulsaciones de w)'),
               (4, 'A5 (teclado, 6 pulsaciones de t)'), (5, 'A6 (teclado, 8 pulsaciones de e)')]
    errores = {}
    for a, (i, titulo) in zip(ax.ravel(), paneles):
        a.plot(ref[:, 0], np.degrees(ref[:, 1 + i]), color=AZUL, lw=1.4, label='referencia al PID')
        a.plot(js[:, 0], np.degrees(js[:, 1 + i]), color=NARANJA, lw=1.1, ls='--', label='medido')
        a.set_title(titulo, fontsize=8.5, loc='left')
        a.set_ylabel('grados')
        errores[f'A{i + 1}'] = float(np.degrees(np.max(np.abs(
            js[:, 1 + i] - np.interp(js[:, 0], ref[:, 0], ref[:, 1 + i])))))
    ax[1, 0].set_xlabel('tiempo simulado [s]')
    ax[1, 1].set_xlabel('tiempo simulado [s]')
    ax[0, 0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig('docs/img/grafico_respuesta_articular.png')
    plt.close()
    print('diferencia máxima |medido - referencia| [°]:',
          {k: round(v, 2) for k, v in errores.items()})

    fig, ax = plt.subplots(2, 1, figsize=(8, 4.4), sharex=True)
    for k, (etiqueta, color) in enumerate((('ω x', AZUL), ('ω y', GRIS), ('ω z', NARANJA))):
        ax[0].plot(imu[:, 0], imu[:, 1 + k], color=color, lw=.9, label=etiqueta)
    ax[0].set_ylabel('velocidad angular [rad/s]')
    ax[0].legend(frameon=False, ncol=3, fontsize=8)
    for k, (etiqueta, color) in enumerate((('a x', AZUL), ('a y', GRIS), ('a z', NARANJA))):
        ax[1].plot(imu[:, 0], imu[:, 4 + k], color=color, lw=.9, label=etiqueta)
    ax[1].set_ylabel('aceleración [m/s²]')
    ax[1].set_xlabel('tiempo simulado [s]')
    ax[1].legend(frameon=False, ncol=3, fontsize=8)
    fig.tight_layout()
    fig.savefig('docs/img/grafico_imu.png')
    plt.close()


if __name__ == '__main__':
    if len(sys.argv) != 2 or sys.argv[1] not in ('grabar', 'graficar'):
        sys.exit(__doc__)
    grabar() if sys.argv[1] == 'grabar' else graficar()
