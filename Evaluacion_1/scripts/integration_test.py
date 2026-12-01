"""
Prueba de integración del control del KR 4 R600 (teclado y joystick).

Requiere la simulación en marcha:
    ros2 launch kr4_bringup bringup_launch.py

Luego, en otra terminal:
    source install/setup.bash
    python3 scripts/integration_test.py

Envía comandos como lo harían keyboard_teleop y la ESP32 (sensor_msgs/Joy),
compara las posiciones medidas en /joint_states con las esperadas y termina
con código 1 si alguna difiere.
"""
import math
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, Joy

ARM = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
JOINTS = ARM + ['gripper_left_joint']
HOME = [0.0, -math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0]
TOLERANCE = 0.05   # rad (≈ 2,9°); para la pinza, la décima parte en m

rclpy.init()
# Reloj de la simulación: arm_commander integra el joystick en tiempo
# simulado. Si el PC no alcanza el tiempo real (como un contenedor sin GPU),
# medir 2 s en el reloj del PC daría menos de 2 s de simulación.
node = rclpy.create_node(
    'fase4_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
state = {}
node.create_subscription(JointState, '/joint_states',
                         lambda m: state.update(zip(m.name, m.position)), 10)
kb = node.create_publisher(Joy, '/kr4/keyboard', 10)
js = node.create_publisher(Joy, '/kr4/joystick', 10)
failures = []


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def check(title, expected, tolerance=TOLERANCE):
    """Imprime lo medido junto a lo esperado y anota las diferencias."""
    spin(0.3)
    print(title)
    ok = True
    for joint, want in zip(JOINTS, expected):
        got = state.get(joint, float('nan'))
        flag = '' if abs(got - want) <= tolerance * (0.1 if 'gripper' in joint else 1) else '  <-- DIFERENCIA'
        ok = ok and not flag
        print(f'   {joint:20s} medido {got:+.3f}   esperado {want:+.3f}{flag}')
    if not ok:
        failures.append(title)


def key(axes, buttons=(0, 0), times=1):
    for _ in range(times):
        kb.publish(Joy(axes=list(axes), buttons=list(buttons)))
        spin(0.05)


def joystick(axes, seconds, rate=20):
    """Publica a `rate` Hz durante `seconds` segundos de tiempo SIMULADO."""
    start = node.get_clock().now()
    while (node.get_clock().now() - start).nanoseconds * 1e-9 < seconds:
        js.publish(Joy(axes=list(axes)))
        spin(1.0 / rate)


def wait_until(condition, timeout):
    end = time.time() + timeout
    while time.time() < end and not condition():
        spin(0.2)


# Esperar a que existan suscriptores (arm_commander) y datos de /joint_states
while kb.get_subscription_count() == 0 or js.get_subscription_count() == 0:
    spin(0.2)
wait_until(lambda: all(j in state for j in JOINTS), 10)
spin(2.0)
check('1) Estado inicial: HOME de KUKA, pinza cerrada', HOME + [0.0])

# Teclado: A3 +6 pasos, A4 +4, A5 +3, A6 +3 (paso = 0,05 rad) y abrir la pinza
key((1.0, 0.0, 0.0, 0.0), times=6)
key((0.0, 1.0, 0.0, 0.0), times=4)
key((0.0, 0.0, 1.0, 0.0), times=3)
key((0.0, 0.0, 0.0, 1.0), times=3)
key((0.0, 0.0, 0.0, 0.0), buttons=(1, 0))
spin(2.5)
check('2) Teclado: 6×w, 4×r, 3×t, 3×e, a → A3 +0.30, A4 +0.20, A5 +0.15, A6 +0.15, '
      'pinza 0.025',
      [0.0, HOME[1], HOME[2] + 0.30, 0.20, 0.15, 0.15, 0.025])

# Joystick: X = +1 y Y = -0.6 durante 2 s a 0,5 rad/s. Tras el último mensaje
# el watchdog deja seguir hasta 0,2 s más (joystick_timeout), según cuántos
# ciclos del nodo caigan en esa ventana: el nodo integra entre 2,0 y 2,2 s →
# A1 entre +1.00 y +1.10, A2 entre −0.60 y −0.66 respecto a HOME. Se espera
# el punto medio con tolerancia de 0.07 rad.
JOYSTICK_TOLERANCE = 0.07
joystick((1.0, -0.6), 2.0)
spin(2.0)
check('3) Joystick X=+1, Y=-0.6 por 2 s → A1 ≈ +1.05, A2 ≈ HOME − 0.63 (quieto tras soltar)',
      [1.05, HOME[1] - 0.63, HOME[2] + 0.30, 0.20, 0.15, 0.15, 0.025],
      JOYSTICK_TOLERANCE)

# Bajo la zona muerta no se mueve
joystick((0.05, 0.05), 1.5)
spin(1.0)
check('4) Joystick 0.05 (bajo zona muerta 0.1) → sin cambios',
      [1.05, HOME[1] - 0.63, HOME[2] + 0.30, 0.20, 0.15, 0.15, 0.025],
      JOYSTICK_TOLERANCE)

# Saturación en el límite blando de A3: 2.618 − 0.02
key((1.0, 0.0, 0.0, 0.0), times=100)
spin(4.0)
check('5) A3 con 100 pulsaciones → saturado en 2.598 (límite 2.618 − margen 0.02)',
      [1.05, HOME[1] - 0.63, 2.598, 0.20, 0.15, 0.15, 0.025], JOYSTICK_TOLERANCE)

# Home: vuelve a la pose de KUKA; la pinza no cambia
key((0.0, 0.0, 0.0, 0.0), buttons=(0, 1))
wait_until(lambda: all(abs(state.get(j, 9.0) - h) < 1e-2 for j, h in zip(ARM, HOME)), 40)
check('6) Home (h) → todo vuelve a (0, -90°, +90°, 0, 0, 0); la pinza no cambia',
      HOME + [0.025])

node.destroy_node()
rclpy.shutdown()
if failures:
    print(f'\nFALLÓ en {len(failures)} paso(s): {failures}')
    sys.exit(1)
print('\nTodos los pasos coinciden con lo esperado.')
