#!/usr/bin/env python3
"""
Figuras de la guía de estudio, calculadas con el código real del proyecto.

Usa kinematics.py, gait.py y robot_model.py (no necesitan ROS corriendo, solo
el workspace con source) y el URDF generado con xacro.

Uso, desde Evaluacion1_version_Hexapodo/:
    source install/setup.bash
    python3 docs/guia_estudio/figuras_guia.py
Deja los PNG en docs/guia_estudio/figures/.
"""

import math
import os
import subprocess

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from hexapod_control.gait import GaitParams, TripodGait  # noqa: E402
from hexapod_control.gait_node import smooth  # noqa: E402
from hexapod_control.joy_to_twist import shape_axis  # noqa: E402
from hexapod_control.kinematics import fk, ik  # noqa: E402
from hexapod_control.robot_model import HexapodModel, LEG_NAMES  # noqa: E402

AZUL = '#2464B0'
CELESTE = '#42A3FB'
NARANJO = '#E58503'
GRIS = '#5F6B7A'
VERDE = '#2E7D32'

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'figures')
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
XACRO = os.path.join(ROOT, 'src', 'hexapod_description', 'urdf', 'hexapod.xacro')

plt.rcParams.update({'font.size': 10, 'axes.grid': True, 'grid.alpha': 0.3,
                     'axes.spines.top': False, 'axes.spines.right': False})


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name), dpi=200)
    plt.close(fig)
    print('ok', name)


def leg_points(geom, angles):
    """Puntos (r, z) de coxa, fémur, rodilla y pie en el plano de la pata."""
    _, t2, t3 = angles
    p0 = (0.0, 0.0)
    p1 = (geom.coxa, 0.0)
    p2 = (p1[0] + geom.femur * math.cos(t2), geom.femur * math.sin(t2))
    p3 = (p2[0] + geom.tibia * math.cos(t2 + t3), p2[1] + geom.tibia * math.sin(t2 + t3))
    return [p0, p1, p2, p3]


def fig_pata(model, stand_angles):
    """Vista lateral de una pata en la postura de pie, con FK e IK."""
    geom = model.legs[0].geom
    pts = [(x * 1000, z * 1000) for x, z in leg_points(geom, stand_angles[0:3])]
    t2, t3 = stand_angles[1], stand_angles[2]
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.4))

    ax = axs[0]
    ax.set_title('FK: de los ángulos al pie')
    for (a, b), c, lab in zip(zip(pts, pts[1:]), (GRIS, AZUL, NARANJO),
                              (f'coxa L1 = {geom.coxa*1000:.0f}', f'fémur L2 = {geom.femur*1000:.0f}',
                               f'tibia L3 = {geom.tibia*1000:.0f}')):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=c, lw=6, solid_capstyle='round', label=lab + ' mm')
    ax.plot(*zip(*pts), 'o', color='k', ms=5)
    ax.axhline(0, color=GRIS, lw=0.8, ls='--')
    ax.annotate(f'θ2 = {math.degrees(t2):.1f}°', pts[1], xytext=(pts[1][0] + 8, pts[1][1] - 18), color=AZUL)
    ax.annotate(f'θ3 = {math.degrees(t3):.1f}°\n(respecto del fémur)', pts[2],
                xytext=(pts[2][0] - 70, pts[2][1] - 45), color=NARANJO)
    ax.annotate(f'pie ({pts[3][0]:.0f}, {pts[3][1]:.0f}) mm', pts[3], xytext=(pts[3][0] - 75, pts[3][1] - 5))
    ax.set_xlabel('r: distancia horizontal desde el eje de la coxa [mm]')
    ax.set_ylabel('z [mm]')
    ax.axis('equal')
    ax.legend(loc='lower left', fontsize=8)

    ax = axs[1]
    ax.set_title('IK: el triángulo fémur–tibia–pie')
    p1, p2, p3 = pts[1], pts[2], pts[3]
    ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=AZUL, lw=5, solid_capstyle='round')
    ax.plot([p2[0], p3[0]], [p2[1], p3[1]], color=NARANJO, lw=5, solid_capstyle='round')
    ax.plot([p1[0], p3[0]], [p1[1], p3[1]], color=VERDE, lw=1.8, ls='--')
    ax.plot([p1[0], p3[0]], [p1[1], p1[1]], color=GRIS, lw=1)
    ax.plot([p3[0], p3[0]], [p1[1], p3[1]], color=GRIS, lw=1)
    ax.text((p1[0] + p3[0]) / 2, p1[1] - 9, 'ρ', color=GRIS, ha='center', fontsize=12)
    ax.text(p3[0] + 3, (p1[1] + p3[1]) / 2, 'z', color=GRIS, fontsize=12)
    ax.text((p1[0] + p3[0]) / 2 - 18, (p1[1] + p3[1]) / 2 - 8, 'D', color=VERDE, fontsize=13)
    ax.text((p1[0] + p2[0]) / 2 - 4, (p1[1] + p2[1]) / 2 + 6, 'L2', color=AZUL, fontsize=11)
    ax.text((p2[0] + p3[0]) / 2 + 4, (p2[1] + p3[1]) / 2, 'L3', color=NARANJO, fontsize=11)
    ax.plot(*zip(p1, p2, p3), 'o', color='k', ms=5)
    ax.set_xlabel('[mm]')
    ax.axis('equal')
    save(fig, 'fig_pata_fk_ik.png')


def fig_vista_superior(model, stand_feet):
    """Cuerpo visto desde arriba: montaje de las patas, grupos y triángulos de apoyo."""
    fig, ax = plt.subplots(figsize=(6.2, 6.2))
    hexagon = [(model.legs[i].x * 1000, model.legs[i].y * 1000) for i in (0, 1, 2, 5, 4, 3, 0)]
    ax.fill(*zip(*hexagon), color=CELESTE, alpha=0.15)
    ax.plot(*zip(*hexagon), color=CELESTE)
    group_a = ('lf', 'rm', 'lr')
    for leg, foot in zip(model.legs, stand_feet):
        c = AZUL if leg.name in group_a else NARANJO
        ax.plot([leg.x * 1000, foot[0] * 1000], [leg.y * 1000, foot[1] * 1000], color=c, lw=4)
        ax.plot(foot[0] * 1000, foot[1] * 1000, 'o', color=c, ms=9)
        ax.text(foot[0] * 1000 * 1.12, foot[1] * 1000 * 1.12, leg.name, ha='center', va='center',
                fontweight='bold', color=c)
        ax.text(leg.x * 1000 * 1.0 + 14 * math.cos(leg.angle + 1.2), leg.y * 1000 + 14 * math.sin(leg.angle + 1.2), f'{math.degrees(leg.angle):+.0f}°',
                ha='center', va='center', fontsize=8, color=GRIS)
    for names, c in ((group_a, AZUL), (('rf', 'lm', 'rr'), NARANJO)):
        tri = [stand_feet[LEG_NAMES.index(n)] for n in names]
        tri = [(p[0] * 1000, p[1] * 1000) for p in tri + tri[:1]]
        ax.plot(*zip(*tri), color=c, ls=':', lw=1.5)
    ax.annotate('', xy=(60, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='k', lw=1.5))
    ax.annotate('', xy=(0, 60), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='k', lw=1.5))
    ax.text(64, -8, 'x (adelante)', fontsize=9)
    ax.text(4, 64, 'y (izquierda)', fontsize=9)
    ax.plot(0, 0, 'k+', ms=12)
    ax.set_title('Vista superior en la postura de pie\nazul: grupo A (lf, rm, lr) · naranjo: grupo B (rf, lm, rr)')
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('y [mm]')
    ax.axis('equal')
    save(fig, 'fig_vista_superior.png')


def fig_marcha(stand_feet):
    """Diagrama de tiempos de las 6 patas y trayectoria del pie lf, con TripodGait real."""
    params = GaitParams()
    gait = TripodGait(LEG_NAMES, stand_feet, params)
    dt, v = 0.02, (0.08, 0.0)
    times, feet, stance = [], [], []
    for k in range(int(3.0 / dt)):
        f = gait.update(dt, v, 0.0)
        times.append((k + 1) * dt)
        feet.append(f[0])
        stance.append([gait.in_stance(i) for i in range(6)])

    fig, axs = plt.subplots(3, 1, figsize=(10, 8.2), gridspec_kw={'height_ratios': [1.1, 1, 1.1]})
    ax = axs[0]
    order = ('lf', 'rm', 'lr', 'rf', 'lm', 'rr')
    for row, name in enumerate(order):
        i = LEG_NAMES.index(name)
        c = AZUL if name in ('lf', 'rm', 'lr') else NARANJO
        for t, s in zip(times, stance):
            if s[i]:
                ax.barh(5 - row, dt, left=t - dt, color=c, height=0.6, linewidth=0)
    for t, s in zip(times, stance):
        if all(s):
            ax.axvspan(t - dt, t, color=VERDE, alpha=0.12, lw=0)
    ax.set_yticks(range(6))
    ax.set_yticklabels(reversed(order))
    ax.set_xlim(0, 3)
    ax.grid(False)
    ax.set_title('Barra = pata apoyada (β = 0,6, T = 1 s). Franjas verdes: las 6 patas apoyadas')

    home = stand_feet[0]
    x = [(f[0] - home[0]) * 1000 for f in feet]
    z = [(f[2] - home[2]) * 1000 for f in feet]
    ax = axs[1]
    ax.plot(times, x, color=AZUL, lw=2, label='x del pie lf respecto de su posición neutra')
    ax.plot(times, z, color=NARANJO, lw=2, label='altura del pie lf')
    ax.set_xlim(0, 3)
    ax.set_ylabel('[mm]')
    ax.set_xlabel('tiempo [s]')
    ax.legend(fontsize=8, loc='upper right')
    ax.set_title('Pie lf con v = 0,08 m/s (incluye la rampa de aceleración del inicio)')

    ax = axs[2]
    # Solo desde t = 1 s: el primer paso parte de la posición neutra y es más largo
    steady = [k for k, t in enumerate(times) if t >= 1.0]
    x = [x[k] for k in steady]
    z = [z[k] for k in steady]
    stance = [stance[k] for k in steady]
    ax.plot(x, z, color=GRIS, lw=1)
    sx = [a for a, s in zip(x, stance) if s[0]]
    sz = [b for b, s in zip(z, stance) if s[0]]
    fx = [a for a, s in zip(x, stance) if not s[0]]
    fz = [b for b, s in zip(z, stance) if not s[0]]
    ax.plot(sx, sz, '.', color=AZUL, ms=4, label='apoyo: el pie retrocede respecto del cuerpo')
    ax.plot(fx, fz, '.', color=NARANJO, ms=4, label='vuelo: el pie vuelve adelante por un arco')
    ax.set_xlabel('x respecto de la posición neutra [mm]')
    ax.set_ylabel('z [mm]')
    ax.legend(fontsize=8, loc='upper left')
    ax.set_title('El mismo pie visto de lado, en el marco del cuerpo (desde t = 1 s)')
    save(fig, 'fig_marcha.png')


def fig_suave():
    """Perfil s(t) = (1 − cos πt)/2 y su velocidad, contra una rampa lineal."""
    ts = [i / 200 for i in range(201)]
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    axs[0].plot(ts, [smooth(t) for t in ts], color=AZUL, lw=2, label='s(t) = (1 − cos πt)/2')
    axs[0].plot(ts, ts, color=GRIS, ls='--', label='lineal: s(t) = t')
    axs[0].set_title('Avance de la interpolación')
    axs[0].set_xlabel('t (fracción del tiempo de la fase)')
    axs[0].legend(fontsize=8)
    axs[1].plot(ts, [math.pi / 2 * math.sin(math.pi * t) for t in ts], color=AZUL, lw=2,
                label='ds/dt = (π/2) sin πt')
    axs[1].plot([0, 0, 1, 1], [0, 1, 1, 0], color=GRIS, ls='--', label='lineal: salta de 0 a 1')
    axs[1].set_title('Velocidad: parte y termina en 0')
    axs[1].set_xlabel('t')
    axs[1].legend(fontsize=8)
    save(fig, 'fig_perfil_suave.png')


def fig_frecuencias():
    """Cuándo actúa cada pieza en 0,2 s: teclado 10 Hz, gait_node 50 Hz, controller_manager 100 Hz."""
    fig, ax = plt.subplots(figsize=(10, 2.8))
    rows = (('controller_manager\n100 Hz', 0.01, GRIS), ('gait_node (timer)\n50 Hz', 0.02, AZUL),
            ('keyboard_teleop\n10 Hz', 0.1, NARANJO))
    for y, (label, period, c) in enumerate(rows):
        ts = [k * period for k in range(int(0.2 / period) + 1)]
        ax.vlines(ts, y - 0.3, y + 0.3, color=c, lw=2)
        ax.text(-0.004, y, label, ha='right', va='center', fontsize=9)
    ax.set_yticks([])
    ax.set_xlim(-0.002, 0.202)
    ax.set_xlabel('tiempo [s]')
    ax.grid(False)
    ax.spines['left'].set_visible(False)
    ax.set_title('Cada raya es una ejecución. Entre dos Twist del teclado, gait_node publica 5 veces')
    save(fig, 'fig_frecuencias.png')


def fig_joystick():
    """Zona muerta + expo de joy_to_twist con los valores por defecto."""
    xs = [-1 + i / 200 for i in range(401)]
    fig, ax = plt.subplots(figsize=(6, 3.6))
    ax.plot(xs, xs, color=GRIS, ls='--', label='sin procesar')
    ax.plot(xs, [shape_axis(x, 0.08, 0.0) for x in xs], color=CELESTE, lw=1.5, label='solo zona muerta (d = 0,08)')
    ax.plot(xs, [shape_axis(x, 0.08, 0.5) for x in xs], color=AZUL, lw=2.2, label='zona muerta + expo (e = 0,5)')
    ax.set_xlabel('palanca (eje en [−1, 1])')
    ax.set_ylabel('fracción de la velocidad máxima')
    ax.legend(fontsize=8)
    save(fig, 'fig_joystick.png')


def main():
    os.makedirs(OUT, exist_ok=True)
    urdf = subprocess.run(['xacro', XACRO], capture_output=True, text=True, check=True).stdout
    model = HexapodModel(urdf)
    l1 = model.legs[0].geom.coxa
    stand_feet = model.neutral_feet(l1 + 0.060, 0.100)    # gait.yaml: stand_radial, stand_height
    stand_angles = model.joint_angles(stand_feet)
    # Comprobación: la FK de los ángulos devuelve el pie pedido (en el marco de la pata)
    p = fk(model.legs[0].geom, stand_angles[0:3])
    assert math.dist(p, model.legs[0].body_to_leg(stand_feet[0])) < 1e-9
    assert ik(model.legs[0].geom, p)
    fig_pata(model, stand_angles)
    fig_vista_superior(model, stand_feet)
    fig_marcha(stand_feet)
    fig_suave()
    fig_frecuencias()
    fig_joystick()


if __name__ == '__main__':
    main()
