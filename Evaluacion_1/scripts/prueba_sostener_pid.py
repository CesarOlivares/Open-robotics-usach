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
Comprueba que el PID sostiene el brazo contra la gravedad.

Con la simulación en marcha (gazebo_launch.py, sin arm_commander):

    python3 scripts/prueba_sostener_pid.py home      # HOME durante 60 s
    python3 scripts/prueba_sostener_pid.py home_sin_ref  # recién lanzado, sin mandar referencia
    python3 scripts/prueba_sostener_pid.py estirado  # brazo estirado, 20 s

Imprime el error medio de cada eje en los últimos 5 s y el desvío máximo de
toda la ventana, en grados. La referencia se publica por /pid_controller/reference
durante 3 s: un publicador recién creado tarda en conectarse con el
controlador y los primeros mensajes se pierden.
"""
import math, sys, rclpy, numpy as np
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from control_msgs.msg import MultiDOFCommand
ARM=['joint_1','joint_2','joint_3','joint_4','joint_5','joint_6']
HOME=[0,-math.pi/2,math.pi/2,0,0,0]
rclpy.init(); n=rclpy.create_node('hold',parameter_overrides=[Parameter('use_sim_time',value=True)])
pub=n.create_publisher(MultiDOFCommand,'/pid_controller/reference',10)
rows=[]
def cb(m):
    d=dict(zip(m.name,m.position)); rows.append([n.get_clock().now().nanoseconds*1e-9]+[d[j] for j in ARM])
n.create_subscription(JointState,'/joint_states',cb,50)
def now(): return n.get_clock().now().nanoseconds*1e-9
def spin(sec):
    end=now()+sec
    while now()<end: rclpy.spin_once(n,timeout_sec=0.02)
def ref(v):
    m=MultiDOFCommand(); m.dof_names=ARM; m.values=list(v); pub.publish(m)
while now()==0: rclpy.spin_once(n,timeout_sec=0.1)
def fase(nombre,objetivo,dur,publicar=True,asentar=0.0):
    rows.clear()
    if publicar:
        for _ in range(60): ref(objetivo); spin(0.05)
    if asentar:
        spin(asentar); rows.clear()
    spin(dur)
    a=np.array(rows); t=a[:,0]; q=a[:,1:]
    tail=q[t>t[-1]-5]
    print(f'{nombre}: {len(a)} muestras; error medio últimos 5 s [°] ' + ' '.join(f'A{i+1}:{math.degrees(abs(tail[:,i].mean()-objetivo[i])):.3f}' for i in range(6)) + '; desvío máximo en toda la ventana [°] ' + ' '.join(f'{math.degrees(np.abs(q[:,i]-objetivo[i]).max()):.2f}' for i in range(6)))
mode=sys.argv[1]
if mode=='home': fase('HOME 60 s (tras mandar la referencia HOME y esperar 5 s)',HOME,60,asentar=5)
elif mode=='home_sin_ref': fase('HOME 60 s (sin tocar la referencia: recién lanzado)',HOME,60,publicar=False)
else: fase('estirado (todo en 0), 20 s',[0]*6,20,asentar=5)
