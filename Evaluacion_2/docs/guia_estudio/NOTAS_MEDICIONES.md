# Mediciones para la guía de estudio (29-11-2026)

Medido con `ros2 launch hexapod_bringup gazebo_launch.py headless:=true use_rviz:=false`.
Base del grafo de nodos y topics y de las demostraciones de `guia_estudio.pdf`.

## Nodos vivos (7)
/controller_manager, /gait_node, /gz_ros_control, /joint_state_broadcaster,
/legs_controller, /robot_state_publisher, /ros_gz_bridge

## Quién publica y quién se suscribe a cada topic (`ros2 topic info -v`)
| Topic | Tipo | Publica | Se suscribe |
|---|---|---|---|
| /hexapod/cmd_vel | geometry_msgs/Twist | keyboard_teleop o joy_to_twist (no estaban corriendo) | gait_node |
| /legs_controller/commands | std_msgs/Float64MultiArray | gait_node (RELIABLE) | legs_controller (BEST_EFFORT) |
| /joint_states | sensor_msgs/JointState | joint_state_broadcaster | gait_node, robot_state_publisher |
| /tf | tf2_msgs/TFMessage | robot_state_publisher, ros_gz_bridge (odom→base_link) | — |
| /tf_static | tf2_msgs/TFMessage | robot_state_publisher (TRANSIENT_LOCAL) | — |
| /robot_description | std_msgs/String | robot_state_publisher (TRANSIENT_LOCAL) | controller_manager |
| /clock | rosgraph_msgs/Clock | ros_gz_bridge | gait_node, robot_state_publisher, controller_manager, joint_state_broadcaster, legs_controller |
| /hexapod/odom, /hexapod/imu, /hexapod/camera/image, /hexapod/camera/camera_info | — | ros_gz_bridge | nadie (se usan en las pruebas) |
| /dynamic_joint_states | control_msgs/DynamicJointState | joint_state_broadcaster | — |

Topics ocultos en el diagrama: /rosout, /parameter_events, /diagnostics, /controller_manager/*, */transition_event.
La rama ESP32 → agente micro-ROS → /hexapod/joystick → joy_to_twist no se pudo observar porque no hay placa.

## Frecuencias
`ros2 topic hz` mide en tiempo de reloj, pero la simulación corrió con RTF ≈ 0,41 (factor de tiempo real, medido con /clock).
Los valores medidos en reloj fueron commands 29,7 Hz, joint_states 54,5, imu 49,9, cámara 6,8, odom 27,9 y clock 383.
Los valores nominales vienen de la configuración: gait_node 50 Hz, controller_manager 100 Hz, IMU 100 Hz, cámara 15 Hz, odometría 50 Hz, teclado 10 Hz y ESP32 20 Hz.

## Demostraciones probadas
- **D5:** `ros2 topic pub -r 10 /hexapod/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"` hace avanzar al robot (0,244 m en 15 s de reloj). Al cortar el comando se detiene: la posición no cambió en los 8 s siguientes.
- **medir_marcha.py --pruebas adelante --segundos 8:** pedido 0,080 m/s, medido 0,073 m/s (error de 8,9 %, z mínima de 107 mm). Esto coincide con el ~9 % que dice gait.yaml con K = 0,1.
- **D4:** con gait_node detenido, `ros2 topic pub --once /legs_controller/commands ... ` con los 18 ángulos de pie y `lf_femur = 0.8` dejó `lf_femur_joint = 0.800 rad`. Sin gait_node, el controlador mantiene el último comando.
  - Ángulos de pie (orden de legs_controller, por pata coxa/fémur/tibia): `[0, 0.252, -1.807] × 6`.
  - Con gait_node vivo (30-11), publicando lo mismo con `-r 10` durante 6 s: el fémur de lf midió 0,252 rad cinco veces y 0,438 una vez. Nunca llegó a 0,8, porque gait_node lo sobrescribe a 50 Hz.
- **D2 (IK en Python):** `ik((0.105, 0, -0.100))` da `[0.0, 0.252, -1.807]`; la FK lo devuelve igual. Un punto a 0,30 m lanza `UnreachableError` (rango de 0,055 a 0,175 m).
- **D3 (TripodGait con un pie a 0,08 m/s):** el pie pasa de x = 149,8 a 112,4 mm en el apoyo, sube a z = −70,4 y aterriza en x = 172,4 mm.
- **D1:** sin probar, porque necesita interfaz gráfica.

## Pendiente
- Pendiente de revisar: el comentario de controllers.yaml recomienda K = 0,5, pero el valor configurado es 0.1. La guía lo describe tal como está.
- El factor de tiempo real varió entre 0,4 y 0,6 durante la sesión: comparar /clock con el reloj del PC, porque `ros2 topic hz` mide en tiempo de reloj.

## Comandos de D4 listos para copiar
```bash
ros2 topic pub -r 10 /legs_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.8, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807]}"
```
```bash
pkill -f lib/hexapod_control/gait_node
```
```bash
ros2 topic pub --once /legs_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.8, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807, 0.0, 0.252, -1.807]}"
```

## Medido aparte (30-11)
`joy_to_twist` corriendo solo: se suscribe a /hexapod/joystick y publica en /hexapod/cmd_vel (ambos RELIABLE).
