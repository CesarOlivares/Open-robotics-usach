# KUKA KR 4 R600 simulado con ROS 2

Simulación en **ROS 2 Jazzy y Gazebo Harmonic** del brazo industrial KUKA KR 4 R600, sobre su pedestal y junto a su controlador KR C5 micro. Se maneja con teclado y con un joystick conectado a una ESP32 por micro-ROS. Evaluación 1 de *Open Robotics* (USACH, 2° semestre 2026), de Cesar Olivares Lavalovich.

La pauta pedía un robot real de la industria sobre su plataforma. KUKA publica el URDF de este robot, sin pedestal, herramienta ni sensores. Este proyecto usa **solo ese URDF**, sin modificarlo, para crear la descripción del robot, y agrega por su cuenta la plataforma, una pinza de dos dedos, una cámara y una IMU, `ros2_control` con un **PID por eje** que manda torque a las articulaciones, el mundo de Gazebo y los nodos de manejo. No usa ningún paquete de KUKA para ROS 2.

![El KR 4 R600 sobre su pedestal](docs/img/modelo_home.png)

*El robot en la pose HOME de KUKA, con el KR C5 micro junto a la columna y la mesa de trabajo de la simulación (render del mismo URDF que usa Gazebo).*

## Inicio rápido

Requiere Ubuntu 24.04 con ROS 2 Jazzy ([instalación oficial](https://docs.ros.org/en/jazzy/Installation.html)).

```bash
cd Evaluacion_1
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y      # instala Gazebo, ros2_control, etc.
colcon build && source install/setup.bash
ros2 launch kr4_bringup bringup_launch.py           # Gazebo + RViz + control
```

La primera vez, `rosdep` pide `sudo rosdep init && rosdep update`. Debería abrirse Gazebo con el robot en HOME y RViz con el modelo y la imagen de la cámara. `ros2 control list_controllers` debe mostrar tres controladores `active`.

## Uso

| Quiero... | Comando |
|---|---|
| Ver solo el modelo, con un slider por eje | `ros2 launch kr4_description display_launch.py` |
| Simulación completa | `ros2 launch kr4_bringup bringup_launch.py` |
| Simulación sin ventanas (pruebas) | `ros2 launch kr4_bringup bringup_launch.py headless:=true use_rviz:=false` |
| Mover el brazo con el teclado (otra terminal) | `ros2 run kr4_control keyboard_teleop` |
| Simular el joystick sin ESP32 | `ros2 topic pub -r 20 /kr4/joystick sensor_msgs/msg/Joy "{axes: [0.5, 0.0]}"` |
| Usar la ESP32 real | `ros2 launch kr4_bringup bringup_launch.py use_microros:=true serial_port:=/dev/ttyUSB0` |

**Teclas** (sentido positivo según KUKA):

| Tecla | Acción |
|---|---|
| `w` / `s` | A3 (codo) + / − |
| `r` / `f` | A4 (giro del antebrazo) + / − |
| `t` / `g` | A5 (inclinación de la muñeca) + / − |
| `e` / `q` | A6 (giro de la pinza) + / − |
| `a` | abrir / cerrar la pinza |
| `h` | volver al HOME de KUKA |

El joystick mueve A1 (eje X, giro de la base) y A2 (eje Y, hombro). El teclado y el joystick funcionan a la vez.

Para usar la ESP32 hay que compilar el agente micro-ROS una vez y cargar el firmware desde el Arduino IDE; los pasos están en [DOCUMENTACION.md §6.4](DOCUMENTACION.md#64-joystick-con-la-esp32). Si no se quiere compilar el agente, agregar `agent:=docker`.

## Cómo está organizado

```
Evaluacion_1/
├── src/kr4_description/    el modelo: URDF/xacro, mallas de KUKA, RViz
├── src/kr4_control/        controladores (PID), arm_commander y teleoperación
├── src/kr4_bringup/        launch, Gazebo, bridge, mundo y micro-ROS
├── firmware/kr4_joystick/  firmware de la ESP32
├── referencias_kuka/       URDF y mallas de KUKA, sin modificar, con su licencia
├── scripts/                prueba de integración, prueba en limpio, zip de entrega
├── docs/                   tutorial, guía de estudio, figuras, evidencia, pruebas con hardware
│   └── planes/             plan por fases de cada etapa y su resultado
├── presentacion/           presentación (PowerPoint con plantilla USACH y su PDF)
└── DOCUMENTACION.md        documentación técnica y tutorial completo
```

Un comando de usuario viaja así: una tecla o el joystick llegan a `arm_commander` como `sensor_msgs/Joy`; el nodo calcula los 6 ángulos objetivo, respeta los límites y los publica como referencia en `/pid_controller/reference`; el `pid_controller` de `ros2_control` compara esa referencia con el ángulo medido de cada eje y calcula un torque, que Gazebo aplica a la articulación. El diagrama completo está en [DOCUMENTACION.md §4](DOCUMENTACION.md#4-entorno-y-arquitectura-del-sistema).

## Parámetros principales

Se editan en `src/kr4_control/config/teleop.yaml`, sin recompilar el firmware.

| Parámetro | Valor | Unidad | Descripción |
|---|---|---|---|
| `joystick_max_velocity` | 0,5 | rad/s | Velocidad de A1 y A2 con el joystick a tope |
| `joystick_deadzone` | 0,1 | — | Lecturas menores se toman como 0 |
| `joystick_timeout` | 0,2 | s | Sin datos del joystick por más de esto, A1 y A2 se detienen |
| `keyboard_step` | 0,05 | rad | Ángulo que avanza el eje por cada pulsación |
| `limit_margin` | 0,02 | rad | Margen que se deja dentro de cada límite del URDF |
| `home_pose` | (0, −90°, +90°, 0, 0, 0) | rad | Pose a la que vuelve la tecla `h` |
| `home_velocity` | 0,8 | rad/s | Velocidad de vuelta al HOME |

## Control PID de las articulaciones

El brazo (A1 a A6) se controla por **esfuerzo**: un `pid_controller` calcula, para cada eje, el torque a partir del error entre la referencia y la posición medida. Las ganancias están en `src/kr4_control/config/controllers.yaml`, con su cálculo explicado en el mismo archivo, y la saturación coincide con el esfuerzo máximo de cada eje del URDF de KUKA.

| Eje | p | i | d |
|---|---|---|---|
| A1 | 1150 | 0 | 92 |
| A2 | 4400 | 1500 | 180 |
| A3 | 1400 | 500 | 44 |
| A4 | 34 | 10 | 0,92 |
| A5 | 60 | 18 | 1,2 |
| A6 | 1,0 | 0 | 0,034 |

Con un escalón de 0,2 rad, los seis ejes se asientan en menos de 0,30 s, con sobrepaso máximo de 4,8 % y error final menor que 0,06° (detalle en [DOCUMENTACION.md §5.6](DOCUMENTACION.md#56-ros2_control-interfaces-controladores-y-pid)). Para volver a medirlo, con la simulación en marcha y sin `arm_commander`: `python3 scripts/prueba_escalon.py --modo pid`. La pinza sigue con control de posición. El plan de trabajo está en [`PLAN_PID.md`](PLAN_PID.md).

## Pruebas

```bash
colcon test && colcon test-result --verbose     # 47 tests
python3 scripts/integration_test.py             # con la simulación en marcha
./scripts/clean_room_test.sh                    # PC limpio con Docker (10 a 15 min)
```

La prueba en limpio parte de `ros:jazzy` sin nada instalado, descomprime el zip de entrega y sigue estos pasos. Su último resultado, con 47 tests y los 6 pasos de integración, está en [`docs/evidencia/`](docs/evidencia/prueba_en_limpio_pid_2026-12-02.log).

## Limitaciones

- La prueba con la **ESP32 real** está pendiente: hasta ahora se probó con un joystick simulado que publica el mismo mensaje ([`docs/pruebas_hardware.md`](docs/pruebas_hardware.md)).
- El robot no planifica trayectorias ni agarra objetos. Con la referencia en rampa llega a los tres objetos de la mesa, pero el cubo verde (girado 29°) y el cilindro azul se desplazan al bajar la pinza; el cubo rojo queda intacto.
- Las ganancias del PID están sintonizadas para este brazo con su pinza de 0,33 kg; con otra carga hay que revisarlas.
- El pedestal, la pinza y los sensores son diseño propio; el repositorio de KUKA no los incluye.

## Créditos y licencia

De KUKA se usa solo el URDF del robot (macro, inercias, límites y mallas), del repositorio [`kroshu/kuka_robot_descriptions`](https://github.com/kroshu/kuka_robot_descriptions) (commit `d2fa437`, licencia Apache-2.0), copiado sin cambios en `referencias_kuka/` con su `ORIGEN.md`. No se usa ningún paquete de KUKA para ROS 2. El código propio es Apache-2.0.

Cesar Olivares Lavalovich · Profesor: José Pascal · Universidad de Santiago de Chile.
