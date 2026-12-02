<!-- Membrete -->
| <img src="presentacion/usach_logo.jpg" alt="Logo USACH" height="60"> | **Universidad de Santiago de Chile**<br>Open Robotics — 2° semestre 2026 |
|:---:|:---|

# KUKA KR 4 R600 sobre su pedestal: simulación con ROS 2, Gazebo y micro-ROS

**Documentación técnica y tutorial paso a paso**

| | |
|---|---|
| **Estudiante** | Cesar Olivares Lavalovich |
| **Profesor** | José Pascal |
| **Asignatura** | Open Robotics |
| **Fecha** | 1 de diciembre de 2026 |
| **Versión del software** | ROS 2 Jazzy Jalisco · Gazebo Harmonic · Ubuntu 24.04 LTS |
| **Repositorio** | carpeta `Evaluacion_1/` (entrega: `cesar_olivares_2026_2.zip`) |

---

## Índice

1. [Introducción](#1-introducción)
2. [Requisitos del proyecto y trazabilidad](#2-requisitos-del-proyecto-y-trazabilidad)
3. [El robot: datos del fabricante y origen del modelo](#3-el-robot-datos-del-fabricante-y-origen-del-modelo)
4. [Entorno y arquitectura del sistema](#4-entorno-y-arquitectura-del-sistema)
5. [Tutorial paso a paso](#5-tutorial-paso-a-paso)
   - 5.1 [Workspace y paquetes](#51-workspace-y-paquetes)
   - 5.2 [El modelo: brazo de KUKA, pedestal, pinza y sensores](#52-el-modelo-brazo-de-kuka-pedestal-pinza-y-sensores)
   - 5.3 [Visualización en RViz](#53-visualización-en-rviz)
   - 5.4 [Simulación en Gazebo](#54-simulación-en-gazebo)
   - 5.5 [Sensores: cámara e IMU](#55-sensores-cámara-e-imu)
   - 5.6 [ros2_control: interfaces y controladores](#56-ros2_control-interfaces-y-controladores)
   - 5.7 [Nodos propios: arm_commander y keyboard_teleop](#57-nodos-propios-arm_commander-y-keyboard_teleop)
   - 5.8 [micro-ROS: joystick con ESP32](#58-micro-ros-joystick-con-esp32)
   - 5.9 [Launch integrado](#59-launch-integrado)
6. [Instalación, ejecución y uso](#6-instalación-ejecución-y-uso)
7. [Verificación y resultados](#7-verificación-y-resultados)
8. [Problemas encontrados y decisiones de ingeniería](#8-problemas-encontrados-y-decisiones-de-ingeniería)
9. [Solución de problemas frecuentes](#9-solución-de-problemas-frecuentes)
10. [Límites, conclusiones y trabajo futuro](#10-límites-conclusiones-y-trabajo-futuro)
11. [Referencias](#11-referencias)
- [Anexo A. Estructura de archivos](#anexo-a-estructura-de-archivos)

---

## 1. Introducción

Este proyecto simula un brazo industrial real, el **KUKA KR 4 R600**, montado sobre un pedestal junto a su controlador KR C5 micro. El brazo se mueve en Gazebo Harmonic a través de `ros2_control`, tiene una cámara y una IMU en la pinza y se maneja con teclado y con un joystick conectado a una ESP32 por micro-ROS.

El curso pedía simular un robot articulado con ROS 2, y la primera versión de esta evaluación usaba un brazo propio de 6 articulaciones, Octavius. Ese diseño no cumplía una condición posterior: el robot debe ser **un modelo real de la industria, sobre su plataforma**. KUKA publica el URDF del KR 4 R600, pero no incluye pedestal, controlador, herramienta ni sensores. Por lo tanto este proyecto toma **solo ese URDF**, tal como está, para crear la descripción del robot, y agrega por su cuenta lo que falta: la plataforma, una pinza de dos dedos, los sensores y todo el control. No se usa ningún paquete de KUKA para ROS 2.

El resto del documento sigue el camino de los datos: primero el robot (§3), después cómo se conectan las piezas (§4), cada pieza en orden de construcción (§5), cómo instalarlo y usarlo (§6) y qué se midió (§7). Las decisiones difíciles, con sus alternativas, están en §8, y lo que no se pudo comprobar, en §10.

El proyecto cumple la pauta completa en simulación. Lo único que depende de hardware que no está en este PC es la prueba con la ESP32 real (§10).

---

## 2. Requisitos del proyecto y trazabilidad

**Tabla 1.** Requisitos de la pauta y dónde se cumplen.

| # | Requisito | Cómo se cumple | Verificación | Estado |
|--|--------------|------------------------|-------------------|-----|
| R1 | Paquete con sus directorios | Workspace colcon con `kr4_description` (ament_cmake), `kr4_control` (ament_python) y `kr4_bringup` (ament_cmake) | `colcon build` sin errores | ✅ |
| R2 | Robot articulado en URDF/XACRO | `robot.xacro` con 6 ejes de KUKA, pedestal, pinza y sensores (§5.2) | `check_urdf`, `test_robot_model.py` | ✅ |
| R3 | Modelo en RViz | `display_launch.py` | Ejecución sin errores | ✅ |
| R4 | `joint_state_publisher` | `joint_state_publisher_gui`, un slider por eje, parte en HOME | `/joint_states` en HOME | ✅ |
| R5 | RobotModel y TF en RViz | `bringup.rviz` con RobotModel, TF y la imagen de la cámara | Ejecución sin errores | ✅ |
| R6 | Modelo en Gazebo | Robot fijo al piso, con mesa de trabajo y tres objetos | HOME estable 60 s, 0,0° de desvío | ✅ |
| R7 | ≥ 2 plugins de sensores | Cámara RGB e IMU | `ros2 topic hz`: 14,5 Hz y 98,3 Hz | ✅ |
| R8 | `ros2_control` y teclado | `gz_ros2_control` con interfaz de esfuerzo y un PID por eje; teclado en A3 a A6 y pinza | `scripts/integration_test.py` | ✅ |
| R9 | micro-ROS | ESP32 con joystick, agente y firmware `kr4_joystick` | Joystick simulado con `ros2 topic pub`; placa física pendiente | 🟡 |
| R10 | Todo con un launchfile | `bringup_launch.py` con argumentos | Un comando levanta todo | ✅ |
| R11 | Estructura de carpetas | Estándar ROS 2 (Anexo A) | Revisión | ✅ |
| R12 | Presentación PDF + editable, ≤ 15 min | `presentacion/` (Beamer, plantilla USACH) | Checklist de formato | ✅ |
| R13 | Tutorial PDF + editable | Este documento: `DOCUMENTACION.md` (editable) y `docs/tutorial/` (PDF y DOCX) | Checklist de formato | ✅ |
| R14 | Entrega reproducible | `scripts/make_release.sh` y prueba en un PC limpio con Docker | 51 tests, 6 pasos de integración | ✅ |

---

## 3. El robot: datos del fabricante y origen del modelo

El KR 4 R600 pertenece a la familia KR AGILUS de KUKA: seis ejes, para montaje en piso, techo, muro o ángulo.

**Tabla 2.** Datos del KR 4 R600 (hoja de datos de KUKA, versión V6.1, 27 de mayo de 2022 [14]).

| Dato | Valor |
|---|---|
| Alcance máximo | 601 mm |
| Carga nominal | 3 kg |
| Carga máxima | 4,63 kg, solo con el centro de masa en 0 mm y una carga suplementaria optimizada |
| Repetibilidad (ISO 9283) | ± 0,015 mm |
| Peso | ≈ 27 kg |
| Huella de la base | 179 × 179 mm |
| Protección | IP40 |
| Controlador | KR C5 micro, 300 × 134 × 392 mm (ancho × alto × fondo) [15] |

**Tabla 3.** Rango y velocidad de cada eje. Los rangos salen de la hoja de datos; las velocidades y los torques, de los atributos `limit` del URDF oficial.

| Eje | Rango | Velocidad máxima | Torque máximo (`effort`) |
|---|---|---|---|
| A1 | ± 170° | 336 °/s | 119,0 N·m |
| A2 | −195° / +40° | 336 °/s | 105,9 N·m |
| A3 | −115° / +150° | 487 °/s | 54,3 N·m |
| A4 | ± 185° | 600 °/s | 11,8 N·m |
| A5 | ± 120° | 529 °/s | 12,3 N·m |
| A6 | ± 350° | 800 °/s | 6,9 N·m |

**De dónde sale el modelo.** De KUKA se usa **solo el URDF** del robot, para crear la descripción del robot: la macro con los 6 ejes, sus inercias y límites, y las mallas visuales y de colisión que ese URDF referencia. Viene del repositorio oficial `kroshu/kuka_robot_descriptions` [16], rama `master` (Jazzy), commit `d2fa437`, licencia Apache-2.0. **No se instala ni se usa ningún paquete de KUKA** (ni el soporte de la familia AGILUS, ni el de Gazebo, ni el de MoveIt, ni los drivers): todo lo demás es propio. Su README marca el `kr4_r600` como verificado en transformaciones, límites de posición, velocidad y esfuerzo, inercias y mallas de colisión. La copia sin modificar está en `referencias_kuka/` con su `ORIGEN.md`; el paquete `kr4_description` usa la macro oficial sin editarla.

**Lo que no trae el URDF de KUKA** (y se diseñó aquí): el pedestal y el controlador, una herramienta en la brida, los sensores, `ros2_control`, el mundo de Gazebo y los launch. Los archivos CAD en formato STEP y el manual de especificación están en el portal my.KUKA, que exige cuenta; no se descargaron.

Antes de escribir código se revisó el modelo contra la hoja de datos. Con todos los ejes en 0 el brazo queda estirado y horizontal, y el alcance entre el eje A2 y el centro de la muñeca da 601 mm, igual que el dato del fabricante. La pose **HOME** de KUKA (A1 = 0°, A2 = −90°, A3 = +90°, A4 = A5 = A6 = 0°) deja el brazo vertical con la herramienta apuntando hacia adelante, y el TCP queda a 385 mm hacia adelante y 640 mm sobre la base del brazo. El proyecto arranca siempre en HOME.

---

## 4. Entorno y arquitectura del sistema

**Tabla 4.** Entorno de desarrollo y de la prueba en limpio.

| Componente | Versión |
|---|---|
| Sistema operativo | Ubuntu 24.04 LTS (x86_64) |
| ROS 2 | Jazzy Jalisco [1] |
| Simulador | Gazebo Harmonic, con `ros_gz` [5][6] |
| Control | `ros2_control`, `ros2_controllers`, `gz_ros2_control` [4][8] |
| micro-ROS | agente compilado en un workspace aparte; ESP32 con `micro_ros_arduino` [7][12] |

**Figura 1.** Nodos y tópicos de la simulación completa. `arm_commander` es el único nodo que escribe en los controladores: reúne al teclado y al joystick.

![Nodos y tópicos](docs/img/grafo_nodos.png)

El flujo de un comando va de izquierda a derecha en la Figura 1. Una tecla o un movimiento del joystick llega a `arm_commander` como un mensaje `sensor_msgs/Joy`. El nodo suma ese movimiento al ángulo objetivo de cada eje, lo limita al rango permitido y publica los 6 ángulos como **referencia** en `/pid_controller/reference`. El `pid_controller`, que vive dentro de Gazebo, compara esa referencia con el ángulo medido de cada eje y calcula un **torque** con su PID; Gazebo aplica ese torque a la articulación. De vuelta, el `joint_state_broadcaster` publica `/joint_states`, que usan RViz (a través de `robot_state_publisher`), el propio `arm_commander` y el PID.

Se separó el trabajo en tres paquetes, como en el workspace de clases (`arm_robot_description` y `arm_robot_controller`): la **descripción** (`kr4_description`: modelo, mallas, RViz), el **control** (`kr4_control`: controladores PID, `arm_commander` y teleoperación) y el **bringup** (`kr4_bringup`: launch, Gazebo, bridge, mundo y micro-ROS). El modelo queda reutilizable sin arrastrar la simulación, y el control se puede cambiar sin tocar ni el modelo ni el arranque.

---

## 5. Tutorial paso a paso

Cada subsección explica una pieza, muestra el fragmento clave y dice cómo comprobarla. Los comandos suponen que el workspace está compilado (§6).

### 5.1 Workspace y paquetes

Un workspace de colcon con tres paquetes:

| Paquete | Tipo | Contenido |
|---|---|---|
| `kr4_description` | ament_cmake | `urdf/` (xacro), `meshes/` (mallas de KUKA), `launch/`, `rviz/`, `config/` |
| `kr4_control` | ament_python | `config/` (controllers.yaml, teleop.yaml), nodos `arm_commander` y `keyboard_teleop`, tests |
| `kr4_bringup` | ament_cmake | `launch/`, `config/` (bridge, RViz), `worlds/` |

Las dependencias están declaradas en los `package.xml`, así que `rosdep install` instala todo lo necesario en un PC nuevo.

### 5.2 El modelo: brazo de KUKA, pedestal, pinza y sensores

`robot.xacro` solo une las piezas. Cada archivo cubre una cosa que se busca o se cambia por separado:

| Archivo | Qué define | Origen |
|---|---|---|
| `kr4_r600.xacro` | Los 6 ejes, sus mallas, inercias y límites | Copia sin editar del modelo oficial de KUKA |
| `pedestal.xacro` | Placa de piso, columna, placa superior y KR C5 micro | Diseño propio |
| `gripper.xacro` | Pinza de dos dedos en la brida | Diseño propio |
| `sensors.xacro` | Cámara RGB e IMU, con sus plugins de Gazebo | Diseño propio |
| `ros2_control.xacro` | Interfaces de cada junta para Gazebo | Diseño propio |
| `materials.xacro`, `inertial.xacro` | Colores y fórmulas de inercia | Diseño propio |

**Figura 2.** El robot en la pose HOME, con su pedestal, el KR C5 micro (caja oscura a la izquierda de la columna) y la mesa de trabajo de la simulación.

![Modelo en HOME](docs/img/modelo_home.png)

**El árbol de transformaciones.** Todo cuelga de una sola raíz: `world → pedestal_base → base_link`. Así Gazebo ve un único modelo atornillado al piso. La pinza cuelga de `tool0`, el frame de la brida, y la cámara y la IMU de la base de la pinza.

**Figura 3.** Árbol del URDF generado con `urdf_to_graphviz`. Se ve la cadena de los 6 ejes (`joint_1` a `joint_6`) y, al final, la pinza con sus dos dedos y los dos sensores.

![Árbol URDF](docs/img/arbol_urdf.png)

**El pedestal.** El repositorio de KUKA no trae ninguno, así que se diseñó con cajas y medidas reales: una placa de piso de 800 × 450 × 20 mm, una columna de 160 mm de lado y 550 mm de alto, y una placa superior de 240 mm que cubre la huella de 179 mm del brazo. El KR C5 micro (300 × 134 × 392 mm) se apoya en la placa de piso. La base del brazo queda a 585 mm del piso.

**Figura 4.** Pedestal y controlador vistos desde atrás. El cable que sale del controlador es parte de la malla de la base de KUKA.

![Pedestal](docs/img/modelo_pedestal.png)

**La pinza.** Es una pinza genérica porque KUKA vende el brazo sin herramienta. Tiene una base de 60 × 80 × 40 mm y dos dedos prismáticos que se mueven en espejo, de 0 a 30 mm cada uno. Abrir y cerrar es un solo grado de libertad: dos juntas que reciben siempre el mismo valor. No se usa `<mimic>` (un dedo que copia al otro) porque el motor de física de Gazebo Harmonic, DART, no lo implementa. Pinza y sensores suman unos 0,33 kg, muy por debajo de los 3 kg de carga nominal.

**Cómo comprobarlo.**

```bash
xacro src/kr4_description/urdf/robot.xacro > /tmp/kr4.urdf && check_urdf /tmp/kr4.urdf
python3 -m pytest src/kr4_description/test/test_robot_model.py
```

`check_urdf` debe terminar con `Successfully Parsed XML`. El test compara el modelo con la hoja de datos: rangos de los 6 ejes, altura del pedestal, posición del TCP en HOME (385, 0, 640 mm sobre la base) y alcance (601 mm).

### 5.3 Visualización en RViz

`display_launch.py` levanta `robot_state_publisher`, `joint_state_publisher_gui` y RViz, sin Gazebo ni controladores. Sirve para revisar el modelo.

```bash
ros2 launch kr4_description display_launch.py
```

Aparece una ventana con un slider por eje (A1 a A6) y los dedos de la pinza. Los sliders respetan los rangos de la Tabla 3 y **parten en HOME**, no con todo en 0: el brazo estirado en horizontal no es una pose útil. La posición inicial viene de `config/home_pose.yaml`; el nodo se llama `joint_state_publisher` aunque tenga interfaz gráfica, y por eso el archivo lleva ese nombre en su clave.

**Figura 5.** Árbol de transformaciones (TF) medido con `ros2 run tf2_tools view_frames` mientras corría la simulación.

![Árbol TF](docs/img/arbol_tf.png)

### 5.4 Simulación en Gazebo

`gazebo_launch.py` abre el mundo `workcell.sdf`, publica el URDF, crea el robot en Gazebo, activa los controladores y levanta el puente de sensores. El orden importa y se fuerza con `OnProcessExit`: robot creado, luego `joint_state_broadcaster`, y solo entonces los dos controladores de posición.

El mundo es una celda de trabajo hecha con primitivas, sin descargar modelos: suelo, una mesa delante del robot (superficie a 0,55 m, desde x = 0,15 m) y tres objetos al alcance del brazo (un cubo rojo, un cilindro azul y un cubo verde).

**Mallas en Gazebo.** El URDF pide las mallas como `package://kr4_description/meshes/...`, y Gazebo no entiende `package://`: las busca como carpetas dentro de `GZ_SIM_RESOURCE_PATH`. El launch agrega a esa variable la carpeta que contiene `kr4_description/`:

```python
resource_path = os.path.dirname(description_share)
SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
    [resource_path, os.pathsep, os.environ.get('GZ_SIM_RESOURCE_PATH', '')])
```

Con eso Gazebo cargó las 7 mallas sin errores. Se probó en la fase 3 porque era el mayor riesgo técnico del cambio de robot.

**Figura 6.** El robot con la pinza abierta sobre el cubo rojo (pose calculada con cinemática inversa, ver §7.4).

![Pinza sobre el cubo](docs/img/modelo_pinza_cubo.png)

La Figura 2 y la Figura 6 son renders del mismo URDF que usa Gazebo, hechos con un visor en three.js; no son capturas de la ventana de Gazebo, que no se pudo capturar en el PC de desarrollo. Lo que sí se midió dentro de Gazebo está en §7.

### 5.5 Sensores: cámara e IMU

Cada sensor tiene dos partes: un `<link>` con una junta fija que lo ubica en el robot, y un bloque `<gazebo reference="...">` que lo declara para Gazebo. Los datos salen por `ros_gz_bridge`, configurado en `config/gz_bridge.yaml`.

**Tabla 5.** Sensores.

| | Cámara RGB | IMU |
|---|---|---|
| Ubicación | `camera_link`, cara lateral de la base de la pinza (eye-in-hand) | `imu_link`, cara opuesta de la base de la pinza |
| Tópico ROS | `/kr4/camera/image`, `/kr4/camera/camera_info` | `/kr4/imu` |
| Mensaje | `sensor_msgs/Image`, `CameraInfo` | `sensor_msgs/Imu` |
| Datos | 640 × 480 RGB a 15 Hz, campo de visión de 60° | Orientación, velocidad angular [rad/s], aceleración [m/s²], a 100 Hz |
| Frecuencia medida (PC de desarrollo) | 14,7 Hz | 97,8 Hz |

El frame óptico de la cámara sigue la convención REP-103 [9] (z hacia adelante, x a la derecha, y hacia abajo), distinta de la del link. Con la pinza apuntando hacia abajo, el eje óptico apunta hacia donde apuntan los dedos.

**Figura 7.** Imagen de la cámara publicada en `/kr4/camera/image` con el brazo sobre el cubo rojo y la pinza abierta. Arriba, a ambos lados, se ven los dos dedos; abajo, la sombra del brazo.

![Cámara sobre el cubo rojo](docs/img/camara_sobre_rojo.png)

**La IMU va en la base de la pinza** y no sobre la muñeca. Las mallas de KUKA son una sola pieza por eje y no hay una superficie donde apoyarla; en el extremo de la muñeca gira con A6 y mide el movimiento de la herramienta.

**Figura 8.** Velocidad angular (arriba) y aceleración (abajo) de la IMU durante un ciclo de movimiento: joystick en A1, luego teclado en A3, A6 y A5, y vuelta a HOME. En reposo la aceleración mide la gravedad, −9,81 m/s² sobre el eje x de la IMU, porque en HOME ese eje apunta hacia abajo; al inclinar la herramienta, la gravedad se reparte entre los tres ejes.

![IMU](docs/img/grafico_imu.png)

### 5.6 ros2_control: interfaces, controladores y PID

El bloque `<ros2_control>` de `ros2_control.xacro` le dice al `controller_manager` qué articulaciones existen y qué interfaces ofrece cada una:

| Interfaz | Qué es | Equivalente en un robot real |
|---|---|---|
| comando `effort` (A1 a A6) | torque a aplicar [N·m] | corriente al motor del eje |
| comando `position` (pinza) | apertura del dedo [m] | orden de posición al servo |
| estado `position` | ángulo medido | lectura del encoder |
| estado `velocity` | velocidad medida | derivada de la lectura del encoder |

El plugin de hardware `gz_ros2_control/GazeboSimSystem` lee y escribe las juntas de la simulación. **El brazo se controla por esfuerzo**: Gazebo solo aplica el torque que se le pide, y quien cierra el lazo de posición es un controlador PID de ROS. La pinza, en cambio, queda con control de posición: es un mecanismo de dos dedos de 30 g y no tiene sentido sintonizar dos PID más.

**Posición inicial.** HOME se declara como `initial_value` del **estado** `position` de cada eje: es donde Gazebo coloca la junta al crear el robot. El comando de esfuerzo parte en 0, y el `pid_controller` toma como referencia la posición medida al activarse, así que sostiene lo que encuentra. Medido en dos lanzamientos limpios, ningún eje se aleja de HOME más de 0,005° al quedar activo el PID.

```xml
<xacro:effort_joint name="joint_2" initial="-1.5707963"/>
<xacro:effort_joint name="joint_3" initial="1.5707963"/>
```

**Controladores** (`config/controllers.yaml`), todos de paquetes oficiales de `ros2_controllers` [4]:

| Controlador | Tipo | Juntas | Qué hace |
|---------------|--------------------------|-------------|--------------------|
| `joint_state_broadcaster` | `JointStateBroadcaster` | todas | Publica `/joint_states` con la posición y la velocidad medidas |
| `pid_controller` | `pid_controller/PidController` | `joint_1` a `joint_6` | Un PID por eje: recibe 6 ángulos de referencia en un `MultiDOFCommand` y escribe un torque en cada junta |
| `gripper_controller` | `position_controllers/JointGroupPositionController` | los dos dedos | Copia 2 aperturas a las interfaces de posición |

**El PID.** Para cada eje, con *error* = referencia − posición medida:

> **torque = p · error + i · ∫error dt + d · d(error)/dt**   [N·m]

con `p` en N·m/rad, `i` en N·m/(rad·s) y `d` en N·m·s/rad. El `controller_manager` corre a **1 kHz** (`update_rate: 1000`): un PID que manda torque necesita ciclos cortos, porque la muñeca tiene muy poca inercia (A6: 0,0003 kg·m²) y a 100 Hz oscilaría. La salida se **satura** en el esfuerzo máximo de cada eje (119; 105,9; 54,3; 11,8; 12,3 y 6,9 N·m, los `effort` del URDF de KUKA) y la parte integral usa `conditional_integration` como anti-windup: deja de integrar mientras la salida está saturada.

**De dónde salen las ganancias.** Cada eje se diseñó como un sistema de segundo orden con amortiguamiento crítico, a partir de su inercia máxima *I* (calculada con las masas del URDF en las poses HOME, estirado y sobre los cubos):

> **d = 2·√(p·I)**  (amortiguamiento crítico, con ωn = √(p/I))

La ganancia `p` sale de la gravedad. Con solo `p`, el eje queda por debajo del objetivo en τ_gravedad / p; se pidió que ese error fuera menor que 0,5°, así que `p ≥ τ_gravedad / 0,0087 rad`. Los ejes que no cargan gravedad (A1 y A6) parten de una frecuencia natural de 25 y 60 rad/s. La parte `i` es chica: solo limpia el residuo.

**Tabla 6.** Torque de gravedad en reposo (calculado con el URDF) y ganancias finales.

| Eje | Torque de gravedad, estirado [N·m] | I máx [kg·m²] | p | i | d |
|---|---|---|---|---|---|
| A1 | 0 | 1,83 | 1150 | 0 | 92 |
| A2 | 37,9 | 1,78 | 4400 | 1500 | 180 |
| A3 | 12,0 | 0,352 | 1400 | 500 | 44 |
| A4 | 0,3 | 0,0063 | 34 | 10 | 0,92 |
| A5 | 0,6 | 0,0062 | 60 | 18 | 1,2 |
| A6 | 0 | 0,00028 | 1,0 | 0 | 0,034 |

El cálculo de la gravedad se comprobó contra la simulación: con el brazo estirado, el torque que entrega el PID es de −37,93 N·m en A2 y −11,95 N·m en A3, los mismos 37,9 y 12,0 calculados antes de escribir una línea de control. Es la prueba de que el modelo de masas del URDF y el del simulador coinciden.

**Por qué no bastaban las ganancias de partida.** Con `i = 2·p` en todos los ejes, A1 a A3 se pasaban entre 10 y 13 % y tardaban más de 1 s en asentarse. Bajar la parte `i` redujo el sobrepaso pero alargó el asentamiento a unos 2 s, por la cola lenta de la integral: la parte `i` estaba haciendo el trabajo de sostener el peso. Subir `p` hasta que la gravedad sola dejara menos de 0,5° de error resolvió ambas cosas.

**Controlador de trayectorias.** El `joint_trajectory_controller` recibe una trayectoria completa (puntos con su instante de llegada) y es el estándar cuando un planificador, como MoveIt, genera los movimientos. Aquí el operador mueve el brazo en tiempo real y `arm_commander` genera incrementos pequeños, así que no se usa (§10).

**Figura 9.** Respuesta de cada eje a un escalón de 0,2 rad, medida en Gazebo, contra el control por posición de la entrega original. Las bandas grises marcan el ±2 % del escalón.

![Respuesta al escalón](docs/img/escalon_pid.png)

**Tabla 7.** Respuesta al escalón de 0,2 rad (criterio: sobrepaso < 10 %, asentamiento < 1 s, error final < 0,5°).

| Eje | Sobrepaso (HOME / estirado) | Asentamiento (HOME / estirado) | Error final (HOME / estirado) |
|---|---|---|---|
| A1 | 0,0 % / 0,0 % | 0,30 s / 0,24 s | 0,00° / 0,00° |
| A2 | 1,4 % / 4,8 % | 0,14 s / 0,19 s | 0,06° / 0,03° |
| A3 | 0,8 % / 1,4 % | 0,10 s / 0,09 s | 0,03° / 0,03° |
| A4 | 0,8 % / 0,8 % | 0,08 s / 0,09 s | 0,04° / 0,04° |
| A5 | 0,6 % / 0,8 % | 0,06 s / 0,06 s | 0,02° / 0,02° |
| A6 | 0,0 % / 0,0 % | 0,08 s / 0,10 s | 0,02° / 0,02° |

Los seis ejes cumplen el criterio, y la respuesta es de 2 a 5 veces más rápida que con el control por posición de Gazebo (0,38 s de asentamiento en todos los ejes). También se probó realimentar posición y velocidad (`reference_and_state_interfaces: ["position", "velocity"]`): la respuesta es prácticamente idéntica, así que se dejó solo la posición, como en el ejemplo de clases. El torque en reposo no vibra: su desviación estándar es 0 en los seis ejes.

### 5.7 Nodos propios: arm_commander y keyboard_teleop

`pid_controller` necesita recibir **siempre los 6 ángulos de referencia juntos**, en un solo mensaje `MultiDOFCommand`. Si el joystick y el teclado publicaran directo al controlador, cada uno sobrescribiría lo que mandó el otro. `arm_commander` guarda el vector objetivo completo y lo actualiza con las dos fuentes.

**Tabla 8.** Quién mueve cada eje.

| Entrada | Eje | Modo | Sentido positivo (convención KUKA) |
|----------------|-------|----------|---------------------------------|
| Joystick, eje X | A1 | velocidad | giro horario visto desde arriba: el joystick a la derecha gira la base hacia la derecha del robot |
| Joystick, eje Y | A2 | velocidad | inclina el brazo hacia adelante |
| Teclas `w` / `s` | A3 | paso | `w` = + |
| Teclas `r` / `f` | A4 | paso | `r` = + |
| Teclas `t` / `g` | A5 | paso | `t` = + |
| Teclas `e` / `q` | A6 | paso | `e` = + |
| Tecla `a` | pinza | alterna | abre o cierra (25 mm por dedo) |
| Tecla `h` | los 6 ejes | automático | vuelve al HOME de KUKA a 0,8 rad/s |

**Cómo se procesan los datos.**

1. Al arrancar, el nodo toma el ángulo medido de cada eje en `/joint_states` como objetivo inicial, para que el brazo no salte.
2. **Joystick (modo velocidad).** En cada ciclo (Δt = 0,02 s), con *v* la inclinación del eje en [−1, 1] y ω_max la velocidad máxima (0,5 rad/s):

   `q_objetivo ← clamp(q_objetivo + v · ω_max · Δt, q_min, q_max)`

   Con v = 1 el eje avanza 0,01 rad por ciclo, 28,6 °/s. Las lecturas con |v| < 0,1 se toman como 0 (zona muerta).
3. **Teclado (modo paso).** Cada pulsación suma o resta 0,05 rad (≈ 2,9°), con el mismo `clamp`.
4. **Límites blandos.** Los límites salen del URDF a través de `/robot_description` y se achican 0,02 rad por lado. Nunca se comanda el tope físico: en Gazebo una junta comandada justo sobre su límite queda trabada (§8.3).
5. **Watchdog.** Si el joystick no envía datos por más de 0,2 s (cable desconectado, ESP32 reiniciada), A1 y A2 dejan de moverse. La ESP32 publica cada 0,05 s, así que 0,2 s tolera tres mensajes perdidos.
6. **HOME.** Cada eje se acerca a su valor de `home_pose` con un paso máximo de 0,8 rad/s · Δt, sin saltar.

La lógica numérica vive en `arm_logic.py`, sin dependencias de ROS, para probar cada fórmula con tests unitarios.

**Figura 10.** Referencia que `arm_commander` manda al PID y posición medida en Gazebo durante el ciclo: A1 con el joystick (X = +1 durante 2 s), A3, A6 y A5 con el teclado, y vuelta a HOME con `h`. La posición medida sigue a la referencia con una diferencia máxima de 4,2° en A1 (la rampa del joystick) y de unos 2,9° en los saltos del teclado, y se cierra en una fracción de segundo. Cuando A3 se mueve, A5 oscila menos de 1° por acoplamiento.

![Respuesta articular](docs/img/grafico_respuesta_articular.png)

**Teclado.** `keyboard_teleop` necesita leer de una terminal interactiva, así que se ejecuta aparte con `ros2 run`. Solo traduce teclas a mensajes `sensor_msgs/Joy` en `/kr4/keyboard`: no conoce ángulos ni límites. Se usa `Joy` porque es el mensaje estándar de ROS para mandos [10] y el joystick de la ESP32 usa el mismo tipo.

### 5.8 micro-ROS: joystick con ESP32

La ESP32 no puede correr DDS, el middleware de ROS 2. micro-ROS usa en la placa el protocolo XRCE-DDS, más liviano, y un **agente** en el PC traduce entre XRCE-DDS (por el cable USB serial) y DDS. Para el resto de ROS 2 la placa aparece como un nodo más, `/kr4_joystick`.

El firmware (`firmware/kr4_joystick/kr4_joystick.ino`) hace tres cosas, y solo eso:

1. Al encender, mide el centro real de cada eje (promedio de 64 lecturas con el joystick suelto).
2. Cada 50 ms lee los dos ejes (ADC de 12 bits, promedio de 8 muestras) y los normaliza a [−1, 1] escalando cada lado por separado respecto al centro medido.
3. Publica un `sensor_msgs/Joy` con `axes = [x, y]` y `buttons = [botón]` en `/kr4/joystick`, a 20 Hz.

La zona muerta y los límites no están en el firmware sino en `arm_commander`, donde se ajustan en `teleop.yaml` sin reprogramar la placa. El circuito (VCC a 3V3, no a 5 V) está en [`docs/circuito_joystick.md`](docs/circuito_joystick.md).

**Probar sin la placa.** El mismo mensaje se puede publicar a mano. Con X = +1 durante 3 s, A1 avanzó hasta 2,70 rad; con Y = +1 durante 2 s, A2 pasó de −1,571 a −0,471 rad, y ambos se detuvieron al dejar de publicar:

```bash
ros2 topic pub -r 20 /kr4/joystick sensor_msgs/msg/Joy "{axes: [1.0, 0.0], buttons: [0]}"
```

### 5.9 Launch integrado

```bash
ros2 launch kr4_bringup bringup_launch.py
```

**Tabla 9.** Argumentos de `bringup_launch.py`.

| Argumento | Valor por defecto | Descripción |
|---|---|---|
| `world` | `worlds/workcell.sdf` | Mundo de Gazebo |
| `use_rviz` | `true` | Abre RViz con el modelo, la TF y la cámara |
| `headless` | `false` | Gazebo sin ventana (para pruebas y contenedores) |
| `use_microros` | `false` | Levanta el agente micro-ROS de la ESP32 |
| `serial_port` | `/dev/ttyUSB0` | Puerto serial de la ESP32 |
| `agent` | `native` | `native` (compilado) o `docker` (imagen oficial) |

El comando levanta Gazebo, RViz, `robot_state_publisher`, el puente de sensores, los controladores y `arm_commander`. El teclado se lanza aparte, en su terminal.

---

## 6. Instalación, ejecución y uso

### 6.1 Instalación

```bash
sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions
cd Evaluacion_1
source /opt/ros/jazzy/setup.bash
sudo rosdep init        # solo la primera vez en el PC
rosdep update
rosdep install --from-paths src --ignore-src -y
```

### 6.2 Compilación

```bash
colcon build
source install/setup.bash
```

### 6.3 Ejecución

```bash
# Solo el modelo, con sliders
ros2 launch kr4_description display_launch.py

# Simulación completa (Gazebo + RViz + control)
ros2 launch kr4_bringup bringup_launch.py

# Teclado, en otra terminal
source install/setup.bash
ros2 run kr4_control keyboard_teleop

# Joystick simulado, sin ESP32 (eje X → A1, eje Y → A2)
ros2 topic pub -r 20 /kr4/joystick sensor_msgs/msg/Joy "{axes: [0.5, 0.0]}"
```

Se debería ver el brazo en HOME dentro de Gazebo y de RViz, y cada tecla debería mover su eje. `ros2 control list_controllers` debe mostrar los tres controladores como `active`.

### 6.4 Joystick con la ESP32

**1. Compilar el agente micro-ROS**, una sola vez y en un workspace aparte, según el tutorial oficial [7]:

```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
source /opt/ros/jazzy/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

**2. Cargar el firmware** desde el Arduino IDE (placa *ESP32 Dev Module*) y **cerrar el Monitor Serie**.

**3. Lanzar:**

```bash
source ~/microros_ws/install/local_setup.bash
source install/setup.bash
ros2 launch kr4_bringup bringup_launch.py use_microros:=true
```

Si no se quiere compilar el agente, `agent:=docker` usa la imagen oficial `microros/micro-ros-agent:jazzy`.

### 6.5 Pruebas

```bash
colcon test && colcon test-result --verbose       # 51 tests
python3 scripts/integration_test.py              # con la simulación en marcha
./scripts/clean_room_test.sh                     # PC limpio con Docker (10 a 15 min)
./scripts/make_release.sh                        # genera cesar_olivares_2026_2.zip
```

---

## 7. Verificación y resultados

### 7.1 Pruebas automáticas

**Tabla 10.** Resultados de las pruebas con el control PID (2 de diciembre de 2026).

| Prueba | Qué comprueba | Resultado |
|---|---|---|
| `colcon test` | 51 tests: lógica de control, consistencia entre URDF y YAML, modelo contra la hoja de datos, estilo (flake8, pep257, copyright) | 51 de 51, 0 fallas |
| `test_robot_model.py` | Rangos de los 6 ejes, altura del pedestal, TCP en HOME, alcance, pinza, sensores | Pasa |
| `scripts/integration_test.py` | 6 pasos con la simulación corriendo: teclado, joystick, zona muerta, saturación y HOME | Los 6 pasos coinciden |
| `scripts/prueba_escalon.py` | Escalón de 0,2 rad en cada eje, desde HOME y con el brazo estirado | Sobrepaso ≤ 4,8 %, asentamiento ≤ 0,30 s, error final ≤ 0,06° (Tabla 7) |
| `scripts/prueba_sostener_pid.py` | El PID sostiene el brazo contra la gravedad, 60 s en HOME y 20 s estirado | 0,00° de desvío; torque igual al de gravedad calculado |
| `scripts/probar_alcance.py` | Los 3 objetos de la mesa, con la referencia en rampa | 15 puntos a menos de 0,3°; cubo rojo intacto |
| Prueba en un PC limpio (Docker, `ros:jazzy`) | `rosdep`, `colcon build`, `colcon test`, `bringup_launch.py` y la prueba de integración, desde el zip | Pasó completa: 51 tests, 3 controladores activos, 6 pasos de integración |

### 7.2 Estabilidad en HOME

El robot arrancó en HOME y se mantuvo 60 s sin moverse, sin que se le mandara ninguna referencia: en 59.972 mensajes de `/joint_states` a 1 kHz, los 6 ejes se desviaron 0,00°. Con la referencia HOME mandada explícitamente, el desvío máximo de la ventana fue de 0,09° en A2 y 0,17° en A3 por la cola de la integral, y con el brazo estirado (el peor caso de gravedad) el error medio de los últimos 5 s fue de 0,000° en los 6 ejes. Los tres controladores quedaron activos.

### 7.3 Sensores

En el PC de desarrollo la cámara publicó a 14,5 Hz (pedida 15) y la IMU a 98,3 Hz (pedida 100), con el lazo de control a 1 kHz y un factor de tiempo real de 0,99. En el contenedor de la prueba en limpio, sin GPU, bajaron a 12,6 Hz y 99,2 Hz: la simulación corre más lenta que el tiempo real y la prueba de integración mide en tiempo simulado por esa razón (§8.5).

### 7.4 Alcance de la mesa

Con cinemática inversa numérica, los tres objetos se alcanzan con la pinza apuntando hacia abajo y dentro de los límites de los ejes:

**Tabla 11.** Poses para llegar a cada objeto (pinza hacia abajo, dedos alineados con el eje Y).

| Objeto | Posición [m] | A1 | A2 | A3 | A4 | A5 | A6 |
|------------|---------------|-------|-------|-------|----|-------|-------|
| Cubo rojo | (0,35; 0,10; 0,57) | −15,9° | −23,3° | 98,7° | 0° | 14,6° | −15,9° |
| Cilindro azul | (0,30; −0,18; 0,58) | 31,0° | −26,1° | 103,1° | 0° | 13,0° | 31,0° |
| Cubo verde | (0,40; 0,28; 0,57) | −35,0° | −10,9° | 63,6° | 0° | 37,2° | −35,0° |

En Gazebo, con la referencia en **rampa de 2 s** entre poses (los 6 ejes avanzan juntos), los 15 puntos del recorrido de los tres objetos quedan a menos de 0,3° de lo pedido, y el **cubo rojo no se mueve** (0,0 mm). El cubo verde, que está girado 29° y no cabe limpio entre los dedos, se desplaza 7,6 mm, y el cilindro azul termina a 220 mm de su lugar: hay contacto en la bajada y rueda fuera de la mesa. No se investigó qué parte de la pinza lo golpea. Se anota en §10.

Con la referencia **en salto**, en cambio, el cubo rojo se movía 56,6 mm al subir: cada eje llega a su ritmo (la muñeca, con su PID, es mucho más rápida que el hombro), la pinza se inclina antes de subir y arrastra el cubo (§8.9).

### 7.5 Control con teclado y joystick

La Figura 10 muestra la respuesta medida. La prueba de integración compara, paso a paso, lo medido en `/joint_states` con lo esperado:

1. Estado inicial: HOME, pinza cerrada.
2. Teclado: 6 × `w`, 4 × `r`, 3 × `t`, 3 × `e` y `a` → A3 +0,30 rad, A4 +0,20, A5 +0,15, A6 +0,15 y pinza en 0,025 m.
3. Joystick X = +1, Y = −0,6 por 2 s → A1 entre +1,00 y +1,10 rad y A2 entre −0,60 y −0,66 rad respecto a HOME.
4. Joystick bajo la zona muerta (0,05) → sin cambios.
5. 100 pulsaciones de `w` → A3 se satura en 2,598 rad (límite 2,618 menos el margen de 0,02).
6. `h` → los 6 ejes vuelven a HOME; la pinza no cambia.

El rango del paso 3 existe porque el nodo integra entre 2,0 y 2,2 s según cuántos ciclos caigan dentro de la ventana del watchdog.

---

## 8. Problemas encontrados y decisiones de ingeniería

### 8.1 Gazebo no encontraba las mallas de KUKA
**Síntoma.** El URDF pide `package://kr4_description/meshes/...` y Gazebo no sabe resolver `package://`. **Decisión.** El launch agrega la carpeta que contiene `kr4_description/` a `GZ_SIM_RESOURCE_PATH`. Se descartó un *environment hook* de colcon porque obliga a recordar un paso extra al ejecutar y el launch lo resuelve solo.

### 8.2 El brazo se iría a la pose estirada al arrancar
**Síntoma (con el control por posición).** El robot partía en HOME pero se iba a la pose con todo en 0. **Causa.** Solo el estado inicial valía HOME; el comando inicial valía 0. **Solución en esa versión.** `initial_value` en ambas interfaces. **Con el PID** el problema desaparece de otra forma: el comando es un torque que parte en 0, y el `pid_controller` toma como referencia la posición medida al activarse (§5.6). Un test comprueba que el HOME de `teleop.yaml` coincide con el estado inicial de cada eje.

### 8.3 Los dedos de la pinza no se movían
**Síntoma.** Al arrancar, la pinza ignoraba los comandos; si se movía el brazo, a veces se destrababan. **Causa.** El límite inferior de los dedos valía 0, igual que la posición cerrada, y en Gazebo (DART) una junta que parte exactamente sobre su límite queda trabada. Antes se sospechó la fricción de la junta; quitarla ayudó solo a uno de los dos dedos. **Solución.** Límite inferior de −2 mm; dos tests lo vigilan. El mismo principio explica los límites blandos de `arm_commander`. Con el PID apareció la otra mitad del problema: A6 acelera mucho más rápido que con el control por posición y empuja los dedos a lo largo de su eje; con un amortiguamiento de 0,5 N·s/m se iban contra el tope de 30 mm y la junta se trababa (la prueba de integración medía 0,030 m en vez de 0,025 m). Con 10 N·s/m los dedos no se mueven y la pinza sigue abriéndose en 0,25 s sin pasarse; un test vigila el valor.

### 8.4 La IMU no tenía dónde apoyarse
Las mallas de KUKA son una pieza por eje, sin superficies planas para el sensor. La IMU se montó en la base de la pinza, que gira con A6. Mide el movimiento de la herramienta, que es lo útil para un brazo.

### 8.5 La prueba del joystick fallaba en el contenedor
En la prueba en limpio, A1 avanzó 0,95 rad en vez de 1,00 a 1,10. Sin GPU la simulación corre más lenta que el tiempo real y la prueba medía los 2 s con el reloj del PC. Ahora usa `use_sim_time`, igual que `arm_commander`.

### 8.6 PID por esfuerzo en vez de control por posición
La primera entrega usaba `JointGroupPositionController` y dejaba que el plugin de Gazebo cerrara el lazo con un control proporcional interno. Es lo que haría el controlador del fabricante en un KUKA real, pero el profesor pidió un controlador con PID, como el ejemplo de clases (`open_ws`). Se pasó el brazo a interfaz de esfuerzo con un `pid_controller` de 6 ejes (§5.6). El costo: hubo que calcular la gravedad y las inercias de cada eje para dar ganancias de partida, sintonizar los seis ejes y subir el lazo a 1 kHz. A cambio, el control es explícito, con ganancias que se pueden defender con números, y responde de 2 a 5 veces más rápido. Se descartó el `joint_trajectory_controller` porque no hay un planificador que entregue trayectorias.

### 8.7 Un solo grado de libertad para la pinza, sin `mimic`
DART no implementa restricciones `mimic`. Bullet Featherstone sí, pero no entrega la velocidad de los links y la IMU mediría velocidad angular 0. Se priorizó la IMU: los dos dedos son dos juntas que reciben siempre el mismo valor.

### 8.8 De Octavius al KR 4 R600
Octavius quedó marcado con el tag de git `octavius-final` y se eliminó de la carpeta. Del control se reutilizó casi todo, porque `arm_logic.py` ya leía las juntas desde el YAML y los límites desde el URDF; cambió el HOME, que ahora es el de KUKA.

### 8.9 La referencia en salto arrastraba los objetos
**Síntoma.** Al probar el alcance con el PID, el cubo rojo se movía 56,6 mm al subir la pinza, y las bajadas al cubo verde y al cilindro azul quedaban con 2,8° y 7,8° de error. **Causa.** Se mandaba la referencia de la pose siguiente de golpe: cada eje la alcanza a su ritmo, y la muñeca (poca inercia, ganancias altas) llega mucho antes que el hombro. La pinza se inclina antes de subir y arrastra lo que tiene cerca. **Solución.** Mandar la referencia en **rampa de 2 s**, con los 6 ejes avanzando juntos. Con eso todos los puntos llegan a menos de 0,3° y el cubo rojo queda intacto. `arm_commander` ya trabaja así: el joystick integra velocidad y el HOME avanza a 0,8 rad/s. Este hallazgo corrige una conclusión anterior: las bajadas no estaban «bloqueadas» solo por geometría.

---

## 9. Solución de problemas frecuentes

**Tabla 12.** Problemas frecuentes.

| Síntoma | Causa / solución |
|---|---|
| `ros2 control` no existe | Falta `ros2controlcli`: ejecutar `rosdep install` (§6.1) |
| Gazebo abre el robot sin mallas o con errores de `package://` | Se lanzó Gazebo sin pasar por `gazebo_launch.py`; hay que agregar la carpeta `share` del workspace a `GZ_SIM_RESOURCE_PATH` (§5.4) |
| La cámara publica a menos de 15 Hz | La simulación corre más lenta que el tiempo real (sin GPU dedicada). No afecta al control |
| `ros2 topic echo` dice *does not appear to be published yet* justo después de lanzar | El *daemon* de la CLI de ROS 2 aún no descubre el tópico: esperar unos segundos |
| Los dedos de la pinza no responden | El límite inferior debe quedar bajo la posición cerrada (§8.3) |
| Los dedos de la pinza se van al tope cuando el brazo se mueve rápido | Falta amortiguamiento en las juntas de los dedos: 10 N·s/m (§8.3) |
| El brazo no responde a una referencia que se publica una sola vez | Un publicador recién creado tarda en conectarse con `pid_controller` y los primeros mensajes se pierden: publicar de forma continua (`arm_commander` lo hace a 50 Hz) |
| La pinza arrastra o tumba objetos al moverse entre poses | Mandar la referencia en rampa (los 6 ejes juntos) y no de golpe (§8.9) |
| `pid_controller` avisa que el anti-windup `legacy` está obsoleto | Usar `antiwindup_strategy: conditional_integration` en cada eje (ya está en `controllers.yaml`) |
| Una prueba da datos vacíos o de otro robot | Hay otra simulación en el mismo `ROS_DOMAIN_ID`: usar un dominio propio (`export ROS_DOMAIN_ID=42`) |
| `No se encontró el paquete micro_ros_agent` | Falta `source ~/microros_ws/install/local_setup.bash`, o usar `agent:=docker` |
| `Permission denied` en el puerto serial | `sudo usermod -aG dialout $USER` y volver a iniciar sesión |
| El LED de la ESP32 sigue parpadeando | Puerto equivocado (`serial_port:=...`) o Monitor Serie abierto |
| El brazo se mueve solo con el joystick suelto | Se tocó el joystick mientras la ESP32 arrancaba (calibración del centro): reiniciar la placa sin tocarlo |
| *"Skipping joint in the URDF named ..."* y Gazebo se cierra | Otro `robot_state_publisher` de una ejecución anterior sigue publicando un modelo distinto en el mismo `ROS_DOMAIN_ID`: cerrarlo |
| Aviso `IMU sensor 'wrist_imu' not found in hardware_info` al arrancar | Es inofensivo: la IMU no es una junta de `ros2_control`, y `gz_ros2_control` lo avisa y la omite |
| Al cerrar con Ctrl+C aparece `gazebo-1 ... exit code -2` | Normal: Gazebo y el agente micro-ROS terminan por la propia señal de Ctrl+C |

---

## 10. Límites, conclusiones y trabajo futuro

**Lo que no se pudo comprobar.**

- **La ESP32 real.** La prueba se hizo con un joystick simulado que publica el mismo mensaje. Las 15 pruebas con la placa están en [`docs/pruebas_hardware.md`](docs/pruebas_hardware.md), pendientes de ejecutar. El firmware cambió de nombre y de tópico sin recompilarse en este PC (no hay `arduino-cli`); en Octavius compiló sin errores y el cambio es solo de nombres.
- **El teclado en una terminal real.** `keyboard_teleop` necesita una terminal interactiva. Se probó `arm_commander` con los mismos mensajes `Joy` y la traducción de teclas con tests unitarios.
- **Capturas de Gazebo y RViz.** No se pudieron capturar las ventanas en el PC de desarrollo; las figuras 2, 4 y 6 son renders del URDF.
- **El cubo verde y el cilindro azul.** Con la referencia en rampa la pinza llega a los dos, pero el cubo verde (girado 29°) no cabe limpio entre los dedos y se desplaza 7,6 mm, y el cilindro azul termina a 220 mm de su lugar. No se investigó qué parte de la pinza lo golpea.

**Lo que el proyecto no hace.** No planifica trayectorias (las poses se alcanzan con rampas lineales en el espacio de las articulaciones, no con una trayectoria planificada), no corre un movimiento PTP a las velocidades del robot real, no planifica con MoveIt y no agarra objetos: la pinza se cierra sobre un cubo sin fricción calibrada. Las ganancias del PID están sintonizadas para este brazo con su pinza (0,33 kg); con otra carga habría que revisarlas.

**Conclusión.** El brazo real de KUKA se integró sin modificar su modelo, y el control del curso funcionó con cambios acotados: casi todo el código de Octavius sirvió, salvo la pose HOME. El control por PID exigió más trabajo: la gravedad y las inercias de cada eje se calcularon a partir del URDF y el cálculo coincidió con lo que mide el simulador, y la sintonía mostró que el error no estaba en la parte integral sino en no tener bastante ganancia proporcional contra la gravedad. Los problemas más caros no estaban en el código propio sino en detalles de Gazebo: las rutas de las mallas, el límite de los dedos y su amortiguamiento.

**Trabajo futuro.** Cerrar las pruebas con la ESP32, planificar movimientos con MoveIt y un `joint_trajectory_controller` sobre el mismo esquema de torque, con configuración propia, compensación de gravedad explícita en vez de apoyarse en la parte integral, una demostración de pick and place con PTP sincronizado, y reutilizar `kr4_description` en la interfaz visual del otro ramo.

---

## 11. Referencias

[1] Open Robotics, "ROS 2 Documentation: Jazzy," 2024. [En línea]. Disponible: https://docs.ros.org/en/jazzy/ (accedido: 1-dic-2026).

[2] Open Robotics, "URDF — Tutorials (ROS 2 Jazzy)," 2024. [En línea]. Disponible: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/URDF-Main.html (accedido: 1-dic-2026).

[3] Open Robotics, "Using Xacro to clean up your code," 2024. [En línea]. Disponible: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Using-Xacro-to-Clean-Up-a-URDF-File.html (accedido: 1-dic-2026).

[4] ros2_control Development Team, "ros2_control and ros2_controllers documentation (Jazzy)," 2024. [En línea]. Disponible: https://control.ros.org/jazzy/index.html (accedido: 1-dic-2026).

[5] Open Robotics, "Gazebo Harmonic documentation: Sensors," 2023. [En línea]. Disponible: https://gazebosim.org/docs/harmonic/sensors (accedido: 1-dic-2026).

[6] Open Robotics, "Use ROS 2 to interact with Gazebo (ros_gz_bridge)," 2023. [En línea]. Disponible: https://gazebosim.org/docs/harmonic/ros2_integration (accedido: 1-dic-2026).

[7] micro-ROS, "First micro-ROS application on Linux / micro-ROS documentation," 2024. [En línea]. Disponible: https://micro.ros.org/docs/tutorials/core/first_application_linux/ (accedido: 1-dic-2026).

[8] ros2_control Development Team, "gz_ros2_control (Jazzy)," 2024. [En línea]. Disponible: https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html (accedido: 1-dic-2026).

[9] T. Foote y M. Purvis, "REP 103: Standard Units of Measure and Coordinate Conventions," 2010. [En línea]. Disponible: https://www.ros.org/reps/rep-0103.html (accedido: 1-dic-2026).

[10] Open Robotics, "sensor_msgs/Joy message definition," common_interfaces, rama jazzy. [En línea]. Disponible: https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Joy.msg (accedido: 1-dic-2026).

[11] M. W. Spong, S. Hutchinson y M. Vidyasagar, *Robot Modeling and Control*, 2.ª ed. Hoboken, NJ, EE. UU.: Wiley, 2020.

[12] micro-ROS, "micro_ros_arduino," repositorio GitHub. [En línea]. Disponible: https://github.com/micro-ROS/micro_ros_arduino (accedido: 1-dic-2026).

[13] Espressif Systems, "ESP32 Series Datasheet," 2024. [En línea]. Disponible: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf (accedido: 1-dic-2026).

[14] KUKA Deutschland GmbH, "KR 4 R600: data sheet," V6.1, 27-may-2022. [En línea]. Disponible: https://uploads.unchainedrobotics.de/media/file_upload/KR%204%20R600%20data%20sheet_5b91b14f.pdf (accedido: 1-dic-2026).

[15] KUKA, "KR C5 micro: small robot controller," 2021. [En línea]. Disponible: https://www.kuka.com/en-de/products/robot-systems/robot-controllers/kr-c5-micro (accedido: 1-dic-2026).

[16] KUKA Hungaria Kft. (kroshu), "kuka_robot_descriptions," repositorio GitHub, commit d2fa437, Apache-2.0. [En línea]. Disponible: https://github.com/kroshu/kuka_robot_descriptions (accedido: 1-dic-2026).

---

## Anexo A. Estructura de archivos

```
Evaluacion_1/
├── README.md                         guía rápida: instalar, compilar, ejecutar
├── DOCUMENTACION.md                  este documento (editable)
├── PLAN_KR4.md                       plan por fases del brazo y resultado de cada una
├── PLAN_PID.md                       plan por fases del control PID y su resultado
├── PLAN_DE_TRABAJO.md                plan del brazo anterior (Octavius), solo registro
├── src/
│   ├── kr4_description/              ament_cmake: el modelo
│   │   ├── urdf/                     robot, kr4_r600, pedestal, gripper, sensors,
│   │   │                             ros2_control, materials, inertial (.xacro)
│   │   ├── meshes/kr4_r600/          mallas visuales (.dae) y de colisión (.stl) de KUKA
│   │   ├── launch/display_launch.py  RViz + sliders
│   │   ├── config/home_pose.yaml     posición inicial de los sliders
│   │   └── rviz/display.rviz
│   ├── kr4_control/                  ament_python: controladores y nodos de comando
│   │   ├── config/                   controllers.yaml (PID), teleop.yaml
│   │   ├── kr4_control/              arm_commander.py, arm_logic.py, keyboard_teleop.py
│   │   └── test/                     tests unitarios y de consistencia
│   └── kr4_bringup/                  ament_cmake: arranque de la simulación
│       ├── launch/                   gazebo_launch.py, bringup_launch.py,
│       │                             microros_agent_launch.py
│       ├── config/                   gz_bridge.yaml, bringup.rviz
│       └── worlds/workcell.sdf       suelo, mesa y tres objetos
├── firmware/kr4_joystick/            ESP32 + micro-ROS
├── referencias_kuka/                 URDF y mallas de KUKA sin modificar, con ORIGEN.md
├── scripts/                          integration_test.py, prueba_escalon.py,
│                                     prueba_sostener_pid.py, probar_alcance.py,
│                                     figuras_ciclo.py, clean_room_test.sh, make_release.sh
├── docs/                             img/, tutorial/ (PDF y DOCX), circuito_joystick.md,
│                                     pruebas_hardware.md, evidencia/
└── presentacion/                     presentación Beamer (PDF y fuentes)
```
