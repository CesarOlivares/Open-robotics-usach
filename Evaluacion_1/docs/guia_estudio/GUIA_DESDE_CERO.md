# Guía de estudio desde cero: cómo funciona el proyecto del KUKA KR 4 R600

Esta guía es para estudiar el proyecto sin saber ROS 2. Tiene tres partes:

- **Parte I. Fundamentos (capítulos 1 a 9).** La base teórica, explicada con analogías y con el proyecto como ejemplo: qué es ROS 2, un paquete, el robot description, RViz, Gazebo, el bridge, los controladores, el PID, los nodos y micro-ROS.
- **Parte II. El proyecto, para estudiarlo (capítulos 10 a 19).** El proyecto completo recorrido con los archivos reales, los números medidos y las razones de cada decisión. Cada capítulo termina con una lista **Para estudiar**.
- **Parte III. Repaso (capítulos 20 a 24).** Resumen de una página, las preguntas que puede hacer el profesor con su respuesta, las cifras para memorizar, un guion para exponer en 15 minutos y el glosario.

No reemplaza a `DOCUMENTACION.md`, que es la versión completa y técnica: la guía es el camino para poder leerla y defenderla.

**Cómo usarla.** Si estás perdido con la base, lee la Parte I en orden. Si ya la manejas, pasa directo a la Parte II. Antes de exponer, repasa la Parte III.

---

## Índice

**Parte I. Fundamentos**

1. [El mapa completo en 2 minutos](#1-el-mapa-completo-en-2-minutos)
2. [ROS 2: nodos, tópicos, mensajes y paquetes](#2-ros-2-nodos-tópicos-y-mensajes)
3. [El robot description: cómo el computador "conoce" al robot](#3-el-robot-description-cómo-el-computador-conoce-al-robot)
4. [RViz y joint_state_publisher: ver el robot sin simular nada](#4-rviz-y-joint_state_publisher-ver-el-robot-sin-simular-nada)
5. [Gazebo: el robot con física](#5-gazebo-el-robot-con-física)
6. [El bridge: el traductor entre Gazebo y ROS](#6-el-bridge-el-traductor-entre-gazebo-y-ros)
7. [ros2_control: para qué sirven los controladores](#7-ros2_control-para-qué-sirven-los-controladores)
8. [PID: qué es y cómo lo usa nuestro proyecto](#8-pid-qué-es-y-cómo-lo-usa-nuestro-proyecto)
9. [Nuestros nodos, el launch y micro-ROS](#9-nuestros-nodos-el-launch-y-micro-ros)

**Parte II. El proyecto, para estudiarlo**

10. [El proyecto de un vistazo](#10-el-proyecto-de-un-vistazo)
11. [El robot: KUKA KR 4 R600](#11-el-robot-kuka-kr-4-r600)
12. [El modelo, archivo por archivo](#12-el-modelo-archivo-por-archivo)
13. [El control, del teclado al torque](#13-el-control-del-teclado-al-torque)
14. [Gazebo, el mundo, los sensores y el bridge](#14-gazebo-el-mundo-los-sensores-y-el-bridge)
15. [micro-ROS y el joystick](#15-micro-ros-y-el-joystick)
16. [Cómo ejecutarlo y probarlo](#16-cómo-ejecutarlo-y-probarlo)
17. [Resultados medidos](#17-resultados-medidos)
18. [Problemas encontrados y decisiones de ingeniería](#18-problemas-encontrados-y-decisiones-de-ingeniería)
19. [Lo que no hace y lo que no se pudo comprobar](#19-lo-que-no-hace-y-lo-que-no-se-pudo-comprobar)

**Parte III. Repaso**

20. [Resumen de una página](#20-resumen-de-una-página)
21. [Preguntas que puede hacer el profesor](#21-preguntas-que-puede-hacer-el-profesor)
22. [Cifras para memorizar](#22-cifras-para-memorizar)
23. [Guion para exponer en 15 minutos](#23-guion-para-exponer-en-15-minutos)
24. [Glosario](#24-glosario)

---

# Parte I. Fundamentos

## 1. El mapa completo en 2 minutos

Imagina un restaurante con cocina.

- **El robot** es el plato que se quiere preparar: un brazo KUKA que se mueve.
- **El robot description** es la **receta escrita**: qué piezas tiene el robot, de qué tamaño, cómo se unen y cuánto puede girar cada unión. Es un archivo de texto, no un robot.
- **Gazebo** es la **cocina de verdad**: ahí el robot tiene peso, gravedad y choques.
- **RViz** es la **ventana de la cocina**: solo muestra lo que pasa, no cocina nada.
- **ROS 2** es el **sistema de comandas**: el papel que va de una persona a otra. Cada persona (nodo) hace una cosa y se pasa los mensajes por una ventanilla (tópico).
- **Los controladores** son los **cocineros que ejecutan la orden**: reciben "el codo a 30°" y se encargan de que la cocina lo haga.
- **El bridge** es el **traductor**: Gazebo y ROS hablan idiomas distintos y alguien tiene que pasar los mensajes de uno al otro.
- **El teclado y el joystick** son el **cliente que pide**.

El camino de una orden, de principio a fin:

```
tecla "w"  →  arm_commander  →  controlador  →  Gazebo mueve el brazo
                                                      │
RViz dibuja el brazo  ←  robot_state_publisher  ←  ángulos medidos
```

![Nodos y tópicos del proyecto](../img/grafo_nodos.png)

*Figura 1. El mismo mapa con los nombres reales. Los cuadros son nodos (programas); los óvalos, tópicos (las ventanillas por donde pasan los mensajes). Lo único que escribe en los controladores es `arm_commander`.*

Si entiendes esta figura, entiendes el proyecto. El resto de la guía explica cada cuadro.

---

## 2. ROS 2: nodos, tópicos y mensajes

**Qué es ROS 2.** No es un sistema operativo ni un programa que corre el robot. Es un **conjunto de reglas y herramientas para que muchos programas pequeños se hablen entre sí**. Se instala sobre Ubuntu.

Tres palabras que lo explican casi todo:

| Palabra | Qué es | Analogía | Ejemplo en el proyecto |
|---|---|---|---|
| **Nodo** | Un programa que hace una cosa | Una persona del equipo con un trabajo | `arm_commander`, `robot_state_publisher` |
| **Tópico** | Un canal con nombre por donde viajan mensajes | Una ventanilla donde se dejan papeles | `/joint_states`, `/kr4/keyboard` |
| **Mensaje** | El contenido, con una forma fija | El formato del papel | `sensor_msgs/Joy` (ejes y botones) |

**Publicar y suscribirse.** Un nodo **publica** en un tópico (deja un papel en la ventanilla) y otro **se suscribe** (revisa la ventanilla). Quien publica no sabe quién lee, y quien lee no sabe quién escribió. Por eso se pueden cambiar piezas sin tocar las demás: el teclado puede reemplazarse por el joystick, y `arm_commander` ni se entera, porque los dos publican el mismo tipo de mensaje (`Joy`).

**Comandos para verlo con tus ojos** (con la simulación corriendo):

```bash
ros2 node list                         # los programas que están vivos
ros2 topic list                        # las ventanillas que existen
ros2 topic echo /joint_states          # leer lo que se publica ahí
ros2 topic hz /kr4/imu                 # cuántas veces por segundo se publica
ros2 topic pub -r 20 /kr4/joystick sensor_msgs/msg/Joy "{axes: [0.5, 0.0]}"   # publicar a mano
```

El último comando es lo que usamos para probar el joystick sin la ESP32: nos hacemos pasar por ella.

**Paquete.** La unidad en que se organiza todo el código de ROS. Está explicada con calma en la sección siguiente.

### 2.1 Qué es un paquete

**Analogía.** Un paquete es una **caja rotulada**. Por fuera tiene una etiqueta con su nombre y una lista de lo que necesita para funcionar ("necesito Gazebo y `xacro`"). Por dentro lleva sus cosas: código, archivos de configuración, modelos 3D. ROS no busca las cosas por la ruta de la carpeta donde están: **las busca por el nombre de la caja**. Por eso, en vez de escribir `/home/cesar/Open_robotics/Evaluacion_1/src/kr4_bringup/launch/...`, escribimos `ros2 launch kr4_bringup bringup_launch.py` y ROS sabe dónde ir a buscar.

**Qué es, en archivos.** Una carpeta que tiene un archivo `package.xml`. Ese archivo es la etiqueta:

```xml
<package format="3">
  <name>kr4_description</name>          <!-- el nombre de la caja -->
  <version>0.1.0</version>
  <description>Modelo URDF/XACRO del brazo ...</description>
  <exec_depend>xacro</exec_depend>                    <!-- lo que necesita -->
  <exec_depend>robot_state_publisher</exec_depend>
</package>
```

Dice cómo se llama, cuál es su tipo de compilación y de qué otros paquetes depende. Con esa lista, el comando `rosdep install` instala solo lo que falta en un PC nuevo.

**Los tres paquetes de nuestro proyecto.**

| | `kr4_description` | `kr4_control` | `kr4_bringup` |
|---|---|---|---|
| Para qué | El **modelo** del robot | **Controlarlo**: PID y nodos de comando | **Arrancar** la simulación |
| Tipo | `ament_python` | `ament_python` | `ament_python` |
| Qué lleva | `urdf/` (los xacro), `meshes/` (las mallas 3D), `launch/` y `rviz/` | `config/` (`controllers.yaml`, `teleop.yaml`) y el código Python de los nodos | `launch/`, `config/` (bridge, RViz) y `worlds/` |
| Archivo de armado | `setup.py`: dice qué carpetas copiar | `setup.py`: carpetas a copiar y programas ejecutables | `setup.py`: dice qué carpetas copiar |
| Código propio | Ninguno: son puros archivos de descripción | `arm_commander`, `keyboard_teleop` | Ninguno: solo launch y configuración |

**"Tipo" ament_python** es el sistema con que se arma la caja. Los tres paquetes usan el mismo, como en clases; en el `package.xml` se declara al final, en `<build_type>ament_python</build_type>`. Existe también `ament_cmake`, que sirve para C++, pero en este proyecto no hay código C/C++ y no lo usamos. Los paquetes que son solo archivos (el modelo, el arranque) llevan un `setup.py` que dice qué carpetas copiar.

**Por qué tres y no uno.** Cada caja tiene un solo trabajo. El modelo se puede llevar a otro lado (por ejemplo, a la interfaz visual de otro ramo) sin cargar con Gazebo ni controladores; el control se puede cambiar (otras ganancias, otro controlador) sin tocar el modelo ni el arranque. Es la misma división del workspace de clases (`arm_robot_description` y `arm_robot_controller`). El controlador en sí, `pid_controller`, no lo escribimos: viene en `ros2_controllers`; `kr4_control` lo configura y le manda las referencias.

**Los paquetes de otros también existen.** Cuando el launch usa `ros_gz_sim`, `controller_manager` o `robot_state_publisher`, esos son **paquetes que ya vienen instalados** con ROS 2 (en `/opt/ros/jazzy`). Nosotros no los escribimos: los pedimos en el `package.xml` y los usamos por su nombre.

**El workspace y el ciclo de trabajo.**

```
Evaluacion_1/              ← el workspace: la repisa donde están todas las cajas
├── src/                   ← aquí viven los paquetes (las cajas)
│   ├── kr4_description/
│   ├── kr4_control/
│   └── kr4_bringup/
├── build/ install/ log/   ← los crea colcon; no se editan ni se suben a git
```

1. **`colcon build`** recorre `src/`, "arma" cada paquete y deja el resultado en `install/`. Hay que repetirlo cada vez que cambias un archivo del paquete.
2. **`source install/setup.bash`** le avisa a **esa terminal** dónde están las cajas recién armadas. Sin este paso, `ros2 launch kr4_bringup ...` dice que no encuentra el paquete. **Hay que hacerlo en cada terminal nueva**, porque cada una parte sin saber nada.
3. Ahora ROS encuentra todo por el nombre.

**Comprobarlo con tus ojos.**

```bash
ros2 pkg list | grep kr4              # debe mostrar kr4_description, kr4_control y kr4_bringup
ros2 pkg prefix kr4_description       # dónde quedó instalado
ros2 pkg executables kr4_control      # los programas que trae: arm_commander y keyboard_teleop
```

**Dónde se nota el nombre del paquete en el proyecto.** En tres lugares que ya viste, y los tres son la misma idea:

- `ros2 launch kr4_bringup bringup_launch.py` → "del paquete `kr4_bringup`, lanza este archivo".
- `$(find kr4_description)/urdf/pedestal.xacro` dentro de un xacro → "busca el paquete `kr4_description` y toma ese archivo".
- `package://kr4_description/meshes/...` en el URDF → "una malla que está dentro del paquete `kr4_description`". Por eso Gazebo necesitaba saber dónde buscar paquetes (capítulo 5).

---

---

## 3. El robot description: cómo el computador "conoce" al robot

Esta es la parte que más confunde, así que va en pasos.

### 3.1 Qué es

El **robot description** es la descripción del robot en un formato que entienden todos los programas de ROS. Dice dos cosas:

1. **Eslabones (`link`)**: las piezas rígidas. Cada una con su forma, su masa y su malla 3D.
2. **Articulaciones (`joint`)**: las uniones entre piezas. Cada una con su tipo (giratoria, deslizante, fija), su eje y su rango.

Un brazo es una cadena: base → eslabón 1 → eslabón 2 → … → herramienta. Las articulaciones son los codos.

### 3.2 URDF y xacro

- **URDF** es el formato (un XML). Escribirlo a mano para un robot de muchas piezas es largo y repetitivo.
- **xacro** es URDF con superpoderes: permite **variables, macros e inclusión de otros archivos**. Un archivo xacro se **procesa** y sale un URDF normal.

Una macro es como una plantilla: la escribes una vez y la usas varias. En nuestro proyecto, KUKA entrega una macro que construye los 6 ejes, y nosotros la usamos así:

```xml
<xacro:kuka_kr4_r600_robot prefix="" package_name="kr4_description"/>
```

Esa sola línea se expande a los 7 eslabones y las 6 articulaciones del brazo.

### 3.3 Cómo se genera (el recorrido real)

```
robot.xacro  ──(xacro)──►  texto URDF  ──►  robot_state_publisher
(+ archivos incluidos)                        │
                                              ├─► publica el texto en  /robot_description
                                              └─► calcula la posición de cada pieza → /tf
```

1. **`robot.xacro`** (en `kr4_description/urdf/`) es el archivo principal. No define piezas: **une** otros archivos con `<xacro:include>`.
2. El comando `xacro robot.xacro` los junta y entrega **un solo URDF**. En el launch esto se hace con `Command(['xacro ', archivo])`.
3. Ese texto se le pasa como **parámetro `robot_description`** al nodo **`robot_state_publisher`**.
4. `robot_state_publisher` hace dos cosas: **publica el texto** en el tópico `/robot_description` (así lo lee quien lo necesite, por ejemplo Gazebo y `arm_commander`) y, usando los ángulos que llegan por `/joint_states`, **calcula dónde está cada pieza** y lo publica en `/tf`.

**`/tf`** (de *transform*) es la lista de "dónde está cada pieza respecto a otra". RViz la usa para dibujar el robot en la posición correcta.

### 3.4 Qué archivos forman nuestro robot

| Archivo | Qué aporta | ¿Quién lo hizo? |
|---|---|---|
| `kr4_r600.xacro` | Los 6 ejes con mallas, inercias y límites | **KUKA** (copia sin editar) |
| `pedestal.xacro` | Placa de piso, columna y caja del controlador | Nosotros |
| `gripper.xacro` | Pinza de dos dedos | Nosotros |
| `sensors.xacro` | Cámara e IMU | Nosotros |
| `ros2_control.xacro` | Cómo se mandan las articulaciones en Gazebo | Nosotros |
| `robot.xacro` | Une todo | Nosotros |

De KUKA usamos **solo el URDF**. Ningún paquete de KUKA para ROS 2.

![Árbol del URDF](../img/arbol_urdf.png)

*Figura 2. El árbol completo del robot. Se lee de arriba hacia abajo: cada flecha es una articulación y cada cuadro un eslabón. Fíjate que `joint_1` a `joint_6` forman una cadena larga, y que al final cuelgan la pinza y los dos sensores.*

**Idea para llevarse:** el robot description **no mueve nada**. Es un plano. Quienes lo usan (RViz, Gazebo, `ros2_control`) lo leen para saber cómo es el robot.

---

## 4. RViz y joint_state_publisher: ver el robot sin simular nada

**RViz** dibuja el robot a partir del `robot_description` y de `/tf`. No tiene física: si no le dices cuánto vale cada ángulo, el robot no se mueve.

Para poder mirar el modelo sin Gazebo hace falta **alguien que invente los ángulos**. Eso hace **`joint_state_publisher_gui`**: abre una ventana con un slider por articulación y publica `/joint_states` con lo que marcan los sliders.

```
sliders ─► joint_state_publisher_gui ─► /joint_states ─► robot_state_publisher ─► /tf ─► RViz
```

```bash
ros2 launch kr4_description display_launch.py
```

Úsalo para revisar que el modelo está bien armado. Los sliders respetan los rangos del fabricante y **parten en HOME** (A2 = −90°, A3 = +90°), no con todo en cero, porque con todo en cero el brazo queda estirado en horizontal.

**`/joint_states`** es el tópico más importante del proyecto: dice **cuánto vale cada articulación ahora** (nombre, posición, velocidad). Cuando simulamos, lo publica `ros2_control` con los ángulos medidos en Gazebo; cuando solo miramos, lo publica el GUI de sliders.

---

## 5. Gazebo: el robot con física

**Gazebo** es un simulador: tiene gravedad, masas, choques y sensores. Es lo más parecido a tener el robot de verdad.

Qué hace falta para meter el robot en Gazebo:

1. **Un mundo** (`worlds/workcell.sdf`): suelo, mesa y tres objetos. Usa formato **SDF**, el idioma propio de Gazebo.
2. **El robot description**, que Gazebo convierte de URDF a SDF por dentro.
3. **Crear el robot en el mundo**: el nodo `ros_gz_sim create` lee el tópico `/robot_description` y lo "aparece" en la simulación (`gazebo_launch.py`).

Detalles que importan:

- **Las inercias** (masa y reparto de masa de cada eslabón) las usa Gazebo y las ignora RViz. Por eso el URDF las trae.
- **Las mallas** se piden como `package://kr4_description/meshes/...`. Gazebo no entiende `package://`, así que el launch le avisa dónde buscar con la variable `GZ_SIM_RESOURCE_PATH`. Esto nos dio problemas y está explicado en `DOCUMENTACION.md` §8.1.
- **Los sensores** (cámara e IMU) se declaran en el URDF dentro de bloques `<gazebo>`. Gazebo los simula y publica sus datos **en sus propios tópicos**, que no son tópicos de ROS. Ahí entra el bridge.

---

## 6. El bridge: el traductor entre Gazebo y ROS

**El problema.** Gazebo y ROS 2 son programas distintos con **sistemas de mensajes distintos**. Cuando la cámara de Gazebo publica una imagen, lo hace en el sistema de Gazebo (`gz-transport`). Ningún nodo de ROS la ve, aunque corran en el mismo PC.

**La solución.** `ros_gz_bridge` (nodo `parameter_bridge`) **escucha de un lado y republica del otro**, convirtiendo el tipo de mensaje. Es como un traductor en una reunión.

**Cómo se configura.** Con un archivo YAML (`config/gz_bridge.yaml`). Cada entrada es **un puente**:

```yaml
- ros_topic_name: "/kr4/camera/image"        # cómo se llama del lado ROS
  gz_topic_name:  "/kr4/camera/image"        # cómo se llama del lado Gazebo
  ros_type_name:  "sensor_msgs/msg/Image"    # tipo de mensaje en ROS
  gz_type_name:   "gz.msgs.Image"            # tipo equivalente en Gazebo
  direction: GZ_TO_ROS                       # quién publica y quién recibe
```

`direction` puede ser `GZ_TO_ROS` (Gazebo publica, ROS recibe: sensores), `ROS_TO_GZ` (al revés) o `BIDIRECTIONAL`.

**Qué pasa por nuestro bridge:**

| Tópico | Tipo | Para qué |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | El reloj de la simulación. Con `use_sim_time:=true`, todos los nodos usan este reloj en vez del del PC |
| `/kr4/camera/image` y `/kr4/camera/camera_info` | `Image`, `CameraInfo` | La cámara |
| `/kr4/imu` | `Imu` | La IMU |

**¿Y los comandos al brazo? ¿Pasan por el bridge?** **No.** Los controladores de `ros2_control` corren **dentro de Gazebo** a través de un plugin (`gz_ros2_control`) y ya hablan ROS directamente. El bridge es solo para lo que Gazebo publica con sus propios mensajes: sensores y reloj. Esta es una pregunta clásica; la respuesta corta es "el bridge es para los sensores y el reloj, el control va por `ros2_control`".

**Cómo comprobar que funciona:** `ros2 topic hz /kr4/imu` debe mostrar unos 100 Hz. Si no hay nada, el puente no está corriendo o el nombre del tópico no coincide en los dos lados.

---

## 7. ros2_control: para qué sirven los controladores

### 7.1 El problema que resuelven

Una articulación real (un motor) no entiende "ve a 30°" de forma mágica. Hay que **cerrar un lazo**: mirar dónde está, compararlo con dónde debería estar, y corregir. Eso es **control**.

Además, un robot real y uno simulado se mandan de formas muy distintas (otro hardware, otros cables, otro programa). Si cada vez tuvieras que reescribir todo, sería un caos.

**`ros2_control` es el estándar de ROS para separar las dos cosas**:

- **Abajo, el hardware**: el motor real, o el simulador. Se le llama *hardware interface*. En nuestro caso, `gz_ros2_control/GazeboSimSystem`, que "habla" con Gazebo.
- **Arriba, los controladores**: la lógica de control, que no sabe si abajo hay un robot real o simulado.
- **En medio, el `controller_manager`**: el gerente. Carga controladores, los activa y los hace correr cada 1 ms (1000 Hz).

```
 tu nodo ──► CONTROLADOR ──► [ interfaces de comando ] ──► HARDWARE (Gazebo o motor real)
                 ▲                                              │
                 └────────── [ interfaces de estado ] ◄─────────┘
```

### 7.2 Interfaces: lo que se manda y lo que se lee

Cada articulación declara qué ofrece (en `ros2_control.xacro`):

| Interfaz | Tipo | Significado |
|---|---|---|
| `position` | comando | "ve a este ángulo" |
| `velocity` | comando | "gira a esta velocidad" |
| `effort` | comando | "aplica este torque" |
| `position` | estado | el ángulo medido (como un encoder) |
| `velocity` | estado | la velocidad medida |

Qué se puede mandar depende de qué ofrezca el hardware. **Elegir la interfaz de comando es elegir cuánto trabajo hace el simulador y cuánto hace tu controlador** (esto importa en el capítulo 8).

### 7.3 Los controladores de nuestro proyecto

Se definen en `config/controllers.yaml`:

| Controlador | Qué hace |
|---|---|
| `joint_state_broadcaster` | **Lee** las interfaces de estado y las publica en `/joint_states`. No mueve nada |
| `pid_controller` | **Un PID por eje** para `joint_1` a `joint_6`: compara la referencia con el ángulo medido y escribe un **torque** en cada junta (capítulo 8) |
| `gripper_controller` | Para los dos dedos de la pinza: copia la apertura pedida a la interfaz de posición |

`gripper_controller` es del tipo `position_controllers/JointGroupPositionController`: lo que publicas es lo que se aplica, no calcula nada. `pid_controller`, en cambio, **sí calcula**: es el que tiene el PID.

**Por qué un controlador necesita los 6 ángulos juntos.** `pid_controller` recibe un solo mensaje (`MultiDOFCommand`) con los 6 valores de referencia. Si el teclado mandara solo A3, no sabría qué hacer con los otros cinco. Por eso existe `arm_commander` (capítulo 9): guarda los 6 ángulos y los manda siempre completos, por el tópico `/pid_controller/reference`.

**Cómo se activan.** Un nodo llamado `spawner` le pide al `controller_manager` que cargue y active cada uno. En el launch se activan los tres juntos, justo cuando el robot ya existe en Gazebo.

```bash
ros2 control list_controllers         # deben aparecer los tres como "active"
ros2 control list_hardware_interfaces # qué interfaces hay y cuáles están "claimed" (en uso)
```

---

## 8. PID: qué es y cómo lo usa nuestro proyecto

### 8.1 Qué es un PID, con la ducha

Estás en la ducha y quieres 38 °C. El agua sale a 30 °C. Decides cuánto abrir la llave caliente:

- **P (proporcional):** abres **en proporción a lo lejos que estás** del objetivo. Muy fría, abres mucho; casi lista, abres poco. Solo con P, **te quedas un poco corto**: cuando la diferencia es pequeña, ya casi no abres.
- **I (integral):** acumulas **el tiempo que llevas con la diferencia**. Si llevas rato en 37,5 °C, insistes un poco más hasta llegar. Corrige ese "quedarse corto". Pero si te pasas con la I, te pasas de caliente.
- **D (derivativo):** miras **qué tan rápido cambia**. Si el agua sube muy rápido, empiezas a cerrar antes de llegar, para no pasarte. Frena y estabiliza.

En fórmula, con *error* = objetivo − medido:

> **salida = Kp · error + Ki · ∫error dt + Kd · d(error)/dt**

`Kp`, `Ki` y `Kd` son las **ganancias**: cuánto pesa cada parte. Afinarlas se llama *sintonizar*. En un brazo, la **salida** de este cálculo suele ser un **torque**.

### 8.2 Dos formas de controlar una articulación

| | Interfaz de **posición** (la pinza, y la primera entrega) | Interfaz de **esfuerzo** (el brazo, y el ejemplo de clases) |
|---|---|---|
| Tú mandas | un ángulo | un torque |
| Quién cierra el lazo | el **simulador** (en un robot real, el controlador del fabricante, el KR C5 micro) | **tu controlador** de ROS, con un PID |
| Controlador de ROS | `JointGroupPositionController` (solo copia) | `pid_controller/PidController` (calcula el torque) |
| Dificultad | Baja | Alta: hay que sintonizar y compensar la gravedad |

### 8.3 ¿Nuestro controlador tiene PID? Sí: el del brazo

**El brazo (A1 a A6) se controla con un PID**, igual que el ejemplo de clases. La primera entrega no lo tenía: mandaba ángulos a la interfaz de posición y dejaba que el plugin de Gazebo cerrara el lazo con un control proporcional interno. El profesor pidió el PID y se cambió. Ahora:

1. **Cada articulación del brazo se manda por esfuerzo.** En `ros2_control.xacro`, el comando de `joint_1` a `joint_6` es `effort`: Gazebo solo aplica el torque que se le pide, y nada más.
2. **Un `pid_controller` calcula ese torque.** En `controllers.yaml`, un solo controlador de tipo `pid_controller/PidController` lleva los 6 ejes (`dof_names`) y las ganancias `p`, `i`, `d` de cada uno. Corre a 1000 veces por segundo.
3. **`arm_commander` ya no manda ángulos al motor, sino una *referencia* al PID.** Publica los 6 ángulos objetivo en `/pid_controller/reference`, y el PID se encarga del resto.

```
tecla "w" → arm_commander → referencia (ángulo objetivo) → PID → torque → Gazebo mueve el eje
                                                              ▲                    │
                                                              └── ángulo medido ◄──┘
```

**La pinza no tiene PID**: sigue con control de posición. Es un mecanismo de dos dedos de 30 g, y el pedido era para las articulaciones del brazo.

### 8.4 De dónde salen las ganancias

Se podrían haber copiado las de clases (`p = 100, i = 0,01, d = 10`), pero esas son para un brazo de dos ejes y con ellas el hombro estirado se quedaría 22° por debajo del objetivo. Se calcularon:

- **Cada eje es distinto.** El hombro (A2) carga casi 40 N·m de gravedad y su inercia es de 1,8 kg·m²; la muñeca (A6) carga nada y tiene 0,0003 kg·m². Una misma ganancia no sirve para los seis.
- **La gravedad fija la `p`.** Con solo `p`, el eje queda por debajo del objetivo en *torque de gravedad ÷ p*. Se pidió que ese error fuera menor que 0,5°, y eso da `p` mínima: 4400 para A2, 1400 para A3.
- **La `d` frena.** Se calcula como `2·√(p·I)`, el amortiguamiento justo para no oscilar ni arrastrarse (amortiguamiento crítico).
- **La `i` es chica.** Solo limpia el error que queda. En A1 y A6, que no cargan gravedad, es 0.

Un descubrimiento en el camino: con una `i` grande, el brazo se **pasaba** del objetivo, y bajarla lo hacía **lento** para asentarse. El problema era que la parte `i` estaba cargando el peso del brazo. Cuando `p` pasó a hacer ese trabajo, `i` pudo ser pequeña y desaparecieron los dos problemas.

Resultado, con un salto de 0,2 rad en cada eje: asentamiento de a lo más 0,30 s, sobrepaso de a lo más 4,8 % y error final menor que 0,06°. La tabla completa está en `DOCUMENTACION.md` §5.6.

![Respuesta al escalón](../img/escalon_pid.png)

*Figura 3. Cada eje responde a un salto de 0,2 rad. El PID (naranja y azul) llega al objetivo mucho más rápido que el control por posición de la primera entrega (gris). Las curvas se montan en 100 %, que es el objetivo.*

### 8.5 Cosas que pasan cuando el control es de verdad

Al pasar a PID aparecieron problemas que el control por posición escondía:

| Síntoma | Causa | Solución |
|---|---|---|
| El cubo se movía al subir la pinza | Se mandaba la pose siguiente **de golpe**: la muñeca (liviana) llega antes que el hombro y la pinza se inclina | Mandar la referencia **en rampa**: los 6 ejes avanzan juntos durante 2 s |
| Un dedo de la pinza medía 0,030 m en vez de 0,025 m | Con el brazo más rápido, A6 empujaba los dedos contra el tope y la junta se trababa | Amortiguamiento de los dedos de 0,5 a 10 N·s/m |
| El brazo no recibía la referencia | Un publicador recién creado tarda en conectarse con el controlador y los primeros mensajes se pierden | Publicar de forma continua (`arm_commander` lo hace a 50 Hz) |
| Aviso de `legacy anti-windup` obsoleto | El anti-windup por defecto se retira en la próxima versión | `antiwindup_strategy: conditional_integration` |

**Anti-windup**, en una frase: si el motor ya está dando el torque máximo y el error sigue grande, la parte `i` seguiría sumando sin que sirva de nada y después daría un tirón. El anti-windup la deja de sumar mientras la salida está saturada.

## 9. Nuestros nodos, el launch y micro-ROS

### 9.1 `arm_commander`: el nodo que junta todo

Reúne las dos fuentes de mando y entrega los 6 ángulos al controlador:

| Entrada | Mueve | Modo |
|---|---|---|
| Joystick (X, Y) | A1, A2 | **velocidad**: mientras lo inclinas, el ángulo avanza |
| Teclas `w/s`, `r/f`, `t/g`, `e/q` | A3, A4, A5, A6 | **paso**: cada pulsación suma 0,05 rad |
| `a` | pinza | abre o cierra |
| `h` | los 6 ejes | vuelve a HOME |

Lo que hace en cada ciclo (50 veces por segundo): toma el ángulo objetivo de cada eje, le suma el movimiento pedido, lo **recorta a los límites** y publica los 6 valores. En fórmula, para el joystick:

> **q ← clamp(q + v · ω_max · Δt, q_min, q_max)**

con *v* la inclinación del joystick (entre −1 y 1), *ω_max* = 0,5 rad/s y Δt = 0,02 s. Si el joystick deja de enviar datos por 0,2 s, A1 y A2 se detienen (*watchdog*, como el interruptor de hombre muerto).

### 9.2 Un launch file

Un **launch file** (`*_launch.py`) es un script que **arranca varios nodos de una vez** con sus parámetros. Sin él, tendrías que abrir diez terminales a mano. `bringup_launch.py` levanta Gazebo, RViz, los controladores, el bridge y `arm_commander`:

```bash
ros2 launch kr4_bringup bringup_launch.py
```

Recibe **argumentos**, por ejemplo `headless:=true` (sin ventana) o `use_microros:=true` (con la ESP32).

### 9.3 micro-ROS: el joystick con la ESP32

Una ESP32 es un microcontrolador, demasiado pequeño para correr ROS 2 completo. **micro-ROS** es una versión liviana: la placa habla un protocolo simple por el cable USB, y un **agente** en el PC lo traduce a ROS 2. Para el resto del sistema, la placa aparece como un nodo más.

```
ESP32 + joystick ──USB──► micro_ros_agent ──► /kr4/joystick ──► arm_commander
```

El firmware solo lee los dos ejes, los normaliza a [−1, 1] y los publica a 20 Hz. No decide nada: la zona muerta, los límites y los ángulos viven en `arm_commander`, donde se ajustan sin reprogramar la placa.

Estado honesto: se probó **sin la placa**, publicando a mano el mismo mensaje. Las pruebas con la ESP32 real están pendientes.

---

# Parte II. El proyecto, para estudiarlo

La Parte I explicó las piezas en general, con el proyecto como ejemplo. Esta parte hace lo contrario: **toma el proyecto y lo recorre completo**, con los archivos reales, los números medidos y las razones de cada decisión. Cada capítulo termina con una lista de **Para estudiar**: lo que deberías poder explicar sin mirar.

---

## 10. El proyecto de un vistazo

### 10.1 Qué se pidió y qué se hizo

**Lo que pedía la pauta** (Evaluación 1 de *Open Robotics*, profesor José Pascal): simular un robot articulado con ROS 2, que se vea en RViz y en Gazebo, con sensores, controlado con `ros2_control` y con teclado, con un mando por micro-ROS, todo lanzado con un solo comando y con su documentación y presentación. Más tarde se agregó una condición: **el robot debe ser un modelo real de la industria, montado sobre su plataforma**, y el controlador de las articulaciones **debe tener PID**.

**Lo que se hizo, en una frase.** Simulamos el brazo industrial KUKA KR 4 R600 sobre su pedestal, **usando solo el URDF que publica KUKA** y agregando por nuestra cuenta el pedestal, la pinza, la cámara, la IMU, el control con PID por esfuerzo y los nodos de manejo.

**El camino que llevó hasta aquí** (sirve para contestar «¿por qué así?»):

1. La primera versión usaba un brazo propio, **Octavius**, de 6 articulaciones.
2. El profesor pidió un **robot real de la industria**, y se reemplazó por el KR 4 R600. Octavius quedó guardado en el tag de git `octavius-final`.
3. El hexápodo que se había hecho en paralelo pasó a ser la **Evaluación 2**.
4. Se hizo una primera entrega con control por posición (tag `entrega-evaluacion-1`).
5. El profesor pidió que el controlador tuviera **PID**, y se rehízo el control del brazo con un `pid_controller` por esfuerzo.

### 10.2 La pauta, requisito por requisito

| # | Requisito | Dónde se cumple |
|---|---|---|
| R1 | Paquete con sus directorios | `kr4_description`, `kr4_control` y `kr4_bringup` |
| R2 | Robot articulado en URDF/XACRO | `robot.xacro` y los archivos que incluye |
| R3 | Modelo en RViz | `display_launch.py` |
| R4 | `joint_state_publisher` | `joint_state_publisher_gui`, sliders que parten en HOME |
| R5 | RobotModel y TF en RViz | `bringup.rviz` |
| R6 | Modelo en Gazebo | `gazebo_launch.py` y `workcell.sdf` |
| R7 | Al menos 2 sensores | cámara RGB e IMU |
| R8 | `ros2_control` y teclado | `pid_controller`, `arm_commander`, `keyboard_teleop` |
| R9 | micro-ROS | firmware `kr4_joystick` y agente (placa física pendiente) |
| R10 | Un solo launch | `bringup_launch.py` |
| R11 | Estructura de carpetas | estándar de ROS 2 |
| R12 | Presentación ≤ 15 min | `presentacion/` |
| R13 | Tutorial PDF y editable | `docs/tutorial/` y `DOCUMENTACION.md` |
| R14 | Entrega reproducible | `make_release.sh` y prueba en un PC limpio con Docker |

### 10.3 El proyecto en una mirada: el mapa de archivos

```
Evaluacion_1/
├── src/kr4_description/        EL MODELO (ament_python: solo archivos)
│   ├── urdf/                   robot, kr4_r600, pedestal, gripper, sensors,
│   │                           ros2_control, materials, inertial (.xacro)
│   ├── meshes/kr4_r600/        mallas 3D de KUKA (.dae y .stl)
│   ├── launch/display_launch.py   RViz + sliders
│   ├── config/home_pose.yaml   posición inicial de los sliders
│   └── rviz/display.rviz
├── src/kr4_control/            CONTROLARLO (ament_python)
│   ├── config/                 controllers.yaml (PID), teleop.yaml
│   ├── kr4_control/            arm_commander, arm_logic, keyboard_teleop
│   └── test/                   28 pruebas
├── src/kr4_bringup/            ARRANCAR LA SIMULACIÓN (ament_python)
│   ├── launch/                 gazebo_launch, bringup_launch, microros_agent_launch
│   ├── config/                 gz_bridge.yaml, bringup.rviz
│   └── worlds/workcell.sdf     suelo, mesa y tres objetos
├── firmware/kr4_joystick/      ESP32 + micro-ROS
├── referencias_kuka/           el URDF de KUKA sin modificar, con su licencia
├── scripts/                    pruebas y herramientas
└── docs/, presentacion/        documentación, tutorial, guía, evidencia, presentación
```

![El robot sobre su pedestal](../img/modelo_home.png){width=80%}

*Figura 4. El robot en HOME con su pedestal, el KR C5 micro (la caja oscura) y la mesa de trabajo. Es un render del mismo URDF que usa Gazebo.*

**Para estudiar:** (1) la frase de qué se hizo; (2) la historia Octavius → KR 4 → PID y por qué cada cambio; (3) en qué paquete vive el modelo y en cuál el control; (4) qué es de KUKA y qué es nuestro.

---

## 11. El robot: KUKA KR 4 R600

### 11.1 Qué es

Un brazo industrial pequeño de la familia **KR AGILUS** de KUKA: 6 ejes, pensado para tareas rápidas y precisas (montaje, manipulación liviana). Se monta en piso, techo, muro o en ángulo. Lo maneja un controlador propio de KUKA, el **KR C5 micro**.

| Dato (hoja de datos de KUKA, V6.1) | Valor |
|---|---|
| Alcance máximo | 601 mm |
| Carga nominal | 3 kg (máxima 4,63 kg solo en condiciones especiales) |
| Repetibilidad | ± 0,015 mm |
| Peso | ≈ 27 kg |
| Huella de la base | 179 × 179 mm |
| Controlador KR C5 micro | 300 × 134 × 392 mm |

### 11.2 Los seis ejes

| Eje | Qué mueve | Rango | Velocidad máx. | Torque máx. |
|---|---|---|---|---|
| A1 | gira toda la base | ± 170° | 336 °/s | 119,0 N·m |
| A2 | el hombro (inclina el brazo) | −195° / +40° | 336 °/s | 105,9 N·m |
| A3 | el codo | −115° / +150° | 487 °/s | 54,3 N·m |
| A4 | gira el antebrazo | ± 185° | 600 °/s | 11,8 N·m |
| A5 | inclina la muñeca | ± 120° | 529 °/s | 12,3 N·m |
| A6 | gira la herramienta | ± 350° | 800 °/s | 6,9 N·m |

Los **rangos** vienen de la hoja de datos; las **velocidades y los torques**, de los atributos `limit` del URDF de KUKA. Los torques son importantes: son el tope de lo que el PID puede pedir a cada motor.

### 11.3 La pose HOME

**HOME** es la pose de partida de KUKA: **A1 = 0°, A2 = −90°, A3 = +90°, A4 = A5 = A6 = 0°**. Deja el brazo con el hombro vertical y el antebrazo hacia adelante. El TCP (la punta de la herramienta) queda a **385 mm hacia adelante y 640 mm sobre la base del brazo**. Con todos los ejes en 0, en cambio, el brazo queda estirado en horizontal, que no es una pose útil ni estable. El proyecto **arranca siempre en HOME**.

**Convención de signos de KUKA.** A1 positivo gira en sentido horario visto desde arriba; A2 positivo inclina el brazo hacia adelante. El URDF de KUKA ya respeta esto: no hubo que invertir nada.

### 11.4 De dónde viene el modelo y qué es nuestro

| De KUKA (solo el URDF) | Nuestro |
|---|---|
| La macro con los 6 ejes, sus masas, inercias y límites | El pedestal y la caja del controlador |
| Las mallas 3D (visuales y de colisión) | La pinza de dos dedos |
| | La cámara y la IMU |
| | `ros2_control`, el PID, el mundo de Gazebo, los launch y los nodos |

El URDF viene del repositorio oficial `kroshu/kuka_robot_descriptions` (commit `d2fa437`, licencia Apache-2.0). **No se usa ningún paquete de KUKA para ROS 2**: ni el soporte de Gazebo, ni el de MoveIt, ni los drivers. Solo el URDF, copiado sin modificar en `referencias_kuka/` y usado desde `kr4_description`.

**Para estudiar:** (1) los datos clave del robot (601 mm, 3 kg, 6 ejes, ±0,015 mm); (2) qué es HOME y por qué se parte ahí; (3) qué hace cada eje; (4) la regla «de KUKA solo el URDF».

---

## 12. El modelo, archivo por archivo

### 12.1 `robot.xacro`: el archivo que une todo

No define piezas: **incluye** los demás archivos y los conecta. El árbol que arma:

```
world → pedestal_base → base_link → joint_1 … joint_6 → tool0 → gripper_base_link
                                                                  ├─ dedo izquierdo y derecho
                                                                  ├─ camera_link → camera_optical_link
                                                                  └─ imu_link
```

El fragmento que conecta el pedestal con el brazo:

```xml
<xacro:kuka_kr4_r600_robot prefix="" package_name="kr4_description"/>
<joint name="pedestal_base-base_link" type="fixed">
  <parent link="pedestal_base"/>
  <child link="base_link"/>
  <origin xyz="0 0 ${pedestal_height}"/>
</joint>
```

La primera línea es la macro de KUKA (una línea que se expande a 7 eslabones y 6 articulaciones). La junta fija sube la base del brazo hasta **585 mm del piso**, la altura del pedestal. **Todo cuelga de una sola raíz** (`world → pedestal_base`): así Gazebo ve un único modelo atornillado al piso.

### 12.2 `pedestal.xacro`: lo que KUKA no trae

Cajas con medidas reales:

| Pieza | Medidas | Para qué |
|---|---|---|
| Placa de piso | 800 × 450 × 20 mm | apoyo de todo |
| Columna | 160 mm de lado, 550 mm de alto | sube el brazo |
| Placa superior | 240 mm de lado | cubre la huella de 179 mm del brazo |
| KR C5 micro | 300 × 134 × 392 mm | el controlador real, apoyado en la placa de piso |

La base del brazo queda a 20 + 550 + 15 = **585 mm** del piso. El controlador es solo una caja: no hace nada en la simulación, pero representa el equipo real.

### 12.3 `gripper.xacro`: la pinza

Una pinza genérica de dos dedos, porque KUKA vende el brazo sin herramienta.

| Dato | Valor |
|---|---|
| Base | 60 × 80 × 40 mm, 0,25 kg |
| Cada dedo | 30 × 10 × 50 mm, 0,03 kg |
| Recorrido de cada dedo | de −2 mm a 30 mm (abierta: comando de 25 mm → 50 mm entre los dedos) |
| Amortiguamiento de los dedos | 10 N·s/m |
| Masa total (pinza + sensores) | ≈ 0,33 kg, contra los 3 kg de carga nominal |

Tres decisiones que conviene saber explicar:

- **Un solo grado de libertad.** Los dos dedos son dos juntas que reciben **siempre el mismo valor**; como el eje del dedo derecho apunta al lado contrario, se mueven en espejo. No se usa `<mimic>` (un dedo que copia al otro) porque el motor de física de Gazebo, DART, no lo implementa.
- **Límite inferior en −2 mm.** Con el límite inferior en 0, igual que la posición cerrada, DART trababa la junta al partir. Con −2 mm, la posición «cerrada» (0) cae dentro del recorrido.
- **Amortiguamiento de 10.** Con el brazo por PID, A6 acelera tan rápido que empujaba los dedos contra el tope. Con 0,5 se trababan; con 10 no se mueven.

### 12.4 `sensors.xacro`: cámara e IMU

Cada sensor tiene dos partes: un `link` con una junta fija que lo ubica, y un bloque `<gazebo>` que lo declara para el simulador.

| | Cámara RGB | IMU |
|---|---|---|
| Dónde | cara lateral (+x) de la base de la pinza | cara opuesta (−x) |
| Datos | 640 × 480, 15 Hz, campo de visión de 60°, ruido gaussiano de 0,007 | orientación, velocidad angular, aceleración, a 100 Hz |
| Tópico | `/kr4/camera/image`, `/kr4/camera/camera_info` | `/kr4/imu` |

**La cámara mira hacia donde apuntan los dedos** (eye-in-hand): su eje óptico coincide con la dirección de la pinza. Su frame óptico sigue la convención REP-103: z hacia adelante, x a la derecha, y hacia abajo.

**La IMU va en la base de la pinza**, no sobre la muñeca, porque las mallas de KUKA son una sola pieza por eje y no hay una superficie donde apoyarla. Gira con A6 y mide el movimiento de la herramienta.

![Imagen de la cámara](../img/camara_sobre_rojo.png){width=60%}

*Figura 5. Lo que ve la cámara de la pinza sobre el cubo rojo: los dos dedos arriba, el cubo entre ellos y, abajo, la sombra del brazo.*

### 12.5 `ros2_control.xacro`: cómo se manda cada articulación

Aquí se declara qué se puede **mandar** y qué se puede **leer** de cada junta. Para los 6 ejes del brazo:

```xml
<xacro:macro name="effort_joint" params="name initial:=0.0">
  <joint name="${name}">
    <command_interface name="effort">          <!-- se manda un TORQUE -->
      <param name="initial_value">0.0</param>
    </command_interface>
    <state_interface name="position">          <!-- se lee el ángulo -->
      <param name="initial_value">${initial}</param>   <!-- HOME -->
    </state_interface>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>
</xacro:macro>
```

Y se usa así: `joint_2` con `initial="-1.5707963"` y `joint_3` con `initial="1.5707963"` (el HOME de KUKA). La pinza usa una macro parecida con interfaz de **posición**.

El archivo declara también el plugin de hardware `gz_ros2_control/GazeboSimSystem` y el plugin de Gazebo que levanta el `controller_manager` y le entrega `controllers.yaml`.

### 12.6 Cómo comprobar que el modelo está bien

```bash
xacro src/kr4_description/urdf/robot.xacro > /tmp/kr4.urdf && check_urdf /tmp/kr4.urdf
ros2 launch kr4_description display_launch.py       # sliders y RViz
python3 -m pytest src/kr4_description/test/test_robot_model.py
```

`test_robot_model.py` compara el modelo con la hoja de datos: rangos de los 6 ejes, altura del pedestal, TCP en HOME (385, 0, 640 mm), alcance de 601 mm, pinza y sensores.

**Para estudiar:** (1) qué une `robot.xacro` y cómo queda el árbol; (2) por qué todo cuelga de una raíz; (3) las medidas del pedestal y por qué 585 mm; (4) las tres decisiones de la pinza; (5) dónde está cada sensor y hacia dónde mira; (6) qué significa «comando effort, estado position».

---

## 13. El control, del teclado al torque

Este es el corazón del proyecto. Se explica siguiendo **una orden** de principio a fin.

### 13.1 El camino de una orden, en 8 pasos

Supongamos que presionas `w` (subir A3):

1. **`keyboard_teleop`** lee la tecla y publica un `sensor_msgs/Joy` en `/kr4/keyboard`, con `axes = [1, 0, 0, 0]` (primer eje: A3, positivo). No sabe de ángulos ni de límites.
2. **`arm_commander`** recibe el mensaje y suma un **paso de 0,05 rad** (≈ 2,9°) al ángulo objetivo de A3.
3. Lo **recorta a los límites blandos** del eje (el límite del URDF menos 0,02 rad).
4. Cada 20 ms publica los **6 ángulos objetivo** en `/pid_controller/reference` (`MultiDOFCommand`: nombres y valores).
5. **`pid_controller`**, dentro de Gazebo y a 1000 Hz, calcula para cada eje el error (referencia menos ángulo medido) y de ahí un **torque**.
6. **`gz_ros2_control`** entrega ese torque a la articulación de la simulación.
7. **Gazebo** integra la física: el eje se mueve.
8. **`joint_state_broadcaster`** publica el ángulo medido en `/joint_states`, que cierra el lazo (lo lee el PID) y alimenta a RViz y a `arm_commander`.

Dos fuentes de mando, un solo punto de entrada: el joystick sigue el mismo camino desde el paso 2.

### 13.2 `arm_commander`: por qué existe y qué hace

`pid_controller` necesita **los 6 ángulos de referencia juntos**, en un solo mensaje. Si el teclado y el joystick publicaran directo, cada uno sobrescribiría lo que mandó el otro. `arm_commander` **guarda el vector objetivo completo** y lo actualiza con las dos fuentes.

**Quién mueve cada eje:**

| Entrada | Eje | Modo | Cómo |
|---|---|---|---|
| Joystick eje X | A1 | velocidad | mientras lo inclinas, el ángulo avanza |
| Joystick eje Y | A2 | velocidad | idem |
| `w` / `s` | A3 | paso | ± 0,05 rad por pulsación |
| `r` / `f` | A4 | paso | idem |
| `t` / `g` | A5 | paso | idem |
| `e` / `q` | A6 | paso | idem |
| `a` | pinza | alterna | abre (25 mm por dedo) o cierra |
| `h` | los 6 ejes | automático | vuelve a HOME a 0,8 rad/s |

**El lazo principal** (cada 20 ms; es la función `on_timer` de `arm_commander.py`):

```python
if self.homing:
    for joint, home in zip(self.arm_joints, self.home_pose):
        self.target[joint] = step_toward(self.target[joint], home, max_delta)
elif self.joystick_alive():
    for joint, axis in zip(self.joystick_joints, self.joystick_axes):
        self.target[joint] = integrate_velocity(
            self.target[joint], axis, self.max_velocity, self.dt, self.limits[joint])

self.arm_pub.publish(MultiDOFCommand(
    dof_names=self.arm_joints,
    values=[self.target[j] for j in self.arm_joints]))
```

**Las fórmulas** (viven en `arm_logic.py`, sin dependencias de ROS, para poder probarlas con tests):

- **Joystick:** `q ← clamp(q + v · ω_max · Δt, q_min, q_max)`, con *v* la inclinación en [−1, 1], ω_max = 0,5 rad/s y Δt = 0,02 s. Con *v* = 1 avanza 0,01 rad por ciclo, 28,6 °/s.
- **Teclado:** `q ← clamp(q + d · 0,05, q_min, q_max)`, con *d* = ±1.
- **HOME:** `step_toward` acerca cada eje a su valor de HOME avanzando como máximo 0,8 rad/s · Δt: no salta.

**Cuatro protecciones:**

| Protección | Qué hace | Por qué |
|---|---|---|
| **Límites blandos** | achica cada rango 0,02 rad por lado | comandar el tope exacto traba la junta en Gazebo |
| **Zona muerta** (0,1) | lecturas del joystick menores que 0,1 valen 0 | un joystick suelto nunca da exactamente 0 |
| **Watchdog** (0,2 s) | sin datos del joystick, A1 y A2 se detienen | si se corta el cable, el brazo no sigue con la última inclinación |
| **Estado inicial** | parte del ángulo medido en `/joint_states` | para que el brazo no salte al primer comando |

**Dos cosas que se olvidan.** (1) `arm_commander` usa **tiempo simulado** (`use_sim_time`): su temporizador depende del reloj `/clock` que llega por el bridge. (2) Publica la referencia **de forma continua** a 50 Hz: un publicador recién creado tarda en conectarse con el controlador y los primeros mensajes se pierden.

### 13.3 El PID, con los números del proyecto

Para **cada eje**, con *error* = referencia − posición medida:

> **torque = p · error + i · ∫error dt + d · d(error)/dt**

`controllers.yaml` (resumen):

```yaml
pid_controller:
  type: pid_controller/PidController
  ...
  dof_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
  command_interface: effort
  reference_and_state_interfaces: ["position"]
  gains:
    joint_2:
      p: 4400.0
      i: 1500.0
      d: 180.0
      u_clamp_min: -105.9      # la salida se satura en el torque máximo del eje
      u_clamp_max: 105.9
      antiwindup_strategy: conditional_integration
```

| Eje | Torque de gravedad [N·m] | Inercia máx. [kg·m²] | p | i | d |
|---|---|---|---|---|---|
| A1 | 0 | 1,83 | 1150 | 0 | 92 |
| A2 | **37,9** | 1,78 | **4400** | 1500 | 180 |
| A3 | 12,0 | 0,352 | 1400 | 500 | 44 |
| A4 | 0,3 | 0,0063 | 34 | 10 | 0,92 |
| A5 | 0,6 | 0,0062 | 60 | 18 | 1,2 |
| A6 | 0 | 0,00028 | 1,0 | 0 | 0,034 |

**Cómo se diseñaron las ganancias** (la pregunta más probable):

1. **Calcular la gravedad.** Con las masas y los centros de masa del URDF se calculó el torque que hace la gravedad sobre cada eje. El peor caso es el brazo estirado: **37,9 N·m en A2**, el 36 % del límite del motor.
2. **Elegir `p` para que la gravedad sola no lo hunda.** Con solo `p`, el eje queda por debajo del objetivo en *torque de gravedad ÷ p*. Se pidió menos de 0,5°, que da `p ≥ torque ÷ 0,0087 rad`. Por eso A2 pide `p = 4400`.
3. **Elegir `d` para que no oscile.** `d = 2·√(p·I)`, con *I* la inercia: el amortiguamiento crítico, el justo para no pasarse ni arrastrarse.
4. **Dejar `i` chica.** Solo limpia el residuo. En A1 y A6, que no cargan gravedad, es 0.
5. **Saturar la salida** en el torque máximo de cada eje (los `effort` del URDF) y usar **anti-windup** (`conditional_integration`): si el motor ya da el máximo, la parte `i` deja de acumular.
6. **Subir el lazo a 1000 Hz.** La muñeca tiene muy poca inercia (A6: 0,0003 kg·m²) y a 100 Hz oscilaría.

**La prueba de que el cálculo estaba bien.** Con el brazo estirado, el PID entrega **−37,93 N·m en A2 y −11,95 N·m en A3**: son los 37,9 y 12,0 que se habían calculado antes de escribir una sola línea de control.

**La lección de la sintonía.** Con las ganancias de partida (`i = 2·p`), A1 a A3 se pasaban 10 a 13 % y tardaban más de 1 s. Bajar `i` redujo el sobrepaso pero alargó el asentamiento a unos 2 s. El problema era que la parte `i` estaba **cargando el peso del brazo**. Cuando `p` asumió ese trabajo, `i` pudo ser pequeña y los dos problemas desaparecieron.

**Un detalle de arranque.** `pid_controller` toma como referencia la **posición medida al activarse**. Por eso, al lanzar, el brazo sostiene HOME sin saltar: medido en dos lanzamientos limpios, ningún eje se aleja más de 0,005°.

### 13.4 La pinza

Sigue con control de **posición** (`gripper_controller`, `JointGroupPositionController`): copia la apertura pedida a la interfaz de posición. El pedido era para las articulaciones del brazo, y son dos dedos de 30 g; sintonizar dos PID más no aportaba. Se abre y se cierra en 0,25 s sin pasarse.

### 13.5 Qué pasa si…

| Si… | Entonces… |
|---|---|
| se corta el cable del joystick | A1 y A2 se detienen en 0,2 s (watchdog) |
| se apaga `arm_commander` | el PID sigue sosteniendo la última referencia: el brazo se queda quieto |
| se apaga el `pid_controller` | nadie sostiene el brazo: cae por su peso |
| se comanda más torque del que da el motor | la salida se satura en el límite de cada eje |
| se manda una pose de golpe | cada eje llega a su ritmo y la pinza se inclina antes de subir (por eso se manda en rampa) |
| se quita el bridge | el control sigue vivo, pero se pierden cámara, IMU y `/clock`; sin `/clock`, `arm_commander` deja de actuar |

**Para estudiar:** (1) los 8 pasos de una orden, de memoria; (2) qué hace `arm_commander` y por qué existe; (3) la fórmula del PID y qué es cada parte; (4) cómo se diseñó cada ganancia (gravedad → `p`, amortiguamiento → `d`); (5) por qué `i` es chica; (6) la prueba de los 37,9 N·m; (7) por qué 1000 Hz; (8) por qué la pinza no tiene PID.

---

## 14. Gazebo, el mundo, los sensores y el bridge

### 14.1 `gazebo_launch.py`, paso a paso

1. **Se agrega la carpeta del paquete a `GZ_SIM_RESOURCE_PATH`.** Gazebo no entiende `package://kr4_description/...`; busca carpetas dentro de esa variable.
2. **Gazebo abre el mundo** `workcell.sdf` (en modo `headless:=true`, sin ventana).
3. **`robot_state_publisher` publica el URDF** en `/robot_description` (con la ruta de `controllers.yaml` incluida).
4. **`ros_gz_sim create`** lee `/robot_description` y crea el robot en el mundo, con el nombre `kr4`. Al cargarse, el plugin `gz_ros2_control` levanta el `controller_manager` **dentro** de Gazebo.
5. **Cuando `create` termina, un solo spawner activa los tres controladores**: `joint_state_broadcaster`, `pid_controller` y `gripper_controller`. Van juntos para acortar el tiempo en que nadie sostiene el brazo.
6. **`ros_gz_bridge` pasa** el reloj, la cámara y la IMU a ROS.
7. **RViz** (opcional) muestra el modelo, la TF y la imagen de la cámara.

### 14.2 El mundo

`workcell.sdf` es una celda de trabajo hecha con primitivas (no descarga modelos de internet, así funciona sin conexión):

| Elemento | Posición / medidas |
|---|---|
| Suelo | plano de 20 × 20 m |
| Mesa | cubierta de 0,60 × 0,90 m, superficie a **0,55 m**, desde x = 0,15 m delante del robot |
| Cubo rojo | (0,35; 0,10; 0,57), arista 40 mm |
| Cilindro azul | (0,30; −0,18; 0,58), radio 20 mm y alto 60 mm |
| Cubo verde | (0,40; 0,28; 0,57), girado 0,5 rad (≈ 29°) |

El paso de la física es de 1 ms. El motor de física es DART, el predeterminado de Gazebo Harmonic.

### 14.3 El bridge

`gz_bridge.yaml` tiene una entrada por tópico; todas en dirección `GZ_TO_ROS` (Gazebo publica, ROS recibe):

```yaml
- ros_topic_name: "/kr4/camera/image"
  gz_topic_name:  "/kr4/camera/image"
  ros_type_name:  "sensor_msgs/msg/Image"
  gz_type_name:   "gz.msgs.Image"
  direction: GZ_TO_ROS
```

| Tópico | Tipo | Para qué |
|---|---|---|
| `/clock` | `Clock` | reloj de la simulación (`use_sim_time`) |
| `/kr4/camera/image`, `/kr4/camera/camera_info` | `Image`, `CameraInfo` | cámara |
| `/kr4/imu` | `Imu` | IMU |

**Lo que no pasa por el bridge:** los comandos al brazo. `ros2_control` corre dentro de Gazebo y ya habla ROS.

### 14.4 Frecuencias medidas

| | Pedida | Medida (PC de desarrollo) | Medida (contenedor sin GPU) |
|---|---|---|---|
| Cámara | 15 Hz | 14,5 Hz | 12,6 Hz |
| IMU | 100 Hz | 98,3 Hz | 99,2 Hz |
| Factor de tiempo real | 1,0 | 0,99 | menor que 1 |

En el contenedor la simulación va más lenta que el tiempo real. Por eso la prueba de integración mide en **tiempo simulado**: si midiera con el reloj del PC, los tiempos no coincidirían.

**Para estudiar:** (1) los 7 pasos del launch y por qué ese orden; (2) por qué `package://` obligó a `GZ_SIM_RESOURCE_PATH`; (3) qué hay en el mundo y dónde; (4) qué pasa por el bridge y qué no; (5) por qué se usa tiempo simulado.

---

## 15. micro-ROS y el joystick

**El problema.** Una ESP32 es un microcontrolador, demasiado pequeño para correr ROS 2 completo. **La solución.** micro-ROS: la placa habla un protocolo liviano (XRCE-DDS) por el cable USB serial, y un **agente** en el PC lo traduce a DDS, el idioma de ROS 2. Para el resto del sistema, la placa aparece como un nodo más: `/kr4_joystick`.

```
ESP32 + joystick ──USB serial 115200──► micro_ros_agent ──► /kr4/joystick ──► arm_commander
```

**El firmware** (`kr4_joystick.ino`) hace tres cosas y nada más:

1. **Calibra** al encender: mide el centro real de cada eje con el joystick suelto (promedio de 64 lecturas). Por eso no se debe tocar la palanca al arrancar.
2. **Lee y normaliza** cada 50 ms (ADC de 12 bits, promedio de 8 muestras): `(raw − centro) / (máximo − centro)`, lado por lado, hasta [−1, 1].
3. **Publica** un `sensor_msgs/Joy` con `axes = [x, y]` y `buttons = [botón]` a **20 Hz**.

**La ESP32 no decide nada.** La zona muerta, los límites y los ángulos viven en `arm_commander`, donde se ajustan en `teleop.yaml` sin reprogramar la placa. El circuito (alimentar el joystick con **3V3, no 5 V**) está en `docs/circuito_joystick.md`.

**Estado honesto.** Se probó **sin la placa**, publicando a mano el mismo mensaje con `ros2 topic pub`: con X = +1 durante 3 s, A1 avanzó hasta 2,70 rad; con Y = +1 durante 2 s, A2 pasó de −1,571 a −0,471 rad; al dejar de publicar, ambos se detuvieron. Las pruebas con la placa real (H1 a H15 en `docs/pruebas_hardware.md`) y recompilar el firmware desde el Arduino IDE están **pendientes**.

**Para estudiar:** (1) por qué hace falta un agente; (2) qué hace el firmware y qué no; (3) por qué 3V3; (4) qué se probó y qué falta.

---

## 16. Cómo ejecutarlo y probarlo

### 16.1 Ejecutar

```bash
cd ~/Open_robotics/Evaluacion_1
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch kr4_bringup bringup_launch.py        # Gazebo + RViz + control, todo
ros2 run kr4_control keyboard_teleop             # en otra terminal (necesita una terminal propia)
```

`bringup_launch.py` acepta argumentos: `headless:=true` (sin ventana), `use_rviz:=false`, `use_microros:=true` con `serial_port:=/dev/ttyUSB0` y `agent:=native` o `docker`.

### 16.2 Las pruebas: qué se prueba y con qué

**47 pruebas automáticas** (`colcon test`), sin abrir Gazebo:

| Grupo | Cantidad | Qué comprueban |
|---|---|---|
| Lógica de control (`test_arm_logic.py`) | 10 | las fórmulas: límites blandos, zona muerta, paso, rampa a HOME, teclas |
| Consistencia (`test_config_consistency.py`) | 15 | que URDF, `controllers.yaml`, `teleop.yaml` y el firmware nombren las mismas cosas |
| Modelo (`test_robot_model.py`) | 12 | rangos contra la hoja de datos, pedestal, TCP en HOME, alcance, pinza, sensores |
| Estilo en `kr4_control` | 3 | flake8, pep257, copyright |
| Estilo en `kr4_description` | 3 | flake8, pep257, copyright |
| Estilo en `kr4_bringup` | 3 | flake8, pep257, copyright |
| Bridge (`test_bridge.py`, en `kr4_bringup`) | 1 | que cada sensor del URDF tenga su puente a ROS |

**Pruebas con la simulación corriendo** (en `scripts/`):

| Script | Qué mide |
|---|---|
| `integration_test.py` | 6 pasos: estado inicial, teclado, joystick, zona muerta, saturación de A3 y HOME |
| `prueba_escalon.py` | respuesta al escalón de 0,2 rad en cada eje (sobrepaso, asentamiento, error final) |
| `prueba_sostener_pid.py` | el PID sostiene el brazo contra la gravedad (HOME 60 s, estirado 20 s) |
| `probar_alcance.py` | lleva la pinza a los 3 objetos y mide el error y si los mueve |
| `figuras_ciclo.py` | graba un ciclo de movimiento y dibuja las figuras de la documentación |

**Prueba en un PC limpio** (`clean_room_test.sh`): un contenedor Docker con `ros:jazzy` sin nada instalado descomprime el zip de entrega, instala dependencias con `rosdep`, compila, corre los 47 tests, levanta la simulación y ejecuta la prueba de integración. Es la forma de comprobar que el profesor podrá reproducir todo.

**Un consejo práctico:** si tienes otra simulación de ROS 2 corriendo (por ejemplo, el hexápodo), usa `export ROS_DOMAIN_ID=42` en las terminales de este proyecto. Dos simulaciones en el mismo dominio se mezclan los tópicos y las pruebas dan resultados raros.

**Para estudiar:** (1) el comando que lanza todo y sus argumentos; (2) qué prueba cada grupo de tests; (3) qué es la prueba en limpio y por qué se hizo.

---

## 17. Resultados medidos

Todo lo que se afirma tiene una medición detrás. Las fuentes están en `docs/evidencia/`.

| Qué | Resultado | Cómo se midió |
|---|---|---|
| Pruebas automáticas | 47 de 47 | `colcon test` |
| Rangos de los 6 ejes | coinciden con la hoja de datos | `test_robot_model.py` |
| Alcance del brazo | 601 mm | `test_robot_model.py` |
| TCP en HOME | (385, 0, 640) mm sobre la base | `test_robot_model.py` y `tf2_echo` |
| HOME recién lanzado, 60 s | 0,00° de desvío en los 6 ejes | `prueba_sostener_pid.py` (59.972 muestras a 1 kHz) |
| Brazo estirado (peor gravedad) | 0,000° de error; torque A2 −37,93 N·m | `prueba_sostener_pid.py` |
| Escalón de 0,2 rad | sobrepaso ≤ 4,8 %, asentamiento ≤ 0,30 s, error final ≤ 0,06° | `prueba_escalon.py` |
| Respuesta vs control por posición | de 2 a 5 veces más rápida | `prueba_escalon.py` |
| Referencia vs medido en el ciclo | diferencia máxima 4,2° (rampa del joystick) y ≈ 2,9° en saltos del teclado | `figuras_ciclo.py` |
| Cámara / IMU | 14,5 Hz / 98,3 Hz | `ros2 topic hz` |
| Prueba de integración | 6 de 6 pasos | `integration_test.py` |
| Cubo rojo con rampa de 2 s | 0,0 mm movido; 15 puntos a < 0,3° | `probar_alcance.py` |
| PC limpio (Docker) | completa | `clean_room_test.sh` |

![Referencia y posición medida](../img/grafico_respuesta_articular.png){width=90%}

*Figura 6. Un ciclo de movimiento medido en Gazebo: la referencia que manda `arm_commander` (azul) y la posición medida (naranja). El eje sigue a la referencia con una diferencia máxima de 4,2° en la rampa del joystick y unos 2,9° en los saltos del teclado.*

**La gráfica del escalón** (Figura 3, en el capítulo 8) es la que mejor muestra el PID: cada eje sube hasta el 100 % del objetivo en una fracción de segundo, casi sin pasarse, y bastante más rápido que el control por posición de la primera entrega.

---

## 18. Problemas encontrados y decisiones de ingeniería

Cada problema tiene tres partes: **síntoma, causa, solución**. Son la mejor parte para explicar que entendiste el proyecto, porque muestran por qué las cosas son como son.

| # | Síntoma | Causa | Solución |
|---|---|---|---|
| 1 | Gazebo no encontraba las mallas de KUKA | El URDF las pide como `package://...` y Gazebo no sabe resolverlo | El launch agrega la carpeta del paquete a `GZ_SIM_RESOURCE_PATH` |
| 2 | Los dedos de la pinza no se movían al arrancar | El límite inferior valía 0, igual que la posición cerrada, y DART traba una junta que parte sobre su límite | Límite inferior de −2 mm |
| 3 | Un dedo medía 0,030 m en vez de 0,025 m (con el PID) | A6 acelera mucho más rápido y empuja los dedos contra el tope de 30 mm | Amortiguamiento de los dedos de 0,5 a 10 N·s/m |
| 4 | La IMU no tenía dónde apoyarse | Las mallas de KUKA son una pieza por eje, sin superficies | Se montó en la base de la pinza |
| 5 | La prueba del joystick fallaba en el contenedor | La simulación va más lenta que el tiempo real y se medía con el reloj del PC | La prueba usa `use_sim_time` |
| 6 | Un PID con las ganancias de partida se pasaba y tardaba | La parte `i` cargaba el peso del brazo | `p` suficiente para la gravedad e `i` chica |
| 7 | El cubo se movía al subir la pinza | Se mandaba la pose siguiente de golpe y los ejes llegan a ritmos distintos | Referencia en rampa de 2 s, con los 6 ejes juntos |
| 8 | Una medición salió vacía | Otra simulación (el hexápodo) estaba en el mismo `ROS_DOMAIN_ID` | Usar un dominio propio, `export ROS_DOMAIN_ID=42` |

**Las decisiones de diseño**, con la alternativa que se descartó:

| Decisión | Alternativa descartada | Por qué |
|---|---|---|
| Solo el URDF de KUKA | Paquetes de KUKA para ROS 2 | Se pidió limitar el alcance: lo demás es propio |
| PID por esfuerzo con `pid_controller` | Control por posición con el lazo del plugin | El profesor pidió PID, como en clases |
| Un solo `pid_controller` para los 6 ejes | Seis controladores | Mismo resultado, un solo archivo |
| Pinza por posición | PID también en los dedos | Dos dedos de 30 g; el pedido era para las articulaciones del brazo |
| Posición como realimentación del PID | Posición y velocidad | Se probó y no mejora; exigiría mandar más datos |
| Lazo a 1000 Hz | 100 Hz | La muñeca oscilaría |
| Pinza de un solo grado de libertad sin `mimic` | Un dedo copiando al otro | DART no implementa `mimic` |
| Modelo, control y arranque en tres paquetes | Uno solo | Reutilizar el modelo, cambiar el control sin tocar lo demás, y seguir la estructura del workspace de clases |
| Un solo spawner para los tres controladores | Activarlos en cadena | Acorta el tiempo en que nadie sostiene el brazo |

---

## 19. Lo que no hace y lo que no se pudo comprobar

Decirlo antes de que lo pregunten es parte de una buena exposición.

**Lo que no se pudo comprobar:**

- **La ESP32 real.** La prueba con el joystick físico está pendiente (15 pruebas en `docs/pruebas_hardware.md`), y el firmware hay que recompilarlo desde el Arduino IDE. R9 está probado en simulación.
- **El teclado en una terminal real.** `keyboard_teleop` necesita una terminal interactiva. Se probó `arm_commander` con los mismos mensajes `Joy` y la traducción de teclas con tests unitarios.
- **Capturas de Gazebo y RViz.** No se pudieron capturar las ventanas en el PC de desarrollo. Algunas figuras son renders del mismo URDF.
- **El cilindro azul y el cubo verde.** Con rampa la pinza llega a los dos, pero el cubo verde (girado 29°) no cabe limpio entre los dedos y se desplaza 7,6 mm, y el cilindro azul termina a 220 mm de su lugar. No se investigó qué parte de la pinza lo golpea.

**Lo que el proyecto no hace:** no planifica trayectorias (las poses se alcanzan con rampas lineales en el espacio de las articulaciones), no corre un movimiento PTP a las velocidades del robot real, no usa MoveIt y no agarra objetos. Las ganancias del PID están sintonizadas para este brazo con su pinza de 0,33 kg; con otra carga habría que revisarlas.

**Trabajo futuro:** cerrar las pruebas con la ESP32, planificar con MoveIt y un `joint_trajectory_controller`, compensación de gravedad explícita, una demostración de pick and place, y reutilizar `kr4_description` en la interfaz visual del otro ramo.

---

# Parte III. Repaso

## 20. Resumen de una página

| Pregunta | Respuesta corta |
|---|---|
| ¿Qué es un nodo? | Un programa que hace una cosa y se comunica por tópicos |
| ¿Qué es un robot description? | El plano del robot: piezas, uniones, límites, masas. No mueve nada |
| ¿Cómo se genera? | `xacro` junta los archivos en un URDF; `robot_state_publisher` lo publica en `/robot_description` |
| ¿Qué es `/tf`? | Dónde está cada pieza respecto a las otras. Lo calcula `robot_state_publisher` con `/joint_states` |
| ¿Para qué es RViz? | Para **ver**. No simula nada |
| ¿Para qué es `joint_state_publisher_gui`? | Para inventar ángulos con sliders y ver el modelo sin simular |
| ¿Qué es Gazebo? | El simulador con física, gravedad y sensores |
| ¿Para qué es el bridge? | Para pasar mensajes **entre Gazebo y ROS**: sensores y reloj. Los comandos al brazo no pasan por él |
| ¿Qué es `ros2_control`? | El estándar que separa el hardware (motor o simulador) de los controladores |
| ¿Qué hace un controlador? | Recibe una orden y la convierte en comandos para las articulaciones |
| ¿Qué es un PID? | Un cálculo que corrige según el error actual (P), acumulado (I) y su velocidad de cambio (D) |
| ¿Tiene PID nuestro proyecto? | **Sí, el brazo.** Un `pid_controller` de 6 ejes calcula el torque de cada junta (interfaz de esfuerzo), como en clases. La pinza sigue con control de posición |
| ¿Para qué es `arm_commander`? | Para juntar teclado y joystick y entregar los 6 ángulos completos al controlador |
| ¿Para qué es micro-ROS? | Para que una ESP32 publique el joystick como un nodo de ROS 2 |
| ¿Qué se usó de KUKA? | **Solo el URDF**: la macro de los 6 ejes y las mallas. El resto es propio |
| ¿De dónde salen las ganancias del PID? | De la gravedad y la inercia de cada eje: la gravedad fija `p`, el amortiguamiento crítico fija `d`, y `i` queda chica |
| ¿Cómo se comprobó el cálculo? | El torque que entrega el PID estirado (−37,93 N·m en A2) coincide con el de gravedad calculado (37,9) |
| ¿Por qué el PID va a 1000 Hz? | Porque manda torque a ejes de poca inercia (la muñeca: 0,0003 kg·m²); a 100 Hz oscilaría |
| ¿Por qué la referencia va en rampa? | Si se manda de golpe, cada eje llega a su ritmo y la pinza arrastra los objetos |
| ¿Qué pasa si se apaga el PID? | Nadie sostiene el brazo: cae por su peso |
| ¿Qué falta? | La prueba con la ESP32 real y recompilar su firmware; el cilindro azul y el cubo verde se desplazan al bajar la pinza |

---

## 21. Preguntas que puede hacer el profesor

Agrupadas por tema. Cada respuesta está pensada para decirse en 20 a 40 segundos, con el dato que la sostiene.

### A. ROS 2 en general

**¿Qué es un nodo y qué es un tópico?**
Un nodo es un programa que hace una cosa; un tópico es un canal con nombre por donde viajan mensajes con un formato fijo. Uno publica y otro se suscribe, sin conocerse. Por eso se puede reemplazar el teclado por el joystick sin tocar a `arm_commander`: los dos publican `sensor_msgs/Joy`.

**¿Qué es un paquete y por qué hay tres?**
Es una carpeta con un `package.xml` (nombre y dependencias); ROS la encuentra por nombre, no por ruta. `kr4_description` lleva el modelo, `kr4_control` el control (PID y nodos de comando) y `kr4_bringup` el arranque de la simulación. Cada uno tiene un solo trabajo, como en el workspace de clases, y así el modelo se reutiliza sin Gazebo ni controladores.

**¿Para qué sirve `source install/setup.bash`?**
Le dice a esa terminal dónde están los paquetes ya armados. Hay que hacerlo en cada terminal nueva; sin él, ROS no encuentra `kr4_bringup`.

**¿Para qué sirve un launch file?**
Arranca varios nodos con sus parámetros en un solo comando. `bringup_launch.py` levanta Gazebo, RViz, los controladores, el bridge y `arm_commander`, y acepta argumentos como `headless:=true`.

### B. Robot description

**¿Qué es el robot description y cómo se genera?**
Es el plano del robot: eslabones, articulaciones, masas, límites y mallas. `xacro` junta `robot.xacro` y los archivos que incluye en un solo URDF; ese texto se le pasa a `robot_state_publisher` como parámetro `robot_description`, y él lo publica en `/robot_description` y calcula `/tf`.

**¿Qué es de KUKA y qué es suyo?**
De KUKA usamos solo el URDF: la macro con los 6 ejes, sus inercias y límites, y las mallas. Es nuestro el pedestal, la pinza, la cámara, la IMU, `ros2_control` con el PID, el mundo, los launch y los nodos. No usamos ningún paquete de KUKA para ROS 2.

**¿Por qué el robot no se mueve en RViz solo con el modelo?**
Porque RViz solo dibuja. Alguien tiene que publicar `/joint_states`: el GUI de sliders si solo miramos, o `ros2_control` si hay simulación.

**¿Qué es el HOME de KUKA y por qué parten ahí?**
A1 = 0°, A2 = −90°, A3 = +90°, A4 = A5 = A6 = 0°. Con todo en cero el brazo queda estirado en horizontal, que no es una pose útil. En HOME el TCP queda a 385 mm hacia adelante y 640 mm sobre la base.

**¿Cómo comprobaron que el modelo es correcto?**
Con `check_urdf` y con un test que lo compara contra la hoja de datos: los 6 rangos, la altura del pedestal, el TCP en HOME y el alcance de 601 mm.

### C. Gazebo, sensores y bridge

**¿Por qué Gazebo no encontraba las mallas?**
El URDF las pide como `package://kr4_description/...` y Gazebo no entiende ese formato. El launch agrega la carpeta del paquete a `GZ_SIM_RESOURCE_PATH`, que es donde Gazebo busca.

**¿Para qué sirve el bridge y qué pasa por él?**
Gazebo y ROS tienen sistemas de mensajes distintos; el bridge traduce. Por el nuestro pasan el reloj `/clock`, la cámara y la IMU. Los comandos al brazo no pasan por él: `ros2_control` corre dentro de Gazebo y ya habla ROS.

**¿Qué pasa si quito el bridge?**
Gazebo y los controladores siguen vivos, pero se pierden la cámara, la IMU y `/clock`. Sin `/clock`, `arm_commander` (que usa tiempo simulado) deja de actuar y el teclado deja de mover el brazo.

**¿Por qué la IMU está en la pinza y no en la muñeca?**
Las mallas de KUKA son una sola pieza por eje y no hay dónde apoyarla. En la base de la pinza gira con A6 y mide el movimiento de la herramienta.

**¿Hacia dónde mira la cámara?**
Hacia donde apuntan los dedos (eye-in-hand). Su frame óptico sigue REP-103: z adelante, x a la derecha, y abajo.

### D. Control y PID

**¿Su controlador tiene PID?**
Sí. El brazo usa un `pid_controller` de `ros2_controllers` con interfaz de esfuerzo, un PID por eje, y `arm_commander` le manda la referencia por `/pid_controller/reference`, como el ejemplo de clases. La pinza sigue por posición.

**¿Cómo eligieron las ganancias?**
No se copiaron las de clases: se calcularon. Con las masas del URDF se calculó el torque de gravedad de cada eje (37,9 N·m en A2, el peor caso). Con solo `p`, el eje queda por debajo del objetivo en torque ÷ `p`, y se pidió menos de 0,5°, así que A2 necesita `p = 4400`. La `d` se calcula con `2·√(p·I)` (amortiguamiento crítico) y la `i` queda chica para limpiar el residuo.

**¿Cómo saben que esos cálculos son correctos?**
Porque el torque que entrega el PID con el brazo estirado, medido en la simulación, es −37,93 N·m en A2 y −11,95 N·m en A3, igual a los 37,9 y 12,0 calculados antes de escribir el control.

**¿Para qué sirve cada parte del PID?**
`p` corrige en proporción al error; `i` acumula el error en el tiempo y elimina el error que queda; `d` mira qué tan rápido cambia el error y frena para no pasarse. En un brazo, la salida es un torque.

**¿Por qué la parte `i` es chica?**
Porque no debe cargar el peso del brazo: eso lo hace `p`. Con `i = 2·p` el brazo se pasaba entre 10 y 13 %; al bajarla se volvía lento, porque la integral estaba haciendo el trabajo de sostener. Cuando `p` pasó a sostener la gravedad, `i` pudo ser pequeña y desaparecieron los dos problemas.

**¿Qué es el anti-windup?**
Si el motor ya está al máximo y el error sigue grande, la parte `i` seguiría sumando sin que sirva y después daría un tirón. El anti-windup la deja de sumar mientras la salida está saturada. Usamos `conditional_integration`.

**¿Por qué el PID corre a 1000 Hz y no a 100?**
Porque manda torque a ejes con poca inercia: la de la muñeca (A6) es 0,0003 kg·m². A 100 Hz oscilaría.

**¿Por qué saturan la salida del PID?**
Porque ningún motor entrega torque ilimitado. Cada eje se satura en el `effort` que declara el URDF de KUKA (119; 105,9; 54,3; 11,8; 12,3 y 6,9 N·m).

**¿Por qué la pinza no tiene PID?**
El pedido era para las articulaciones del brazo, y son dos dedos de 30 g: sintonizar dos PID más no aportaba. Sigue con control de posición y se abre en 0,25 s sin pasarse.

**¿Por qué no usaron `joint_trajectory_controller`?**
Recibe trayectorias completas con tiempos, útil con un planificador como MoveIt. Aquí el operador mueve el brazo en tiempo real y `arm_commander` genera incrementos pequeños, que el PID sigue.

**¿Qué hace `arm_commander` y por qué existe?**
El controlador necesita los 6 ángulos de referencia juntos. Si el joystick y el teclado publicaran directo, uno pisaría al otro. `arm_commander` guarda el vector completo, suma los movimientos, respeta los límites y publica la referencia a 50 Hz.

**¿Qué pasa si se apaga `arm_commander`?**
El PID sigue sosteniendo la última referencia: el brazo se queda quieto. Si se apaga el `pid_controller`, nadie sostiene el brazo y cae por su peso.

**¿Por qué mandan la referencia en rampa?**
Si se manda de golpe, cada eje llega a su ritmo: la muñeca, liviana y con ganancias altas, llega antes que el hombro y la pinza se inclina antes de subir y arrastra el objeto. Con el cubo rojo se movía 56,6 mm; con rampa de 2 s, 0,0 mm.

**¿Por qué el brazo no cae al arrancar si el comando es un torque que parte en 0?**
Porque el `pid_controller` toma como referencia la posición medida al activarse y sostiene lo que encuentra. Medido en dos lanzamientos limpios, ningún eje se aleja más de 0,005° de HOME.

### E. micro-ROS

**¿Para qué sirve micro-ROS y por qué hace falta un agente?**
La ESP32 es muy pequeña para correr ROS 2 completo: habla un protocolo liviano (XRCE-DDS) y el agente, en el PC, lo traduce a DDS. Para ROS, la placa es un nodo más.

**¿Qué hace el firmware?**
Calibra el centro de cada eje al encender, lee y normaliza a [−1, 1] cada 50 ms y publica un `sensor_msgs/Joy` a 20 Hz. No decide nada: la zona muerta y los límites viven en `arm_commander`.

**¿Lo probaron con la placa?**
Todavía no. Se probó publicando a mano el mismo mensaje: A1 y A2 se mueven en ambos sentidos y se detienen al soltar. Las 15 pruebas con la placa real están pendientes, y el firmware hay que recompilarlo desde el Arduino IDE.

### F. Decisiones y proyecto

**¿Por qué cambiaron de Octavius al KUKA?**
La pauta pedía un robot real de la industria sobre su plataforma. Octavius era un diseño propio y se guardó en el tag `octavius-final`. KUKA publica el URDF de este robot para ROS 2.

**¿Qué fue lo más difícil?**
Los detalles de Gazebo, no el código propio: las rutas de las mallas, los dedos que se trababan contra su tope y su amortiguamiento, y que con el PID el brazo es lo bastante rápido como para arrastrar objetos si se le manda una pose de golpe.

**¿Qué cambiaron cuando el profesor pidió el PID?**
Las 6 juntas pasaron a interfaz de esfuerzo, se agregó el `pid_controller` con ganancias calculadas, `arm_commander` pasó a publicar la referencia, el lazo subió a 1000 Hz y los dedos recibieron más amortiguamiento. El modelo de KUKA no se tocó.

### G. Pruebas y honestidad

**¿Cómo saben que funciona?**
47 pruebas automáticas, una prueba de integración de 6 pasos en la simulación, mediciones de la respuesta al escalón y de la estabilidad en HOME, y una prueba en un contenedor limpio de Docker que repite todo desde el zip.

**¿Qué falta o qué no se pudo comprobar?**
La ESP32 real, el teclado en una terminal real (se probó con los mismos mensajes), y el cubo verde y el cilindro azul: con rampa la pinza llega a los dos, pero el verde (girado 29°) no cabe limpio entre los dedos y el cilindro termina a 220 mm de su lugar.

**¿Qué no hace el proyecto?**
No planifica trayectorias, no hace PTP a las velocidades del robot real, no usa MoveIt y no agarra objetos. Las ganancias del PID están sintonizadas para este brazo con su pinza de 0,33 kg.

---

## 22. Cifras para memorizar

| Tema | Cifra |
|---|---|
| Robot | KUKA KR 4 R600, 6 ejes, alcance 601 mm, carga 3 kg, repetibilidad ± 0,015 mm, ≈ 27 kg |
| HOME | A1 = 0°, A2 = −90°, A3 = +90°, A4 = A5 = A6 = 0° → TCP (385, 0, 640) mm |
| Pedestal | base del brazo a 585 mm del piso; columna 160 mm; KR C5 micro 300 × 134 × 392 mm |
| Pinza | 60 × 80 × 40 mm, dedos 0 a 30 mm (abre 25), 0,33 kg con sensores |
| Sensores | cámara 640 × 480 a 15 Hz (14,5 medida); IMU a 100 Hz (98,3 medida) |
| Torques máximos | 119; 105,9; 54,3; 11,8; 12,3; 6,9 N·m (A1 a A6) |
| Gravedad, estirado | A2 37,9 N·m; A3 12,0 N·m |
| PID de A2 | p = 4400, i = 1500, d = 180 |
| Lazo de control | 1000 Hz (el PID); 50 Hz (`arm_commander`); 20 Hz (joystick) |
| `arm_commander` | paso 0,05 rad; joystick 0,5 rad/s; zona muerta 0,1; watchdog 0,2 s; margen 0,02 rad; HOME a 0,8 rad/s |
| Respuesta al escalón de 0,2 rad | sobrepaso ≤ 4,8 %; asentamiento ≤ 0,30 s; error final ≤ 0,06° |
| HOME 60 s | 0,00° de desvío (59.972 muestras) |
| Pruebas | 47 automáticas; 6 pasos de integración |
| Cubo rojo con rampa de 2 s | 0,0 mm movido; 15 puntos a < 0,3° |

---

## 23. Guion para exponer en 15 minutos

Una propuesta de orden, que luego se convierte en la presentación. El tiempo sugerido suma 15 minutos.

| Min | Tema | La idea que hay que dejar |
|---|---|---|
| 0–1 | Portada y de qué trata | Un brazo industrial real simulado con ROS 2 |
| 1–2 | Qué se pidió y qué se hizo | Robot real sobre su plataforma; usamos solo el URDF de KUKA y agregamos lo demás |
| 2–3 | El robot | KR 4 R600: 6 ejes, 601 mm, 3 kg; HOME |
| 3–5 | El modelo | Archivos del modelo, pedestal y pinza; todo cuelga de una raíz |
| 5–6 | Arquitectura | Nodos y tópicos: de la tecla al torque |
| 6–8 | Gazebo y sensores | El problema de las mallas, el mundo, el bridge, cámara e IMU |
| 8–11 | El control | `arm_commander`, `ros2_control`, el PID: de dónde salen las ganancias, la respuesta al escalón |
| 11–12 | micro-ROS | La ESP32 como nodo; qué se probó y qué falta |
| 12–14 | Resultados y problemas | Las cifras medidas y tres problemas con su solución |
| 14–15 | Conclusiones y límites | Qué se logró, qué falta, qué sigue |

**Frase para abrir:** «Simulamos el brazo industrial KUKA KR 4 R600, usando solo su URDF y agregando lo que le falta: pedestal, pinza, sensores y un control con PID por esfuerzo.»

**Frase para cerrar:** «Lo más difícil no estuvo en el código propio sino en los detalles de Gazebo; el cálculo de las ganancias del PID, hecho con las masas del robot, coincidió con lo que mide el simulador.»

---

---

## 24. Glosario

| Término | Significado |
|---|---|
| **Nodo** | Programa de ROS que hace una tarea |
| **Tópico** | Canal con nombre por donde se publican mensajes |
| **Mensaje** | Dato con forma fija que viaja por un tópico (por ejemplo `Joy`, `Image`) |
| **Publicar / suscribirse** | Dejar mensajes en un tópico / leerlos |
| **Paquete** | Carpeta con un `package.xml` (su etiqueta: nombre y dependencias). ROS la encuentra por el nombre, no por la ruta |
| **Workspace** | Carpeta con `src/` donde viven los paquetes; `colcon build` los arma en `install/` |
| **`source install/setup.bash`** | Le dice a esa terminal dónde están los paquetes armados; se repite en cada terminal nueva |
| **URDF** | Formato XML que describe un robot |
| **xacro** | URDF con variables, macros e inclusión de archivos |
| **SDF** | Formato de Gazebo para describir mundos y modelos |
| **`link` / `joint`** | Pieza rígida / unión entre piezas |
| **`/tf`** | Posición de cada pieza respecto a otra |
| **`/joint_states`** | Posición y velocidad actuales de cada articulación |
| **`robot_description`** | El URDF ya procesado, como texto |
| **TCP / `tool0`** | Punto de la herramienta / su marco en la brida |
| **HOME** | Pose de partida de KUKA |
| **RViz** | Visor 3D de ROS |
| **Gazebo** | Simulador con física |
| **Bridge** | Nodo que traduce mensajes entre Gazebo y ROS |
| **`ros2_control`** | Marco estándar de control: hardware, controladores y gerente |
| **Controlador** | Lógica que convierte una orden en comandos para las articulaciones |
| **`controller_manager`** | Gerente que carga y ejecuta los controladores |
| **Interfaz de comando / de estado** | Lo que se manda / lo que se lee de una articulación |
| **PID** | Control por error actual (P), acumulado (I) y su variación (D). Aquí calcula el torque de cada eje |
| **Referencia** | El ángulo objetivo que se le entrega al PID |
| **Anti-windup** | Dejar de acumular la parte I mientras el motor está al máximo |
| **Rampa** | Referencia que avanza de a poco, con todos los ejes a la vez, en vez de saltar |
| **Torque (`effort`)** | Fuerza de giro que aplica un motor |
| **Launch file** | Script que arranca varios nodos con parámetros |
| **micro-ROS** | ROS 2 para microcontroladores, con un agente en el PC |
| **IMU** | Sensor de aceleración y giro |
| **Watchdog** | Vigilante que detiene algo si dejan de llegar datos |
| **`MultiDOFCommand`** | Mensaje de `control_msgs` con nombres y valores de varios grados de libertad; es la referencia del PID |
| **Interfaz `effort`** | Comando de torque a una articulación |
| **Torque de gravedad** | El torque que la gravedad hace sobre un eje; el PID tiene que contrarrestarlo |
| **Inercia** | La resistencia de un eje a cambiar su velocidad de giro (kg·m²) |
| **Amortiguamiento crítico** | El justo para llegar al objetivo sin pasarse ni arrastrarse |
| **Escalón** | Cambio brusco de la referencia, que sirve para medir cómo responde un eje |
| **Sobrepaso** | Cuánto se pasa la respuesta del objetivo, en % del escalón |
| **Asentamiento** | Tiempo que tarda la respuesta en quedar dentro del ±2 % del objetivo |
| **DART** | Motor de física que usa Gazebo Harmonic por defecto |
| **`headless`** | Gazebo sin ventana, para pruebas y contenedores |
| **`use_sim_time`** | Hace que un nodo use el reloj de la simulación (`/clock`) en vez del del PC |
| **Prueba en limpio** | Repetir instalación, compilación y pruebas en un contenedor vacío, para comprobar que otra persona podrá reproducirlo |
| **`ROS_DOMAIN_ID`** | Número que separa las redes de ROS 2: dos simulaciones con el mismo número se mezclan |
