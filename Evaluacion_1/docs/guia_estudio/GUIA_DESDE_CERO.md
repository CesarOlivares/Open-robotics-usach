# Guía de estudio desde cero: cómo funciona el proyecto del KUKA KR 4 R600

Esta guía es para quien se perdió en la base y quiere entender el proyecto sin saber ROS 2. Cada capítulo responde una pregunta, con una analogía, el nombre real de la pieza y el archivo donde vive en el proyecto. No reemplaza a `DOCUMENTACION.md`, que es la versión completa y técnica: la guía es el camino para llegar a poder leerla.

**Cómo usarla.** Léela en orden una vez. Después, antes de la presentación, vuelve a los capítulos 10 y 11: ahí están el resumen de una página y las preguntas que suele hacer un profesor, con su respuesta.

---

## Índice

1. [El mapa completo en 2 minutos](#1-el-mapa-completo-en-2-minutos)
2. [ROS 2: nodos, tópicos, mensajes y paquetes](#2-ros-2-nodos-tópicos-y-mensajes)
3. [El robot description: cómo el computador "conoce" al robot](#3-el-robot-description-cómo-el-computador-conoce-al-robot)
4. [RViz y joint_state_publisher: ver el robot sin simular nada](#4-rviz-y-joint_state_publisher-ver-el-robot-sin-simular-nada)
5. [Gazebo: el robot con física](#5-gazebo-el-robot-con-física)
6. [El bridge: el traductor entre Gazebo y ROS](#6-el-bridge-el-traductor-entre-gazebo-y-ros)
7. [ros2_control: para qué sirven los controladores](#7-ros2_control-para-qué-sirven-los-controladores)
8. [PID: qué es y cómo lo usa nuestro proyecto](#8-pid-qué-es-y-cómo-lo-usa-nuestro-proyecto)
9. [Nuestros nodos, el launch y micro-ROS](#9-nuestros-nodos-el-launch-y-micro-ros)
10. [Resumen de una página](#10-resumen-de-una-página)
11. [Preguntas que puede hacer el profesor](#11-preguntas-que-puede-hacer-el-profesor)
12. [Glosario](#12-glosario)

---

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
  <buildtool_depend>ament_cmake</buildtool_depend>   <!-- cómo se "arma" -->
  <exec_depend>xacro</exec_depend>                    <!-- lo que necesita -->
  <exec_depend>robot_state_publisher</exec_depend>
</package>
```

Dice cómo se llama, cuál es su tipo de compilación y de qué otros paquetes depende. Con esa lista, el comando `rosdep install` instala solo lo que falta en un PC nuevo.

**Los dos paquetes de nuestro proyecto.**

| | `kr4_description` | `kr4_bringup` |
|---|---|---|
| Para qué | El **modelo** del robot | Hacerlo **funcionar**: simulación, control, nodos |
| Tipo | `ament_cmake` | `ament_python` |
| Qué lleva | `urdf/` (los xacro), `meshes/` (las mallas 3D), `launch/` y `rviz/` (para verlo) | `launch/`, `config/` (controladores, teleop, bridge), `worlds/`, y el código Python de los nodos |
| Archivo de armado | `CMakeLists.txt`: solo dice qué carpetas copiar | `setup.py`: dice qué carpetas copiar y qué programas se pueden ejecutar |
| Código propio | Ninguno: son puros archivos de descripción | `arm_commander`, `keyboard_teleop` |

**"Tipo" ament_cmake o ament_python** es solo el sistema con que se arma la caja. `ament_cmake` sirve para C++ y para cajas de puros archivos, como la nuestra del modelo. `ament_python` sirve para código en Python. Para quien está estudiando no cambia nada: los dos se arman con el mismo comando.

**Por qué dos y no uno.** Separamos el modelo de la simulación. Así el modelo se puede llevar a otro lado (por ejemplo, a la interfaz visual de otro ramo) sin cargar con Gazebo, los controladores ni los nodos.

**Los paquetes de otros también existen.** Cuando el launch usa `ros_gz_sim`, `controller_manager` o `robot_state_publisher`, esos son **paquetes que ya vienen instalados** con ROS 2 (en `/opt/ros/jazzy`). Nosotros no los escribimos: los pedimos en el `package.xml` y los usamos por su nombre.

**El workspace y el ciclo de trabajo.**

```
Evaluacion_1/              ← el workspace: la repisa donde están todas las cajas
├── src/                   ← aquí viven los paquetes (las cajas)
│   ├── kr4_description/
│   └── kr4_bringup/
├── build/ install/ log/   ← los crea colcon; no se editan ni se suben a git
```

1. **`colcon build`** recorre `src/`, "arma" cada paquete y deja el resultado en `install/`. Hay que repetirlo cada vez que cambias un archivo del paquete.
2. **`source install/setup.bash`** le avisa a **esa terminal** dónde están las cajas recién armadas. Sin este paso, `ros2 launch kr4_bringup ...` dice que no encuentra el paquete. **Hay que hacerlo en cada terminal nueva**, porque cada una parte sin saber nada.
3. Ahora ROS encuentra todo por el nombre.

**Comprobarlo con tus ojos.**

```bash
ros2 pkg list | grep kr4              # debe mostrar kr4_description y kr4_bringup
ros2 pkg prefix kr4_description       # dónde quedó instalado
ros2 pkg executables kr4_bringup      # los programas que trae: arm_commander y keyboard_teleop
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

## 10. Resumen de una página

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

---

## 11. Preguntas que puede hacer el profesor

**¿Por qué dos paquetes, `kr4_description` y `kr4_bringup`?**
La descripción (el modelo) queda reutilizable sin arrastrar la simulación. Por ejemplo, la podemos usar en la interfaz visual de otro ramo.

**¿Por qué el robot no se mueve en RViz solo con el modelo?**
Porque RViz solo dibuja. Alguien tiene que publicar `/joint_states`: el GUI de sliders si solo miramos, o `ros2_control` si hay simulación.

**¿Qué pasa si quito el bridge?**
Gazebo y los controladores siguen vivos, porque `ros2_control` corre dentro de Gazebo. Pero se pierden la cámara, la IMU y el reloj `/clock`. Sin `/clock`, los nodos que usan `use_sim_time` (entre ellos `arm_commander`, cuyo temporizador depende de ese reloj) no tienen hora y dejan de actuar: el teclado y el joystick dejan de mover el brazo.

**¿Por qué Gazebo no encontraba las mallas?**
Las pide como `package://kr4_description/...`, que Gazebo no entiende. El launch agrega la carpeta del paquete a `GZ_SIM_RESOURCE_PATH`.

**¿Por qué el brazo caía al arrancar?**
Solo el estado inicial valía HOME, y el comando inicial valía 0. Con el PID, el comando es un torque que parte en 0 y el `pid_controller` toma como referencia la posición medida al activarse, así que sostiene lo que encuentra.

**¿Por qué no usaron `joint_trajectory_controller`?**
Recibe trayectorias completas con tiempos, útil con un planificador como MoveIt. Aquí el operador mueve el brazo en tiempo real y `arm_commander` ya genera incrementos pequeños; el PID los sigue.

**¿Qué es el HOME de KUKA y por qué parten ahí?**
Es la pose A1 = 0°, A2 = −90°, A3 = +90°, A4 = A5 = A6 = 0°. Con todo en 0 el brazo queda estirado en horizontal, que no es una pose útil.

**¿Su controlador tiene PID?**
Sí. El brazo usa un `pid_controller` de ros2_controllers con interfaz de esfuerzo, un PID por eje, y `arm_commander` le manda la referencia por `/pid_controller/reference`, como el ejemplo de clases. Las ganancias no se copiaron: se calcularon con la gravedad y la inercia de cada eje (por ejemplo, A2 necesita `p = 4400` porque carga 38 N·m) y se comprobó con un escalón de 0,2 rad que cada eje se asienta en menos de 0,30 s. La pinza, en cambio, sigue por posición.

**¿Cómo eligieron las ganancias?**
Se partió del modelo de segundo orden de cada eje: `d = 2·√(p·I)` para no oscilar, y `p` suficiente para que la gravedad sola deje menos de 0,5° de error. La parte `i` quedó chica. Se midió con el simulador y el torque que entrega el PID coincidió con el calculado (37,93 contra 37,9 N·m en el hombro).

**¿Por qué el PID está a 1000 Hz y no a 100?**
Mandar torque a un eje liviano exige ciclos cortos: la muñeca tiene una inercia de 0,0003 kg·m² y a 100 Hz oscilaría.

---

## 12. Glosario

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
