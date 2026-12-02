# Plan de trabajo: Evaluación 1 con el KUKA KR 4 R600

| | |
|---|---|
| Asignatura | Open Robotics, 2° semestre 2026 |
| Estudiante | Cesar Olivares Lavalovich |
| Profesor | José Pascal |
| Ubicación | `~/Open_robotics/Evaluacion_1/`, rama `main` |
| Robot | KUKA KR 4 R600 (familia KR AGILUS), sobre pedestal con controlador KR C5 micro |
| Fecha del plan | 1 dic 2026 |

> **Actualización del control (2 dic 2026).** El profesor pidió que las articulaciones del brazo tengan PID. El control pasó de posición a un `pid_controller` por esfuerzo; el plan y los resultados están en [`PLAN_PID.md`](PLAN_PID.md). Las fases 3 a 6 de este documento describen el control por posición de la primera entrega: sus mediciones se conservan como línea base.

## Por qué cambia la Evaluación 1

El profesor pidió que el brazo sea **un modelo real de la industria, montado sobre su plataforma**. Octavius era un diseño propio, así que no cumple. Se reemplaza por el KUKA KR 4 R600. Es el mismo brazo que se usa en otro ramo para la interfaz visual, y KUKA publica su modelo oficial para ROS 2 Jazzy.

La pauta no cambia: los requisitos R1 a R14 del [plan de Octavius](PLAN_DE_TRABAJO.md#2-trazabilidad-de-requerimientos) siguen siendo la lista que hay que cumplir. Lo que cambia es el robot.

## Punto de partida

**Material oficial del robot**, copiado sin cambios en [`referencias_kuka/`](referencias_kuka/ORIGEN.md):

- URDF, mallas visuales y de colisión, inercias y límites por eje del repositorio oficial de KUKA (Apache-2.0).
- Hoja de datos V6.1 del fabricante.
- Visor 3D para estudiar el brazo: <https://claude.ai/artifact/CTLnF2co72gEU8Boiuz3eF>.

**Lo que ya existe de Octavius** (código probado, con tests). Se reutiliza todo lo que no dependa de la forma del robot.

## Evaluación: qué se conserva, qué cambia y qué se elimina

### Modelo (`src/octavius_description/`) → se reemplaza por `kr4_description`

| Archivo de Octavius | Qué pasa | Motivo |
|---|---|---|
| `octavius.urdf.xacro`, `arm.xacro`, `octavius_params.xacro`, `macros/inertial.xacro` | **Se elimina** | La geometría, las inercias y los límites vienen del modelo oficial de KUKA. No se inventa nada |
| `gripper.xacro` | **Se adapta** | La pinza se monta en la brida (`flange`) del KUKA, con sus medidas propias |
| `sensors.xacro` | **Se adapta** | Mismos plugins (cámara e IMU); cambian los links padre y las posiciones |
| `ros2_control.xacro` | **Se adapta** | 6 juntas `joint_1` a `joint_6` más la pinza. Interfaz de posición, igual que antes |
| `display.launch.py`, `display.rviz` | **Se adaptan y renombran** | Nuevo nombre `display_launch.py`, al estilo de clases |
| — | **Nuevo**: `kr4_r600.xacro` | Macro oficial copiada, con `package_name` apuntando al paquete propio |
| — | **Nuevo**: `pedestal.xacro` | Pedestal y KR C5 micro. No existen en el repositorio de KUKA; se modelan con primitivas y medidas reales |
| — | **Nuevo**: `meshes/` | `.dae` visuales y `.stl` de colisión oficiales (3,6 MB) |

### Simulación y control (`src/octavius_bringup/`) → se renombra a `kr4_bringup`

| Archivo | Qué pasa | Detalle |
|---|---|---|
| `arm_logic.py` | **Se conserva**, con un cambio | Ya es genérico: lee las juntas desde el YAML y los límites desde el URDF. Hay que cambiar el *home*: hoy vuelve a 0, y en el KUKA el home es (0°, −90°, 90°, 0°, 0°, 0°). Con todo en 0, el brazo queda estirado y horizontal |
| `arm_commander.py`, `keyboard_teleop.py` | **Se conservan** | Cambian solo los tópicos (`/octavius/...` → `/kr4/...`) y las teclas (6 ejes en vez de 5) |
| `teleop.yaml` | **Se reescribe** | Joystick → A1 y A2. Teclado → A3, A4, A5, A6 y pinza. Velocidades limitadas muy por debajo de las del robot real (336 a 800 °/s) |
| `controllers.yaml` | **Se adapta** | `arm_controller` con `joint_1` a `joint_6` |
| `gz_bridge.yaml` | **Se adapta** | Tópicos con el prefijo `/kr4/` |
| `gazebo.launch.py`, `bringup.launch.py`, `microros_agent.launch.py` | **Se adaptan y renombran** | A `*_launch.py`. Además, Gazebo tiene que encontrar las mallas (ver riesgo 1) |
| `workcell.sdf` | **Se adapta** | Celda con mesa de trabajo al alcance del brazo (radio 601 mm desde A2) |
| `test/` | **Se adaptan** | Los tests de `arm_logic` y de consistencia de configuración pasan a 6 ejes y al nuevo home |

### Resto de la carpeta

| Elemento | Qué pasa |
|---|---|
| `firmware/octavius_joystick/` | Se renombra a `kr4_joystick`. Cambian el tópico y el nombre del nodo; el circuito es el mismo |
| `scripts/` (prueba de integración, prueba en limpio, zip) | Se adaptan a los nombres nuevos |
| `README.md`, `DOCUMENTACION.md`, `docs/` | Se reescriben para el KR 4. Se conserva lo que vale para cualquier brazo (ros2_control, bridge, micro-ROS, circuito del joystick) |
| `presentacion/` | Nueva presentación Beamer con la misma plantilla USACH |
| `PLAN_DE_TRABAJO.md` | Queda como registro histórico de Octavius |
| Octavius completo | Antes de borrarlo se marca con el tag `octavius-final`, así queda recuperable en git |

## Decisiones propuestas (confirmar antes de la fase 1)

| # | Decisión | Propuesta |
|---|---|---|
| D1 | Nombres de los paquetes | `kr4_description` y `kr4_bringup`. Modelo principal `robot.xacro` y launch `*_launch.py`, al estilo de clases |
| D2 | Herramienta en la brida | Pinza de 2 dedos genérica, hecha con primitivas. Mantiene el control de la garra con teclado y sirve de soporte para la cámara |
| D3 | Plataforma | Pedestal de acero de unos 0,6 m con placa para la huella de 179 × 179 mm, y el KR C5 micro (300 × 134 × 392 mm) montado en el pedestal. Todo fijo al mundo |
| D4 | Mando | Joystick (ESP32): A1 y A2. Teclado: A3 a A6 y pinza. Tecla `h`: home de KUKA |
| D5 | Octavius | Tag `octavius-final` y se elimina de `Evaluacion_1/` |

## Fases

Cada fase termina con una verificación concreta y un commit en `main`. No se pasa a la siguiente sin cumplir el criterio de "Hecho cuando".

### Fase 0: Preparación ✅ (1 dic 2026)

- Crear el tag `octavius-final`.
- Crear los paquetes vacíos `kr4_description` (ament_cmake) y `kr4_bringup` (ament_python). Este último se obtiene renombrando `octavius_bringup` con `git mv` para conservar su historia.
- Borrar `octavius_description`.
- **Hecho cuando:** `colcon build` compila los dos paquetes sin errores.
- **Resultado:** `colcon build` compila los dos paquetes. `test_arm_logic.py` pasa (10/10). Los 5 tests de `test_config_consistency.py` que procesan el URDF fallan hasta la fase 1, que trae el modelo. Los nodos y launch de `kr4_bringup` conservan por ahora los tópicos y nombres de Octavius; se adaptan en las fases 3 a 5.

### Fase 1: Modelo del KR 4 sobre su pedestal, en RViz (R2, R3, R4, R5) ✅ (1 dic 2026)

- Copiar la macro y las mallas oficiales al paquete. Crear `robot.xacro` con `world → pedestal → base_link`.
- Agregar `pedestal.xacro` con el pedestal y el KR C5 micro.
- `display_launch.py` con `robot_state_publisher`, `joint_state_publisher_gui` y RViz (RobotModel y TF).
- **Hecho cuando:**
  - `check_urdf` pasa.
  - Los 6 sliders respetan los rangos de la hoja de datos.
  - En HOME, el TCP queda en (385, 0, 640) mm sobre `base_link`, igual que en el visor.
- **Resultado:**
  - `kr4_description` trae `robot.xacro` (principal), `kr4_r600.xacro` (macro oficial de KUKA sin editar), `pedestal.xacro` (diseño propio), las mallas, `display_launch.py`, `display.rviz` y `config/home_pose.yaml`.
  - `check_urdf` pasa. Los rangos de los 6 ejes coinciden con la hoja de datos.
  - Con los ángulos de HOME, el TCP queda en (385, 0, 640) mm sobre `base_link` (1,225 m sobre el piso, medido con `tf2_echo`). El alcance A2 → muñeca da 601 mm.
  - Los sliders de `joint_state_publisher_gui` arrancan en HOME gracias a `home_pose.yaml`.
  - Nuevo `test_robot_model.py` comprueba rangos, altura del pedestal, TCP en HOME y alcance. `colcon test`: 35 tests, 0 fallas, 4 pendientes (se activan en las fases 2 a 4).
  - Medidas del pedestal: placa de piso 800 × 450 × 20 mm, columna de 160 mm de lado y 550 mm de alto, placa superior de 240 mm, KR C5 micro de 300 × 134 × 392 mm sobre la placa de piso. La base del brazo queda a 585 mm del piso.

### Fase 2: Pinza y sensores (R7) ✅ (1 dic 2026)

- Pinza de 2 dedos montada en `flange`.
- Cámara RGB en la pinza (eye-in-hand) e IMU en la muñeca, con los mismos plugins de Gazebo que Octavius.
- **Hecho cuando:** el árbol TF muestra `tool0 → pinza → camera_optical_link`, y RViz dibuja la pinza alineada con la brida.
- **Resultado:**
  - `gripper.xacro`: base de 60 × 80 × 40 mm y dos dedos prismáticos en espejo (0 a 25 mm cada uno), colgados de `tool0`. Masa de pinza y sensores: unos 0,33 kg, contra los 3 kg de carga nominal.
  - `sensors.xacro`: cámara RGB 640 × 480 a 15 Hz e IMU a 100 Hz, con los mismos plugins de Gazebo que Octavius y tópicos `/kr4/camera/image`, `/kr4/camera/camera_info` y `/kr4/imu`. El `gz_bridge.yaml` ya usa esos nombres.
  - **Cambio respecto al plan:** la IMU va en `gripper_base_link` (extremo de la muñeca, gira con A6) y no sobre la muñeca. Las mallas de KUKA son una pieza por eje y no hay una superficie donde apoyarla.
  - `materials.xacro` e `inertial.xacro` nuevos (colores y fórmulas de inercia).
  - TF en HOME medida con `tf2_echo`: `tool0` en (0,385; 0; 1,225) m, dedos a 40 mm de `tool0` en +x, cámara y IMU en caras opuestas de la base de la pinza. El eje óptico de la cámara apunta a +x, hacia donde apuntan los dedos.
  - `colcon test`: 40 tests, 0 fallas, 3 pendientes (fases 3 y 4).
  - **Sin verificar aún:** que los sensores publiquen datos. Eso requiere Gazebo y llega en la fase 3.

### Fase 3: Gazebo y ros2_control (R6, R8 parcial) ✅ (1 dic 2026)

- Bloque `<ros2_control>` con `gz_ros2_control` para `joint_1`…`joint_6` y la pinza.
- `controllers.yaml` con las juntas nuevas.
- Celda de trabajo y spawn del robot fijo al mundo.
- **Hecho cuando:**
  - El brazo aparece sobre el pedestal y se mantiene en HOME 60 s sin caerse ni vibrar.
  - Los tres controladores quedan activos.
  - Cámara e IMU publican: verificar con `ros2 topic hz`.
- **Resultado** (simulación `gazebo_launch.py headless:=true use_rviz:=false`):
  - Los tres controladores quedan activos: `joint_state_broadcaster`, `arm_controller` (A1 a A6) y `gripper_controller`.
  - El robot parte en HOME y se mantiene 60 s sin desviarse: 5.646 mensajes de `/joint_states`, con 0,0° de desvío en los 6 ejes.
  - Cámara a 14,7 Hz (pedida 15) e IMU a 97,8 Hz (pedida 100).
  - El brazo sigue una orden de posición (A1 0,5 rad, A2 −1,2, A3 1,2, A4 0,3, A5 0,5, A6 0,2), y la pinza abre y cierra de 0 a 25 mm.
  - **Mallas:** el riesgo 1 se resolvió sin environment hook: `gazebo_launch.py` agrega la carpeta que contiene `kr4_description/` a `GZ_SIM_RESOURCE_PATH`. Gazebo cargó las 7 mallas sin errores.
  - **Problema encontrado y resuelto:** los dedos de la pinza no se movían al arrancar. Causa: el límite inferior valía 0, igual que la posición cerrada, y en Gazebo (DART) una junta que parte sobre su límite queda trabada. Ahora el límite inferior es −2 mm. Dos tests lo vigilan.
  - **Cambios de diseño:**
    - Todo el modelo cuelga de una raíz (`world → pedestal_base → base_link`), así Gazebo ve un solo modelo atornillado al piso.
    - La posición HOME es el `initial_value` de las interfaces de comando y de estado. Con solo el estado, el brazo partiría estirado.
    - Los launch pasaron a `gazebo_launch.py`, `bringup_launch.py` y `microros_agent_launch.py`.
    - El mundo trae ahora una mesa de trabajo delante del robot (superficie a 0,55 m, desde x = 0,15 m) con tres objetos.
  - `colcon test`: 42 tests, 0 fallas, 3 pendientes de la fase 4.
  - **Sin verificar:** la imagen de Gazebo a la vista (sin captura posible en este equipo) y que la pinza alcance los objetos de la mesa. Se ve en la fase 4 con el teclado.

### Fase 4: Teleoperación con teclado (R8) ✅ (1 dic 2026)

- Adaptar `teleop.yaml`, el home de `arm_logic.py` y el mapa de teclas.
- Actualizar los tests unitarios.
- **Hecho cuando:**
  - Cada tecla mueve su eje en Gazebo y en RViz.
  - `h` vuelve a (0, −90, 90, 0, 0, 0).
  - `colcon test` pasa.
- **Resultado:**
  - **Teclas:** `w/s` A3, `r/f` A4, `t/g` A5, `e/q` A6 (cada pulsación mueve 0,05 rad ≈ 2,9°), `a` abre o cierra la pinza y `h` vuelve al HOME de KUKA. A1 y A2 van con el joystick, a 0,5 rad/s como máximo.
  - **HOME de KUKA:** `arm_commander` lee `home_pose` desde `teleop.yaml` (A2 = −90°, A3 = +90°) en vez de volver a 0. Un test comprueba que coincide con la pose con que arranca la simulación.
  - **Watchdog del joystick:** bajó de 0,5 s a 0,2 s. La ESP32 publica cada 0,05 s, así que tolera 3 mensajes perdidos y, si se corta el cable, el brazo sigue como mucho 0,2 s.
  - **Pinza:** el recorrido por dedo subió a 30 mm (límite superior 0,030) y se abre a 25 mm, para dejar 50 mm entre las caras de los dedos, más que los 40 mm de los cubos de la celda.
  - **Prueba de integración** (`scripts/integration_test.py`, con la simulación en marcha): 6 pasos con comparación automática y código de salida. Pasa completa: teclado en A3 a A6 y pinza, joystick en A1 y A2, zona muerta, saturación de A3 en el límite blando (2,598 rad) y vuelta a HOME. En el joystick el brazo avanza entre 2,0 y 2,2 s de integración según cuántos ciclos caigan en la ventana del watchdog (A1 entre 1,00 y 1,10 rad); el test acepta ese rango.
  - **Alcance de la mesa:** con cinemática inversa numérica, los tres objetos se alcanzan con la pinza apuntando hacia abajo, dentro de los límites de los ejes (cubo rojo con A1 = −15,9°, cilindro azul con +31°, cubo verde con −35°). En Gazebo, el cubo rojo se alcanza sin tocarlo y sin errores de posición. Las bajadas al cubo verde y al cilindro azul quedaron bloqueadas por contacto (2,6° y 4,9° de error). El verde está girado 29° y no cabe entre los dedos; en el azul no determiné la causa. Quedan para la demostración pick and place de la fase 8.
  - `colcon test`: 45 tests, 0 fallas, 0 pendientes.
  - **Sin verificar:** el teclado real. `keyboard_teleop` necesita una terminal interactiva, así que probé el nodo `arm_commander` publicando los mismos mensajes `Joy` que genera, y la traducción de teclas a mensajes con tests unitarios.

### Fase 5: micro-ROS con ESP32 y joystick (R9) ✅ sin la placa (1 dic 2026)

- Firmware `kr4_joystick` (tópico `/kr4/joystick`).
- Launch del agente.
- **Hecho cuando:** publicar el tópico a mano mueve A1 y A2. Con la placa conectada, el joystick hace lo mismo.
- **Resultado:**
  - **Firmware:** `firmware/kr4_joystick/kr4_joystick.ino`. Cambiaron el nodo (`kr4_joystick`), el tópico (`kr4/joystick`) y los comentarios. El circuito, la calibración y los 20 Hz son los mismos de Octavius.
  - **Agente:** `microros_agent_launch.py` arranca el agente nativo (`Micro-ros/install`) sobre un puerto serial virtual (`socat`) y queda esperando al cliente. Con `use_microros:=true`, `bringup_launch.py` lo levanta junto con la simulación y el control.
  - **Prueba sin placa:** publicando a mano `sensor_msgs/Joy` en `/kr4/joystick` con el mismo formato del firmware (2 ejes y 1 botón, 20 Hz):
    - Con X = +1 durante 3 s, A1 avanzó hasta 2,70 rad, y con X = −1 volvió a 1,65 rad.
    - Con Y = +1 durante 2 s, A2 pasó de −1,571 a −0,471 rad (+1,10 rad, igual que 0,5 rad/s × 2,2 s).
    - Al dejar de publicar, ambos ejes se detienen. El botón no mueve la pinza.
  - Test nuevo: el tópico y el número de ejes del firmware coinciden con lo que escucha `arm_commander`.
  - `colcon test`: 46 tests, 0 fallas.
  - **Sin verificar:**
    - **Placa física:** las pruebas H1 a H15 de [`docs/pruebas_hardware.md`](docs/pruebas_hardware.md) quedan pendientes hasta tener la ESP32 y el joystick conectados.
    - **Compilación:** el firmware no se recompiló con los nombres nuevos, porque este PC no tiene `arduino-cli`. En Octavius compiló con 0 errores, y el cambio es solo de nombres. Se recompila al cargarlo desde el Arduino IDE.

### Fase 6: Lanzamiento único y entrega reproducible (R10, R11, R14) ✅ (1 dic 2026)

- `bringup_launch.py` con argumentos.
- Prueba de integración y prueba en un PC limpio (Docker).
- `make_release.sh` para generar el zip.
- **Hecho cuando:**
  - Un comando levanta todo.
  - La prueba en limpio pasa completa.
  - El zip compila en una carpeta nueva.
- **Resultado:**
  - **Un comando:** `ros2 launch kr4_bringup bringup_launch.py` levanta Gazebo, RViz, los controladores, el puente de sensores y `arm_commander`. Con `use_microros:=true` agrega el agente de la ESP32. Argumentos: `world`, `use_rviz`, `headless`, `use_microros`, `serial_port` y `agent`. El teclado se lanza aparte, en su propia terminal, porque necesita leer de ella.
  - **Zip:** `scripts/make_release.sh` genera `cesar_olivares_2026_2.zip` desde el último commit (6,1 MB, sin `build/`, `install/` ni `log/`).
  - **Prueba en un PC limpio** (`scripts/clean_room_test.sh`, Docker con `ros:jazzy` sin nada instalado): descomprime el zip, `rosdep install`, `colcon build`, `colcon test`, `display_launch.py` y `bringup_launch.py` headless con la prueba de integración. Pasó completa: `rosdep` sin errores, 46 tests sin fallas, los 3 controladores activos, cámara a 13,3 Hz e IMU a 85,8 Hz, y los 6 pasos de la prueba de integración. Log en [`docs/evidencia/prueba_en_limpio_2026-12-02.log`](docs/evidencia/prueba_en_limpio_2026-12-02.log).
  - **Problema encontrado en la primera corrida:** el paso del joystick fallaba en el contenedor (A1 = 0,95 en vez de 1,0 a 1,1). Sin GPU la simulación va más lenta que el tiempo real, y la prueba medía los 2 s con el reloj del PC. Ahora mide en tiempo simulado (`use_sim_time`).
  - **Falta para entregar:** el zip aún trae la documentación y la presentación de Octavius (un archivo con ese nombre). Se reemplazan en la fase 7, y el zip definitivo se genera al final.

### Fase 7: Documentación y presentación (R12, R13) ✅ (1 dic 2026)

- README y `DOCUMENTACION.md` del KR 4: ficha técnica, cadena cinemática y origen del modelo con su licencia.
- Tutorial en PDF y editable.
- Presentación Beamer USACH de 15 minutos o menos.
- **Hecho cuando:** el checklist de la pauta queda completo.
- **Resultado:**
  - **README.md y DOCUMENTACION.md** reescritos para el KR 4: ficha técnica con su fuente, origen y licencia del modelo, tutorial en el orden en que se construyó cada pieza, resultados medidos, problemas con su solución, límites y 16 referencias. Las figuras 2, 4 y 6 son renders del mismo URDF, hechos con un visor en three.js, porque no se pudo capturar la ventana de Gazebo en este PC.
  - **Figuras reales** en `docs/img/`, generadas con datos de la simulación: imagen de la cámara sobre el cubo rojo, respuesta articular medida contra comando, IMU, árbol TF (`view_frames`), árbol URDF (`urdf_to_graphviz`) y grafo de nodos.
  - **Tutorial** en `docs/tutorial/`: `tutorial.pdf` (20 páginas) y `tutorial.docx` (editable), generados desde `DOCUMENTACION.md` con `docs/tutorial/build.sh` (pandoc y TeX Live en Docker).
  - **Presentación** Beamer USACH en `presentacion/`: `Presentacion_KR4.pdf` con 16 láminas de exposición (unos 15 min), 3 anexos y referencias; las fuentes `main.tex` y `frames.tex` son el editable.
  - **Limpieza:** se quitaron las imágenes, los logs de evidencia y la presentación de Octavius. `PLAN_DE_TRABAJO.md` queda como registro histórico, con un aviso al inicio.
  - **Sin verificar:** el PDF y la presentación se revisaron como imágenes, no se leyeron en voz alta ni se cronometró la exposición. La prueba en limpio no se repitió con los documentos nuevos, que no tocan código.

### Fase 8 (opcional, solo con el núcleo terminado)

- Demostración de movimiento PTP sincronizado con override, como en el visor.
- MoveIt con configuración propia (no se usan paquetes de KUKA).
- Puente hacia la interfaz visual del otro ramo, reutilizando `kr4_description`.

## Riesgos conocidos

1. **Mallas en Gazebo.** Las rutas `package://` necesitan que Gazebo conozca la carpeta `share` del paquete. Se resuelve con un *environment hook* (`GZ_SIM_RESOURCE_PATH`) en `kr4_description`. Se prueba en la fase 3, antes de seguir.
2. **Física del brazo pesado.** El brazo pesa unos 26 kg, con torques de hasta 119 N·m. Con la interfaz de posición de `gz_ros2_control` no debería haber problema, pero hay que vigilar vibraciones y juntas trabadas en los topes. Para eso existe `limit_margin` en `teleop.yaml`.
3. **Convención de signos de KUKA.** A1 positivo gira en sentido horario visto desde arriba. El URDF oficial ya la respeta; no hay que invertir ejes.
4. **Licencias.** Las mallas y la cinemática son de KUKA bajo Apache-2.0. Hay que conservar el aviso de licencia y citarlo en la documentación.

## Entrega (2 dic 2026)

- **Versión entregada:** tag de git `entrega-evaluacion-1`, sobre el commit que incluye este apartado. El zip `cesar_olivares_2026_2.zip` se genera desde ese commit con `scripts/make_release.sh`.
- **Prueba en un PC limpio** sobre el zip de esa versión (Docker, `ros:jazzy`): `rosdep` sin errores, `colcon build` y `colcon test` sin fallas, los 3 controladores activos y los 6 pasos de la prueba de integración. Log en [`docs/evidencia/prueba_en_limpio_2026-12-02.log`](docs/evidencia/prueba_en_limpio_2026-12-02.log).
- **Contenido del zip:** código, documentación, tutorial en PDF y DOCX, presentación en PDF y fuentes, firmware, el URDF de KUKA con su licencia y la hoja de datos. No trae `build/`, `install/` ni `log/`.
- **Pendiente fuera del zip:** las pruebas H1 a H15 con la ESP32 real y recompilar el firmware desde el Arduino IDE.
