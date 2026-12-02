# Plan de trabajo: control PID de las articulaciones del KR 4 R600

| | |
|---|---|
| Asignatura | Open Robotics, 2° semestre 2026 |
| Estudiante | Cesar Olivares Lavalovich |
| Profesor | José Pascal |
| Ubicación | `~/Open_robotics/Evaluacion_1/`, rama `main` |
| Punto de partida | tag `entrega-evaluacion-1` (control por posición, sin PID) |
| Fecha del plan | 2 dic 2026 |

## Por qué cambia el control

El profesor pidió que **el controlador de las articulaciones del brazo tenga PID**, como en el ejemplo de clases (`open_ws/src/arm_robot_controller`).

Hoy el brazo se controla por **posición**. `arm_controller` es un `JointGroupPositionController`, que solo copia el ángulo pedido a la interfaz de posición, y el lazo lo cierra por dentro el plugin de Gazebo (`gz_ros2_control`) con un control proporcional que no configuramos. En ROS no hay PID.

El ejemplo de clases hace otra cosa. Usa la interfaz de **esfuerzo** (torque), y un `pid_controller/PidController` calcula ese torque con ganancias `p`, `i` y `d`:

```yaml
pid_controller:
  type: pid_controller/PidController
  ...
    command_interface: effort
    reference_and_state_interfaces: ["position"]
    gains:
      joint_1: {p: 100.0, i: 0.01, d: 10.0, i_clamp_min: -0.5, i_clamp_max: 0.5}
```

Este plan lleva el brazo del KR 4 a ese esquema sin romper lo que ya funciona. El URDF de KUKA no se toca: solo cambian nuestros archivos de control.

## Lo que ya se revisó antes de planificar

**El controlador está instalado.** `ros-jazzy-pid-controller` 4.42.1 viene con `ros2_controllers`, y sus parámetros son:

- `dof_names`, `command_interface` y `reference_and_state_interfaces`.
- `gains.<eje>.{p, i, d, i_clamp_min, i_clamp_max, u_clamp_min, u_clamp_max, antiwindup, feedforward_gain, angle_wraparound}`.

La referencia llega como `control_msgs/msg/MultiDOFCommand`, con los campos `dof_names`, `values` y `values_dot`.

**La gravedad cabe en los límites del robot.** El torque que hace la gravedad sobre cada eje se calculó con las masas y los centros de masa del URDF, incluida la pinza (26,4 kg en total).

**Tabla 1.** Torque de gravedad en reposo [N·m] y porcentaje del límite `effort` del URDF.

| Pose | A1 | A2 | A3 | A4 | A5 | A6 |
|---|---|---|---|---|---|---|
| HOME | 0 | 11,7 (11 %) | 12,0 (22 %) | 0,3 (2 %) | 0,6 (5 %) | 0 |
| Brazo estirado (todo en 0) | 0 | **37,9 (36 %)** | 12,0 (22 %) | 0,3 (2 %) | 0,6 (5 %) | 0 |
| Pinza sobre el cubo rojo | 0 | 27,8 (26 %) | 4,0 (7 %) | 0,1 (1 %) | 0 | 0 |

Hay margen de sobra en el peor caso, pero la Tabla 1 trae dos consecuencias para la sintonía:

1. **Solo con P, el brazo queda caído.** El error en reposo es τ_gravedad / Kp. Con la Kp = 100 del ejemplo de clases, el hombro estirado se quedaría 0,38 rad (22°) bajo el objetivo. Hace falta una Kp mucho mayor en A2 y A3 y la parte **I** para llevar ese error a cero.
2. **Los ejes son muy distintos.** A2 carga casi 40 N·m y A6 casi nada. No sirve una misma ganancia para los seis.

## Decisiones propuestas (confirmar antes de la fase 1)

| # | Decisión | Propuesta | Alternativa |
|---|---|---|---|
| D1 | Cómo se agrupan los ejes | **Un solo `pid_controller` con los 6 ejes** (`dof_names`), como en clases | Un controlador por eje: seis archivos de configuración para lo mismo |
| D2 | La pinza | **Se queda con control de posición** (`gripper_controller`). El pedido es para las articulaciones del brazo, y `gz_ros2_control` admite interfaces distintas en cada junta | PID también en los dedos: más ganancias que sintonizar en dos juntas de 30 g |
| D3 | Qué compara el PID | **Empezar con `["position"]`**, como en clases. En la fase 2 se prueba `["position", "velocity"]`, que calcula la D con la velocidad medida y no derivando el error | Ir directo a posición y velocidad |
| D4 | Arranque | **Gazebo parte en pausa y se reanuda cuando el PID está activo.** Con esfuerzo, entre que aparece el robot y se activa el controlador nadie empuja los motores, y el brazo cae por su peso | Dejar que caiga y que el PID lo levante: puede golpear el pedestal |
| D5 | Frecuencia del lazo | **Subir `update_rate` de 100 a 1000 Hz.** Un PID de torque necesita ciclos cortos; la muñeca tiene muy poca inercia y a 100 Hz puede oscilar | Mantener 100 Hz y bajar las ganancias de la muñeca |
| D6 | Compensación de gravedad | **Sin compensación explícita: la parte I absorbe el peso** | Un término propio que precalcule el torque de gravedad con el URDF: más exacto, más código |

## Fases

Cada fase termina con una verificación concreta y un commit en `main`. El tag `entrega-evaluacion-1` queda intacto como respaldo.

### Fase 0: Preparación y línea base ✅ (2 dic 2026)

- Confirmar D1 a D6.
- Medir el control actual (posición) con un **escalón** de 0,2 rad en cada eje: sobrepaso, tiempo de asentamiento y error final. Es la referencia para comparar.
- Crear `scripts/prueba_escalon.py`. Manda un escalón por eje, graba `/joint_states` y calcula esas tres métricas. Sirve tanto para la línea base como para sintonizar.
- **Hecho cuando:** existe la tabla de la línea base y el script la reproduce.
- **Resultado:** `scripts/prueba_escalon.py` manda un escalón de 0,2 rad en cada eje desde HOME, con la simulación en marcha y sin `arm_commander`, y mide en tiempo simulado. Para volver a medirla:

  ```bash
  ros2 launch kr4_bringup gazebo_launch.py headless:=true use_rviz:=false
  python3 scripts/prueba_escalon.py --salida docs/evidencia/escalon_posicion.json
  ```

  **Tabla 2.** Línea base con control por posición (entrega original).

  | Eje | Sobrepaso | Asentamiento (±2 %) | Error final | Subida 10–90 % |
  |---|---|---|---|---|
  | A1 | 0,0 % | 0,38 s | 0,00° | 0,21 s |
  | A2 | 0,0 % | 0,39 s | 0,00° | 0,21 s |
  | A3 | 0,0 % | 0,38 s | 0,00° | 0,21 s |
  | A4 | 0,0 % | 0,38 s | 0,00° | 0,21 s |
  | A5 | 0,0 % | 0,38 s | 0,00° | 0,21 s |
  | A6 | 0,0 % | 0,38 s | 0,00° | 0,20 s |

  Datos y curvas en [`docs/evidencia/escalon_posicion.json`](../evidencia/escalon_posicion.json); gráfico en `docs/img/escalon_linea_base.png`.
- **Qué muestra la línea base:** los seis ejes responden **idénticos**: una subida suave sin sobrepaso y sin error final, pese a que A2 carga 3 veces el peso de A4. Es una respuesta ideal, que no depende de la carga: el plugin de Gazebo resuelve la posición por su cuenta. Con el PID esto cambia: la respuesta va a depender de la inercia y de la gravedad de cada eje, y habrá que sintonizarla. Los números de la Tabla 2 son el listón para comparar; el criterio de la fase 2 (sobrepaso < 10 %, asentamiento < 1 s, error < 0,5°) es menos exigente que esta respuesta ideal.
- **Sin verificar:** el escalón se midió solo desde HOME. La fase 1 lo repite también con el brazo estirado, que es el peor caso de gravedad.

### Fase 1: Interfaz de esfuerzo y PID que sostiene el brazo ✅ (2 dic 2026)

- **`ros2_control.xacro`:** `joint_1` a `joint_6` pasan a interfaz de comando `effort`, con estados `position`, `velocity` y `effort`. La pinza no cambia (D2). HOME se mantiene como `initial_value` del estado `position`.
- **`controllers.yaml`:** se reemplaza `arm_controller` por `pid_controller` (6 ejes, `command_interface: effort`) y `update_rate` pasa a 1000 Hz (D5).
- **Ganancias de partida**, calculadas y no adivinadas:
  - **Kp:** la que deja menos de 1° de error con el peor torque de la Tabla 1, del orden de 2000 N·m/rad en A2, 700 en A3 y menos en la muñeca.
  - **Kd:** cerca del amortiguamiento crítico, 2·√(Kp·I_eje), con la inercia de lo que mueve cada eje.
  - **Saturación:** `u_clamp_min/max` en ± el `effort` del URDF de cada eje.
- **`gazebo_launch.py`:** Gazebo parte en pausa y se reanuda cuando el `pid_controller` queda activo (D4). Se verifica cuál es el tópico de referencia (se espera `/pid_controller/reference`).
- **Hecho cuando:**
  - El brazo arranca y **se mantiene en HOME 60 s** con menos de 1° de error en cada eje.
  - También se sostiene en la pose estirada, el peor caso de la Tabla 1.
  - `ros2 control list_controllers` muestra `pid_controller` activo.
- **Resultado:**
  - **Cambios:** `ros2_control.xacro` (macro `effort_joint`: comando `effort` en los 6 ejes, con HOME como valor inicial del estado `position`), `controllers.yaml` (`pid_controller` con las ganancias de abajo y `update_rate: 1000`) y `gazebo_launch.py` (un solo spawner para los tres controladores).
  - **Ganancias de partida**, de un modelo de segundo orden con amortiguamiento crítico (`p = I·ωn²`, `d = 2·I·ωn`, `i = 2·p`) y la inercia máxima de cada eje en las poses HOME, estirado y sobre los cubos:

    | Eje | I máx [kg·m²] | ωn [rad/s] | p | i | d |
    |---|---|---|---|---|---|
    | A1 | 1,83 | 25 | 1150 | 2300 | 92 |
    | A2 | 1,78 | 25 | 1115 | 2230 | 89 |
    | A3 | 0,352 | 30 | 317 | 634 | 21 |
    | A4 | 0,0063 | 40 | 10 | 20 | 0,50 |
    | A5 | 0,0062 | 40 | 10 | 20 | 0,49 |
    | A6 | 0,00028 | 60 | 1,0 | 2 | 0,034 |

    La salida se satura en el `effort` de cada eje (119; 105,9; 54,3; 11,8; 12,3; 6,9 N·m).
  - **HOME 60 s:** 59.972 muestras de `/joint_states` a 1 kHz, con 0,00° de desvío en los 6 ejes.
  - **Brazo estirado** (el peor caso): error de 0,000° en los 6 ejes. El torque que entrega el PID (A2 −37,93 N·m, A3 −11,95) coincide con el de gravedad calculado antes de escribir una línea de control (37,9 y 12,0): el modelo de la Tabla 1 era correcto.
  - **Costo del lazo a 1 kHz:** factor de tiempo real de 0,99, cámara a 14,7 Hz e IMU a 98,0 Hz. La pinza sigue abriendo a 25 mm.
  - **`pytest`:** 49 tests, 0 fallas. Tres nuevos: los ejes del brazo van por `effort` y la pinza por `position`, el PID tiene ganancias positivas en los seis ejes, y su saturación coincide con el `effort` del URDF.
  - Evidencia en [`docs/evidencia/pid_fase1.txt`](../evidencia/pid_fase1.txt); scripts `scripts/prueba_sostener_pid.py` y `scripts/prueba_escalon.py`.
- **Decisión D4 (arranque en pausa): no hizo falta.** Se midió en dos lanzamientos limpios y el brazo no cae: a los 6 ejes les faltan a lo más 0,005° respecto de HOME cuando el PID queda activo. `pid_controller` toma como referencia la posición medida al activarse, así que sostiene lo que encuentra. Con los tres controladores en un solo spawner, la espera es corta.
- **Hallazgos para las fases siguientes:**
  - La referencia hay que publicarla de forma continua: un publicador recién creado tarda más de 0,25 s en conectarse con el controlador y los primeros mensajes se pierden. `arm_commander` publica a 50 Hz, así que no le afecta.
  - Con un salto de 90° (de HOME a estirado), la muñeca se desvía hasta 9° durante el transitorio por acoplamiento con los ejes grandes. Se afina en la fase 2.
  - `pid_controller` avisa que el anti-windup `legacy` está obsoleto y se eliminará en Kilted. En la fase 2 se pasa a `back_calculation` o `conditional_integration`.
- **Estado conocido:** `arm_commander` todavía publica en `/arm_controller/commands`, que ya no existe: con `bringup_launch.py` el teclado y el joystick **no mueven el brazo** hasta la fase 3, y `scripts/integration_test.py` falla por lo mismo. El brazo se sostiene y se puede comandar con `/pid_controller/reference`.

### Fase 2: Sintonía eje por eje ✅ (2 dic 2026)

- Con `prueba_escalon.py`, ajustar las ganancias de cada eje: subir P hasta la rapidez deseada, D para quitar oscilación e I con su límite (`i_clamp`) para el error final.
- Probar D3 (`["position", "velocity"]`) y quedarse con la que dé mejor respuesta.
- **Criterio para cada eje**, con un escalón de 0,2 rad:
  - sobrepaso menor que 10 %;
  - asentamiento menor que 1 s;
  - error final menor que 0,5°;
  - sin oscilación sostenida.
- **Hecho cuando:** la tabla final de ganancias y métricas cumple el criterio en los 6 ejes, y hay un gráfico de la respuesta al escalón de cada eje.
- **Resultado:** las ganancias se ajustaron en caliente con `ros2 param set` sobre `/pid_controller` (los parámetros `gains.*` son dinámicos) y `prueba_escalon.py --modo pid`, y la tabla final quedó en `controllers.yaml`.

  **Cómo se llegó a ellas:**
  1. **Ganancias de partida de la fase 1** (`i = 2·p`): sobrepaso de 10 a 13 % y asentamiento de 1,0 a 1,2 s en A1, A2 y A3. No cumplían.
  2. **Bajar la parte I** (`i = p`): el sobrepaso bajó a 7 a 10 %, pero el asentamiento subió a 1,6 a 2,0 s, por la cola lenta de la integral. Tampoco servía.
  3. **Cambiar el origen del problema:** la parte I era la que arreglaba la gravedad. En vez de apoyarse en ella, se subió `p` hasta que la gravedad sola dejara menos de 0,5° de error (`p ≥ τ_gravedad / 0,0087 rad`) y se dejó una `i` chica para el residuo. A1 y A6, que no cargan gravedad, quedaron sin `i`. Con eso, todos los ejes cumplen.
  4. **Una `i` mayor empeora:** en A2 con `i = 3500` el sobrepaso sube de 2 a 9 % y el asentamiento de 0,7 a 1,3 s, así que se descartó.

  **Tabla 3.** Ganancias finales (`d = 2·√(p·I)`, amortiguamiento crítico).

  | Eje | Torque de gravedad [N·m] | I máx [kg·m²] | p | i | d |
  |---|---|---|---|---|---|
  | A1 | 0 | 1,83 | 1150 | 0 | 92 |
  | A2 | 37,9 | 1,78 | 4400 | 1500 | 180 |
  | A3 | 12,0 | 0,352 | 1400 | 500 | 44 |
  | A4 | 0,3 | 0,0063 | 34 | 10 | 0,92 |
  | A5 | 0,6 | 0,0062 | 60 | 18 | 1,2 |
  | A6 | 0 | 0,00028 | 1,0 | 0 | 0,034 |

  **Tabla 4.** Respuesta a un escalón de 0,2 rad, medida en Gazebo (criterio: sobrepaso < 10 %, asentamiento < 1 s, error final < 0,5°).

  | Eje | Sobrepaso (HOME / estirado) | Asentamiento (HOME / estirado) | Error final (HOME / estirado) | ¿Cumple? |
  |---|---|---|---|---|
  | A1 | 0,0 % / 0,0 % | 0,30 s / 0,24 s | 0,00° / 0,00° | Sí |
  | A2 | 1,4 % / 4,8 % | 0,14 s / 0,19 s | 0,06° / 0,03° | Sí |
  | A3 | 0,8 % / 1,4 % | 0,10 s / 0,09 s | 0,03° / 0,03° | Sí |
  | A4 | 0,8 % / 0,8 % | 0,08 s / 0,09 s | 0,04° / 0,04° | Sí |
  | A5 | 0,6 % / 0,8 % | 0,06 s / 0,06 s | 0,02° / 0,02° | Sí |
  | A6 | 0,0 % / 0,0 % | 0,08 s / 0,10 s | 0,02° / 0,02° | Sí |

  Datos y curvas en `docs/evidencia/escalon_pid.json` (desde HOME) y `escalon_pid_estirado.json`; gráfico contra la línea base en `docs/img/escalon_pid.png`. Con el PID, la respuesta es de 2 a 5 veces más rápida que con el control por posición de Gazebo (Tabla 2 de la fase 0).
- **Otras verificaciones con las ganancias finales:**
  - Lanzamiento limpio, sin mandar referencia: 0,00° de desvío durante 60 s.
  - HOME y brazo estirado, con la referencia mandada: desvío máximo de 0,09° (A2) y 0,17° (A3) en 60 s, por la cola de la integral.
  - Sin vibración: la desviación estándar del torque en reposo es 0 en los 6 ejes.
  - El aviso de anti-windup obsoleto ya no aparece: se usa `conditional_integration`.
  - 49 tests, 0 fallas.
- **Decisión D3: se queda con `["position"]`.** Se probó `["position", "velocity"]` con velocidad de referencia 0 y la respuesta es prácticamente idéntica (diferencias de 0,1 punto en el sobrepaso). No aporta nada y exige que `arm_commander` mande también `values_dot`.
- **Límite de la prueba:** un escalón grande (0,8 rad) en A2 deja un error final de 0,47° y un asentamiento de 2 s, porque la cola de la integral es lenta cuando el brazo cambia mucho de postura. Está dentro del criterio de error, pero se anota. Un escalón de +0,8 rad desde estirado no es válido: A2 llega a +0,698 rad (+40°) y el objetivo excede su límite.
- **Hallazgo del entorno:** durante una medición, otra simulación en el mismo PC (el hexápodo de otro proyecto, con `legs_controller`) apareció en el mismo `ROS_DOMAIN_ID` y dejó vacía una prueba. Las mediciones finales se repitieron con `export ROS_DOMAIN_ID=42`. Para volver a medir sin sorpresas, conviene usar un dominio propio.

### Fase 3: `arm_commander` manda referencias al PID ✅ (2 dic 2026)

- `arm_commander` publica en la referencia del PID (`control_msgs/MultiDOFCommand`, con `dof_names` y `values`) en vez de `/arm_controller/commands`. La lógica de teclado, joystick, límites blandos y HOME no cambia: solo el mensaje de salida.
- Agregar `control_msgs` a las dependencias de `kr4_bringup`.
- Actualizar `teleop.yaml` si hace falta y los tests de consistencia: los ejes de `teleop.yaml` deben coincidir con `dof_names` del PID. Los tests que hoy miran `arm_controller` pasan a mirar `pid_controller`.
- **Hecho cuando:**
  - `colcon test` pasa.
  - El teclado y el joystick mueven el brazo en Gazebo.
  - La tecla `h` vuelve a HOME.
- **Resultado:**
  - **Cambios en el código:** `arm_commander` publica en `/pid_controller/reference` un `control_msgs/MultiDOFCommand` con los 6 ejes (`dof_names` y `values`) a 50 Hz, en vez del `Float64MultiArray` de `/arm_controller/commands`. La lógica de teclado, joystick, límites blandos, watchdog y HOME no cambió. `package.xml` suma `control_msgs` y `pid_controller`, y los comentarios de `teleop.yaml` apuntan al nuevo controlador.
  - **Prueba de integración** (`scripts/integration_test.py`, con la simulación completa y el PID): los **6 pasos coinciden**, en dos lanzamientos limpios. Teclado en A3 a A6, joystick en A1 y A2, zona muerta, saturación de A3 en 2,598 rad y vuelta a HOME con `h`.
  - **Tests:** 51, sin fallas. Nuevos: `arm_commander` publica donde escucha el PID (y no queda ninguna referencia a `/arm_controller/`), y los dedos tienen amortiguamiento suficiente.
  - **Problema encontrado en la prueba de integración: la pinza.** El paso 2 medía `0,030 m` en un dedo en vez de `0,025 m`, de forma reproducible. Causa: con el brazo por PID, A6 acelera mucho más rápido que antes y empuja los dedos a lo largo de su eje; con un amortiguamiento de 0,5 N·s/m se iban contra el tope de 30 mm y la junta quedaba trabada, el mismo mecanismo del tope inferior (fase 3 de `PLAN_KR4.md`). **Solución:** amortiguamiento de los dedos de 0,5 a 10 N·s/m. La pinza sigue abriéndose y cerrándose en 0,25 s, sin sobrepaso, y un test lo vigila. No se había visto con el control por posición, porque Gazebo movía los ejes más lento.

### Fase 4: Pruebas de todo el sistema ✅ (2 dic 2026)

- `scripts/integration_test.py` con el PID, ajustando las tolerancias solo si la sintonía de la fase 2 lo justifica.
- Revalidar con el PID lo que ya se había medido con posición:
  - HOME estable 60 s.
  - Cámara e IMU publicando.
  - Llegada al cubo rojo sin moverlo.
- Prueba en un PC limpio (`scripts/clean_room_test.sh`).
- **Hecho cuando:** todo pasa, y la nueva evidencia queda en `docs/evidencia/`.
- **Resultado** (simulación con el PID; mediciones en un dominio ROS aislado):

  | Prueba | Resultado | Evidencia |
  |---|---|---|
  | `colcon test` | 47 de 47, 0 fallas | log de la prueba en limpio |
  | HOME recién lanzado, 60 s | 0,00° de desvío en los 6 ejes (59.972 muestras a 1 kHz) | `pid_fase4_gazebo.txt` |
  | Sensores | IMU 98,3 Hz, cámara 14,5 Hz | `pid_fase4_gazebo.txt` |
  | `integration_test.py` | los 6 pasos coinciden | `pid_fase4_integracion.txt` |
  | Alcance (`probar_alcance.py`) | los 15 puntos a menos de 0,3° de lo pedido; el cubo rojo no se mueve (0,0 mm) | `pid_fase4_gazebo.txt` |
  | Prueba en un PC limpio (Docker, `ros:jazzy`) | `rosdep` sin errores, 47 tests, 3 controladores activos, cámara 12,6 Hz e IMU 99,2 Hz, 6 pasos de integración | `prueba_en_limpio_pid_2026-12-02.log` |

  - **No hizo falta tocar las tolerancias** de `integration_test.py`: los valores esperados de la entrega original siguen valiendo con el PID.
  - **Nuevo script** `scripts/probar_alcance.py`: lleva la pinza a cada objeto de la mesa y mide el error de cada punto y cuánto se mueve el objeto, leyendo la posición con `gz topic`.
  - **Hallazgo: la referencia en salto arrastra los objetos.** Con un salto brusco, cada eje llega a su ritmo (la muñeca, con su PID, es mucho más rápida que el hombro): la pinza se inclina antes de subir y arrastra el objeto. El cubo rojo se movía 56,6 mm al subir. Con la referencia **en rampa de 2 s** (los 6 ejes avanzan juntos), el cubo rojo queda intacto. `arm_commander` ya trabaja así: el joystick integra velocidad, y el HOME avanza a 0,8 rad/s.
  - **Corrección a lo anotado en `PLAN_KR4.md`:** las bajadas al cubo verde y al cilindro azul que se daban por «bloqueadas por contacto» (2,6° y 4,9° de error) se debían en parte a esa referencia en salto. Con rampa llegan a menos de 0,3°.
  - **Lo que sigue sin resolverse:** el cubo verde se desplaza 7,6 mm (está girado 29° y no cabe limpio entre los dedos) y el cilindro azul termina a 220 mm de su lugar. En el cilindro hay contacto en la bajada y rueda fuera de la mesa; no se investigó qué parte de la pinza lo golpea, porque la pauta solo pide el cubo rojo. Queda para la demostración de pick and place.

### Fase 5: Documentación y presentación 🟡 (documentación lista; falta la presentación)

- **`DOCUMENTACION.md`:**
  - §5.6, ros2_control: interfaz de esfuerzo, `pid_controller`, la tabla de ganancias y la fórmula del PID con las unidades de cada término.
  - §7: respuesta al escalón antes y después.
  - §8: los problemas que aparezcan.
  - §10.
- **Resto de documentos:** el README, el capítulo 8 de la guía de estudio y el `PLAN_KR4.md`.
- **Presentación:** las láminas de control pasan a mostrar el lazo PID, las ganancias y la respuesta medida.
- Regenerar el tutorial y la guía (PDF y DOCX) y la presentación.
- **Hecho cuando:** ningún documento dice que el proyecto no tiene PID.
- **Resultado de la documentación (2 dic 2026):**
  - `DOCUMENTACION.md`: §4 (flujo del comando con la referencia y el torque), §5.6 reescrita (interfaz de esfuerzo, `pid_controller`, fórmula, de dónde salen las ganancias, Tabla 5 de ganancias, historia de la sintonía, escalón antes y después), §5.7, §7 (tests: 51; HOME 60 s a 1 kHz; sensores; alcance con rampa), §8 (8.2, 8.3, 8.6 y la nueva 8.9), tabla de problemas, límites y trabajo futuro. Las tablas y figuras se renumeraron.
  - **Figuras regeneradas con el PID:** grafo de nodos (con `pid_controller` y `/pid_controller/reference`), respuesta articular medida y IMU. La figura de respuesta ya no dice 6,4° de retraso: con el PID la diferencia máxima entre referencia y medido es de 4,2° (la rampa del joystick) y unos 2,9° en los saltos del teclado. Nuevo: `docs/img/escalon_pid.png`. Para regenerarlas: `scripts/figuras_ciclo.py`.
  - `README.md`: sección del control PID con la tabla de ganancias y el resultado; 47 tests; limitaciones al día.
  - `docs/guia_estudio/GUIA_DESDE_CERO.md`: el capítulo 8 pasó de «qué tiene (y qué no)» a «cómo lo usa nuestro proyecto», con el diseño de las ganancias y los problemas que aparecieron; también el capítulo 7, el resumen, las preguntas del profesor y el glosario.
  - `PLAN_KR4.md` lleva un aviso al inicio que remite a este plan.
- **Presentación (2 dic 2026):** se rehízo en PowerPoint con la plantilla USACH (`presentacion/Presentacion_KR4.pptx`), con el lazo PID, las ganancias y la respuesta al escalón. La versión Beamer se eliminó.

### Fase 5b: El control pasa a su propio paquete (2 dic 2026)

- **Motivo:** el workspace del profe (`open_ws`) separa `arm_robot_description` y `arm_robot_controller`. Se adopta su estructura para que el proyecto se lea igual que lo visto en clases.
- **Cambio:** nuevo paquete `kr4_control` (ament_python) con `controllers.yaml`, `teleop.yaml`, `arm_commander`, `arm_logic` y `keyboard_teleop`. `kr4_bringup` queda como ament_cmake con launch, bridge, mundo y RViz. `test_robot_model.py` pasa a `kr4_description`; el test del bridge, a `kr4_bringup`. Los comandos de usuario no cambian, salvo `ros2 run kr4_control keyboard_teleop`.
- **Resultado:** `colcon test` 55 de 55 y los 6 pasos de integración, sin cambios en los valores.
- **Fase 5c: todo en Python.** Como en clases no se usa C/C++, `kr4_description` y `kr4_bringup` pasan de `ament_cmake` a `ament_python` (`setup.py` en vez de `CMakeLists.txt`). El proyecto queda sin un solo archivo C/C++ (el firmware de la ESP32 es Arduino, lo exige micro-ROS). `colcon test`: 47 de 47 (desaparecen el lint de CMake, xmllint y los envoltorios de ctest); prueba en limpio repetida.

### Fase 6: Nueva entrega

- Generar el zip, repetir la prueba en limpio sobre ese zip y crear el tag `entrega-evaluacion-1-pid`.
- **Hecho cuando:** el zip compila y pasa todas las pruebas en un contenedor limpio.

## Riesgos

1. **El brazo oscila o se cae durante la sintonía.** El torque mal sintonizado en un brazo de 26 kg es inestable. Mitigación: ganancias de partida calculadas, saturación en el límite de cada eje y pruebas de a un eje.
2. **Caída al arrancar.** Mientras el PID no está activo, nadie sostiene el brazo. Mitigación: D4 (Gazebo en pausa).
3. **Integral acumulada (windup).** Si el brazo choca o se satura, la parte I sigue sumando y luego da un tirón. Mitigación: `i_clamp` y `antiwindup` en cada eje.
4. **Costo de CPU a 1000 Hz.** Puede bajar el factor de tiempo real de la simulación, sobre todo en el contenedor sin GPU. Mitigación: medirlo en la fase 1 y bajar a 500 Hz si hace falta.
5. **Diferencias con el ejemplo de clases.** Ganancias, frecuencia y arranque en pausa no son iguales a los de clases. Cada diferencia se documenta con su razón medida, para poder defenderla.
