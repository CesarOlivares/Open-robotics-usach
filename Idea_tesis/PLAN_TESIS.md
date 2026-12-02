# Plan de trabajo — Hexápodo en terreno lunar con sensores de contacto en los pies

| | |
|---|---|
| Proyecto | Idea de tesis (fuera de la pauta del curso) |
| Autor | Cesar Olivares Lavalovich |
| Ubicación | `~/Open_robotics/Idea_tesis/` |
| Punto de partida | Copia de `Evaluacion_2/` del 2 dic 2026 (hexápodo de 18 servos MG996R, ROS 2 Jazzy, Gazebo Harmonic 8, `ros2_control`, marcha trípode) |
| Estado | Plan v3 (2 dic 2026): solo sensor de contacto. Fase 0 lista, Fase 1 en curso |

---

## 1. La idea en una frase

El hexápodo de la Evaluación 2 camina bien en suelo plano, pero su marcha es de lazo abierto: no sabe cuándo un pie toca el suelo, así que en terreno irregular apoya en el aire o choca antes de tiempo y el cuerpo se inclina. Por lo tanto, le ponemos un sensor de contacto en cada pie y un controlador que use esas lecturas y la IMU para mantener el cuerpo estable, lo probamos en un terreno con relieve de montaña lunar y dejamos el código listo para pasarlo al robot real.

## 2. Supuestos de esta primera etapa

Esta etapa busca dos cosas: entender bien la simulación y llegar a un control que funcione, para después llevar ese conocimiento al robot físico. Es la misma filosofía de la Evaluación 2. De ahí salen cuatro supuestos:

**1. El terreno es simulado.** Un script genera un mapa de relieve de 100 × 100 m que imita un terreno lunar montañoso: lomas y laderas, cráteres de todos los tamaños y rocas sueltas, con una zona plana de 10 × 10 m en el centro donde aparece el robot. No se descarga ningún modelo de elevación (DEM) real. Para que el relieve «parezca lunar» con algún fundamento, los parámetros salen de mediciones publicadas: rugosidad y pendientes del altímetro LOLA, distribución de tamaños de cráteres y de rocas (Fase 3). Si más adelante la tesis necesita un sitio real, el archivo PGDA tiene DEM de 5 m/píxel de las regiones candidatas de Artemis ([PGDA, producto 78](https://pgda.gsfc.nasa.gov/products/78)); quedan como referencia en el anexo A.

**2. Valores terrestres.** Gravedad 9,81 m/s², fricción de goma sobre suelo seco (μ = 1,0, la de hoy) y sin efectos del vacío ni del regolito. La topografía es lunar; la física es la de la Tierra, porque es en la Tierra donde se va a probar el robot real. Con esto, cada pie apoyado en marcha trípode carga unos 6 N (1,876 kg × 9,81 / 3).

**3. Un sensor de contacto por pie, sin presión por ahora.** Cada pie dice solo si toca o no toca el suelo. En Gazebo es el sensor `contact`, que publica un mensaje cada vez que el pie choca con algo; en el robot real puede ser un microinterruptor en la punta de la tibia. Cuánta fuerza hace cada pie (la presión) queda para una etapa posterior, cuando el control con contacto ya funcione y se quiera ver qué agrega medir la carga (anexo B).

**4. El eje del servo no está en el centro.** Las tapas coaxiales (CAD) miden 40 × 20 mm y tienen el eje a 10 mm de un extremo, así que la carcasa queda corrida 10 mm respecto del eje: 10 mm hacia un lado y 30 mm hacia el otro. En la Evaluación 2 solo el servo de la coxa lo consideraba. La Fase 1 lo corrige y mide su efecto. El torque cambia poco, un 1 % en el fémur, pero la geometría cambia mucho: según hacia dónde apunten las carcasas, la coxa de 45 mm o el fémur de 60 mm pueden quedar cortos.

## 3. Alcance y metas

**Dentro:** corrección del eje de los servos, terreno lunar sintético en Gazebo, sensor de contacto en los seis pies, estimación de contacto y estabilidad, control para terreno irregular, campaña de experimentos con métricas y un nodo de sensores que corra igual en la simulación y en el robot.

**Fuera, por ahora:** medir la presión o la fuerza en los pies, gravedad lunar, hundimiento del pie en el regolito, polvo, temperatura, navegación autónoma y la construcción del robot. Si la tesis crece hacia uno de estos temas, se agrega como fase aparte.

**Qué significa «estable».** Propuesta para ajustar:

| Métrica | Fuente | Meta propuesta |
|---|---|---|
| Inclinación del cuerpo (roll y pitch) | IMU | \|ángulo\| < 5° durante la marcha, en pendientes de hasta 15° |
| Margen de estabilidad estática | pies + centro de masa | siempre > 2 cm (centro de masa dentro del polígono de apoyo) |
| Caídas | pose del cuerpo | 0 caídas en 20 recorridos de 5 m |
| Deslizamiento del pie apoyado | odometría de referencia | < 5 mm por paso |
| Contactos fallidos | sensores de contacto | ningún pie queda en el aire cuando la marcha lo da por apoyado |
| Seguimiento de velocidad | odometría | error < 15 % respecto a lo pedido |

Cada métrica se compara entre el controlador actual (lazo abierto) y cada mejora, en el mismo terreno y con la misma semilla aleatoria.

## 4. Principios

1. **Primero lo que puede hacer fracasar el proyecto.** Un modelo con los servos mal puestos contamina todo lo que viene después, y un robot que no se sostiene sobre un heightmap deja sin mundo. Por eso las fases 1 y 2 van antes que el terreno y el control.
2. **Nada de cajas negras.** Cada nodo y script se documenta con qué es, qué entra, qué sale y cómo procesa.
3. **Cada número con su origen.** `[medido]`, `[hoja]`, `[CAD]`, `[hipótesis]`, como hoy en `hexapod_params.xacro`.
4. **Un solo archivo de parámetros** para el robot.
5. **El terreno se genera con semilla fija** y se guarda; el mismo comando da el mismo terreno.
6. **Cada mejora de control se apaga con un parámetro**, para comparar contra la línea base sin tocar código.
7. **Lo que corre en la simulación corre en el robot.** El control solo ve tópicos de ROS 2 (`/hexapod/imu`, `/hexapod/foot_contacts`, `/joint_states`); en el robot real cambia el nodo que los publica, no el control.

## 5. Cómo queda la carpeta al final

```
Idea_tesis/
├── PLAN_TESIS.md                 este plan
├── README.md                     reescrito para el nuevo proyecto (F0)
├── DOCUMENTACION.md              registro por fase (se reinicia en F0)
├── data/terreno/                 NUEVO: heightmaps generados (fuera de git) y terreno.yaml
├── scripts/
│   ├── generar_terreno.py        NUEVO  F3
│   ├── verificar_pies.py         NUEVO  F5
│   ├── experimento_terreno.py    NUEVO  F8
│   └── (los de la Evaluación 2 que sigan sirviendo)
├── analysis/
│   ├── dimension_study.py        cambia: servos con eje desplazado (F1)
│   └── figuras de experimentos   (F8)
├── src/
│   ├── hexapod_description/      cambia: eje de los servos (F1), pies con sensor (F5)
│   ├── hexapod_bringup/          cambia: mundos lunares y launch (F4)
│   ├── hexapod_control/          cambia: sensores, estimador y control (F5–F7)
│   └── hexapod_interfaces/       NUEVO: mensaje FootContacts (F5)
└── docs/
    ├── heredado/                 informe, guía y plan de la Evaluación 2 (F0)
    └── tesis/                    documento de tesis (F9)
```

## 6. Fases

Cada fase tiene un objetivo, los archivos que crea o cambia, de dónde sale la información y un criterio de terminado que se puede comprobar. Se trabajan en orden.

### Fase 0 — Preparar la carpeta (medio día)

**Objetivo:** que `Idea_tesis/` sea un proyecto propio y no una copia confusa de la Evaluación 2.

**Cambios:**
- `README.md`: reescribir objetivo, estado e instrucciones. Hoy describe la Evaluación 2 (con un aviso arriba).
- Mover a `docs/heredado/` el informe, la guía de estudio, el plan de ataque y la presentación de la Evaluación 2. No se borran.
- `DOCUMENTACION.md`: resumen de una página del estado heredado y registro nuevo por fases.
- `.gitignore`: agregar `data/terreno/*.png` y `*.tif` (los heightmaps se regeneran con el script).
- `instalar.sh`: agregar `python3-scipy` si la Fase 3 la usa (para interpolar y filtrar); hoy no hace falta GDAL porque no hay DEM real.

**Cuidado:** los paquetes se llaman igual que en `Evaluacion_2/`. Nunca hacer `source` de los dos `install/` en la misma terminal. Si molesta, aquí se renombran a `lunar_hexapod_*` (decisión pendiente, §9).

**Terminado cuando:** `colcon build` compila en `Idea_tesis/`, `ros2 launch hexapod_bringup bringup_launch.py` levanta el robot igual que antes y el README describe el proyecto nuevo.

### Fase 1 — Eje real de los servos (2 a 3 días)

**Objetivo:** que cada servo del modelo tenga su carcasa, su masa y su colisión donde realmente están respecto al eje, y saber si las cotas de fabricación siguen valiendo.

**Información:**
- **Posición del eje en la carcasa:** a 10 mm de un extremo de la planta de 40 × 20 mm, leída de `MG996R_adapter-A.STEP` y `MG996R_adapter-B.STEP` (repositorio `Hexodo_test`). Alto con tapas: 13,2 + 21 + 13,2 = 47,4 mm, si las tapas apoyan de tope (falta medir el servo armado). ✅
- **Hacia dónde apunta cada carcasa** (fémur y rodilla: hacia el cuerpo, hacia el pie, arriba o abajo del eje) y **en qué link va cada servo**: sale del ensamblaje `hexapodo.iam`. Pendiente.

**Cambios (hechos el 2 dic 2026, detalle en `DOCUMENTACION.md`):**
- `urdf/hexapod_params.xacro`: medidas del servo con tapas, `servo_shaft_offset` [CAD], `femur_servo_side` y `tibia_servo_side`, y `body_plate_gap` = 47,4 mm (el servo armado no cabía en 45).
- `urdf/leg.xacro`: macro `servo_box` con la carcasa corrida, colisión nueva y centro de masa con el desfase.
- `design_study.py`: `servo_extent()`, largos mínimos y torque del fémur con el lado de cada servo.
- `analysis/estudio_eje_servo.py`: compara el diseño actual en las cuatro orientaciones.
- Pruebas nuevas en `test_design_study.py`.

**Qué se mide:** una tabla con el torque estático de cada articulación (de pie y en el peor punto del paso) antes y después de la corrección, la masa total y el centro de masa del robot, y los largos mínimos de coxa y fémur. Si el fémur de 60 mm queda bajo el nuevo mínimo, se ajusta la cota y se avisa antes de maquinar.

**Terminado cuando:** el modelo dibuja cada servo en su lugar real (comparación visual contra una captura del CAD), la tabla antes/después está en `DOCUMENTACION.md` y está claro si las cotas 45/60/115 mm cambian.

### Fase 2 — Prueba de riesgos en Gazebo (1 a 2 días)

**Objetivo:** responder dos preguntas con experimentos pequeños antes de construir encima.

**2a. ¿El robot se sostiene sobre un heightmap?** Mundo de prueba `worlds/prueba_heightmap.sdf` con un heightmap trivial (rampa de 10° y escalón de 3 cm, 129 × 129 píxeles). Probar con el detector de colisiones por defecto de DART y con `bullet`, que es el que usa el ejemplo de Gazebo `dem_moon.sdf` porque los heightmaps «se comportan mejor» con él. Medir que el cuerpo no tiemble, que los pies no atraviesen el suelo y que la marcha siga funcionando. Fuente: `/usr/share/gz/gz-sim8/worlds/heightmap.sdf` y `dem_moon.sdf`.

**2b. ¿El sensor de contacto ve el pie?** Agregar un sensor `contact` a un pie con el sistema `gz-sim-contact-system` y revisar el mensaje `gz.msgs.Contacts`. Hay una duda concreta: Gazebo funde el link del pie con la tibia porque los une una junta fija, y el sensor podría quedar asociado a la colisión equivocada o reportar también los toques de la tibia. Medir con el robot de pie (los seis pies deben marcar contacto), con una pata levantada (esa debe dejar de marcar) y caminando (los dos trípodes deben alternarse). Anotar el retardo entre el toque y el mensaje. Fuente: `/usr/share/gz/gz-sim8/worlds/contact_sensor.sdf`.

**Terminado cuando:** hay una nota en `DOCUMENTACION.md` con el detector de colisiones elegido, la configuración del sensor que funcionó y las mediciones que lo respaldan.

### Fase 3 — Terreno lunar montañoso sintético (3 a 4 días)

**Objetivo:** un heightmap de 100 × 100 m que se parezca a la topografía lunar en todas las escalas, de las laderas a las piedras, con el centro plano.

**Script nuevo `scripts/generar_terreno.py`**, que suma cinco capas:
1. **Relieve de montaña.** Ruido fractal (fBm, la suma de ruido en varias escalas con amplitud que baja según una ley de potencia) con desnivel total de unos 15 a 30 m en los 100 m, y ruido de crestas para que las montañas tengan lomos en vez de bultos redondos. El exponente de la ley de potencia (exponente de Hurst) y la rugosidad se ajustan a lo medido por LOLA en zonas de tierras altas ([Rosenburg et al. 2011](https://doi.org/10.1029/2010JE003716)).
2. **Cráteres.** Distribución de tamaños de equilibrio para la Luna, del orden de N(>D) ∝ D⁻² ([Xiao y Werner 2015](https://doi.org/10.1002/2015JE004860)), con perfil de cuenco y borde levantado, diámetros de 10 cm a 20 m. Los cráteres nuevos se superponen a los viejos y los degradan, como en la Luna.
3. **Rocas.** Modelo de distribución acumulada de Golombek ([Golombek et al. 2003](https://doi.org/10.1029/2002JE002035)), con una fracción de área cubierta por rocas típica de las mediciones Diviner ([Bandfield et al. 2011](https://doi.org/10.1029/2011JE003866)). Las rocas chicas (< 15 cm) se suman a la altura del terreno; las grandes se agregan como objetos aparte en el mundo, para que tengan bordes reales.
4. **Rugosidad fina** de pocos centímetros.
5. **Zona plana central.** Un círculo de 10 m de diámetro donde el relieve se aplana con una transición suave hacia afuera. Ahí aparece el robot.

Las referencias de las capas 1 a 3 se leen al inicio de la fase para fijar los coeficientes. Están enlazadas, pero todavía no extraje los números.

**Resolución en dos niveles**, para que Gazebo no se ahogue: una zona central de 20 × 20 m a 2 cm/píxel (1025 × 1025 px, donde camina el robot) y los 100 × 100 m completos a 10 cm/píxel (1025 × 1025 px, para el paisaje y la cámara). Gazebo pide heightmaps de 2ⁿ + 1 píxeles por lado. Si en la Fase 2 el heightmap dio problemas, la zona central se exporta como malla.

**Terrenos de prueba controlados**, generados por el mismo script: plano, rampas de 5°, 10° y 15°, escalones de 2, 4 y 6 cm y un campo de rocas sueltas. Sirven para medir cada mejora por separado antes de ir al terreno lunar, donde todo pasa a la vez.

**Salidas:** heightmaps PNG de 16 bits, `terreno.yaml` (semilla, coeficientes, resoluciones, altura del punto de aparición) y una figura con el mapa de alturas, el de pendientes y el histograma de pendientes.

**Terminado cuando:** con la misma semilla sale el mismo terreno, el centro tiene pendiente < 2°, las rocas sueltas de la zona central no pasan de 6 cm (bajo los 62,5 mm que quedan bajo la batería) y el histograma de pendientes queda dentro de lo reportado por LOLA para tierras altas.

### Fase 4 — Mundo lunar en Gazebo (1 a 2 días)

**Objetivo:** que `ros2 launch` deje al hexápodo de pie en el centro del terreno.

**Archivo nuevo `src/hexapod_bringup/worlds/luna.sdf`:**
- Gravedad terrestre `0 0 -9.81` y fricción μ = 1,0 en el terreno (supuesto 2).
- Los dos heightmaps de la Fase 3, las rocas grandes como modelos estáticos y un material gris claro.
- Sol bajo, de unos 3° de elevación y con sombras largas, como en el polo sur lunar. Solo cambia lo que ve la cámara, no la física.
- El detector de colisiones que se eligió en la Fase 2.

**Cambios:**
- `launch/gazebo_launch.py` y `bringup_launch.py`: argumento `world:=` (`plano` por defecto, `luna` o un terreno de prueba) y altura de aparición leída de `terreno.yaml`.
- `config/gz_bridge.yaml`: los tópicos de los sensores de los pies.

**Terminado cuando:** el robot aparece de pie en el centro plano, camina con el teclado y la cámara frontal muestra el terreno con sombras.

### Fase 5 — Sensores de contacto en los pies (2 días)

**Objetivo:** que cada pie publique si toca el suelo, en un tópico que después publique igual el robot real.

**Cambios al modelo:**
- `urdf/gazebo.xacro`: sensor `contact` en cada `*_foot_link`, con la configuración que funcionó en la Fase 2. La macro `foot_contact` ya existe y se amplía.
- `urdf/hexapod_params.xacro`: frecuencia del sensor y, para el modelo del interruptor real, su recorrido y su retardo.

**Paquete nuevo `hexapod_interfaces`** con `msg/FootContacts.msg`: seis valores sí/no (uno por pie, en el orden de `LEG_NAMES`) con una sola marca de tiempo. Un solo mensaje, así el control recibe los seis pies sincronizados.

**Nodo nuevo `hexapod_control/foot_contact_node.py`:** suscribe los seis tópicos de contacto que trae el puente desde Gazebo y publica `/hexapod/foot_contacts` a 100 Hz. Gazebo publica solo cuando hay contacto, así que el nodo marca «sin contacto» si un pie no recibe mensajes en un tiempo corto (por ejemplo 20 ms). Agrega un filtro antirrebote: el estado cambia solo si se mantiene unos pocos ciclos, porque un pie que roza el suelo hace parpadear el contacto. Con un parámetro se puede agregar el retardo de un interruptor real, para ver cuánto afecta al control.

**Script de verificación `scripts/verificar_pies.py`:** de pie, los seis pies marcan contacto; con una pata en el aire, esa deja de marcar; caminando, el gráfico muestra los dos trípodes alternándose y coincide con las fases de `gait.py`.

**Terminado cuando:** los seis estados llegan a `/hexapod/foot_contacts`, las tres pruebas del script pasan y el retardo entre el toque y el mensaje está medido.

### Fase 6 — Estimar la estabilidad (1 a 2 días)

**Objetivo:** pasar de seis valores sí/no a lo que necesita el control: qué polígono forman los pies apoyados y cuán cerca está el robot de volcar.

**Nodo nuevo `hexapod_control/stability_estimator.py`:**
- Polígono de apoyo con los pies en contacto, ubicados con la cinemática directa que ya existe en `kinematics.py`.
- Centro de masa del robot a partir de las masas del URDF y los ángulos de `/joint_states`.
- Margen de estabilidad estática: distancia de la proyección del centro de masa al borde más cercano del polígono, con el cuerpo inclinado según la IMU.
- Publica en `/hexapod/estabilidad` y dibuja en RViz el polígono y el centro de masa.

**Terminado cuando:** en RViz se ven el polígono y el centro de masa moviéndose con la marcha, y el margen coincide con uno calculado a mano en tres posturas.

### Fase 7 — Control para terreno irregular (1 a 2 semanas)

**Objetivo:** que el robot cruce el terreno lunar cumpliendo las metas de §3. Hoy `gait.py` genera trayectorias fijas: el pie baja hasta la altura nominal haya o no suelo. Se agregan cuatro capas en este orden, cada una con su parámetro para apagarla:

**7a. Detección de aterrizaje.** En el vuelo, el pie baja hasta que `/hexapod/foot_contacts` marca contacto, no hasta una altura fija. Si toca antes, se detiene ahí; si llega a la altura nominal sin tocar, sigue bajando hasta un máximo (por ejemplo 4 cm) y, si aún no toca, la marcha espera. Cambia `gait.py` y `gait_node.py`.

**7b. Altura de pie adaptativa.** Cada pie recuerda a qué altura tocó suelo y el cuerpo se ubica a la altura nominal sobre el plano promedio de los pies apoyados. Así el robot sube una rampa sin estirar las patas hasta el límite.

**7c. Nivelación del cuerpo con la IMU.** Un control PI sobre roll y pitch suma a cada pie apoyado una corrección de altura según su posición, para mantener el cuerpo horizontal o paralelo al terreno (configurable).

**7d. (Opcional) Recuperación de pisadas fallidas.** Si un pie no encuentra suelo dentro del máximo de 7a (un hoyo o el borde de una roca), la pata vuelve a levantarse y prueba un poco más adelante o atrás, mientras las otras cinco sostienen el cuerpo.

Cada capa se prueba primero en los terrenos controlados (7a y 7b en escalones, 7c en rampas, 7d en el campo de rocas con hoyos) y después en el terreno lunar.

**Fuentes para revisar al inicio de la fase:** trabajos de marcha adaptativa en hexápodos con sensores en los pies, por ejemplo los de los hexápodos Weaver y LAURON, y alguna revisión de control de robots con patas en terreno irregular. Se buscan y se enlazan en `DOCUMENTACION.md`; no los cito aquí porque aún no los leí.

**Terminado cuando:** cada capa mejora al menos una métrica de §3 respecto a la anterior en su terreno de prueba sin empeorar las demás, y el robot recorre 5 m del terreno lunar sin caerse.

### Fase 8 — Experimentos y métricas (1 semana)

**Objetivo:** medir, con repeticiones, cuánto mejora cada capa de control.

**Script nuevo `scripts/experimento_terreno.py`:** lanza la simulación sin interfaz gráfica, hace caminar al robot por una ruta fija, graba un rosbag y calcula las métricas de §3. Recorre la matriz:

| Factor | Niveles |
|---|---|
| Terreno | plano, rampa 10°, rampa 15°, escalones, rocas, lunar |
| Control | lazo abierto, +7a, +7b, +7c, +7d |
| Sensor | contacto ideal, con retardo de interruptor real |
| Semilla | 5 por combinación (cambia el terreno sintético) |

**Análisis** en `analysis/`: tablas con media y desviación, gráficos de roll y pitch en el tiempo, contactos por pie y margen de estabilidad. Se reutiliza `scripts/comun.py` de la Evaluación 2.

**Terminado cuando:** la tabla final está completa, cada número sale de un script que se puede volver a correr y hay una figura por pregunta de la tesis.

### Fase 9 — Documento de tesis (en paralelo desde la Fase 1)

Se escribe en `docs/tesis/` con la plantilla `analysis_orax`. Cada fase deja en `DOCUMENTACION.md` lo que el documento necesita (decisiones, mediciones, figuras), así el texto final se arma desde ahí y no de memoria.

### Fase 10 — Paso al robot real

El control no cambia: solo cambia quién publica los tópicos (principio 7).
- **Sensor:** un microinterruptor en la punta de cada tibia, con una almohadilla de goma que lo empuja al apoyar. Se elige el modelo por fuerza de accionamiento: debe cerrar con bastante menos de los ~6 N que carga un pie apoyado.
- **Lectura:** seis entradas digitales de la Raspberry Pi (GPIO) con resistencia de *pull-up*. No hace falta ADC.
- **Nodo nuevo `foot_contact_hw_node.py`:** lee los GPIO, aplica el mismo antirrebote que la simulación y publica el mismo `/hexapod/foot_contacts`.
- **Prueba:** comparar el gráfico de contactos de una marcha real con el de la simulación.

## 7. Resumen de archivos

| Archivo | Tipo | Fase | Qué hace |
|---|---|---|---|
| `README.md`, `DOCUMENTACION.md`, `.gitignore` | cambia | 0 | Proyecto nuevo |
| `urdf/hexapod_params.xacro` | cambia | 1, 5 | Desfase y lado de cada servo; parámetros del sensor |
| `urdf/leg.xacro` | cambia | 1, 5 | Servos en su lugar real con colisión; almohadilla del pie |
| `hexapod_control/robot_model.py`, `design_study.py` | cambia | 1 | Centro de masa y largos mínimos con el desfase |
| `analysis/dimension_study.py` | cambia | 1 | Estudio de dimensiones de nuevo |
| `worlds/prueba_heightmap.sdf` | nuevo | 2 | Prueba de riesgos |
| `scripts/generar_terreno.py` | nuevo | 3 | Relieve lunar sintético y terrenos de prueba |
| `worlds/luna.sdf` | nuevo | 4 | Mundo lunar |
| `launch/gazebo_launch.py`, `bringup_launch.py` | cambia | 4 | Argumento `world:=` y altura de aparición |
| `config/gz_bridge.yaml` | cambia | 4–5 | Tópicos de contacto |
| `urdf/gazebo.xacro` | cambia | 5 | Sensor de contacto en cada pie |
| `hexapod_interfaces/msg/FootContacts.msg` | nuevo | 5 | Mensaje de los seis pies |
| `hexapod_control/foot_contact_node.py` | nuevo | 5 | Contactos de Gazebo → contacto sí/no por pie |
| `scripts/verificar_pies.py` | nuevo | 5 | Contactos de pie, con una pata arriba y caminando |
| `hexapod_control/stability_estimator.py` | nuevo | 6 | Polígono de apoyo y margen de estabilidad |
| `hexapod_control/gait.py`, `gait_node.py`, `config/gait.yaml` | cambia | 7 | Aterrizaje, altura adaptativa, nivelación, recuperación |
| `scripts/experimento_terreno.py` | nuevo | 8 | Campaña de experimentos |
| `hexapod_control/foot_contact_hw_node.py` | nuevo | 10 | Interruptores reales por GPIO |

## 8. Riesgos

| Riesgo | Consecuencia | Qué hacemos |
|---|---|---|
| No tengo la orientación real de los servos | La Fase 1 queda a medias | César la saca del CAD; mientras tanto, se deja parametrizada y se corre el estudio con las dos orientaciones |
| El fémur de 60 mm queda bajo el nuevo mínimo | Hay que cambiar la cota | Se detecta en la Fase 1, antes de maquinar |
| El robot tiembla o atraviesa el heightmap | No hay mundo lunar | Fase 2a; plan B: malla en vez de heightmap |
| El sensor de contacto marca toques de la tibia o se pierde al fundir links | Contactos falsos | Fase 2b; respaldo: colisión del pie separada o junta del pie no fija |
| Heightmaps de 1025 px muy pesados | Simulación lenta | Bajar la zona central a 4 cm/píxel o a 10 × 10 m |
| Terreno sintético poco realista | Resultados discutibles | Coeficientes de los papers y comparación del histograma de pendientes con LOLA |
| El plazo no da para la Fase 7d | Menos alcance | 7d es opcional; 7a–7c bastan para el objetivo |

## 9. Lo que falta decidir

1. **Orientación de los servos** (para la Fase 1): hacia dónde queda la carcasa de cada servo de una pata respecto a su eje. Lo más rápido es una captura del ensamblaje en Inventor con una pata vista de lado y desde arriba.
2. **Metas de estabilidad:** ¿sirven los números de §3?
3. **Nombres de paquetes:** ¿iguales que en la Evaluación 2, o `lunar_hexapod_*`?

## Anexo A — Referencia: sitios reales del polo sur

Queda para una etapa posterior, si la tesis necesita un sitio real. Artemis III pasó a ser un vuelo de prueba en órbita baja terrestre y el primer alunizaje es ahora Artemis IV, sin sitio elegido ([NASA, Artemis III](https://www.nasa.gov/mission/artemis-iii/)); siguen vigentes las nueve regiones candidatas de 2024 ([NASA, 28 oct 2024](https://www.nasa.gov/news-release/nasa-provides-update-on-artemis-iii-moon-landing-regions/)). PGDA publica DEM LOLA de 5 m/píxel de varias de ellas, por ejemplo Mons Mouton Plateau (`Site20v2`, 108 MB), Malapert Massif (`Site23`), Haworth, Nobile Rim 1 (`Site06`) y Nobile Rim 2 (`DM2`) ([PGDA, producto 78](https://pgda.gsfc.nasa.gov/products/78); método en [Barker et al. 2021](https://doi.org/10.1016/j.pss.2020.105119)). A 5 m/píxel esos DEM solo sirven para el relieve grande; las rocas y cráteres chicos seguirían siendo sintéticos. También sirven para validar el terreno de la Fase 3: comparar su histograma de pendientes con el del relieve generado.

## Anexo B — Más adelante: presión en los pies

Cuando el control con contacto funcione, se puede medir cuánta fuerza hace cada pie. En Gazebo se probaría si el mensaje del sensor de contacto trae la fuerza (`wrench`) o se usaría un sensor de fuerza y torque en la junta del pie; en el robot, un FSR 402 (0,2 a 20 N) con un ADC ADS1115 por I²C, porque la Raspberry Pi no tiene entradas analógicas. Con fuerza se puede repartir la carga entre los pies y detectar un pie apoyado pero sin peso, dos cosas que el contacto sí/no no ve.

## Fuentes

- Rosenburg et al. (2011), [Global surface slopes and roughness of the Moon from the Lunar Orbiter Laser Altimeter](https://doi.org/10.1029/2010JE003716), *JGR Planets*. **Por leer en la Fase 3.**
- Xiao y Werner (2015), [Size-frequency distribution of crater populations in equilibrium on the Moon](https://doi.org/10.1002/2015JE004860), *JGR Planets*. **Por leer en la Fase 3.**
- Golombek et al. (2003), [Rock size-frequency distributions on Mars and implications for MER landing safety](https://doi.org/10.1029/2002JE002035), *JGR*. **Por leer en la Fase 3.**
- Bandfield et al. (2011), [Lunar surface rock abundance and regolith fines temperatures from LRO Diviner](https://doi.org/10.1029/2011JE003866), *JGR*. **Por leer en la Fase 3.**
- Gazebo Harmonic, ejemplos locales `heightmap.sdf`, `dem_moon.sdf` y `contact_sensor.sdf` en `/usr/share/gz/gz-sim8/worlds/`.
- NASA, [misión Artemis III](https://www.nasa.gov/mission/artemis-iii/) (actualizada el 19 oct 2026) y [regiones candidatas](https://www.nasa.gov/news-release/nasa-provides-update-on-artemis-iii-moon-landing-regions/) (28 oct 2024).
- PGDA, [High-Resolution LOLA Topography for Lunar South Pole Sites](https://pgda.gsfc.nasa.gov/products/78); Barker et al. (2021), [doi:10.1016/j.pss.2020.105119](https://doi.org/10.1016/j.pss.2020.105119).
