# Hexápodo en terreno lunar — Documentación por fase

Registro de lo que se hizo en cada fase del [plan](PLAN_TESIS.md): qué se cambió, por qué, qué se midió y qué quedó pendiente. Convención de origen de los datos, igual que en `hexapod_params.xacro`: **[medido]** por el autor, **[hoja]** hoja de datos, **[CAD]** modelo 3D de las piezas, **[hipótesis]** estimación propia.

## Punto de partida: la Evaluación 2

El proyecto parte del hexápodo de la Evaluación 2, copiado el 2 dic 2026. Ese robot tiene 18 servos MG996R, un cuerpo hexagonal de radio 80 mm, patas de 45/60/115 mm (coxa, fémur y tibia), IMU y cámara frontal, y camina con marcha trípode en Gazebo Harmonic con `ros2_control`. Se para a 110 mm de altura sin variación medible y camina con un error de velocidad del 9 al 15 %. Todo el detalle está en [`docs/heredado/DOCUMENTACION_E2.md`](docs/heredado/DOCUMENTACION_E2.md) y en el informe [`docs/heredado/informe/informe.pdf`](docs/heredado/informe/informe.pdf).

---

## Fase 0 — Preparar la carpeta (2 dic 2026) ✅

- Copia de `Evaluacion_2/` sin `build/`, `install/`, `log/` ni cachés.
- A `docs/heredado/`: el informe, la guía de estudio, el plan de ataque, el plan de trabajo (`PLAN_DE_TRABAJO_E2.md`) y el registro de etapas (`DOCUMENTACION_E2.md`) de la Evaluación 2. Se borró la carpeta `presentacion/`, que estaba vacía.
- `README.md` reescrito para el proyecto nuevo; `INICIO_RAPIDO.md`, la guía y `prueba_en_limpio.sh` apuntan a `Idea_tesis/`.
- `.gitignore`: rutas de los documentos heredados y `data/terreno/` (los heightmaps se regeneran).
- No se agregaron dependencias: el terreno será sintético, así que GDAL no hace falta. `scipy` se agrega en la Fase 3 si el generador la usa.
- Los paquetes conservan sus nombres. **No hacer `source` de `Evaluacion_2/install` y `Idea_tesis/install` en la misma terminal.**

**Comprobación:** `colcon build` compila los tres paquetes. Las pruebas se corrieron al final de la Fase 1, con sus cambios incluidos (ver abajo).

---

## Fase 1 — Eje real de los servos (en curso)

### El problema

El eje de salida del MG996R no está al centro de la carcasa. En la Evaluación 2 solo el servo de la coxa lo consideraba (`body.xacro`). Los servos del fémur y de la rodilla estaban dibujados y pesados como si el eje pasara por el centro, y el estudio de dimensiones calculaba los largos mínimos con la misma suposición.

### Lo que dicen las tapas

El servo va armado con dos tapas impresas que reemplazan las originales. Leí la geometría de los dos STEP (`MG996R_adapter-A.STEP` y `MG996R_adapter-B.STEP`, del repositorio `Hexodo_test`) con un script que recorre las superficies cilíndricas y los vértices del archivo:

| Pieza | Planta | Alto | Eje |
|---|---|---|---|
| Tapa A (lado del eje de salida) | 40 × 20 mm | 13,2 mm | agujero del eje y rebaje de 17 mm de diámetro para el resalte del servo en x = −10 mm, y = 0; otro rebaje para el engranaje en x = +1 mm |
| Carcasa del servo (entre tapas) | — | 21 mm [medido] | — |
| Tapa B (lado coaxial) | 40 × 20 mm | 13,2 mm (14 con un reborde de 0,8) | resalte cilíndrico convexo de 6 mm de diámetro en x = −10 mm, y = 0 |

El eje queda a **10 mm de un extremo** de la planta de 40 mm y centrado en el ancho; las dos tapas lo tienen en el mismo punto, así que el eje de salida y el apoyo coaxial están alineados. Visto desde el eje, la carcasa se extiende **10 mm hacia un lado y 30 mm hacia el otro**, y su centro queda corrido 10 mm. El alto del servo armado, 47,4 mm, supone que las tapas apoyan de tope en la carcasa de 21 mm; la tapa B tiene un reborde de 0,8 mm que podría cambiarlo. Queda como [hipótesis] hasta medir el servo armado con pie de metro.

### Cambios al modelo

- `hexapod_params.xacro`: `servo_x/y/z` pasan de 40,7 × 19,7 × 42,9 mm [hoja] a 40 × 20 × 47,4 mm [CAD]; `servo_shaft_offset` = 10 mm pasa a [CAD]. Nuevos `femur_servo_side` y `tibia_servo_side` (+1 carcasa hacia el pie, −1 hacia el cuerpo, 0 centrada).
- `body_plate_gap` de 45 a 47,4 mm [hipótesis]: supongo que las placas sujetan el servo de la coxa por sus tapas, y el servo armado ya no cabía en 45 mm. La batería baja 1,2 mm; la altura libre bajo ella queda en 61,3 mm (mínimo pedido: 60).
- `leg.xacro`: la macro `servo_visual` pasa a `servo_box`, que dibuja la carcasa corrida según su lado y le agrega **colisión** (antes solo tenía visual, así que una carcasa podía atravesar el suelo o una roca). El centro de masa de los links de coxa y fémur considera el desfase.
- `design_study.py`: `servo_extent()` calcula cuánto sobresale la carcasa a cada lado del eje. `min_coxa_length()`, `min_femur_length()` y el torque del fémur (`joint_torques()`) usan el lado de cada servo.
- Pruebas nuevas: extensión de la carcasa, largo mínimo del fémur en las cuatro orientaciones, efecto del desfase en el torque y que el URDF y el estudio usen las mismas medidas y orientación. La validación del modelo de torque contra Gazebo de la Evaluación 2 se corre con servos centrados, que es como se midió.

### Resultado: el torque casi no cambia; la geometría sí

`analysis/estudio_eje_servo.py` compara el diseño actual (coxa 45, fémur 60, tibia 115, R 80; postura d 60, H 100 mm) con el modelo de la Evaluación 2 y con cuatro orientaciones de los servos del fémur y la rodilla. Las cuatro suponen que la carcasa queda **a lo largo del segmento**, hacia el cuerpo o hacia el pie. Si una carcasa colgara arriba o abajo del eje, sería otro caso que este modelo todavía no representa:

| Caso | L1 mín [mm] | L2 mín [mm] | τ fémur ext. [N·m] | τ tibia ext. [N·m] | FS | Falla |
|---|---|---|---|---|---|---|
| Evaluación 2 (centrado, hoja) | 40,3 | 45,7 | 0,5055 | 0,1874 | 2,14 | — |
| fémur → cuerpo, rodilla → cuerpo | **50,0** | 45,0 | 0,5108 | 0,1874 | 2,11 | coxa corta |
| fémur → cuerpo, rodilla → pie | **50,0** | 25,0 | 0,5002 | 0,1874 | 2,16 | coxa corta |
| fémur → pie, rodilla → cuerpo | 30,0 | **65,0** | 0,5108 | 0,1874 | 2,11 | fémur corto |
| fémur → pie, rodilla → pie | 30,0 | 45,0 | 0,5002 | 0,1874 | 2,16 | — |

L1 y L2 mínimos incluyen 5 mm de holgura. FS es el factor de seguridad del peor servo (torque de bloqueo de 1,08 N·m sobre el torque máximo).

Dos lecturas:

1. **El torque cambia ±5,3 mN·m en el fémur, un 1 %.** Solo el servo de la rodilla influye, porque es el único que va en un link que gira con el fémur. Su centro de masa se corre 10 mm hacia el pie o hacia el cuerpo. La tibia no cambia, porque ningún servo va en el link de la tibia. El factor de seguridad se mueve entre 2,11 y 2,16, siempre sobre el 2,0 pedido. El sentido sí importa. El peso de la pata empuja hacia el lado contrario a la carga del pie y alivia al fémur. Con la carcasa de la rodilla hacia el cuerpo, el servo queda más cerca del eje del fémur, alivia menos y el fémur trabaja más (0,5108 contra 0,5002 N·m).
2. **La orientación decide si las cotas sirven.** De las cuatro orientaciones a lo largo del segmento, tres rompen el diseño actual. Con la carcasa del fémur hacia el cuerpo, la coxa necesita 50 mm y tiene 45. Con las carcasas enfrentadas (fémur hacia el pie, rodilla hacia el cuerpo), el fémur necesita 65 mm y tiene 60. Solo la orientación «las dos hacia el pie» deja válidas las cotas 45/60/115 mm, y además permitiría acortar la coxa a ~35 mm.

**Orientación provisoria del modelo:** las dos carcasas hacia el pie (`+1`, `+1`). No la elegí porque sepa que es la real: la elegí porque es la única de las cuatro que no rompe las cotas actuales, así que permite seguir trabajando. Está marcada [hipótesis] y **hay que confirmarla con el ensamblaje real** antes de fabricar.

### Verificación en Gazebo

Con el modelo corregido (orientación provisoria), en simulación sin interfaz:

| Prueba | Resultado | Evaluación 2 |
|---|---|---|
| `medir_postura.py --segundos 20` | 110,00 mm, variación ±0,00 mm, inclinación 0°, deriva 0 mm | 110,00 mm, ±0,00 mm |
| `prueba_integracion.py` (postura, sensores, joystick, teclado, parada) | 8/8; avanza 53,0 cm en 6 s, gira −106° en 5 s | 8/8 |
| `colcon test` (los tres paquetes) | 88 pruebas, 0 fallas | 80 |

Las colisiones nuevas de las carcasas no tocan el suelo ni de pie ni caminando en suelo plano.

### Pendiente para cerrar la Fase 1

- Confirmar, para el servo del fémur y el de la rodilla, hacia dónde apunta la carcasa (hacia el cuerpo, hacia el pie, arriba o abajo del eje) en el ensamblaje (`hexapodo.iam`).
- Confirmar en qué link va cada servo. El modelo supone que el del fémur va fijo a la coxa y el de la rodilla fijo al fémur; si fuera al revés (el servo gira con el segmento siguiente), cambian las cuentas.
- Si la orientación real es una de las tres que fallan, correr de nuevo `analysis/dimension_study.py` con esa orientación y actualizar las cotas en `docs/especificacion_diseno.md` antes de maquinar.
- Medir el alto del servo armado (tapas + carcasa) con pie de metro, y confirmar que las placas del cuerpo lo sujetan por las tapas.
- `analysis/resultado_estudio.json` y las figuras del estudio quedaron desactualizados respecto de las medidas nuevas. Con la orientación provisoria, `dimension_study.py` elegiría una coxa de ~35 mm. No se vuelve a correr hasta confirmar la orientación.
- Repetir la medición de torque en tres patas (`scripts/medir_torque_tripode.py`) para comprobar que el modelo y Gazebo siguen coincidiendo con el desfase.
- El estudio sigue revisando el choque del servo del fémur solo contra el borde de la placa del cuerpo. Con la carcasa hacia el cuerpo también podría tocar el servo de la coxa, que está entre las placas. Eso se revisa con el CAD.
