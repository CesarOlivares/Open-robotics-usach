# KUKA KR 4 R600: el URDF y la hoja de datos

De KUKA se usa **solo el URDF** del robot, para crear la descripción del robot (`robot_description`). Este proyecto no instala ni usa ningún paquete de KUKA para ROS 2 (ni `kuka_agilus_support`, ni `kuka_gazebo`, ni `kuka_kr_moveit_config`, ni los drivers): el pedestal, la pinza, los sensores, `ros2_control`, el mundo de Gazebo y los launch son propios.

## Qué hay aquí

Copia **sin modificar** de los archivos del URDF, tal como están en el repositorio de KUKA.

| Archivo | Qué es | Origen |
|---|---|---|
| `kuka_agilus_support/urdf/kr4_r600_macro.xacro` | Macro del URDF: 6 ejes, inercias y límites de posición, velocidad y esfuerzo | [kroshu/kuka_robot_descriptions](https://github.com/kroshu/kuka_robot_descriptions), rama `master` (Jazzy), commit `d2fa4377b77b7370cdcf6e52b430fc514a0eef19` (6 oct 2026) |
| `kuka_agilus_support/meshes/kr4_r600/` | Mallas que el URDF referencia: visuales (`.dae`) y de colisión (`.stl`) | mismo repositorio y commit |
| `datasheet/KR4_R600_datasheet_V6.1_2022.pdf` | Hoja de datos del KR 4 R600 | KUKA 0000-356-043, V6.1, 27 may 2022 |
| `LICENSE` | Licencia del repositorio de KUKA (Apache-2.0) | mismo repositorio |

El paquete `kr4_description` usa la macro y las mallas con una sola diferencia de lugar: las mallas viven en `src/kr4_description/meshes/`, y la macro se instancia con `package_name="kr4_description"`.

## Datos clave (hoja de datos, coinciden con el URDF)

| | |
|---|---|
| Alcance máximo | 601 mm (el URDF da 600,3 mm del eje A2 al centro de muñeca) |
| Carga | 3 kg nominal; 4,63 kg máximo solo con centro de masa en 0 mm |
| Repetibilidad | ± 0,015 mm |
| Peso | ≈ 27 kg (suma de masas del URDF ≈ 26 kg) |
| Huella | 179 × 179 mm |
| Controlador | KR C5 micro: 300 × 134 × 392 mm (An × Al × Pr), 9,8 kg |

| Eje | Rango | Velocidad máxima (`limit` del URDF) |
|---|---|---|
| A1 | ± 170° | 336 °/s |
| A2 | −195° / +40° | 336 °/s |
| A3 | −115° / +150° | 487,5 °/s |
| A4 | ± 185° | 600 °/s |
| A5 | ± 120° | 529 °/s |
| A6 | ± 350° | 800 °/s |

Altura del eje A2 sobre la base: 330 mm. Pose HOME de KUKA (0, −90, 90, 0, 0, 0): TCP en (385, 0, 640) mm.

## Lo que no está aquí

- **Pedestal y controlador**: el URDF de KUKA no trae ninguno. Se modelan en `kr4_description/urdf/pedestal.xacro`.
- **CAD STEP y manual de especificación**: están en el portal my.KUKA y piden cuenta. No se descargaron.
