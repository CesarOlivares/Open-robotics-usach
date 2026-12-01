# KUKA KR 4 R600: material de referencia

Copia **sin modificar** de los archivos oficiales de KUKA para el KR 4 R600. Es la base para armar el paquete `*_description` del brazo; las adaptaciones (nombres al estilo de clases, pedestal, controlador) se hacen después, sobre una copia aparte.

## De dónde sale cada cosa

| Carpeta | Origen | Licencia |
|---|---|---|
| `kuka_agilus_support/` (xacro, límites, mallas, launch de prueba) | [kroshu/kuka_robot_descriptions](https://github.com/kroshu/kuka_robot_descriptions), rama `master` (Jazzy), commit `d2fa4377b77b7370cdcf6e52b430fc514a0eef19` (6 oct 2026), paquete versión 2.0.2 | Apache-2.0 (`LICENSE`) |
| `kuka_gazebo/` | mismo repositorio y commit; `fake_hardware_config_6_axis.yaml` viene de `kuka_resources/config/` | Apache-2.0 |
| `kuka_kr_moveit_config/` | mismo repositorio y commit (config, srdf y launch genéricos de los KR) | Apache-2.0 |
| `datasheet/KR4_R600_datasheet_V6.1_2022.pdf` | hoja de datos KUKA 0000-356-043 / V6.1 / 27.05.2022, descargada de uploads.unchainedrobotics.de | © KUKA Deutschland GmbH |

El README del repositorio marca el `kr4_r600` como verificado en transformaciones, límites de posición, velocidad y esfuerzo, inercias y mallas de colisión, con soporte de Gazebo.

También existen como paquetes binarios de Jazzy (`ros-jazzy-kuka-agilus-support`, `ros-jazzy-kuka-gazebo`, `ros-jazzy-kuka-kr-moveit-config`, `ros-jazzy-kuka-resources`, versión 2.0.2), no instalados en este equipo.

## Datos clave (hoja de datos, coinciden con el URDF)

| | |
|---|---|
| Alcance máximo | 601 mm (el URDF da 600,3 mm del eje A2 al centro de muñeca) |
| Carga | 3 kg nominal; 4,63 kg máximo solo con centro de masa en 0 mm |
| Repetibilidad | ± 0,015 mm |
| Peso | ≈ 27 kg (suma de masas del URDF ≈ 26 kg) |
| Huella | 179 × 179 mm |
| Controlador | KR C5 micro: 300 × 134 × 392 mm (An × Al × Pr), 9,8 kg |

| Eje | Rango | Vel. máx (URDF) |
|---|---|---|
| A1 | ± 170° | 336 °/s |
| A2 | −195° / 40° | 336 °/s |
| A3 | −115° / 150° | 487,5 °/s |
| A4 | ± 185° | 600 °/s |
| A5 | ± 120° | 529 °/s |
| A6 | ± 350° | 800 °/s |

Altura del eje A2 sobre la base: 330 mm. Pose HOME de KUKA (0, −90, 90, 0, 0, 0): TCP en (385, 0, 640) mm.

## Lo que no está aquí

- **Pedestal y controlador**: el repositorio no trae malla de pedestal ni del KR C5 micro. Hay que modelarlos (cajas o CAD propio) usando la huella de 179 × 179 mm y la junta `world-base_link`, que acepta `x y z roll pitch yaw`.
- **CAD STEP y manual de especificación**: están en el portal my.KUKA y piden cuenta. No se descargaron.
