# Protocolo de pruebas con hardware (ESP32 + joystick)

Pruebas de la fase 5 que requieren la placa física (ESP32 + joystick). Todo lo que se pudo verificar sin hardware ya está probado (ver "Estado previo"). Se ejecutan en orden: si una falla, se resuelve antes de seguir.

## Estado previo (verificado sin hardware)

| Ítem | Resultado |
|---|---|
| Firmware compila (esp32 core 2.0.2, micro_ros_arduino 2.0.8-jazzy) | 🟡 compiló sin errores con los nombres de Octavius; el cambio a `kr4_joystick` es solo de nombres, pero **hay que recompilarlo** al cargarlo (no hay `arduino-cli` en el PC de desarrollo) |
| Agente micro-ROS abre un puerto serial y espera | ✅ probado con puerto virtual |
| `bringup_launch.py use_microros:=true` levanta todo junto (con puerto serial virtual) | ✅ |
| `arm_commander` con joystick simulado (`ros2 topic pub` sobre `/kr4/joystick`) | ✅ A1 y A2 se mueven en ambos sentidos, se detienen al soltar y el botón no mueve la pinza |

## Preparación

1. Armar el circuito según [`circuito_joystick.md`](circuito_joystick.md) (VCC → **3V3**).
2. Conectar la ESP32 por USB y anotar el puerto: `ls /dev/ttyUSB* /dev/ttyACM*`.
3. Cargar `firmware/kr4_joystick/kr4_joystick.ino` desde el Arduino IDE y **cerrar el Monitor Serie**.
4. **No tocar el joystick** durante el arranque de la placa (calibra el centro).

## Pruebas

| # | Prueba | Cómo | Resultado esperado | ✔ |
|---|---|---|---|---|
| H1 | LED sin agente | Placa alimentada, sin lanzar nada | LED parpadea (2 Hz) | ☐ |
| H2 | Conexión con el agente | `ros2 launch kr4_bringup bringup_launch.py use_microros:=true` (agregar `serial_port:=...` si no es `/dev/ttyUSB0`) | LED fijo; en el log del agente aparece `session established` | ☐ |
| H3 | Nodo visible en ROS 2 | `ros2 node list` | Aparece `/kr4_joystick` | ☐ |
| H4 | Frecuencia | `ros2 topic hz /kr4/joystick` | ≈ 20 Hz | ☐ |
| H5 | Reposo | `ros2 topic echo /kr4/joystick` con el joystick suelto | `axes` cerca de 0 (\|v\| < 0,05) | ☐ |
| H6 | Extremos | Llevar cada eje a sus topes | `axes` llega a −1 y +1 en cada eje | ☐ |
| H7 | Botón | Presionar el joystick | `buttons: [1]` | ☐ |
| H8 | A1 (base) | Mover eje X | La base gira en Gazebo y RViz; suelto, se detiene | ☐ |
| H9 | A2 (hombro) | Mover eje Y | El hombro se mueve; se detiene en su límite blando (−195° + 1,1° o +40° − 1,1°) | ☐ |
| H10 | Sentido de los ejes | Derecha / adelante | Derecha = base hacia la derecha del robot (A1 positivo, horario visto desde arriba); adelante = brazo hacia adelante (A2 positivo). Si no, cambiar el signo en `joystick_axis_sign` de `config/teleop.yaml` y recompilar | ☐ |
| H11 | Joystick + teclado juntos | Mover el joystick mientras se usa `keyboard_teleop` | Ambos funcionan a la vez, ninguno anula al otro | ☐ |
| H12 | Desconexión del cable | Desconectar el USB en pleno movimiento | A1 y A2 se detienen en ≤ 0,2 s (watchdog) | ☐ |
| H13 | Reconexión | Volver a conectar el USB | LED vuelve a fijo y el joystick funciona sin reiniciar nada (puede requerir relanzar el agente si cambió el puerto) | ☐ |
| H14 | Reinicio del agente | Cerrar y volver a lanzar solo el agente: `ros2 launch kr4_bringup microros_agent_launch.py` | La placa se reconecta sola | ☐ |
| H15 | Agente por Docker (opcional) | `... use_microros:=true agent:=docker` | Igual que H2–H4 | ☐ |

## Evidencia para la documentación

- Video corto: joystick moviendo A1 y A2 en Gazebo.
- Captura de `ros2 node list` y de `ros2 topic hz /kr4/joystick`.
- Captura de `rqt_graph` con `/kr4_joystick → /kr4/joystick → /arm_commander`.
- Foto del circuito armado.

## Registro de resultados

| Fecha | Pruebas | Observaciones |
|---|---|---|
| | | |
