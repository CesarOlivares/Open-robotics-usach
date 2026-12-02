# Hexápodo en terreno lunar con sensores de contacto — idea de tesis

Proyecto personal de Cesar Olivares Lavalovich, fuera de la pauta del curso Open Robotics.

El hexápodo de la Evaluación 2 (18 servos MG996R, ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`, marcha trípode) camina bien en suelo plano, pero su marcha es de lazo abierto: no sabe cuándo un pie toca el suelo. Este proyecto le agrega un sensor de contacto en cada pie y un control que usa esos sensores y la IMU para mantenerse estable en un terreno lunar montañoso generado por simulación. La física es la terrestre, porque el objetivo es entender la simulación y llevar el mismo control al robot real.

> Parte como copia de `Evaluacion_2/` del 2 dic 2026. Los paquetes se llaman igual que allá: **nunca hagas `source` de los dos `install/` en la misma terminal.**

## Empezar

```bash
./instalar.sh                                     # dependencias + compilación
source install/setup.bash
ros2 launch hexapod_bringup bringup_launch.py     # simulación (por ahora, suelo plano)
```

## Documentos

| Documento | Para qué |
|---|---|
| [`PLAN_TESIS.md`](PLAN_TESIS.md) | Plan por fases: qué se hace, con qué archivos, de dónde sale la información y cuándo está terminado |
| [`DOCUMENTACION.md`](DOCUMENTACION.md) | Registro de cada fase: decisiones, mediciones y problemas |
| [`INICIO_RAPIDO.md`](INICIO_RAPIDO.md) | Instalar, ejecutar y comprobar |
| [`docs/GUIA_DESDE_CERO.md`](docs/GUIA_DESDE_CERO.md) | Paquetes, nodos, tópicos, xacro y variables del robot |
| [`docs/especificacion_diseno.md`](docs/especificacion_diseno.md) | Cotas de fabricación del estudio de dimensiones |
| [`docs/heredado/`](docs/heredado/) | Informe, guía, plan y registro de la Evaluación 2, sin cambios |

## Estado

| Fase | Estado |
|---|---|
| 0. Preparar la carpeta | ✅ |
| 1. Eje real de los servos | en curso: modelo corregido; falta confirmar la orientación de cada servo |
| 2 a 10 | pendientes |
