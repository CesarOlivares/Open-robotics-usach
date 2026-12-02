# Presentación: KUKA KR 4 R600 en ROS 2

Presentación formal del proyecto sobre la **plantilla USACH 16:9**, para unos 15 minutos de exposición: 16 diapositivas, la de cierre y un anexo con los comandos para ejecutarlo.

| Archivo | Contenido |
|---|---|
| `Presentacion_KR4.pptx` | La presentación, editable en PowerPoint |
| `Presentacion_KR4.pdf` | La misma presentación exportada a PDF |
| `plantilla_usach_16x9.pptx` | Plantilla USACH de origen (portada verde y diapositiva de contenido) |
| `generar_pptx.py` | Programa que arma la presentación sobre la plantilla |

Las figuras se toman de `../docs/img/`, las mismas de `DOCUMENTACION.md`. Los diagramas (arquitectura, lazo PID, micro-ROS) son formas de PowerPoint, así que se pueden editar directamente.

## Regenerar

Si se cambia el contenido en `generar_pptx.py` (requiere `python-pptx`):

```bash
cd Evaluacion_1/presentacion
python3 generar_pptx.py plantilla_usach_16x9.pptx Presentacion_KR4.pptx
soffice --headless --convert-to pdf Presentacion_KR4.pptx
```

Si se edita el `.pptx` a mano en PowerPoint, no volver a correr el generador: sobrescribe esos cambios.

## Versión anterior en Beamer

`main.tex`, `frames.tex`, `referencias.bib` y los recursos del tema Trigon son la versión anterior en LaTeX (Beamer). Ya no se usan para la exposición; `usach_logo.jpg` sigue en uso en el encabezado de `DOCUMENTACION.md`.
