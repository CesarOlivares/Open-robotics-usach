# Presentación: KUKA KR 4 R600 en ROS 2

Presentación del proyecto con la plantilla Beamer **USACH theme** (tema Trigon), sin animaciones ni transiciones. Dura unos 15 minutos: 17 láminas de exposición (con el control PID), más tres anexos y las referencias.

| Archivo | Contenido |
|---|---|
| `Presentacion_KR4.pdf` | Presentación compilada |
| `main.tex` | Preámbulo de la plantilla: datos de portada, colores y paquetes |
| `frames.tex` | Contenido: cada tema es un diagrama o una tabla, y después el código real |
| `referencias.bib` | Referencias en formato IEEE |
| `*.jpg`, `*.png`, `trigon_*.pdf` | Recursos de la plantilla USACH |

Las figuras se toman de `../docs/img/`, las mismas de `DOCUMENTACION.md`.

## Compilar

Requiere TeX Live completo (paquetes `beamertheme-trigon`, `sourcesanspro`, `listings`, `tikz`). Sin instalar nada, con Docker:

```bash
cd Evaluacion_1
docker run --rm -u $(id -u):$(id -g) -v $PWD:/w -w /w/presentacion texlive/texlive:latest latexmk -pdf main.tex
cp presentacion/main.pdf presentacion/Presentacion_KR4.pdf
```

También compila en Overleaf (web) subiendo esta carpeta junto con `docs/img/`.
