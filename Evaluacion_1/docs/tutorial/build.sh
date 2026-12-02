#!/usr/bin/env bash
# Genera el tutorial en PDF y DOCX a partir de DOCUMENTACION.md, con Docker.
#
# Uso (desde Evaluacion_1/):   ./docs/tutorial/build.sh
# Salida: docs/tutorial/tutorial.pdf y docs/tutorial/tutorial.docx
#
# DOCUMENTACION.md es la fuente editable. Este script solo la adapta para
# imprimirla: quita el membrete HTML y el índice manual (pandoc genera el
# suyo) y reemplaza los símbolos que la tipografía del PDF no trae.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$ROOT/docs/tutorial"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

python3 - "$ROOT/DOCUMENTACION.md" "$TMP/tutorial.md" <<'PY'
import re, sys
s = open(sys.argv[1], encoding='utf-8').read()
s = s[s.index('# KUKA KR 4 R600'):]                 # sin el membrete HTML
s = re.sub(r'\*\*Documentación técnica.*?\n\n', '', s, count=1)
s = re.sub(r'\| \| \|\n\|---\|---\|\n(?:\|.*\n)+', '', s, count=1)   # tabla de portada
s = re.sub(r'## Índice.*?\n---\n', '', s, count=1, flags=re.S)
s = re.sub(r'^# KUKA KR 4 R600[^\n]*\n', '', s, count=1)
for a, b in (('✅', 'Sí'), ('🟡', 'Parcial'), ('├──', '|--'), ('└──', '`--'), ('│', '|')):
    s = s.replace(a, b)
open(sys.argv[2], 'w', encoding='utf-8').write(s)
PY

cat > "$TMP/meta.yaml" <<'YAML'
---
title: "KUKA KR 4 R600 sobre su pedestal: simulación con ROS 2, Gazebo y micro-ROS"
subtitle: "Documentación técnica y tutorial paso a paso"
author: "Cesar Olivares Lavalovich · Profesor: José Pascal"
date: "Universidad de Santiago de Chile · Open Robotics, 2° semestre 2026 · 1 de diciembre de 2026"
lang: es
toc: true
toc-depth: 2
geometry: margin=2.4cm
fontsize: 10.5pt
colorlinks: true
linkcolor: NavyBlue
urlcolor: NavyBlue
header-includes:
  - \usepackage{fancyhdr}
  - \pagestyle{fancy}
  - \fancyhf{}
  - \fancyhead[L]{\small Universidad de Santiago de Chile}
  - \fancyhead[R]{\small Open Robotics · Evaluación 1}
  - \fancyfoot[C]{\thepage}
  - \usepackage{float}
  - \usepackage{etoolbox}
  - \AtBeginEnvironment{longtable}{\footnotesize}
  - \usepackage{fvextra}
  - \DefineVerbatimEnvironment{Highlighting}{Verbatim}{breaklines,commandchars=\\\{\},fontsize=\footnotesize}
---
YAML

DOCKER_USER="$(id -u):$(id -g)"
PANDOC="docker run --rm -u $DOCKER_USER -v $ROOT:/data -v $TMP:/tmp/in -w /data pandoc/latex:latest"
COMUN="/tmp/in/meta.yaml /tmp/in/tutorial.md --from markdown+pipe_tables+implicit_figures --resource-path=/data"

# DOCX (editable en Word)
$PANDOC $COMUN --toc --toc-depth=2 -o docs/tutorial/tutorial.docx

# PDF: pandoc genera el .tex y TeX Live completo (que trae las tipografías) lo compila
$PANDOC $COMUN -s -V mainfont="Fira Sans" -V monofont="Fira Mono" -V mathfont="Fira Math" \
  -o /tmp/in/tutorial.tex
mkdir -p "$TMP/docs" && cp -r "$ROOT/docs/img" "$TMP/docs/img"
docker run --rm -u "$DOCKER_USER" -v "$TMP:/w" -w /w texlive/texlive:latest \
  sh -c 'xelatex -interaction=nonstopmode tutorial.tex >/dev/null && xelatex -interaction=nonstopmode tutorial.tex | tail -3'
cp "$TMP/tutorial.pdf" "$OUT/tutorial.pdf"

ls -la "$OUT"/tutorial.*
