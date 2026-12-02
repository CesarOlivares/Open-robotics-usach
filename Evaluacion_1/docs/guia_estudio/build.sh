#!/usr/bin/env bash
# Genera la guía de estudio en PDF y DOCX a partir de GUIA_DESDE_CERO.md, con Docker.
# Uso (desde Evaluacion_1/):   ./docs/guia_estudio/build.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$ROOT/docs/guia_estudio"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

python3 - "$OUT/GUIA_DESDE_CERO.md" "$TMP/guia.md" <<'PY'
import re, sys
s = open(sys.argv[1], encoding='utf-8').read()
s = s[s.index('**Cómo usarla.**'):]
s = re.sub(r'## Índice.*?\n---\n', '', s, count=1, flags=re.S)
s = s.replace('../img/', 'docs/img/')
for a, b in (('├──', '|--'), ('└──', '`--'), ('│', '|')):
    s = s.replace(a, b)
s = 'Esta guía es para quien se perdió en la base y quiere entender el proyecto sin saber ROS 2.\n\n' + s
open(sys.argv[2], 'w', encoding='utf-8').write(s)
PY

cat > "$TMP/meta.yaml" <<'YAML'
---
title: "Guía de estudio desde cero"
subtitle: "Cómo funciona el proyecto del KUKA KR 4 R600 en ROS 2"
author: "Cesar Olivares Lavalovich"
date: "Open Robotics · Universidad de Santiago de Chile · diciembre de 2026"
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
  - \fancyhead[L]{\small Guía de estudio}
  - \fancyhead[R]{\small Open Robotics · Evaluación 1}
  - \fancyfoot[C]{\thepage}
  - \usepackage{fvextra}
  - \DefineVerbatimEnvironment{Highlighting}{Verbatim}{breaklines,commandchars=\\\{\},fontsize=\footnotesize}
  - \RecustomVerbatimEnvironment{verbatim}{Verbatim}{breaklines,fontsize=\footnotesize}
---
YAML

U="$(id -u):$(id -g)"
PANDOC="docker run --rm -u $U -v $ROOT:/data -v $TMP:/tmp/in -w /data pandoc/latex:latest"
COMUN="/tmp/in/meta.yaml /tmp/in/guia.md --from markdown+pipe_tables+implicit_figures --resource-path=/data"
$PANDOC $COMUN --toc --toc-depth=2 -o docs/guia_estudio/guia_estudio.docx
$PANDOC $COMUN -s -V mainfont="Fira Sans" -V monofont="Fira Mono" -V mathfont="Fira Math" -o /tmp/in/guia.tex
mkdir -p "$TMP/docs" && cp -r "$ROOT/docs/img" "$TMP/docs/img"
docker run --rm -u "$U" -v "$TMP:/w" -w /w texlive/texlive:latest \
  sh -c 'xelatex -interaction=nonstopmode guia.tex >/dev/null && xelatex -interaction=nonstopmode guia.tex | tail -2'
cp "$TMP/guia.pdf" "$OUT/guia_estudio.pdf"
ls -la "$OUT"/guia_estudio.*
