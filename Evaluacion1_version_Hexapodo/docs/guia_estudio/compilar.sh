#!/bin/bash
# Compila la guía con XeLaTeX en docker (minted necesita -shell-escape).
# Uso, desde esta carpeta:  ./compilar.sh
cd "$(dirname "$0")"
REPO="$(cd ../.. && pwd)"
docker run --rm -u "$(id -u):$(id -g)" -v "$REPO":/w -w /w/docs/guia_estudio \
  texlive/texlive:latest sh -c \
  "xelatex -shell-escape -interaction=nonstopmode guia_estudio.tex >/dev/null; \
   xelatex -shell-escape -interaction=nonstopmode guia_estudio.tex >/dev/null"
grep -E '^!|Missing character|LaTeX Warning: (Reference|Citation)' guia_estudio.log | sort | uniq -c
ls -la guia_estudio.pdf
