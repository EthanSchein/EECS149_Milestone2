#!/bin/sh
# Render the hand-curated CFGs in this folder to SVG and PNG (needs Graphviz `dot`).
cd "$(dirname "$0")"
for f in cfg*.dot; do
  dot -Tsvg "$f" -o "${f%.dot}.svg"
  dot -Tpng -Gdpi=150 "$f" -o "${f%.dot}.png"
done
