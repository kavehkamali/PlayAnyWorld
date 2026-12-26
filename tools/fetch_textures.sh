#!/bin/bash
# Scanned textures and sky from Poly Haven (CC0).
set -euo pipefail
cd "$(dirname "$0")/../assets-src/tex"
for a in herringbone_parquet oak_veneer_01 long_white_tiles painted_plaster_wall; do
  for m in Diffuse:diff nor_gl:nor_gl Rough:rough; do
    f="${a}_${m#*:}_2k.jpg"; [ -f "$f" ] || curl -sfL "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/$a/$f" -o "$f" &
  done
done
[ -f ballawley_park_4k.hdr ] || curl -sfL "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/4k/ballawley_park_4k.hdr" -o ballawley_park_4k.hdr &
wait; ls -la
