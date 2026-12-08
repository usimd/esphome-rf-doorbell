#!/usr/bin/env bash
# Check and export one KiCad project with kicad-cli (KiCad 10).
# Usage: scripts/kicad-export.sh <project.kicad_pro> <output dir>
# Produces: erc.rpt, drc.rpt, schematic.pdf, bom.csv, gerbers.zip (Gerber + drill),
# positions.csv. Fails on ERC/DRC errors; warnings are reported but tolerated.
set -euo pipefail

pro=$(realpath "$1")
out=$(realpath -m "$2")
dir=$(dirname "$pro")
name=$(basename "$pro" .kicad_pro)
sch="$dir/$name.kicad_sch"
pcb="$dir/$name.kicad_pcb"

mkdir -p "$out/gerbers"
status=0

echo "::group::ERC $name"
kicad-cli sch erc --severity-error --exit-code-violations -o "$out/erc.rpt" "$sch" || status=1
cat "$out/erc.rpt"
echo "::endgroup::"

echo "::group::DRC $name"
kicad-cli pcb drc --severity-error --refill-zones --schematic-parity --exit-code-violations -o "$out/drc.rpt" "$pcb" || status=1
cat "$out/drc.rpt"
echo "::endgroup::"

kicad-cli sch export pdf -o "$out/schematic.pdf" "$sch"
kicad-cli sch export bom -o "$out/bom.csv" \
  --fields 'Reference,Value,Footprint,MPN,${QUANTITY},${DNP}' \
  --labels 'Refs,Value,Footprint,MPN,Qty,DNP' \
  --group-by 'Value,Footprint,MPN,${DNP}' --ref-range-delimiter '' \
  "$sch"
inner=$( (grep -o '"In[0-9]*\.Cu" signal' "$pcb" | cut -d'"' -f2 | sort -u -V || true) | tr "\n" ",")
layers="F.Cu,${inner}B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"
kicad-cli pcb export gerbers --check-zones --subtract-soldermask -l "$layers" -o "$out/gerbers/" "$pcb"
kicad-cli pcb export drill --format excellon --excellon-separate-th --generate-map --map-format gerberx2 -o "$out/gerbers/" "$pcb"
kicad-cli pcb export pos --format csv --units mm --side both -o "$out/positions.csv" "$pcb"
python3 -m zipfile -c "$out/gerbers.zip" "$out"/gerbers/*
rm -rf "$out/gerbers"

exit $status
