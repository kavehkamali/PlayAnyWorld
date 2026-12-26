#!/bin/bash
# Fetch NVIDIA kitchen assets (CC-BY-4.0) into assets-src/. Archives are kept in assets-src/zips.
set -euo pipefail
cd "$(dirname "$0")/../assets-src"
B=https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/resolve/main
get() {
  local n; n=$(basename "$1")
  [ -f "zips/$n.zip" ] || curl -sfL "$2/$1.zip" -o "zips/$n.zip"
  mkdir -p "kitchen/$n"
  unzip -q -o "zips/$n.zip" -d "kitchen/$n"
}
export -f get
mkdir -p zips kitchen
printf '%s\n' fixtures_lightwheel/{sinks,fridges,stoves,hoods,coffee_machines,windows,toasters,cabinets,handles} \
  objects_lightwheel/{glass_cup,plant,fruit_bowl,dish_rack,utensil_set,kettle,knife_block,paper_towel_holder,soap_dispenser,mug_tree,stool,flower_vase} |
  xargs -P 6 -I{} bash -c 'get "$1" "$2" || echo "FAIL $1"' _ {} "$B"
