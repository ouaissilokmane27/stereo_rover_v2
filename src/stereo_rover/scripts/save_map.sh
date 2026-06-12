#!/bin/bash
# ═══════════════════════════════════════════════════════════════
# Script pour sauvegarder la carte 2D générée par RTAB-Map
# ═══════════════════════════════════════════════════════════════

MAP_DIR="$(pwd)/maps"
mkdir -p "$MAP_DIR"

if [ -z "$1" ]; then
  MAP_NAME="my_map_$(date +%Y%m%d_%H%M%S)"
else
  MAP_NAME="$1"
fi

echo "Sauvegarde de la carte 2D sous : $MAP_DIR/$MAP_NAME"
ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/$MAP_NAME" --ros-args -p map_subscribe_transient_local:=true

echo "✅ Carte sauvegardée avec succès :"
echo " - $MAP_DIR/$MAP_NAME.yaml"
echo " - $MAP_DIR/$MAP_NAME.pgm"
