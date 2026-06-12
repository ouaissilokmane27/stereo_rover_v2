#!/bin/bash
# ═══════════════════════════════════════════════════════════════
# fix_and_build.sh — Script de correction + compilation
# Exécuter sur Ubuntu : bash fix_and_build.sh
# ═══════════════════════════════════════════════════════════════

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
echo "=== stereo_rover — Fix & Build ==="
echo "Package: $SCRIPT_DIR"

# ── 1. Installer dos2unix si absent ──
if ! command -v dos2unix &>/dev/null; then
    echo ">>> Installation de dos2unix..."
    sudo apt install -y dos2unix
fi

# ── 2. Convertir tous les fichiers texte (supprimer \r) ──
echo ">>> Conversion fins de ligne Windows → Unix..."
find "$SCRIPT_DIR" -type f \( -name "*.py" -o -name "*.yaml" -o -name "*.xacro" -o -name "*.xml" -o -name "*.launch.py" -o -name "*.rviz" -o -name "*.world" -o -name "*.md" -o -name "*.txt" -o -name "CMakeLists.txt" \) -exec dos2unix {} \;

# ── 3. Rendre les scripts Python exécutables ──
echo ">>> chmod +x scripts Python..."
chmod +x "$SCRIPT_DIR/scripts/"*.py

# ── 4. Build ──
WS_DIR="$SCRIPT_DIR/../.."
if [ -f "$WS_DIR/src/stereo_rover/package.xml" ] || [ -f "$SCRIPT_DIR/package.xml" ]; then
    echo ">>> colcon build..."
    cd "$WS_DIR"
    colcon build --packages-select stereo_rover --symlink-install
    source install/setup.bash
    echo ">>> Build terminé avec succès !"
else
    echo ">>> ATTENTION: Le package n'est pas dans un workspace ROS2."
    echo "    Copier dans ~/ros2_ws/src/stereo_rover/ puis:"
    echo "    cd ~/ros2_ws && colcon build --packages-select stereo_rover"
fi

echo ""
echo "=== PRÊT ! Lancer avec : ==="
echo "  ros2 launch stereo_rover simulation_vslam.launch.py"
