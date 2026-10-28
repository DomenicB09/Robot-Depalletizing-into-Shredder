#!/usr/bin/env bash
# Ziel 1 komplett in der Simulation pruefen:
#   1) MoveIt + simulierte Controller + Pick-and-Place (10 Wuerfel)
#   2) unabhaengige Nachpruefung der gefahrenen Bahnen mit exakten 3D-Netzen (MuJoCo/FCL)
# Aufruf (ROS 2 Humble aktiv, Workspace gebaut):  tools/run_ziel1_sim.sh [anzahl_wuerfel]
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/results/ziel1_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
set +u; source "$ROOT/ros2_ws/install/setup.bash"; set -u
echo "== 1) MoveIt-Simulation (Protokoll: $OUT) =="
timeout 900 ros2 launch piper_depal ziel1_sim.launch.py use_rviz:=false cubes:="${1:-0}" \
    report:="$OUT/ziel1_report.json" > "$OUT/ros.log" 2>&1
grep -E "ziel1_pick_place\]" "$OUT/ros.log" | sed 's/.*\]: //'
python3 - "$OUT/ziel1_report.json" <<'PY' || exit 2
import json, sys
r = json.load(open(sys.argv[1]))
sys.exit(0 if r.get('passed') else 1)
PY
echo "== 2) Nachpruefung mit exakten 3D-Netzen =="
cd "$ROOT/simulation" && env -u PYTHONPATH "${SIM_PYTHON:-python3}" ziel1_replay.py "$OUT/ziel1_report.json" --every 2 | tee "$OUT/replay.txt" | tail -3
exit ${PIPESTATUS[0]}
