#!/bin/bash
# AGV control panel (one window instead of many terminals). See tools/agv_panel.py.
#   ./panel.sh          lab: real robot (domain 26, /klemen, Zenoh)
#   ./panel.sh --sim    simulation on this PC only (cannot reach the robot)
HERE="$(dirname "$(readlink -f "$0")")"
# Started from a VS Code (snap) terminal: undo its desktop variables, otherwise Qt programs
# (display) crash with "GLib-GIO-ERROR ... does not contain a key named 'antialiasing'"
for v in $(env | sed -n 's/^\([A-Z_]*\)_VSCODE_SNAP_ORIG=.*/\1/p'); do
    orig="${v}_VSCODE_SNAP_ORIG"
    if [[ -n "${!orig}" ]]; then export "$v=${!orig}"; else unset "$v"; fi
done
unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE
source ~/ros/setup.bash
source "$HERE/install/setup.bash"
if [[ "$1" == "--sim" ]]; then source "$HERE/sim.bash"; fi
exec python3 "$HERE/tools/agv_panel.py" "$@"
