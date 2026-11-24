# Local_PC_AGV

Copy of `~/ros/src` from the lab PC (2026-11-24), kept separate so nothing in `src/` is overwritten.

- `amsagv/amsagv/planning.py`: Task 3, A* path planning (`find_path`) and action generation (`generate_actions`).
- `astar_animation.html`: open in a browser to step through A* on a small A–F example (open/closed lists, row updates).

Note: `agv.py`, `control_line.py` and `control_point_odom.py` in this folder are OLDER than the ones in `src/`.
Only `planning.py` is new here.

Test the planner on its own:

    cd Local_PC_AGV/amsagv && python3 -m amsagv.planning
