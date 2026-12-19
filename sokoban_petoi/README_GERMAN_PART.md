# German (Ostfalia) part – Petoi + shared vision

Author: Durio Ngnimpea (Ostfalia). Pocketbot firmware and the Sokoban solver are
done by the Taiwan team (see `playground_*.py`, `../hackathon/pocketbot/`).

## What the German part does

The Pocketbots solve the Sokoban puzzle by pushing cylinders along the lines.
If a cylinder is stuck (edge, corner – the solver finds these as "rescues"),
**the Petoi picks it up and places it on another rail node**.

```
camera ──► ArUco detection ──► homography (cm) ──► map (occupancy grid)
                                                      │
solver: "rescue (0,0) -> (2,1)" ──UDP──► petoi_rescue.py ──► A* path ──► Petoi (serial)
                                                      ▲            │
                                                      └── camera feedback, replanning
```

| Step (assignment) | Where |
|---|---|
| Detect Petoi, Pocketbot, cylinders (ID, x, y, θ) | `core/detection.py`, `core/mapping.py` |
| Workspace map, Pocketbot as obstacle | `core/planner.py` (`build_grid`) |
| Collision-free path to a gripping position | `core/planner.py` (A*, approach side selection) |
| Grip, carry, place, taking size/turning into account | `core/task.py` (state machine) |
| Execute, monitor with camera, replan | `core/task.py`, `core/controller.py` |
| Check that the cylinder reached its target | `core/task.py` (state `CHECK`) |
| Visualization (IDs, positions, route, status) | `core/visualize.py` |
| Rail grid, rescue command, solver interface | **`petoi_rescue.py`** |
| Evaluation | `petoi_rescue.py --eval`, `evaluate.py`, `tools/test_detection.py` |

## Quick start (simulation, no hardware)

```bash
pip install -r requirements.txt
python petoi_rescue.py --sim --from 0,0 --to 2,1        # one rescue with a window
python petoi_rescue.py --sim --eval 12 --headless       # evaluation -> results/
python -m pytest tests                                   # all tests
```

Rail coordinates are the same as in the solver (`playground_bfs.py`): half a
junction spacing, (0,0) top left of the portrait layout, x 0..6, y 0..8.
Junctions have even x and y.

## Real hardware

1. **Print markers:** `python tools/generate_markers.py --playground`
   (print at 100 %, size of the black square is written on each marker).

   | ID | Object | Black square |
   |----|--------|--------------|
   | 1 | Petoi (top edge of marker = front) | 5.6 cm |
   | 10, 11 | Pocketbot 1, 2 | 2.6 cm |
   | 20–29 | Cylinders (on the lid) | 3.0 cm |
   | 40–43 | Field corners | 5.0 cm |

2. **Corner markers:** centre 6 cm diagonally outside the four outer junctions
   (`CORNER_OFFSET_CM`). 40 = near junction (6,8), 41 = (6,0), 42 = (0,0), 43 = (0,8)
   – start `tools/test_detection.py` and check that the junction dots in the
   window lie on the printed lines.
3. **Camera:** fixed above the field, `tools/calibrate_camera.py` once.
4. **Petoi commands:** `tools/test_petoi.py --port COM5` – check walking/turning and
   find the gripper joint commands, write them into `GRIP_SEQUENCE` /
   `RELEASE_SEQUENCE` in `config.py`. Measure `GRIP_OFFSET` (marker centre → gripper).
5. **Run:**
   ```bash
   python petoi_rescue.py --camera 0 --from 0,0 --to 2,1              # dry run, prints commands
   python petoi_rescue.py --camera 0 --port COM5 --from 0,0 --to 2,1 --record
   ```

## Interface to the solver (UDP, JSON)

Start the Petoi side as a server:
```bash
python petoi_rescue.py --camera 0 --port COM5 --server     # real
python petoi_rescue.py --sim --server                      # simulation
```
The solver sends to port **5007**:
```json
{"cmd": "rescue", "from": [0, 0], "to": [2, 1]}
{"cmd": "rescue", "cylinder": 20, "to": [2, 1]}
{"cmd": "ping"}
```
and gets one reply when the rescue is finished:
```json
{"status": "SUCCESS", "cylinder": 20, "to": [2, 1], "duration_s": 34.1,
 "placement_error_cm": 0.4, "replans": 0, "attempts": 0, "home": true}
```
`status` is `SUCCESS` or `FAILED` (with `reason`, e.g. *target node occupied*,
*approach blocked by Pocketbot*). After a success the Petoi walks back to the
parking spot `HOME`, so the Pocketbots can continue. Example client:
`python tools/send_rescue.py --from 0,0 --to 2,1`.

In addition, all positions are published 10×/s on UDP port 5005 (see `core/interface.py`).

## Safety with the Pocketbot

- The Pocketbot is an obstacle in the map (its size + safety margin).
- If its marker is hidden (e.g. under the gripper), its last known position is used.
- The Petoi stops if the Pocketbot is in its driving corridor (body width, gripper
  reach). After 4 s it replans; approach directions that point at the Pocketbot are
  not used. After 3 blocked approaches the rescue fails fast so the solver can
  choose another node.
- A drop node that is already occupied is rejected immediately.
