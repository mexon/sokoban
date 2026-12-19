# Assignment 3 – Vision-Based Sokoban: German (Ostfalia) part

**Author:** Durio Ngnimpea (Ostfalia University) · **Group 4**
**Scope:** Petoi robot and the shared vision / mapping system.
**Not part of this work:** Pocketbot firmware, line following and the Sokoban
solver (Taiwan team: Yorick; `playground_*.py`, `hackathon/pocketbot/`).

## 1. Task and role of the Petoi

The Pocketbots push cylinders along the printed rail grid (10 cm spacing).
In Sokoban a cylinder on the edge or in a corner is often stuck forever. The
solver finds these cases ("rescues"). The Petoi solves them: it walks to the
stuck cylinder, grips it, carries it and places it on a rail node from which the
puzzle is solvable again. Unlike the Pocketbots, the Petoi does not follow the
grid – it moves freely and plans its own path around the robots and cylinders.

## 2. System overview

```
Camera ─► ArUco detection ─► homography (image → cm) ─► tracker (ID, x, y, θ)
                                                             │
Solver ──UDP {"rescue": from, to}──► state machine ─► A* planner ─► controller ─► Petoi
                                          ▲                                    │
                                          └────────── camera feedback ◄────────┘
```

Code: `sokoban_petoi/` – `core/` (detection, mapping, planner, controller, task,
visualization, interface, logger), `robot/petoi.py` (serial), `sim/simulator.py`,
`petoi_rescue.py` (rail grid, rescue command, server, evaluation), `tools/`.

## 3. Detection and mapping

- **Markers:** ArUco `DICT_4X4_50`. Petoi ID 1 (5.6 cm), Pocketbots ID 10/11
  (2.6 cm, the robot is only 4.6 × 3.9 cm), cylinders ID 20–29 (3 cm on the lid),
  field corners ID 40–43 (5 cm). The top edge of the Petoi marker points forward.
- **Camera calibration** with a checkerboard removes lens distortion.
- **Homography:** the four corner markers have known positions (6 cm outside the
  outer junctions). `cv2.findHomography` maps image pixels to centimetres on the
  floor. It is locked after the first good frame, because the Petoi covers corner
  markers while walking.
- **Pose:** position = marker centre, heading = direction to the top edge.
  Optional parallax correction for marker height (`CAMERA_HEIGHT_CM`).
- **Rail coordinates:** the same coordinate system as the solver; a rail node is
  converted to centimetres with `playground_scale.world`.

## 4. Path planning

- **Occupancy grid** (0.75 cm cells). Pocketbots, cylinders and the field border
  are inflated by the Petoi radius + safety margin (configuration space). While
  carrying, a larger radius is used.
- **Pre-grip pose:** 16 candidate positions on a circle (19.5 cm) around the
  cylinder. Free candidates are planned with **A\*** (8-connected) and smoothed
  (line of sight); the shortest path wins. Directions where the Pocketbot would
  stand in the straight approach corridor are rejected.
- **Approach:** the last part is a straight, slow approach until the gripper
  point (14.5 cm in front of the marker) is at the cylinder.
- The same is done for the drop node (the empty node is inserted as a virtual
  target object).

## 5. Robot control

- The Petoi only has gait commands (walk, turn, stop – OpenCat over serial).
  The controller therefore uses discrete commands: turn on the spot if the angle
  error is > 20°, walk forward when it is < 8° (hysteresis against oscillation).
- **State machine:** WAIT_DETECT → PLAN_PICK → NAV_PICK → ALIGN → APPROACH → GRIP
  → VERIFY_GRIP → PLAN_PLACE → NAV_PLACE → ALIGN → APPROACH → RELEASE → BACK_OFF
  → CHECK → SUCCESS / FAILED, then RETURN_HOME (parking spot).
- **Grip check:** after gripping the Petoi walks back a little. If the cylinder
  marker moves with it, the grip worked; otherwise it retries (max. 3).
- **Replanning:** every 0.5 s – if the Petoi is more than 12 cm away from the path
  or the path is blocked by a moved object.
- **Safety:** stop if the Pocketbot is in the driving corridor; last known
  position is used when its marker is hidden; replan after 4 s; fail fast after
  3 blocked approaches; reject a drop node that is already occupied.
- **Task status:** SUCCESS if the cylinder is within 1.65 cm of the drop node.

## 6. Interface with the Taiwan team

| Item | Agreement |
|---|---|
| Rail coordinates | as in `playground_bfs.py` (half spacing, (0,0) top left) |
| Command to Petoi | UDP port 5007: `{"cmd":"rescue","from":[x,y],"to":[x,y]}` |
| Reply | `{"status":"SUCCESS"/"FAILED","reason":...,"placement_error_cm":...}` |
| Positions of all objects | UDP port 5005, JSON, 10 Hz, centimetres |
| Markers | see section 3 |
| Turn taking | Pocketbots wait during a rescue; the Petoi parks at HOME afterwards |

## 7. Evaluation

### 7.1 Simulation (random start positions)
`python petoi_rescue.py --sim --eval 12 --headless` – random Petoi start pose
outside the grid, random stuck cylinder on the edge, random interior drop node,
one more cylinder and one Pocketbot on random nodes, 10 % simulated grip failures,
camera noise. Result file: `docs/evaluation/rescue_evaluation.csv`.

| Metric | Value |
|---|---|
| Success rate | **12 / 12 (100 %)** |
| Task status agrees with ground truth | 12 / 12 |
| Mean duration (pick → place) | 33.0 s |
| Placement error | mean 0.56 cm, max 0.80 cm (tolerance 1.65 cm) |
| Collisions caused by the Petoi | 0 |
| Simulated grip failures detected and retried | 1 |
| Detection rate Petoi / Pocketbot / cylinder | 100 % / 99.8 % / 91.3 % (cylinder lower: covered by the gripper while carried) |

| Run | Petoi start (x,y,θ) | From → To | Pocketbot | Result | Time (s) | Error (cm) | Replans | Grip retries |
|---|---|---|---|---|---|---|---|---|
| 1 | 15,47,80 | 0,8 → 4,4 | 6,8 | SUCCESS | 21.3 | 0.43 | 0 | 0 |
| 2 | 97,47,-31 | 6,6 → 4,6 | 6,0 | SUCCESS | 32.5 | 0.52 | 0 | 0 |
| 3 | 59,83,170 | 2,8 → 4,4 | 2,2 | SUCCESS | 34.9 | 0.71 | 0 | 0 |
| 4 | 53,18,71 | 2,8 → 4,2 | 0,0 | SUCCESS | 41.8 | 0.34 | 0 | 1 |
| 5 | 96,53,-34 | 0,0 → 4,2 | 2,4 | SUCCESS | 23.4 | 0.53 | 0 | 0 |
| 6 | 50,86,-50 | 6,0 → 4,4 | 0,0 | SUCCESS | 41.7 | 0.56 | 0 | 0 |
| 7 | 55,18,61 | 6,8 → 2,2 | 2,6 | SUCCESS | 37.1 | 0.77 | 0 | 0 |
| 8 | 96,50,-48 | 2,8 → 4,2 | 6,8 | SUCCESS | 40.1 | 0.06 | 0 | 0 |
| 9 | 65,15,-140 | 0,4 → 4,4 | 6,2 | SUCCESS | 34.1 | 0.8 | 0 | 0 |
| 10 | 18,51,114 | 0,0 → 4,6 | 2,4 | SUCCESS | 39.3 | 0.48 | 0 | 0 |
| 11 | 16,53,-159 | 0,4 → 4,4 | 6,6 | SUCCESS | 25.4 | 0.79 | 0 | 0 |
| 12 | 54,84,-7 | 0,4 → 4,2 | 2,6 | SUCCESS | 24.7 | 0.71 | 0 | 0 |

Screenshot of a run: `docs/evaluation/demo_rescue.png`.

### 7.2 Real hardware
TODO (lab): marker detection rate and accuracy with `tools/test_detection.py
--measure ID --true-x .. --true-y ..`; rescues from different start positions;
videos (`--record`).

### 7.3 Failure cases and replanning
- **Pocketbot next to the cylinder or drop node:** an earlier version failed in
  2 of 12 runs when the Pocketbot stood one junction diagonally away (14 cm): the
  safety corridor was too long for the small field and every approach was
  blocked. After tuning the corridor to the real gripper reach (4.5 cm free
  space remains) both cases succeed without collision. If the Pocketbot stands
  directly in the way, the rescue fails fast (after 3 blocked approaches) and the
  solver must choose another node.
- **Drop node already occupied:** rejected immediately (`target node occupied`).
- **Failed grip** (simulated 10 %): detected by the grip check, retried.
- **Pocketbot marker hidden** under the gripper: last known position is kept.
- **Corner markers covered** by the Petoi: homography is locked.
- Expected on real hardware: slipping legs (larger drift than in simulation),
  lighting / reflections, small 2.6 cm Pocketbot marker at low camera resolution.

## 8. Problems and solutions

| Problem | Solution |
|---|---|
| Petoi forgot the Pocketbot when its marker was hidden | use last known position |
| Petoi and Pocketbot waiting for each other (deadlock) | stop only when walking forward; replan with extra margin |
| Turning oscillated around the target angle | hysteresis (20° / 8°) |
| Safety stop fired although the planner kept distance | corridor check, navigation threshold = planning clearance |
| Approach repeatedly pointed at the Pocketbot | reject such approach directions when planning |
| Grid lines over the cylinder markers broke detection (simulation) | draw lines below objects |
| 2/12 rescues failed: Pocketbot diagonal to the cylinder blocked every approach | corridor = real gripper reach; reject only truly blocked directions → 12/12 |

## 9. Contribution statement

- **Durio Ngnimpea (Ostfalia):** vision and mapping (`core/detection.py`,
  `core/mapping.py`), path planning, Petoi control and state machine, simulator,
  Petoi rescue and solver interface (`petoi_rescue.py`), evaluation, tools, this
  report section.
- **Yorick (NTNU, Taiwan team):** Sokoban BFS solver, rescue selection, playground
  simulation (`playground_*.py`), vision tests.
- **Pocketbot firmware** (`hackathon/pocketbot/`): Taiwan side.
