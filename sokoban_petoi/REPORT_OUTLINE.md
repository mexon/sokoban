# Report Outline – Assignment 3 (English)

Use this structure. Evidence files are generated automatically (see "Evidence").

## 1. Introduction
- Task: Petoi approaches a cylinder, grips it, carries it and places it on a target cylinder.
- Shared workspace with the Pocketbot (Taiwan team).
- **Contribution statement:** Ostfalia team: vision system, mapping, path planning,
  Petoi control, evaluation. Taiwan team: Pocketbot implementation.

## 2. System Overview
- Architecture diagram: Camera → Detection → Mapping → Planning → Control → Petoi
  (+ UDP interface to Pocketbot team).
- State machine (WAIT_DETECT … SUCCESS/FAILED).

## 3. Detection and Mapping
- ArUco markers (DICT_4X4_50, 5 cm), marker IDs table.
- Camera calibration (checkerboard), homography from 4 corner markers.
- Pose estimation: position = marker centre, heading = direction to top edge.
- Optional height (parallax) correction.

## 4. Path Planning
- Occupancy grid (2 cm cells), obstacles inflated by robot radius + safety margin.
- A* (8-connected) + line-of-sight smoothing.
- Choice of pre-grip pose: 16 candidates around the cylinder, shortest path wins.
- Larger robot radius while carrying.

## 5. Robot Control
- Discrete gait commands (walk, turn, stop) via OpenCat serial.
- Waypoint follower with hysteresis; align; straight approach.
- Grip verification (back up and check if cylinder moves with the robot).
- Replanning (deviation / blocked path), safety stop for the Pocketbot.
- Success check: distance to target + target marker occluded.

## 6. Pocketbot Integration and Interface
- Agreed interface (marker ID, size, coordinate frame, JSON message, rate).
- Evidence that the Pocketbot is detected and used in planning
  (screenshot: path goes around the Pocketbot, replanning event in log).

## 7. Code Structure
- Table of modules (see README section 4).

## 8. Evaluation
- Marker detection: detection rate, accuracy and jitter
  (`results/detection_test.csv`).
- Simulation: N runs with random start positions (`results/evaluation.csv`):
  success rate, time, replans, grip retries, collisions.
- Real robot: X runs from different start positions (table + videos).
- Failure cases: lighting, occlusion by gripper, motion blur, Petoi slipping,
  failed grip, cylinder falling over, Pocketbot blocking the path.

## 9. Problems and Solutions
- e.g. occluded Pocketbot marker → use last known position;
  mutual blocking with Pocketbot → stop only when walking forward + replan with
  larger margin; oscillation while turning → hysteresis.

## 10. Conclusion

## Evidence
- `python main.py --record` → video in `logs/`
- `logs/*_events.csv` → state transitions, replans, safety stops
- `logs/*_positions.csv` → trajectories (can be plotted)
- `results/trial_XXX_plan.png` → planned route screenshots
