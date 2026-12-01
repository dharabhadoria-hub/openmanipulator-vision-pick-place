# OpenManipulator-X Vision-Guided Pick & Place (ROS 2 Humble)

Scripts for picking and placing objects with a TurtleBot3 + OpenManipulator-X arm,
using an Intel RealSense camera and ArUco markers for localisation.

| File | Purpose |
|---|---|
| `cartesian_pick_place.py` | ROS 2 node: Cartesian pick-and-place state machine using MoveIt `/compute_ik`, `/arm_controller/joint_trajectory` and the `/gripper_controller/gripper_cmd` action |
| `realsense_aruco_localization.py` | Detects ArUco markers (DICT_5X5_250) in the RealSense colour stream and prints their 3D position (m) in the camera frame |
| `tidybot_color_pick_place.py` | HSV colour-blob detection + pick-and-place loop; the arm class is a **stub** that only prints moves |

## Run
```bash
# with the robot/MoveIt bringup running:
python3 cartesian_pick_place.py
python3 realsense_aruco_localization.py   # press Q to quit
```

## Changes in this cleanup
- **Lift pose fixed**: the lift waypoint used a different (x, y) from the pick point, so the arm dragged the
  grasped object sideways; it now lifts straight up.
- Waiting for the arm controller now times out after 15 s instead of hanging forever.
- RealSense depth is now **aligned to the colour stream** (`rs.align`), so the depth/3D values at a marker's
  pixel centre are correct; pixels with no depth are skipped.
