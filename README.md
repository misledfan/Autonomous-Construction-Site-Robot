# Autonomous Construction-Site Robot (ECTE477)

ROS 2 Humble project for a TurtleBot3 Burger, ECTE477 Programming Autonomous Systems, Autumn 2026, Group 2 (Friday 9:00 to 12:00).

The robot maps a small construction-site arena, waits for a destination, and navigates to it with Nav2. It stops on a red A4 sheet and resumes on a green one. On arrival it verifies the zone with its camera: OpenCV identifies the zone colour and counts the shapes, and a custom CNN counts the light bulbs.

**Team:** Safwaan Syed (8170411), Muhammad Mapkar (8444572), Mohammed Taaha (8328675)

## Demonstration video
[Project_Demo_MissionControl_cropped.mp4](Project_Demo_MissionControl_cropped.mp4) (2 min 48 s)

| Time | Event |
|---|---|
| 0:00 | Saved map and initial pose in RViz2 |
| 0:35 | Material Storage (yellow): MATCH, 2 light bulbs counted by the CNN |
| 1:03 | Mechanical (pink): MATCH, circle=3, square=1, triangle=1 |
| 1:24 | Electrical (blue): MATCH, square=4, pink distractors ignored |
| 1:50 | Red sheet: robot stops |
| 2:13 | Green sheet: robot resumes to the same zone |

## Repository layout
| Path | What |
|---|---|
| `ECTE477_Project_Group2_Fri0900_8170411_8444572_8328675.zip` | Submitted package: the ROS 2 package `ecte477_cr_final` (nodes, launch file, config, map, CNN model, training script, unit tests) and the installer |
| `Project_Demo_MissionControl_cropped.mp4` | Demonstration video |
| `docs/notes/COMMANDS.md` | Terminal-by-terminal run commands |
| `map_like_photo.png` | Saved map with the start pose and the three zone goals |

## Nodes
| Node | Purpose |
|---|---|
| `destination_selector` | Zone menu, Nav2 `/navigate_to_pose` action client, red stop and green resume, calls `/verify_zone` |
| `sheet_detector` | Red/green A4 sheet detection at 4 Hz, latched `/sheet_signal`, `/sheet_detector/enable` service |
| `zone_verifier` | `/verify_zone` service: camera alignment, zone colour, shape counts, CNN object counts, seven-frame vote |
| `mission_gui` | Optional Mission Control GUI that extends the destination selector |

## Quick start (lab PC)
1. Unzip the package and install it (once per PC):
   ```bash
   cd ~ && unzip -o ECTE477_Project_Group2_Fri0900_8170411_8444572_8328675.zip
   bash ~/v8gui_final2/setup_v8gui.sh <ROS_DOMAIN_ID>
   ```
2. On the robot (over SSH), start bringup and the camera:
   ```bash
   export TURTLEBOT3_MODEL=burger
   ros2 launch turtlebot3_bringup robot.launch.py
   ros2 run v4l2_camera v4l2_camera_node --ros-args -p image_size:="[320,240]"
   ```
3. On the lab PC, in every terminal, first run `source ~/v8gui_env.sh`. Then:
   ```bash
   ros2 launch turtlebot3_navigation2 navigation2.launch.py \
       map:=$HOME/v8gui_ws/src/ecte477_cr_final/maps/tb3_project_map.yaml \
       params_file:=$HOME/v8gui_ws/src/ecte477_cr_final/config/nav2_params.yaml
   ros2 launch ecte477_cr_final construction_robot.launch.py
   ros2 run ecte477_cr_final mission_gui        # or: ros2 run ecte477_cr_final destination_selector
   ```
4. Set the initial pose with 2D Pose Estimate in RViz2, then pick a zone.

To start all three custom nodes from the launch file in one command:
```bash
ros2 launch ecte477_cr_final construction_robot.launch.py start_selector:=true
```
