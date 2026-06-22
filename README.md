# Human Following Perception Stack — C++

**ROS2 · OpenCV DNN · IoU Tracking · RViz2**

A three-node monocular-camera perception pipeline in **C++17**. Detects and tracks humans from a webcam, selects a primary target, and publishes structured data to ROS2 topics with live RViz2 visualisation — all on CPU, no GPU required.

> **Part of a two-project perception portfolio** building toward humanoid robotics.
> Project 2 → [Humanoid Pose Estimation (C++ / BlazePose ONNX)](https://github.com/rohanwadkar/humanoid_pose_perception_cpp)

---

## Architecture

```
Webcam (OpenCV VideoCapture)
         │
         ▼
┌─────────────────────────────────────────┐
│          perception_node  (C++)         │
│  • MobileNet-SSD via OpenCV DNN         │
│  • Pinhole depth: f·H / bbox_height_px  │
│  Publishes:                             │
│    /perception/image_raw                │
│    /perception/detections  ← JSON       │
└─────────────────────────────────────────┘
         │
         ▼
┌─────────────────────────────────────────┐
│           tracker_node  (C++)           │
│  • Greedy IoU association (SORT-style)  │
│  • Persistent track IDs across frames   │
│  • EMA velocity (α = 0.4)               │
│  • Target = min(|cx − centre| − age×2)  │
│  Publishes:                             │
│    /tracker/tracks                      │
│    /tracker/target         ← JSON       │
└─────────────────────────────────────────┘
         │
         ▼
┌─────────────────────────────────────────┐
│          publisher_node  (C++)          │
│  • JSON → typed ROS2 messages           │
│  • RViz2 MarkerArray (cubes + HUD text) │
│  Publishes:                             │
│    /output/target_info    ← human-readable string
│    /output/target_pose    ← geometry_msgs/Point
│    /output/target_velocity← geometry_msgs/Vector3
│    /output/all_markers    ← MarkerArray
│    /output/target_marker  ← Marker (red)
│    /output/text_marker    ← Marker (HUD)
└─────────────────────────────────────────┘
         │
         ▼
       RViz2
```

---

## Published Topics

| Topic | Type | Description |
|---|---|---|
| `/perception/image_raw` | `sensor_msgs/Image` | Annotated webcam frame |
| `/perception/detections` | `std_msgs/String` | JSON array of raw detections |
| `/tracker/tracks` | `std_msgs/String` | JSON array of all active tracks |
| `/tracker/target` | `std_msgs/String` | JSON of selected target |
| `/output/target_info` | `std_msgs/String` | `Target ID: 1 \| Position: Left \| Distance: ~2.3m \| Velocity: Moving Right` |
| `/output/target_pose` | `geometry_msgs/Point` | 3D position in camera frame |
| `/output/target_velocity` | `geometry_msgs/Vector3` | Velocity vector (m/s approx) |
| `/output/all_markers` | `visualization_msgs/MarkerArray` | Green/cyan cubes for all tracks |
| `/output/target_marker` | `visualization_msgs/Marker` | Red cube for selected target |
| `/output/text_marker` | `visualization_msgs/Marker` | Floating HUD label over target |

---

## Prerequisites

**ROS2 Humble (Ubuntu 22.04) or Jazzy (Ubuntu 24.04)**

```bash
sudo apt install \
  ros-$ROS_DISTRO-desktop \
  ros-$ROS_DISTRO-cv-bridge \
  ros-$ROS_DISTRO-image-transport \
  python3-colcon-common-extensions \
  libopencv-dev
```

### Download MobileNet-SSD model files

The detector uses MobileNet-SSD (Caffe) via OpenCV DNN. Without the model files the node runs in **MOCK mode** — a synthetic detection is published so the full pipeline still runs end-to-end for demo purposes.

```bash
# Place both files alongside the node or set full paths in config/params.yaml
wget https://raw.githubusercontent.com/chuanqi305/MobileNet-SSD/master/deploy.prototxt \
     -O MobileNetSSD_deploy.prototxt

# caffemodel (~23 MB) — search "MobileNetSSD_deploy.caffemodel" on GitHub or:
# https://github.com/chuanqi305/MobileNet-SSD
```

---

## Build

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# place or clone the package here
cd ~/ros2_ws
colcon build --packages-select human_following_perception --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## Run

```bash
# Terminal 1 — launch all 3 nodes
ros2 launch human_following_perception human_following.launch.py

# Terminal 2 — RViz2
rviz2 -d src/human_following_perception/rviz/human_following.rviz

# Terminal 3 — live target output
ros2 topic echo /output/target_info

# External camera
ros2 launch human_following_perception human_following.launch.py camera_index:=1
```

---

## Configuration

Edit `config/params.yaml` — no recompilation needed:

| Parameter | Default | Effect |
|---|---|---|
| `camera_index` | `0` | Change for external webcam |
| `confidence` | `0.45` | Lower → more detections, more false positives |
| `iou_threshold` | `0.25` | Lower → more aggressive re-ID |
| `max_miss` | `10` | Frames before a lost track is deleted |

---

## Key Design Decisions

**Why OpenCV DNN instead of ultralytics C++?**
Ultralytics has no official C++ API. OpenCV DNN is the standard approach for CPU inference in C++ robotics code — it supports ONNX, Caffe, and Darknet models and is already a dependency in most ROS2 perception stacks.

**Why hand-rolled JSON over `nlohmann/json`?**
Keeps the package fully self-contained — `git clone && colcon build` with no extra steps. The schema is fixed and small enough that a 60-line parser is reliable and readable.

**Why `std_msgs/String` over custom `.msg` files?**
Custom messages require a separate package and extra build steps. JSON over `std_msgs/String` keeps this a single colcon unit while remaining inspectable via `ros2 topic echo`.

**Why EMA for velocity?**
Raw frame-to-frame bbox displacement is noisy (±5–10 px per frame). Exponential Moving Average (α = 0.4) smooths this into a stable velocity signal with a single tunable parameter.

---

## File Structure

```
human_following_perception/
├── include/human_following_perception/
│   └── perception_types.hpp      # shared structs, constants, JSON helpers
├── src/
│   ├── perception_node.cpp        # webcam capture + DNN detection
│   ├── tracker_node.cpp           # IoU tracking + EMA velocity + target selection
│   └── publisher_node.cpp         # ROS2 msgs + RViz MarkerArray
├── launch/
│   └── human_following.launch.py
├── config/
│   └── params.yaml
├── rviz/
│   └── human_following.rviz
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## Hardware

Built and tested on Intel i5 8th Gen, 12 GB RAM, no dedicated GPU, Ubuntu 22.04 + ROS2 Humble.
Runs at ~15 FPS with MobileNet-SSD on CPU.

---

## License

MIT
