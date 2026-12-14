# pipe_tracker — deteksi pipa & offset lateral (sprint 14–18 Des 2026)

Package ROS 2 Humble (Python) untuk Hari 1–2 sprint simulasi pelacakan pipa.

## Isi

| File | Fungsi |
|---|---|
| `pipe_tracker/pipe_detector.py` | Node HSV: subscribe kamera bawah, segmentasi warna pipa oranye/kuning, morphology, centroid `cx` + lebar `w`, publish `pipe_offset` & `pipe_visible` + overlay debug. |
| `pipe_tracker/save_image.py` | Helper: simpan satu frame dari topik `sensor_msgs/Image` ke PNG lalu keluar. |
| `launch/pipe_detect.launch.py` | Jalankan `ros_gz_bridge` (kamera bawah Gazebo → ROS 2) + `pipe_detector`. |
| `config/pipe.yaml` | Parameter default HSV dan ambang area/lebar. |

## Topik

Input:
- `/pipe_tracker/camera/image` (`sensor_msgs/Image`) — hasil bridge dari
  `/world/pipa_underwater/model/bluerov2_heavy_pipe/link/base_link/sensor/bottom_camera/image`

Output:
- `/pipe/offset` (`std_msgs/Float32`) — `(cx − W/2) / (W/2)`, rentang [-1, 1];
  positif = centroid pipa di kanan tengah gambar.
- `/pipe/visible` (`std_msgs/Bool`) — `true` bila area mask ≥ `min_area_px`
  dan lebar bounding box ≥ `min_width_px`.
- `/pipe/info` (`std_msgs/String`) — JSON berisi `visible`, `offset`, `cx_px`,
  `width_px`, `area_px`, `components`, dimensi gambar, timestamp.
- `/pipe/debug` (`sensor_msgs/Image`, `bgr8`) — gambar kamera + overlay contour,
  bounding box, centroid, garis tengah, teks status/offset.

## Build & jalankan

```bash
cd ~/ros2_projects/pipetrackingros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 1. Jalankan world (contoh di Xvfb untuk screenshot/headless):
#    lihat ~/ROV-Simulation/scripts/start_pipe_sim.sh
# 2. Bridge + detektor:
ros2 launch pipe_tracker pipe_detect.launch.py
ros2 topic echo /pipe/offset
ros2 topic echo /pipe/visible
ros2 topic echo /pipe/info
```

Snapshot bukti (opsional, sekali setelah N frame):

```bash
ros2 launch pipe_tracker pipe_detect.launch.py \
  snapshot_prefix:=/tmp/pipe_day1
```

Akan menulis `/tmp/pipe_day1_raw.png` dan `/tmp/pipe_day1_debug.png`.
