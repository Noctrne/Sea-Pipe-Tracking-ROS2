# pipetrackingros2_ws — deteksi pipa & offset lateral

Workspace ROS 2 Humble (Python) untuk sprint simulasi pelacakan pipa bawah air
(14–18 Desember 2026). Workspace ini berisi package `pipe_tracker` untuk
mendeteksi pipa oranye/kuning dari kamera bawah ROV dan menghitung offset
lateralnya.

## Struktur

Package `pipe_tracker` berada di `src/pipe_tracker/`.

| File | Fungsi |
|---|---|
| `src/pipe_tracker/pipe_tracker/pipe_detector.py` | Node HSV: subscribe kamera bawah, segmentasi warna pipa oranye/kuning, morphology, centroid `cx` + lebar `w`, publish `pipe_offset` & `pipe_visible` + overlay debug. |
| `src/pipe_tracker/pipe_tracker/save_image.py` | Helper: simpan satu frame dari topik `sensor_msgs/Image` ke PNG lalu keluar. |
| `src/pipe_tracker/launch/pipe_detect.launch.py` | Jalankan `ros_gz_bridge` (kamera bawah Gazebo → ROS 2) + `pipe_detector`. |
| `src/pipe_tracker/config/pipe.yaml` | Parameter default HSV dan ambang area/lebar. |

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

## Prasyarat

- ROS 2 Humble dengan `ros_gz_bridge`, `rclpy`, `sensor_msgs`, `std_msgs`.
- Python: `opencv-python-headless`, `numpy`.
- Gazebo Harmonic dan world bawah air `pipa_underwater.world` dari repo
  `ROV-Simulation` (launcher: `scripts/start_pipe_sim.sh`).

## Build & jalankan

```bash
cd ~/ros2_projects/pipetrackingros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Terminal 1 — jalankan world Gazebo (lihat ~/ROV-Simulation/scripts/start_pipe_sim.sh)
~/ROV-Simulation/scripts/start_pipe_sim.sh

# Terminal 2 — bridge kamera bawah + detektor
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
