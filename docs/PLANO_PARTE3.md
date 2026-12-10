# Part III plan — Task 6 (ROS 2, Ubuntu)

Goal (PDF, Task 6): thread 1 converts the LiDAR sensor message into a point cloud (`t_point_cloud`); thread 3 publishes the drivable-area cloud on topic `output_results`; view offline in RViz2. Language: C/C++.

Reuse Part I/II as is: `src/leitura.c`, `src/obstaculos.c`, `src/caminho.c`, `include/point_cloud.h` (already `extern "C"`), pipeline pattern from `src/main_threads.c`. Keep POSIX semaphores/pthreads (course grades POSIX sync).

## Step 0 — facts (checked)

- **Distro: ROS 2 Jazzy → Ubuntu 24.04 (Noble).** Verify: `lsb_release -a`.
- **Input = provided bag** `docs/STR1920-TP2_ROSbag_Lidar_ros2.txz` (tracked in repo, 74 MB, under GitHub 100 MB limit): one bag `2017-10-31-22-06-52_ros2/`, sqlite3 `.db3`, topic `/velodyne_points`, type `sensor_msgs/msg/PointCloud2`, 452 msgs / 45.5 s (~10 Hz). Converted from ROS 1 (`ros_distro: rosbags`) → stamps are from 2017.
- `Supp_material1_ROS.pdf` is ROS 1 Kinetic (catkin/roscpp). Concepts only; use colcon/rclcpp on Jazzy.
- Parts I+II: `main` and `origin/parte2-threads` have identical trees (only `main` has the rename commit). Work directly on `main`.

## Step 1 — Ubuntu setup

```bash
git clone https://github.com/diogvasc/STR-Assignment2.git ~/STR-Assignment2   # native ext4, NOT the NTFS partition (CRLF/perm issues)
cd ~/STR-Assignment2
tar -xJf docs/STR1920-TP2_ROSbag_Lidar_ros2.txz -C ~/    # bag -> ~/2017-10-31-22-06-52_ros2/
sudo apt update && sudo apt install -y build-essential git python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash && printenv ROS_DISTRO   # must print: jazzy (ROS already installed)
```
Everything lives on `main` (final project).

**Milestone 1:** `ros2 run demo_nodes_cpp talker` / `listener` work; `rviz2` opens.

## Step 2 — see raw data

```bash
ros2 bag info ~/2017-10-31-22-06-52_ros2
ros2 bag play ~/2017-10-31-22-06-52_ros2 --loop
rviz2   # Fixed Frame = input frame_id (read from the bag: `ros2 topic echo /velodyne_points --once --field header`); add PointCloud2 display
```
**Milestone 2:** raw cloud visible. If blank: wrong Fixed Frame or QoS (set the *input* display reliability to match the bag/`SensorDataQoS`).

## Step 3 — package skeleton

`ros2/str_lidar/` (single `ament_cmake` C++ package, one node):

- `CMakeLists.txt`: `project(str_lidar C CXX)`, C standard 11, `find_package(rclcpp sensor_msgs)` (header `<sensor_msgs/point_cloud2_iterator.hpp>`), compile `../../src/leitura.c ../../src/obstaculos.c ../../src/caminho.c` by relative path (don't copy), `target_include_directories(... ../../include)`, link `m` and `pthread`.
- Also: `add_executable(lidar_node ...)`, `ament_target_dependencies(lidar_node rclcpp sensor_msgs)`, `install(TARGETS lidar_node DESTINATION lib/${PROJECT_NAME})`, `ament_package()`. Without the install rule `ros2 run str_lidar lidar_node` says "No executable found".
- `package.xml`: deps `rclcpp`, `sensor_msgs`.
- `src/lidar_node.cpp`: port of `main_threads.c`.

## Step 4 — node design

- **T1 = subscription callback.** Subscribe with `rclcpp::SensorDataQoS()`. Convert with `sensor_msgs::PointCloud2ConstIterator<float>` over `"x","y","z"` → cast to double. **Never memcpy**: clouds carry intensity/ring, layout not packed xyz. **Skip non-finite points** (`std::isfinite`), else stats print NaN and the Step 5 comparison is useless. Allocate struct + x/y/z arrays with `malloc` exactly like `ler_ficheiro`, so `libertar_memoria`/`free` work unchanged in T3. Then `calcular_estatisticas()`, and print time since previous T1 activation (still required by PDF).
- **Don't block executor.** Callback uses `sem_trywait(&vazio12)`; if pipeline busy → drop frame, count drops (report).
- **T2 / T3:** same as `main_threads.c` (`preprocessar`+`classificar_pontos`; `extrair_area_transitavel`+`escolher_caminho`), as pthreads with semaphores.
- **QoS:** `SensorDataQoS` on the subscription only. Publish `output_results` with default reliable QoS (depth 10): matches RViz default and `ros2 bag record`.
- **T3 publishes** `extrair_area_transitavel` result on `output_results`: `sensor_msgs::PointCloud2Modifier::setPointCloud2FieldsByString(1,"xyz")`; **copy input header** (`frame_id` + stamp). Publisher is thread-safe from a non-executor thread.
- **Timing:** `CLOCK_MONOTONIC` from callback start. Do not use header stamp vs now (bag stamps are old). Check total < 95 ms.
- **Shutdown:** on `rclcpp::shutdown`, push NULL sentinel through `slot12` so T2/T3 exit; join them.

Build/run:
```bash
cd ~/STR-Assignment2/ros2 && colcon build --packages-select str_lidar && source install/setup.bash
ros2 run str_lidar lidar_node
```

## Step 5 — frame-mismatch check (do FIRST in node v0)

Self-reflection boxes + ROI were calibrated on the txt files. Bag frame may differ.
**Milestone 3 (node v0):** subscribe → convert → print stats only. Compare vs `point_cloud1.txt` stats (`make run`). If ranges differ, recalibrate boxes via `preprocessar_com_caixas()` before wiring the full pipeline.

**Milestone 4 (node v1):** full pipeline publishes `output_results`; RViz shows input + output overlaid (different colours).

## Step 6 — deliverables

- **Milestone 5:** `ros2 bag record /output_results` (+ `/velodyne_points` for overlay) (offline-visualisation requirement). Jazzy records **mcap** by default: check the output extension; add `*.mcap` to `.gitignore` or record with `-s sqlite3`.
- Collect for report: RViz screenshots, T1/T2/T3 timings, 95 ms pass rate, dropped-frame count, T1 inter-activation times.
- Report PDF (first page: course, title, assignment no., names, turma, group). ZIP name `tXgYr2-str27.zip`, submit on Nónio.
- Keep `ros2/` in repo. Provided bag is tracked; `ros2/build|install|log` are ignored.

## Gotchas

| Symptom | Cause |
|---|---|
| RViz blank, "no tf" | Fixed Frame ≠ input `frame_id` |
| RViz shows nothing though topic has data | QoS reliability mismatch |
| `.c` files don't build | `project()` missing `C` language |
| Garbled coords | memcpy instead of field iterator |
| Output empty | box filter/ROI mismatched to bag frame (Step 5) |
| Node hangs on Ctrl-C | NULL sentinel not pushed through `slot12` |
