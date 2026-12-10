# STR — Practical Assignment No. 2 (2026/2027)

Ground/drivable-area detection from 3D LiDAR point clouds (Velodyne VLP-16), in C11 with POSIX threads/semaphores and ROS 2. Covers all three parts of the assignment (`docs/str27_tp02-1.pdf`):

| Part | Task | What | Entry point |
|---|---|---|---|
| I | 1–4 | Reading + statistics, pre-processing + classification, drivable area + path, timing (< 95 ms) | `src/main.c` → `make run` |
| II | 5 | Same 3 modules in 3 threads, POSIX semaphores (producer-consumer), 10 Hz | `src/main_threads.c` → `make run_threads` |
| III | 6 | ROS 2 node: thread 1 converts `/velodyne_points` (PointCloud2) to the C struct, thread 3 publishes the drivable area on `output_results` (RViz2) | `ros2/str_lidar/` |

Academic offline-processing project, not a real vehicle controller.

## Layout

```text
src/        reader.c, obstacles.c, path.c (modules), main.c (Part I), main_threads.c (Part II)
include/    point_cloud.h (C interfaces, extern "C" for C++)
ros2/       str_lidar ROS 2 package (Part III), reuses src/ and include/
data/       the three original TXT point clouds
scripts/    Python visualisation
tests/      synthetic C tests, result verification, benchmark
docs/       assignment PDF, ROS 2 bag (.txz), ROS support slides
build/      generated executables (git-ignored)
results/    generated TXT/CSV/plots (git-ignored)
```

## Parts I and II — build and run (Ubuntu)

```bash
sudo apt update
sudo apt install build-essential python3 python3-numpy python3-matplotlib
make              # Part I executable
make run          # Part I: process the 3 clouds, print times, write results/
make verify       # synthetic tests + check results on the 3 clouds
make benchmark    # Task 4: 30 runs per cloud (REPETITIONS=100 for more)
make plots        # 12 plots in results/ (no windows)
make run_threads  # Part II: 3-thread pipeline, 30 frames at 10 Hz
make clean        # removes build/ and results/ only
```

Always run from the repository root. Interactive views: `python3 scripts/visualize_path.py`, `python3 scripts/visualize_filters.py`.

## Part III — ROS 2 (Ubuntu 24.04, ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-colcon-common-extensions
tar -xJf docs/STR1920-TP2_ROSbag_Lidar_ros2.txz -C ~/      # -> ~/2017-10-31-22-06-52_ros2/
cd ros2 && colcon build && source install/setup.bash
```

Run (three terminals, each with both `setup.bash` files sourced):

```bash
ros2 run str_lidar lidar_node
ros2 bag play ~/2017-10-31-22-06-52_ros2
rviz2   # Fixed Frame = input frame_id; add PointCloud2 /velodyne_points (Best Effort) and /output_results
```

Record for offline visualisation: `ros2 bag record /output_results /velodyne_points -o results_part3`.

Node design (`ros2/str_lidar/src/lidar_node.cpp`):

- **Thread 1** = subscription callback on `/velodyne_points` (`SensorDataQoS`). Converts PointCloud2 → `t_point_cloud` with field iterators (x, y, z; non-finite points skipped), prints statistics, conversion time and time since the previous activation. Hands off with `sem_trywait`: if the pipeline is busy the frame is dropped and counted (the ROS executor is never blocked).
- **Threads 2 and 3** = pthreads with the same semaphores as Part II. Thread 3 publishes the drivable area on `output_results` (PointCloud2, xyz float32, reliable QoS, input header copied so `frame_id` matches).
- Latency per frame = `CLOCK_MONOTONIC` from thread 1 start to publish, checked against 95 ms. Ctrl-C prints a summary (frames within deadline, worst case, received/dropped).

## Module interfaces (`include/point_cloud.h`)

- **Module 1:** `read_file()` returns an allocated `t_point_cloud *`; `compute_statistics()` prints number of points, min, max, mean and population standard deviation per axis.
- **Module 2:** `preprocess()` modifies the arrays *in place* (order and number of points). It removes two recurrent self-reflection clusters with XYZ boxes (before the negative-X filter), points behind the car (x < 0), invalid coordinates, points outside the ROI and isolated elevated returns. `preprocess_with_boxes()` allows other box calibrations. `classify_points()` returns an allocated `t_class` array aligned with the filtered cloud.
- **Module 3:** `extract_drivable_area()` returns a new `t_point_cloud *` with only reachable ground points (20 cm strips). `choose_path()` evaluates 13 straight corridors and returns a `t_path` by value; `valid=0` means no candidate path.
- Free clouds with `free_cloud()` and the class array with `free()`. The extracted area has its own arrays and may be empty. `NULL` means allocation error/invalid argument.
- Threads: a consumer only modifies a cloud after receiving ownership; the class array must never be used with a reordered cloud or one from another frame.

## Task 4 — execution time measurement

`make run` prints T1 (reading + statistics), T2 (pre-processing + classification), T3 (area + path) and T1+T2+T3, measured with `clock_gettime(CLOCK_MONOTONIC)`. Includes file I/O and module `printf`s, excludes TXT/CSV export and plotting. Criterion: total strictly < 95 ms. Each run writes `results/times.csv`; deadline misses are reported without stopping the export.

`make benchmark` runs 30 repetitions per cloud, redirects module output to a log, prints min/mean/max and misses, writes `results/benchmark.csv` and `results/times_summary.csv`, and fails if any sample is >= 95 ms. Times depend on machine, load, cache and `printf` destination; they are measurements, not a WCET proof. Do not run `benchmark` and `run` at the same time (shared output files).

## Generated results

- `results/classificationN.txt`: X Y Z class (0 ground, 1 obstacle, 2 unknown).
- `results/drivable_areaN.txt`: X Y Z of reachable ground points only.
- `results/pathN.txt`: valid angle_deg distance_m x_final y_final (positive angle points to +Y; distance from the assumed vehicle centre).
- `results/analysis_cloudN.png`, `classification_cloudN.png`, `filters_cloudN.png`, `path_resultN.png`: plots for the report.

## Validation notes

The two clusters were identified empirically in the three files and are removed before the negative-X filter; the physical identification of the car parts was not given in the assignment. Thresholds and sensor position are working assumptions, not certified calibration.

## Submission

PDF report with course, title and assignment number, student names, class ("turma") and group on the first page. Submit on Nónio a ZIP with the report and all relevant files, named `tXgYr2-str27.zip` (X = turma, Y = group).
