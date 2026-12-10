# Handoff — Part III (Task 6), for the Ubuntu test session

Read this first, then `docs/PLANO_PARTE3.md` (full plan) and `docs/str27_tp02-1.pdf` (assignment).

## Context

- Repo: https://github.com/diogvasc/STR-Assignment2, everything on `main` (final project; no feature branches).
- Part I (Tasks 1–4): `src/leitura.c`, `src/obstaculos.c`, `src/caminho.c`, `src/main.c`, `include/point_cloud.h`. `make run|verify|benchmark|plots`.
- Part II (Task 5): `src/main_threads.c` — 3 pthreads, POSIX semaphores, producer/consumer, 10 Hz. `make run_threads`.
- Part III (Task 6): **new, written on Windows, never compiled** → `ros2/str_lidar/` (this session's job: build, run, fix).
- Target: Ubuntu 24.04 + ROS 2 **Jazzy** (already installed by user).
- Input: `docs/STR1920-TP2_ROSbag_Lidar_ros2.txz` → bag `2017-10-31-22-06-52_ros2/`, sqlite3, topic `/velodyne_points` (`sensor_msgs/msg/PointCloud2`), 452 msgs / 45.5 s. Converted from ROS 1; stamps from 2017. The txt files in `data/` were most likely exported from this dataset (VLP-16).

## What was done (Windows session)

- `ros2/str_lidar/` — one `ament_cmake` package, one executable `lidar_node`:
  - `CMakeLists.txt`: `project(str_lidar C CXX)`, compiles the Part I `.c` files by relative path (`../../src`), includes `../../include`, links `m` + Threads, `install(TARGETS …)`.
  - `src/lidar_node.cpp`: port of `main_threads.c`.
    - **T1 = subscription callback** on `/velodyne_points` (`SensorDataQoS`). Converts PointCloud2 → `t_point_cloud` with `PointCloud2ConstIterator<float>` (x,y,z; skips non-finite; malloc like `ler_ficheiro`). Prints stats, conversion time, time since previous activation. Hands off with `sem_trywait(&vazio12)`; if the pipeline is busy the frame is **dropped and counted** (never blocks the executor).
    - **T2 / T3 = pthreads**, same semaphores as Part II. `sem_wait` retried on EINTR.
    - **T3 publishes** the drivable area on `output_results` (PointCloud2, fields xyz float32, reliable QoS depth 10, **header copied from input** → same `frame_id`).
    - Latency = `CLOCK_MONOTONIC` from T1 start to after publish in T3; prints OK/FALHOU vs 95 ms, summary on Ctrl-C (frames within deadline, worst case, received/dropped).
    - Ctrl-C: `spin` returns → NULL sentinel through `slot12` → T2/T3 exit → join.
- `.gitignore`: `ros2/build/ install/ log/`, `*.db3` (the bag stays only as `.txz`).
- Part I C files pass `gcc -std=c11 -Wall -Wextra -fsyntax-only` on Windows. **The C++ node was never compiled** (no ROS on Windows).

## What to do next (Ubuntu)

```bash
git clone https://github.com/diogvasc/STR-Assignment2.git ~/STR-Assignment2
cd ~/STR-Assignment2
tar -xJf docs/STR1920-TP2_ROSbag_Lidar_ros2.txz -C ~/
source /opt/ros/jazzy/setup.bash && printenv ROS_DISTRO      # jazzy
sudo apt install -y build-essential python3-colcon-common-extensions python3-numpy python3-matplotlib
```

1. **Parts I/II still work on Linux**: `make verify`, `make benchmark`, `make run_threads`. Fix anything that breaks.
2. **Build Part III**: `cd ros2 && colcon build && source install/setup.bash`. Fix compile errors.
3. **Raw data**: `ros2 bag info ~/2017-10-31-22-06-52_ros2`; `ros2 topic echo /velodyne_points --once --field header` while playing → note `frame_id` (probably `velodyne`), `width/height` (expect height=1).
4. **Run** (3 terminals, each `source /opt/ros/jazzy/setup.bash` + `source ~/STR-Assignment2/ros2/install/setup.bash`):
   ```bash
   ros2 run str_lidar lidar_node
   ros2 bag play ~/2017-10-31-22-06-52_ros2
   rviz2      # Fixed Frame = input frame_id; add PointCloud2 /velodyne_points (Reliability: Best Effort) + /output_results (other colour)
   ```
5. **Frame-mismatch check (important)**: compare the T1 stats of bag frames with `make run` stats for `data/point_cloud1.txt`. Part I filters are hand-calibrated to the txt frame: self-reflection boxes in `preprocessar()` (`src/obstaculos.c`), ROI `X_MAX=30 / Y_MAX=10`, ground band search `z ∈ [-1.2, -0.55]` in `classificar_pontos()`. If the bag uses a different frame/height, output will be empty or wrong → recalibrate there (it affects Part I too; re-run `make verify`).
6. **Check**: `/output_results` shows only road points in RViz; `ros2 topic hz /output_results` ≈ 10 Hz; drop count ~0; deadline summary.
7. **Record for offline viz** (assignment requirement): `ros2 bag record /output_results /velodyne_points -o results_parte3`. Jazzy default storage is **mcap** → add `*.mcap` to `.gitignore` if not committing it, or `-s sqlite3`.
8. **Collect for report**: RViz screenshots (input + output overlay), timing logs (T1 inter-activation, T1/T2/T3, total vs 95 ms, worst, drops).
9. Update README only if commands changed during testing (it already documents Parts I–III), commit to `main`, push.

## Known risks / open points

- Code never compiled: expect small fixes (Jazzy API: `ament_target_dependencies` is fine in Jazzy; iterator header `sensor_msgs/point_cloud2_iterator.hpp`).
- Interpretation: "convert LIDAR sensor message to point cloud" implemented as PointCloud2 → our struct `t_point_cloud`. If the professor meant a ROS `sensor_msgs/PointCloud` (legacy) conversion, adjust.
- `iterator` assumes unorganized cloud (height=1, no row padding). If height>1 with `row_step != width*point_step`, conversion must loop rows.
- Module `printf`s (stats, preprocessing, path table) are noisy at 10 Hz and add latency; acceptable, but if deadlines fail, consider measuring with output redirected (`> log.txt`).
- Not done (not required): publishing the chosen path (`t_caminho`) as a marker; launch file; RViz config file.

## Audit — Parts I/II (Windows review, 2026-12-10)

Verified on Windows (MinGW gcc 6.3): Part I `.c` files compile clean with `-Wall -Wextra -std=c11`; `tests/teste_algoritmos.c` passes. `make verify` / `benchmark` / `run_threads` not run (need Linux: `clock_gettime`, `clock_nanosleep`, POSIX semaphores) → run them in step 1.

No correctness bugs found. Logic checked: `remover()` swap-with-last loop, outlier grid bounds (x∈[0,30), |y|≤10 → indices in range), `classificar_pontos` interpolation (esquerda/direita always set when `primeira != -1`), `extrair_area_transitavel` with 0 points (arrays NULL, `libertar_memoria` safe), Part II sentinel/shutdown and frame ownership.

Findings to act on:
1. **README**: rewritten in English as the final project (Parts I–III) — done. All code comments translated to English; identifiers and program output stay in Portuguese.
2. **`docs/validacao.md` missing**: old README linked it (link removed) but it's not in git. Ask the teammate who wrote Part I to commit it (it likely holds the cluster/threshold justification).
3. **Task 2(b) justification for the report**: the two self-reflection boxes in `preprocessar()` are at **x < 0** (−0.86…−0.15), although the PDF says "car forepart". Code tests the boxes before the x<0 filter so the counts are reported. The report must explain why the clusters sit at x<0 in the sensor frame (probably in the missing `validacao.md`). Same check applies to the bag frame (step 5).
4. Part II nits (left as is; mention or fix if time): `main_threads.c` ignores `sem_init`/`pthread_create` return values; `sem_wait` not retried on EINTR (harmless, no signal handlers there; Part III node does retry). `run_threads` added to `.PHONY` (done).
5. Part I nit: `classificar_pontos()` returns NULL for both "empty cloud" and OOM; `main.c` exits on either. Fine for the given data; Part III node treats it as "drop frame".
