# CLAUDE.md

## What this is

CAD2SLAM (Bayón-Gutiérrez et al., IEEE RA-L 2025, DOI 10.1109/LRA.2024.3522838): projects 2D poses
between an architectural CAD blueprint and a robot's SLAM occupancy map, in both directions, without
warping the SLAM map. A regular grid of SE(2) "keyframe" variables is laid over the CAD map; manually
picked CAD<->SLAM point correspondences ("anchors") pull the grid onto the SLAM map; a factor graph
(keyframe-keyframe + keyframe-anchor factors) is optimised with the srrg2 solver; projection of a pose
interpolates the k nearest optimised keyframes.

Catkin (ROS 1 Noetic era) C++17 package built on the Sapienza SRRG libraries
(srrg_cmake_modules, srrg2_core, srrg2_solver, srrg2_navigation_2d). No ROS runtime is needed.

## Build

Catkin workspace with the srrg2 packages next to this one (see `Dockerfile` for the pinned commits,
public GitLab mirrors under gitlab.com/srrg-software):

```
catkin build srrg_cmake_modules srrg2_core srrg2_solver srrg2_navigation_2d cad2slam
```

System deps: Eigen3, SuiteSparse/CHOLMOD, OpenCV 4, yaml-cpp, Boost filesystem, QGLViewer-qt5, GLUT.

## Run

All apps in `src/apps/` hard-code `root_directory = /home/martin/workspace/src/cad2slam/config/` and
take a config file name (e.g. `demo.conf`) as argument; relative paths inside the configs (`data/...`)
assume the working directory is that config folder.

- `launch_correspondence_finder <conf>`: interactive OpenCV GUI to click anchors (writes `data/correspondences/*.data`)
- `launch_projector <conf>`: interactive GUI, click a pose in one map, see it in the other
- `launch_experiment_1 <conf>`: paper Experiment 1 (path on CAD map -> projected path -> simulated LiDAR -> P2P error)
- `launch_experiment_3 <conf>`: currently only prints the number of graph variables (rest commented out)
- `launch_experiment_runner`, `launch_experiment_1_preparation`, `planner_tests`: dev tools (GUI)

## Architecture (src/cad2slam)

- `config_master/` – shared filenames + resize dims; `map_manager/` – loads ROS-style map yaml/png, pixel<->metric
- `graph_builder/` – grid of `KeyframeSE2` over the CAD free space (`cell_size` px), k2k factors, anchors -> augmented graph
- `graph_optimizer/` – GN/LM via srrg2 `Solver` (CHOLMOD), `max_iterations` outer loops
- `projector/` – `cad2slam()` / `slam2cad()` pose projection (k nearest keyframes)
- `variables_and_factors/` – `KeyframeSE2`, `FactorKeyframe2Keyframe`, `FactorKeyframe2Anchor`
- `utils/experiments_runner` – path planning (srrg2_navigation_2d planner), LiDAR simulator, P2P metric, gnuplot output
- `config/*.conf` – srrg2 configurable files per environment (demo, demo_2, demo_3, diag, eiii-0, eiii-3, mic);
  `config/data/` – CAD + SLAM maps, anchors, initial/augmented/optimized graphs, Experiment-1 start/goal pairs.

## Docker (replication)

- `Dockerfile` – `ros:noetic-ros-base-focal`, srrg2 deps pinned and built with catkin_tools (`-j3`), workspace
  placed at `/home/martin/workspace` so the hard-coded paths work unchanged.
- `docker/demo/cad2slam_demo.cpp` – headless app built against the upstream library: build + optimise the graph,
  compare with the authors' bundled optimised graph, anchor projection error vs. a global affine fit,
  Experiment 1 P2P for thresholds 0.01/0.05/0.1/0.5 m, Experiment 3 projection timing.
- `docker/demo/cv_gui_stub.cpp` – LD_PRELOAD stub for cv::imshow/waitKey (never blocks, no display needed).
- `docker/demo/make_white.cpp` – regenerates `eiii-0_slam_white.png` / `mic_slam_white_2.png` (referenced by the
  yaml files but not published) from the plain SLAM images (unknown grey 125 -> free 255), at image build time.
- `docker/demo/run_demo.sh` – default CMD; env vars `ENVS`, `RUNS`, `GRAPH`, `OUT`, `MIC_RESIZE` (the stored mic
  Experiment-1 endpoints need `target_resize_dim` 1500, not the 1200 in mic.conf; `upstream` keeps 1200);
  prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/martin-bayon__cad2slam:demo .
docker run --rm --cpus=3 osrr/martin-bayon__cad2slam:demo
docker run --rm --cpus=3 -e ENVS="demo diag eiii-0 eiii-3 mic" -e RUNS=all -v $PWD/out:/out osrr/martin-bayon__cad2slam:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/martin-bayon__cad2slam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/martin-bayon__cad2slam:demo osrr/martin-bayon__cad2slam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
