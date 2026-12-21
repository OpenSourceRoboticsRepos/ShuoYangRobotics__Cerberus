# CLAUDE.md

## What this is

Cerberus (ICRA 2023, Yang, Zhang, Fu, Manchester): a visual-inertial-leg odometry (VILO) for the
Unitree A1 and Go1 quadrupeds, ROS 1 package `vilo`. It extends the VINS-Fusion sliding-window
optimiser (stereo camera + IMU) with a contact preintegration factor built from leg kinematics,
and calibrates the lower-leg length online (`optimize_leg_bias: 1`). A Kalman filter
(`src/kalmanFilter`, submodule legged-kalman-filter, casadi-generated functions) estimates
contact. Paper metric: final position drift in % of distance travelled (Table II).

## Build

ROS Melodic, catkin. Dependencies (versions from `.devcontainer/Dockerfile`): Ceres 1.14.0,
casadi 3.5.5, `gram_savitzky_golay` (authors' fork), VINS-Fusion in the same workspace (for
`camera_models`; `vins` and `loop_fusion` for baselines/loop closure), OpenCV, Eigen.
`git submodule update --init` is needed for `src/kalmanFilter`. Its CMake step compiles
`casadi_lib/matlab_code_gen/*.c` into shared objects and copies them to `/tmp`, where
`A1KFCombineLOWithFoot.cpp` loads them with `casadi::external` at run time.

## Run

- `launch/dataset/run_<street|campus|track|cut>_bag_vilo.launch`: play `bags/<name>.bag` at 0.5x
  into `vilo` plus `loop_fusion` (bags from the README's Google Drive folder).
- `launch/hardware_a1/hardware_a1_vilo.launch` / `hardware_go1/...`: estimator nodes only.
- Configs `config/{a1,go1}_config/*.yaml`; `output_path` is hard-coded to
  `/home/EstimationUser/estimation_ws/src/Cerberus/output`. The vilo node writes
  `vilo_wb<time>-dataset--c-0.csv` there (`src/main.cpp:153-196`): time (ns), body position,
  velocity, KF state, motion-capture position (`/mocap_node/Robot_1/pose`), four leg lengths.
- The shipped Go1 config has `optimize_leg_bias: 0` (calibration off); the A1 config has it on.

## Architecture

- `src/main.cpp`: ROS node; image/IMU/joint callbacks, KF for contact, CSV output.
- `src/estimator/`: sliding-window estimator (VINS-Fusion based) with leg factors.
- `src/factor/imu_leg_factor.*`, `imu_leg_integration_base.*`: IMU + leg preintegration
  (paper contribution, kinematic parameter `rho` per leg).
- `src/featureTracker/`, `src/initial/`: VINS-Fusion front-end and initialisation.
- `src/legKinematics/A1Kinematics.*`: leg forward kinematics and Jacobians.

## Docker (replication)

- `Dockerfile` (root): ros:melodic-perception-bionic, apt source moved from snapshots.ros.org
  (403) to packages.ros.org; builds Ceres, casadi, gram_savitzky_golay, VINS-Fusion and vilo
  with `-j3`; fetches the kalmanFilter submodule if empty; non-root user `cerberus`.
- `docker/run_demo.sh` (default CMD): for each of `METHODS` (`vilo`, `vilo_wob`, `vins`) copies
  the config with a writable `output_path`, runs `docker/headless.launch` (estimator + bag player,
  ends with the bag) and evaluates with `docker/evaluate_drift.py` against the bag's mocap topic
  (`GT=mocap`) or as a loop closure error (`GT=loop`). Prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_data.sh <dir> [campus]`: downloads the indoor mocap bag (556 MB) and the campus
  bag (1.3 GB) from the authors' Google Drive.
