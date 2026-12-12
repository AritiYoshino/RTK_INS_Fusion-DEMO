# GNSS/INS simulation modules

The code is grouped by responsibility:

- `src/navigation/` and `include/gnss_ins_sim/navigation/`: reusable inertial mechanization, ESKF, estimator, geodesy, and math.
- `src/replay/` and `include/gnss_ins_sim/replay/`: file replay node and its ROS message, playback, and CSV adapters.
- `src/fusion/`: ROS topic fusion node, which uses the shared navigation estimator.
- `src/data/` and `include/gnss_ins_sim/data/`: recording file readers. Shared sample structures live in `include/gnss_ins_sim/common/`.

The estimator uses a local NED navigation frame and FRD IMU/body axes. The ROS
adapters convert published positions and orientations to ENU/FLU.

## Estimator layout

- `include/gnss_ins_sim/navigation/ins_state.hpp` defines the nominal position, velocity, and attitude.
- `include/gnss_ins_sim/navigation/ins_mechanization.hpp` and `src/navigation/ins_mechanization.cpp` perform strapdown integration of corrected IMU
  angle and velocity increments. It does not contain Kalman covariance logic.
- `include/gnss_ins_sim/navigation/eskf.hpp` and `src/navigation/eskf.cpp` implement the 15-state error-state Kalman filter: covariance
  propagation, GNSS antenna-position residual, Kalman gain, and bias corrections.
  Its state order is position, velocity, attitude error, accelerometer bias, and
  gyroscope bias, with three components per group.
- `include/gnss_ins_sim/navigation/gnss_ins_estimator.hpp` and `src/navigation/gnss_ins_estimator.cpp` coordinate the two algorithms. On an IMU epoch
  it subtracts the current bias estimate, runs mechanization, and propagates the
  ESKF covariance. On a GNSS epoch it updates the ESKF and injects the resulting
  position, velocity, attitude, and bias corrections.
- `include/gnss_ins_sim/navigation/geodesy.hpp` and `src/navigation/geodesy.cpp` handle WGS-84, ECEF, local NED, and ROS frame conversions;
  `include/gnss_ins_sim/navigation/math.hpp` contains the skew-symmetric matrix helper used by the ESKF.

Both `src/fusion/fusion_node.cpp` and `ReplayNode` use `GnssInsEstimator`, so the same
mechanization and GNSS update equations are used for live topic fusion and file
replay.

## Replay layout

- `src/replay/replay_node.cpp` declares parameters, loads the selected recordings,
  initializes the local frame and estimator, and creates ROS publishers/timers.
- `src/replay/replay_node_playback.cpp` advances the playback clock, processes IMU/GNSS
  samples in timestamp order, associates truth, and reports replay statistics.
- `src/replay/replay_node_publishers.cpp` converts internal NED/FRD results to ROS ENU/FLU
  messages and publishes IMU, GNSS, odometry, and paths.
- `src/replay/replay_node_csv.cpp` owns CSV creation and row formatting.
- `src/replay/replay_node_internal.hpp` is the private declaration shared by those source
  files; `include/gnss_ins_sim/replay/replay_node.hpp` exposes only the node factory.
