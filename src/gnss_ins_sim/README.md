# GNSS/INS simulation modules

The code is grouped by responsibility:

- `src/navigation/` and `include/gnss_ins_sim/navigation/`: inertial mechanization, estimator facade, geodesy, and math.
- `src/fusion/algorithms/` and `include/gnss_ins_sim/fusion/algorithms/`: ESKF core, method selector, update strategy interface, factory, and individual GNSS update algorithms.
- `src/fusion/fusion_node.cpp`: live ROS topic fusion node.
- `src/replay/` and `include/gnss_ins_sim/replay/`: file replay node and its ROS message, playback, and CSV adapters.
- `src/data/` and `include/gnss_ins_sim/data/`: recording file readers. Shared sample structures live in `include/gnss_ins_sim/common/`.

The estimator uses a local NED navigation frame and FRD IMU/body axes. The ROS
adapters convert published positions and orientations to ENU/FLU.

## Estimator layout

- `include/gnss_ins_sim/navigation/ins_state.hpp` defines the nominal position, velocity, and attitude.
- `include/gnss_ins_sim/navigation/ins_mechanization.hpp` and `src/navigation/ins_mechanization.cpp` perform strapdown integration of corrected IMU
  angle and velocity increments. It does not contain Kalman covariance logic.
- `include/gnss_ins_sim/fusion/algorithms/eskf_core.hpp` and `src/fusion/algorithms/eskf_core.cpp` implement the shared 15-state error-state Kalman core: covariance
  propagation and bias storage. GNSS measurements are handled by the selected update strategy.
  Its state order is position, velocity, attitude error, accelerometer bias, and
  gyroscope bias, with three components per group.
- `include/gnss_ins_sim/navigation/gnss_ins_estimator.hpp` and `src/navigation/gnss_ins_estimator.cpp` coordinate the two algorithms. On an IMU epoch
  it subtracts the current bias estimate, runs mechanization, and propagates the
  ESKF covariance. On a GNSS epoch it calls the configured GNSS update strategy and injects the resulting
  position, velocity, attitude, and bias corrections.
- `include/gnss_ins_sim/navigation/geodesy.hpp` and `src/navigation/geodesy.cpp` handle WGS-84, ECEF, local NED, and ROS frame conversions;
  `include/gnss_ins_sim/navigation/math.hpp` contains the skew-symmetric matrix helper used by the ESKF.

Both `src/fusion/fusion_node.cpp` and `ReplayNode` use `GnssInsEstimator`, so the same
mechanization and selected GNSS update strategy are used for live topic fusion and file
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

## Fusion method selector

`config/start_bag_fusion.yaml` is the common algorithm selection source for the bag workflow and CSV replay. Set `fusion_method` to `0` EKF (default), `1` IEKF, `2` robust/adaptive EKF, `3` complementary, `4` UKF, or `5` CKF, and `6` strong-tracking EKF (STKF). The selector is converted to an update strategy by the fusion algorithms module; ROS nodes only pass measurements and publish the resulting state.

The update strategies are separate modules under `src/fusion/algorithms/gnss_update_*.cpp`. Strapdown propagation and IMU-driven error covariance propagation remain shared. UKF and CKF currently use sigma-point/cubature GNSS measurement updates with that shared ESKF propagation, so they are hybrid INS estimators rather than full sigma-point propagation filters. Other families from the requested list remain future modules; methods requiring camera observations (MSCKF), offline trajectories (RTS), or a graph optimizer are not silently substituted.
