# GNSS/INS simulation modules

## Build and reuse

The three core libraries use C++17 and Eigen. From the package directory, run

```sh
cmake -S . -B /tmp/gnss-ins-core -DGNSS_INS_WITH_ROS=OFF
cmake --build /tmp/gnss-ins-core --parallel 4
ctest --test-dir /tmp/gnss-ins-core --output-on-failure
```

GoogleTest is only required when `BUILD_TESTING` is enabled. See the
[workspace instructions](../../README.md) to build the ROS nodes and run the
adapter and replay tests. The ROS installation exports CMake targets for callers.

```cmake
find_package(gnss_ins_sim REQUIRED)
target_link_libraries(my_application PRIVATE gnss_ins_sim::gnss_ins_core)
```

`gnss_ins_core` links `navigation_core` and `gnss_core`. For the UrbanNav JSON
parsers, also link `gnss_ins_sim::urbannav_adapter`. JsonCpp is private to that
adapter. Data readers and ROS message types stay outside the estimator.

## Data flow and timing

`src/fusion/fusion_node.cpp` and `src/replay/` both feed the same single-owner
[`FusionEngine`](include/gnss_ins_sim/fusion/fusion_engine.hpp). The engine
owns initialization, correction scheduling, phase tracking and the estimator.
Call its methods serially and use one time base for measurements.

1. Submit fixes with `push_gnss` or tight epochs with `push_raw`. Raw epochs keep
   a separate GPS timestamp for base matching. Only `src/adapters/urbannav.cpp`
   and `src/ros/urbannav_source.cpp` interpret recording timestamps and JSON.
2. Pass interval-ending angular rates and specific force in FRD to `push_imu`.
   Process every returned `FusionResult`. Each result contains a timestamp,
   nominal state, 15-state covariance and any corrections applied in the interval.
3. `TimeSynchronizer` reorders both queues using the latest IMU timestamp. By
   default the window is 250 ms of sensor time and each queue holds up to 4096
   samples. The engine splits an IMU interval at correction times. Observations
   at or before the last committed IMU time are dropped and counted. With a zero
   window, submit all GNSS samples through time `t` **before** the IMU at `t`.
4. At end of input, consume `flush()` to drain pending IMU intervals. The topic
   node also flushes after IMU inactivity using a wall timer. A future GNSS sample
   alone cannot advance the state. Use `reset()` before starting a new timeline.

`src/ros/message_converter.cpp` maps NED/FRD to ROS. Odometry pose is in `map`
(ENU), linear twist is in the child frame (FLU), and each covariance follows its
reported frame. `PathHistory` bounds each published history to `path_max_points`.

## Estimator layout

- `include/gnss_ins_sim/navigation/ins_state.hpp` defines the nominal position, velocity, and attitude.
- `include/gnss_ins_sim/navigation/ins_mechanization.hpp` and `src/navigation/ins_mechanization.cpp` perform strapdown integration of corrected IMU
  angle and velocity increments. It does not contain Kalman covariance logic.
- `include/gnss_ins_sim/fusion/algorithms/eskf_core.hpp` and `src/fusion/algorithms/eskf_core.cpp` implement the shared 15-state error-state Kalman core: covariance
  propagation and bias storage. GNSS measurements are handled by the selected update strategy.
  `include/gnss_ins_sim/navigation/error_state.hpp` defines the shared offsets for
  position, velocity, attitude error, accelerometer bias and gyroscope bias.
- `include/gnss_ins_sim/navigation/gnss_ins_estimator.hpp` and `src/navigation/gnss_ins_estimator.cpp` coordinate the two algorithms. On an IMU epoch
  it subtracts the current bias estimate, runs mechanization, and propagates the
  ESKF covariance. On a loose-coupled GNSS epoch it calls the configured GNSS update strategy and injects
  the resulting position, velocity, attitude, and bias corrections.
- In `src/fusion/algorithms/`, `propagation.cpp` dispatches the propagation model,
  `tight_observations.cpp` screens GPS code, Doppler, RTK and TDCP and forms
  differences with shared reference noise. `tight_backend.cpp` selects the
  solver and `tight_fusion.cpp` commits accepted corrections and carrier state.
- `src/gnss/` separates ephemeris propagation, observation modelling, initial
  positioning and phase tracking. `src/fusion/gps_carrier.cpp` augments the 15-state core
  with previous-epoch phase terms (TDCP), single-difference float ambiguities (RTK),
  or both. Current rover phase noise is a shared latent variable, conditioned once
  and projected into the next clone with all carrier/INS cross-covariances. `src/fusion/integer_ambiguities.cpp`
  searches for and validates integer double differences when explicitly enabled.
- `include/gnss_ins_sim/navigation/geodesy.hpp` and `src/navigation/geodesy.cpp` handle WGS-84, ECEF, local NED, and ROS frame conversions;
  `include/gnss_ins_sim/navigation/math.hpp` contains the skew-symmetric matrix helper used by the ESKF.

## Replay layout

- `src/replay/replay_node.cpp` declares parameters, loads the selected recordings,
  creates the engine with zero reordering delay and sets up ROS publishers/timers.
  It seeds from the last known fix at the start of the window or waits for the first fix.
- `src/replay/replay_node_playback.cpp` advances the playback clock, processes IMU/GNSS
  samples in timestamp order, associates truth, and reports replay statistics.
- `src/replay/replay_node_publishers.cpp` converts internal NED/FRD results to ROS ENU/FLU
  messages and publishes IMU, GNSS, odometry, and paths.
- `src/replay/replay_node_csv.cpp` owns CSV creation and row formatting.
- `src/replay/replay_node_internal.hpp` is the private declaration shared by those source
  files; `include/gnss_ins_sim/replay/replay_node.hpp` exposes only the node factory.

## Fusion method selector

The desktop script and launch file share `gnss_ins_config/loader.py`. The loader
resolves `extends` relative to each YAML file, merges nested mappings and gives
sensor-specific input topics priority over `fusion` defaults. Method names are
case-insensitive aliases for the original IDs, e.g. `rtk_tdcp` and `fgo`. Run
`./scripts/start_bag_fusion.sh --print-config` from the workspace root to inspect
the resolved profile without ROS. For a headless node, pass `rviz:=false` to
`bag_fusion.launch.py` and start the player separately.

`config/urbannav_config.yaml` selects the UrbanNav run and receiver. The startup script passes
`bag_path` to preload broadcast ephemerides and align GPS epochs with IMU timestamps. The
filter needs four satellites for the initial code position, uses L1 Doppler for velocity
when available, and can use a single difference from two satellites after initialization.
Tight mode uses GPS L1, with L2 where available for slip detection.
`tight_coupling_method` selects code and Doppler (`0`), additional time-differenced
carrier phase (`1`), base/rover double differences (`2`, the UrbanNav default), or
joint RTK and TDCP (`3`). `tight_fusion_method` selects an independent estimator:

- `0` ESKF, `1` iterated EKF, `2` Huber robust EKF, `3` adaptive EKF, `6` strong
  tracking (bounded directional fading), `7` robust adaptive EKF: `tight_kalman.cpp`.
  All modes share gross-error screening. Adaptation keeps independent scales per
  observation group and does not learn from rejected epochs.
- `4` UKF and `5` CKF: `tight_sigma.cpp` propagates the INS marginal through the
  strapdown equations, transports carrier correlations by statistical linearization,
  and uses the full augmented distribution for nonlinear measurement prediction.
- `8` InEKF: `tight_geometry.cpp` uses a left-invariant SE_2(3) navigation error,
  additive body biases, exponential injection and tangent covariance reset. Stored
  position and velocity covariances stay in NED for the other components.
- `9` FGO: `tight_graph.cpp` jointly optimizes a window of five accepted GNSS epochs
  with linearized IMU/phase transitions and nonlinear GNSS factors. It marginalizes
  only the departing observation, publishes the latest estimate, and starts a new
  window from the conditioned prior after an integer fix. It does not re-integrate
  historical IMU data or rewrite published poses. All solvers use Eigen.

The per-run initial attitude is approximate; calibrate the mounting attitude and antenna
lever arm before relying on the trajectory.

RTK preloads the base observations from `bag_path` and matches epochs within 5 ms of
rover GPS time. Without a matching base, including topic-only operation, the filter
falls back to rover code and Doppler, plus TDCP in mode `3` when continuous arcs exist. With `base_position_ecef_m: null`, the node
estimates a static position from up to 120 valid base code solutions and runs float only.
A surveyed ECEF antenna position in metres (optionally per run) and `rtk_fix_enabled: true`
allow integer search. Lock history, candidate ratio and correction limits gate each fix.
Only synthetic tests currently exercise integer fixing.

Both bag profiles accept `gnss_fusion_rate_hz` as a measurement-time upper bound
(`0` for every usable epoch; `0.2` for at least five seconds between corrections).
`gnss_fusion_enabled: false` uses GNSS for initialization only. Rate limiting preserves
raw phase continuity checks and IMU propagation. `/ins/gnss_update` (`std_msgs/msg/String`)
reports each applied correction, including its interval, mode and horizontal step in metres.

`config/awesome_config.yaml` configures the Awesome GINS loose-coupled bag workflow. Set `fusion_method` to `0` EKF (default), `1` IEKF, `2` robust/adaptive EKF, `3` complementary, `4` UKF, `5` CKF, or `6` strong-tracking EKF (STKF). The selector is converted to an update strategy by the fusion algorithms module.

The loose-coupled update strategies are separate modules under `src/fusion/algorithms/gnss_update_*.cpp`. Strapdown propagation and IMU-driven error covariance propagation remain shared. Loose UKF and CKF use sigma-point/cubature GNSS measurement updates with that shared ESKF propagation, so they are hybrid INS estimators rather than full sigma-point propagation filters.
