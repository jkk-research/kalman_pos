# `kalman_pos` `ROS 2` package

Kálmán filter based `ROS 2` node (`geometry_msgs/PoseStamped`, `sensor_msgs/Imu`)

[![Static Badge](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)

- [`geometry_msgs/PoseStamped`](http://docs.ros.org/en/melodic/api/geometry_msgs/html/msg/PoseStamped.html)
- [`sensor_msgs/Imu`](http://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/Imu.html)

## Build

IMU transformer is a dependency, it might be needed if the IMU is not in the center of gravity (COG)

```
sudo apt install ros-$ROS_DISTRO-imu-transformer
```

``` bash
cd ~/ros2_ws/src 
```
> [!CAUTION]
> If you want the full compatiblity with our [paper](https://journals.sagepub.com/eprint/MJGI8JXN8KAWBGZU6D24/full), please use [release](https://github.com/jkk-research/kalman_pos/releases) version `0.3.0`. Newer releases use modified paramters. Either clone this version:
> ```
> git clone https://github.com/jkk-research/kalman_pos --branch v.0.3.0
> ```

Or clone the latest version:
``` bash
git clone https://github.com/jkk-research/kalman_pos
```

``` bash
cd ~/ros2_ws
```

``` bash
colcon build --symlink-install --packages-select kalman_pos --cmake-args -DCMAKE_BUILD_TYPE=Release
```

# ROS publications / subscriptions

The main node is `kalman_pos_node`.

```mermaid
flowchart LR

A[ /imu<br/>sensor_msgs/Imu] --> F(kalman_pos)
B[ /current_pose<br/>geometry_msgs/PoseStamped] --> F
C[ /vehicle_status<br/>geometry_msgs/TwistStamped] --> F
S[ /vehicle_steering_tire_angle<br/>std_msgs/Float64<br/>-if legacy_twist is false-] -.-> F
D[ /nova_fix<br/>sensor_msgs/NavSatFix] --> F
E[ /duro_status<br/>std_msgs/String] --> F
F -->  G[ /estimated_pose_cog<br/>geometry_msgs/PoseStamped]
F -->  H[ /estimated_pose_baselink<br/>geometry_msgs/PoseStamped]
F -->  I[ /distance<br/>std_msgs/Float32]
F -->  J[ /estimated_trav_dist_est_pos<br/>std_msgs/Float32]
F -->  K[ /estimation_accuracy<br/>visualization_msgs/Marker]


classDef light fill:#34aec5,stroke:#152742,stroke-width:2px,color:#152742  
classDef dark fill:#152742,stroke:#34aec5,stroke-width:2px,color:#34aec5
classDef white fill:#ffffff,stroke:#152742,stroke-width:2px,color:#152742
classDef red fill:#ef4638,stroke:#152742,stroke-width:2px,color:#fff
classDef dashed fill:#ef4638,stroke:#152742,stroke-width:3px,stroke-dasharray:5,5,color:#fff

class F red
class A,B,C,D,E,G,H,I,J,K,S light

```

## Run

<details>
<summary> Don't forget to source before ROS commands.</summary>

``` bash
source ~/ros2_ws/install/setup.bash
```
</details>

``` bash
ros2 launch kalman_pos kalman_pos_node.launch.py
```

### Parameters
- `gnss_pose_topic`
  - type: `string`
  - default value: `gps/duro/current_pose`
  - description: the name of the GNSS position topic (subscriber, geometry_msgs::PoseStamped).
- `slam_pose_topic`
  - type: `string`
  - default value: `gps/duro/current_pose`
  - description: the name of the SLAM position topic (subscriber, geometry_msgs::PoseStamped).
- `vehicle_status_topic`
  - type: `string` 
  - default value: `vehicle_status`
  - description: the name of the vehicle status topic (subscriber, geometry_msgs::msg::TwistStamped).
- `vehicle_steering_tire_angle_topic`
  - type: `string`
  - default value: `vehicle_steering_tire_angle`
  - description: the name of the steered tire (road wheel) angle topic in rad (subscriber, std_msgs::msg::Float64). Used only if `legacy_twist` is `false`. (Not the steering wheel angle: `vehicle_param_swr` is not applied to it.)
- `legacy_twist`
  - type: `bool`
  - default value: `true`
  - description: if `true`, `twist.angular.z` of the vehicle status topic contains the steering wheel angle (old structure). If `false`, `twist.angular.z` contains the yaw rate and the steered tire angle is read from `vehicle_steering_tire_angle_topic`.
- `gnss_covariance_topic`
  - type: `string`
  - default value: `gps/duro/fix`
  - description: the name of the GNSS covariance topic (subscriber, sensor_msgs::msg::NavSatFix).
- `slam_covariance_topic`
  - type: `string`
  - default value: `gps/duro/fix`
  - description: the name of the SLAM covariance topic (subscriber, sensor_msgs::msg::NavSatFix)
- `imu_topic` 
  - type: `string` 
  - default value: `imu/data`
  - description: the name of the IMU data topic (subscriber, `sensor_msgs::Imu`).
- `est_cog_topic` 
  - type: `string` 
  - default value: `estimated_pose_cog`
  - description: the name of the estimated position topic (transformed into the CoG) (Publisher, `geometry_msgs::PoseStamped`).
- `est_baselink_topic` 
  - type: `string` 
  - default value: estimated_pose_baselink
  - description: the name of the estimated position topic (transformed into the baselink) (Publisher, geometry_msgs::PoseStamped).
- `est_accuracy_topic` 
  - type: `string` 
  - default value: estimation_accuracy
  - description: the name of the estimattion accuracy marker topic (Publisher, visualization_msgs::Marker).
- `est_trav_distance_odom_topic` 
  - type: `string` 
  - default value: `distance`
  - description: the name of the estimated traveled distance position topic (calculation is based on the odemetry) (`Publisher, std_msgs::Float32`).
- `est_trav_distance_est_pos_topic` 
  - type: `string` 
  - default value: `estimated_trav_dist_est_pos`
  - description: the name of the estimated traveled distance position topic (calculation is based on the estimated position) (Publisher, `std_msgs::Float32`).
- `autonomous_mode_topic`
  - type: `string`
  - default value: `myrio_state`
  - description: the name of the autonomous mode topic (subscriber, std_msgs::msg::Bool).
- `loop_rate_hz` 
  - type: `int` 
  - default value: `60`
  - description: the ROS loop rate of the node (in Hz).
- `gnss_available` 
  - type: `bool` 
  - default value: `false`
  - description: true if the GNSS position data available.
- `slam_available` 
  - type: `bool` 
  - default value: `false`
  - description: true if the SLAM position data available.
- `gnss_accuracy_limit`
  - type: `double` 
  - default value: `10.0`
  - description: if the covariance of GNSS position data is greater than this value, the GNSS position will be ignored.
- `slam_accuracy_limit`
  - type: `double` 
  - default value: `10.0`
  - description: if the covariance of SLAM position data is greater than this value, the GNSS position will be ignored.
- `gnss_default_covariance`
  - type: `double` 
  - default value: `15.0`
  - description: The default covariance value of GNSS position (used if the covariance topic is not available).
- `slam_default_covariance`
  - type: `double` 
  - default value: `15.0`
  - description: The default covariance value of SLAM position (used if the covariance topic is not available).
- `dynamic_time_calc` 
  - type: `bool` 
  - default value: `true`
  - description: true if the time difference is calculated between each step, false if fix value is used (1/lROSLoopRate_cl_hz).
- `do_not_wait_for_pos_msgs` 
  - type: `bool` 
  - default value: `true`
  - description: `true` if the algrithm in not waiting for the first positon message (use this for the algorithms without GNSS position and orientation estimation).
- `kinematic_model_max_speed` 
  - type: `double` 
  - default value: `0.3`
  - description: the speed where the algorithm switch to the dynamic model from the kinematic model.
- `use_raw_model` 
  - type: `bool` 
  - default value: `false`
  - description: If true than the Kalman-filter is disabled and only the raw model is used for calculation.
- `orientation_est_enabled` 
  - type: `bool` 
  - default value: `false`
  - description: Enable/Disable the initial orientataion estimation (based on GNSS or SLAM data).
- `invert_yaw_rate` 
  - type: `bool` 
  - default value: `false`
  - description: If true than the yaw rate data from the IMU is inverted.
- `msg_timeout`
  - type: `double` 
  - default value: `2000`
  - description: timeout for vehicle status and IMU message, if these messages does not arrive until timeout then the estimation will stop [ms]
- `vehicle_param_c1`
  - type: `double` 
  - default value: `3000`
  - description: front wheel cornering stiffness (for single track model) [N/rad]
- `vehicle_param_c2`
  - type: `double` 
  - default value: `3000`
  - description: rear wheel cornering stiffness (for single track model) [N/rad]
- `vehicle_param_m`
  - type: `double` 
  - default value: `180`
  - description: mass of the vehicle [kg]
- `vehicle_param_jz`
  - type: `double` 
  - default value: `270`
  - description: moment of inertia (z axle) [kg*m2]
- `vehicle_param_l1`
  - type: `double` 
  - default value: `0.324`
  - description: CoG distance from the front axle [m]
- `vehicle_param_l2`
  - type: `double` 
  - default value: `0.976`
  - description: CoG distance from the rear axle [m]
- `vehicle_param_swr`
  - type: `double` 
  - default value: `1.0`
  - description: Steering wheel ratio
- `ekf_q_dyn_gnss`, `ekf_r_dyn_gnss`, `ekf_q_dyn_no_gnss`, `ekf_r_dyn_no_gnss`, `ekf_q_kin_gnss`, `ekf_r_kin_gnss`, `ekf_q_kin_no_gnss`, `ekf_r_kin_no_gnss`
  - type: `double[]` (integer lists are accepted too)
  - default value: the diagonals built into `cCombinedVehicleModel::initEKFMatrices()` (`ros2 param get` shows them)
  - description: diagonal of the Q / R matrix of the EKFs, per vehicle: `dyn` / `kin` = dynamic / kinematic model, `gnss` / `no_gnss` = with / without GNSS position. Entries: `q_dyn_*`: beta, yaw_rate, yaw, x, y; `r_dyn_gnss`: yaw_rate, yaw, lat_acc; `r_dyn_no_gnss`: yaw_rate, yaw (model), lat_acc; `q_kin_*`: v_long, v_lat, x, y, yaw; `r_kin_gnss`, `r_kin_no_gnss`: v_long, v_lat, yaw_rate. The GNSS position entries of R are not parameters: they come from the `NavSatFix` covariance (or `gnss_default_covariance`). Wrong length or non-positive R values are rejected. Changes at runtime take effect from the next iteration. The SLAM filters (`slam_available`) keep their built-in matrices.

## Rosbag

Download: [jkk-research.github.io/dataset](https://jkk-research.github.io/latest/dataset/)

Direct download of zipped MCAPs: [download zip (~15 MB)](https://laesze-my.sharepoint.com/:u:/g/personal/herno_o365_sze_hu/EVofDCG_ORZJh--XTVLFsFEBOUYB1eAbHAzdTVDdf19Y9g?download=1)

Make sure you have `unzip` (`sudo apt-get install unzip`) and:

``` powershell
unzip jkkds02.zip
```

``` powershell  
ros2 bag play nissan_zala_50_zeg_1_0.mcap
```

This example bag (mcap) file can be used with:

``` powershell
ros2 launch kalman_pos kalman_pos_nissan1.launch.py
```

## Pre-check a bag (`mcap_precheck.py`)

Before running `kalman_pos_node` on a new vehicle or bag, `scripts/mcap_precheck.py` reads the MCAP and checks the inputs against the GNSS trajectory. It suggests:

- the input topics (`imu_topic`, `gnss_pose_topic`, `gnss_covariance_topic`, `vehicle_status_topic`, `autonomous_mode_topic`),
- `loop_rate_hz` and `msg_timeout` from the measured rates and gaps,
- `invert_yaw_rate` (IMU yaw rate vs the GNSS course rate),
- `legacy_twist` (is `twist.angular.z` the yaw rate or the steering angle) and `vehicle_param_swr` (steering signal / tire angle, from `yaw_rate = v * tan(delta) / L`),
- `gnss_accuracy_limit` and `gnss_default_covariance` from the `NavSatFix` covariance.

It also warns about problems the node has no parameter for: the IMU axes (the node uses `linear_acceleration.y` as longitudinal and `.x` as lateral, left positive; the report shows the axes found in the bag), speed in km/h, gyro bias and noise on standstill segments, GNSS jumps, missing `TwistStamped` vehicle status.

Without a `TwistStamped` vehicle status, both scripts read speed and steering from `std_msgs/Float32|64` topics or from raw PACMod 3 reports (`pacmod3_msgs/VehicleSpeedRpt` `vehicle_speed`, `pacmod3_msgs/SystemRptFloat` `output` of the steering report), e.g. Lexus bags recorded without the `vehicle_status` converter. The node itself still needs the `TwistStamped`.

``` bash
ros2 run kalman_pos mcap_precheck.py nissan_zala_50_zeg_2_0.mcap -o precheck_params.yaml
```

Topics are auto-detected; override them with `--imu`, `--gnss-pose`, `--gnss-fix`, `--twist`, `--speed`, `--steering`. Give the vehicle's `l1 + l2` with `--wheelbase` (default `2.7`) for the steering ratio. `--plot report.png` draws yaw rate, speed and steering (needs `matplotlib`). The YAML is a ROS 2 parameter file for `kalman_pos_node`, each value with its evidence as a comment; treat the values as starting points.

## Offline Q/R tuning (`ekf_tuner.py`)

The EKF noise matrices (Q, R) are set per vehicle with the `ekf_*` parameters; their defaults are in `src/CombinedVehicleModel.cpp`. `scripts/ekf_tuner.py` tunes their diagonals on recorded bags, without running ROS:

1. It contains a Python port of the four filters the node switches between (dynamic / kinematic model, with / without GNSS position), sampled like the node's timer (`loop_rate_hz`, latest message of each topic).
2. It cuts the GNSS at many points of each bag (default: a 10 s outage every 5 s, after 20 s of warm-up) and measures how far the dead-reckoned position drifts from the GNSS track. This is the GNSS-loss case of the paper.
3. It searches the Q/R diagonals (log scale, ±3 decades) that minimize the mean drift plus the tracking error while GNSS is available, and reports the result on held-out bags.

Extreme settings (tiny Q next to huge R) can make the filter chaotic: the drift numbers look good, but 1e-12 noise on the inputs moves the track by meters, and the C++ code would not reproduce them. Every candidate is therefore also run with such noise and an outage, and is penalized above 10 cm of divergence (`--robust-tol`); the reports show this `sensitivity`.

By default it tunes the dynamic filters (they run above `kinematic_model_max_speed`, i.e. whenever the car drives) and, for bags without `NavSatFix`, `gnss_default_covariance`; `--tune-kin` adds the kinematic ones.

``` bash
ros2 run kalman_pos ekf_tuner.py zeg_1.mcap zeg_2.mcap sagod.mcap --test zeg_3.mcap \
  --launch ~/ros2_ws/src/kalman_pos/launch/kalman_pos_nissan1.launch.py \
  --params precheck_params.yaml -o tuned_qr.yaml --params-out tuned_qr_params.yaml \
  --plot tuned_qr.png --verify
```

Node parameters come from `--launch` and `--params` (e.g. the `mcap_precheck.py` output), in this order; `--set key=value` overrides them. The baseline Q/R is what the node would use: the `initEKFMatrices()` defaults (read from `src/CombinedVehicleModel.cpp` in the source tree next to the script, or `--matrices-from FILE`; otherwise a copy embedded in the script), overridden by the `ekf_*` parameters of the launch file / parameter YAML. The tuned matrices are printed as `ekf_*` lines for the vehicle's launch file, `--params-out` writes them (and a tuned `gnss_default_covariance`) as a ROS 2 parameter YAML, and `-o` writes them with the metrics. The defaults in `initEKFMatrices()` stay as they are: per-vehicle values go to the launch file. `--eval-only` only evaluates the current matrices. `--imu-axes LON,LAT` (e.g. `x,y`, as `mcap_precheck.py` suggests) feeds other acceleration axes to the filter: it shows what transforming the IMU to the node's frame would change.

`--verify` replays one bag, with a GNSS outage in its middle third, through `ekf_replay`: a small tool built with the package that calls the compiled `cCombinedVehicleModel`. It checks that the Python port gives the same trajectory as the C++ code, for both the baseline and the tuned matrices. `numba` makes the port fast (one evaluation of a 3 min bag takes ~50 ms); without it the script still runs, ~100x slower.

Not covered by the port: SLAM position (`slam_available`), `use_raw_model`, the orientation estimation (`orientation_est_enabled`), and resets on autonomous mode changes.

The port reproduces the C++ code as it is, including its quirks. The GNSS yaw measurement is wrapped to ±π around the predicted yaw in the dynamic filters; before that fix the innovation was off by 2π after the car had turned around and pulled the heading the wrong way. `--legacy-yaw` evaluates or tunes the old, unwrapped behaviour (then `--verify` is skipped, since the compiled code differs).

The `ekf_*` values in `kalman_pos_nissan1.launch.py` were tuned this way on the `jkkds02` Nissan bags (train: `zala_50_sagod`, `zala_50_zeg_1/2/4`, `zala_90_country_road_1`; test: `zala_50_zeg_3`, `zala_90_country_road_2`, `zala_90_mixed`), with `kalman_pos_nissan1.launch.py`, `invert_yaw_rate:=True`, `vehicle_param_swr:=69.88` and `gnss_default_covariance:=0.93` (these bags have no `NavSatFix`, and the launch file's 15 is above `gnss_accuracy_limit`, so GNSS would be ignored). Position error at the end of a simulated 10 s GNSS outage, test bags (median / p90):

| Matrices | Yaw wrapped | 10 s outage, median / p90 | Tracking RMSE with GNSS |
| --- | --- | --- | --- |
| defaults | no | 12.8 m / 44.3 m | 0.93 m |
| defaults | yes | 11.5 m / 16.0 m | 0.90 m |
| tuned | yes | 2.2 m / 7.8 m | 0.85 m |

The values are tuned for that vehicle and sensor set: on a Lexus bag the Nissan-tuned matrices drift more than the defaults, so tune each vehicle on its own bags.

The `ekf_*` values in `kalman_pos_nova1lexus.launch.py` were tuned on `localization_test_2026-11-09_15-56` (PACMod speed and steering, nova IMU, as the launch file is configured) and checked on `smartcity01_lexus3_2025-02-25_12-23` (10 s outage, median / p90):

| Matrices | `localization_test` (train) | `smartcity01` (test) |
| --- | --- | --- |
| defaults, yaw not wrapped | – | 3.4 m / 45.5 m |
| defaults | 1.7 m / 3.1 m | 2.8 m / 4.0 m |
| tuned | 0.8 m / 1.3 m | 2.3 m / 3.1 m |

`mcap_precheck.py` found on both Lexus bags: the IMU forward axis is ±x, not +y as the node assumes (the tuner ignores the lateral acceleration with these settings; simulating the right axes with `--imu-axes` did not reduce the drift), and the steering ratio is ~16.8 instead of the launch file's 14.8.

# Cite & paper

If you use any of this code please consider citing the [paper](https://journals.sagepub.com/eprint/MJGI8JXN8KAWBGZU6D24/full):

```bibtex
@Article{doi:10.1177/09544070241266281,
    title = {Localization robustness improvement for an autonomous race car using multiple extended Kalman filters},
    author = {Krisztián Enisz and István Szalay and Ernő Horváth},
    journal = {Proceedings of the Institution of Mechanical Engineers, Part D: Journal of Automobile Engineering},
    volume = {0},
    url = {https://doi.org/10.1177/09544070241266281},
    eprint = {https://doi.org/10.1177/09544070241266281},
    doi = {10.1177/09544070241266281}
}
```
