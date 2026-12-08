from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="kalman_pos",
            executable='kalman_pos_node',
            output='screen',
            parameters=[
                {"gnss_pose_topic": "/lexus3/gps/nova/current_pose"},
                {"slam_pose_topic": "/lexus3/gps/duro/current_pose"},
                {"vehicle_status_topic": "/lexus3/vehicle_status"},
                {"vehicle_steering_tire_angle_topic": "/lexus3/vehicle_steering_tire_angle"},
                {"legacy_twist": True}, # True: vehicle_status angular.z = steering wheel angle (old); False: angular.z = yaw rate, tire angle from vehicle_steering_tire_angle_topic
                {"gnss_covariance_topic": "/lexus3/gps/nova/fix"},
                {"slam_covariance_topic": "gps/duro/fix"},
                {"imu_topic": "/lexus3/gps/nova/imu/data"}, # cog
                {"est_cog_topic": "estimated_pose_cog"},
                {"est_baselink_topic": "estimated_pose_baselink"},
                {"est_accuracy_topic": "estimation_accuracy"},
                {"est_trav_distance_odom_topic": "distance"},
                {"est_trav_distance_est_pos_topic": "estimated_trav_dist_est_pos"},
                {"loop_rate_hz": 20},
                {"gnss_available": False},
                {"slam_available": False},
                {"gnss_accuracy_limit": 10.0},
                {"slam_accuracy_limit": 10.0},
                {"gnss_default_covariance": 15.0},
                {"slam_default_covariance": 15.0},
                {"dynamic_time_calc": True},
                {"do_not_wait_for_pos_msgs": True},
                {"kinematic_model_max_speed": 1.1},
                {"use_raw_model": False},
                {"orientation_est_enabled": False},
                {"msg_timeout": 2000.0},
                {"invert_yaw_rate": False},
                {"vehicle_param_c1": 30000.0},
                {"vehicle_param_c2": 34000.0},
                {"vehicle_param_m": 1800.0},
                {"vehicle_param_jz": 2700.0},
                {"vehicle_param_l1": 1.2},
                {"vehicle_param_l2": 1.589},
                {"vehicle_param_swr": 14.8},
                {"autonomous_mode_topic": "myrio_state"},
                # EKF Q/R diagonals (dynamic model, with / without GNSS position): tuned with scripts/ekf_tuner.py
                # on localization_test_2026-11-09_15-56 (nova IMU as above), checked on smartcity01_lexus3_2025-02-25
                {"ekf_q_dyn_gnss": [0.555853, 4.77485, 0.00206534, 1.76035, 1.76035]}, # beta, yaw_rate, yaw, x, y
                {"ekf_r_dyn_gnss": [0.27404, 1729.14, 1530.25]}, # yaw_rate, yaw, lat_acc
                {"ekf_q_dyn_no_gnss": [1.46444e-05, 0.00509957, 0.000230784, 2.002, 1.906]}, # beta, yaw_rate, yaw, x, y
                {"ekf_r_dyn_no_gnss": [0.00113946, 0.49659, 4.2466]}, # yaw_rate, yaw (model), lat_acc
            ]
        ),
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     name='tf_imu_ned_enu',
        #     output='screen',
        #     # https://github.com/szenergy/szenergy-public-resources/wiki/H-sensorset2020.A
        #     # https://github.com/szenergy/szenergy-public-resources/wiki/H-sensorset2022.L
        #     arguments=['1.589', '0.0', '-0.325', '0.0',
        #                '0', '0.0', 'imu_link_ned', 'nova'], # ???
        # ),
        # TODO: debug, Erno
        # Node(
        #     package='imu_transformer',
        #     executable='imu_transformer_node',
        #     name='imu_data_transformer',
        #     output='screen',
        #     remappings=[
        #         ('imu_in', '/lexus3/gps/nova/imu'),
        #         ('imu_out', '/lexus3/gps/nova/imu_cog'),
        #         # ('mag_in',  '/lexus3/gps/nova/mag'),
        #         # ('mag_out', '/lexus3/gps/nova/mag_cog')
        #     ],
        #     parameters=[
        #         {'target_frame': 'nova'}, # ???
        #     ]
        # ),
    ])