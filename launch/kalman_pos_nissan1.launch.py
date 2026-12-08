from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="kalman_pos",
            executable='kalman_pos_node',
            output='screen',
            parameters=[
                {"gnss_pose_topic": "gps/nova/current_pose"},
                {"slam_pose_topic": "gps/duro/current_pose"},
                {"vehicle_status_topic": "vehicle_status"},
                {"vehicle_steering_tire_angle_topic": "vehicle_steering_tire_angle"},
                {"legacy_twist": True}, # True: vehicle_status angular.z = steering wheel angle (old); False: angular.z = yaw rate, tire angle from vehicle_steering_tire_angle_topic
                {"gnss_covariance_topic": "gps/nova/fix"},
                {"slam_covariance_topic": "gps/duro/fix"},
                {"imu_topic": "imu/data"}, # cog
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
                {"kinematic_model_max_speed": 0.3},
                {"use_raw_model": False},
                {"orientation_est_enabled": False},
                {"msg_timeout": 2000.0},
                {"invert_yaw_rate": False},
                {"vehicle_param_c1":30000.0},
                {"vehicle_param_c2":30000.0},
                {"vehicle_param_m":1920.0},
                {"vehicle_param_jz":27000.0},
                {"vehicle_param_l1":1.1615},
                {"vehicle_param_l2":1.5385},
                {"vehicle_param_swr":1.0},
                {"autonomous_mode_topic": "myrio_state"},
                # EKF Q/R diagonals (dynamic model, with / without GNSS position): tuned with scripts/ekf_tuner.py on the jkkds02 Nissan bags
                {"ekf_q_dyn_gnss": [1.46269e-05, 1409.47, 0.137836, 0.00201952, 0.00201952]}, # beta, yaw_rate, yaw, x, y
                {"ekf_r_dyn_gnss": [8.3596e-05, 1736.57, 158.875]}, # yaw_rate, yaw, lat_acc
                {"ekf_q_dyn_no_gnss": [0.000463598, 54.1054, 0.000196998, 2.002, 1.906]}, # beta, yaw_rate, yaw, x, y
                {"ekf_r_dyn_no_gnss": [0.0722076, 19.3149, 6.88465]}, # yaw_rate, yaw (model), lat_acc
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





