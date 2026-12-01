from pathlib import Path
from tempfile import mkdtemp
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, GroupAction
from launch_ros.actions import SetRemap
from launch.launch_description_sources import PythonLaunchDescriptionSource


def configure(params, tasks):
    nav = params["bt_navigator"]["ros__parameters"]
    nav.update(robot_base_frame="trunk", global_frame="map", odom_topic="/odom",
               transform_tolerance=0.5, bt_loop_duration=20,
               default_nav_to_pose_bt_xml=str(tasks / "t5_course_bt.xml"))
    params["behavior_server"]["ros__parameters"].update(
        robot_base_frame="trunk", global_frame="odom", transform_tolerance=.5)
    for name in ("global_costmap", "local_costmap"):
        c = params[name][name]["ros__parameters"]
        global_map = name == "global_costmap"
        c.pop("robot_radius", None)
        c.update(robot_base_frame="trunk", global_frame="map" if global_map else "odom",
                 rolling_window=True, width=50 if global_map else 4,
                 height=50 if global_map else 4, resolution=.05,
                 footprint="[[0.30,0.14],[0.30,-0.14],[-0.30,-0.14],[-0.30,0.14]]",
                 footprint_padding=.02, transform_tolerance=.5,
                 track_unknown_space=global_map,
                 update_frequency=1.0 if global_map else 5.0,
                 publish_frequency=.5 if global_map else 2.0,
                 plugins=["obstacle_layer", "inflation_layer"])
        for layer in ("static_layer", "voxel_layer"):
            c.pop(layer, None)
        c["obstacle_layer"] = {
            "plugin": "nav2_costmap_2d::ObstacleLayer", "enabled": True,
            "observation_sources": "scan",
            "scan": {"topic": "/scan", "data_type": "LaserScan", "marking": True,
                     "clearing": True, "inf_is_valid": False, "min_obstacle_height": -1.,
                     "max_obstacle_height": 2., "raytrace_min_range": .0,
                     "raytrace_max_range": 10. if global_map else 6.,
                     "obstacle_min_range": .0, "obstacle_max_range": 9. if global_map else 5.5}}
        c["inflation_layer"].update(inflation_radius=.6 if global_map else .35,
                                    cost_scaling_factor=4. if global_map else 6.)
    planner = params["planner_server"]["ros__parameters"]
    planner["expected_planner_frequency"] = 1.
    planner["GridBased"] = {
        "plugin": "nav2_smac_planner/SmacPlanner2D", "tolerance": .25,
        "allow_unknown": True, "downsample_costmap": False, "max_planning_time": 2.,
        "cost_travel_multiplier": 3.0, "use_final_approach_orientation": False}
    ctrl = params["controller_server"]["ros__parameters"]
    ctrl.update(controller_frequency=10., failure_tolerance=.5, odom_topic="/odom")
    ctrl["progress_checker"].update(required_movement_radius=.20, movement_time_allowance=20.)
    ctrl["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": .2, "lookahead_dist": .25, "use_velocity_scaled_lookahead_dist": True,
        "min_lookahead_dist": .20, "max_lookahead_dist": .45, "lookahead_time": 1.,
        "use_rotate_to_heading": True, "rotate_to_heading_min_angle": .60,
        "rotate_to_heading_angular_vel": .5, "max_angular_accel": 2.,
        "allow_reversing": False, "use_collision_detection": True,
        "max_allowed_time_to_collision_up_to_carrot": 1.,
        "transform_tolerance": .5, "use_regulated_linear_velocity_scaling": True,
        "use_cost_regulated_linear_velocity_scaling": True,
        "regulated_linear_scaling_min_radius": .9, "regulated_linear_scaling_min_speed": .10,
        "cost_scaling_dist": .35, "cost_scaling_gain": 1., "inflation_cost_scaling_factor": 6.,
        "min_approach_linear_velocity": .06, "approach_velocity_scaling_dist": .6}
    ctrl["general_goal_checker"].update(xy_goal_tolerance=.20, yaw_goal_tolerance=.20, stateful=True)
    sm = params["velocity_smoother"]["ros__parameters"]
    sm.update(feedback="OPEN_LOOP", smoothing_frequency=20.,
              max_velocity=[.35, 0., .8], min_velocity=[-.2, 0., -.8],
              max_accel=[1., 0., 2.], max_decel=[-1., 0., -2.])
    if "plugin_lib_names" in nav and "nav2_distance_controller_bt_node" not in nav["plugin_lib_names"]:
        nav["plugin_lib_names"].append("nav2_distance_controller_bt_node")
    return params


def generate_launch_description():
    tasks = Path(__file__).resolve().parent
    bringup = Path(get_package_share_directory("nav2_bringup"))
    params = configure(yaml.safe_load((bringup / "params/nav2_params.yaml").read_text()), tasks)
    config = Path(mkdtemp(prefix="go1-course-")) / "nav.yaml"
    config.write_text(yaml.safe_dump(params))
    nodes = []
    for script in ("t5_live_odom.py", "t5_localization.py", "t5_aruco.py", "t5_goal_bridge.py"):
        nodes.append(ExecuteProcess(cmd=["python3", str(tasks / script), "--ros-args",
                                        "-p", "use_sim_time:=true"], output="screen"))
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / "launch/navigation_launch.py")),
        launch_arguments={"params_file": str(config), "use_sim_time": "true",
                          "use_composition": "False", "autostart": "true"}.items())
    return LaunchDescription([*nodes, GroupAction([SetRemap(src="goal_pose", dst="/t5/nav2_goal_pose"), nav])])
