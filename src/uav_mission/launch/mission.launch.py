import json
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = ("planner_node", "mission_node", "scenario_node", "metrics_node")


def merged_parameters(base_file, scenario_file):
    with open(base_file) as f:
        params = yaml.safe_load(f)
    if scenario_file and os.path.exists(scenario_file):
        with open(scenario_file) as f:
            extra = yaml.safe_load(f) or {}
        for node, section in extra.items():
            params.setdefault(node, {"ros__parameters": {}})["ros__parameters"].update(section.get("ros__parameters", {}))
    return params


def setup(context):
    share = get_package_share_directory("uav_mission")
    scenario = LaunchConfiguration("scenario").perform(context)
    output_root = LaunchConfiguration("output_root").perform(context)
    run_id = LaunchConfiguration("run_id").perform(context)
    scenario_file = os.path.join(share, "config", "scenarios", f"{scenario}.yaml")
    params = merged_parameters(os.path.join(share, "config", "params.yaml"), scenario_file)
    run_name = params["metrics_node"]["ros__parameters"].get("run_name", scenario)
    out_dir = os.path.join(output_root, f"{run_id}_{run_name}" if run_id else run_name)
    snapshot = {n: params[n]["ros__parameters"] for n in NODES if n in params}
    params["metrics_node"]["ros__parameters"].update({"output_dir": out_dir, "run_name": run_name, "parameters_snapshot": json.dumps(snapshot)})
    actions = []
    for name in NODES:
        actions.append(Node(
            package="uav_mission",
            executable=name,
            name=name,
            output="screen",
            emulate_tty=True,
            parameters=[params[name]["ros__parameters"]],
        ))
    return actions


def generate_launch_description():
    share = get_package_share_directory("uav_mission")
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="log",
        parameters=[os.path.join(share, "config", "slam.yaml")],
        condition=IfCondition(LaunchConfiguration("slam")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="T2"),
        DeclareLaunchArgument("output_root", default_value="/workspace/kursova/logs/runs"),
        DeclareLaunchArgument("run_id", default_value=""),
        DeclareLaunchArgument("slam", default_value="true"),
        slam,
        OpaqueFunction(function=setup),
    ])
