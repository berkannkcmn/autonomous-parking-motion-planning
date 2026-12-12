"""Gazebo + bridge + planner/controller node + RViz2 for one parking scenario.

    ros2 launch parking_gz park.launch.py scenario:=parallel_hard planner:=hybrid_astar_c2f
    ros2 launch parking_gz park.launch.py scenario:=perpendicular_hard planner:=rrt_star seed:=3
    ros2 launch parking_gz park.launch.py gui:=false rviz:=false     # headless run, result in the log
    ros2 launch parking_gz park.launch.py obstacles:=yaml            # static obstacles from the YAML
    ros2 launch parking_gz park.launch.py scenario:=random           # new random layout + start every launch
    ros2 launch parking_gz park.launch.py scenario:=random_perpendicular layout_seed:=42   # reproducible

With obstacles:=gazebo (default) the planner sees the live world: move a parked car with the
Gazebo translate tool or drop a box from the shapes toolbar and the car re-plans.
"""

from pathlib import Path

from launch import LaunchDescription
import os

from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import random

from parking_gz.common import CORNER_LIDARS, LIDAR
from parking_gz.random_scenario import generate
from parking_gz.world_gen import build_world

ARGS = {
    "scenario": ("parallel_hard", "scenario name in simulation/scenarios, a .yaml path, or "
                                  "random | random_parallel | random_perpendicular | random_angled"),
    "layout_seed": ("-1", "random scenarios: layout seed (-1 = new random layout every launch)"),
    "planner": ("hybrid_astar_c2f", "hybrid_astar | hybrid_astar_c2f | rrt_star | reeds_shepp"),
    "seed": ("0", "random seed"),
    "smooth": ("true", "apply Reeds-Shepp shortcut smoothing"),
    "gui": ("true", "show the Gazebo GUI"),
    "rviz": ("true", "show RViz2"),
    "repo": ("", "planning repo root (default: $PARKING_REPO or ~/autonomous-parking-motion-planning)"),
    "start_delay": ("auto", "seconds the car waits before planning/driving (auto: 4 with the GUI, 0 headless)"),
    "goal_mode": ("yaml", "yaml: as the scenario says | auto: plan nose-in AND tail-in, take the cheaper | fixed"),
    "isolate": ("true", "own GZ_PARTITION + ROS_DOMAIN_ID per launch (false: use the shell's)"),
    "give_up": ("0", "sim seconds without a path before reporting FAIL (0 = wait for the world to change)"),
    "obstacles": ("gazebo", "gazebo: read live from the world (move/add objects in the GUI) | yaml: scenario "
                            "file | lidar: only what the lidar has seen (needs lidar:=true)"),
    "unknown_policy": ("free", "obstacles:=lidar -- unseen space is free (re-plan on discovery) | obstacle"),
    "lidar": ("true", "roof + 4 corner lidars + lidar_mapper (accumulated maps in RViz and ~/parking_gz_results/maps)"),
    "record": ("", "folder: save the frames of a static recording camera there (video: record_video)"),
    "lidar_model": ("realistic", "realistic: drop returns a real lidar would not get (dark / glancing / far "
                                 "surfaces, 1 % random) | ideal: every Gazebo return"),
}


def _setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    actions = []
    if cfg["isolate"].lower() == "true":
        # own Gazebo partition + ROS domain: several demos can run side by side without
        # reading each other's world / driving each other's car
        partition = f"parking_{os.getpid()}"
        domain = str(1 + os.getpid() % 100)
        actions += [SetEnvironmentVariable("GZ_PARTITION", partition),
                    SetEnvironmentVariable("ROS_DOMAIN_ID", domain)]
        print(f"[park.launch] isolated: GZ_PARTITION={partition} ROS_DOMAIN_ID={domain} "
              f"(export these to inspect topics from another terminal)")
    if cfg["scenario"].startswith("random"):
        kind = {"random": "mixed", "random_parallel": "parallel", "random_perpendicular": "perpendicular",
                "random_angled": "angled"}.get(
            cfg["scenario"])
        if kind is None:
            raise ValueError(f"unknown random scenario '{cfg['scenario']}'")
        seed = int(cfg["layout_seed"])
        if seed < 0:
            seed = random.SystemRandom().randrange(1, 100000)
        yaml_path = Path("/tmp/parking_gz") / f"random_{kind}_{seed}.yaml"
        generate(kind, seed, yaml_path, require_feasible=True, repo=cfg["repo"] or None)
        print(f"[park.launch] random layout: kind={kind} layout_seed={seed} -> {yaml_path}\n"
              f"[park.launch] reproduce with: scenario:={cfg['scenario']} layout_seed:={seed}")
        cfg["scenario"] = str(yaml_path)
    world = Path("/tmp/parking_gz") / f"{Path(cfg['scenario']).stem}.sdf"
    world.parent.mkdir(parents=True, exist_ok=True)
    lidar = cfg["lidar"].lower() == "true"
    if cfg["record"]:
        Path(cfg["record"]).mkdir(parents=True, exist_ok=True)
    world.write_text(build_world(cfg["scenario"], cfg["repo"] or None, lidar=lidar, record=cfg["record"]),
                     encoding="utf-8")

    gz_cmd = ["gz", "sim", "-r", str(world)]
    if cfg["gui"].lower() != "true":
        gz_cmd.insert(2, "-s")
    gz = ExecuteProcess(cmd=gz_cmd, output="screen")

    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/ego/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            *[f"/ego/{k}@std_msgs/msg/Float64]gz.msgs.Double"
              for k in ("steer_fl", "steer_fr", "wheel_rl", "wheel_rr")],
            *([f"{t}/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"
               for t in (LIDAR.topic, *(c.topic for c in CORNER_LIDARS))] if lidar else []),
        ],
        parameters=[{"use_sim_time": True}],
    )
    node = Node(
        package="parking_gz", executable="parking_node", output="screen",
        parameters=[{
            "use_sim_time": True,
            "scenario": cfg["scenario"],
            "planner": cfg["planner"],
            "seed": int(cfg["seed"]),
            "smooth": cfg["smooth"].lower() == "true",
            "repo": cfg["repo"],
            "obstacle_source": cfg["obstacles"],
            "world_file": str(world),
            "world_name": "parking",
            "give_up": float(cfg["give_up"]),
            "goal_mode": cfg["goal_mode"],
            "unknown_policy": cfg["unknown_policy"],
            "start_delay": (4.0 if cfg["gui"].lower() == "true" else 0.0) if cfg["start_delay"] == "auto"
            else float(cfg["start_delay"]),
        }],
    )
    traffic = Node(package="parking_gz", executable="traffic", output="screen",
                   parameters=[{"use_sim_time": True, "scenario": cfg["scenario"], "world_name": "parking"}])
    actions += [gz, bridge, node, traffic, RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[Shutdown()]))]
    if lidar:
        actions.append(Node(package="parking_gz", executable="lidar_mapper", output="screen",
                            parameters=[{"use_sim_time": True, "scenario": cfg["scenario"], "repo": cfg["repo"],
                                         "world_file": str(world), "lidar_model": cfg["lidar_model"],
                                         "seed": int(cfg["seed"])}]))
    if cfg["rviz"].lower() == "true":
        rviz_cfg = Path(get_package_share_directory("parking_gz")) / "rviz" / "parking.rviz"
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(rviz_cfg)],
                            parameters=[{"use_sim_time": True}], output="log"))
    return actions


def generate_launch_description() -> LaunchDescription:
    decls = [DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
    return LaunchDescription([*decls, OpaqueFunction(function=_setup)])
