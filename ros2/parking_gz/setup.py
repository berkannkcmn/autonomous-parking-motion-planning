from glob import glob

from setuptools import setup

package_name = "parking_gz"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/assets/textures", glob("assets/textures/*.png")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="parking team",
    maintainer_email="noreply@example.com",
    description="Gazebo / ROS 2 front-end for the parking motion planning project",
    license="MIT",
    entry_points={
        "console_scripts": [
            "gen_world = parking_gz.world_gen:main",
            "parking_node = parking_gz.parking_node:main",
            "gen_random = parking_gz.random_scenario:main",
            "random_eval = parking_gz.random_eval:main",
            "build_vehicles = parking_gz.vehicle_assets:main",
            "lidar_mapper = parking_gz.lidar_mapper:main",
            "gz_experiments = parking_gz.gz_experiments:main",
            "record_video = parking_gz.record_video:main",
            "report_figures = parking_gz.report_figures:main",
            "make_gif = parking_gz.make_gif:main",
            "search_animation = parking_gz.search_animation:main",
            "maneuver_figure = parking_gz.maneuver_figure:main",
            "planner_comparison = parking_gz.planner_comparison:main",
            "traffic = parking_gz.traffic:main",        ],
    },
)
