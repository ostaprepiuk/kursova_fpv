from glob import glob

from setuptools import find_packages, setup

package_name = "uav_mission"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
        ("share/" + package_name + "/config/scenarios", glob("config/scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ostap Repiuk",
    maintainer_email="ostap.repiuk@lpnu.ua",
    description="Autonomous UAV mission with A* planning and replanning",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner_node = uav_mission.nodes.planner_node:main",
            "mission_node = uav_mission.nodes.mission_node:main",
            "metrics_node = uav_mission.nodes.metrics_node:main",
            "scenario_node = uav_mission.nodes.scenario_node:main",
        ],
    },
)
