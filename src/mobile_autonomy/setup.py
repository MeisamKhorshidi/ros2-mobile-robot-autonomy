from glob import glob
from setuptools import find_packages, setup

package_name = "mobile_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/maps", glob("maps/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=False,
    maintainer="Meisam Khorshidi",
    maintainer_email="143117848+MeisamKhorshidi@users.noreply.github.com",
    description="ROS 2 simulation, waypoint control and autonomous navigation experiments",
    license="LicenseRef-Not-Yet-Licensed",
    entry_points={
        "console_scripts": [
            "square_controller = mobile_autonomy.square_controller:main",
            "mission_manager = mobile_autonomy.mission_manager:main",
            "obstacle_experiment = mobile_autonomy.obstacle_experiment:main",
            "initialize_pose = mobile_autonomy.initialize_pose:main",
        ],
    },
)
