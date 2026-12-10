from glob import glob

from setuptools import find_packages, setup

package_name = "go2_agx_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Datamentors",
    maintainer_email="7281303+ElianoMarques@users.noreply.github.com",
    description="Go2 perception and command nodes for ROS 2 (Humble and Jazzy)",
    license="GPL-3.0-only",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "yolo_detector = go2_agx_ros2.yolo_detector:main",
            "yolo_cmd_bridge = go2_agx_ros2.yolo_cmd_bridge:main",
            "florence_relay = go2_agx_ros2.florence_relay:main",
            "cloud_status = go2_agx_ros2.cloud_status:main",
            "object_tracker = go2_agx_ros2.object_tracker:main",
            "lidar_depth = go2_agx_ros2.lidar_depth:main",
            "safety_gate = go2_agx_ros2.safety_gate:main",
            "launch_gate = go2_agx_ros2.launch_gate:entry",
        ],
    },
)
