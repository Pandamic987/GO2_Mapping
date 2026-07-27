from setuptools import find_packages, setup

package_name = "go2_patrol"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/patrol_route.yaml"]),
        ("share/" + package_name + "/launch", [
            "launch/patrol.launch.py",
            "launch/trash_detection.launch.py",
            "launch/monitoring.launch.py",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "qwen_detector = go2_patrol.qwen_detector:main",
            "camera_capture = go2_patrol.camera_capture:main",
            "patrol_orchestrator = go2_patrol.patrol_orchestrator:main",
            "patrol_logger = go2_patrol.patrol_logger:main",
            "web_dashboard = go2_patrol.web_dashboard:main",
            "health_monitor = go2_patrol.health_monitor:main",
        ],
    },
)
