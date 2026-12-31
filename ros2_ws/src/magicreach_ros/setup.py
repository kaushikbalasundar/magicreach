import os
from glob import glob
from setuptools import find_packages, setup

package_name = "magicreach_ros"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MagicReach Maintainers",
    maintainer_email="maintainers@magicreach.dev",
    description="ROS 2 workspace analysis, 30-second decision brief, live IK, and RViz2 marker bridge for MagicReach.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "workspace_node = magicreach_ros.workspace_node:main",
            "export_urdf = magicreach_ros.urdf_exporter:main",
        ],
    },
)
