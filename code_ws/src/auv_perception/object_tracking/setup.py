import os
from glob import glob

from setuptools import find_packages, setup

package_name = "auv_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        *[
            (os.path.join("share", package_name, os.path.dirname(p)), [p])
            for p in glob("config/**/*.yaml", recursive=True)
        ],
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aatmaj",
    maintainer_email="na22b018@smail.iitm.ac.in",
    description="Shared multi-sensor perception and 3D NED target fusion for AUV autonomy.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ping360_processor_node = auv_perception.nodes.ping360_node:main",
            "frontscan_processor_node = auv_perception.nodes.frontscan_node:main",
            "vision_detector_node = auv_perception.nodes.vision_node:main",
            "agnostic_detector_node = auv_perception.nodes.agnostic_node:main",
            "yolo_detector_node = auv_perception.nodes.yolo_node:main",
            "world_tracker_node = auv_perception.nodes.tracker_node:main",
            "auv_models = auv_perception.model_tools:main",
        ],
    },
)
