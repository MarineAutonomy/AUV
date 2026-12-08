import os
from glob import glob

from setuptools import find_packages, setup

package_name = "auv_safety"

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
    description="Always-on AUV keep-out / hit inhibit from FrontScan clearance.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "safety_supervisor_node = auv_safety.nodes.safety_node:main",
        ],
    },
)
