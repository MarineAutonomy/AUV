import os
from glob import glob

from setuptools import find_packages, setup

package_name = "auv_3d_fossen_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="aatmaj",
    maintainer_email="na22b018@smail.iitm.ac.in",
    description="Fossen vertical cascade + QP/priority thruster allocation",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "controller_fossen = auv_3d_fossen_control.controller_fossen:main",
            "thruster_allocator_fossen = auv_3d_fossen_control.thruster_allocator_fossen:main",
        ],
    },
)
