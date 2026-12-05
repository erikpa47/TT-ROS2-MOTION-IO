from setuptools import find_packages, setup

package_name = "tt_ros2_motion_io"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/motion_io.launch.py"]),
        ("share/" + package_name + "/config", ["config/motion_io.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Erik Paucar",
    maintainer_email="102207590+erikpa47@users.noreply.github.com",
    description="ROS 2 SPI driver for the TT-ROS2-MOTION-IO Tiny Tapeout coprocessor.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "motion_io_node = tt_ros2_motion_io.motion_node:main",
        ],
    },
)
