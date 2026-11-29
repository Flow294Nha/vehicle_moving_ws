from setuptools import find_packages, setup

package_name = "robot_nmpc"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/config",
            ["config/nmpc_sim.yaml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sun",
    maintainer_email="you@example.com",
    description="ROS 2 bridge between the project NMPC controller and Gazebo.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "nmpc_sim_node = robot_nmpc.nmpc_sim_node:main",
        ],
    },
)
