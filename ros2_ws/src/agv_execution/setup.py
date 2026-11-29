from glob import glob

from setuptools import find_packages, setup


package_name = "agv_execution"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="sxl",
    maintainer_email="sxl@example.com",
    description="Single-source execution fanout and feedback selection for sim and real AGV drivers.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "motion_selector = agv_execution.motion_selector:main",
            "chassis_kinematics = agv_execution.chassis_kinematics:main",
            "command_dispatcher = agv_execution.command_dispatcher:main",
            "feedback_selector = agv_execution.feedback_selector:main",
        ],
    },
)
