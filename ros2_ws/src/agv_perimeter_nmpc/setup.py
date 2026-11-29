from glob import glob

from setuptools import find_packages, setup


package_name = "agv_perimeter_nmpc"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/maps", glob("maps/*")),
        ("share/" + package_name + "/worlds", glob("worlds/*.world")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sun",
    maintainer_email="you@example.com",
    description="Perimeter staging handoff for the NMPC Gazebo stack.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "perimeter_nmpc_task = agv_perimeter_nmpc.task_node:main",
            "interactive_staging_target = agv_perimeter_nmpc.interactive_target_node:main",
            "perimeter_classic_task = agv_perimeter_nmpc.classic_task_node:main",
            "perimeter_localization_bridge = agv_perimeter_nmpc.localization_bridge:main",
            "alignment_target_sim = agv_perimeter_nmpc.alignment_target_sim:main",
            "sim_to_sim_follower = agv_perimeter_nmpc.sim_to_sim_follower:main",
        ],
    },
)
