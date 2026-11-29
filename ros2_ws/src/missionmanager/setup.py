from setuptools import find_packages, setup


package_name = "missionmanager"

setup(
    name=package_name,
    version="0.3.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="sxl",
    maintainer_email="sxl@example.com",
    description="Mission behavior tree and control-mode orchestration.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager_node = missionmanager.mission_node:main",
        ],
    },
)
