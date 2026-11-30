from setuptools import find_packages, setup


package_name = "motion_controller"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name, ["README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sun",
    maintainer_email="you@example.com",
    description="DWB/NMPC motion source arbitration and drive command generation.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "dwb_motion_adapter = motion_controller.dwb_motion_adapter:main",
            "manual_motion_adapter = motion_controller.manual_motion_adapter:main",
        ],
    },
)
