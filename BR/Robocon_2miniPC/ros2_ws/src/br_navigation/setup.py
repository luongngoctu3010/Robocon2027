from glob import glob
from setuptools import find_packages, setup

package_name = "br_navigation"
setup(
    name=package_name, version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
                ("share/" + package_name + "/config", glob("config/*.yaml"))],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="BR Robotics Team", maintainer_email="codientu@example.invalid",
    description="Nav2 wrapper and mission-waypoint action client for BR.",
    license="Proprietary",
    entry_points={"console_scripts": ["waypoint_navigator = br_navigation.waypoint_navigator:main"]},
)
