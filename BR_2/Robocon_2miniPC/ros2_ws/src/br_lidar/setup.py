from setuptools import find_packages, setup

package_name = "br_lidar"
setup(
    name=package_name, version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/launch", ["launch/lidar_monitor.launch.py"])],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="BR Robotics Team", maintainer_email="codientu@example.invalid",
    description="LaserScan validation and health monitor for BR Robocon.", license="Proprietary",
    entry_points={"console_scripts": ["lidar_monitor = br_lidar.lidar_node:main"]},
)
