from setuptools import find_packages, setup

package_name = "br_camera"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]), ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="BR Robotics Team", maintainer_email="codientu@example.invalid",
    description="Orbbec Astra RGB-D ROS 2 camera publishers.", license="Proprietary",
    entry_points={"console_scripts": ["camera = br_camera.camera_node:main"]},
)
