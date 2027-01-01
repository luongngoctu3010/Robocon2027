from setuptools import find_packages, setup

package_name = "br_udp_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR Robotics Team",
    maintainer_email="codientu@example.invalid",
    description="Versioned UDP bridge between BR ROS 2 and STM32F767.",
    license="Proprietary",
    entry_points={"console_scripts": ["udp_bridge = br_udp_bridge.udp_bridge_node:main",
            "mock_stm32_udp = br_udp_bridge.mock_stm32:main"]},
)
