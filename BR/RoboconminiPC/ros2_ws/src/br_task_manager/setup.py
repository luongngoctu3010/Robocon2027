from setuptools import find_packages, setup

package_name = "br_task_manager"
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
    description="Event-driven BR Robocon 2027 task manager.",
    license="Proprietary",
    entry_points={"console_scripts": ["task_manager = br_task_manager.task_manager_node:main"]},
)
