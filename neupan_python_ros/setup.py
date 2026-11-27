from setuptools import setup

package_name = "neupan_python_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/burger.yaml"]),
    ],
    install_requires=["setuptools", "neupan"],
    license="GPL-3.0-or-later",
    description="ROS 2 adapter for the Python NeuPAN planner.",
    entry_points={"console_scripts": ["neupan_node = neupan_python_ros.node:main"]},
)
