from setuptools import find_packages, setup


package_name = "ros2_osm_tools"


setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/hook",
            [
                "hook/ament_prefix_path.dsv",
                "hook/ament_prefix_path.ps1",
                "hook/ament_prefix_path.sh",
            ],
        ),
        (f"share/{package_name}/launch", ["launch/osm_merger_gui.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="omer",
    maintainer_email="omer@example.com",
    description="ROS 2 Qt GUI tools for merging and transforming Lanelet2 OSM maps.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "osm_merger_gui_node = ros2_osm_tools.osm_merger_gui_node:main",
        ],
    },
)
