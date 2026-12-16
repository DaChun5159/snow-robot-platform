from glob import glob
from setuptools import find_packages, setup

package_name = "snow_robot_gnss"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="snow_robot maintainers",
    maintainer_email="maintainer@example.com",
    description="UM982 serial observations through the WIT 4G evaluation board.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "gnss_node = snow_robot_gnss.gnss_node:main",
        "gnss_reference_node = snow_robot_gnss.reference_node:main",
    ]},
)
