from glob import glob
import os

from setuptools import setup

package_name = "inspection_hook"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "test"), glob("test/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Unitree A2 Inspection Team",
    maintainer_email="dev@example.com",
    description="Waypoint inspection hook node integrating with mission_manager DWELLING state.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mock_inspection_node = inspection_hook.mock_inspection_node:main",
        ],
    },
)
