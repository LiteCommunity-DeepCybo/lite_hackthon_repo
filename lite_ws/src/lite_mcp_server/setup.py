from glob import glob

from setuptools import find_packages, setup

package_name = "lite_mcp_server"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["tests", "tests.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Steven P.LI",
    maintainer_email="lipeize@deepcybo.com",
    description="Lite MCP motion server (agent -> 30 Hz target stream for lite_move_controller).",
    license="BSD-3-Clause",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "motion_server = service_as_policy.node:main",
            "physbrain-mcp = physbrain_mcp.__main__:main",
        ],
    },
)
