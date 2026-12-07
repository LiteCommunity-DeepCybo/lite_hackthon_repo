from glob import glob

from setuptools import setup

package_name = "lite_frame_service"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Steven P.LI",
    maintainer_email="lipeize@deepcybo.com",
    description="One-shot RGB frame service: caches the newest compressed image topic; no device access.",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "frame_server = lite_frame_service.server:main",
        ],
    },
)
