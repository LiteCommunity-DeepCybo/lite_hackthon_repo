from setuptools import setup

package_name = "lite_realsense"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/realsense_head.launch.py"]),
        (f"share/{package_name}/config", ["config/realsense_head.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="StvLi",
    maintainer_email="stvli@users.noreply.github.com",
    description="一次性深度/点云服务（RealSense D435i 头部相机）",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "depth_server = lite_realsense.depth_node:main",
        ],
    },
)
