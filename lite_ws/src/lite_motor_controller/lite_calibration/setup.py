from setuptools import find_packages, setup

package_name = 'lite_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/calibrate.launch.py',
        ]),
        # ⚠️ config/ 必须安装，否则标定工具写出的 calibration.yaml 只留在
        #    source 目录里，launch 传 install/share/... 路径时驱动打不开，
        #    静默退回恒等标定（homing_offset=0）。
        #    症状：hold_controller 捕获到的"当前位置"全是 ±0.1 rad 这类
        #    近零值（那是电机原始位置，不是关节角），于是它把目标锁在
        #    近零位 —— 表现为"电机没上劲/往零位使劲"而非锁住当前姿态。
        ('share/' + package_name + '/config', [
            'config/calibration.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chouhai',
    maintainer_email='chouhai@todo.invalid',
    description=(
        'Lite 关节标定：采集行程极值求解 homing_offset，'
        '可选调用电机固件归零（私有协议，非 CANopen）。'),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'calibrate = lite_calibration.node:main',
            'check_zero = lite_calibration.check_zero:main',
        ],
    },
)
