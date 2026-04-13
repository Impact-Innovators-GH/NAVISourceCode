from setuptools import setup
from glob import glob

package_name = "navi_imu_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/hook', glob('hook/*')),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "imu_bridge = navi_imu_bridge.imu_bridge_node:main",
            "serial_bridge = navi_imu_bridge.serial_bridge_node:main",
        ],
    },
)
