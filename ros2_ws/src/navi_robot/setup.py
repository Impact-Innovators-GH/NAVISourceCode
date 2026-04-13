from setuptools import setup
import os
from glob import glob

package_name = 'navi_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "startup_localizer = navi_robot.startup_localizer:main",
            "terminal_commander = navi_robot.terminal_commander:main",
            "carry_test = navi_robot.carry_test:main",
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'),   glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
)
