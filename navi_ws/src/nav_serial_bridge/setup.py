from setuptools import find_packages, setup

package_name = 'nav_serial_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='navi',
    maintainer_email='navi@robot.local',
    description='Nav2 /cmd_vel to Arduino serial bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = nav_serial_bridge.bridge_node:main',
        ],
    },
)
