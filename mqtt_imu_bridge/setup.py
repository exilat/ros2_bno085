from setuptools import setup

package_name = 'mqtt_imu_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sergiu',
    maintainer_email='47759128+exilat@users.noreply.github.com',
    description='MQTT to ROS 2 bridge for BNO085 IMU data streamed from Android BLE logger',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mqtt_imu_node = mqtt_imu_bridge.mqtt_imu_node:main',
        ],
    },
)
