from setuptools import setup

package_name = 'mqtt_bridge'

setup(
    name=package_name,
    version='0.2.0',
    packages=[
        package_name,
        package_name + '.plugins'
    ],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ("share/" + package_name + "/config", ['config/params.yaml']),
        ("share/" + package_name + "/config/mappings", ['config/mappings/default.yaml', 'config/mappings/robot_ugv_beast_v1.yaml']),
        ("share/" + package_name + "/launch", ['launch/bridge_launch.py', 'launch/mqtt_bridge.launch.py'])
    ],
    install_requires=[
        'setuptools',
        'cyberwave[camera,microphone]==0.7.4',
        # Published SDK releases can resolve 51.0.0 or 51.0.1, which stall aiortc DTLS handshakes.
        # Drop once the required SDK release carries this cap itself.
        'cryptography<51',
        # TwinBatteryV1 requires contracts 0.1.2.
        'cyberwave-contracts>=0.1.2,<0.2.0',
        'cyberwave-geometry>=0.2.0,<2.0.0',
        'psutil',
    ],
    zip_safe=True,
    maintainer='Cyberwave',
    maintainer_email='info@cyberwave.com',
    description='Simple ROS2 <-> MQTT bridge (inspired by mqtt_client)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mqtt_bridge_node = mqtt_bridge.mqtt_bridge_node:main',
            'ugv_driver_manifest = mqtt_bridge.manifest_cli:main'
        ],
    },
)
