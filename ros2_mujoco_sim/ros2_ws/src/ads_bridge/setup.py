from setuptools import find_packages, setup

package_name = 'ads_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='ADS heartbeat, latency measurement, and TwinCAT bridge.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'heartbeat_node = ads_bridge.heartbeat_node:main',
            'bridge_node = ads_bridge.bridge_node:main',
        ],
    },
)
