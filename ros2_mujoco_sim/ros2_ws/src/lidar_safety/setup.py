from setuptools import find_packages, setup

package_name = 'lidar_safety'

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
    description='Synthetic 2D LiDAR obstacle detection and safe stop requester.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lidar_safety_node = lidar_safety.lidar_safety_node:main',
        ],
    },
)
