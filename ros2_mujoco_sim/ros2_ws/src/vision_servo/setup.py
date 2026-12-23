from setuptools import find_packages, setup

package_name = 'vision_servo'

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
    description='Synthetic marker camera outer-loop visual servoing.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'marker_servo_node = vision_servo.marker_servo_node:main',
        ],
    },
)
