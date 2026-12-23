from setuptools import find_packages, setup

package_name = 'arm_2dof_sim'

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
    description='MuJoCo 2DOF planar arm simulation and acceptance demo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mujoco_arm_node = arm_2dof_sim.mujoco_arm_node:main',
            'waypoint_demo = arm_2dof_sim.waypoint_demo:main',
        ],
    },
)
