from setuptools import find_packages, setup

package_name = 'kalman_fusion'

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
    description='Dual-source Kalman filter simulation and RMSE evaluator.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_correction_node = kalman_fusion.camera_correction_node:main',
        ],
    },
)
