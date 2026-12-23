from setuptools import find_packages, setup

package_name = 'digital_twin_sync'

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
    description='Digital twin synchronization and watchdog test.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'twin_sync_node = digital_twin_sync.twin_sync_node:main',
        ],
    },
)
