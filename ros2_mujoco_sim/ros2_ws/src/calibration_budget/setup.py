from setuptools import find_packages, setup

package_name = 'calibration_budget'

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
    description='30-cycle repeatability and error budget study.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'repeatability_study = calibration_budget.repeatability_study:main',
        ],
    },
)
