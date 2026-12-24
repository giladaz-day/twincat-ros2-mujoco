from setuptools import find_packages, setup

package_name = "twincat_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="giladaz-day",
    maintainer_email="giladaz-day@users.noreply.github.com",
    description="Pure-Python behavioral twin of the TwinCAT 3 MotionRT PLC.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "run_scenarios = twincat_sim.sim_runner:main",
        ],
    },
)
