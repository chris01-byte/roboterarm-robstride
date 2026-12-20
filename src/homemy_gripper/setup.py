from setuptools import find_packages, setup

PACKAGE = "homemy_gripper"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="HomeMy maintainer",
    maintainer_email="maintainer@homemy.invalid",
    description="Sensorless grip-force feedback and grasp check for the HomeMy XL330 gripper",
    license="All rights reserved",
    tests_require=["pytest"],
    entry_points={"console_scripts": [f"{PACKAGE} = {PACKAGE}.cli:main"]},
)
