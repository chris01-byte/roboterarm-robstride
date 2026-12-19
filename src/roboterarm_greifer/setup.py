from setuptools import setup

package_name = 'roboterarm_greifer'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/greifer.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Treiber und Attrappe für den 85-mm-Greifer mit DYNAMIXEL XL330-M077-T.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'greifer = roboterarm_greifer.greifer_node:main',
        'greifer_attrappe = roboterarm_greifer.attrappe_node:main',
    ]},
)
