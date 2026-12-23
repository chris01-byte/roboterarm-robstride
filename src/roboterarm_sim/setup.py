from setuptools import setup

package_name = 'roboterarm_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/sim.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Attrappe für die RobStride-Motoren und den Arm daran.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['attrappe = roboterarm_sim.fake_bus_node:main',
                                      'usb_board_attrappe = roboterarm_sim.board_node:main']},
)
