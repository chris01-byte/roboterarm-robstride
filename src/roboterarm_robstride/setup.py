from setuptools import setup

package_name = 'roboterarm_robstride'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/motoren.yaml', 'config/nur_dieser_rechner.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='RobStride-Motoren des Arms: Protokoll, Zuordnung und Lesewerkzeug.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['lesen = roboterarm_robstride.reader_node:main',
                                      'usb_bruecke = roboterarm_robstride.bruecke_node:main',
                                      'waechter = roboterarm_robstride.waechter_node:main']},
)
