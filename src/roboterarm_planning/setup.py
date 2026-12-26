from setuptools import setup

package_name = 'roboterarm_planning'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/pruefszene.yaml', 'config/koerper_beispiel.yaml',
                                                   'config/gewicht.yaml', 'config/standplatz.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Bahnplanung für den Arm: Prüfszene, Griffe, Kollisionsprüfung.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['pruefszene = roboterarm_planning.szene_node:main']},
)
