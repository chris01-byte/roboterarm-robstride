from setuptools import setup

package_name = 'roboterarm_mujoco'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/mujoco.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='MuJoCo als zweite Physik hinter den Motor-Attrappen.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['attrappe_mujoco = roboterarm_mujoco.attrappe_mujoco:main',
                                      'welt_mujoco = roboterarm_mujoco.attrappe_mujoco:welt',
                                      'vorfuehrung = roboterarm_mujoco.vorfuehrung:main',
                                      'studie = roboterarm_mujoco.studie:main']},
)
