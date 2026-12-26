from setuptools import setup

package_name = 'roboterarm_nachmessen'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/nachmessen.yaml', 'config/blicke.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Nachmessen mit der Handkamera Gemini 305.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['tiefe_attrappe = roboterarm_nachmessen.tiefe_node:main']},
)
