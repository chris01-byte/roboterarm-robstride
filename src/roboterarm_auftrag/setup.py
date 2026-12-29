from setuptools import setup

package_name = 'roboterarm_auftrag'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Der Arm nimmt Aufträge an: holen, abstellen, Haltung einnehmen.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['arm = roboterarm_auftrag.arm:main', 'attrappe = roboterarm_auftrag.attrappe:main']},
)
