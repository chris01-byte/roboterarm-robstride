from setuptools import setup

package_name = 'roboterarm_kalibrierung'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/kalibrierung.yaml', 'config/lagen_wand.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chris01-byte',
    maintainer_email='chris01-byte@users.noreply.github.com',
    description='Kalibrierung des Arms mit der Handkamera Gemini 305.',
    license='Nicht festgelegt',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['kalibrieren = roboterarm_kalibrierung.kalibrieren_node:main',
                                      'gemini_attrappe = roboterarm_kalibrierung.kamera_node:main']},
)
