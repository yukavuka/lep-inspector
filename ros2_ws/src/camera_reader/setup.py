from setuptools import setup

package_name = 'camera_reader'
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
    maintainer='LEP Inspector Team',
    maintainer_email='maintainer@example.com',
    description='ArUco localization and LEP insulator detector nodes',
    license='UNLICENSED',
    entry_points={'console_scripts': [
        'aruco_localization_node = camera_reader.aruco_localization_node:main',
        'insulator_detector = camera_reader.insulator_detector:main',
    ]},
)
