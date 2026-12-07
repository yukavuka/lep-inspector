from setuptools import setup

package_name = 'offboard_control'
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
    description='PX4 Offboard control and LEP inspection dashboard',
    license='UNLICENSED',
    entry_points={'console_scripts': [
        'offboard_heartbeat = offboard_control.offboard_heartbeat:main',
        'mission_controller = offboard_control.mission_controller:main',
    ]},
)
