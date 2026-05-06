from setuptools import setup

package_name = 'aruco_landing_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/aruco_landing_controller.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='ArUco marker based landing controller for PX4',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'aruco_landing_controller = aruco_landing_controller.aruco_landing_controller:main',
        ],
    },
)
