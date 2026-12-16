from setuptools import setup

package_name = 'robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jimmy Tan',
    maintainer_email='jimmytan@example.com',
    description='ROS2 package for controlling Kinova robotic arm',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joint_controller = robot.joint_controller:main',
        ],
    },
)
