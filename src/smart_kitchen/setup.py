from setuptools import find_packages, setup

package_name = 'smart_kitchen'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jimmy',
    maintainer_email='tanjimmy2000@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'human_detector = smart_kitchen.human_detector:main',
        'aruco_tracker = smart_kitchen.aruco_tracker:main',
        'kitchen_controller = smart_kitchen.kitchen_controller:main',
        ],
    },
)
