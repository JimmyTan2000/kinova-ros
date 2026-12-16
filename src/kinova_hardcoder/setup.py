from setuptools import find_packages, setup

package_name = 'kinova_hardcoder'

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
		 'hardcoded_triggered_full = kinova_hardcoder.hardcoded_human_triggered_2:main',
         'hardcoded_triggered = kinova_hardcoder.hardcoded_human_triggered:main',
		 'run_sequence = kinova_hardcoder.hardcoded_path:main',
         'hardcoded_moveit = kinova_hardcoder.hardcoded_moveit:main',
         'hardcoded_moveit_sm = kinova_hardcoder.hardcoded_moveit_sm:main' ,
         'aruco_tracker = kinova_hardcoder.aruco_tracker:main'
        ],
    },
)
