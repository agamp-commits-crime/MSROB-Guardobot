from setuptools import find_packages, setup
from glob import glob
package_name = 'teambot_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wojtek',
    maintainer_email='02jrsmjvvkn@privaterelay.appleid.com',
    description='ArUco marker detection for the Guardobot museum robot (exhibit positions in the map frame)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'exhibit_publisher = teambot_perception.exhibit_publisher:main',
            'aruco_detector = teambot_perception.aruco_detector:main',
        ],
    },
)
