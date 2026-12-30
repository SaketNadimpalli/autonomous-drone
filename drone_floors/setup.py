from setuptools import find_packages, setup

package_name = 'drone_floors'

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
    maintainer='saket',
    maintainer_email='saket.nadimpalla@gmail.com',
    description='Which floor the drone is on, and the stairs between them',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'floor_keeper = drone_floors.floor_keeper:main',
            'stairs_marker = drone_floors.stairs_marker:main',
        ],
    },
)
