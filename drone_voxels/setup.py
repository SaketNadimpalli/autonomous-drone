from setuptools import find_packages, setup

package_name = 'drone_voxels'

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
    description='Builds a 3D map of small cubes from the depth camera',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'voxel_mapper = drone_voxels.voxel_mapper:main',
        ],
    },
)
