from setuptools import find_packages, setup

package_name = 'px4_adapter'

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
    description='Turns ROS velocity, takeoff and land commands into PX4 offboard control',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'adapter = px4_adapter.adapter:main'
        ],
    },
)
