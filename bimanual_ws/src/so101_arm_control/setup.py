from glob import glob

from setuptools import find_packages, setup


package_name = 'so101_arm_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SO101 course maintainer',
    maintainer_email='maintainer@example.com',
    description='Joint-space control of the mobile SO101 arm in Gazebo.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'poses = so101_arm_control.poses:main',
        ],
    },
)
