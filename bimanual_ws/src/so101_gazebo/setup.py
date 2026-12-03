from glob import glob

from setuptools import find_packages, setup


package_name = 'so101_gazebo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SO101 course maintainer',
    maintainer_email='maintainer@example.com',
    description='Gazebo Sim launch and teaching world for the mobile SO101 robot.',
    license='Apache-2.0',
)
