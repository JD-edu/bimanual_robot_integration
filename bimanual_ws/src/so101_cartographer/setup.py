from glob import glob
from setuptools import find_packages, setup

package_name = 'so101_cartographer'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.lua')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SO101 course maintainer',
    maintainer_email='maintainer@example.com',
    description='Cartographer mapping and RViz for the mobile SO101.',
    license='Apache-2.0',
)
