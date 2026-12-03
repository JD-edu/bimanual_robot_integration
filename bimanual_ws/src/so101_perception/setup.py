from glob import glob
from setuptools import find_packages, setup

package_name = 'so101_perception'
setup(
    name=package_name, version='0.0.1', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='SO101 course maintainer', maintainer_email='maintainer@example.com',
    description='Color target detection and RGBD-to-robot coordinate conversion.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['detect_red_target = so101_perception.red_target:main']},
)
