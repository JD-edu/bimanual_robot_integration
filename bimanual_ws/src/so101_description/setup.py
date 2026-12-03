from glob import glob

from setuptools import find_packages, setup


package_name = 'so101_description'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/meshes', glob('meshes/*.stl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SO101 course maintainer',
    maintainer_email='maintainer@example.com',
    description='Gazebo-ready mobile SO101 URDF and mesh assets.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'prepare_urdf = so101_description.prepare_urdf:main',
        ],
    },
)
