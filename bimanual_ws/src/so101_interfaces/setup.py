from setuptools import find_packages, setup

package_name = 'so101_interfaces'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/contract.json']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='SO101 course maintainer',
    maintainer_email='maintainer@example.com',
    description='Shared ROS 2 topic, action, and TF contract for the mobile SO101 lessons.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'show_contract = so101_interfaces.contract:main',
        ],
    },
)
