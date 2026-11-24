from setuptools import setup
package_name = 'so101_mujoco_bridge'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True, maintainer='robo',
      maintainer_email='robo@example.com', description='MuJoCo ROS 2 bridge', license='MIT',
      entry_points={'console_scripts': ['bridge = so101_mujoco_bridge.bridge:main',
                                              'teleop = so101_mujoco_bridge.teleop:main']})
