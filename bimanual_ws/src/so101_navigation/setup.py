from glob import glob
from setuptools import setup
package_name = 'so101_navigation'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/config', glob('config/*.lua')),
                  ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
                  ('share/' + package_name + '/rviz', glob('rviz/*.rviz'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='robo',
      maintainer_email='robo@example.com', description='SO101 mapping launch and config',
      license='MIT')
