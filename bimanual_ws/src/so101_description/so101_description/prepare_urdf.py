"""Copy the preserved MuJoCo URDF into a standalone ROS description package.

Usage: ros2 run so101_description prepare_urdf SOURCE_URDF OUTPUT_PACKAGE_DIR
The source file is never modified. Meshes are copied from its assets/meshes dir.
"""

import argparse
import re
import shutil
from pathlib import Path

GAZEBO_PLUGINS = '''  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>front_left_wheel_joint</left_joint>
      <left_joint>rear_left_wheel_joint</left_joint>
      <right_joint>front_right_wheel_joint</right_joint>
      <right_joint>rear_right_wheel_joint</right_joint>
      <wheel_separation>0.375</wheel_separation>
      <wheel_radius>0.035</wheel_radius>
      <topic>/model/mobile_so101/cmd_vel</topic>
      <odom_topic>/model/mobile_so101/wheel_odometry</odom_topic>
      <tf_topic>/model/mobile_so101/wheel_tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_footprint</child_frame_id>
    </plugin>
    <!-- Pose-based odometry avoids skid-steer wheel slip in the teaching simulator. -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
      <odom_topic>/model/mobile_so101/odometry</odom_topic>
      <tf_topic>/model/mobile_so101/tf</tf_topic>
      <dimensions>2</dimensions>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/model/mobile_so101/joint_state</topic>
    </plugin>
  </gazebo>
  <gazebo reference="lidar_link">
    <sensor name="so101_lidar" type="gpu_lidar">
      <pose>0 0 0.03 0 0 0</pose>
      <always_on>true</always_on>
      <update_rate>10</update_rate>
      <topic>/scan</topic>
      <gz_frame_id>lidar_link</gz_frame_id>
      <lidar>
        <scan>
          <horizontal>
            <samples>360</samples>
            <resolution>1</resolution>
            <min_angle>-3.14159265359</min_angle>
            <max_angle>3.14159265359</max_angle>
          </horizontal>
        </scan>
        <range>
          <min>0.35</min>
          <max>8.0</max>
          <resolution>0.01</resolution>
        </range>
      </lidar>
    </sensor>
  </gazebo>
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output_package_dir', type=Path,
                        help='Source directory of the so101_description package')
    args = parser.parse_args()
    source = args.source.resolve()
    package_dir = args.output_package_dir.resolve()
    if not (package_dir / 'package.xml').is_file():
        parser.error(f'not a ROS package directory: {package_dir}')
    text = source.read_text(encoding='utf-8')
    text, removed = re.subn(r'\s*<mujoco>.*?</mujoco>', '', text, count=1, flags=re.DOTALL)
    if removed != 1:
        parser.error('expected one MuJoCo-only block in source URDF')
    text, mesh_count = re.subn(
        r'(<mesh filename=")([^"/]+\.stl)(")',
        r'\1package://so101_description/meshes/\2\3',
        text,
    )
    if mesh_count == 0:
        parser.error('no relative STL mesh paths found')
    if text.count('</robot>') != 1:
        parser.error('expected one closing robot tag in source URDF')
    text = text.replace('</robot>', GAZEBO_PLUGINS + '</robot>')
    mesh_names = set(re.findall(r'package://so101_description/meshes/([^"/]+)', text))
    source_meshes = source.parent / 'assets' / 'meshes'
    missing = sorted(name for name in mesh_names if not (source_meshes / name).is_file())
    if missing:
        parser.error(f'missing source meshes: {missing}')
    destination_meshes = package_dir / 'meshes'
    destination_meshes.mkdir(exist_ok=True)
    for name in mesh_names:
        shutil.copy2(source_meshes / name, destination_meshes / name)
    destination_urdf = package_dir / 'urdf' / 'mobile_so101.urdf'
    destination_urdf.parent.mkdir(exist_ok=True)
    destination_urdf.write_text(text, encoding='utf-8')
    print(f'Wrote {destination_urdf}; converted {mesh_count} references; copied {len(mesh_names)} meshes')


if __name__ == '__main__':
    main()
