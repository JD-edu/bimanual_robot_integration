"""Add Gazebo-only arm control to the existing robot description."""

from xml.etree import ElementTree as ET


ARM_JOINTS = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll',
)
GRIPPER_JOINT = 'gripper'


def controlled_urdf(source: str, controllers_yaml: str) -> str:
    root = ET.fromstring(source)
    if root.tag != 'robot' or root.find('ros2_control') is not None:
        raise ValueError('Expected the base robot URDF without ros2_control')
    defined = {joint.get('name') for joint in root.findall('joint')}
    missing = set((*ARM_JOINTS, GRIPPER_JOINT)) - defined
    if missing:
        raise ValueError(f'Arm joints missing from URDF: {sorted(missing)}')

    control = ET.SubElement(root, 'ros2_control', {
        'name': 'GazeboArmSystem', 'type': 'system',
    })
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for name in (*ARM_JOINTS, GRIPPER_JOINT):
        joint = ET.SubElement(control, 'joint', {'name': name})
        ET.SubElement(joint, 'command_interface', {'name': 'position'})
        ET.SubElement(joint, 'state_interface', {'name': 'position'})
        ET.SubElement(joint, 'state_interface', {'name': 'velocity'})

    gazebo = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', {
        'filename': 'libgz_ros2_control-system.so',
        'name': 'gz_ros2_control::GazeboSimROS2ControlPlugin',
    })
    ET.SubElement(plugin, 'parameters').text = controllers_yaml
    return ET.tostring(root, encoding='unicode')
