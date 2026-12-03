"""Add a Gazebo-only RGBD sensor and a ROS optical frame to the base URDF."""

from xml.etree import ElementTree as ET


def camera_urdf(source: str) -> str:
    root = ET.fromstring(source)
    if root.tag != 'robot' or root.find("link[@name='depth_camera_link']") is None:
        raise ValueError('Expected the mobile SO101 base URDF')
    if root.find("link[@name='depth_camera_optical_frame']") is not None:
        raise ValueError('RGBD camera is already installed')

    ET.SubElement(root, 'link', {'name': 'depth_camera_optical_frame'})
    joint = ET.SubElement(root, 'joint', {
        'name': 'depth_camera_optical_joint', 'type': 'fixed',
    })
    ET.SubElement(joint, 'parent', {'link': 'depth_camera_link'})
    ET.SubElement(joint, 'child', {'link': 'depth_camera_optical_frame'})
    ET.SubElement(joint, 'origin', {'xyz': '0 0 0',
                                   'rpy': '-1.57079632679 0 -1.57079632679'})

    gazebo = ET.SubElement(root, 'gazebo', {'reference': 'depth_camera_link'})
    sensor = ET.SubElement(gazebo, 'sensor', {'name': 'so101_rgbd', 'type': 'rgbd_camera'})
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '10'
    ET.SubElement(sensor, 'topic').text = '/so101/rgbd'
    ET.SubElement(sensor, 'gz_frame_id').text = 'depth_camera_optical_frame'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = '1.047198'
    image = ET.SubElement(camera, 'image')
    ET.SubElement(image, 'width').text = '320'
    ET.SubElement(image, 'height').text = '240'
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '0.1'
    ET.SubElement(clip, 'far').text = '3.0'
    return ET.tostring(root, encoding='unicode')
