"""SO101 mobile robot: generate URDF, compile to MuJoCo, launch viewer.
Coordinates: metres, +X forward, +Y left, +Z up.
"""
from pathlib import Path
import argparse
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

ROOT = Path(__file__).resolve().parent

def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})

def build_urdf():
    robot = ET.parse(ROOT / 'assets/so101.urdf').getroot()
    robot.set('name', 'so101_mobile')
    compiler = robot.find('mujoco/compiler')
    compiler.set('meshdir', 'assets/meshes')
    compiler.set('discardvisual', 'false')
    compiler.set('fusestatic', 'false')
    for mesh in robot.findall('.//mesh'):
        mesh.set('filename', Path(mesh.get('filename')).name)
    # Rename the original arm root, leaving base_link for the requested reference.
    robot.find("link[@name='base_link']").set('name', 'arm_base_link')
    for parent in robot.findall('joint/parent'):
        if parent.get('link') == 'base_link':
            parent.set('link', 'arm_base_link')

    def link(name, kind=None, size=None, mass=0.1, color='0.15 0.2 0.25 1', rpy='0 0 0'):
        node = sub(robot, 'link', name=name)
        inertial = sub(node, 'inertial')
        sub(inertial, 'mass', value=mass)
        if kind == 'box':
            x, y, z = map(float, size.split())
            inertia = [mass*(y*y+z*z)/12, mass*(x*x+z*z)/12, mass*(x*x+y*y)/12]
        else:
            inertia = [mass*0.001]*3
        sub(inertial, 'inertia', ixx=inertia[0], iyy=inertia[1], izz=inertia[2], ixy=0, ixz=0, iyz=0)
        if kind:
            for tag in ('visual', 'collision'):
                shape = sub(node, tag)
                sub(shape, 'origin', xyz='0 0 0', rpy=rpy)
                geom = sub(shape, 'geometry')
                if kind == 'box': sub(geom, kind, size=size)
                elif kind == 'sphere': sub(geom, kind, radius=size)
                else: sub(geom, kind, radius='0.035', length='0.025')
                if tag == 'visual': sub(sub(shape, 'material', name=name+'_color'), 'color', rgba=color)
        return node

    def joint(name, parent, child, xyz, kind='fixed', axis='0 1 0'):
        node = sub(robot, 'joint', name=name, type=kind)
        sub(node, 'parent', link=parent)
        sub(node, 'child', link=child)
        sub(node, 'origin', xyz=xyz, rpy='0 0 0')
        if kind != 'fixed':
            sub(node, 'axis', xyz=axis)
            sub(node, 'dynamics', damping='0.05', friction='0.01')
        return node

    # Navigation origin: midpoint of the four-wheel footprint, projected onto the floor.
    link('base_footprint', mass=0.001)
    link('base_link', mass=0.001)
    joint('base_link_mount', 'base_footprint', 'base_link', '-0.08 0 0.035')
    # Preserve the original top offset as a named reference frame.
    link('top_offset_link', mass=0.001)
    joint('top_offset_mount', 'base_link', 'top_offset_link', '0.18 -0.14 0.615')
    link('chassis', mass=6)
    # An open 300 x 400 x 600 mm frame; no solid side or bottom panels.
    for x_name, x in (('front', 0.14), ('rear', -0.14)):
        for y_name, y in (('left', 0.19), ('right', -0.19)):
            name = f'frame_post_{x_name}_{y_name}'
            link(name, 'box', '0.02 0.02 0.58', 0.08, '0.16 0.22 0.28 1')
            joint(name+'_mount', 'chassis', name, f'{x} {y} 0')
    for level, z in (('lower', -0.29), ('upper', 0.29)):
        for side, y in (('left', 0.19), ('right', -0.19)):
            name = f'frame_rail_{level}_{side}'
            link(name, 'box', '0.30 0.02 0.02', 0.06, '0.16 0.22 0.28 1')
            joint(name+'_mount', 'chassis', name, f'0 {y} {z}')
        for side, x in (('front', 0.14), ('rear', -0.14)):
            name = f'frame_rail_{level}_{side}'
            link(name, 'box', '0.02 0.40 0.02', 0.06, '0.16 0.22 0.28 1')
            joint(name+'_mount', 'chassis', name, f'{x} 0 {z}')
    # Crossbars support the arm and the low-mounted sensors without closing the frame.
    for name, y, z in (('arm_crossbar', 0.12, 0.29), ('sensor_crossbar', 0.0, -0.21)):
        link(name, 'box', '0.30 0.025 0.02', 0.08, '0.16 0.22 0.28 1')
        joint(name+'_mount', 'chassis', name, f'0 {y} {z}')
    # Place 12 kg of the 18 kg chassis mass low, as batteries and drive hardware.
    link('lower_ballast', mass=12)
    joint('ballast_mount', 'chassis', 'lower_ballast', '0 0 -0.20')
    joint('chassis_mount', 'base_link', 'chassis', '0.08 0 0.315')
    joint('arm_mount', 'chassis', 'arm_base_link', '0 0.12 0.3024')
    link('lidar_link', 'cylinder', '', 0.15, '0.03 0.03 0.03 1')
    joint('lidar_mount', 'chassis', 'lidar_link', '0 0 -0.20')
    link('imu_link', 'box', '0.03 0.03 0.02', 0.03, '0.1 0.7 0.8 1')
    joint('imu_mount', 'chassis', 'imu_link', '0 0 -0.16')
    # Four independently rotating wheels, driven in left/right pairs (skid steer).
    for axle, x in (('front', 0.11), ('rear', -0.11)):
        for side, y in (('left', 0.1875), ('right', -0.1875)):
            name = f'{axle}_{side}_wheel'
            link(name, 'cylinder', '', 0.25, '0.04 0.04 0.04 1', '1.57079632679 0 0')
            joint(name+'_joint', 'chassis', name, f'{x} {y} -0.315', 'continuous')
    link('camera_mast', 'box', '0.025 0.025 0.4', 0.4, '0.5 0.53 0.56 1')
    joint('mast_mount', 'chassis', 'camera_mast', '-0.1375 0 0.5')
    link('depth_camera_link', 'box', '0.03 0.09 0.025', 0.08, '0.08 0.08 0.08 1')
    joint('depth_camera_mount', 'chassis', 'depth_camera_link', '-0.1175 0 0.7')
    link('wrist_camera_link', 'box', '0.025 0.035 0.02', 0.025, '0.08 0.08 0.08 1')
    joint('wrist_camera_mount', 'gripper_link', 'wrist_camera_link', '0 0 0.045')
    ET.indent(robot)
    ET.ElementTree(robot).write(ROOT / 'mobile_so101.urdf', encoding='utf-8', xml_declaration=True)


def build_scene():
    build_urdf()
    model = mj.MjModel.from_xml_path(str(ROOT / 'mobile_so101.urdf'))
    mj.mj_saveLastXML(str(ROOT / 'assets/compiled_robot.xml'), model)
    scene = ET.parse(ROOT / 'assets/compiled_robot.xml').getroot()
    scene.find('compiler').set('meshdir', 'meshes')
    sub(scene, 'option', timestep='0.002', integrator='implicitfast')
    world = scene.find('worldbody')
    children = list(world)
    for node in children: world.remove(node)
    # Top surface is 650 mm above ground; chassis underside is 50 mm.
    base = sub(world, 'body', name='mobile_base', pos='0.08 0 0')
    sub(base, 'freejoint', name='mobile_free_joint')
    for node in children: base.append(node)
    sub(world, 'geom', name='floor', type='plane', size='5 5 0.1', rgba='0.65 0.7 0.72 1', friction='1 0.01 0.001')
    visual = scene.find('visual')
    if visual is None:
        visual = sub(scene, 'visual')
    headlight = visual.find('headlight')
    if headlight is None:
        headlight = sub(visual, 'headlight')
    headlight.attrib.update(ambient='0.4 0.4 0.4', diffuse='0.65 0.65 0.65', specular='0.15 0.15 0.15')
    sub(world, 'light', name='key_light', pos='0 -1 4', dir='0 0 -1',
        directional='true', diffuse='0.7 0.7 0.7', ambient='0.18 0.18 0.18',
        specular='0.15 0.15 0.15')
    sub(world, 'light', name='fill_light', pos='2 2 3', dir='-0.4 -0.4 -1',
        directional='true', diffuse='0.45 0.45 0.45', castshadow='false')
    # Two fixed desks, 1200 x 600 mm, with their upper surfaces at 750 mm.
    for index, (x, y) in enumerate(((1.25, 0.9), (1.25, -0.9)), start=1):
        desk = sub(world, 'body', name=f'desk_{index}', pos=f'{x} {y} 0')
        sub(desk, 'geom', name=f'desk_{index}_top', type='box',
            pos='0 0 0.725', size='0.6 0.3 0.025', rgba='0.65 0.42 0.22 1',
            friction='0.8 0.01 0.001')
        for leg_index, (lx, ly) in enumerate(((-0.53, -0.23), (-0.53, 0.23), (0.53, -0.23), (0.53, 0.23))):
            sub(desk, 'geom', name=f'desk_{index}_leg_{leg_index}', type='box',
                pos=f'{lx} {ly} 0.35', size='0.025 0.025 0.35', rgba='0.25 0.28 0.31 1')
    for link_name, cam_name in [('depth_camera_link', 'depth_camera'), ('wrist_camera_link', 'wrist_camera')]:
        body = scene.find(f".//body[@name='{link_name}']")
        sub(body, 'camera', name=cam_name, pos='0.016 0 0', xyaxes='0 -1 0 0 0 1', fovy='65')
    # MuJoCo rangefinder casts along each site's local +Z axis.
    sensor = scene.find('sensor')
    if sensor is None:
        sensor = sub(scene, 'sensor')
    lidar = scene.find(".//body[@name='lidar_link']")
    ray_count = 120
    for index in range(ray_count):
        angle = -math.pi + index * (2 * math.pi / ray_count)
        half = angle / 2
        tilt = math.pi / 4
        quat = (math.cos(half)*math.cos(tilt), -math.sin(half)*math.sin(tilt),
                math.cos(half)*math.sin(tilt), math.sin(half)*math.cos(tilt))
        site_name = f'lidar_ray_{index:03d}'
        sub(lidar, 'site', name=site_name, pos='0 0 0.014',
            quat=' '.join(map(str, quat)), size='0.001', rgba='0 0 0 0')
        sub(sensor, 'rangefinder', name=site_name, site=site_name, cutoff='8')
    imu = scene.find(".//body[@name='imu_link']")
    sub(imu, 'site', name='imu_site', size='0.005', rgba='0 0 0 0')
    sub(sensor, 'gyro', name='imu_gyro', site='imu_site')
    sub(sensor, 'accelerometer', name='imu_accel', site='imu_site')
    actuator = sub(scene, 'actuator')
    for j in scene.findall('.//joint'):
        name = j.get('name', '')
        if name in ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'):
            j.set('damping', '1')
            sub(actuator, 'position', name=name+'_servo', joint=name, kp='80', kv='4', forcerange='-2.94 2.94')
    for axle in ('front', 'rear'):
        for side in ('left', 'right'):
            name = f'{axle}_{side}_drive'
            sub(actuator, 'velocity', name=name, joint=f'{axle}_{side}_wheel_joint',
                kv='0.5', forcerange='-2 2')
    ET.indent(scene)
    path = ROOT / 'assets/scene.xml'
    ET.ElementTree(scene).write(path, encoding='utf-8', xml_declaration=True)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=5)
    parser.add_argument('--snapshot', type=Path)
    args = parser.parse_args()
    model = mj.MjModel.from_xml_path(str(build_scene()))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    print(f'Loaded mobile SO101: {model.nq} qpos, {model.nu} actuators, {model.ncam} cameras')
    if args.headless:
        for _ in range(round(args.seconds/model.opt.timestep)):
            mj.mj_step(model, data)
        assert np.isfinite(data.qpos).all()
        assert -0.02 < data.qpos[2] < 0.05, f'Base fell: {data.qpos[:3]}'
        print(f'Simulation OK: t={data.time:.2f}s, base xyz={data.qpos[:3]}')
        if args.snapshot:
            import PIL.Image
            with mj.Renderer(model, height=480, width=640) as renderer:
                camera = mj.MjvCamera()
                camera.lookat[:] = [0.7, 0, 0.4]
                camera.distance, camera.azimuth, camera.elevation = 4.5, 135, -30
                renderer.update_scene(data, camera)
                PIL.Image.fromarray(renderer.render()).save(args.snapshot)
        return
    run_glfw(model, data)


def run_glfw(model, data, step_callback=None):
    from mujoco.glfw import glfw

    if not glfw.init():
        raise RuntimeError('GLFW initialization failed; check DISPLAY or use --headless.')
    window = None
    context = None
    scene = None
    try:
        window = glfw.create_window(1280, 800, 'SO101 Mobile Robot | Two Desks', None, None)
        if window is None:
            raise RuntimeError('GLFW could not create a window.')
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        camera = mj.MjvCamera()
        mj.mjv_defaultCamera(camera)
        camera.lookat[:] = [0.7, 0, 0.4]
        camera.distance, camera.azimuth, camera.elevation = 4.5, 135, -30
        options = mj.MjvOption()
        scene = mj.MjvScene(model, maxgeom=10000)
        context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150.value)
        paused = False
        previous_cursor = glfw.get_cursor_pos(window)

        def key_callback(win, key, scancode, action, mods):
            nonlocal paused
            if action != glfw.PRESS:
                return
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(win, True)
            elif key == glfw.KEY_SPACE:
                paused = not paused
            elif key == glfw.KEY_BACKSPACE:
                mj.mj_resetData(model, data)
                mj.mj_forward(model, data)

        def cursor_callback(win, x, y):
            nonlocal previous_cursor
            dx, dy = x - previous_cursor[0], y - previous_cursor[1]
            previous_cursor = (x, y)
            left = glfw.get_mouse_button(win, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
            right = glfw.get_mouse_button(win, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS
            middle = glfw.get_mouse_button(win, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS
            if not (left or right or middle):
                return
            shift = (glfw.get_key(win, glfw.KEY_LEFT_SHIFT) == glfw.PRESS or
                     glfw.get_key(win, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS)
            if right:
                action = mj.mjtMouse.mjMOUSE_MOVE_H if shift else mj.mjtMouse.mjMOUSE_MOVE_V
            elif left:
                action = mj.mjtMouse.mjMOUSE_ROTATE_H if shift else mj.mjtMouse.mjMOUSE_ROTATE_V
            else:
                action = mj.mjtMouse.mjMOUSE_ZOOM
            height = max(1, glfw.get_window_size(win)[1])
            mj.mjv_moveCamera(model, action, dx / height, dy / height, scene, camera)

        def scroll_callback(win, xoffset, yoffset):
            mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * yoffset, scene, camera)

        glfw.set_key_callback(window, key_callback)
        glfw.set_cursor_pos_callback(window, cursor_callback)
        glfw.set_scroll_callback(window, scroll_callback)
        print('GLFW: drag left=rotate, right=pan, wheel=zoom, Space=pause, Backspace=reset, Esc=exit', flush=True)
        previous_time = time.monotonic()
        accumulator = 0.0
        while not glfw.window_should_close(window):
            now = time.monotonic()
            elapsed = min(now - previous_time, 0.1)
            previous_time = now
            glfw.poll_events()
            if not paused:
                accumulator += elapsed
                while accumulator >= model.opt.timestep:
                    if step_callback is not None:
                        step_callback()
                    mj.mj_step(model, data)
                    accumulator -= model.opt.timestep
            else:
                accumulator = 0.0
            width, height = glfw.get_framebuffer_size(window)
            if width > 0 and height > 0:
                viewport = mj.MjrRect(0, 0, width, height)
                mj.mjv_updateScene(model, data, options, None, camera, mj.mjtCatBit.mjCAT_ALL.value, scene)
                mj.mjr_render(viewport, scene, context)
                glfw.swap_buffers(window)
            else:
                time.sleep(0.01)
    finally:
        if context is not None:
            context.free()
        if scene is not None:
            scene.free()
        if window is not None:
            glfw.destroy_window(window)
        glfw.terminate()

if __name__ == '__main__':
    main()
