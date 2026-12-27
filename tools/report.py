#!/usr/bin/env python3
"""Build the design report and append user-provided verification captures."""
import math
from pathlib import Path
import re

import cairo

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'docs/evidence'
URL = 'https://github.com/allgoodnow/ros301e-autonomous-vacuum/tree/hw2'
W, H = 595, 842
BG, PANEL, INK, SOFT = '282828', '353432', 'fbf1c7', 'd5c4a1'
GOLD, AQUA, BLUE, RED, LINE = 'fabd2f', '8ec07c', '83a598', 'fe8019', '665c54'


def color(code):
    c.set_source_rgb(*(int(code[i:i+2], 16)/255 for i in (0, 2, 4)))


def rect(x, y, w, h, fill):
    color(fill)
    c.rectangle(x, y, w, h)
    c.fill()


def line(x, y, xx, yy, ink=LINE, width=1):
    c.set_line_width(width)
    color(ink)
    c.move_to(x, y)
    c.line_to(xx, yy)
    c.stroke()


def arrow(x, y, xx, yy, ink=AQUA):
    line(x, y, xx, yy, ink, 1.4)
    theta = math.atan2(yy-y, xx-x)
    for offset in (-0.49, 0.49):
        line(xx, yy, xx-6*math.cos(theta+offset), yy-6*math.sin(theta+offset), ink, 1.4)


def font(size, bold=False, mono=False):
    c.select_font_face('DejaVu Sans Mono' if mono else 'DejaVu Sans', 0, int(bold))
    c.set_font_size(size)


def text(x, y, value, size=11, ink=INK, bold=False, mono=False, center=False, limit=None):
    font(size, bold, mono)
    width = c.text_extents(value).x_advance
    if limit and width > limit:
        font(size * limit/width, bold, mono)
        width = c.text_extents(value).x_advance
    color(ink)
    c.move_to(x-width/2 if center else x, y)
    c.show_text(value)


def paragraph(y, body, x=36, width=523, size=11, step=16):
    font(size)
    row = ''
    for word in body.split():
        candidate = (row + ' ' + word).strip()
        if row and c.text_extents(candidate).x_advance > width:
            text(x, y, row, size, SOFT)
            y += step
            row = ''
        row = (row+' '+word).strip()
    text(x, y, row, size, SOFT)
    return y + step


def page(number, label, title):
    rect(0, 0, W, H, BG)
    rect(36, 33, 20, 4, GOLD)
    text(65, 38, 'ROS 301E    /    HW II     •     '+label.upper(), 9, GOLD, True, True)
    text(36, 82, title, 25, INK, True, limit=525)
    line(36, 797, 559, 797)
    text(36, 817, 'Sarp Sonal    /    Programming Techniques for Robotics', 9, SOFT)
    text(531, 817, f'{number:02d}', 10, GOLD, True, True)


def heading(y, value):
    text(36, y, value, 14, GOLD, True)


def block(x, y, w, name, desc, ink=AQUA):
    rect(x, y, w, 53, PANEL)
    rect(x, y, w, 2, ink)
    text(x+w/2, y+22, name, 11, ink, True, True, True, w-12)
    text(x+w/2, y+40, desc, 9.5, INK, center=True, limit=w-12)


def architecture():
    page(1, 'System architecture', 'Autonomous home vacuum')
    paragraph(110, 'The keyboard drives a wheel-free vacuum in Gazebo Harmonic. A ROS 2 Jazzy bridge carries commands into the simulation and returns sensor data, pose and simulation time.')
    heading(169, 'Command and measurement paths')
    block(36, 192, 145, 'Keyboard', 'teleop_twist_keyboard', GOLD)
    block(225, 192, 145, 'ROS → Gazebo', 'Twist on /cmd_vel', GOLD)
    block(414, 192, 145, 'Gazebo Sim', 'VelocityControl', GOLD)
    arrow(181, 219, 225, 219, GOLD)
    arrow(370, 219, 414, 219, GOLD)
    arrow(486, 245, 486, 286)
    block(414, 286, 145, 'Simulation', 'Lidar, camera, odometry')
    block(225, 286, 145, 'Gazebo → ROS', 'ros_gz_bridge')
    arrow(414, 313, 370, 313)
    block(36, 286, 145, 'RViz2', 'Robot, scan and image')
    arrow(225, 313, 181, 313)
    arrow(297, 339, 297, 390)
    text(307, 367, '/odom', 9, AQUA, mono=True)
    block(225, 390, 145, 'odom_tf_broadcaster', 'Dynamic pose on /tf', BLUE)
    line(225, 416, 108, 416, BLUE, 1.4)
    arrow(108, 416, 108, 339, BLUE)
    text(119, 382, '/tf', 9, BLUE, mono=True)
    block(414, 390, 145, 'robot_state_publisher', 'URDF and /tf_static', BLUE)
    line(486, 443, 486, 467, BLUE, 1.4)
    line(486, 467, 61, 467, BLUE, 1.4)
    arrow(61, 467, 61, 339, BLUE)
    text(139, 460, '/robot_description  +  /tf_static', 9, BLUE, mono=True)
    paragraph(495, 'The spawner reads /robot_description and inserts the model at (10, −5, 0.5) m in a world with a ground plane and a directional light. All live ROS nodes use /clock from Gazebo.')
    heading(558, 'HW I nodes and interfaces')
    paragraph(582, 'The hardware driver publishes /vacuum/status at 1 Hz. The map loader handles /vacuum/set_floor_level using smart_vacuum_interfaces/srv/SetFloorLevel. The task manager exposes /vacuum/run_task and coordinates docking, coverage, mapping and motion.')
    paragraph(655, 'The original grid simulation keeps its own /vacuum/navigation/cmd_vel and /vacuum/sensors topics. Its TF publishers use /vacuum/grid/tf so that a floor change cannot give the Gazebo base a second parent in RViz.')
    rect(36, 728, 523, 49, PANEL)
    text(47, 747, 'SOURCE CODE     /     BRANCH  hw2', 9, GOLD, True, True)
    c.tag_begin(cairo.TAG_LINK, f"uri='{URL}'")
    text(47, 765, URL, 10, AQUA, mono=True)
    c.tag_end(cairo.TAG_LINK)
    c.show_page()


def model():
    page(2, 'Robot description', 'Geometry and coordinate frames')
    paragraph(110, 'The model in vacuum.urdf.xacro uses SI units. Each solid has matching visual and collision geometry. A massless footprint defines the floor reference, and the optional optical frame defines the camera axes.')
    heading(183, 'TF tree')
    block(36, 207, 131, 'odom', 'Fixed reference', GOLD)
    block(231, 207, 140, 'base_footprint', 'Floor projection', GOLD)
    block(428, 207, 131, 'base_link', 'Body center')
    arrow(167, 234, 231, 234, GOLD)
    text(199, 222, '/tf', 9, GOLD, mono=True, center=True)
    arrow(371, 234, 428, 234)
    text(400, 222, '+45 mm', 8.7, AQUA, center=True)
    line(493, 260, 493, 283, AQUA, 1.4)
    line(493, 283, 301, 283, AQUA, 1.4)
    arrow(493, 283, 493, 320)
    arrow(301, 283, 301, 320)
    text(503, 305, 'z +65', 9, AQUA, mono=True)
    text(311, 305, 'x +180', 9, AQUA, mono=True)
    block(428, 320, 131, 'laser_link', 'Scanner center')
    block(231, 320, 140, 'camera_link', 'Camera center')
    block(36, 320, 147, 'camera_optical_link', 'Optical axes')
    arrow(231, 346, 183, 346)
    text(207, 335, 'RPY', 9, AQUA, mono=True, center=True)
    text(36, 396, 'Gold indicates dynamic TF. Green indicates fixed joints. Distances are in millimeters.', 10, SOFT)
    paragraph(425, 'The body center is half the body height above the floor. The laser offset adds half of each cylinder height. The camera center lies one body radius plus half its depth ahead of the base. A roll and yaw of −π/2 with zero pitch orient the optical frame with z forward, x right and y down.')
    heading(518, 'Solid geometry and inertia')
    for i, row in enumerate([
        ('Part', 'Geometry in meters', 'Mass (kg)', 'Ixx, Iyy, Izz (kg·m²)'),
        ('Body', 'r 0.17, h 0.09', '3.00', '0.0237, 0.0237, 0.04335'),
        ('Laser', 'r 0.035, h 0.04', '0.10', '(4.396, 4.396, 6.125) × 10⁻⁵'),
        ('Camera', '0.02 × 0.05 × 0.03', '0.05', '(1.417, 0.542, 1.208) × 10⁻⁵'),
    ]):
        y = 536+i*28
        if i % 2 == 0:
            rect(36, y, 523, 28, PANEL)
        for xx, value in zip((44, 123, 272, 366), row):
            text(xx, y+18, value, 10, AQUA if i == 0 else INK, i == 0)
    paragraph(679, 'Both macros evaluate the inertia tensor about the center of mass. Symmetry makes the products of inertia zero. For a cylinder aligned with z, Ixx = Iyy = m(3r² + h²)/12 and Izz = mr²/2. For a box, Ixx = m(y² + z²)/12. Cycling the axes gives Iyy and Izz.')
    paragraph(753, 'Setting use_camera to false removes the camera body, optical frame, both joints, the sensor, its bridge routes and the image display.')
    c.show_page()


def simulation():
    page(3, 'Simulation and ROS 2', 'Motion, sensors and timing')
    heading(128, 'Direct control of the body')
    paragraph(154, 'The Gazebo extensions in vacuum.gazebo.xacro set low contact friction and apply the Twist command to the rigid model. VelocityControl takes forward and lateral speeds in the body frame together with a yaw rate. OdometryPublisher reports planar pose and twist at 50 Hz.')
    rect(36, 225, 523, 65, PANEL)
    text(49, 249, 'Translation     i / ,     ±x       Shift + j / l     ±y', 11, AQUA, True, True)
    text(49, 273, 'Rotation        j / l     ±yaw     k                 stop', 11, AQUA, True, True)
    paragraph(316, 'The launch defaults are 0.2 m/s and 0.8 rad/s. With speed set to 0.3 and turn to 1.2, a left strafe requests +0.3 m/s on linear.y with no yaw. A right turn requests −1.2 rad/s on angular.z with zero translation. The odometry twist provides the simulated response.')
    heading(394, 'Sensor measurements')
    text(36, 423, '01    /scan', 11, AQUA, True, True)
    paragraph(444, 'The GPU lidar produces 360 samples over a full revolution at 10 Hz. Its valid interval is 0.12–8.0 m. The scan plane sits 0.110 m above the footprint. An obstacle must intersect that plane to produce a return.')
    text(36, 514, '02    /camera/image_raw   +   /camera/camera_info', 11, AQUA, True, True)
    paragraph(535, 'The forward camera renders 640 × 480 RGB images at 15 Hz with a horizontal field of view of 1.047 rad. Both messages refer to camera_optical_link. An object beside the vacuum can appear in the scan while remaining outside the image.')
    heading(613, 'Pose and replay')
    paragraph(638, 'The broadcaster copies the pose and timestamp from each /odom message. The fixed laser mount adds 0.110 m vertically without rotation. In planar motion, the odom-to-laser transform therefore has the same x, y and yaw as the footprint, even after a turn.')
    paragraph(710, 'During replay, the bag supplies /scan, /odom, /tf and /cmd_vel. The player generates /clock. The replay launch keeps robot_state_publisher and RViz running with odom as the fixed reference, so the static sensor mounts are available without Gazebo.')
    c.show_page()


def evidence():
    media = []
    captures = sorted(p for p in EVIDENCE.glob('V[1-5]*.png') if p.is_file())
    for number, path in enumerate(captures, 4):
        section = int(path.name[1])
        title = ['Sensors in Gazebo and RViz', 'TF tree and robot poses', 'Keyboard teleoperation',
                 'System graph and rates', 'Recorded motion in RViz'][section-1]
        page(number, f'Verification V{section}', title)
        image = cairo.ImageSurface.create_from_png(str(path))
        w, h = image.get_width(), image.get_height()
        scale = min(523/w, 500/h)
        c.save()
        c.translate((W-w*scale)/2, 115)
        c.scale(scale, scale)
        c.set_source_surface(image)
        c.paint()
        c.restore()
        caption = path.with_suffix('.txt')
        body = caption.read_text().strip() if caption.exists() else path.stem
        if paragraph(145+h*scale, body) > 797:
            raise ValueError(f'Caption too long for one page: {caption}')
        media.append(f'![{title}](<{path.relative_to(ROOT)}>)\n\n{body}')
        c.show_page()
    video = EVIDENCE/'video.txt'
    if video.exists():
        url = video.read_text().strip()
        if not url.startswith(('https://', 'http://')):
            raise ValueError('Expected a video URL')
        media.insert(0, f'[Watch the screencast]({url})')
    elif (EVIDENCE/'demo.mp4').is_file():
        media.insert(0, '[Watch the screencast](docs/evidence/demo.mp4)')
    if media:
        readme = ROOT/'README.md'
        content = re.sub('<!-- evidence:start -->.*?<!-- evidence:end -->',
                         lambda _: '<!-- evidence:start -->\n'+'\n\n'.join(media)+'\n<!-- evidence:end -->',
                         readme.read_text(), flags=re.S)
        readme.write_text(content)


if __name__ == '__main__':
    pdf = cairo.PDFSurface(str(ROOT/'ROS301E_HW2.pdf'), W, H)
    pdf.set_metadata(cairo.PDF_METADATA_TITLE, 'ROS 301E HW II | Autonomous home vacuum')
    pdf.set_metadata(cairo.PDF_METADATA_AUTHOR, 'Sarp Sonal')
    c = cairo.Context(pdf)
    architecture()
    model()
    simulation()
    evidence()
    pdf.finish()
