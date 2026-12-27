#!/usr/bin/env python3
"""Build a landscape report and insert genuine, named screenshots when available."""
from pathlib import Path
import math
import re
import cairo

ROOT = Path(__file__).resolve().parents[1]
E = ROOT/'docs/evidence'
URL = 'https://github.com/allgoodnow/ros301e-autonomous-vacuum/tree/hw2'
W, H = 841.89, 595.28
L, R = 51, W-51
BLACK = (0, 0, 0)
RED = (1, 0, 0)
TITLES = ['Sensors in Gazebo and RViz2', 'TF tree and robot poses', 'Keyboard teleoperation',
          'System graph and rates', 'Recording and replay without Gazebo']
EXPECTED = {
 'V1-01':'The box gives a straight corner in the scan. The cylinder and sphere give two curved sections.',
 'V1-02':'The scan changed after I moved the objects. The camera still shows only the floor and sky.',
 'V2-01':'TF tree from view_frames. Odometry updates at 50 Hz.',
 'V2-02':'Initial pose of laser_link in odom.',
 'V2-03':'Second pose after driving and turning.',
 'V3-01':'Keyboard parameters at launch.',
 'V3-02':'Twist messages for all six motions.',
 'V3-03':'Forward (i).', 'V3-04':'Backward (comma).', 'V3-05':'Left (Shift + j).',
 'V3-06':'Right (Shift + l).', 'V3-07':'Turn left (j).', 'V3-08':'Turn right (l).',
 'V3-09':'The rqt_plot window captured about one second at the end of the test.',
 'V3-10':'Velocity comparison from the separate V5 recording. The measured speeds follow the commands.',
 'V4-01':'System graph from rqt_graph with Nodes/Topics (all) selected.',
 'V5-01':'First playback view. The box appears below the robot in the scan.',
 'V5-02':'Second playback view. The box is now to the left of the robot.',
}
page_no = 0
fig_no = 0


def font(size, bold=False, mono=False, italic=False):
    c.select_font_face('Liberation Mono' if mono else 'Liberation Serif',
                       cairo.FONT_SLANT_ITALIC if italic else 0, int(bold))
    c.set_font_size(size)


def txt(x, y, s, size=12.5, bold=False, mono=False, center=False, color=BLACK, italic=False):
    font(size, bold, mono, italic)
    width = c.text_extents(s).x_advance
    start = x-width/2 if center else x
    if start < L-2 or start+width > R+2 or y > H-14:
        raise ValueError(f'Text outside page {page_no}: {s}')
    c.set_source_rgb(*color)
    c.move_to(start, y)
    c.show_text(s)
    return start+width


def line(*points, arrow=False):
    c.set_source_rgb(*BLACK)
    c.set_line_width(0.85)
    c.move_to(*points[0])
    for point in points[1:]:
        c.line_to(*point)
    c.stroke()
    if arrow:
        (a, b), (x, y) = points[-2:]
        angle = math.atan2(y-b, x-a)
        c.move_to(x, y)
        for t in (-0.43, 0.43):
            c.line_to(x-5*math.cos(angle+t), y-5*math.sin(angle+t))
        c.fill()


def box(x, y, width, name, size=12):
    c.set_source_rgb(*BLACK)
    c.rectangle(x-width/2, y-11, width, 22)
    c.stroke()
    txt(x, y+4, name, size, True, center=True)


def para(y, body, lead='', size=12.5, italic=False, step=16):
    x = txt(L, y, lead+'  ', size, not italic, italic=italic) if lead else L
    font(size)
    row = ''
    for word in body.split():
        trial = (row+' '+word).strip()
        if row and c.text_extents(trial).x_advance > R-x:
            txt(x, y, row, size)
            x, y, row = L, y+step, word
        else:
            row = trial
    txt(x, y, row, size)
    return y+step+6


def caption(y, body):
    global fig_no
    fig_no += 1
    return para(y, body, f'Figure {fig_no}.', 11, True, 14)


def page(title=None):
    global page_no
    if page_no:
        c.show_page()
    page_no += 1
    c.set_source_rgb(1, 1, 1)
    c.paint()
    c.set_line_width(0.85)
    txt(W/2, 574, str(page_no), 12, center=True)
    if title:
        txt(L, 51, title, 19, True)


def heading(y, title):
    txt(L, y, title, 15, True)
    return y+19


def verify(y, n, suffix=''):
    x = txt(L, y, f'V{n}  ', 15, True, color=RED)
    txt(x, y, TITLES[n-1]+suffix, 15, True)
    return y+21


def shell(y, *commands):
    for cmd in commands:
        txt(L, y, cmd, 9.5, mono=True)
        y += 12
    return y+6


def first():
    page()
    txt(L, 45, 'ROS 301E       Programming Techniques for Robotics          Homework II', 12)
    txt(L, 75, 'Autonomous Home Vacuum Cleaner', 24, True)
    txt(L, 100, 'Name and Surname: Sarp Sonal         Student number: 040240609          27 December 2026', 12)
    para(120, 'I added a Gazebo model, a lidar and a camera to my HW I vacuum cleaner. I controlled the robot with the keyboard and checked the sensor data in RViz2.')
    heading(163, 'System architecture')
    box(127, 205, 146, 'teleop_twist_keyboard')
    box(414, 205, 141, 'ros_gz_bridge')
    box(709, 205, 143, 'Gazebo Sim')
    line((200, 205), (343.5, 205), arrow=True)
    txt(271, 197, '/cmd_vel', 11, center=True)
    line((484.5, 200), (637.5, 200), arrow=True)
    txt(561, 192, 'Twist', 11, center=True)
    line((637.5, 211), (484.5, 211), arrow=True)
    txt(561, 226, 'sensors, pose and clock', 10.5, center=True)
    box(127, 282, 146, 'RViz2')
    box(414, 282, 157, 'odom_tf_broadcaster')
    box(709, 282, 143, 'ros_gz_sim create')
    line((414, 216), (414, 271), arrow=True)
    txt(438, 249, '/odom', 11, center=True)
    line((365, 216), (365, 237), (127, 237), (127, 271), arrow=True)
    txt(243, 231, '/scan and /camera/image_raw', 10.5, center=True)
    line((335.5, 282), (200, 282), arrow=True)
    txt(268, 275, '/tf', 11, center=True)
    line((709, 271), (709, 216), arrow=True)
    txt(733, 248, 'spawn', 11, center=True)
    box(414, 340, 157, 'robot_state_publisher')
    line((335.5, 340), (127, 340), (127, 293), arrow=True)
    txt(231, 333, '/tf_static and /robot_description', 10.5, center=True)
    line((492.5, 340), (709, 340), (709, 293), arrow=True)
    txt(598, 333, '/robot_description', 11, center=True)
    caption(373, 'The bridge sends velocity commands to Gazebo and returns measurements to ROS. The broadcaster converts odometry into a moving frame. The state publisher supplies the fixed joints. All live ROS nodes use the simulation clock.')
    para(416, 'I used ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04. I ran the following commands in the HW I workspace on the hw2 branch.')
    shell(454, 'colcon build --build-base build/hw2 --install-base install/hw2 --packages-up-to smart_vacuum_gazebo',
          'source install/hw2/setup.bash', 'ros2 launch smart_vacuum_gazebo sim.launch.py speed:=0.3 turn:=1.2')
    x = txt(L, 510, 'Source code and README: ', 12.5)
    c.tag_begin(cairo.TAG_LINK, f"uri='{URL}'")
    end = txt(x, 510, URL, 12.5, color=(0, 0, 1))
    c.set_line_width(0.55)
    c.move_to(x, 511.5)
    c.line_to(end, 511.5)
    c.stroke()
    c.tag_end(cairo.TAG_LINK)
    c.set_line_width(0.85)


def implementation():
    page('Implementation')
    y = para(76, 'I kept the HW I packages and added smart_vacuum_gazebo for the simulation and smart_vacuum_interfaces for the floor service.')
    y = heading(y+3, 'Robot description')
    y = para(y, 'I used Xacro properties for the dimensions and masses in vacuum.urdf.xacro. The body is a 3 kg cylinder with a radius of 0.17 m and a height of 0.09 m. The lidar sits 0.065 m above the body center.', 'Body and laser.')
    y = para(y, 'I placed the camera 0.18 m in front of base_link. The optical frame has a roll and yaw of −π/2. Setting use_camera to false removes the camera, its frames and its topics.', 'Camera.')
    y = para(y, 'I used the same geometry for the visual and collision models. Two macros calculate the inertia of a cylinder and a box. For the cylinder, Ixx = Iyy = m(3r² + h²)/12 and Izz = mr²/2. For the box, Ixx = m(y² + z²)/12, with the other axes calculated in the same way.', 'Inertia.')
    y = heading(y+3, 'Gazebo and ROS 2')
    y = para(y, 'I spawned the robot at (10, −5, 0.5) m in empty.sdf. In vacuum.gazebo.xacro I set friction to zero. VelocityControl applies linear.x, linear.y and angular.z directly, so the robot can move sideways without turning.', 'Motion.')
    y = para(y, 'The lidar takes 360 samples per scan at 10 Hz over a range of 0.12 to 8 m. The camera publishes 640 × 480 RGB images at 15 Hz. OdometryPublisher reports pose and velocity at 50 Hz.', 'Measurements.')
    y = para(y, 'I used bridge.yaml to send /cmd_vel to Gazebo and receive /clock, /scan, /odom, /camera/image_raw and /camera/camera_info in ROS.', 'Bridge.')
    assert y < 565, y


def frames():
    page('Coordinate frames and launch configuration')
    heading(79, 'TF tree')
    box(89, 137, 72, 'odom')
    box(269, 137, 114, 'base_footprint')
    box(464, 137, 96, 'base_link')
    box(702, 107, 118, 'laser_link')
    box(612, 177, 96, 'camera_link')
    box(729, 222, 121, 'camera_optical_link', 11.5)
    line((125, 137), (212, 137), arrow=True)
    txt(168, 129, '/tf', 11, center=True)
    line((326, 137), (416, 137), arrow=True)
    txt(370, 129, 'z = 0.045 m', 11, center=True)
    line((512, 137), (533, 137), (533, 107), (643, 107), arrow=True)
    txt(586, 100, 'z = 0.065 m', 11, center=True)
    line((464, 148), (464, 177), (564, 177), arrow=True)
    txt(514, 170, 'x = 0.18 m', 11, center=True)
    line((612, 188), (612, 222), (668.5, 222), arrow=True)
    txt(527, 226, 'RPY = (−π/2, 0, −π/2)', 11, center=True)
    y = caption(254, 'The first edge changes with the robot pose. The four other edges are fixed joints on /tf_static. The optical frame is at the center of the camera housing.')
    y = para(y+2, 'My odom_tf_broadcaster copies the pose and timestamp from /odom to /tf. All nodes use simulation time. In RViz2 I set the fixed frame to odom and the view target to base_footprint.', 'Time and position.')
    y = heading(y+3, 'Starting the system')
    y = para(y, 'The launch file starts the nodes in Figure 1 and opens keyboard control in xterm. I changed speed from 0.2 to 0.3 m/s and turn from 0.8 to 1.2 rad/s. The camera and RViz2 are enabled by default.', 'sim.launch.py.')
    y = para(y, 'The driver publishes /vacuum/status at 1 Hz. The floor service and cleaning action still run. I kept the grid commands on /vacuum/navigation/cmd_vel and the grid transforms on /vacuum/grid/tf.', 'Homework I.')
    assert y < 565, y


def pic(key,x,y,w,h):
    global fig_no
    p=E/(key+'.png')
    image=cairo.ImageSurface.create_from_png(str(p))
    iw,ih=image.get_width(),image.get_height()
    scale=min(w/iw,h/ih)
    c.save()
    c.translate(x+(w-iw*scale)/2,y+(h-ih*scale)/2)
    c.scale(scale,scale)
    c.set_source_surface(image)
    c.paint()
    c.restore()
    fig_no+=1
    label=f'Figure {fig_no}. '+EXPECTED[key]
    size=11.5
    font(size,italic=True)
    while c.text_extents(label).x_advance > w and size>9:
        size-=.25
        font(size,italic=True)
    txt(x+w/2,y+h+16,label,size,center=True,italic=True)

def section(n,suffix=''):
    page()
    verify(43,n,suffix)

def captures():
    for i in [1,2]:
        section(1,'   /   '+('Initial positions' if i==1 else 'After moving the objects'))
        pic(f'V1-0{i}',L,64,R-L,403)
        if i==1:
            para(524,'I placed a box, a cylinder and a sphere around the robot. The yellow points in RViz2 show where the laser hits each object.')
        else:
            para(524,'The lidar covers 360° and the camera covers 60°. The objects stayed outside the camera view in these two screenshots.')
    section(2)
    pic('V2-01',L,65,328,405)
    pic('V2-02',408,69,380,138)
    pic('V2-03',408,250,380,138)
    for i,line_ in enumerate(['$ ros2 run tf2_ros tf2_echo odom laser_link','The x coordinate increased from 10.000 to 12.014 m.',
          'The y coordinate stayed at −5.000 m. Yaw changed from',
          '0° to −13.467°, so the robot turned to the right.',
          'The laser height stayed at 0.045 + 0.065 = 0.110 m.']):
        txt(408,442+i*20,line_,11 if not i else 12,mono=not i)
    section(3,'   /   Parameters and commands')
    pic('V3-01',L,72,340,66)
    pic('V3-02',440,70,348,208)
    txt(L,206,'I pressed k after each motion to stop the robot.',12)
    txt(L,228,'The first three columns are linear x, y and z.',12)
    txt(L,250,'The last three are angular x, y and z.',12)
    xs=(L+5,170,321,495,652)
    for i,row in enumerate([('Key','Motion','Linear x (m/s)','Linear y (m/s)','Angular z (rad/s)'),
                ('i','Forward','+0.3','0','0'),('Comma','Backward','−0.3','0','0'),
                ('Shift + j','Left','0','+0.3','0'),('Shift + l','Right','0','−0.3','0'),
                ('j','Turn left','0','0','+1.2'),('l','Turn right','0','0','−1.2')]):
        for x,v in zip(xs,row):txt(x,345+i*29,v,12.5,i==0)
    line((L,353),(R,353))
    line((L,532),(R,532))
    for k,title in [(3,'Linear motion'),(7,'Rotation')]:
        section(3,'   /   '+title)
        for j in range(4 if k==3 else 2):
            pic(f'V3-{k+j:02}',L+(j%2)*377,82+(j//2)*237,362,197)
        if k==7:
            para(338,'I used j and l to rotate in place. The sign of angular.z gives the direction of rotation.')
            pic('V3-09',L,363,R-L,168)
    section(3,'   /   Commanded and measured speeds')
    pic('V3-10',L,84,R-L,330)
    para(473,'I plotted the 14 commands and 1,946 odometry samples from hw2_run using their recording times. Each command stays active until the next one.')
    para(522,'The forward speed reached 0.3 m/s. The lateral speed reached ±0.3 m/s and the yaw rate reached ±1.2 rad/s. This run did not include reverse motion.')
    section(4)
    pic('V4-01',L,55,R-L,379)
    txt(L,478,'Gazebo',12.5,True)
    txt(146,478,'The upper branch connects /vacuum_bridge to /cmd_vel, /scan and /odom.',12)
    txt(L,499,'RViz2',12.5,True)
    txt(146,499,'RViz2 uses /tf and /scan. The active filters hide its node in this view.',12)
    txt(L,520,'My nodes',12.5,True)
    txt(146,520,'I added /odom_tf_broadcaster above. The lower graph contains the six HW I nodes.',12)
    txt(L,541,'Rates',12.5,True)
    txt(146,541,'The bag contains 389 scans and 1,946 odometry messages in 38.9 s, about 10 Hz and 50 Hz.',12)
    for i in [1,2]:
        section(5,'   /   '+('First view' if i==1 else 'Second view'))
        pic(f'V5-0{i}',L,62,R-L,391)
        if i==1:
            shell(505,'ros2 bag record -o hw2_run /scan /odom /tf /cmd_vel')
            para(531,'I drove for 38.9 s and recorded 4,296 messages. I stopped the recording and closed Gazebo before playback.')
        else:
            shell(498,'ros2 launch smart_vacuum_gazebo sim.launch.py replay:=true','ros2 bag play hw2_run --clock --loop')
            para(540,'I kept the fixed frame at odom. RViz2 follows the robot, so the scan moves around it as the recorded pose changes.')

def readme():
    media=[]
    for key,label in EXPECTED.items():
        media.append(f'![{key}](docs/evidence/{key}.png)\n\n{label}')
    if (E/'video.txt').exists():
        media.insert(0,'[Watch the screencast]('+(E/'video.txt').read_text().strip()+')')
    elif (E/'demo.mp4').exists():
        media.insert(0,'[Watch the screencast](docs/evidence/demo.mp4)')
    else:
        media.insert(0,'Screencast pending. The V1 screenshots show the laser returns. The objects are outside the camera view.')
    path=ROOT/'README.md'
    path.write_text(re.sub('<!-- evidence:start -->.*?<!-- evidence:end -->',lambda _: '<!-- evidence:start -->\n'+'\n\n'.join(media)+'\n<!-- evidence:end -->',path.read_text(),flags=re.S))

if __name__=='__main__':
    target=ROOT/'ROS301E_HW2.pdf'
    draft=target.with_suffix('.tmp')
    pdf=cairo.PDFSurface(str(draft),W,H)
    pdf.set_metadata(cairo.PDF_METADATA_TITLE,'Autonomous Home Vacuum Cleaner')
    pdf.set_metadata(cairo.PDF_METADATA_AUTHOR,'Sarp Sonal')
    c=cairo.Context(pdf)
    first()
    implementation()
    frames()
    captures()
    pdf.finish()
    draft.replace(target)
    readme()
