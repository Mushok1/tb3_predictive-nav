#!/usr/bin/env python3
"""Generate docs/new_laptop_setup.pdf - full setup guide for a new laptop (tb3_predictive_nav)."""

from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, Preformatted,
                                SimpleDocTemplate, Spacer, Table, TableStyle)

OUT = Path(__file__).resolve().parent.parent / 'docs' / 'new_laptop_setup.pdf'

ss = getSampleStyleSheet()
H1 = ParagraphStyle('H1', parent=ss['Heading1'], fontSize=15, spaceBefore=10, spaceAfter=6,
                    textColor=colors.HexColor('#1f3b63'), keepWithNext=1)
H2 = ParagraphStyle('H2', parent=ss['Heading2'], fontSize=11.5, spaceBefore=8, spaceAfter=4,
                    textColor=colors.HexColor('#1f3b63'), keepWithNext=1)
BODY = ParagraphStyle('B', parent=ss['BodyText'], fontSize=9.5, leading=13, alignment=TA_LEFT)
NOTE = ParagraphStyle('N', parent=BODY, fontSize=9, leading=12, textColor=colors.HexColor('#7a4b00'),
                      backColor=colors.HexColor('#fff6e0'), borderPadding=5, spaceBefore=4,
                      spaceAfter=6)
CODE = ParagraphStyle('C', fontName='Courier', fontSize=8, leading=10,
                      backColor=colors.HexColor('#f3f4f6'), borderPadding=5, spaceBefore=3,
                      spaceAfter=7, leftIndent=2)
CELL = ParagraphStyle('cell', parent=BODY, fontSize=8.5, leading=11)
CELLC = ParagraphStyle('cellc', parent=CELL, fontName='Courier', fontSize=8)

story = []


def h1(t):
    story.append(Paragraph(t, H1))


def h2(t):
    story.append(Paragraph(t, H2))


def p(t):
    story.append(Paragraph(t, BODY))


def note(t):
    story.append(Paragraph(t, NOTE))


def code(t):
    story.append(KeepTogether(Preformatted(t.strip('\n'), CODE)))


def table(rows, widths, code_cols=()):
    data = []
    for r_i, row in enumerate(rows):
        cells = []
        for c_i, c in enumerate(row):
            style = CELL if (r_i == 0 or c_i not in code_cols) else CELLC
            cells.append(Paragraph(f'<b>{c}</b>' if r_i == 0 else c, style))
        data.append(cells)
    t = Table(data, colWidths=widths, repeatRows=1)
    t.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#dde6f2')),
        ('GRID', (0, 0), (-1, -1), 0.4, colors.HexColor('#b8c2cf')),
        ('VALIGN', (0, 0), (-1, -1), 'TOP'),
        ('LEFTPADDING', (0, 0), (-1, -1), 4), ('RIGHTPADDING', (0, 0), (-1, -1), 4),
    ]))
    story.append(t)
    story.append(Spacer(1, 6))


# ---------------------------------------------------------------- title
story.append(Paragraph('TurtleBot3 Predictive Navigation', ParagraphStyle(
    'T', parent=ss['Title'], fontSize=20, textColor=colors.HexColor('#1f3b63'))))
story.append(Paragraph('New laptop setup guide - packages, settings and checks', ParagraphStyle(
    'ST', parent=BODY, fontSize=11, alignment=1, textColor=colors.HexColor('#555555'))))
story.append(Spacer(1, 10))

table([
    ['Item', 'Value used in this project'],
    ['Laptop OS', 'Ubuntu 22.04 LTS (x86_64)'],
    ['ROS 2', 'Humble (apt, ros-humble-desktop)'],
    ['Robot', 'TurtleBot3 Burger, Raspberry Pi 4 (Ubuntu 22.04 + Humble), OpenCR, LiDAR LDS-02'],
    ['DDS', 'Fast DDS (default rmw_fastrtps_cpp)'],
    ['ROS_DOMAIN_ID', '30 (same on laptop and Pi)'],
    ['Workspace', '~/turtlebot3_ws'],
    ['Split of work', 'Pi: bringup only (motors, LiDAR, odometry). Laptop: SLAM/Cartographer, '
                      'Nav2, prediction nodes, RViz, Xbox teleop, logging.'],
], [38 * mm, 132 * mm])

note('<b>Before you start:</b> commit and push the latest tb3_predictive_nav changes from the old '
     'laptop (e-stop, carto_map_publisher, wait_for_robot, SLAM launch files, real_arena map, '
     'week2_real_goals.yaml). The new laptop clones from GitHub, so anything not pushed will be '
     'missing.')

# ---------------------------------------------------------------- 1 OS + ROS
h1('1. Install ROS 2 Humble')
p('Fresh Ubuntu 22.04. Set a UTF-8 locale, add the ROS 2 apt repository, then install the desktop '
  'variant (includes RViz).')
code('''
sudo apt update && sudo apt install -y locales curl software-properties-common git
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \\
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \\
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \\
     | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-humble-desktop ros-dev-tools
''')

# ---------------------------------------------------------------- 2 packages
h1('2. ROS and system packages')
table([
    ['Group', 'Packages', 'Used for'],
    ['Navigation', 'ros-humble-navigation2  ros-humble-nav2-bringup  ros-humble-nav2-mppi-controller',
     'Nav2, MPPI controller, AMCL, map server'],
    ['SLAM', 'ros-humble-cartographer  ros-humble-cartographer-ros  ros-humble-cartographer-ros-msgs  '
             'ros-humble-slam-toolbox', 'Live mapping (Cartographer is the one used)'],
    ['Simulation', 'ros-humble-gazebo-ros-pkgs  ros-humble-xacro', 'Gazebo Classic sim + 600-run suite'],
    ['Teleop', 'ros-humble-joy  ros-humble-teleop-twist-joy  ros-humble-teleop-twist-keyboard',
     'Xbox controller, keyboard driving'],
    ['Tools', 'ros-humble-tf2-tools  ros-humble-rviz2  python3-colcon-common-extensions  '
              'python3-rosdep  python3-vcstool', 'TF debugging, build tools'],
    ['Python', 'python3-numpy  python3-yaml  python3-matplotlib  python3-reportlab  python3-pil',
     'Nodes, analysis, plots, PDF reports'],
    ['System', 'ufw  chrony (or systemd-timesyncd)  net-tools  openssh-client  joystick',
     'Firewall, clock sync, SSH to Pi, controller test'],
], [24 * mm, 92 * mm, 54 * mm], code_cols=(1,))
code('''
sudo apt install -y \\
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \\
  ros-humble-cartographer ros-humble-cartographer-ros ros-humble-cartographer-ros-msgs \\
  ros-humble-slam-toolbox ros-humble-gazebo-ros-pkgs ros-humble-xacro \\
  ros-humble-joy ros-humble-teleop-twist-joy ros-humble-teleop-twist-keyboard \\
  ros-humble-tf2-tools python3-colcon-common-extensions python3-rosdep python3-vcstool \\
  python3-numpy python3-yaml python3-matplotlib python3-reportlab python3-pil \\
  ufw net-tools openssh-client joystick
''')

# ---------------------------------------------------------------- 3 workspace
h1('3. Workspace (clone + build)')
p('All TurtleBot3 repositories are on their <b>humble</b> branch. The project repository is '
  '<font face="Courier">Mushok1/tb3_predictive-nav</font> cloned into the folder name '
  '<font face="Courier">tb3_predictive_nav</font> (underscore - the ROS package name).')
code('''
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
git clone git@github.com:Mushok1/tb3_predictive-nav.git tb3_predictive_nav
#   (optional, only for the DQN experiments)
# git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_machine_learning.git

cd ~/turtlebot3_ws
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
source /opt/ros/humble/setup.bash
colcon build --symlink-install
''')
note('GitHub over SSH needs a key on the new laptop: <font face="Courier">ssh-keygen -t ed25519</font>, '
     'then add <font face="Courier">~/.ssh/id_ed25519.pub</font> to GitHub (Settings -&gt; SSH keys). '
     'Or clone with the https URL.')

# ---------------------------------------------------------------- 4 bashrc
h1('4. Environment (~/.bashrc)')
p('Append these lines, then open a new terminal. Every terminal must have them - ROS programs only '
  'read settings when they start.')
code('''
# --- TurtleBot3 predictive nav ---
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-02
# (no FASTRTPS_DEFAULT_PROFILES_FILE - see section 5.3)
# Gazebo (simulation only)
source /usr/share/gazebo/setup.sh
TB3_MODELS=$HOME/turtlebot3_ws/install/turtlebot3_gazebo/share/turtlebot3_gazebo/models
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$TB3_MODELS
# Intel + NVIDIA laptops: run RViz on the NVIDIA GPU (RViz crashed on Intel/Mesa)
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
''')

# ---------------------------------------------------------------- 5 network
story.append(PageBreak())
h1('5. Network, DDS and firewall (most important)')
p('Laptop and Pi must be on the <b>same Wi-Fi</b>. Every problem in the hardware tests on '
  '10 Dec 2026 came from this section, so do all four steps.')

h2('5.1 Firewall: allow the robot network')
p('With ufw enabled, the laptop dropped all packets coming from the Pi (laptop -&gt; Pi worked, '
  'Pi -&gt; laptop did not), so the laptop never saw /scan or /odom.')
code('''
sudo ufw allow from 172.24.161.0/24      # your Wi-Fi subnet (check: ip -4 addr)
sudo ufw status
''')

h2('5.2 UDP receive buffers')
p('With the default 212 KB buffers the kernel dropped over a million UDP packets in one session '
  '(UdpRcvbufErrors). Symptoms: nodes appear/disappear, /map never reaches Nav2 or RViz, the map '
  'frame "does not exist", the e-stop latches on lost /joy messages. Raise the buffers permanently:')
code('''
printf 'net.core.rmem_max=33554432\\nnet.core.rmem_default=8388608\\nnet.core.wmem_max=33554432\\n\\
net.core.wmem_default=8388608\\nnet.ipv4.ipfrag_time=3\\nnet.ipv4.ipfrag_high_thresh=134217728\\n' \\
  | sudo tee /etc/sysctl.d/60-ros2-dds.conf
sudo sysctl --system
cat /proc/sys/net/core/rmem_default        # must print 8388608
''')
note('Apply the same file on the Raspberry Pi too.')

h2('5.3 DDS discovery: default multicast, NO peers profile')
p('Use Fast DDS defaults. Do <b>not</b> set FASTRTPS_DEFAULT_PROFILES_FILE to a profile with '
  'an initialPeersList: a peer list replaces multicast discovery, and unicast discovery only '
  'reaches the first 4 participants per host. With ~15 Nav2/Cartographer processes on the laptop '
  'this silently broke /map, TF and /joy delivery (measured: 4 of 14 nodes found; 14 of 14 '
  'without the profile). Multicast works on this Wi-Fi once the firewall rule (5.1) is in place.')
code('''
ros2 multicast receive          # on the laptop
ros2 multicast send             # on the Pi  -> laptop prints "Hello World!"
''')
note('Only if your Wi-Fi really blocks multicast (the test above fails): use a Fast DDS '
     'Discovery Server instead of a peer list.')

h2('5.4 Clock sync')
code('''
sudo timedatectl set-ntp true
timedatectl | grep synchronized        # "System clock synchronized: yes" on BOTH machines
''')

# ---------------------------------------------------------------- 6 controller
h1('6. Xbox controller')
code('''
ls /dev/input/js0                      # controller visible (USB or Bluetooth)
jstest /dev/input/js0                  # optional: check buttons/axes
ros2 launch tb3_predictive_nav teleop_xbox.launch.py
''')
table([
    ['Input', 'Action'],
    ['Hold LB + left stick', 'Drive (max 0.16 m/s). Release LB = stop.'],
    ['Hold LB + RB + left stick', 'Turbo (0.22 m/s, Burger maximum)'],
    ['B', 'E-STOP: cancels all Nav2 goals and holds zero velocity (latched)'],
    ['START', 'Release the e-stop'],
    ['Controller disconnects > 0.5 s', 'E-stop latches automatically'],
], [55 * mm, 115 * mm])

# ---------------------------------------------------------------- 7 Pi
h1('7. Raspberry Pi side (once)')
p('The Pi runs only the robot bringup. Its ~/.bashrc needs ROS_DOMAIN_ID=30, '
  'TURTLEBOT3_MODEL=burger and LDS_MODEL=LDS-02 (no Fast DDS profile, same as the laptop). '
  'Apply the UDP buffer file from 5.2 on the Pi too. Helper script ~/start_bringup.sh on the Pi:')
code('''
#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02
exec ros2 launch turtlebot3_bringup robot.launch.py
''')
p('From the laptop: <font face="Courier">ssh ubuntu@&lt;PI_IP&gt; ./start_bringup.sh</font>. '
  'Use an SSH key (<font face="Courier">ssh-copy-id ubuntu@&lt;PI_IP&gt;</font>) instead of typing '
  'the password.')
note('Hardware: plug the LiDAR USB adapter directly into a Pi USB port and tape/zip-tie both LiDAR '
     'cables - it dropped off USB three times during testing. Keep the battery above ~11.5 V; at '
     '11.1 V the Pi rebooted by itself.')

# ---------------------------------------------------------------- 8 checks
story.append(PageBreak())
h1('8. Verification checklist')
table([
    ['#', 'Command (laptop)', 'Expected'],
    ['1', 'ping -c3 &lt;PI_IP&gt;', '0% loss, a few ms'],
    ['2', 'ros2 node list', '/turtlebot3_node, /ld08_driver, /robot_state_publisher ...'],
    ['3', 'ros2 topic hz /scan', '~6-10 Hz'],
    ['4', 'python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/check_live_robot.py',
     'all [OK]: /scan, /odom, clock skew &lt; 0.15 s, battery &gt; 11.1 V'],
    ['5', 'cat /proc/sys/net/core/rmem_default', '8388608'],
    ['6', 'nstat -az UdpRcvbufErrors', 'does not keep increasing while the stack runs'],
    ['7', 'ros2 topic echo /estop --once', 'data: false (press START if true)'],
], [8 * mm, 92 * mm, 70 * mm], code_cols=(1,))

# ---------------------------------------------------------------- 9 run
h1('9. Running the experiments')
h2('Saved map (AMCL) - Week 2 / Week 7 fixed-map runs')
code('''
ros2 launch tb3_predictive_nav real_nav.launch.py controller:=mppi \\
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml
#  -> RViz: "2D Pose Estimate" at the robot's real position, then:
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi fixed 10
''')
h2('No preloaded map (live Cartographer SLAM) - changing environment')
code('''
ros2 launch tb3_predictive_nav real_nav.launch.py controller:=mppi slam:=true     # variant A
ros2 launch tb3_predictive_nav real_predictive_nav.launch.py slam:=true           # variant B
#  wait for: "Robot data OK" -> "Managed nodes are active" (RViz opens ~12 s later)
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi      slam_changing 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi_pred slam_changing 10
''')
h2('Mapping only + saving a map')
code('''
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=false use_rviz:=false
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/save_map.sh real_arena
''')
h2('Results')
code('python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/analyze_results.py')

# ---------------------------------------------------------------- 10 troubleshooting
h1('10. Known problems and fixes')
table([
    ['Symptom', 'Cause', 'Fix'],
    ['Laptop sees no /scan; ping to Pi works', 'Laptop ufw blocks Pi -&gt; laptop', 'Section 5.1'],
    ['/map, TF or /joy messages randomly missing; nodes flicker in ros2 node list',
     'UDP receive buffers too small (UdpRcvbufErrors)', 'Section 5.2, then restart all ROS programs'],
    ['"Can\'t find LDS-02" / /scan silent but /odom fine', 'LiDAR not on USB (no /dev/ttyUSB*)',
     'Re-seat/replace LiDAR USB cable, then restart bringup'],
    ['Pi uptime suddenly a few minutes', 'Battery too low, Pi browned out', 'Charge (&gt; 12 V when full)'],
    ['RViz segfault / shader error', 'Intel Mesa driver', 'NVIDIA offload env vars (Section 4)'],
    ['"AMCL cannot publish a pose"', 'No initial pose (saved-map mode)', 'RViz "2D Pose Estimate"'],
    ['Launch stuck at "Waiting for robot"', 'Pi bringup / LiDAR / odom not up yet',
     'Message lists what is missing'],
    ['Robot ignores goals', 'E-stop latched', 'Press START'],
    ['Only some nodes visible; Cartographer/Nav2/RViz cannot see each other',
     'Fast DDS initialPeersList profile disables multicast discovery', 'Remove the profile (5.3)'],
    ['Stale shared memory after crashes', 'Killed processes leave /dev/shm segments',
     'Stop all ROS programs, then: ros2 daemon stop; fastdds shm clean'],
], [52 * mm, 58 * mm, 60 * mm])


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont('Helvetica', 7.5)
    canvas.setFillColor(colors.HexColor('#888888'))
    canvas.drawString(18 * mm, 10 * mm, 'tb3_predictive_nav - new laptop setup')
    canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, f'page {doc.page}')
    canvas.restoreState()


OUT.parent.mkdir(parents=True, exist_ok=True)
SimpleDocTemplate(str(OUT), pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                  topMargin=16 * mm, bottomMargin=16 * mm,
                  title='TurtleBot3 Predictive Nav - New Laptop Setup').build(
    story, onFirstPage=footer, onLaterPages=footer)
print(OUT)
