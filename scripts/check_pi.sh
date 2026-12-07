#!/usr/bin/env bash
# Week 1 Raspberry Pi Diagnostics — run this ON the TurtleBot3 Burger Pi

echo "=== 1. Pi Hardware & OS ==="
tr -d '\0' < /proc/device-tree/model 2>/dev/null; echo ""
grep PRETTY_NAME /etc/os-release 2>/dev/null
uname -m

echo ""
echo "=== 2. ROS 2 & TurtleBot3 Env ==="
for distro in humble foxy iron jazzy; do
    if [ -d "/opt/ros/$distro" ]; then
        echo "Found /opt/ros/$distro"
        # shellcheck disable=SC1090
        source "/opt/ros/$distro/setup.bash"
    fi
done
echo "ROS_DISTRO:       ${ROS_DISTRO:-<UNSET>}"
echo "ROS_DOMAIN_ID:    ${ROS_DOMAIN_ID:-<UNSET>}"
echo "TURTLEBOT3_MODEL: ${TURTLEBOT3_MODEL:-<UNSET>}"
echo "LDS_MODEL:        ${LDS_MODEL:-<UNSET>}"
echo "RMW_IMPL:         ${RMW_IMPLEMENTATION:-<default>}"

echo ""
echo "=== 3. Serial Devices & USB (OpenCR + LiDAR) ==="
echo "Serial ports:"
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "  No /dev/ttyACM* or /dev/ttyUSB* found!"
echo ""
echo "USB devices (OpenCR=0483:5740 | LDS-01=10c4:ea60 | LDS-02=1a86:7523 or CP2102):"
lsusb 2>/dev/null || echo "  lsusb not installed"

echo ""
echo "=== 4. LiDAR Driver Packages ==="
for pkg in hls_lfcd_lds_driver ld08_driver turtlebot3_bringup; do
    if command -v ros2 >/dev/null 2>&1 && ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        echo "  [OK]      $pkg"
    else
        echo "  [MISSING] $pkg"
    fi
done

echo ""
echo "=== 5. Network & Clock Sync ==="
iwgetid 2>/dev/null || true
hostname -I
timedatectl status 2>/dev/null | grep -E "Local time|Universal time|System clock synchronized|NTP service" || date -u
echo "UTC epoch: $(date -u +%s)"

echo ""
echo "=== 6. Bringup Command (once env matches laptop) ==="
echo "  export ROS_DOMAIN_ID=30"
echo "  export TURTLEBOT3_MODEL=burger"
echo "  export LDS_MODEL=LDS-01   # or LDS-02 depending on step 3"
echo "  ros2 launch turtlebot3_bringup robot.launch.py"
