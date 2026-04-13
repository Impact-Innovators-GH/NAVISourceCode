#!/bin/bash
# =============================================================================
# NAVI ROBOT — STARTUP SCRIPT
# MIT Create Challenge
# =============================================================================
# This script launches the full Navi robot system using tmux so all components
# are visible and accessible in separate windows.
#
# Usage:
#   ./start_navi.sh              — interactive menu
#   ./start_navi.sh full         — full autonomous navigation
#   ./start_navi.sh carry        — carry test (first-time location setup)
#   ./start_navi.sh arduino      — Arduino bench test (no motors)
#   ./start_navi.sh arduino-full — Arduino full test (motors run for 2s)
#   ./start_navi.sh map          — mapping mode (slam_toolbox)
#
# Requirements: tmux must be installed (sudo apt install tmux)
# =============================================================================

set -e

# --- Paths -------------------------------------------------------------------
ROS2_SETUP="/opt/ros/jazzy/setup.bash"
WS_SETUP="$HOME/ros2_ws/install/setup.bash"
PYTHON_DIR="$HOME/navi_ws/production/pythonFiles"
ARDUINO_SKETCH="$HOME/navi_ws/production/arduino/navi_uno"
MAP_FILE="$HOME/my_map.yaml"

# --- Colours -----------------------------------------------------------------
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m' # No colour

# =============================================================================
# HELPERS
# =============================================================================

print_header() {
    clear
    echo -e "${BOLD}${CYAN}"
    echo "  ███╗   ██╗ █████╗ ██╗   ██╗██╗"
    echo "  ████╗  ██║██╔══██╗██║   ██║██║"
    echo "  ██╔██╗ ██║███████║██║   ██║██║"
    echo "  ██║╚██╗██║██╔══██║╚██╗ ██╔╝██║"
    echo "  ██║ ╚████║██║  ██║ ╚████╔╝ ██║"
    echo "  ╚═╝  ╚═══╝╚═╝  ╚═╝  ╚═══╝  ╚═╝"
    echo -e "${NC}"
    echo -e "${BOLD}  Autonomous Navigation Robot — MIT Create Challenge${NC}"
    echo "  =================================================="
    echo ""
}

check_dep() {
    if ! command -v tmux &>/dev/null; then
        echo -e "${YELLOW}tmux is not installed. Installing...${NC}"
        if sudo apt-get install -y tmux 2>/dev/null; then
            echo -e "${GREEN}tmux installed.${NC}"
        else
            echo -e "${RED}ERROR: tmux could not be installed automatically.${NC}"
            echo "  Install it with:  sudo apt install tmux"
            exit 1
        fi
    fi
}

check_ros() {
    if [ ! -f "$ROS2_SETUP" ]; then
        echo -e "${RED}ERROR: ROS2 Jazzy not found at $ROS2_SETUP${NC}"
        echo "  Install ROS2 Jazzy before running this script."
        exit 1
    fi
    if [ ! -f "$WS_SETUP" ]; then
        echo -e "${YELLOW}WARNING: ROS2 workspace not built yet.${NC}"
        echo "  Building now..."
        source "$ROS2_SETUP"
        cd "$HOME/ros2_ws"
        colcon build --packages-select navi_robot navi_imu_bridge 2>&1 | tail -5
        echo ""
    fi
}

check_hardware() {
    echo -e "${BOLD}Hardware status:${NC}"

    if [ -e /dev/ttyACM0 ]; then
        echo -e "  Arduino  (/dev/ttyACM0):  ${GREEN}CONNECTED${NC}"
        ARDUINO_OK=true
    else
        echo -e "  Arduino  (/dev/ttyACM0):  ${RED}NOT FOUND${NC} — check USB-C cable"
        ARDUINO_OK=false
    fi

    if [ -e /dev/ttyUSB0 ]; then
        echo -e "  LIDAR    (/dev/ttyUSB0):  ${GREEN}CONNECTED${NC}"
        LIDAR_OK=true
    else
        echo -e "  LIDAR    (/dev/ttyUSB0):  ${RED}NOT FOUND${NC} — check USB cable"
        LIDAR_OK=false
    fi

    if [ -f "$MAP_FILE" ]; then
        echo -e "  Map file ($MAP_FILE):  ${GREEN}EXISTS${NC}"
        MAP_OK=true
    else
        echo -e "  Map file ($MAP_FILE):  ${YELLOW}MISSING${NC} — run mapping first (option 5)"
        MAP_OK=false
    fi

    echo ""
}

source_ros() {
    source "$ROS2_SETUP"
    source "$WS_SETUP"
}

kill_existing() {
    # Kill any existing navi tmux session
    if tmux has-session -t navi 2>/dev/null; then
        echo -e "${YELLOW}Killing existing navi tmux session...${NC}"
        tmux kill-session -t navi
        sleep 1
    fi
}

# =============================================================================
# LAUNCH MODES
# =============================================================================

launch_full() {
    echo -e "${BOLD}${GREEN}Launching full autonomous navigation stack...${NC}"
    echo ""
    echo -e "This will start:"
    echo "  - LIDAR (rplidar)"
    echo "  - Laser odometry (rf2o)"
    echo "  - Serial bridge (Arduino IMU + cmd_vel)"
    echo "  - EKF pose fusion (robot_localization)"
    echo "  - Nav2 full stack (AMCL, planner, controller, collision monitor)"
    echo "  - Startup localizer (auto-localize on boot)"
    echo "  - Terminal commander (send navigation goals)"
    echo ""
    echo -e "${YELLOW}The robot will oscillate left/right while localizing (30-90 seconds).${NC}"
    echo -e "${YELLOW}Keep at least 1 m clearance around the robot during startup.${NC}"
    echo ""
    echo "Press Enter to continue, or Ctrl+C to cancel."
    read -r

    kill_existing

    # Create tmux session
    tmux new-session -d -s navi -n "nav2-stack" -x 220 -y 50

    # Window 0: Full Nav2 stack
    tmux send-keys -t navi:nav2-stack \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Nav2 Stack ===' && ros2 launch navi_robot navi_nav2.launch.py" \
        Enter

    # Window 1: Terminal commander (waits 75s for Nav2 to fully start)
    tmux new-window -t navi -n "commander"
    tmux send-keys -t navi:commander \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Terminal Commander ===' && echo 'Waiting 75 seconds for Nav2 to start and localize...' && sleep 75 && ros2 run navi_robot terminal_commander" \
        Enter

    # Window 2: Status / monitoring
    tmux new-window -t navi -n "monitor"
    tmux send-keys -t navi:monitor \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Monitor Window ===' && echo 'Useful commands:' && echo '  ros2 topic hz /scan' && echo '  ros2 topic echo /amcl_pose --once' && echo '  ros2 node list' && echo '  rviz2' && echo '' && echo 'Switch windows: Ctrl+B then 0/1/2'" \
        Enter

    # Select nav2 window and attach
    tmux select-window -t navi:nav2-stack

    echo ""
    echo -e "${BOLD}tmux session 'navi' created with 3 windows:${NC}"
    echo "  Window 0 (nav2-stack):  Nav2 full stack — watch for '[startup_localizer]: Localised!'"
    echo "  Window 1 (commander):   Terminal commander — opens after 75 seconds"
    echo "  Window 2 (monitor):     Monitoring / diagnostics"
    echo ""
    echo -e "${CYAN}Tip: Switch windows with Ctrl+B then a number (0, 1, 2)${NC}"
    echo -e "${CYAN}Tip: Detach from tmux with Ctrl+B then D${NC}"
    echo -e "${CYAN}Tip: Re-attach later with:  tmux attach -t navi${NC}"
    echo ""
    echo "Attaching to tmux session now..."
    sleep 2

    tmux attach -t navi
}

launch_carry_test() {
    echo -e "${BOLD}${GREEN}Launching carry test (first-time localization + location setup)...${NC}"
    echo ""
    echo "You will need to:"
    echo "  1. Walk around the mapped environment with the Pi + LIDAR"
    echo "  2. Let AMCL localize itself from the LIDAR scans"
    echo "  3. Record named locations by walking to each spot"
    echo ""
    echo -e "${YELLOW}You do NOT need the Arduino or motors for this.${NC}"
    echo -e "${YELLOW}LIDAR must be connected (/dev/ttyUSB0).${NC}"
    echo ""

    if [ "$LIDAR_OK" = false ]; then
        echo -e "${RED}WARNING: LIDAR not detected. The carry test requires the LIDAR.${NC}"
        echo "Connect the LIDAR before continuing."
        echo ""
    fi

    if [ "$MAP_OK" = false ]; then
        echo -e "${RED}ERROR: No map file found at $MAP_FILE${NC}"
        echo "Run the mapping process first (option 5 in the menu)."
        exit 1
    fi

    echo "Press Enter to continue, or Ctrl+C to cancel."
    read -r

    kill_existing

    tmux new-session -d -s navi -n "carry-nav2" -x 220 -y 50

    # Window 0: Minimal Nav2 stack for carry test
    tmux send-keys -t navi:carry-nav2 \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Carry Test Nav2 Stack ===' && ros2 launch navi_robot carry_test.launch.py" \
        Enter

    # Window 1: Interactive carry test guide
    tmux new-window -t navi -n "carry-guide"
    tmux send-keys -t navi:carry-guide \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Carry Test Guide ===' && echo 'Waiting 20 seconds for Nav2 to start...' && sleep 20 && ros2 run navi_robot carry_test" \
        Enter

    tmux select-window -t navi:carry-nav2

    echo ""
    echo -e "${BOLD}tmux session 'navi' created with 2 windows:${NC}"
    echo "  Window 0 (carry-nav2):   Nav2 stack — wait for 'Managed nodes are active'"
    echo "  Window 1 (carry-guide):  Interactive guide — opens after 20 seconds"
    echo ""
    echo -e "${CYAN}Switch windows with Ctrl+B then 0 or 1${NC}"
    echo ""
    echo -e "${YELLOW}AFTER the carry test:${NC}"
    echo "  cd ~/ros2_ws && colcon build --packages-select navi_robot"
    echo ""
    sleep 2

    tmux attach -t navi
}

launch_arduino_test() {
    local mode=$1  # "bench" or "full"
    echo ""

    if [ "$ARDUINO_OK" = false ]; then
        echo -e "${RED}WARNING: Arduino not detected at /dev/ttyACM0.${NC}"
        echo "The test will fail without the Arduino connected."
        echo "Press Enter to try anyway, or Ctrl+C to cancel."
        read -r
    fi

    echo -e "${BOLD}${GREEN}Running Arduino test...${NC}"
    if [ "$mode" = "bench" ]; then
        echo "Mode: BENCH (no motors will move — safe on desk)"
    else
        echo -e "Mode: FULL (${RED}MOTORS WILL RUN FOR 2 SECONDS${NC} — clear the robot!)"
        echo ""
        echo "Press Enter when the area is clear, or Ctrl+C to cancel."
        read -r
    fi
    echo ""

    source_ros

    cd "$PYTHON_DIR"
    if [ "$mode" = "bench" ]; then
        python3 test_uno.py --no-drive
    else
        python3 test_uno.py
    fi
}

launch_mapping() {
    echo -e "${BOLD}${GREEN}Launching mapping mode (slam_toolbox)...${NC}"
    echo ""
    echo "Drive the robot with the joystick while the map builds."
    echo "Cover all walls, doorways, and areas the robot will navigate."
    echo "When done, save the map (instructions in Window 3)."
    echo ""

    if [ "$LIDAR_OK" = false ]; then
        echo -e "${RED}WARNING: LIDAR not detected. Mapping requires the LIDAR.${NC}"
        echo "Connect the LIDAR before continuing."
        echo ""
    fi

    echo "Press Enter to continue, or Ctrl+C to cancel."
    read -r

    kill_existing

    URDF_CMD="ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:=\"\$(xacro $HOME/ros2_ws/src/navi_robot/urdf/navi.urdf.xacro)\""

    tmux new-session -d -s navi -n "lidar" -x 220 -y 50

    # Window 0: LIDAR
    tmux send-keys -t navi:lidar \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== LIDAR ===' && ros2 launch rplidar_ros rplidar_a1_launch.py" \
        Enter

    # Window 1: Robot state publisher
    tmux new-window -t navi -n "urdf"
    tmux send-keys -t navi:urdf \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Robot State Publisher ===' && $URDF_CMD" \
        Enter

    # Window 2: rf2o laser odometry
    tmux new-window -t navi -n "rf2o"
    tmux send-keys -t navi:rf2o \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== rf2o Laser Odometry ===' && sleep 5 && ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args -p laser_scan_topic:=/scan -p odom_topic:=/odom_rf2o -p publish_tf:=true -p base_frame_id:=base_link -p odom_frame_id:=odom -p freq:=20.0" \
        Enter

    # Window 3: slam_toolbox
    tmux new-window -t navi -n "slam"
    tmux send-keys -t navi:slam \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== slam_toolbox ===' && sleep 8 && ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false" \
        Enter

    # Window 4: Save map instructions
    tmux new-window -t navi -n "save-map"
    tmux send-keys -t navi:save-map \
        "source $ROS2_SETUP && source $WS_SETUP && echo '=== Save Map ===' && echo '' && echo 'When mapping is complete, run this command:' && echo '' && echo '  ros2 run nav2_map_server map_saver_cli -f /home/navi/my_map' && echo '' && echo 'Then Ctrl+C all other windows and rebuild:' && echo '  cd ~/ros2_ws && colcon build --packages-select navi_robot' && echo '' && echo 'After saving the map, run the carry test to record locations.'" \
        Enter

    tmux select-window -t navi:lidar

    echo ""
    echo -e "${BOLD}tmux session 'navi' created with 5 windows:${NC}"
    echo "  Window 0 (lidar):     LIDAR driver"
    echo "  Window 1 (urdf):      Robot state publisher"
    echo "  Window 2 (rf2o):      Laser odometry"
    echo "  Window 3 (slam):      slam_toolbox (map building)"
    echo "  Window 4 (save-map):  Instructions for saving the map"
    echo ""
    echo -e "${CYAN}Switch windows with Ctrl+B then number 0-4${NC}"
    echo ""
    sleep 2

    tmux attach -t navi
}

flash_arduino() {
    echo -e "${BOLD}${GREEN}Flashing Arduino...${NC}"
    echo ""

    if [ "$ARDUINO_OK" = false ]; then
        echo -e "${RED}ERROR: Arduino not detected at /dev/ttyACM0.${NC}"
        echo "Connect the Arduino via USB-C before flashing."
        exit 1
    fi

    echo "Compiling sketch..."
    arduino-cli compile --fqbn arduino:renesas_uno:minima "$ARDUINO_SKETCH"

    echo ""
    echo "Uploading to Arduino..."
    arduino-cli upload --fqbn arduino:renesas_uno:minima \
        --port /dev/ttyACM0 \
        "$ARDUINO_SKETCH"

    echo ""
    echo -e "${GREEN}Flash complete.${NC}"
    echo ""
    echo "Verify with the Arduino bench test (option 3)."
}

show_menu() {
    echo -e "${BOLD}What would you like to do?${NC}"
    echo ""
    echo "  1) Full autonomous navigation         (normal operation)"
    echo "  2) Carry test                         (first-time location setup)"
    echo "  3) Arduino bench test                 (safe — no motors move)"
    echo "  4) Arduino full test                  (motors run for 2 seconds)"
    echo "  5) Mapping mode                       (build a new map)"
    echo "  6) Flash Arduino                      (re-upload sketch)"
    echo "  7) Exit"
    echo ""
    echo -n "Choice [1-7]: "
}

# =============================================================================
# MAIN
# =============================================================================

print_header

# Arduino tests run inline — skip tmux check for those
NEEDS_TMUX=true
if [ "$1" = "arduino" ] || [ "$1" = "arduino-full" ]; then
    NEEDS_TMUX=false
fi

if [ "$NEEDS_TMUX" = true ]; then
    check_dep
fi

check_ros
check_hardware

# --- Argument mode ---
if [ -n "$1" ]; then
    case "$1" in
        full)         source_ros; launch_full ;;
        carry)        source_ros; launch_carry_test ;;
        arduino)      launch_arduino_test "bench" ;;
        arduino-full) launch_arduino_test "full" ;;
        map)          source_ros; launch_mapping ;;
        flash)        flash_arduino ;;
        *)
            echo -e "${RED}Unknown argument: $1${NC}"
            echo "Usage: $0 [full|carry|arduino|arduino-full|map|flash]"
            exit 1
            ;;
    esac
    exit 0
fi

# Interactive menu always needs tmux
check_dep

# --- Interactive menu ---
while true; do
    show_menu
    read -r choice
    echo ""
    case "$choice" in
        1) source_ros; launch_full; break ;;
        2) source_ros; launch_carry_test; break ;;
        3) launch_arduino_test "bench"; break ;;
        4) launch_arduino_test "full"; break ;;
        5) source_ros; launch_mapping; break ;;
        6) flash_arduino; break ;;
        7) echo "Goodbye."; exit 0 ;;
        *) echo -e "${RED}Invalid choice. Enter 1-7.${NC}"; echo "" ;;
    esac
done
