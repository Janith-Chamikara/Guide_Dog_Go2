# Source on the laptop, in every terminal that should talk to the Go2:
#   source <this folder on the laptop>/setup.bash
# The laptop needs only this laptop/ folder, not the rest of the repository.
# Sets up ROS 2 (Jazzy unless ROS_DISTRO is already set) with the robot's DDS
# settings: CycloneDDS, domain 0, on the 192.168.123.x Ethernet interface.

_go2_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_go2_distro="${ROS_DISTRO:-jazzy}"

if [ ! -f "/opt/ros/${_go2_distro}/setup.bash" ]; then
  echo "go2: /opt/ros/${_go2_distro} not found; set ROS_DISTRO to the installed distro" >&2
  unset _go2_dir _go2_distro
  return 1
fi
source "/opt/ros/${_go2_distro}/setup.bash"

if [ ! -d "/opt/ros/${_go2_distro}/share/rmw_cyclonedds_cpp" ]; then
  echo "go2: install CycloneDDS first: sudo apt install ros-${_go2_distro}-rmw-cyclonedds-cpp" >&2
fi
if ! ip -4 addr show | grep -q "inet 192\.168\.123\."; then
  echo "go2: no 192.168.123.x address; connect the cable and set 192.168.123.100/24 (README.md)" >&2
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${_go2_dir}/cyclonedds_laptop.xml"
# The robot runs on the default domain
export ROS_DOMAIN_ID=0
# A simulation setup may have limited discovery to this machine
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

# The ros2 CLI daemon keeps the middleware it was started with
ros2 daemon stop > /dev/null 2>&1

echo "go2: ROS ${_go2_distro}, CycloneDDS on 192.168.123.x, domain ${ROS_DOMAIN_ID}"
unset _go2_dir _go2_distro
