#include "joy_drive_node.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace atd_vehicle_interface
{
using JoyDriveNode = JoyDrive<ManualBoard>;
}

RCLCPP_COMPONENTS_REGISTER_NODE(atd_vehicle_interface::JoyDriveNode)
