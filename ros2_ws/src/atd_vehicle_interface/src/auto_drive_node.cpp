#include "auto_drive_node.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace atd_vehicle_interface
{
using AutoDriveNode = AutoDrive<AutoBoard>;
}

RCLCPP_COMPONENTS_REGISTER_NODE(atd_vehicle_interface::AutoDriveNode)
