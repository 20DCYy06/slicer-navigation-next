// Keep the lattice path geometry, but test final alignment against the
// requested orientation. Lattice headings are quantized to 16 directions.
#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

class RestoreGoalHeading : public BT::SyncActionNode {
  using Path = nav_msgs::msg::Path;
  using Pose = geometry_msgs::msg::PoseStamped;

public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts() {
    return {BT::InputPort<Path>("plan"), BT::InputPort<Pose>("goal"),
            BT::OutputPort<Path>("path")};
  }

  BT::NodeStatus tick() override {
    Pose goal;
    Path path;
    if (!getInput("plan", path) || !getInput("goal", goal) || path.poses.empty() ||
        path.header.frame_id != goal.header.frame_id) {
      return BT::NodeStatus::FAILURE;
    }
    path.poses.back().pose.orientation = goal.pose.orientation;
    setOutput("path", path);
    return BT::NodeStatus::SUCCESS;
  }
};

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<RestoreGoalHeading>("RestoreGoalHeading");
}
