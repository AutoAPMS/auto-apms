// Copyright 2024 Robin Müller
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>

#include "auto_apms_behavior_tree_core/node.hpp"

#define INPUT_KEY_MSEC "msec"

namespace auto_apms_behavior_tree
{

/// BT.CPP's Timeout halts its child on a timer thread, but only the thread that ticks the tree may use the ROS 2
/// executor of the tree nodes. This one halts during the tick. It is RUNNING until the child is halted.
class Timeout : public BT::DecoratorNode
{
public:
  using DecoratorNode::DecoratorNode;

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<unsigned>(
      INPUT_KEY_MSEC, "Time in milliseconds after which the child is halted if it is still running. 0 disables it.")};
  }

private:
  BT::NodeStatus tick() override final
  {
    if (status() != BT::NodeStatus::RUNNING) {
      const BT::Expected<unsigned> msec = getInput<unsigned>(INPUT_KEY_MSEC);
      if (!msec) throw exceptions::RosNodeError(name() + " - " + msec.error());
      timeout_ = std::chrono::milliseconds(msec.value());
      start_ = std::chrono::steady_clock::now();
    } else if (timeout_.count() > 0 && std::chrono::steady_clock::now() - start_ >= timeout_) {
      if (!core::tryHalt(*child_node_)) return BT::NodeStatus::RUNNING;
      resetChild();
      return BT::NodeStatus::FAILURE;
    }
    const BT::NodeStatus child_status = child_node_->executeTick();
    if (BT::isStatusCompleted(child_status)) resetChild();
    return child_status;
  }

  std::chrono::milliseconds timeout_{0};
  std::chrono::steady_clock::time_point start_;
};

}  // namespace auto_apms_behavior_tree

AUTO_APMS_BEHAVIOR_TREE_REGISTER_NODE(auto_apms_behavior_tree::Timeout)
