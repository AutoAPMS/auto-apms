// Copyright 2026 Robin Müller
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

#pragma once

#include <chrono>
#include <exception>
#include <optional>

#include "behaviortree_cpp/control_node.h"

namespace auto_apms_behavior_tree::core
{

/// The original blocks the tick if its cleanup needs more than one tick after it was halted. A cleanup that waits for a
/// response can't even finish this way, because responses are only processed between the ticks. With tryHalt(), this
/// one goes on ticking the cleanup in the following ticks. Apart from that, it behaves the same.
class Finally : public BT::ControlNode
{
public:
  using ControlNode::ControlNode;

  static BT::PortsList providedPorts();

  /// Like RosNodeBase::prepareHalt(), but also responsible for everything below this node: tryHalt() must not prepare
  /// the children itself, because the cleanup still has to be ticked.
  bool prepareHalt();

  void halt() override;

private:
  enum class Phase
  {
    MAIN,
    HALT_MAIN,
    CLEANUP,
    HALT_CHILDREN,
    DONE
  };

  BT::NodeStatus tick() override;

  /// Do what follows main without blocking. Must be called again in the next tick until it returns `true`.
  bool finish();

  /// Same as tryHalt(), but an error only is logged, so that it doesn't prevent the cleanup
  bool tryHaltChild(size_t index);

  void reset();

  Phase phase_ = Phase::MAIN;
  BT::NodeStatus main_status_ = BT::NodeStatus::IDLE;
  BT::NodeStatus cleanup_status_ = BT::NodeStatus::IDLE;
  std::exception_ptr exception_;
  std::chrono::milliseconds halt_timeout_{0};
  std::optional<std::chrono::steady_clock::time_point> halt_start_;
};

}  // namespace auto_apms_behavior_tree::core
