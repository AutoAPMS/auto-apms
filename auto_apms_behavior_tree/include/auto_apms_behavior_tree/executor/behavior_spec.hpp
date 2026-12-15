// Copyright 2026 Robin Müller
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <string>

namespace auto_apms_behavior_tree
{

/**
 * @ingroup auto_apms_behavior_tree
 * @brief Which behavior to run and how to build it.
 *
 * Holds the fields that the `auto_apms_interfaces::action::StartTreeExecutor` goal and the
 * `auto_apms_interfaces::srv::SetBehavior` request share, so that executors can store, compare and pass on a behavior
 * request independently of the interface it arrived through. Use GenericTreeExecutorNode::makeTreeConstructor to build
 * the behavior tree it describes.
 */
struct BehaviorSpec
{
  std::string build_request;  ///< Behavior build request (e.g. a registered behavior resource identity or XML).
  std::string build_handler;  ///< Fully qualified class name of the build handler plugin for this behavior (empty: the
                              ///< one that is currently loaded).
  std::string entry_point;    ///< Single point of entry for behavior execution.
  std::string node_manifest;  ///< Encoded node manifest specifying additional nodes to load.

  /**
   * @brief Create a behavior specification from a message with the fields `build_request`, `build_handler`,
   * `entry_point` and `node_manifest`.
   *
   * Works with the `auto_apms_interfaces::action::StartTreeExecutor` goal and the
   * `auto_apms_interfaces::srv::SetBehavior` request, for example.
   * @param msg Message to copy the fields from.
   * @return Behavior specification.
   */
  template <class MessageT>
  static BehaviorSpec fromMessage(const MessageT & msg)
  {
    return BehaviorSpec{msg.build_request, msg.build_handler, msg.entry_point, msg.node_manifest};
  }
};

}  // namespace auto_apms_behavior_tree
