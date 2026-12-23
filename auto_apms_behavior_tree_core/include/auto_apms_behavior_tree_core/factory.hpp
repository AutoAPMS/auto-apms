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

#pragma once

#include "behaviortree_cpp/bt_factory.h"

namespace auto_apms_behavior_tree::core
{

/**
 * @brief Create a BehaviorTree.CPP factory without the built-in nodes that do not comply with AutoAPMS.
 *
 * The excluded nodes are listed in the CMakeLists.txt of this package:
 *
 * - `Timeout`: Halts its child on a timer thread, but only the thread that ticks the tree may use the ROS 2 executor of
 *   the tree nodes. Package `auto_apms_behavior_tree` provides a compliant node with this name.
 *
 * The names of excluded nodes are not reserved. Always use this function instead of the constructor.
 * @return Factory with the remaining built-in nodes.
 */
BT::BehaviorTreeFactory createBehaviorTreeFactory();

}  // namespace auto_apms_behavior_tree::core
