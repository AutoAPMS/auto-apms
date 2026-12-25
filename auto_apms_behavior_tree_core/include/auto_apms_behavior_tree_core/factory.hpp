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
 * @brief Create a BehaviorTree.CPP factory in which some built-in nodes are replaced by implementations of AutoAPMS.
 *
 * `Timeout`, `ReactiveSequence`, `ReactiveFallback`, `Parallel`, `WhileDoElse` and `Switch2` to `Switch6` stop a
 * running child themselves. The originals block the tick until the child is halted, and `Timeout` even halts it on a
 * thread of its own, although only the thread that ticks the tree may use the ROS 2 executor of the tree nodes. Our
 * versions use tryHalt() instead and are RUNNING until the child is halted. Names, ports and results are the same.
 *
 * `Finally` is replaced as well. If the original is halted, it cuts the cleanup short after a single tick or blocks the
 * tick for up to `halt_timeout_msec`. With ours, the parent is RUNNING until the cleanup is done, and
 * `halt_timeout_msec` limits how long this may take (0 means no limit). A parent that doesn't use tryHalt(), like the
 * precondition `_while`, still gets the behavior of the original.
 *
 * Always use this function instead of the constructor.
 * @return Factory with all built-in nodes.
 */
BT::BehaviorTreeFactory createBehaviorTreeFactory();

}  // namespace auto_apms_behavior_tree::core
