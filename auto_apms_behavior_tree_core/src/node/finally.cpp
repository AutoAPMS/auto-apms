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

#include "finally.hpp"

#include <thread>
#include <utility>

#include "auto_apms_behavior_tree_core/node/base/ros_node_base.hpp"
#include "rclcpp/logging.hpp"

namespace auto_apms_behavior_tree::core
{

namespace
{
constexpr size_t MAIN_CHILD = 0;
constexpr size_t CLEANUP_CHILD = 1;
const std::string HALT_TIMEOUT_PORT = "halt_timeout_msec";

void logError(const BT::TreeNode & node, const std::string & what, const std::exception_ptr & exception)
{
  std::string reason = "Unknown exception";
  try {
    std::rethrow_exception(exception);
  } catch (const std::exception & e) {
    reason = e.what();
  } catch (...) {
  }
  RCLCPP_ERROR(
    rclcpp::get_logger("auto_apms_behavior_tree_core"), "%s - %s: %s", node.fullPath().c_str(), what.c_str(),
    reason.c_str());
}
}  // namespace

BT::PortsList Finally::providedPorts()
{
  return {BT::InputPort<unsigned>(
    HALT_TIMEOUT_PORT, 0,
    "Maximum time [ms] the cleanup may take if this node is halted. Then, the cleanup is halted as well. 0 = no "
    "limit.")};
}

BT::NodeStatus Finally::tick()
{
  if (childrenCount() != 2) throw BT::LogicError("[", name(), "]: Finally must have 2 children");
  const bool starting = status() != BT::NodeStatus::RUNNING;
  if (starting) {
    reset();
    const BT::Expected<unsigned> msec = getInput<unsigned>(HALT_TIMEOUT_PORT);
    if (!msec) throw BT::RuntimeError("[", name(), "]: ", msec.error());
    halt_timeout_ = std::chrono::milliseconds(msec.value());
  }
  setStatus(BT::NodeStatus::RUNNING);

  if (phase_ == Phase::MAIN) {
    try {
      main_status_ = children_nodes_[MAIN_CHILD]->executeTick();
      if (main_status_ == BT::NodeStatus::IDLE) throw BT::LogicError("[", name(), "]: A child must not return IDLE");
      if (main_status_ == BT::NodeStatus::RUNNING) return main_status_;
    } catch (...) {
      exception_ = std::current_exception();
    }
    if (starting && main_status_ == BT::NodeStatus::SKIPPED) {
      resetStatus();  // Nothing was done, so there is nothing to clean up
      return BT::NodeStatus::SKIPPED;
    }
    phase_ = exception_ ? Phase::HALT_MAIN : Phase::CLEANUP;  // Otherwise, main is completed
  }
  if (!finish()) return BT::NodeStatus::RUNNING;

  resetChildren();
  phase_ = Phase::MAIN;
  if (exception_) {
    resetStatus();  // Otherwise, halting the tree would run the cleanup again
    std::rethrow_exception(std::exchange(exception_, nullptr));
  }
  if (cleanup_status_ == BT::NodeStatus::FAILURE) return cleanup_status_;
  if (main_status_ == BT::NodeStatus::SKIPPED) resetStatus();  // Isn't done by BT.CPP
  return main_status_;
}

bool Finally::finish()
{
  if (phase_ == Phase::HALT_MAIN) {
    if (!tryHaltChild(MAIN_CHILD)) return false;
    phase_ = Phase::CLEANUP;
  }
  if (phase_ == Phase::CLEANUP) {
    try {
      cleanup_status_ = children_nodes_[CLEANUP_CHILD]->executeTick();
      if (cleanup_status_ == BT::NodeStatus::RUNNING) return false;
    } catch (...) {
      exception_ = std::current_exception();  // Replaces the one of main
    }
    phase_ = Phase::HALT_CHILDREN;
  }
  if (phase_ == Phase::HALT_CHILDREN) {
    // Has no effect on completed children, but one that threw or was skipped may still be running
    const bool main_halted = tryHaltChild(MAIN_CHILD);
    if (!tryHaltChild(CLEANUP_CHILD) || !main_halted) return false;
    phase_ = Phase::DONE;
  }
  return true;
}

bool Finally::prepareHalt()
{
  if (phase_ == Phase::DONE) return true;
  if (phase_ == Phase::MAIN || phase_ == Phase::HALT_MAIN) {
    phase_ = Phase::HALT_MAIN;
    if (!tryHaltChild(MAIN_CHILD)) return false;
    phase_ = Phase::CLEANUP;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!halt_start_) halt_start_ = now;
  if (phase_ == Phase::CLEANUP && halt_timeout_.count() > 0 && now - *halt_start_ >= halt_timeout_) {
    RCLCPP_ERROR(
      rclcpp::get_logger("auto_apms_behavior_tree_core"), "%s - The cleanup didn't finish within %s=%ld. Halting it.",
      fullPath().c_str(), HALT_TIMEOUT_PORT.c_str(), static_cast<long>(halt_timeout_.count()));
    phase_ = Phase::HALT_CHILDREN;
  }
  if (!finish()) return false;

  // There is nobody to return the result to
  if (exception_) {
    logError(*this, "Exception while being halted", std::exchange(exception_, nullptr));
  } else if (cleanup_status_ == BT::NodeStatus::FAILURE) {
    RCLCPP_ERROR(
      rclcpp::get_logger("auto_apms_behavior_tree_core"), "%s - The cleanup failed while being halted.",
      fullPath().c_str());
  }
  return true;
}

void Finally::halt()
{
  // Only if the parent doesn't use tryHalt(), e.g. the precondition _while. Then, there are no following ticks. Like
  // the original, tick the cleanup once and only block if a timeout is set.
  if (status() == BT::NodeStatus::RUNNING && phase_ != Phase::DONE) {
    using std::chrono_literals::operator""ms;
    if (phase_ == Phase::MAIN || phase_ == Phase::HALT_MAIN) {
      try {
        haltChild(MAIN_CHILD);
      } catch (...) {
        logError(*this, "Failed to halt main", std::current_exception());
      }
      phase_ = Phase::CLEANUP;
    }
    const auto end = std::chrono::steady_clock::now() + halt_timeout_;
    while (!prepareHalt() && std::chrono::steady_clock::now() + 10ms < end) std::this_thread::sleep_for(10ms);
  }
  reset();
  ControlNode::halt();
}

bool Finally::tryHaltChild(size_t index)
{
  try {
    return tryHalt(*children_nodes_[index]);
  } catch (...) {
    logError(*this, "Failed to halt " + children_nodes_[index]->name(), std::current_exception());
  }
  try {
    haltChild(index);
  } catch (...) {
    logError(*this, "Failed to halt " + children_nodes_[index]->name(), std::current_exception());
  }
  return true;
}

void Finally::reset()
{
  phase_ = Phase::MAIN;
  main_status_ = BT::NodeStatus::IDLE;
  cleanup_status_ = BT::NodeStatus::IDLE;
  exception_ = nullptr;
  halt_start_.reset();
}

}  // namespace auto_apms_behavior_tree::core
