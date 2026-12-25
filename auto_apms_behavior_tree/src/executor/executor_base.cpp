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

#include "auto_apms_behavior_tree/executor/executor_base.hpp"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <mutex>

#include "auto_apms_behavior_tree_core/node/base/ros_node_base.hpp"
#include "auto_apms_util/container.hpp"
#include "auto_apms_util/logging.hpp"
#include "rcutils/logging.h"

namespace auto_apms_behavior_tree
{

namespace
{

// Failure reasons: a tap on the process's log output passes the warnings and errors logged on a thread to the
// executor running there (if any), then forwards every record to the handler it replaced
thread_local std::string * t_problem_sink = nullptr;
rcutils_logging_output_handler_t g_forward_handler = nullptr;
std::mutex g_tap_mutex;

void logTap(
  const rcutils_log_location_t * location, int severity, const char * name, rcutils_time_point_value_t timestamp,
  const char * format, va_list * args)
{
  if (t_problem_sink && severity >= RCUTILS_LOG_SEVERITY_WARN && format && args) {
    va_list copy;
    va_copy(copy, *args);
    char buf[512];
    if (vsnprintf(buf, sizeof(buf), format, copy) >= 0) *t_problem_sink = buf;
    va_end(copy);
  }
  if (g_forward_handler) g_forward_handler(location, severity, name, timestamp, format, args);
}

// Install the tap unless it is installed already (rclcpp sets its own handler when a context is initialized)
void installLogTap()
{
  std::lock_guard<std::mutex> lock(g_tap_mutex);
  const rcutils_logging_output_handler_t current = rcutils_logging_get_output_handler();
  if (current == logTap) return;
  g_forward_handler = current;
  rcutils_logging_set_output_handler(logTap);
}

// Routes the problems logged on this thread to sink while it lives
class ProblemSinkGuard
{
public:
  explicit ProblemSinkGuard(std::string * sink) : previous_(t_problem_sink) { t_problem_sink = sink; }
  ~ProblemSinkGuard() { t_problem_sink = previous_; }

private:
  std::string * previous_;
};

// The reason for a failed leaf: the problem logged in the same cycle, named after the node unless it names it
std::string describeFailure(const std::string & leaf, const std::string & problem)
{
  if (leaf.empty()) return problem;
  if (problem.empty()) return leaf + " failed";
  const std::string node_name = leaf.substr(leaf.rfind(": ") == std::string::npos ? 0 : leaf.rfind(": ") + 2);
  if (problem.find(node_name) != std::string::npos) return problem;
  return leaf + ": " + problem;
}

}  // namespace

TreeExecutorBase::TreeExecutorBase(
  rclcpp::Node::SharedPtr node_ptr, rclcpp::CallbackGroup::SharedPtr tree_node_callback_group_ptr)
: node_ptr_(node_ptr),
  logger_(node_ptr_->get_logger()),
  tree_node_waitables_callback_group_ptr_(tree_node_callback_group_ptr),
  tree_node_waitables_executor_ptr_(rclcpp::executors::SingleThreadedExecutor::make_shared()),
  global_blackboard_ptr_(TreeBlackboard::create()),
  control_command_(ControlCommand::RUN),
  execution_stopped_(true)
{
  // The behavior tree node callback group is intended to be passed to all nodes and used when adding subscriptions,
  // publishers, services, actions etc. It is associated with a standalone single threaded executor, which is spun in
  // between ticks, to make sure that pending work is executed while the main tick routine is sleeping.
  if (!tree_node_waitables_callback_group_ptr_) {
    tree_node_waitables_callback_group_ptr_ =
      node_ptr_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  }

  // Add the behavior tree node callback group to the internal executor
  tree_node_waitables_executor_ptr_->add_callback_group(
    tree_node_waitables_callback_group_ptr_, get_node_base_interface());
}

std::shared_future<TreeExecutorBase::ExecutionResult> TreeExecutorBase::startExecution(
  TreeConstructor make_tree, double tick_rate_sec, int groot2_port, const std::string & groot2_address)
{
  if (isBusy()) {
    throw exceptions::TreeExecutorError(
      "Cannot start execution with tree '" + getTreeName() + "' currently executing.");
  }

  std::unique_ptr<Tree> tree_ptr;
  try {
    // Lives inside BT::Tree once it is created
    TreeBlackboardSharedPtr main_tree_bb_ptr = TreeBlackboard::create(global_blackboard_ptr_);
    // Create the tree from the provided callback
    tree_ptr = std::make_unique<Tree>(make_tree(main_tree_bb_ptr));
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError(
      "Cannot start execution because creating the tree failed: " + std::string(e.what()));
  }

  // Hand the freshly created tree over to the overload that starts the execution routine.
  return startExecution(std::move(tree_ptr), tick_rate_sec, groot2_port, groot2_address);
}

std::shared_future<TreeExecutorBase::ExecutionResult> TreeExecutorBase::startExecution(
  std::unique_ptr<Tree> tree, double tick_rate_sec, int groot2_port, const std::string & groot2_address)
{
  if (isBusy()) {
    throw exceptions::TreeExecutorError(
      "Cannot start execution with tree '" + getTreeName() + "' currently executing.");
  }
  if (!tree) {
    throw exceptions::TreeExecutorError("Cannot start execution because the provided tree is nullptr.");
  }

  // Take ownership of the already created tree
  tree_ptr_ = std::move(tree);

  // Groot2 publisher
  groot2_publisher_ptr_.reset();
  if (groot2_port != -1) {
    try {
      groot2_publisher_ptr_ = std::make_unique<BT::Groot2Publisher>(*tree_ptr_, groot2_port, groot2_address);
    } catch (const std::exception & e) {
      throw exceptions::TreeExecutorError(
        "Failed to initialize Groot2 publisher with address " + groot2_address + " and port " +
        std::to_string(groot2_port) + ": " + e.what());
    }
  }

  // Tree state observer
  state_observer_ptr_.reset();
  state_observer_ptr_ = std::make_unique<TreeStateObserver>(*tree_ptr_, logger_);
  state_observer_ptr_->enableTransitionToIdle(false);

  /* Start execution timer */

  // Reset state variables
  prev_execution_state_ = getExecutionState();
  control_command_ = ControlCommand::RUN;
  halting_ = false;
  error_ = "";
  termination_reason_ = "";
  failure_reason_ = "";
  cycle_problem_ = "";
  execution_stopped_ = true;
  installLogTap();

  // Create promise for asynchronous execution and configure termination callback
  auto promise_ptr = std::make_shared<std::promise<ExecutionResult>>();
  TerminationCallback termination_callback = [this, promise_ptr](ExecutionResult result, const std::string & msg) {
    RCLCPP_INFO(
      logger_, "Terminating tree '%s' from state %s.", getTreeName().c_str(), toStr(getExecutionState()).c_str());
    if (result == ExecutionResult::ERROR) {
      failure_reason_ = msg;
      RCLCPP_ERROR(logger_, "Termination reason: %s", msg.c_str());
    } else {
      RCLCPP_INFO(logger_, "Termination reason: %s", msg.c_str());
    }
    onTermination(result);  // is evaluated before the timer is cancelled, which means the execution state has not
                            // changed yet during the callback and can be evaluated to inspect the terminal state.
    promise_ptr->set_value(result);
    execution_timer_ptr_->cancel();
    tree_ptr_.reset();  // Release the memory allocated by the tree
  };

  // NOTE: The main callback timer is using the node's default callback group
  const std::chrono::nanoseconds period =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(tick_rate_sec));
  execution_timer_ptr_ = node_ptr_->create_wall_timer(period, [this, period, termination_callback]() {
    // Keep what the tree's nodes log in this cycle, for the failure reason
    cycle_problem_.clear();
    const ProblemSinkGuard sink_guard(&cycle_problem_);

    // Collect and process incoming messages before ticking
    tree_node_waitables_executor_ptr_->spin_all(period);

    // Tick the tree, evaluate control commands and handle the returned tree status
    tick_callback_(termination_callback);
  });
  return promise_ptr->get_future();
}

bool TreeExecutorBase::halt_tree_(const TerminationCallback & termination_callback)
{
  try {
    halting_ = !core::tryHalt(*tree_ptr_->rootNode());
    if (halting_) return false;
    tree_ptr_->haltTree();
  } catch (const std::exception & e) {
#ifdef AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_THROW_ON_TICK_ERROR
    throw;
#endif
    halting_ = false;
    error_ += error_.empty() ? "Error during haltTree() on command " + toStr(control_command_) + ": "
                             : "\nDuring haltTree(), another exception occurred: ";
    error_ += e.what();
  }
  if (error_.empty()) return true;
  termination_callback(ExecutionResult::ERROR, error_);
  return false;
}

void TreeExecutorBase::tick_callback_(TerminationCallback termination_callback)
{
  if (halting_ && !halt_tree_(termination_callback)) return;

  const ExecutionState this_execution_state = getExecutionState();
  if (prev_execution_state_ != this_execution_state) {
    RCLCPP_DEBUG(
      logger_, "Executor for tree '%s' changed state from '%s' to '%s'.", getTreeName().c_str(),
      toStr(prev_execution_state_).c_str(), toStr(this_execution_state).c_str());
    prev_execution_state_ = this_execution_state;
  }

  /* Evaluate control command */

  execution_stopped_ = false;
  bool do_on_tick = true;
  switch (control_command_) {
    case ControlCommand::PAUSE:
      execution_stopped_ = true;
      return;
    case ControlCommand::RUN:
      if (this_execution_state == ExecutionState::STARTING) {
        // Evaluate initial tick callback before ticking for the first time since the timer has been created
        if (!onInitialTick()) {
          do_on_tick = false;
          termination_reason_ = "onInitialTick() returned false.";
        }
      }
      // Evaluate tick callback everytime before actually ticking.
      // This also happens the first time except if onInitialTick() returned false
      if (do_on_tick) {
        if (onTick()) {
          break;
        } else {
          termination_reason_ = "onTick() returned false.";
        }
      }

      // Fall through to terminate if any of the callbacks returned false
      [[fallthrough]];
    case ControlCommand::TERMINATE:
      if (this_execution_state == ExecutionState::HALTED) {
        termination_callback(
          ExecutionResult::TERMINATED_PREMATURELY,
          termination_reason_.empty() ? "Control command was set to TERMINATE." : termination_reason_);
        return;
      }

      // Fall through to halt tree before termination
      [[fallthrough]];
    case ControlCommand::HALT:
      // Check if already halted
      if (this_execution_state != ExecutionState::HALTED) halt_tree_(termination_callback);
      return;
    default:
      throw std::logic_error(
        "Handling control command " + std::to_string(static_cast<int>(control_command_)) + " '" +
        toStr(control_command_) + "' is not implemented.");
  }

  /* Tick the tree instance */

  BT::NodeStatus bt_status = BT::NodeStatus::IDLE;
  const size_t leaf_failures_before_tick = state_observer_ptr_->getLeafFailureCount();
#ifdef AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_THROW_ON_TICK_ERROR
  bt_status = tree_ptr_->tickExactlyOnce();
#else
  try {
    // It is important to tick EXACTLY once to prevent loops induced by BT nodes from blocking
    bt_status = tree_ptr_->tickExactlyOnce();
  } catch (const std::exception & e) {
    error_ = "Ran into an exception during tick: " + std::string(e.what());
    halt_tree_(termination_callback);  // Try to halt tree before aborting
    return;
  }
#endif

  if (!afterTick()) {
    termination_callback(ExecutionResult::TERMINATED_PREMATURELY, "afterTick() returned false.");
    return;
  }

  if (bt_status == BT::NodeStatus::RUNNING) return;

  /* Determine how to handle the behavior tree execution result */

  if (bt_status == BT::NodeStatus::IDLE) throw std::logic_error("bt_status must not be IDLE at this point.");
  const bool success = bt_status == BT::NodeStatus::SUCCESS;
  if (bt_status == BT::NodeStatus::SKIPPED) {
    failure_reason_ = "The root node was skipped, so the tree has no result.";
  } else if (!success) {
    // A leaf that failed in an earlier tick was handled by the tree, so only one of the final tick explains it
    const bool leaf_failed = state_observer_ptr_->getLeafFailureCount() != leaf_failures_before_tick;
    failure_reason_ = describeFailure(leaf_failed ? state_observer_ptr_->getLastFailedLeafName() : "", cycle_problem_);
  }
  switch (onTreeExit(success)) {
    case TreeExitBehavior::TERMINATE:
      termination_callback(
        success ? ExecutionResult::TREE_SUCCEEDED : ExecutionResult::TREE_FAILED,
        "Terminated on tree result " + BT::toStr(bt_status) + ".");
      return;
    case TreeExitBehavior::RESTART:
      control_command_ = ControlCommand::RUN;
      return;
  }

  throw std::logic_error("Execution routine is not intended to proceed to this statement.");
}

bool TreeExecutorBase::onInitialTick() { return true; }

bool TreeExecutorBase::onTick() { return true; }

bool TreeExecutorBase::afterTick() { return true; }

TreeExecutorBase::TreeExitBehavior TreeExecutorBase::onTreeExit(bool /*success*/)
{
  return TreeExitBehavior::TERMINATE;
}

void TreeExecutorBase::onTermination(const ExecutionResult & /*result*/) {}

bool TreeExecutorBase::clearGlobalBlackboard()
{
  ExecutionState curr_state = getExecutionState();
  if (curr_state == ExecutionState::IDLE) {
    global_blackboard_ptr_ = TreeBlackboard::create();
    return true;
  }
  RCLCPP_WARN(
    logger_, "clearGlobalBlackboard() was called when executor is %s, but this is only allowed when IDLE. Ignoring...",
    toStr(curr_state).c_str());
  return false;
}

void TreeExecutorBase::setControlCommand(ControlCommand cmd) { control_command_ = cmd; }

bool TreeExecutorBase::isBusy() { return execution_timer_ptr_ && !execution_timer_ptr_->is_canceled(); }

TreeExecutorBase::ExecutionState TreeExecutorBase::getExecutionState()
{
  if (isBusy()) {
    if (!tree_ptr_) throw std::logic_error("tree_ptr_ cannot be nullptr when execution is started.");
    if (tree_ptr_->rootNode()->status() == BT::NodeStatus::IDLE) {
      // The root node being IDLE here means one of the following:
      // - the tree hasn't been ticked yet since its creation
      // - the tree was halted or just finished executing
      return execution_stopped_ ? ExecutionState::STARTING : ExecutionState::HALTED;
    }
    return execution_stopped_ ? ExecutionState::PAUSED : ExecutionState::RUNNING;
  }
  return ExecutionState::IDLE;
}

std::string TreeExecutorBase::getTreeName()
{
  if (tree_ptr_) return tree_ptr_->subtrees[0]->tree_ID;
  return "NO_TREE_NAME";
}

TreeBlackboardSharedPtr TreeExecutorBase::getGlobalBlackboardPtr() { return global_blackboard_ptr_; }

const std::string & TreeExecutorBase::getFailureReason() const { return failure_reason_; }

TreeStateObserver & TreeExecutorBase::getStateObserver()
{
  if (!state_observer_ptr_) {
    throw exceptions::TreeExecutorError("Cannot get state observer because executor is not busy.");
  }
  return *state_observer_ptr_;
}

rclcpp::Node::SharedPtr TreeExecutorBase::getNodePtr() { return node_ptr_; }

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr TreeExecutorBase::get_node_base_interface()
{
  return node_ptr_->get_node_base_interface();
}

rclcpp::CallbackGroup::SharedPtr TreeExecutorBase::getTreeNodeWaitablesCallbackGroupPtr()
{
  return tree_node_waitables_callback_group_ptr_;
}

rclcpp::executors::SingleThreadedExecutor::SharedPtr TreeExecutorBase::getTreeNodeWaitablesExecutorPtr()
{
  return tree_node_waitables_executor_ptr_;
}

std::string toStr(TreeExecutorBase::ExecutionState state)
{
  switch (state) {
    case TreeExecutorBase::ExecutionState::IDLE:
      return "IDLE";
    case TreeExecutorBase::ExecutionState::STARTING:
      return "STARTING";
    case TreeExecutorBase::ExecutionState::RUNNING:
      return "RUNNING";
    case TreeExecutorBase::ExecutionState::PAUSED:
      return "PAUSED";
    case TreeExecutorBase::ExecutionState::HALTED:
      return "HALTED";
  }
  return "undefined";
}

std::string toStr(TreeExecutorBase::ControlCommand cmd)
{
  switch (cmd) {
    case TreeExecutorBase::ControlCommand::RUN:
      return "RUN";
    case TreeExecutorBase::ControlCommand::PAUSE:
      return "PAUSE";
    case TreeExecutorBase::ControlCommand::HALT:
      return "HALT";
    case TreeExecutorBase::ControlCommand::TERMINATE:
      return "TERMINATE";
  }
  return "undefined";
}

std::string toStr(TreeExecutorBase::TreeExitBehavior behavior)
{
  switch (behavior) {
    case TreeExecutorBase::TreeExitBehavior::TERMINATE:
      return "TERMINATE";
    case TreeExecutorBase::TreeExitBehavior::RESTART:
      return "RESTART";
  }
  return "undefined";
}

std::string toStr(TreeExecutorBase::ExecutionResult result)
{
  switch (result) {
    case TreeExecutorBase::ExecutionResult::TREE_SUCCEEDED:
      return "TREE_SUCCEEDED";
    case TreeExecutorBase::ExecutionResult::TREE_FAILED:
      return "TREE_FAILED";
    case TreeExecutorBase::ExecutionResult::TERMINATED_PREMATURELY:
      return "TERMINATED_PREMATURELY";
    case TreeExecutorBase::ExecutionResult::ERROR:
      return "ERROR";
  }
  return "undefined";
}

}  // namespace auto_apms_behavior_tree
