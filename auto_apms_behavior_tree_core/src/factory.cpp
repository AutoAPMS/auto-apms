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

#include "auto_apms_behavior_tree_core/factory.hpp"

#include <chrono>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "auto_apms_behavior_tree_core/exceptions.hpp"
#include "auto_apms_behavior_tree_core/node/base/ros_node_base.hpp"

namespace auto_apms_behavior_tree::core
{

namespace
{

/// Base of the control nodes that stop a running child themselves. In contrast to the originals, the tick doesn't block
/// until the child is halted. Until then, they are RUNNING and don't tick any child. Apart from that, they behave the
/// same, which is verified by the unit tests.
class NonBlockingControlNode : public BT::ControlNode
{
public:
  using ControlNode::ControlNode;

  static BT::PortsList providedPorts() { return {}; }

  void halt() override
  {
    to_halt_.clear();
    result_ = BT::NodeStatus::IDLE;
    ControlNode::halt();
  }

protected:
  virtual BT::NodeStatus tickChildren() = 0;

  /// If this returns `false`, tickChildren() must return RUNNING. It is called again when the children are halted.
  bool haltWithoutBlocking(std::vector<size_t> children)
  {
    to_halt_ = std::move(children);
    bool halted = true;
    for (const size_t i : to_halt_) halted = tryHalt(*children_nodes_[i]) && halted;
    if (!halted) return false;
    for (const size_t i : to_halt_) haltChild(i);  // Also resets the children that are completed
    to_halt_.clear();
    return true;
  }

  std::vector<size_t> allChildren() const
  {
    std::vector<size_t> children(childrenCount());
    std::iota(children.begin(), children.end(), 0);
    return children;
  }

  /// Return the result as soon as all children are halted
  BT::NodeStatus finish(BT::NodeStatus result)
  {
    result_ = result;
    return haltWithoutBlocking(allChildren()) ? std::exchange(result_, BT::NodeStatus::IDLE) : BT::NodeStatus::RUNNING;
  }

private:
  BT::NodeStatus tick() override final
  {
    if (!to_halt_.empty()) {
      if (!haltWithoutBlocking(to_halt_)) return BT::NodeStatus::RUNNING;
      if (result_ != BT::NodeStatus::IDLE) return std::exchange(result_, BT::NodeStatus::IDLE);
    }
    return tickChildren();
  }

  std::vector<size_t> to_halt_;
  BT::NodeStatus result_ = BT::NodeStatus::IDLE;
};

/// ReactiveSequence goes on to the next child on SUCCESS, ReactiveFallback on FAILURE
template <BT::NodeStatus GO_ON>
class ReactiveNode : public NonBlockingControlNode
{
  using NonBlockingControlNode::NonBlockingControlNode;

  BT::NodeStatus tickChildren() override
  {
    setStatus(BT::NodeStatus::RUNNING);
    bool all_skipped = true;
    for (size_t i = 0; i < childrenCount(); ++i) {
      const BT::NodeStatus status = children_nodes_[i]->executeTick();
      if (status == BT::NodeStatus::IDLE) throw BT::LogicError("[", name(), "]: A child must not return IDLE");
      all_skipped = all_skipped && status == BT::NodeStatus::SKIPPED;
      if (status == BT::NodeStatus::RUNNING) {
        std::vector<size_t> others = allChildren();
        others.erase(others.begin() + i);
        haltWithoutBlocking(others);
        return status;
      }
      if (status == BT::NodeStatus::SKIPPED) {
        haltChild(i);  // Allows to skip it again
      } else if (status != GO_ON) {
        return finish(status);
      }
    }
    return finish(all_skipped ? BT::NodeStatus::SKIPPED : GO_ON);
  }
};

class Parallel : public NonBlockingControlNode
{
public:
  using NonBlockingControlNode::NonBlockingControlNode;

  static BT::PortsList providedPorts() { return BT::ParallelNode::providedPorts(); }

  void halt() override
  {
    clear();
    NonBlockingControlNode::halt();
  }

private:
  BT::NodeStatus tickChildren() override
  {
    const int success_count = getThreshold("success_count");
    const size_t success_threshold = resolveThreshold(success_count);
    const size_t failure_threshold = resolveThreshold(getThreshold("failure_count"));
    if (childrenCount() < success_threshold || childrenCount() < failure_threshold) {
      throw BT::LogicError("[", name(), "]: The number of children is less than a threshold");
    }

    setStatus(BT::NodeStatus::RUNNING);
    size_t skipped = 0;
    for (size_t i = 0; i < childrenCount(); ++i) {
      if (completed_.count(i) == 0) {
        const BT::NodeStatus status = children_nodes_[i]->executeTick();
        if (status == BT::NodeStatus::IDLE) throw BT::LogicError("[", name(), "]: A child must not return IDLE");
        if (status == BT::NodeStatus::SKIPPED) ++skipped;
        if (BT::isStatusCompleted(status)) {
          completed_.insert(i);
          ++(status == BT::NodeStatus::SUCCESS ? succeeded_ : failed_);
        }
      }
      // Skipped children only count as succeeded if the threshold is relative to the number of children
      if (succeeded_ + (success_count < 0 ? skipped : 0) >= success_threshold) {
        clear();
        return finish(BT::NodeStatus::SUCCESS);
      }
      if (childrenCount() - failed_ < success_threshold || failed_ == failure_threshold) {
        clear();
        return finish(BT::NodeStatus::FAILURE);
      }
    }
    return skipped == childrenCount() ? BT::NodeStatus::SKIPPED : BT::NodeStatus::RUNNING;
  }

  int getThreshold(const std::string & port) const
  {
    const BT::Expected<int> threshold = getInput<int>(port);
    if (!threshold) throw BT::RuntimeError("[", name(), "]: ", threshold.error());
    return threshold.value();
  }

  size_t resolveThreshold(int threshold) const
  {
    return threshold < 0 ? std::max(static_cast<int>(childrenCount()) + threshold + 1, 0) : threshold;
  }

  void clear()
  {
    completed_.clear();
    succeeded_ = 0;
    failed_ = 0;
  }

  std::set<size_t> completed_;
  size_t succeeded_ = 0;
  size_t failed_ = 0;
};

class WhileDoElse : public NonBlockingControlNode
{
  using NonBlockingControlNode::NonBlockingControlNode;

  BT::NodeStatus tickChildren() override
  {
    if (childrenCount() != 2 && childrenCount() != 3) {
      throw BT::LogicError("[", name(), "]: WhileDoElse must have 2 or 3 children");
    }
    setStatus(BT::NodeStatus::RUNNING);
    const BT::NodeStatus condition = children_nodes_[0]->executeTick();
    if (condition == BT::NodeStatus::RUNNING) return condition;
    if (condition == BT::NodeStatus::SKIPPED) return finish(condition);

    const size_t selected = condition == BT::NodeStatus::SUCCESS ? 1 : 2;
    if (childrenCount() == 3 && !haltWithoutBlocking({3 - selected})) return BT::NodeStatus::RUNNING;
    const BT::NodeStatus status =
      selected < childrenCount() ? children_nodes_[selected]->executeTick() : BT::NodeStatus::FAILURE;
    return status == BT::NodeStatus::RUNNING ? status : finish(status);
  }
};

template <size_t NUM_CASES>
class Switch : public NonBlockingControlNode
{
public:
  using NonBlockingControlNode::NonBlockingControlNode;

  static BT::PortsList providedPorts() { return BT::SwitchNode<NUM_CASES>::providedPorts(); }

  void halt() override
  {
    running_child_.reset();
    NonBlockingControlNode::halt();
  }

private:
  BT::NodeStatus tickChildren() override
  {
    if (childrenCount() != NUM_CASES + 1) {
      throw BT::LogicError("[", name(), "]: The number of children must be the number of cases + 1 (default)");
    }
    const BT::Expected<std::string> variable = getInput<std::string>("variable");
    size_t match = variable ? 0 : NUM_CASES;
    for (; match < NUM_CASES; ++match) {
      const BT::Expected<std::string> value = getInput<std::string>("case_" + std::to_string(match + 1));
      if (value && BT::details::CheckStringEquality(variable.value(), value.value(), config().enums.get())) break;
    }

    if (running_child_ && running_child_ != match && !haltWithoutBlocking({*running_child_})) {
      return BT::NodeStatus::RUNNING;
    }
    running_child_.reset();
    const BT::NodeStatus status = children_nodes_[match]->executeTick();
    if (status == BT::NodeStatus::RUNNING) running_child_ = match;
    return BT::isStatusCompleted(status) ? finish(status) : status;
  }

  std::optional<size_t> running_child_;
};

/// The original halts its child on a timer thread, but only the thread that ticks the tree may use the ROS 2 executor
/// of the tree nodes. This one halts during the tick. It is RUNNING until the child is halted.
class Timeout : public BT::DecoratorNode
{
public:
  using DecoratorNode::DecoratorNode;

  static BT::PortsList providedPorts() { return BT::TimeoutNode::providedPorts(); }

private:
  BT::NodeStatus tick() override
  {
    if (status() != BT::NodeStatus::RUNNING) {
      const BT::Expected<unsigned> msec = getInput<unsigned>("msec");
      if (!msec) throw BT::RuntimeError("[", name(), "]: ", msec.error());
      timeout_ = std::chrono::milliseconds(msec.value());
      start_ = std::chrono::steady_clock::now();
    } else if (timeout_.count() > 0 && std::chrono::steady_clock::now() - start_ >= timeout_) {
      if (!tryHalt(*child_node_)) return BT::NodeStatus::RUNNING;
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

template <typename T>
void replaceBuiltinNode(BT::BehaviorTreeFactory & factory, const std::string & name)
{
  // BT.CPP only unregisters nodes that are not in this set and offers no other way to change it. The cast is well
  // defined, because the set itself isn't const, and unregisterBuilder() throws if it no longer has an effect.
  // Substitution rules are no alternative: they would also replace nodes of other types that have this instance name.
  std::set<std::string> & builtin_nodes = const_cast<std::set<std::string> &>(factory.builtinNodes());
  builtin_nodes.erase(name);
  factory.unregisterBuilder(name);
  factory.registerNodeType<T>(name);
  builtin_nodes.insert(name);
}

}  // namespace

BT::BehaviorTreeFactory createBehaviorTreeFactory()
{
  BT::BehaviorTreeFactory factory;
  replaceBuiltinNode<ReactiveNode<BT::NodeStatus::SUCCESS>>(factory, "ReactiveSequence");
  replaceBuiltinNode<ReactiveNode<BT::NodeStatus::FAILURE>>(factory, "ReactiveFallback");
  replaceBuiltinNode<Parallel>(factory, "Parallel");
  replaceBuiltinNode<WhileDoElse>(factory, "WhileDoElse");
  replaceBuiltinNode<Switch<2>>(factory, "Switch2");
  replaceBuiltinNode<Switch<3>>(factory, "Switch3");
  replaceBuiltinNode<Switch<4>>(factory, "Switch4");
  replaceBuiltinNode<Switch<5>>(factory, "Switch5");
  replaceBuiltinNode<Switch<6>>(factory, "Switch6");
  replaceBuiltinNode<Timeout>(factory, "Timeout");
  return factory;
}

}  // namespace auto_apms_behavior_tree::core
