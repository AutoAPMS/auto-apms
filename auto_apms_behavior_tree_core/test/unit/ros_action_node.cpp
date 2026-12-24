// Copyright 2026 Robin Müller
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "auto_apms_behavior_tree_core/node/ros_action_node.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace auto_apms_behavior_tree::core;
using namespace std::chrono_literals;

using TestActionT = example_interfaces::action::Fibonacci;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<TestActionT>;

class TestRosActionNode : public RosActionNode<TestActionT>
{
public:
  using RosActionNode::RosActionNode;

  void onHalt() override { ++halts_; }

  BT::NodeStatus onFeedback(const Feedback &) override { return feedback_status_; }

  BT::NodeStatus onResultReceived(const WrappedResult & result) override
  {
    last_result_ = result.code;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus feedback_status_ = BT::NodeStatus::RUNNING;
  int halts_ = 0;
  rclcpp_action::ResultCode last_result_ = rclcpp_action::ResultCode::UNKNOWN;
};

// Client and server share one executor
class RosActionNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = rclcpp::Node::make_shared("test_action_node");
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    server_ = rclcpp_action::create_server<TestActionT>(
      node_, "test_action",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const TestActionT::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<ServerGoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<ServerGoalHandle> handle) {
        EXPECT_FALSE(goal_) << "The previous goal is still active";
        goal_ = handle;
        ++goals_;
      });
    // Canceling takes 10 cycles
    timer_ = node_->create_wall_timer(5ms, [this]() {
      if (!goal_) return;
      if (!goal_->is_canceling()) {
        goal_->publish_feedback(std::make_shared<TestActionT::Feedback>());
      } else if (++canceling_cycles_ == 10) {
        goal_->canceled(std::make_shared<TestActionT::Result>());
        goal_ = nullptr;
        canceling_cycles_ = 0;
      }
    });
    NodeRegistrationOptions options;
    options.topic = "test_action";
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    const RosNodeContext context(
      node_, node_->get_node_base_interface()->get_default_callback_group(), executor_, options);
    action_node_ = std::make_unique<TestRosActionNode>("test", config, context);
  }

  void TearDown() override
  {
    action_node_.reset();
    goal_.reset();  // Aborts the goal, which requires a valid context
    rclcpp::shutdown();
  }

  // Tick until the condition is met and return the number of ticks, or -1 if that takes too long
  template <typename ConditionT>
  int tickUntil(ConditionT condition)
  {
    const auto start = std::chrono::steady_clock::now();
    for (int ticks = 1; std::chrono::steady_clock::now() - start < 5s; ++ticks) {
      status_ = action_node_->executeTick();
      if (condition()) return ticks;
      executor_->spin_once(1ms);
    }
    return -1;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp_action::Server<TestActionT>::SharedPtr server_;
  std::shared_ptr<ServerGoalHandle> goal_;
  rclcpp::TimerBase::SharedPtr timer_;
  int goals_ = 0;
  int canceling_cycles_ = 0;
  std::unique_ptr<TestRosActionNode> action_node_;
  BT::NodeStatus status_ = BT::NodeStatus::IDLE;
};

TEST_F(RosActionNodeTest, FeedbackEndsTheAction)
{
  ASSERT_GT(tickUntil([this]() { return goal_ != nullptr; }), 0);
  action_node_->feedback_status_ = BT::NodeStatus::FAILURE;
  bool canceling_seen = false;
  ASSERT_GT(
    tickUntil([&]() {
      if (status_ == BT::NodeStatus::RUNNING && goal_ && goal_->is_canceling()) {
        canceling_seen = true;
        action_node_->feedback_status_ = BT::NodeStatus::RUNNING;  // Must not revoke the decision
      }
      return status_ != BT::NodeStatus::RUNNING;
    }),
    0);
  EXPECT_EQ(status_, BT::NodeStatus::FAILURE);
  EXPECT_FALSE(goal_);
  EXPECT_TRUE(canceling_seen);  // The tick doesn't block
  EXPECT_EQ(action_node_->last_result_, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(RosActionNodeTest, HaltBlocksUntilCanceled)
{
  ASSERT_GT(tickUntil([this]() { return goal_ != nullptr; }), 0);
  action_node_->haltNode();
  EXPECT_EQ(action_node_->status(), BT::NodeStatus::IDLE);
  EXPECT_FALSE(goal_);
  EXPECT_EQ(action_node_->halts_, 1);
  EXPECT_EQ(action_node_->last_result_, rclcpp_action::ResultCode::CANCELED);
  ASSERT_GT(tickUntil([this]() { return goals_ == 2; }), 0);
}

TEST_F(RosActionNodeTest, TryHaltDoesNotBlock)
{
  ASSERT_GT(tickUntil([this]() { return goal_ != nullptr; }), 0);
  int calls = 1;
  for (; !tryHalt(*action_node_); ++calls) {
    ASSERT_LT(calls, 1000);
    EXPECT_EQ(action_node_->status(), BT::NodeStatus::RUNNING);
    executor_->spin_once(1ms);
  }
  EXPECT_GT(calls, 10);
  EXPECT_EQ(action_node_->status(), BT::NodeStatus::IDLE);
  EXPECT_FALSE(goal_);
  EXPECT_EQ(action_node_->halts_, 1);
  EXPECT_EQ(action_node_->last_result_, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(tryHalt(*action_node_));  // Nothing left to do
  EXPECT_EQ(action_node_->halts_, 1);
  ASSERT_GT(tickUntil([this]() { return goals_ == 2; }), 0);
}

TEST_F(RosActionNodeTest, HaltFinishesWhatTryHaltStarted)
{
  ASSERT_GT(tickUntil([this]() { return goal_ != nullptr; }), 0);
  EXPECT_FALSE(tryHalt(*action_node_));
  action_node_->haltNode();
  EXPECT_EQ(action_node_->status(), BT::NodeStatus::IDLE);
  EXPECT_FALSE(goal_);
  EXPECT_EQ(action_node_->halts_, 1);
}

TEST_F(RosActionNodeTest, TickedAfterTryHalt)
{
  ASSERT_GT(tickUntil([this]() { return goal_ != nullptr; }), 0);
  EXPECT_FALSE(tryHalt(*action_node_));
  ASSERT_GT(tickUntil([this]() { return status_ != BT::NodeStatus::RUNNING; }), 0);
  EXPECT_EQ(status_, BT::NodeStatus::FAILURE);
  EXPECT_FALSE(goal_);
}
