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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

#include "auto_apms_behavior_tree/executor/executor_base.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

using namespace auto_apms_behavior_tree;
using ExecutionResult = TreeExecutorBase::ExecutionResult;

// The executor explains a failed run: the leaf node that failed in the final tick and the problem it logged

class FailureReasonTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("failure_reason_test");
    executor_ = std::make_shared<TreeExecutorBase>(node_);
    factory_.registerSimpleAction("Succeed", [](BT::TreeNode &) { return BT::NodeStatus::SUCCESS; });
    factory_.registerSimpleAction("FailSilently", [](BT::TreeNode &) { return BT::NodeStatus::FAILURE; });
    factory_.registerSimpleAction("FailWithError", [](BT::TreeNode &) {
      RCLCPP_ERROR(rclcpp::get_logger("failure_reason_test.some_node"), "Vehicle is not armed");
      return BT::NodeStatus::FAILURE;
    });
    factory_.registerSimpleAction("WarnAndSucceed", [](BT::TreeNode &) {
      RCLCPP_WARN(rclcpp::get_logger("failure_reason_test.other"), "Handled problem");
      return BT::NodeStatus::SUCCESS;
    });
  }

  ExecutionResult run(const std::string & body)
  {
    const std::string xml = "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\">" + body + "</BehaviorTree></root>";
    auto future = executor_->startExecution(std::make_unique<Tree>(factory_.createTreeFromText(xml)), 0.01);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_);
    exec.spin_until_future_complete(future, std::chrono::seconds(5));
    return future.get();
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<TreeExecutorBase> executor_;
  BT::BehaviorTreeFactory factory_;
};

TEST_F(FailureReasonTest, LeafAndLoggedProblem)
{
  EXPECT_EQ(run("<Sequence><Succeed/><FailWithError name=\"Arm\"/></Sequence>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(executor_->getFailureReason(), "FailWithError: Arm: Vehicle is not armed");
}

TEST_F(FailureReasonTest, LeafWithoutLoggedProblem)
{
  EXPECT_EQ(run("<FailSilently/>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(executor_->getFailureReason(), "FailSilently failed");
}

TEST_F(FailureReasonTest, ProblemNamingTheNodeIsKeptAsIs)
{
  factory_.registerSimpleAction("Takeoff", [](BT::TreeNode &) {
    RCLCPP_ERROR(rclcpp::get_logger("x"), "Takeoff - rejected by the autopilot");
    return BT::NodeStatus::FAILURE;
  });
  EXPECT_EQ(run("<Takeoff/>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(executor_->getFailureReason(), "Takeoff - rejected by the autopilot");
}

TEST_F(FailureReasonTest, NoReasonOnSuccess)
{
  EXPECT_EQ(run("<WarnAndSucceed/>"), ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(executor_->getFailureReason(), "");
}

TEST_F(FailureReasonTest, OnlyTheFinalTickCounts)
{
  // A failure in a later tick only counts what was logged in that tick
  EXPECT_EQ(
    run("<Sequence><WarnAndSucceed/><Sleep msec=\"30\"/><FailSilently/></Sequence>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(executor_->getFailureReason(), "FailSilently failed");
}
