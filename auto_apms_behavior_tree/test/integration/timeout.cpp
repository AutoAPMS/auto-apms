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

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "auto_apms_behavior_tree/executor/executor_base.hpp"
#include "auto_apms_behavior_tree_core/builder.hpp"
#include "auto_apms_behavior_tree_core/node/node_manifest.hpp"
#include "auto_apms_interfaces/action/start_tree_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace auto_apms_behavior_tree;
using ActionT = auto_apms_interfaces::action::StartTreeExecutor;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
using ExecutionResult = TreeExecutorBase::ExecutionResult;

// Canceling an action takes many ticks and spins the executor of the tree nodes, so it must happen during the tick

class TimeoutTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    // Server that runs until it is canceled and publishes feedback, spun by its own thread like a separate process
    server_node_ = std::make_shared<rclcpp::Node>("timeout_test_server");
    server_ = rclcpp_action::create_server<ActionT>(
      server_node_, "endless/start",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ActionT::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<ServerGoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<ServerGoalHandle> handle) { goals_.push_back({handle, 0}); });
    timer_ = server_node_->create_wall_timer(std::chrono::milliseconds(5), [this]() {
      for (auto it = goals_.begin(); it != goals_.end();) {
        auto & [goal, canceling_cycles] = *it;
        if (!goal->is_canceling()) {
          goal->publish_feedback(std::make_shared<ActionT::Feedback>());
        } else if (++canceling_cycles * 5 >= cancel_duration_ms_) {
          abort_on_cancel_ ? goal->abort(std::make_shared<ActionT::Result>())
                           : goal->canceled(std::make_shared<ActionT::Result>());
          ++canceled_;
          it = goals_.erase(it);
          continue;
        }
        ++it;
      }
    });
    server_exec_.add_node(server_node_);
    server_thread_ = std::thread([this]() { server_exec_.spin(); });

    node_ = std::make_shared<rclcpp::Node>("timeout_test");
    executor_ = std::make_shared<TreeExecutorBase>(node_);
  }

  void TearDown() override
  {
    server_exec_.cancel();
    server_thread_.join();
  }

  ExecutionResult run(const std::string & body)
  {
    core::NodeManifest::RegistrationOptions opts;
    opts.class_name = "auto_apms_behavior_tree::StartExecutor";
    opts.topic = "(input:executor)/start";
    core::NodeManifest manifest;
    manifest.add("StartExecutor", opts);
    core::NodeManifest::RegistrationOptions timeout_opts;
    timeout_opts.class_name = "auto_apms_behavior_tree::Timeout";
    manifest.add("Timeout", timeout_opts);
    core::TreeBuilder builder(
      node_, executor_->getTreeNodeWaitablesCallbackGroupPtr(), executor_->getTreeNodeWaitablesExecutorPtr());
    builder.registerNodes(manifest);
    builder.mergeString("<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\">" + body + "</BehaviorTree></root>");
    auto future = executor_->startExecution(std::make_unique<Tree>(builder.instantiate("Test")), 0.01);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_);
    EXPECT_EQ(exec.spin_until_future_complete(future, std::chrono::seconds(20)), rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  }

  rclcpp::Node::SharedPtr server_node_;
  rclcpp_action::Server<ActionT>::SharedPtr server_;
  std::vector<std::pair<std::shared_ptr<ServerGoalHandle>, int>> goals_;  // With the cycles spent canceling
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::executors::SingleThreadedExecutor server_exec_;
  std::thread server_thread_;
  std::atomic_int canceled_ = 0;
  std::atomic_bool abort_on_cancel_ = false;
  static constexpr int cancel_duration_ms_ = 100;  // Many ticks, as for a vehicle that has to stop
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<TreeExecutorBase> executor_;
};

const std::string ACTION_IN_TIMEOUT =
  "<Timeout msec=\"300\"><StartExecutor executor=\"endless\" build_request=\"\"/></Timeout>";

TEST_F(TimeoutTest, CancelsAction)
{
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(run(ACTION_IN_TIMEOUT), ExecutionResult::TREE_FAILED);
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_EQ(canceled_, 1);
  EXPECT_GE(elapsed.count(), 0.4);
  EXPECT_LT(elapsed.count(), 1.0);
}

TEST_F(TimeoutTest, TwoExpireTogether)
{
  EXPECT_EQ(
    run("<Parallel success_count=\"2\" failure_count=\"2\">" + ACTION_IN_TIMEOUT + ACTION_IN_TIMEOUT + "</Parallel>"),
    ExecutionResult::TREE_FAILED);
  EXPECT_EQ(canceled_, 2);
}

TEST_F(TimeoutTest, ExceptionWhileCancelingEndsTheTreeOnly)
{
  abort_on_cancel_ = true;  // StartExecutor throws if its action aborts
  EXPECT_EQ(run(ACTION_IN_TIMEOUT), ExecutionResult::ERROR);
}

TEST_F(TimeoutTest, PassesTheResultOfTheChildOn)
{
  EXPECT_EQ(run("<Timeout msec=\"500\"><Sleep msec=\"50\"/></Timeout>"), ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(run("<Timeout msec=\"500\"><AlwaysFailure/></Timeout>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(run("<Timeout msec=\"0\"><Sleep msec=\"50\"/></Timeout>"), ExecutionResult::TREE_SUCCEEDED);
  // Starts over in every repetition
  EXPECT_EQ(
    run("<Repeat num_cycles=\"3\"><Timeout msec=\"100\"><Sleep msec=\"60\"/></Timeout></Repeat>"),
    ExecutionResult::TREE_SUCCEEDED);
}
