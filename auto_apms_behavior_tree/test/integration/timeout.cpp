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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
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
#include "std_srvs/srv/trigger.hpp"

using namespace auto_apms_behavior_tree;
using ActionT = auto_apms_interfaces::action::StartTreeExecutor;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
using ExecutionResult = TreeExecutorBase::ExecutionResult;

// Canceling an action takes many ticks. Timeout and the executor use tryHalt(), so everything else goes on meanwhile.

// Records the longest time between two ticks
class TestExecutor : public TreeExecutorBase
{
public:
  using TreeExecutorBase::TreeExecutorBase;

  double max_tick_gap_ = 0;

private:
  bool onTick() override
  {
    const auto now = std::chrono::steady_clock::now();
    if (last_tick_) max_tick_gap_ = std::max(max_tick_gap_, std::chrono::duration<double>(now - *last_tick_).count());
    last_tick_ = now;
    return true;
  }

  std::optional<std::chrono::steady_clock::time_point> last_tick_;
};

class TimeoutTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    // Server that runs until it is canceled (if endless) and publishes feedback, spun by its own thread like a separate
    // process
    server_node_ = std::make_shared<rclcpp::Node>("timeout_test_server");
    server_ = rclcpp_action::create_server<ActionT>(
      server_node_, "endless/start",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ActionT::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<ServerGoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<ServerGoalHandle> handle) {
        if (!goals_.empty()) overlap_ = true;
        goals_.push_back({handle, 0});
      });
    service_ = server_node_->create_service<std_srvs::srv::Trigger>(
      "trigger", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (!goals_.empty()) overlap_ = true;
        res->success = true;
      });
    timer_ = server_node_->create_wall_timer(std::chrono::milliseconds(5), [this]() {
      for (auto it = goals_.begin(); it != goals_.end();) {
        auto & [goal, canceling_cycles] = *it;
        if (!goal->is_canceling() && !endless_) {
          const auto result = std::make_shared<ActionT::Result>();
          result->tree_result = ActionT::Result::TREE_RESULT_SUCCESS;
          goal->succeed(result);
          ++succeeded_;
          it = goals_.erase(it);
          continue;
        }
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
    executor_ = std::make_shared<TestExecutor>(node_);
  }

  void TearDown() override
  {
    server_exec_.cancel();
    server_thread_.join();
  }

  std::shared_future<ExecutionResult> start(const std::string & body)
  {
    core::NodeManifest::RegistrationOptions opts;
    opts.class_name = "auto_apms_behavior_tree::StartExecutor";
    opts.topic = "(input:executor)/start";
    opts.request_timeout = std::chrono::duration<double>(request_timeout_);
    core::NodeManifest manifest;
    manifest.add("StartExecutor", opts);
    core::NodeManifest::RegistrationOptions while_opts;
    while_opts.class_name = "auto_apms_behavior_tree::While";
    manifest.add("While", while_opts);
    core::NodeManifest::RegistrationOptions trigger_opts;
    trigger_opts.class_name = "auto_apms_behavior_tree::SetTrigger";
    trigger_opts.topic = "trigger";
    manifest.add("SetTrigger", trigger_opts);
    core::TreeBuilder builder(
      node_, executor_->getTreeNodeWaitablesCallbackGroupPtr(), executor_->getTreeNodeWaitablesExecutorPtr());
    builder.registerNodes(manifest);
    builder.mergeString("<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\">" + body + "</BehaviorTree></root>");
    return executor_->startExecution(std::make_unique<Tree>(builder.instantiate("Test", blackboard_)), 0.01);
  }

  ExecutionResult finish(std::shared_future<ExecutionResult> future)
  {
    // Longest time the main loop didn't spin
    auto last = std::chrono::steady_clock::now();
    const auto on_spin = [&]() {
      const auto now = std::chrono::steady_clock::now();
      max_gap_ = std::max(max_gap_, std::chrono::duration<double>(now - last).count());
      last = now;
    };
    const auto heartbeat = node_->create_wall_timer(std::chrono::milliseconds(5), on_spin);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_);
    EXPECT_EQ(exec.spin_until_future_complete(future, std::chrono::seconds(20)), rclcpp::FutureReturnCode::SUCCESS);
    on_spin();
    return future.get();
  }

  ExecutionResult run(const std::string & body) { return finish(start(body)); }

  TreeBlackboardSharedPtr blackboard_ = TreeBlackboard::create();
  rclcpp::Node::SharedPtr server_node_;
  rclcpp_action::Server<ActionT>::SharedPtr server_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
  std::vector<std::pair<std::shared_ptr<ServerGoalHandle>, int>> goals_;  // With the cycles spent canceling
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::executors::SingleThreadedExecutor server_exec_;
  std::thread server_thread_;
  std::atomic_int canceled_ = 0;
  std::atomic_int succeeded_ = 0;
  std::atomic_bool endless_ = true;
  std::atomic_bool abort_on_cancel_ = false;
  std::atomic_bool overlap_ = false;  // Something was started while an action was still running
  double request_timeout_ = 5;
  double max_gap_ = 0;
  std::atomic_int cancel_duration_ms_ = 100;  // Many ticks, as for a vehicle that has to stop
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<TestExecutor> executor_;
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

TEST_F(TimeoutTest, MainLoopAndTreeGoOnWhileCanceling)
{
  cancel_duration_ms_ = 500;
  EXPECT_EQ(run(ACTION_IN_TIMEOUT), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(canceled_, 1);
  EXPECT_LT(max_gap_, 0.2);
  EXPECT_LT(executor_->max_tick_gap_, 0.2);
}

TEST_F(TimeoutTest, CancelsAllActionsAtTheSameTime)
{
  cancel_duration_ms_ = 500;
  const std::string action = "<StartExecutor executor=\"endless\" build_request=\"\"/>";
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(
    run("<Timeout msec=\"300\"><Parallel success_count=\"2\">" + action + action + "</Parallel></Timeout>"),
    ExecutionResult::TREE_FAILED);
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_EQ(canceled_, 2);
  EXPECT_LT(elapsed.count(), 1.2);
}

TEST_F(TimeoutTest, HaltFinishesWhatTryHaltStarted)
{
  // The precondition _while doesn't know tryHalt(). It halts Timeout while that is still canceling.
  cancel_duration_ms_ = 700;
  const auto timer =
    node_->create_wall_timer(std::chrono::milliseconds(500), [this]() { blackboard_->set("a", false); });
  blackboard_->set("a", true);
  EXPECT_EQ(
    run("<Fallback><ForceFailure _while=\"a\">" + ACTION_IN_TIMEOUT + "</ForceFailure><SetTrigger/></Fallback>"),
    ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);
  EXPECT_GE(max_gap_, 0.3);
}

TEST_F(TimeoutTest, NextNodeStartsAfterCanceling)
{
  cancel_duration_ms_ = 500;  // Longer than the second Timeout, which must not run in the meantime
  EXPECT_EQ(
    run("<Fallback>" + ACTION_IN_TIMEOUT + ACTION_IN_TIMEOUT + "<SetTrigger/></Fallback>"),
    ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(canceled_, 2);
  EXPECT_FALSE(overlap_);
}

TEST_F(TimeoutTest, LateResultIsIgnored)
{
  // The first goal is still canceling when the node sends the second one. Its result arrives at 0.55 s or later.
  request_timeout_ = 0.1;
  cancel_duration_ms_ = 250;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(
    run("<RetryUntilSuccessful num_attempts=\"2\">" + ACTION_IN_TIMEOUT + "</RetryUntilSuccessful>"),
    ExecutionResult::TREE_FAILED);
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_TRUE(overlap_);
  EXPECT_GE(elapsed.count(), 0.75);
  EXPECT_LT(elapsed.count(), 1.5);
}

TEST_F(TimeoutTest, TerminatingWaitsForTheAction)
{
  cancel_duration_ms_ = 500;
  auto future = start("<StartExecutor executor=\"endless\" build_request=\"\"/>");
  const auto timer = node_->create_wall_timer(std::chrono::milliseconds(200), [this]() {
    executor_->setControlCommand(TreeExecutorBase::ControlCommand::TERMINATE);
  });
  EXPECT_EQ(finish(future), ExecutionResult::TERMINATED_PREMATURELY);
  EXPECT_EQ(canceled_, 1);
  EXPECT_LT(max_gap_, 0.2);
}

TEST_F(TimeoutTest, ResumingWaitsUntilHalted)
{
  cancel_duration_ms_ = 500;
  auto future = start("<StartExecutor executor=\"endless\" build_request=\"\"/>");
  using Command = TreeExecutorBase::ControlCommand;
  int cycle = 0;
  int canceled_before_resuming = -1;
  const auto timer = node_->create_wall_timer(std::chrono::milliseconds(100), [&]() {
    ++cycle;
    if (cycle == 2) executor_->setControlCommand(Command::HALT);
    if (cycle == 4) executor_->setControlCommand(Command::RUN);  // Still canceling
    if (cycle == 5) canceled_before_resuming = canceled_;
    if (cycle == 11) executor_->setControlCommand(Command::TERMINATE);
  });
  EXPECT_EQ(finish(future), ExecutionResult::TERMINATED_PREMATURELY);
  EXPECT_EQ(canceled_before_resuming, 0);
  EXPECT_EQ(canceled_, 2);  // Was started again
  EXPECT_FALSE(overlap_);
}

TEST_F(TimeoutTest, DestroyingTheExecutorWaitsForTheAction)
{
  start("<StartExecutor executor=\"endless\" build_request=\"\"/>");
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_);
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(200)) {
    exec.spin_once(std::chrono::milliseconds(10));
  }
  executor_.reset();
  EXPECT_EQ(canceled_, 1);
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

// Finally's cleanup waits for responses, which are only processed between the ticks
const std::string FINALLY =
  "<Finally><StartExecutor executor=\"endless\" build_request=\"\"/>"
  "<Sequence><SetTrigger/><Script code=\"cleanup_done := true\"/></Sequence></Finally>";

TEST_F(TimeoutTest, FinallyCleansUpAfterTheActionIsCanceled)
{
  cancel_duration_ms_ = 500;
  EXPECT_EQ(run("<Timeout msec=\"200\">" + FINALLY + "</Timeout>"), ExecutionResult::TREE_FAILED);
  EXPECT_TRUE(blackboard_->get<bool>("cleanup_done"));
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);  // The service isn't called before the action is canceled
  EXPECT_LT(max_gap_, 0.2);
  EXPECT_LT(executor_->max_tick_gap_, 0.2);
}

TEST_F(TimeoutTest, FinallyCleansUpWhenTerminated)
{
  cancel_duration_ms_ = 500;
  auto future = start(FINALLY);
  const auto timer = node_->create_wall_timer(std::chrono::milliseconds(200), [this]() {
    executor_->setControlCommand(TreeExecutorBase::ControlCommand::TERMINATE);
  });
  EXPECT_EQ(finish(future), ExecutionResult::TERMINATED_PREMATURELY);
  EXPECT_TRUE(blackboard_->get<bool>("cleanup_done"));
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);
  EXPECT_LT(max_gap_, 0.2);
}

TEST_F(TimeoutTest, FinallyCleansUpWithAnAction)
{
  endless_ = false;
  EXPECT_EQ(
    run(
      "<Timeout msec=\"100\"><Finally><Sleep msec=\"5000\"/>"
      "<StartExecutor executor=\"endless\" build_request=\"\"/></Finally></Timeout>"),
    ExecutionResult::TREE_FAILED);
  EXPECT_EQ(succeeded_, 1);
  EXPECT_EQ(canceled_, 0);
  EXPECT_LT(max_gap_, 0.2);
}

// The condition gets false after 200 ms. If toggled, it is true again after 400 ms.
class WhileTest : public TimeoutTest
{
protected:
  std::shared_future<ExecutionResult> startWithCondition(const std::string & body, bool toggle = false)
  {
    blackboard_->set("condition", true);
    condition_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), [this, toggle]() {
      ++cycle_;
      blackboard_->set("condition", toggle && cycle_ > 1);
    });
    return start(body);
  }

  rclcpp::TimerBase::SharedPtr condition_timer_;
  int cycle_ = 0;
};

const std::string ACTION_IN_WHILE =
  "<While code=\"condition\"><StartExecutor executor=\"endless\" build_request=\"\"/></While>";

TEST_F(WhileTest, HaltsWithoutBlocking)
{
  cancel_duration_ms_ = 500;
  // Fallback goes on after a child was skipped, and SetTrigger checks that the action isn't running any more
  EXPECT_EQ(
    finish(startWithCondition("<Fallback>" + ACTION_IN_WHILE + "<SetTrigger/></Fallback>")),
    ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);
  EXPECT_LT(max_gap_, 0.2);
  EXPECT_LT(executor_->max_tick_gap_, 0.2);
}

TEST_F(WhileTest, HaltsCompletelyIfTheConditionIsTrueAgain)
{
  cancel_duration_ms_ = 500;
  // Sequence only goes on if the child was skipped and didn't fail
  EXPECT_EQ(
    finish(startWithCondition("<Sequence>" + ACTION_IN_WHILE + "<SetTrigger/></Sequence>", true)),
    ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);
}

TEST_F(WhileTest, BehavesLikeThePrecondition)
{
  for (const std::string open : {"<While code=\"a\">", "<ForceSuccess _while=\"a\">"}) {
    const std::string close = open.find("While ") != std::string::npos ? "</While>" : "</ForceSuccess>";
    const auto tree = [&](const std::string & a) {
      return "<Sequence><Script code=\"a:=" + a + "; b:=0\"/>" + open + "<Script code=\"b:=1\"/>" + close +
             "<ScriptCondition code=\"b==1\"/></Sequence>";
    };
    EXPECT_EQ(run(tree("true")), ExecutionResult::TREE_SUCCEEDED) << open;
    EXPECT_EQ(run(tree("false")), ExecutionResult::TREE_FAILED) << open;  // Skipped, so b is still 0
  }
  EXPECT_EQ(run("<While code=\"true\"><AlwaysFailure/></While>"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(run("<While code=\"unknown == 1\"><AlwaysSuccess/></While>"), ExecutionResult::ERROR);
  EXPECT_ANY_THROW(run("<While code=\"1 +\"><AlwaysSuccess/></While>"));  // Already when the tree is created
}

TEST_F(WhileTest, TreeFailsIfTheRootIsSkipped)
{
  for (const std::string root :
       {"<AlwaysSuccess _while=\"false\"/>", "<While code=\"false\"><AlwaysSuccess/></While>"}) {
    EXPECT_EQ(run(root), ExecutionResult::TREE_FAILED);
    EXPECT_NE(executor_->getFailureReason().find("skipped"), std::string::npos);
  }
}

// Each node halts the action after 200 ms, then SetTrigger checks that the action isn't running any more
class ReplacedNodesTest : public WhileTest, public ::testing::WithParamInterface<std::pair<std::string, std::string>>
{
};

TEST_P(ReplacedNodesTest, HaltsWithoutBlocking)
{
  cancel_duration_ms_ = 500;
  EXPECT_EQ(finish(startWithCondition(GetParam().second)), ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(canceled_, 1);
  EXPECT_FALSE(overlap_);
  EXPECT_LT(max_gap_, 0.2);
  EXPECT_LT(executor_->max_tick_gap_, 0.2);
}

const std::string ACTION = "<StartExecutor executor=\"endless\" build_request=\"\"/>";
const std::string CONDITION = "<ScriptCondition code=\"condition\"/>";
INSTANTIATE_TEST_SUITE_P(
  All, ReplacedNodesTest,
  ::testing::Values(
    std::pair(
      "ReactiveSequence",
      "<Fallback><ReactiveSequence>" + CONDITION + ACTION + "</ReactiveSequence><SetTrigger/></Fallback>"),
    std::pair(
      "ReactiveFallback", "<Sequence><ReactiveFallback><Inverter>" + CONDITION + "</Inverter>" + ACTION +
                            "</ReactiveFallback><SetTrigger/></Sequence>"),
    std::pair(
      "Parallel",
      "<Sequence><Parallel success_count=\"1\"><Sleep msec=\"200\"/>" + ACTION + "</Parallel><SetTrigger/></Sequence>"),
    std::pair("WhileDoElse", "<WhileDoElse>" + CONDITION + ACTION + "<SetTrigger/></WhileDoElse>"),
    std::pair(
      "Switch2",
      "<Sequence><Script code=\"case:='a'\"/><Parallel><Switch2 variable=\"{case}\" case_1=\"a\" case_2=\"b\">" +
        ACTION +
        "<SetTrigger/><AlwaysFailure/></Switch2><Script _skipIf=\"condition\" "
        "code=\"case:='b'\"/></Parallel></Sequence>")),
  [](const auto & info) { return info.param.first; });
