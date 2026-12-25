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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "auto_apms_behavior_tree/exceptions.hpp"
#include "auto_apms_behavior_tree/executor/executor_node.hpp"
#include "auto_apms_behavior_tree/executor/generic_executor_node.hpp"
#include "auto_apms_interfaces/action/start_tree_executor.hpp"
#include "auto_apms_interfaces/srv/get_behavior_library.hpp"
#include "auto_apms_interfaces/srv/set_behavior.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace auto_apms_behavior_tree;
using namespace std::chrono_literals;
using ExecutionResult = GenericTreeExecutorNode::ExecutionResult;
using SetBehavior = auto_apms_interfaces::srv::SetBehavior;
using StartTreeExecutor = auto_apms_interfaces::action::StartTreeExecutor;

namespace
{

std::string tree(const std::string & name, const std::string & body)
{
  return "<BehaviorTree ID=\"" + name + "\">" + body + "</BehaviorTree>";
}

std::string doc(const std::string & trees, const std::string & main = "")
{
  return "<root BTCPP_format=\"4\"" + (main.empty() ? std::string() : " main_tree_to_execute=\"" + main + "\"") + ">" +
         trees + "</root>";
}

class BehaviorLibraryTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions ros_options;
    ros_options.append_parameter_override("tick_rate", 0.01);
    executor_ = std::make_shared<GenericTreeExecutorNode>(
      "behavior_library_test", GenericTreeExecutorNode::Options(ros_options)
                                 .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler")
                                 .enableCommandAction(false)
                                 .enableClearBlackboardService(false));
  }

  ExecutionResult run(const std::string & entry_point = "")
  {
    auto future = executor_->startExecutionFromLibrary(entry_point);
    const auto code = rclcpp::spin_until_future_complete(executor_->getNodePtr(), future, 10s);
    EXPECT_EQ(code, rclcpp::FutureReturnCode::SUCCESS);
    return code == rclcpp::FutureReturnCode::SUCCESS ? future.get() : ExecutionResult::ERROR;
  }

  std::shared_ptr<GenericTreeExecutorNode> executor_;
};

}  // namespace

TEST_F(BehaviorLibraryTest, StartsTreesByNameAndDefaultEntryPoint)
{
  const auto names =
    executor_->setBehavior(doc(tree("Ok", "<AlwaysSuccess/>") + tree("Fail", "<AlwaysFailure/>"), "Ok"));
  EXPECT_EQ(names.size(), 2u);

  EXPECT_EQ(run(), ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(run("Fail"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(run("Ok"), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, LaterBehaviorReplacesTreeOfSameName)
{
  executor_->setBehavior(doc(tree("T", "<AlwaysSuccess/>") + tree("Kept", "<AlwaysSuccess/>"), "T"));
  executor_->setBehavior(doc(tree("T", "<AlwaysFailure/>"), "T"));

  EXPECT_EQ(executor_->getBehaviorLibrary().getAllTreeNames().size(), 2u);
  EXPECT_EQ(run("T"), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(run("Kept"), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, TreeMayReferToTreeSetBefore)
{
  executor_->setBehavior(doc(tree("Inner", "<AlwaysFailure/>"), "Inner"));
  executor_->setBehavior(doc(tree("Outer", "<Inverter><SubTree ID=\"Inner\"/></Inverter>"), "Outer"));

  EXPECT_EQ(run(), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, EntryPointSetsBlackboard)
{
  executor_->setBehavior(doc(tree("Check", "<ScriptCondition code=\"value == 3\"/>"), "Check"));

  EXPECT_EQ(run("Check(value=3)"), ExecutionResult::TREE_SUCCEEDED);
  EXPECT_EQ(run("Check(value=4)"), ExecutionResult::TREE_FAILED);
}

TEST_F(BehaviorLibraryTest, InvalidBehaviorLeavesLibraryUnchanged)
{
  executor_->setBehavior(doc(tree("T", "<AlwaysSuccess/>"), "T"));

  // Unknown node
  EXPECT_THROW(executor_->setBehavior(doc(tree("T", "<NoSuchNode/>"), "T")), exceptions::TreeBuildError);
  // Reference to a tree that doesn't exist
  EXPECT_THROW(executor_->setBehavior(doc(tree("T", "<SubTree ID=\"Missing\"/>"), "T")), std::exception);
  // Entry point naming an unknown tree
  EXPECT_THROW(executor_->setBehavior(doc(tree("U", "<AlwaysFailure/>")), "Missing"), std::exception);

  EXPECT_EQ(executor_->getBehaviorLibrary().getAllTreeNames(), std::vector<std::string>{"T"});
  EXPECT_EQ(run(), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, DerivedExecutorMayRejectBehavior)
{
  struct Executor : GenericTreeExecutorNode
  {
    using GenericTreeExecutorNode::GenericTreeExecutorNode;
    // The new behavior is already part of the library, so it can be built here
    void onSetBehavior() override
    {
      makeTreeConstructorFromLibrary();
      if (behavior_library_entry_point_ == "Rejected") throw std::runtime_error("reason");
    }
    std::string entryPoint() const { return behavior_library_entry_point_; }
  } executor(
    "set_behavior_hook_test", GenericTreeExecutorNode::Options(rclcpp::NodeOptions())
                                .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler"));

  executor.setBehavior(doc(tree("T", "<AlwaysSuccess/>"), "T"));
  EXPECT_THROW(
    executor.setBehavior(doc(tree("T", "<AlwaysFailure/>") + tree("Rejected", "<AlwaysFailure/>"), "Rejected")),
    exceptions::TreeBuildError);

  EXPECT_EQ(executor.entryPoint(), "T");
  EXPECT_EQ(executor.getBehaviorLibrary().getAllTreeNames(), std::vector<std::string>{"T"});
  EXPECT_NE(executor.getBehaviorLibrary().writeToString().find("AlwaysSuccess"), std::string::npos);
}

TEST_F(BehaviorLibraryTest, StartWithoutBehaviorOrUnknownTreeThrows)
{
  EXPECT_THROW(executor_->startExecutionFromLibrary("T"), exceptions::TreeBuildError);
  executor_->setBehavior(doc(tree("T", "<AlwaysSuccess/>"), "T"));
  EXPECT_THROW(executor_->startExecutionFromLibrary("Other"), exceptions::TreeBuildError);

  executor_->clearBehaviorLibrary();
  EXPECT_TRUE(executor_->getBehaviorLibrary().getAllTreeNames().empty());
}

TEST_F(BehaviorLibraryTest, SetBehaviorService)
{
  auto client_node = std::make_shared<rclcpp::Node>("behavior_library_test_client");
  auto client = client_node->create_client<SetBehavior>("behavior_library_test/set_behavior");
  ASSERT_TRUE(client->wait_for_service(5s));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(executor_->getNodePtr());
  exec.add_node(client_node);

  auto call = [&](const std::string & build_request, const std::string & entry_point) {
    auto request = std::make_shared<SetBehavior::Request>();
    request->build_request = build_request;
    request->entry_point = entry_point;
    auto future = client->async_send_request(request);
    EXPECT_EQ(exec.spin_until_future_complete(future, 5s), rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  };

  const auto accepted = call(doc(tree("A", "<AlwaysSuccess/>")), "A");
  EXPECT_TRUE(accepted->success) << accepted->message;
  EXPECT_NE(accepted->message.find("A"), std::string::npos);

  const auto rejected = call(doc(tree("B", "<NoSuchNode/>")), "B");
  EXPECT_FALSE(rejected->success);
  EXPECT_FALSE(rejected->message.empty());

  exec.remove_node(executor_->getNodePtr());
  EXPECT_EQ(run(), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, LibraryAliasIsNoLoadableBuildHandler)
{
  EXPECT_EQ(GenericTreeExecutorNode::PARAM_VALUE_NO_BUILD_HANDLER, StartTreeExecutor::Goal::BUILD_HANDLER_NONE);
  const auto result = executor_->getNodePtr()->set_parameter(
    rclcpp::Parameter("build_handler", StartTreeExecutor::Goal::BUILD_HANDLER_LIBRARY));
  EXPECT_FALSE(result.successful);
}

TEST_F(BehaviorLibraryTest, StartTreeExecutorUsesLibraryOnlyWithAlias)
{
  rclcpp::NodeOptions ros_options;
  ros_options.append_parameter_override("tick_rate", 0.01);
  auto tree_executor = std::make_shared<TreeExecutorNode>(
    "library_goal_test", TreeExecutorNode::Options(ros_options)
                           .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler")
                           .enableCommandAction(false)
                           .enableClearBlackboardService(false));
  tree_executor->setBehavior(doc(tree("A", "<AlwaysSuccess/>")), "A");

  auto client_node = std::make_shared<rclcpp::Node>("library_goal_test_client");
  auto client = rclcpp_action::create_client<StartTreeExecutor>(client_node, "library_goal_test/start");
  ASSERT_TRUE(client->wait_for_action_server(5s));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(tree_executor->getNodePtr());
  exec.add_node(client_node);

  // Returns the tree result, or -1 if the goal was rejected
  auto send = [&](const std::string & build_request, const std::string & build_handler) -> int {
    StartTreeExecutor::Goal goal;
    goal.build_request = build_request;
    goal.build_handler = build_handler;
    auto goal_future = client->async_send_goal(goal);
    EXPECT_EQ(exec.spin_until_future_complete(goal_future, 5s), rclcpp::FutureReturnCode::SUCCESS);
    auto goal_handle = goal_future.get();
    if (!goal_handle) return -1;
    auto result_future = client->async_get_result(goal_handle);
    EXPECT_EQ(exec.spin_until_future_complete(result_future, 10s), rclcpp::FutureReturnCode::SUCCESS);
    return result_future.get().result->tree_result;
  };

  const std::string library = StartTreeExecutor::Goal::BUILD_HANDLER_LIBRARY;
  EXPECT_EQ(send("", library), StartTreeExecutor::Result::TREE_RESULT_SUCCESS);
  EXPECT_EQ(send(doc(tree("B", "<AlwaysFailure/>"), "B"), library), -1);
  // Without the alias, the build handler builds the tree, even if the build request is empty
  EXPECT_EQ(send(doc(tree("B", "<AlwaysFailure/>"), "B"), ""), StartTreeExecutor::Result::TREE_RESULT_FAILURE);
  EXPECT_EQ(send("", ""), -1);

  // Another build handler serves a single goal, the build_handler parameter stays the same
  EXPECT_EQ(
    send("auto_apms_behavior_tree::test_tree::TestTree", "auto_apms_behavior_tree::TreeFromResourceBuildHandler"),
    StartTreeExecutor::Result::TREE_RESULT_SUCCESS);
  EXPECT_EQ(
    tree_executor->getNodePtr()->get_parameter("build_handler").as_string(),
    "auto_apms_behavior_tree::TreeFromStringBuildHandler");
  EXPECT_EQ(send(doc(tree("B", "<AlwaysFailure/>"), "B"), ""), StartTreeExecutor::Result::TREE_RESULT_FAILURE);
}

TEST_F(BehaviorLibraryTest, DerivedExecutorMayRejectSetBehaviorRequest)
{
  struct Executor : GenericTreeExecutorNode
  {
    using GenericTreeExecutorNode::GenericTreeExecutorNode;
    void onSetBehaviorRequest() override { throw std::runtime_error("not now"); }
  } executor(
    "set_behavior_request_test", GenericTreeExecutorNode::Options(rclcpp::NodeOptions())
                                   .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler"));
  auto client_node = std::make_shared<rclcpp::Node>("set_behavior_request_test_client");
  auto client = client_node->create_client<SetBehavior>("set_behavior_request_test/set_behavior");
  ASSERT_TRUE(client->wait_for_service(5s));
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(executor.getNodePtr());
  exec.add_node(client_node);

  auto request = std::make_shared<SetBehavior::Request>();
  request->build_request = doc(tree("T", "<AlwaysSuccess/>"), "T");
  auto future = client->async_send_request(request);
  ASSERT_EQ(exec.spin_until_future_complete(future, 5s), rclcpp::FutureReturnCode::SUCCESS);
  const auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "not now");
  EXPECT_TRUE(executor.getBehaviorLibrary().getAllTreeNames().empty());
}

TEST_F(BehaviorLibraryTest, PreloadsBehaviorsAtStartup)
{
  rclcpp::NodeOptions ros_options;
  ros_options.append_parameter_override("tick_rate", 0.01);
  executor_ = std::make_shared<GenericTreeExecutorNode>(
    "behavior_library_preload_test",
    GenericTreeExecutorNode::Options(ros_options)
      .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler")
      .setDefaultPreloadBehaviors({"tree/auto_apms_behavior_tree::test_tree::TestTree"})
      .enableCommandAction(false)
      .enableClearBlackboardService(false));

  // The behavior was built with its own build handler (TreeFromResourceBuildHandler)
  EXPECT_TRUE(executor_->getBehaviorLibrary().hasTreeName("TestTree"));
  EXPECT_EQ(run(), ExecutionResult::TREE_SUCCEEDED);

  // The loaded build handler is still the one that builds trees from strings
  executor_->setBehavior(doc(tree("A", "<AlwaysFailure/>")), "A");
  EXPECT_EQ(run(), ExecutionResult::TREE_FAILED);
  EXPECT_EQ(run("TestTree"), ExecutionResult::TREE_SUCCEEDED);
}

TEST_F(BehaviorLibraryTest, UnknownPreloadedBehaviorThrows)
{
  rclcpp::NodeOptions ros_options;
  ros_options.append_parameter_override(
    "preload_behaviors", std::vector<std::string>{"tree/auto_apms_behavior_tree::no_such_file::NoSuchTree"});
  EXPECT_THROW(
    std::make_shared<GenericTreeExecutorNode>(
      "behavior_library_unknown_test", GenericTreeExecutorNode::Options(ros_options)),
    exceptions::TreeExecutorError);
}

TEST_F(BehaviorLibraryTest, GetBehaviorLibraryServiceListsTrees)
{
  using GetBehaviorLibrary = auto_apms_interfaces::srv::GetBehaviorLibrary;
  auto client_node = std::make_shared<rclcpp::Node>("behavior_library_get_test_client");
  auto client = client_node->create_client<GetBehaviorLibrary>("behavior_library_test/get_behavior_library");
  ASSERT_TRUE(client->wait_for_service(5s));
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(executor_->getNodePtr());
  exec.add_node(client_node);
  const auto library = [&]() {
    auto future = client->async_send_request(std::make_shared<GetBehaviorLibrary::Request>());
    EXPECT_EQ(exec.spin_until_future_complete(future, 5s), rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  };

  EXPECT_TRUE(library()->trees.empty());
  executor_->setBehavior(doc(tree("A", "<AlwaysSuccess/>") + tree("B", "<AlwaysFailure/>"), "A"));
  auto response = library();
  EXPECT_EQ(response->trees, (std::vector<std::string>{"A", "B"}));
  EXPECT_EQ(response->entry_point, "A");

  executor_->clearBehaviorLibrary();
  response = library();
  EXPECT_TRUE(response->trees.empty());
  EXPECT_TRUE(response->entry_point.empty());
  exec.remove_node(executor_->getNodePtr());
}

TEST_F(BehaviorLibraryTest, SetBehaviorServiceKeepsLoadedBuildHandler)
{
  auto client_node = std::make_shared<rclcpp::Node>("behavior_library_handler_test_client");
  auto client = client_node->create_client<SetBehavior>("behavior_library_test/set_behavior");
  ASSERT_TRUE(client->wait_for_service(5s));
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(executor_->getNodePtr());
  exec.add_node(client_node);

  // Another build handler builds this request only
  auto request = std::make_shared<SetBehavior::Request>();
  request->build_handler = "auto_apms_behavior_tree::TreeFromResourceBuildHandler";
  request->build_request = "auto_apms_behavior_tree::test_tree::TestTree";
  auto future = client->async_send_request(request);
  ASSERT_EQ(exec.spin_until_future_complete(future, 5s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(future.get()->success) << future.get()->message;
  exec.remove_node(executor_->getNodePtr());

  EXPECT_TRUE(executor_->getBehaviorLibrary().hasTreeName("TestTree"));
  EXPECT_EQ(
    executor_->getNodePtr()->get_parameter("build_handler").as_string(),
    "auto_apms_behavior_tree::TreeFromStringBuildHandler");
  // The loaded build handler still builds trees from strings
  executor_->setBehavior(doc(tree("A", "<AlwaysFailure/>")), "A");
  EXPECT_EQ(run(), ExecutionResult::TREE_FAILED);

  EXPECT_THROW(executor_->setBehaviorWithBuildHandler("no_such::BuildHandler", "", "", {}), exceptions::TreeBuildError);
}

TEST_F(BehaviorLibraryTest, OtherBuildHandlersCanBeDisallowed)
{
  rclcpp::NodeOptions ros_options;
  ros_options.append_parameter_override("allow_other_build_handlers", false);
  executor_ = std::make_shared<GenericTreeExecutorNode>(
    "behavior_library_disallow_test", GenericTreeExecutorNode::Options(ros_options)
                                        .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromStringBuildHandler")
                                        .enableCommandAction(false)
                                        .enableClearBlackboardService(false));
  const std::string other = "auto_apms_behavior_tree::TreeFromResourceBuildHandler";
  const std::string request = "auto_apms_behavior_tree::test_tree::TestTree";
  EXPECT_EQ(executor_->getBuildHandlerName(), "auto_apms_behavior_tree::TreeFromStringBuildHandler");
  EXPECT_THROW(executor_->setBehaviorWithBuildHandler(other, request, "", {}), exceptions::TreeBuildError);
  EXPECT_THROW(executor_->makeTreeConstructorWithBuildHandler(other, request), exceptions::TreeBuildError);
  // The current build handler is still allowed
  EXPECT_NO_THROW(executor_->setBehaviorWithBuildHandler(
    executor_->getBuildHandlerName(), doc(tree("A", "<AlwaysSuccess/>")), "A", {}));
}

// An address can only be bound if nobody listens on all addresses or on this one
static bool isFree(const char * address, int port)
{
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  inet_pton(AF_INET, address, &addr.sin_addr);
  const bool free = bind(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0;
  close(fd);
  return free;
}

TEST_F(BehaviorLibraryTest, OnlyThisMachineMayConnectGroot2ByDefault)
{
  const int port = 21667;
  const rclcpp::Node::SharedPtr node = executor_->getNodePtr();
  executor_->setBehavior(doc(tree("T", "<Sleep msec=\"100\"/>"), "T"));
  ASSERT_TRUE(isFree("127.0.0.1", port) && isFree("127.0.0.2", port));

  // The entire network 127.0.0.0/8 belongs to this machine, but only one address of it is used by default
  ASSERT_TRUE(node->set_parameter({"groot2_port", port}).successful);
  auto future = executor_->startExecutionFromLibrary();
  EXPECT_FALSE(isFree("127.0.0.1", port));
  EXPECT_TRUE(isFree("127.0.0.2", port));
  rclcpp::spin_until_future_complete(node, future, 10s);

  ASSERT_TRUE(node->set_parameter({"groot2_address", "*"}).successful);
  future = executor_->startExecutionFromLibrary();
  EXPECT_FALSE(isFree("127.0.0.1", port));
  EXPECT_FALSE(isFree("127.0.0.2", port));
  rclcpp::spin_until_future_complete(node, future, 10s);

  EXPECT_FALSE(node->set_parameter({"groot2_address", ""}).successful);
}
