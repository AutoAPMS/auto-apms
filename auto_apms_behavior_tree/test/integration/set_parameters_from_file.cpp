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
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include "auto_apms_behavior_tree_core/builder.hpp"
#include "auto_apms_behavior_tree_core/node/node_manifest.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace auto_apms_behavior_tree::core;
using namespace auto_apms_behavior_tree;

// SetParametersFromFile reads a ROS 2 parameter file (once by default, at every tick with reload) and sets the entries
// that match the targeted node (wildcards included) through its set_parameters_atomically service.

class SetParametersFromFileTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    // The targeted node, with a double and a double array declared, served by its own executor
    target_ = std::make_shared<rclcpp::Node>("target", "/robot_a");
    target_->declare_parameter("speed", 0.5);
    target_->declare_parameter("limits", std::vector<double>{1.0, 1.0});
    target_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    target_executor_->add_node(target_);
    target_thread_ = std::thread([this]() { target_executor_->spin(); });

    ros_node_ = std::make_shared<rclcpp::Node>("set_parameters_from_file_test");
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    callback_group_ = ros_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_->add_callback_group(callback_group_, ros_node_->get_node_base_interface());
    builder_ = std::make_unique<TreeBuilder>(ros_node_, callback_group_, executor_);
    NodeManifest manifest;
    NodeManifest::RegistrationOptions options;
    options.class_name = "auto_apms_behavior_tree::SetParametersFromFile";
    manifest.add("SetParametersFromFile", options);
    builder_->registerNodes(manifest);
    directory_ =
      std::filesystem::temp_directory_path() / ("set_parameters_from_file_" + std::to_string(::getpid()) + "_" +
                                                ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::create_directories(directory_);
  }

  void TearDown() override
  {
    target_executor_->cancel();
    target_thread_.join();
    std::filesystem::remove_all(directory_);
  }

  std::string writeFile(const std::string & name, const std::string & content)
  {
    const std::string path = (directory_ / name).string();
    std::ofstream(path) << content;
    return path;
  }

  // Builds a tree with the node for this file and ticks it until it is done
  BT::NodeStatus run(const std::string & node, const std::string & file, const std::string & extra = "")
  {
    const std::string id = "TestTree" + std::to_string(++runs_);  // One tree per run in the same builder
    builder_->mergeString(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"" + id + "\"><SetParametersFromFile node=\"" + node + "\" file=\"" +
        file + "\"" + extra + "/></BehaviorTree></root>",
      true);
    auto tree = builder_->instantiate(id);
    return tick(tree);
  }

  // Ticks the tree until it is done, processing the responses meanwhile
  BT::NodeStatus tick(BT::Tree & tree)
  {
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    for (int i = 0; i < 200 && status == BT::NodeStatus::RUNNING; ++i) {
      status = tree.tickOnce();
      executor_->spin_some(std::chrono::milliseconds(10));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return status;
  }

  rclcpp::Node::SharedPtr target_, ros_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr target_executor_, executor_;
  std::thread target_thread_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  std::unique_ptr<TreeBuilder> builder_;
  std::filesystem::path directory_;
  int runs_ = 0;
};

TEST_F(SetParametersFromFileTest, SetsTheEntriesOfTheNodeIncludingWildcards)
{
  const std::string file = writeFile("preset.yaml", R"(
/**:
  target:
    ros__parameters:
      speed: 1.25
  other:
    ros__parameters:
      speed: 9.0
/robot_a/target:
  ros__parameters:
    limits: [2.0, 3.0]
)");
  EXPECT_EQ(run("/robot_a/target", file), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.25);
  EXPECT_EQ(target_->get_parameter("limits").as_double_array(), (std::vector<double>{2.0, 3.0}));
}

TEST_F(SetParametersFromFileTest, ReadsTheFileOnceWhenTheTreeIsCreated)
{
  const std::string file = writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 1.0\n");
  builder_->mergeString(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"TestTree\"><SetParametersFromFile node=\"/robot_a/target\" file=\"" +
      file + "\"/></BehaviorTree></root>",
    true);
  auto tree = builder_->instantiate("TestTree");
  // Read when the tree was created: removing the file afterwards changes nothing
  std::filesystem::remove(file);
  EXPECT_EQ(tick(tree), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.0);
  // And the values are kept for the next ticks, whatever the file says now
  writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 2.0\n");
  target_->set_parameter(rclcpp::Parameter("speed", 0.5));
  EXPECT_EQ(tick(tree), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.0);
}

TEST_F(SetParametersFromFileTest, ReloadReadsTheFileAtEveryTick)
{
  const std::string file = writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 1.0\n");
  builder_->mergeString(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"TestTree\"><SetParametersFromFile node=\"/robot_a/target\" file=\"" +
      file + "\" reload=\"true\"/></BehaviorTree></root>",
    true);
  auto tree = builder_->instantiate("TestTree");
  EXPECT_EQ(tick(tree), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.0);
  writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 2.0\n");
  EXPECT_EQ(tick(tree), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 2.0);
}

TEST_F(SetParametersFromFileTest, FileNamedByAnEntrySetAtRuntimeIsReadAtTheFirstTick)
{
  const std::string file = writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 1.5\n");
  builder_->mergeString(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"TestTree\"><Sequence><Script code=\"preset := '" + file +
      "'\"/><SetParametersFromFile node=\"/robot_a/target\" file=\"{preset}\"/></Sequence></BehaviorTree></root>",
    true);
  auto tree = builder_->instantiate("TestTree");
  EXPECT_EQ(tick(tree), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.5);
}

TEST_F(SetParametersFromFileTest, AllOrNothing)
{
  // An integer for a double parameter is rejected, and so is the valid entry next to it
  const std::string file =
    writeFile("preset.yaml", "/**:\n  target:\n    ros__parameters:\n      speed: 3\n      limits: [4.0, 4.0]\n");
  EXPECT_EQ(run("/robot_a/target", file), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 0.5);
  EXPECT_EQ(target_->get_parameter("limits").as_double_array(), (std::vector<double>{1.0, 1.0}));
}

TEST_F(SetParametersFromFileTest, IgnoredParametersAreLeftOut)
{
  // 'type' is not declared by the node: setting it would fail the whole atomic call
  const std::string file = writeFile(
    "controller.yaml", "/**:\n  target:\n    ros__parameters:\n      type: pkg/Controller\n      speed: 1.75\n");
  EXPECT_EQ(run("/robot_a/target", file), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 0.5);
  EXPECT_EQ(run("/robot_a/target", file, " ignore=\"type\""), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 1.75);
  // Nothing left: like an empty file
  const std::string only_type =
    writeFile("type.yaml", "/**:\n  target:\n    ros__parameters:\n      type: pkg/Controller\n");
  EXPECT_EQ(run("/robot_a/target", only_type, " ignore=\"type;other\""), BT::NodeStatus::FAILURE);
  EXPECT_EQ(run("/robot_a/target", only_type, " ignore=\"type\" allow_empty=\"true\""), BT::NodeStatus::SUCCESS);
}

TEST_F(SetParametersFromFileTest, NothingForTheNode)
{
  const std::string file = writeFile("preset.yaml", "/**:\n  other:\n    ros__parameters:\n      speed: 9.0\n");
  EXPECT_EQ(run("/robot_a/target", file), BT::NodeStatus::FAILURE);
  EXPECT_EQ(run("/robot_a/target", file, " allow_empty=\"true\""), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(target_->get_parameter("speed").as_double(), 0.5);
}

TEST_F(SetParametersFromFileTest, MissingFileFails)
{
  EXPECT_EQ(run("/robot_a/target", (directory_ / "missing.yaml").string()), BT::NodeStatus::FAILURE);
  EXPECT_EQ(run("/robot_a/target", "package://no_such_package_xyz/config/a.yaml"), BT::NodeStatus::FAILURE);
}
