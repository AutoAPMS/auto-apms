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

#include <gtest/gtest.h>

#include <map>
#include <random>
#include <string>
#include <vector>

#include "auto_apms_behavior_tree_core/node/base/ros_action_node_base.hpp"

using namespace auto_apms_behavior_tree::core;
using Status = BT::NodeStatus;

// Everything the leaves do during a run
struct Recorder
{
  std::mt19937 rng;
  int halt_ticks = 0;  // How many ticks the leaves need until they can be halted without blocking
  int tick = 0;
  bool in_tick = false;
  int leaf_ticks = 0;
  int starts_without_tick = 0;  // The tree was halted before, but remembered something
  std::vector<std::string> events;
  int blocking_halts = 0;
  int ticks_while_halting = 0;
  std::map<std::string, int> preparing;  // Running leaves that are being halted, with the number of calls
  int longest_preparation = 0;
};

// Returns random results
class Leaf : public RosActionNodeBase
{
public:
  Leaf(const std::string & name, const Config & config, const Context & context, Recorder * recorder)
  : RosActionNodeBase(name, config, context), r_(*recorder)
  {
  }

  static BT::PortsList providedPorts() { return {}; }

  bool prepareHalt() override
  {
    int & calls = r_.preparing[name()];
    r_.longest_preparation = std::max(r_.longest_preparation, ++calls);
    return calls > r_.halt_ticks;
  }

private:
  BT::NodeStatus tick() override
  {
    if (!r_.preparing.empty()) ++r_.ticks_while_halting;
    ++r_.leaf_ticks;
    constexpr Status RESULTS[] = {Status::RUNNING, Status::RUNNING, Status::SUCCESS, Status::FAILURE, Status::SKIPPED};
    Status result = RESULTS[r_.rng() % 5];
    if (result == Status::SKIPPED && status() == Status::RUNNING) result = Status::RUNNING;
    r_.events.push_back(std::to_string(r_.tick) + " tick " + name() + " " + BT::toStr(result));
    return result;
  }

  void halt() override
  {
    if (r_.in_tick && r_.halt_ticks > 0 && r_.preparing[name()] <= r_.halt_ticks) ++r_.blocking_halts;
    r_.preparing.erase(name());
    r_.events.push_back(std::to_string(r_.tick) + " halt " + name());
    resetStatus();
  }

  Recorder & r_;
};

class FactoryTest : public ::testing::TestWithParam<std::string>
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Random tree in which every inner node is the tested one
  static std::string randomTree(std::mt19937 & rng, int depth, int & leaves)
  {
    const std::string node = GetParam();
    size_t children = 1 + rng() % 4;
    std::string ports;
    if (node == "WhileDoElse") children = 2 + rng() % 2;
    if (node == "Parallel") {
      const auto threshold = [&]() {
        return std::to_string(static_cast<int>(rng() % (2 * children + 1)) - static_cast<int>(children));
      };
      ports = " success_count=\"" + threshold() + "\" failure_count=\"" + threshold() + "\"";
    }
    if (node.rfind("Switch", 0) == 0) {
      const int cases = node.back() - '0';
      children = cases + 1;
      ports = " variable=\"{variable}\"";
      for (int i = 1; i <= cases; ++i) ports += " case_" + std::to_string(i) + "=\"" + std::to_string(i) + "\"";
    }
    std::string xml = "<" + node + ports + ">";
    for (size_t i = 0; i < children; ++i) {
      xml += depth > 0 && rng() % 3 == 0 ? randomTree(rng, depth - 1, leaves)
                                         : "<Leaf name=\"" + std::to_string(leaves++) + "\"/>";
    }
    return xml + "</" + node + ">";
  }

  void run(BT::BehaviorTreeFactory factory, const std::string & xml, Recorder & recorder)
  {
    const RosNodeContext context(ros_node_, nullptr, nullptr, NodeRegistrationOptions());
    factory.registerNodeType<Leaf>("Leaf", context, &recorder);
    const auto blackboard = BT::Blackboard::create();
    auto tree = factory.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\">" + xml + "</BehaviorTree></root>", blackboard);
    std::mt19937 rng(recorder.rng());
    for (recorder.tick = 0; recorder.tick < 60; ++recorder.tick) {
      blackboard->set("variable", std::to_string(rng() % 7));
      const bool start = rng() % 10 == 0;
      if (start) tree.haltTree();
      recorder.leaf_ticks = 0;
      Status status = Status::IDLE;
      recorder.in_tick = true;
      try {
        status = tree.tickExactlyOnce();
        recorder.in_tick = false;
        if (start && recorder.leaf_ticks == 0) ++recorder.starts_without_tick;
      } catch (const std::exception &) {
        recorder.in_tick = false;
        recorder.events.push_back("exception");
        tree.haltTree();
      }
      recorder.events.push_back(std::to_string(recorder.tick) + " tree " + BT::toStr(status));
      if (recorder.halt_ticks == 0) {
        BT::applyRecursiveVisitor(tree.rootNode(), [&](BT::TreeNode * n) {
          recorder.events.push_back(n->name() + " " + BT::toStr(n->status()));
        });
      }
    }
  }

  rclcpp::Node::SharedPtr ros_node_ = rclcpp::Node::make_shared("test_factory");
};

TEST_P(FactoryTest, BehavesLikeTheOriginal)
{
  std::mt19937 rng(1);
  for (int i = 0; i < 300; ++i) {
    int leaves = 0;
    const std::string xml = randomTree(rng, 2, leaves);
    Recorder original, own;
    original.rng.seed(i);
    own.rng.seed(i);
    run(BT::BehaviorTreeFactory(), xml, original);
    run(createBehaviorTreeFactory(), xml, own);
    ASSERT_EQ(original.events, own.events) << xml;
    ASSERT_GT(own.events.size(), 60u);
  }
}

TEST_P(FactoryTest, TickNeverBlocksWhileHalting)
{
  std::mt19937 rng(2);
  int longest_preparation = 0;
  int blocked_by_original = 0;
  for (int i = 0; i < 300; ++i) {
    int leaves = 0;
    const bool nested = i % 2 == 0;
    const std::string xml = randomTree(rng, nested ? 2 : 0, leaves);
    Recorder original, own;
    original.rng.seed(i);
    own.rng.seed(i);
    original.halt_ticks = own.halt_ticks = 3;
    run(BT::BehaviorTreeFactory(), xml, original);
    run(createBehaviorTreeFactory(), xml, own);
    blocked_by_original += original.blocking_halts;
    longest_preparation = std::max(longest_preparation, own.longest_preparation);
    ASSERT_EQ(own.blocking_halts, 0) << xml;
    ASSERT_EQ(own.starts_without_tick, 0) << xml;
    // Other branches of nested trees are still ticked
    ASSERT_TRUE(nested || own.ticks_while_halting == 0) << xml;
  }
  EXPECT_GE(longest_preparation, 4);  // The children were really halted within several ticks
  EXPECT_GT(blocked_by_original, 0);
}

INSTANTIATE_TEST_SUITE_P(
  ReplacedNodes, FactoryTest,
  ::testing::Values(
    "ReactiveSequence", "ReactiveFallback", "Parallel", "WhileDoElse", "Switch2", "Switch3", "Switch4", "Switch5",
    "Switch6"),
  [](const auto & info) { return info.param; });
