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

#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "auto_apms_behavior_tree_core/node/base/ros_action_node_base.hpp"

using namespace auto_apms_behavior_tree::core;

struct Record
{
  int ticks_to_halt = 0;  // How long the leaves can't be halted without blocking
  size_t step = 0;        // Doesn't advance while leaves are being halted
  bool in_tick = false;
  int leaf_ticks = 0;
  std::map<std::string, int> halting;
  std::vector<std::string> events;
  std::vector<std::string> statuses;

  void log(const std::string & event) { events.push_back(std::to_string(step) + " " + event); }
};

// The name tells the result of each step: (R)UNNING, (S)UCCESS, (F)AILURE or SKIPPED (X). The last one is repeated.
class Leaf : public RosActionNodeBase
{
public:
  Leaf(const std::string & name, const Config & config, const Context & context, Record * record)
  : RosActionNodeBase(name, config, context), record_(*record)
  {
  }

  static BT::PortsList providedPorts() { return {}; }

  bool prepareHalt() override { return ++record_.halting[name()] > record_.ticks_to_halt; }

private:
  BT::NodeStatus tick() override
  {
    EXPECT_TRUE(record_.halting.empty()) << name() << " is ticked while another child is being halted";
    ++record_.leaf_ticks;
    const std::string results = name().substr(name().find(':') + 1);
    const char result = results[std::min(record_.step, results.size() - 1)];
    record_.log(name() + " returns " + result);
    return result == 'R'   ? BT::NodeStatus::RUNNING
           : result == 'S' ? BT::NodeStatus::SUCCESS
           : result == 'F' ? BT::NodeStatus::FAILURE
                           : BT::NodeStatus::SKIPPED;
  }

  void halt() override
  {
    if (record_.in_tick && record_.ticks_to_halt > 0) {
      EXPECT_GT(record_.halting[name()], record_.ticks_to_halt) << name() << " blocks the tick";
    }
    record_.halting.erase(name());
    record_.log(name() + " halted");
    resetStatus();
  }

  Record & record_;
};

struct Case
{
  std::string name;
  std::string xml;
};

class ReplacedNodesTest : public ::testing::TestWithParam<Case>
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static Record run(BT::BehaviorTreeFactory factory, int ticks_to_halt)
  {
    Record record;
    record.ticks_to_halt = ticks_to_halt;
    const RosNodeContext context(
      rclcpp::Node::make_shared("test_factory"), nullptr, nullptr, NodeRegistrationOptions());
    factory.registerNodeType<Leaf>("Leaf", context, &record);
    const auto blackboard = BT::Blackboard::create();
    auto tree = factory.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\">" + GetParam().xml + "</BehaviorTree></root>", blackboard);

    const auto tick_until = [&](const auto & stop) {
      for (int ticks = 0; ticks < 30; ++ticks) {
        const bool was_halting = !record.halting.empty();
        if (!was_halting) record.step = ticks == 0 ? 0 : record.step + 1;
        record.leaf_ticks = 0;
        blackboard->set("step", std::to_string(record.step));
        record.in_tick = true;
        const BT::NodeStatus status = tree.tickExactlyOnce();
        record.in_tick = false;
        BT::applyRecursiveVisitor(
          tree.rootNode(), [&](BT::TreeNode * node) { record.statuses.push_back(BT::toStr(node->status())); });
        if (status != BT::NodeStatus::RUNNING) record.log("result " + BT::toStr(status));
        if (was_halting && status != BT::NodeStatus::RUNNING) {
          EXPECT_EQ(record.leaf_ticks, 0) << "The result was already certain";
        }
        if (stop(status)) return;
      }
      ADD_FAILURE() << "The tree doesn't finish";
    };
    const auto finished = [](BT::NodeStatus status) { return status != BT::NodeStatus::RUNNING; };

    if (ticks_to_halt > 0) {
      // Interrupt the tree while it is halting its children. This must not have an effect on what follows.
      tick_until([&](BT::NodeStatus status) { return finished(status) || !record.halting.empty(); });
      tree.haltTree();
      record.events.clear();
    }
    tick_until([](BT::NodeStatus) { return true; });
    tree.haltTree();
    tick_until(finished);
    tick_until(finished);
    return record;
  }
};

TEST_P(ReplacedNodesTest, BehavesLikeTheOriginal)
{
  const Record original = run(BT::BehaviorTreeFactory(), 0);
  const Record own = run(createBehaviorTreeFactory(), 0);
  EXPECT_EQ(original.events, own.events);
  EXPECT_EQ(original.statuses, own.statuses);
}

TEST_P(ReplacedNodesTest, DoesNotBlockTheTickWhileHalting)
{
  // The same happens as if the children were halted immediately. Only some of them are ticked again in the same step.
  const std::vector<std::string> expected = run(createBehaviorTreeFactory(), 0).events;
  const std::vector<std::string> actual = run(createBehaviorTreeFactory(), 3).events;
  EXPECT_EQ(std::set(expected.begin(), expected.end()), std::set(actual.begin(), actual.end()));
}

std::string node(const std::string & tag, const std::vector<std::string> & leaves)
{
  std::string xml = "<" + tag + ">";
  for (const std::string & leaf : leaves) xml += "<Leaf name=\"" + leaf + "\"/>";
  return xml + "</" + tag.substr(0, tag.find(' ')) + ">";
}

// clang-format off
const std::string SWITCH = "Switch2 case_1=\"0\" case_2=\"1\" variable=";
INSTANTIATE_TEST_SUITE_P(
  All, ReplacedNodesTest,
  ::testing::Values(
    Case{"ReactiveSequence_ConditionFails", node("ReactiveSequence", {"a:SSF", "b:RRR"})},
    Case{"ReactiveSequence_EarlierChildRunsAgain", node("ReactiveSequence", {"a:SRS", "b:RRS"})},
    Case{"ReactiveSequence_OneSkipped", node("ReactiveSequence", {"a:XX", "b:RS"})},
    Case{"ReactiveSequence_AllSkipped", node("ReactiveSequence", {"a:X", "b:X"})},
    Case{"ReactiveSequence_HaltsSubtree", "<ReactiveSequence><Leaf name=\"a:SF\"/>" + node("Parallel", {"b:R", "c:R"}) + "</ReactiveSequence>"},
    Case{"ReactiveFallback_ConditionSucceeds", node("ReactiveFallback", {"a:FFS", "b:RRR"})},
    Case{"ReactiveFallback_EarlierChildRunsAgain", node("ReactiveFallback", {"a:FRF", "b:RRF"})},
    Case{"ReactiveFallback_AllSkipped", node("ReactiveFallback", {"a:X", "b:X"})},
    Case{"Parallel_AllSucceed", node("Parallel", {"a:SRR", "b:RRS"})},
    Case{"Parallel_EnoughSucceed", node("Parallel success_count=\"1\"", {"a:RS", "b:RR"})},
    Case{"Parallel_EnoughFail", node("Parallel success_count=\"1\"", {"a:RF", "b:RR"})},
    Case{"Parallel_CanNotSucceedAnymore", node("Parallel success_count=\"2\" failure_count=\"2\"", {"a:RF", "b:RR"})},
    Case{"Parallel_SkippedCountsAsSucceeded", node("Parallel", {"a:XX", "b:RS"})},
    Case{"Parallel_SkippedDoesNotCount", node("Parallel success_count=\"1\"", {"a:XX", "b:RS"})},
    Case{"Parallel_AllSkipped", node("Parallel success_count=\"1\"", {"a:X", "b:X"})},
    Case{"WhileDoElse_ConditionChanges", node("WhileDoElse", {"a:SFS", "b:RRRS", "c:RRR"})},
    Case{"WhileDoElse_ConditionRuns", node("WhileDoElse", {"a:SRS", "b:RRS", "c:RRR"})},
    Case{"WhileDoElse_ConditionSkipped", node("WhileDoElse", {"a:SX", "b:RR", "c:RR"})},
    Case{"WhileDoElse_BranchSkipped", node("WhileDoElse", {"a:F", "b:R", "c:X"})},
    Case{"WhileDoElse_WithoutElse", node("WhileDoElse", {"a:SF", "b:RR"})},
    Case{"Switch_CaseChanges", node(SWITCH + "\"{step}\"", {"a:RRR", "b:RRR", "c:RRRS"})},
    Case{"Switch_CaseStays", node(SWITCH + "\"1\"", {"a:RR", "b:RS", "c:RR"})},
    Case{"Switch_Skipped", node(SWITCH + "\"0\"", {"a:X", "b:R", "c:R"})},
    Case{"Switch_NoVariable", node(SWITCH + "\"{unset}\"", {"a:RR", "b:RR", "c:RF"})},
    Case{"Switch3", node("Switch3 variable=\"3\" case_1=\"1\" case_2=\"2\" case_3=\"3\"", {"a:R", "b:R", "c:S", "d:R"})},
    Case{"Switch4", node("Switch4 variable=\"4\" case_1=\"1\" case_2=\"2\" case_3=\"3\" case_4=\"4\"", {"a:R", "b:R", "c:R", "d:S", "e:R"})},
    Case{"Switch5", node("Switch5 variable=\"5\" case_1=\"1\" case_2=\"2\" case_3=\"3\" case_4=\"4\" case_5=\"5\"", {"a:R", "b:R", "c:R", "d:R", "e:S", "f:R"})},
    Case{"Switch6", node("Switch6 variable=\"6\" case_1=\"1\" case_2=\"2\" case_3=\"3\" case_4=\"4\" case_5=\"5\" case_6=\"6\"", {"a:R", "b:R", "c:R", "d:R", "e:R", "f:S", "g:R"})}),
  [](const auto & info) { return info.param.name; });
// clang-format on
