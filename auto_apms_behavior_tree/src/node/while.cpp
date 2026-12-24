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

#include "auto_apms_behavior_tree_core/node.hpp"
#include "behaviortree_cpp/scripting/script_parser.hpp"

#define INPUT_KEY_CODE "code"

namespace auto_apms_behavior_tree
{

/// Like the precondition _while, but the tick doesn't block while the child is halted. It is RUNNING until then.
class While : public BT::DecoratorNode
{
public:
  While(const std::string & name, const BT::NodeConfig & config) : DecoratorNode(name, config)
  {
    // Report syntax errors when the tree is created, as for preconditions
    const BT::Expected<std::string> code = getInput<std::string>(INPUT_KEY_CODE);
    if (!code) throw exceptions::RosNodeError(name + " - " + code.error());
    const BT::Expected<BT::ScriptFunction> condition = BT::ParseScript(code.value());
    if (!condition) throw exceptions::RosNodeError(name + " - " + condition.error());
    condition_ = condition.value();
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>(
      INPUT_KEY_CODE, "Condition that is evaluated on every tick. If it is false, the child is skipped or halted.")};
  }

private:
  BT::NodeStatus tick() override final
  {
    // The child must be halted completely, even if the condition is true again in the meantime
    BT::Ast::Environment env{config().blackboard, config().enums};
    halting_ = halting_ || !condition_(env).cast<bool>();
    if (halting_) {
      if (!core::tryHalt(*child_node_)) return BT::NodeStatus::RUNNING;
      return finish(BT::NodeStatus::SKIPPED);
    }
    const BT::NodeStatus child_status = child_node_->executeTick();
    return child_status == BT::NodeStatus::RUNNING ? child_status : finish(child_status);
  }

  void halt() override final
  {
    halting_ = false;
    DecoratorNode::halt();
  }

  BT::NodeStatus finish(BT::NodeStatus result)
  {
    halting_ = false;
    resetChild();
    resetStatus();  // Isn't done by BT.CPP if the result is SKIPPED
    return result;
  }

  BT::ScriptFunction condition_;
  bool halting_ = false;
};

}  // namespace auto_apms_behavior_tree

AUTO_APMS_BEHAVIOR_TREE_REGISTER_NODE(auto_apms_behavior_tree::While)
