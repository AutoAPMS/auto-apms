// Copyright 2026 Robin Müller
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

#include "auto_apms_behavior_tree/executor/generic_executor_node.hpp"

#include <algorithm>
#include <functional>
#include <regex>

#include "auto_apms_behavior_tree/exceptions.hpp"
#include "auto_apms_behavior_tree/util/parameter.hpp"
#include "auto_apms_behavior_tree_core/definitions.hpp"
#include "auto_apms_util/container.hpp"
#include "auto_apms_util/string.hpp"
#include "pluginlib/exceptions.hpp"

namespace auto_apms_behavior_tree
{

using StartTreeExecutorGoal = auto_apms_interfaces::action::StartTreeExecutor::Goal;

GenericTreeExecutorNode::GenericTreeExecutorNode(rclcpp::Node::SharedPtr node_ptr, Options options)
: TreeExecutorBase(node_ptr), executor_options_(options), executor_param_listener_(node_ptr_)
{
  if (executor_options_.strict_unkown_parameter_removal_) {
    // Remove all parameters from overrides that are not supported.
    rcl_interfaces::msg::ListParametersResult res = node_ptr_->list_parameters({}, 0);
    std::vector<std::string> unknown_param_names;
    for (const std::string & param_name : res.names) {
      if (!stripPrefixFromParameterName(SCRIPTING_ENUM_PARAM_PREFIX, param_name).empty()) continue;
      if (!stripPrefixFromParameterName(BLACKBOARD_PARAM_PREFIX, param_name).empty()) continue;
      if (auto_apms_util::contains(TREE_EXECUTOR_EXPLICITLY_ALLOWED_PARAMETERS, param_name)) continue;
      try {
        node_ptr_->undeclare_parameter(param_name);
      } catch (const rclcpp::exceptions::ParameterImmutableException & e) {
        // Allow all builtin read only parameters.
        continue;
      } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
        // Allow all builtin statically typed parameters.
        continue;
      }
      unknown_param_names.push_back(param_name);
    }
    if (!unknown_param_names.empty()) {
      RCLCPP_WARN(
        logger_, "The following initial parameters are not supported and have been removed: [ %s ].",
        auto_apms_util::join(unknown_param_names, ", ").c_str());
    }
  }

  // Set custom parameter default values.
  std::vector<rclcpp::Parameter> new_default_parameters;
  std::map<std::string, rclcpp::ParameterValue> effective_param_overrides =
    node_ptr_->get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : executor_options_.custom_default_parameters_) {
    if (effective_param_overrides.find(name) == effective_param_overrides.end()) {
      new_default_parameters.push_back(rclcpp::Parameter(name, value));
    }
  }
  if (!new_default_parameters.empty()) node_ptr_->set_parameters_atomically(new_default_parameters);

  const ExecutorParameters initial_params = executor_param_listener_.get_params();

  // Create behavior tree node loader
  tree_node_loader_ptr_ = core::NodeRegistrationLoader::make_shared(
    std::set<std::string>(initial_params.node_exclude_packages.begin(), initial_params.node_exclude_packages.end()));

  // The behavior library shares the node loader with all trees the executor builds
  behavior_library_ptr_ =
    std::make_unique<core::TreeDocument>(core::TreeDocument::BTCPP_FORMAT_DEFAULT_VERSION, tree_node_loader_ptr_);

  // Create behavior tree build handler loader
  build_handler_loader_ptr_ = TreeBuildHandlerLoader::make_unique(
    std::set<std::string>(
      initial_params.build_handler_exclude_packages.begin(), initial_params.build_handler_exclude_packages.end()));

  // Instantiate behavior tree build handler
  if (
    initial_params.build_handler != StartTreeExecutorGoal::BUILD_HANDLER_NONE &&
    !build_handler_loader_ptr_->isClassAvailable(initial_params.build_handler)) {
    throw exceptions::TreeExecutorError(
      "Cannot load build handler '" + initial_params.build_handler +
      "' because no corresponding ament_index resource was found. Make sure that you spelled the build handler's "
      "name correctly "
      "and registered it by calling auto_apms_behavior_tree_register_build_handlers() in the CMakeLists.txt of the "
      "corresponding package.");
  }
  loadBuildHandler(initial_params.build_handler);

  // Preload the behavior library. The parameter is read only, so the default from the options can't be set as its
  // value and is used if the parameter isn't overridden.
  const std::vector<std::string> & preload_behaviors =
    effective_param_overrides.count(_AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_PRELOAD_BEHAVIORS) > 0
      ? initial_params.preload_behaviors
      : executor_options_.default_preload_behaviors_;
  for (const std::string & identity : preload_behaviors) {
    try {
      setBehavior(core::BehaviorResource(identity));
    } catch (const std::exception & e) {
      throw exceptions::TreeExecutorError(
        "Cannot add behavior '" + identity + "' to the behavior library at startup: " + e.what());
    }
  }
  if (!preload_behaviors.empty()) {
    RCLCPP_INFO(
      logger_, "Behavior library holds trees [ %s ] (entry point: '%s').",
      auto_apms_util::join(behavior_library_ptr_->getAllTreeNames(), ", ").c_str(),
      behavior_library_entry_point_.c_str());
  }

  // Collect scripting enum and blackboard parameters from initial parameters
  const auto initial_scripting_enums = getParameterValuesWithPrefix(SCRIPTING_ENUM_PARAM_PREFIX);
  if (!initial_scripting_enums.empty()) {
    if (executor_options_.scripting_enum_parameters_from_overrides_) {
      updateScriptingEnumsWithParameterValues(initial_scripting_enums);
    } else {
      RCLCPP_WARN(
        logger_,
        "Initial scripting enums have been provided, but the 'Scripting enums from overrides' option is disabled. "
        "Ignoring.");
    }
  }
  const auto initial_blackboard = getParameterValuesWithPrefix(BLACKBOARD_PARAM_PREFIX);
  if (!initial_blackboard.empty()) {
    if (executor_options_.blackboard_parameters_from_overrides_) {
      updateGlobalBlackboardWithParameterValues(initial_blackboard);
    } else {
      RCLCPP_WARN(
        logger_,
        "Initial blackboard entries have been provided, but the 'Blackboard from overrides' option is disabled. "
        "Ignoring.");
    }
  }

  using namespace std::placeholders;

  // Determine action/service names
  const std::string command_action_name =
    executor_options_.command_action_name_.empty()
      ? std::string(node_ptr_->get_name()) + _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_COMMAND_ACTION_NAME_SUFFIX
      : executor_options_.command_action_name_;
  const std::string clear_bb_service_name =
    executor_options_.clear_blackboard_service_name_.empty()
      ? std::string(node_ptr_->get_name()) + _AUTO_APMS_BEHAVIOR_TREE__CLEAR_BLACKBOARD_SERVICE_NAME_SUFFIX
      : executor_options_.clear_blackboard_service_name_;
  const std::string set_behavior_service_name =
    executor_options_.set_behavior_service_name_.empty()
      ? std::string(node_ptr_->get_name()) + _AUTO_APMS_BEHAVIOR_TREE__SET_BEHAVIOR_SERVICE_NAME_SUFFIX
      : executor_options_.set_behavior_service_name_;
  const std::string get_behavior_library_service_name =
    executor_options_.get_behavior_library_service_name_.empty()
      ? std::string(node_ptr_->get_name()) + _AUTO_APMS_BEHAVIOR_TREE__GET_BEHAVIOR_LIBRARY_SERVICE_NAME_SUFFIX
      : executor_options_.get_behavior_library_service_name_;

  // Command action server (optional)
  if (executor_options_.enable_command_action_) {
    command_action_ptr_ = rclcpp_action::create_server<CommandActionContext::Type>(
      node_ptr_, command_action_name, std::bind(&GenericTreeExecutorNode::handle_command_goal_, this, _1, _2),
      std::bind(&GenericTreeExecutorNode::handle_command_cancel_, this, _1),
      std::bind(&GenericTreeExecutorNode::handle_command_accept_, this, _1));
  }

  // Clear blackboard service (optional)
  if (executor_options_.enable_clear_blackboard_service_) {
    clear_blackboard_service_ptr_ = node_ptr_->create_service<std_srvs::srv::Trigger>(
      clear_bb_service_name, [this](
                               const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = this->clearGlobalBlackboard();
        if (response->success) {
          response->message = "Blackboard was cleared successfully";
        } else {
          response->message = "Blackboard cannot be cleared, because executor is in state " +
                              toStr(this->getExecutionState()) + " but must be idling";
        }
        RCLCPP_DEBUG_STREAM(this->logger_, response->message);
      });
  }

  // Set behavior service (optional)
  if (executor_options_.enable_set_behavior_service_) {
    set_behavior_service_ptr_ = node_ptr_->create_service<auto_apms_interfaces::srv::SetBehavior>(
      set_behavior_service_name, std::bind(&GenericTreeExecutorNode::handle_set_behavior_, this, _1, _2));
  }

  // Get behavior library service (optional)
  if (executor_options_.enable_get_behavior_library_service_) {
    get_behavior_library_service_ptr_ = node_ptr_->create_service<auto_apms_interfaces::srv::GetBehaviorLibrary>(
      get_behavior_library_service_name,
      [this](
        const std::shared_ptr<auto_apms_interfaces::srv::GetBehaviorLibrary::Request> /*request*/,
        std::shared_ptr<auto_apms_interfaces::srv::GetBehaviorLibrary::Response> response) {
        response->trees = behavior_library_ptr_->getAllTreeNames();
        response->entry_point = behavior_library_entry_point_;
      });
  }

  // Parameter callbacks (only if parameter sync is enabled)
  if (
    executor_options_.scripting_enum_parameters_from_overrides_ ||
    executor_options_.scripting_enum_parameters_dynamic_ || executor_options_.blackboard_parameters_from_overrides_ ||
    executor_options_.blackboard_parameters_dynamic_) {
    on_set_parameters_callback_handle_ptr_ =
      node_ptr_->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
        return this->on_set_parameters_callback_(parameters);
      });

    parameter_event_handler_ptr_ = std::make_shared<rclcpp::ParameterEventHandler>(node_ptr_);
    parameter_event_callback_handle_ptr_ = parameter_event_handler_ptr_->add_parameter_event_callback(
      [this](const rcl_interfaces::msg::ParameterEvent & event) { this->parameter_event_callback_(event); });
  }
}

GenericTreeExecutorNode::GenericTreeExecutorNode(const std::string & name, Options options)
: GenericTreeExecutorNode(std::make_shared<rclcpp::Node>(name, options.getROSNodeOptions()), options)
{
}

GenericTreeExecutorNode::GenericTreeExecutorNode(const std::string & name) : GenericTreeExecutorNode(name, Options()) {}

void GenericTreeExecutorNode::preBuild(
  core::TreeBuilder & /*builder*/, const std::string & /*build_request*/, const std::string & /*entry_point*/,
  const core::NodeManifest & /*node_manifest*/, TreeBlackboard & /*bb*/)
{
}

void GenericTreeExecutorNode::postBuild(Tree & /*tree*/) {}

void GenericTreeExecutorNode::onSetBehaviorRequest() {}

void GenericTreeExecutorNode::onSetBehavior() {}

std::shared_future<GenericTreeExecutorNode::ExecutionResult> GenericTreeExecutorNode::startExecution(
  const std::string & build_request, const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  const ExecutorParameters params = executor_param_listener_.get_params();
  return startExecution(
    makeTreeConstructor(build_request, entry_point, node_manifest), params.tick_rate, params.groot2_port);
}

std::shared_future<GenericTreeExecutorNode::ExecutionResult> GenericTreeExecutorNode::startExecutionFromLibrary(
  const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  const ExecutorParameters params = executor_param_listener_.get_params();
  return startExecution(
    makeTreeConstructorFromLibrary(entry_point, node_manifest), params.tick_rate, params.groot2_port);
}

std::vector<std::string> GenericTreeExecutorNode::setBehavior(
  const std::string & build_request, const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  if (!build_handler_ptr_) {
    throw exceptions::TreeBuildError("Cannot set behavior: No build handler is loaded.");
  }
  return buildAndSetBehavior(
    *build_handler_ptr_, current_build_handler_name_, build_request, entry_point, node_manifest);
}

std::vector<std::string> GenericTreeExecutorNode::setBehavior(const core::BehaviorResource & behavior)
{
  return setBehaviorWithBuildHandler(
    behavior.getDefaultBuildHandlerName(), behavior.getBuildRequest(), behavior.getEntryPoint(),
    behavior.getNodeManifest());
}

std::vector<std::string> GenericTreeExecutorNode::setBehaviorWithBuildHandler(
  const std::string & build_handler_name, const std::string & build_request, const std::string & entry_point,
  const core::NodeManifest & node_manifest)
{
  if (build_handler_name.empty() || build_handler_name == current_build_handler_name_) {
    return setBehavior(build_request, entry_point, node_manifest);
  }
  // Build with a temporary instance of the build handler, so the loaded one stays as it is
  TreeBuildHandler::UniquePtr build_handler_ptr;
  try {
    build_handler_ptr = createTemporaryBuildHandler(build_handler_name);
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError("Cannot set behavior: " + std::string(e.what()));
  }
  return buildAndSetBehavior(*build_handler_ptr, build_handler_name, build_request, entry_point, node_manifest);
}

std::vector<std::string> GenericTreeExecutorNode::buildAndSetBehavior(
  TreeBuildHandler & build_handler, const std::string & build_handler_name, const std::string & build_request,
  const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  if (!build_handler.setBuildRequest(build_request, entry_point, node_manifest)) {
    throw exceptions::TreeBuildError(
      "Cannot set behavior: The build request was denied by '" + build_handler_name +
      "' (setBuildRequest() returned false).");
  }
  core::TreeDocument doc(core::TreeDocument::BTCPP_FORMAT_DEFAULT_VERSION, tree_node_loader_ptr_);
  doc.registerNodes(node_manifest, false);
  // Blackboard values set by the build handler are discarded, the trees are only stored
  TreeBlackboardSharedPtr bb_ptr = TreeBlackboard::create();
  try {
    doc.setRootTreeName(build_handler.buildTree(doc, *bb_ptr).getName());
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError("Cannot set behavior: Building the trees failed: " + std::string(e.what()));
  }
  return setBehavior(doc, entry_point);
}

std::vector<std::string> GenericTreeExecutorNode::setBehavior(
  const core::TreeDocument & doc, const std::string & entry_point)
{
  const std::vector<std::string> tree_names = doc.getAllTreeNames();
  if (tree_names.empty()) {
    throw exceptions::TreeBuildError("Cannot set behavior: The document contains no trees.");
  }

  // Determine the new default entry point and check that it names a tree of the updated library
  std::string new_entry_point = behavior_library_entry_point_;
  if (!entry_point.empty()) {
    new_entry_point = entry_point;
  } else if (doc.hasRootTreeName()) {
    new_entry_point = doc.getRootTreeName();
  }

  // Verify the updated library on a copy, since the new trees may refer to trees that were set before
  auto trial_ptr =
    std::make_unique<core::TreeDocument>(core::TreeDocument::BTCPP_FORMAT_DEFAULT_VERSION, tree_node_loader_ptr_);
  try {
    core::TreeDocument & trial = *trial_ptr;
    trial.registerNodes(behavior_library_ptr_->getRequiredNodeManifest(), false);
    trial.mergeTreeDocument(*behavior_library_ptr_, false, false);
    trial.updateTrees(doc);
    if (const BT::Result res = trial.verify(); !res) {
      throw exceptions::TreeBuildError(res.error());
    }
    // verify() doesn't check that subtrees exist, so check that every SubTree refers to a tree of the library
    for (const std::string & tree_name : trial.getAllTreeNames()) {
      trial.getTree(tree_name).deepApply([&trial](core::TreeDocument::NodeElement & node) {
        if (node.getRegistrationName() != core::TreeDocument::SUBTREE_ELEMENT_NAME) return false;
        const char * id = node.getXMLElement()->Attribute(core::TreeDocument::TREE_NAME_ATTRIBUTE_NAME);
        if (!id || !trial.hasTreeName(id)) {
          throw exceptions::TreeBuildError("A SubTree refers to the unknown tree '" + std::string(id ? id : "") + "'.");
        }
        return false;
      });
    }
    if (!new_entry_point.empty()) {
      const std::string root_tree_name = TreeBasedEntryPoint(new_entry_point).root_tree_name;
      if (!trial.hasTreeName(root_tree_name)) {
        throw exceptions::TreeBuildError("The entry point refers to the unknown tree '" + root_tree_name + "'.");
      }
    }
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError("Cannot set behavior: " + std::string(e.what()));
  }

  std::swap(behavior_library_ptr_, trial_ptr);
  std::swap(behavior_library_entry_point_, new_entry_point);
  try {
    onSetBehavior();
  } catch (const std::exception & e) {
    std::swap(behavior_library_ptr_, trial_ptr);
    std::swap(behavior_library_entry_point_, new_entry_point);
    throw exceptions::TreeBuildError("Cannot set behavior: " + std::string(e.what()));
  }
  RCLCPP_DEBUG(
    logger_, "Behavior library updated with trees [ %s ] (entry point: '%s').",
    auto_apms_util::join(tree_names, ", ").c_str(), behavior_library_entry_point_.c_str());
  return tree_names;
}

const core::TreeDocument & GenericTreeExecutorNode::getBehaviorLibrary() const { return *behavior_library_ptr_; }

void GenericTreeExecutorNode::clearBehaviorLibrary()
{
  behavior_library_ptr_->reset();
  behavior_library_entry_point_.clear();
}

bool GenericTreeExecutorNode::onTick()
{
  const ExecutorParameters params = executor_param_listener_.get_params();
  getStateObserver().setLogging(params.state_change_logger);
  return true;
}

bool GenericTreeExecutorNode::afterTick()
{
  const ExecutorParameters params = executor_param_listener_.get_params();

  // Synchronize parameters with new blackboard entries if enabled
  if (executor_options_.blackboard_parameters_dynamic_ && params.allow_dynamic_blackboard) {
    TreeBlackboardSharedPtr bb_ptr = getGlobalBlackboardPtr();
    std::vector<rclcpp::Parameter> new_parameters;
    for (const std::string & key : bb_ptr->getKeyNames()) {
      const BT::TypeInfo * type_info = bb_ptr->entryInfo(key);
      const BT::Any * any = bb_ptr->getAnyLocked(key).get();

      if (any->empty()) continue;

      if (translated_global_blackboard_entries_.find(key) == translated_global_blackboard_entries_.end()) {
        const BT::Expected<rclcpp::ParameterValue> expected =
          createParameterValueFromAny(*any, rclcpp::PARAMETER_NOT_SET);
        if (expected) {
          new_parameters.push_back(rclcpp::Parameter(BLACKBOARD_PARAM_PREFIX + "." + key, expected.value()));
          translated_global_blackboard_entries_[key] = expected.value();
        } else {
          RCLCPP_WARN(
            logger_, "Failed to translate new blackboard entry '%s' (Type: %s) to parameters: %s", key.c_str(),
            type_info->typeName().c_str(), expected.error().c_str());
        }
      } else {
        const BT::Expected<rclcpp::ParameterValue> expected =
          createParameterValueFromAny(*any, translated_global_blackboard_entries_[key].get_type());
        if (expected) {
          if (expected.value() != translated_global_blackboard_entries_[key]) {
            new_parameters.push_back(rclcpp::Parameter(BLACKBOARD_PARAM_PREFIX + "." + key, expected.value()));
          }
        } else {
          RCLCPP_WARN(
            logger_, "Failed to translate blackboard entry '%s' (Type: %s) to parameters: %s", key.c_str(),
            type_info->typeName().c_str(), expected.error().c_str());
        }
      }
    }
    if (!new_parameters.empty()) {
      const rcl_interfaces::msg::SetParametersResult result = node_ptr_->set_parameters_atomically(new_parameters);
      if (!result.successful) {
        throw exceptions::TreeExecutorError(
          "Unexpectedly failed to set parameters inferred from global blackboard. Reason: " + result.reason);
      }
    }
  }

  return true;
}

GenericTreeExecutorNode::ExecutorParameters GenericTreeExecutorNode::getExecutorParameters() const
{
  return executor_param_listener_.get_params();
}

std::map<std::string, rclcpp::ParameterValue> GenericTreeExecutorNode::getParameterValuesWithPrefix(
  const std::string & prefix)
{
  const auto res = node_ptr_->list_parameters({prefix}, 2);
  std::map<std::string, rclcpp::ParameterValue> value_map;
  for (const std::string & name_with_prefix : res.names) {
    if (const std::string suffix = stripPrefixFromParameterName(prefix, name_with_prefix); !suffix.empty()) {
      value_map[suffix] = node_ptr_->get_parameter(name_with_prefix).get_parameter_value();
    }
  }
  return value_map;
}

std::string GenericTreeExecutorNode::stripPrefixFromParameterName(
  const std::string & prefix, const std::string & param_name)
{
  const std::regex reg("^" + prefix + "\\.(\\S+)");
  if (std::smatch match; std::regex_match(param_name, match, reg)) return match[1].str();
  return "";
}

bool GenericTreeExecutorNode::updateScriptingEnumsWithParameterValues(
  const std::map<std::string, rclcpp::ParameterValue> & value_map, bool simulate)
{
  std::map<std::string, std::string> set_successfully_map;
  for (const auto & [enum_key, pval] : value_map) {
    try {
      switch (pval.get_type()) {
        case rclcpp::ParameterType::PARAMETER_BOOL:
          if (simulate) continue;
          scripting_enums_[enum_key] = static_cast<int>(pval.get<bool>());
          break;
        case rclcpp::ParameterType::PARAMETER_INTEGER:
          if (simulate) continue;
          scripting_enums_[enum_key] = static_cast<int>(pval.get<int>());
          break;
        default:
          if (simulate) return false;
          throw exceptions::ParameterConversionError("Parameter to scripting enum conversion is not allowed.");
      }
      set_successfully_map[enum_key] = rclcpp::to_string(pval);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Error setting scripting enum from parameter %s=%s (Type: %s): %s", enum_key.c_str(),
        rclcpp::to_string(pval).c_str(), rclcpp::to_string(pval.get_type()).c_str(), e.what());
      return false;
    }
  }
  if (!set_successfully_map.empty()) {
    RCLCPP_DEBUG(
      logger_, "Updated scripting enums from parameters: { %s }",
      auto_apms_util::printMap(set_successfully_map).c_str());
  }
  return true;
}

bool GenericTreeExecutorNode::updateGlobalBlackboardWithParameterValues(
  const std::map<std::string, rclcpp::ParameterValue> & value_map, bool simulate)
{
  TreeBlackboard & bb = *getGlobalBlackboardPtr();
  std::map<std::string, std::string> set_successfully_map;
  for (const auto & [entry_key, pval] : value_map) {
    try {
      if (const BT::Expected<BT::Any> expected = createAnyFromParameterValue(pval)) {
        BT::Any any(expected.value());
        if (simulate) {
          if (const BT::TypeInfo * entry_info = bb.entryInfo(entry_key)) {
            if (entry_info->isStronglyTyped() && entry_info->type() != any.type()) return false;
          }
          continue;
        } else {
          bb.set(entry_key, any);
        }
      } else {
        throw exceptions::ParameterConversionError(expected.error());
      }
      translated_global_blackboard_entries_[entry_key] = pval;
      set_successfully_map[entry_key] = rclcpp::to_string(pval);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Error updating blackboard from parameter %s=%s (Type: %s): %s", entry_key.c_str(),
        rclcpp::to_string(pval).c_str(), rclcpp::to_string(pval.get_type()).c_str(), e.what());
      return false;
    }
  }
  if (!set_successfully_map.empty()) {
    RCLCPP_DEBUG(
      logger_, "Updated blackboard from parameters: { %s }", auto_apms_util::printMap(set_successfully_map).c_str());
  }
  return true;
}

void GenericTreeExecutorNode::loadBuildHandler(const std::string & name)
{
  if (build_handler_ptr_ && !executor_param_listener_.get_params().allow_other_build_handlers) {
    throw std::logic_error(
      "Executor option 'Allow other build handlers' is disabled, but loadBuildHandler() was called again after "
      "instantiating '" +
      current_build_handler_name_ + "'.");
  }
  if (current_build_handler_name_ == name) return;
  if (name == StartTreeExecutorGoal::BUILD_HANDLER_LIBRARY) {
    throw exceptions::TreeExecutorError(
      "'" + name +
      "' is no build handler class. Use it only as the build handler of a StartTreeExecutor goal to start "
      "a tree of the behavior library.");
  }
  if (name == StartTreeExecutorGoal::BUILD_HANDLER_NONE) {
    build_handler_ptr_.reset();
  } else {
    try {
      build_handler_ptr_ =
        build_handler_loader_ptr_->createUniqueInstance(name)->makeUnique(node_ptr_, tree_node_loader_ptr_);
    } catch (const pluginlib::CreateClassException & e) {
      throw exceptions::TreeExecutorError(
        "An error occurred when trying to create an instance of tree build handler class '" + name +
        "'. This might be because you forgot to call the AUTO_APMS_BEHAVIOR_TREE_REGISTER_BUILD_HANDLER macro "
        "in the source file: " +
        e.what());
    } catch (const std::exception & e) {
      throw exceptions::TreeExecutorError(
        "An error occurred when trying to create an instance of tree build handler class '" + name + "': " + e.what());
    }
  }
  current_build_handler_name_ = name;
}

TreeConstructor GenericTreeExecutorNode::makeTreeConstructor(
  const std::string & build_request, const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  // Request the tree identity
  if (build_handler_ptr_ && !build_handler_ptr_->setBuildRequest(build_request, entry_point, node_manifest)) {
    throw exceptions::TreeBuildError(
      "Build request '" + build_request + "' was denied by '" + current_build_handler_name_ +
      "' (setBuildRequest() returned false).");
  }

  return [this, build_request, entry_point, node_manifest](TreeBlackboardSharedPtr bb_ptr) {
    return this->constructTree(this->build_handler_ptr_.get(), build_request, entry_point, node_manifest, bb_ptr);
  };
}

TreeConstructor GenericTreeExecutorNode::makeTreeConstructor(const BehaviorSpec & spec)
{
  core::NodeManifest node_manifest;
  if (!spec.node_manifest.empty()) node_manifest = core::NodeManifest::decode(spec.node_manifest);
  return makeTreeConstructorWithBuildHandler(spec.build_handler, spec.build_request, spec.entry_point, node_manifest);
}

TreeConstructor GenericTreeExecutorNode::makeTreeConstructorWithBuildHandler(
  const std::string & build_handler_name, const std::string & build_request, const std::string & entry_point,
  const core::NodeManifest & node_manifest)
{
  if (build_handler_name.empty() || build_handler_name == current_build_handler_name_) {
    return makeTreeConstructor(build_request, entry_point, node_manifest);
  }
  if (build_handler_name == StartTreeExecutorGoal::BUILD_HANDLER_LIBRARY) {
    return makeTreeConstructorFromLibrary(entry_point, node_manifest);
  }
  // A temporary build handler serves this request only, the loaded one stays as it is
  std::shared_ptr<TreeBuildHandler> build_handler_ptr;
  if (build_handler_name == StartTreeExecutorGoal::BUILD_HANDLER_NONE) {
    checkOtherBuildHandlerAllowed(build_handler_name);
  } else {
    build_handler_ptr = createTemporaryBuildHandler(build_handler_name);
    if (!build_handler_ptr->setBuildRequest(build_request, entry_point, node_manifest)) {
      throw exceptions::TreeBuildError(
        "Build request '" + build_request + "' was denied by '" + build_handler_name +
        "' (setBuildRequest() returned false).");
    }
  }
  return [this, build_handler_ptr, build_request, entry_point, node_manifest](TreeBlackboardSharedPtr bb_ptr) mutable {
    // A build handler only creates the tree, so it is destroyed once the tree is built
    Tree tree = this->constructTree(build_handler_ptr.get(), build_request, entry_point, node_manifest, bb_ptr);
    build_handler_ptr.reset();
    return tree;
  };
}

void GenericTreeExecutorNode::checkOtherBuildHandlerAllowed(const std::string & name) const
{
  if (!executor_param_listener_.get_params().allow_other_build_handlers) {
    throw exceptions::TreeBuildError(
      "Build handler '" + name + "' can't be used: Only the current tree build handler '" +
      current_build_handler_name_ + "' is allowed since the 'Allow other build handlers' option is disabled.");
  }
}

const std::string & GenericTreeExecutorNode::getBuildHandlerName() const { return current_build_handler_name_; }

TreeBuildHandler::UniquePtr GenericTreeExecutorNode::createTemporaryBuildHandler(const std::string & name)
{
  checkOtherBuildHandlerAllowed(name);
  if (name == StartTreeExecutorGoal::BUILD_HANDLER_LIBRARY || name == StartTreeExecutorGoal::BUILD_HANDLER_NONE) {
    throw exceptions::TreeBuildError("'" + name + "' is no build handler class.");
  }
  if (!build_handler_loader_ptr_->isClassAvailable(name)) {
    throw exceptions::TreeBuildError("Build handler '" + name + "' is not registered.");
  }
  try {
    return build_handler_loader_ptr_->createUniqueInstance(name)->makeUnique(node_ptr_, tree_node_loader_ptr_);
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError(
      "Failed to create an instance of build handler '" + name + "': " + std::string(e.what()));
  }
}

Tree GenericTreeExecutorNode::constructTree(
  TreeBuildHandler * build_handler_ptr, const std::string & build_request, const std::string & entry_point,
  const core::NodeManifest & node_manifest, TreeBlackboardSharedPtr bb_ptr)
{
  // Currently, BehaviorTree.CPP requires the memory allocated by the factory to persist even after the tree has
  // been created, so we make the builder a unique pointer that is only reset when a new tree is to be created. See
  // https://github.com/BehaviorTree/BehaviorTree.CPP/issues/890
  this->builder_ptr_.reset(new core::TreeBuilder(
    this->node_ptr_, this->getTreeNodeWaitablesCallbackGroupPtr(), this->getTreeNodeWaitablesExecutorPtr(),
    this->tree_node_loader_ptr_));

  // Allow executor to make modifications prior to building the tree
  this->preBuild(*this->builder_ptr_, build_request, entry_point, node_manifest, *bb_ptr);

  // Make scripting enums available to tree instance
  for (const auto & [enum_key, val] : this->scripting_enums_) this->builder_ptr_->setScriptingEnum(enum_key, val);

  // If a build handler is specified, let it configure the builder and determine which tree is to be instantiated
  std::string instantiate_name = "";
  if (build_handler_ptr) {
    instantiate_name = build_handler_ptr->buildTree(*this->builder_ptr_, *bb_ptr).getName();
  }

  // Finally, instantiate the tree
  Tree tree = instantiate_name.empty() ? this->builder_ptr_->instantiate(bb_ptr)
                                       : this->builder_ptr_->instantiate(instantiate_name, bb_ptr);

  // Allow executor to make modifications after building the tree, but before execution starts
  this->postBuild(tree);
  return tree;
}

TreeConstructor GenericTreeExecutorNode::makeTreeConstructorFromLibrary(
  const std::string & entry_point, const core::NodeManifest & node_manifest)
{
  if (behavior_library_ptr_->getAllTreeNames().empty()) {
    throw exceptions::TreeBuildError("Cannot build a tree from the behavior library: No behavior has been set.");
  }
  const std::string effective_entry_point = entry_point.empty() ? behavior_library_entry_point_ : entry_point;
  if (effective_entry_point.empty()) {
    throw exceptions::TreeBuildError(
      "Cannot build a tree from the behavior library: No entry point was given and no behavior specified one.");
  }
  TreeBasedEntryPoint parsed_entry_point;
  try {
    parsed_entry_point = TreeBasedEntryPoint(effective_entry_point);
  } catch (const std::exception & e) {
    throw exceptions::TreeBuildError(
      "Cannot build a tree from the behavior library: Invalid entry point '" + effective_entry_point +
      "': " + e.what());
  }
  if (!behavior_library_ptr_->hasTreeName(parsed_entry_point.root_tree_name)) {
    throw exceptions::TreeBuildError(
      "Cannot build a tree from the behavior library: It contains no tree named '" + parsed_entry_point.root_tree_name +
      "'. Available trees: [ " + auto_apms_util::join(behavior_library_ptr_->getAllTreeNames(), ", ") + " ].");
  }

  // Copy the library, so that behaviors set afterwards don't affect this tree
  core::NodeManifest library_manifest = behavior_library_ptr_->getRequiredNodeManifest();
  library_manifest.merge(node_manifest, false);
  const std::string library_xml = behavior_library_ptr_->writeToString();

  return
    [this, library_xml, library_manifest, parsed_entry_point, effective_entry_point](TreeBlackboardSharedPtr bb_ptr) {
      this->builder_ptr_.reset(new core::TreeBuilder(
        this->node_ptr_, this->getTreeNodeWaitablesCallbackGroupPtr(), this->getTreeNodeWaitablesExecutorPtr(),
        this->tree_node_loader_ptr_));
      this->preBuild(*this->builder_ptr_, "", effective_entry_point, library_manifest, *bb_ptr);
      for (const auto & [enum_key, val] : this->scripting_enums_) this->builder_ptr_->setScriptingEnum(enum_key, val);
      this->builder_ptr_->registerNodes(library_manifest, false);
      this->builder_ptr_->mergeString(library_xml, false);
      for (const auto & [key, value] : parsed_entry_point.inital_blackboard) bb_ptr->set(key, value);
      Tree tree = this->builder_ptr_->instantiate(parsed_entry_point.root_tree_name, bb_ptr);
      this->postBuild(tree);
      return tree;
    };
}

core::TreeBuilder::SharedPtr GenericTreeExecutorNode::createTreeBuilder()
{
  return core::TreeBuilder::make_shared(
    this->node_ptr_, this->getTreeNodeWaitablesCallbackGroupPtr(), this->getTreeNodeWaitablesExecutorPtr(),
    this->tree_node_loader_ptr_);
}

bool GenericTreeExecutorNode::clearGlobalBlackboard()
{
  if (TreeExecutorBase::clearGlobalBlackboard()) {
    if (executor_options_.blackboard_parameters_from_overrides_ || executor_options_.blackboard_parameters_dynamic_) {
      const auto res = node_ptr_->list_parameters({BLACKBOARD_PARAM_PREFIX}, 2);
      for (const std::string & name : res.names) {
        node_ptr_->undeclare_parameter(name);
      }
    }
    return true;
  }
  return false;
}

rcl_interfaces::msg::SetParametersResult GenericTreeExecutorNode::on_set_parameters_callback_(
  const std::vector<rclcpp::Parameter> & parameters)
{
  const ExecutorParameters params = executor_param_listener_.get_params();

  for (const rclcpp::Parameter & p : parameters) {
    auto create_rejected = [&p](const std::string msg) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "Rejected to set " + p.get_name() + " = " + p.value_to_string() + " (Type: " + p.get_type_name() +
                      "): " + msg + ".";
      return result;
    };
    const std::string param_name = p.get_name();

    // Check if parameter is a scripting enum
    if (const std::string enum_key = stripPrefixFromParameterName(SCRIPTING_ENUM_PARAM_PREFIX, param_name);
        !enum_key.empty()) {
      if (isBusy()) {
        return create_rejected("Scripting enums cannot change while tree executor is running");
      }
      if (!executor_options_.scripting_enum_parameters_dynamic_ || !params.allow_dynamic_scripting_enums) {
        return create_rejected(
          "Cannot set scripting enum '" + enum_key + "', because the 'Dynamic scripting enums' option is disabled");
      }
      if (!updateScriptingEnumsWithParameterValues({{enum_key, p.get_parameter_value()}}, true)) {
        return create_rejected(
          "Type of scripting enum must be bool or int. Tried to set enum '" + enum_key + "' with value '" +
          p.value_to_string() + "' (Type: " + p.get_type_name() + ")");
      }
      continue;
    }

    // Check if parameter is a blackboard parameter
    if (const std::string entry_key = stripPrefixFromParameterName(BLACKBOARD_PARAM_PREFIX, param_name);
        !entry_key.empty()) {
      if (!executor_options_.blackboard_parameters_dynamic_ || !params.allow_dynamic_blackboard) {
        return create_rejected(
          "Cannot set blackboard entry '" + entry_key + "', because the 'Dynamic blackboard' option is disabled");
      }
      if (!updateGlobalBlackboardWithParameterValues({{entry_key, p.get_parameter_value()}}, true)) {
        return create_rejected(
          "Type of blackboard entries must not change. Tried to set entry '" + entry_key +
          "' (Type: " + getGlobalBlackboardPtr()->getEntry(entry_key)->info.typeName() + ") with value '" +
          p.value_to_string() + "' (Type: " + p.get_type_name() + ")");
      }
      continue;
    }

    // Check if parameter is known
    if (!auto_apms_util::contains(TREE_EXECUTOR_EXPLICITLY_ALLOWED_PARAMETERS, param_name)) {
      // Not a parameter managed by the executor. When strict removal is disabled, the executor is embedded in a node
      // that intentionally declares its own additional parameters (see
      // TreeExecutorNodeOptions::enableStrictUnkownParameterRemoval), so leave those foreign parameters untouched
      // instead of rejecting them. Otherwise the executor owns the full parameter set and an unknown name is an error.
      if (!executor_options_.strict_unkown_parameter_removal_) continue;
      return create_rejected("Parameter is unknown");
    }

    // Check if the parameter is allowed to change during execution
    if (isBusy() && !auto_apms_util::contains(TREE_EXECUTOR_EXPLICITLY_ALLOWED_PARAMETERS_WHILE_BUSY, param_name)) {
      return create_rejected("Parameter is not allowed to change while tree executor is running");
    }

    // Check if build handler is allowed to change and valid
    if (param_name == _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_BUILD_HANDLER) {
      if (!params.allow_other_build_handlers) {
        return create_rejected(
          "This executor operates with tree build handler '" + executor_param_listener_.get_params().build_handler +
          "' and doesn't allow other build handlers to be loaded since the 'Allow other build handlers' option is "
          "disabled");
      }
      const std::string class_name = p.as_string();
      if (
        class_name != StartTreeExecutorGoal::BUILD_HANDLER_NONE &&
        !build_handler_loader_ptr_->isClassAvailable(class_name)) {
        return create_rejected(
          "Cannot load build handler '" + class_name +
          "' because no corresponding ament_index resource was found. Make sure that you spelled the build handler's "
          "name correctly "
          "and registered it by calling auto_apms_behavior_tree_register_build_handlers() in the CMakeLists.txt of "
          "the "
          "corresponding package");
      }
    }

    // At this point, if the parameter hasn't been declared, we do not support it.
    if (!node_ptr_->has_parameter(param_name)) {
      return create_rejected("Parameter '" + param_name + "' is not supported");
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

void GenericTreeExecutorNode::parameter_event_callback_(const rcl_interfaces::msg::ParameterEvent & event)
{
  std::regex re(node_ptr_->get_fully_qualified_name());
  if (std::regex_match(event.node, re)) {
    for (const rclcpp::Parameter & p : rclcpp::ParameterEventHandler::get_parameters_from_event(event)) {
      const std::string param_name = p.get_name();

      if (const std::string enum_key = stripPrefixFromParameterName(SCRIPTING_ENUM_PARAM_PREFIX, param_name);
          !enum_key.empty()) {
        updateScriptingEnumsWithParameterValues({{enum_key, p.get_parameter_value()}});
      }

      if (const std::string entry_key = stripPrefixFromParameterName(BLACKBOARD_PARAM_PREFIX, param_name);
          !entry_key.empty()) {
        updateGlobalBlackboardWithParameterValues({{entry_key, p.get_parameter_value()}}, false);
      }

      if (param_name == _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_BUILD_HANDLER) {
        loadBuildHandler(p.as_string());
      }
    }
  }
}

rclcpp_action::GoalResponse GenericTreeExecutorNode::handle_command_goal_(
  const rclcpp_action::GoalUUID & /*uuid*/, std::shared_ptr<const CommandActionContext::Goal> goal_ptr)
{
  if (command_timer_ptr_ && !command_timer_ptr_->is_canceled()) {
    RCLCPP_WARN(logger_, "Request for setting tree executor command rejected, because previous one is still busy.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  const auto execution_state = getExecutionState();
  switch (goal_ptr->command) {
    case CommandActionContext::Goal::COMMAND_RESUME:
      if (execution_state == ExecutionState::PAUSED || execution_state == ExecutionState::HALTED) {
        RCLCPP_INFO(logger_, "Tree with ID '%s' will RESUME.", getTreeName().c_str());
      } else {
        RCLCPP_WARN(
          logger_, "Requested to RESUME with executor being in state %s. Rejecting request.",
          toStr(execution_state).c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      break;
    case CommandActionContext::Goal::COMMAND_PAUSE:
      if (execution_state == ExecutionState::STARTING || execution_state == ExecutionState::RUNNING) {
        RCLCPP_INFO(logger_, "Tree with ID '%s' will PAUSE", getTreeName().c_str());
      } else {
        RCLCPP_INFO(
          logger_, "Requested to PAUSE with executor already being inactive (State: %s).",
          toStr(execution_state).c_str());
      }
      break;
    case CommandActionContext::Goal::COMMAND_HALT:
      if (
        execution_state == ExecutionState::STARTING || execution_state == ExecutionState::RUNNING ||
        execution_state == ExecutionState::PAUSED) {
        RCLCPP_INFO(logger_, "Tree with ID '%s' will HALT.", getTreeName().c_str());
      } else {
        RCLCPP_INFO(
          logger_, "Requested to HALT with executor already being inactive (State: %s).",
          toStr(execution_state).c_str());
      }
      break;
    case CommandActionContext::Goal::COMMAND_TERMINATE:
      if (isBusy()) {
        RCLCPP_INFO(logger_, "Executor will TERMINATE tree '%s'.", getTreeName().c_str());
      } else {
        RCLCPP_INFO(
          logger_, "Requested to TERMINATE with executor already being inactive (State: %s).",
          toStr(execution_state).c_str());
      }
      break;
    default:
      RCLCPP_WARN(logger_, "Executor command %i is undefined. Rejecting request.", goal_ptr->command);
      return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GenericTreeExecutorNode::handle_command_cancel_(
  std::shared_ptr<CommandActionContext::GoalHandle> /*goal_handle_ptr*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void GenericTreeExecutorNode::handle_command_accept_(std::shared_ptr<CommandActionContext::GoalHandle> goal_handle_ptr)
{
  const auto command_request = goal_handle_ptr->get_goal()->command;
  ExecutionState requested_state;
  switch (command_request) {
    case CommandActionContext::Goal::COMMAND_RESUME:
      setControlCommand(ControlCommand::RUN);
      requested_state = ExecutionState::RUNNING;
      break;
    case CommandActionContext::Goal::COMMAND_PAUSE:
      setControlCommand(ControlCommand::PAUSE);
      requested_state = ExecutionState::PAUSED;
      break;
    case CommandActionContext::Goal::COMMAND_HALT:
      setControlCommand(ControlCommand::HALT);
      requested_state = ExecutionState::HALTED;
      break;
    case CommandActionContext::Goal::COMMAND_TERMINATE:
      setControlCommand(ControlCommand::TERMINATE);
      requested_state = ExecutionState::IDLE;
      break;
    default:
      throw std::logic_error("command_request is unknown");
  }

  command_timer_ptr_ = node_ptr_->create_wall_timer(
    std::chrono::duration<double>(executor_param_listener_.get_params().tick_rate),
    [this, requested_state, goal_handle_ptr, action_result_ptr = std::make_shared<CommandActionContext::Result>()]() {
      if (goal_handle_ptr->is_canceling()) {
        goal_handle_ptr->canceled(action_result_ptr);
        command_timer_ptr_->cancel();
        return;
      }

      const auto current_state = getExecutionState();

      if (requested_state != ExecutionState::IDLE && current_state == ExecutionState::IDLE) {
        RCLCPP_ERROR(
          logger_, "Failed to reach requested state %s due to cancellation of execution timer. Aborting.",
          toStr(requested_state).c_str());
        goal_handle_ptr->abort(action_result_ptr);
        command_timer_ptr_->cancel();
        return;
      }

      if (current_state != requested_state) return;

      goal_handle_ptr->succeed(action_result_ptr);
      command_timer_ptr_->cancel();
    });
}

void GenericTreeExecutorNode::handle_set_behavior_(
  const std::shared_ptr<auto_apms_interfaces::srv::SetBehavior::Request> request,
  std::shared_ptr<auto_apms_interfaces::srv::SetBehavior::Response> response)
{
  try {
    onSetBehaviorRequest();
    // Another build handler is only used for this request, the loaded one stays as it is
    const std::vector<std::string> tree_names = setBehaviorWithBuildHandler(
      request->build_handler, request->build_request, request->entry_point,
      core::NodeManifest::decode(request->node_manifest));
    response->success = true;
    response->message = "Set trees [ " + auto_apms_util::join(tree_names, ", ") + " ] (entry point: '" +
                        behavior_library_entry_point_ + "')";
    RCLCPP_INFO_STREAM(logger_, response->message);
  } catch (const std::exception & e) {
    response->success = false;
    response->message = e.what();
    RCLCPP_WARN_STREAM(logger_, "Rejected behavior: " << response->message);
  }
}

}  // namespace auto_apms_behavior_tree
