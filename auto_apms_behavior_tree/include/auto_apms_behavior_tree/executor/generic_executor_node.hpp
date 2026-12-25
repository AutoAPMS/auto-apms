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

#pragma once

#include "auto_apms_behavior_tree/build_handler/build_handler_loader.hpp"
#include "auto_apms_behavior_tree/executor/behavior_spec.hpp"
#include "auto_apms_behavior_tree/executor/executor_base.hpp"
#include "auto_apms_behavior_tree/executor/options.hpp"
#include "auto_apms_behavior_tree/executor_params.hpp"
#include "auto_apms_behavior_tree_core/behavior.hpp"
#include "auto_apms_behavior_tree_core/builder.hpp"
#include "auto_apms_behavior_tree_core/node/node_registration_loader.hpp"
#include "auto_apms_interfaces/action/command_tree_executor.hpp"
#include "auto_apms_interfaces/action/start_tree_executor.hpp"
#include "auto_apms_interfaces/srv/get_behavior_library.hpp"
#include "auto_apms_interfaces/srv/set_behavior.hpp"
#include "auto_apms_util/action_context.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace auto_apms_behavior_tree
{

static const std::vector<std::string> TREE_EXECUTOR_EXPLICITLY_ALLOWED_PARAMETERS{
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_ALLOW_OTHER_BUILD_HANDLERS,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_ALLOW_DYNAMIC_BLACKBOARD,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_ALLOW_DYNAMIC_SCRIPTING_ENUMS,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_EXCLUDE_PACKAGES_NODE,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_EXCLUDE_PACKAGES_BUILD_HANDLER,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_BUILD_HANDLER,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_TICK_RATE,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_GROOT2_PORT,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_GROOT2_ADDRESS,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_STATE_CHANGE_LOGGER,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_PRELOAD_BEHAVIORS};

static const std::vector<std::string> TREE_EXECUTOR_EXPLICITLY_ALLOWED_PARAMETERS_WHILE_BUSY{
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_ALLOW_DYNAMIC_BLACKBOARD,
  _AUTO_APMS_BEHAVIOR_TREE__EXECUTOR_PARAM_STATE_CHANGE_LOGGER};

/**
 * @ingroup auto_apms_behavior_tree
 * @brief Flexible and configurable ROS 2 behavior tree executor node.
 *
 * This executor extends TreeExecutorBase with configurable support for:
 * - Build handler management (loading and switching build handlers)
 * - CommandTreeExecutor action interface (pause, resume, halt, terminate)
 * - Parameter/blackboard synchronization
 * - Scripting enum parameters
 * - A behavior library: trees that are set beforehand (SetBehavior service or GenericTreeExecutorNode::setBehavior)
 *   and started later by name
 *
 * Derived classes can trigger the behavior tree execution by calling GenericTreeExecutorNode::startExecution with a
 * build request or a TreeConstructor directly, or GenericTreeExecutorNode::startExecutionFromLibrary.
 */
class GenericTreeExecutorNode : public TreeExecutorBase
{
public:
  using Options = TreeExecutorNodeOptions;
  using ExecutorParameters = executor_params::Params;
  using ExecutorParameterListener = executor_params::ParamListener;
  using CommandActionContext = auto_apms_util::ActionContext<auto_apms_interfaces::action::CommandTreeExecutor>;

  inline static const std::string SCRIPTING_ENUM_PARAM_PREFIX = "enum";
  inline static const std::string BLACKBOARD_PARAM_PREFIX = "bb";

  /// Value indicating that no build handler is loaded. Same as the StartTreeExecutor goal constant
  /// `BUILD_HANDLER_NONE` (a literal, since static members of generated messages may be initialized later).
  inline static const std::string PARAM_VALUE_NO_BUILD_HANDLER = "none";

  /**
   * @brief Constructor using an existing ROS 2 node.
   *
   * This allows embedding the executor inside another node (e.g. via composition) without creating a
   * separate `rclcpp::Node` instance.
   * @param node_ptr Shared pointer to the ROS 2 node to use.
   * @param options Executor options.
   */
  GenericTreeExecutorNode(rclcpp::Node::SharedPtr node_ptr, Options options);

  /**
   * @brief Constructor which creates a new ROS 2 node.
   * @param name Name of the `rclcpp::Node`.
   * @param options Executor options.
   */
  GenericTreeExecutorNode(const std::string & name, Options options);

  /**
   * @brief Constructor with default executor options.
   * @param name Name of the `rclcpp::Node`.
   */
  GenericTreeExecutorNode(const std::string & name);

  virtual ~GenericTreeExecutorNode() override = default;

  using TreeExecutorBase::startExecution;

  /**
   * @brief Start the behavior tree specified by a particular build request.
   * @param build_request Behavior build request for creating the behavior.
   * @param entry_point Single point of entry for behavior execution.
   * @param node_manifest Behavior tree node manifest to be loaded for behavior execution.
   * @return Shared future that completes once executing the tree is finished or an error occurs.
   */
  std::shared_future<ExecutionResult> startExecution(
    const std::string & build_request, const std::string & entry_point = "",
    const core::NodeManifest & node_manifest = {});

  /**
   * @brief Start a behavior tree of the behavior library.
   * @param entry_point Tree to start, optionally with initial blackboard values (`MyTree(key=value,...)`). If empty,
   * the entry point of the behavior that was set last is used.
   * @param node_manifest Additional behavior tree nodes to load.
   * @return Shared future that completes once executing the tree is finished or an error occurs.
   */
  std::shared_future<ExecutionResult> startExecutionFromLibrary(
    const std::string & entry_point = "", const core::NodeManifest & node_manifest = {});

  /* Behavior library */

  /**
   * @brief Add the trees of a build request to the behavior library.
   *
   * The current build handler builds the trees, so the build request has the same format as for startExecution. Trees
   * with the same names as trees already in the library replace them; other trees are kept. The library is verified as
   * a whole: a tree may refer to trees that were set before or are set with it, but not to trees that are unknown. If
   * anything fails, the library is left unchanged.
   *
   * Blackboard values that the build handler sets while building are not kept. Pass them with the entry point when
   * starting the tree instead.
   * @param build_request Request that specifies how to build the behavior trees.
   * @param entry_point Entry point that startExecutionFromLibrary uses when called without one. If empty, the root
   * tree of the build request.
   * @param node_manifest Behavior tree nodes the trees use.
   * @return Names of the trees that were added or replaced.
   * @throw exceptions::TreeBuildError if the build handler rejects the request or the trees are invalid.
   */
  std::vector<std::string> setBehavior(
    const std::string & build_request, const std::string & entry_point = "",
    const core::NodeManifest & node_manifest = {});

  /**
   * @brief Add the trees of a tree document to the behavior library.
   *
   * Same as the overload taking a build request, for trees that are already available as a document.
   * @param doc Tree document with the trees to add. Its registered nodes are added to the library.
   * @param entry_point Entry point that startExecutionFromLibrary uses when called without one. If empty, the root
   * tree of @p doc, or the previous entry point if @p doc doesn't specify a root tree.
   * @return Names of the trees that were added or replaced.
   * @throw exceptions::TreeBuildError if the trees are invalid.
   */
  std::vector<std::string> setBehavior(const core::TreeDocument & doc, const std::string & entry_point = "");

  /**
   * @brief Add the trees of an installed behavior resource to the behavior library.
   *
   * The behavior is built with its default build handler, which doesn't change the build handler that is currently
   * loaded. If the behavior has no default build handler, the current one is used. The `preload_behaviors` parameter
   * uses this method to preload behaviors at startup.
   * @param behavior Behavior resource to add.
   * @return Names of the trees that were added or replaced.
   * @throw exceptions::TreeBuildError if the behavior can't be built or its trees are invalid.
   */
  std::vector<std::string> setBehavior(const core::BehaviorResource & behavior);

  /**
   * @brief Add the trees of a build request to the behavior library using a specific build handler.
   *
   * If @p build_handler_name is empty or names the build handler that is currently loaded, that instance is used.
   * Otherwise, a temporary instance builds the trees, so the loaded build handler doesn't change. The SetBehavior
   * service uses this method.
   * @param build_handler_name Fully qualified class name of the build handler. Empty for the current one.
   * @param build_request Request that specifies how to build the behavior trees.
   * @param entry_point Entry point that startExecutionFromLibrary uses when called without one.
   * @param node_manifest Behavior tree nodes the trees use.
   * @return Names of the trees that were added or replaced.
   * @throw exceptions::TreeBuildError if the build handler is unknown, rejects the request or the trees are invalid, or
   * if another build handler is requested while the `Allow other build handlers` option is disabled.
   */
  std::vector<std::string> setBehaviorWithBuildHandler(
    const std::string & build_handler_name, const std::string & build_request, const std::string & entry_point,
    const core::NodeManifest & node_manifest);

  /**
   * @brief Get the behavior library.
   * @return Tree document holding all trees that have been set.
   */
  const core::TreeDocument & getBehaviorLibrary() const;

  /**
   * @brief Remove all trees from the behavior library.
   */
  void clearBehaviorLibrary();

protected:
  /* Virtual methods to be overridden by derived classes */

  /**
   * @brief Callback invoked before building the behavior tree.
   *
   * Together with GenericTreeExecutorNode::postBuild, this is the place to link the tree to memory outside of it, e.g.
   * objects owned by the executor. Build handlers should not provide such memory.
   *
   * @note This hook is used in the TreeConstructor returned by GenericTreeExecutorNode::makeTreeConstructor,
   * GenericTreeExecutorNode::makeTreeConstructorWithBuildHandler and
   * GenericTreeExecutorNode::makeTreeConstructorFromLibrary. Remember that if you pass a custom TreeConstructor
   * directly to TreeExecutorBase::startExecution, you bypass this hook if you don't explicitly include it.
   * @param builder Tree builder to be configured.
   * @param build_request Behavior build request.
   * @param entry_point Single point of entry for behavior execution.
   * @param node_manifest Behavior tree node manifest.
   * @param bb Local blackboard of the tree being created.
   */
  virtual void preBuild(
    core::TreeBuilder & builder, const std::string & build_request, const std::string & entry_point,
    const core::NodeManifest & node_manifest, TreeBlackboard & bb);

  /**
   * @brief Callback invoked after the behavior tree has been instantiated.
   *
   * Together with GenericTreeExecutorNode::preBuild, this is the place to link the tree to memory outside of it, e.g.
   * objects owned by the executor. Build handlers should not provide such memory.
   *
   * @note This hook is used in the TreeConstructor returned by GenericTreeExecutorNode::makeTreeConstructor,
   * GenericTreeExecutorNode::makeTreeConstructorWithBuildHandler and
   * GenericTreeExecutorNode::makeTreeConstructorFromLibrary. Remember that if you pass a custom TreeConstructor
   * directly to TreeExecutorBase::startExecution, you bypass this hook if you don't explicitly include it.
   * @param tree Behavior tree that has been created and is about to be executed.
   */
  virtual void postBuild(Tree & tree);

  /**
   * @brief Callback invoked when the SetBehavior service receives a request.
   *
   * Building and verifying a behavior blocks the node. Override this callback and throw an exception to reject the
   * request before that, if the executor can't accept a behavior in its current state.
   */
  virtual void onSetBehaviorRequest();

  /**
   * @brief Callback invoked when a behavior is set, once its trees are verified and part of the behavior library.
   *
   * Override it if the executor prepares something for the behavior, e.g. builds its tree ahead of time. Throw an
   * exception to reject the behavior: the library is then restored.
   *
   * @note The callback isn't invoked for `preload_behaviors`, because they are set while this class is constructed.
   */
  virtual void onSetBehavior();

  virtual bool onTick() override;

  virtual bool afterTick() override;

public:
  /* Utility methods */

  /**
   * @brief Get a copy of the current executor parameters.
   * @return Current executor parameters.
   */
  ExecutorParameters getExecutorParameters() const;

  /**
   * @brief Assemble all parameters of this node that have a specific prefix.
   * @param prefix Only consider parameters that have this prefix in their names.
   * @return Map of parameter names and their respective values.
   */
  std::map<std::string, rclcpp::ParameterValue> getParameterValuesWithPrefix(const std::string & prefix);

  /**
   * @brief Get the name of a parameter without its prefix.
   * @param prefix Prefix to remove from @p param_name.
   * @param param_name Name of the parameter with its prefix.
   * @return Name of the parameter without its prefix.
   */
  static std::string stripPrefixFromParameterName(const std::string & prefix, const std::string & param_name);

  /**
   * @brief Update the internal buffer of scripting enums.
   * @param value_map Map of parameter names and their respective values.
   * @param simulate Set to `true` to only validate.
   * @return `true` if updating is possible.
   */
  bool updateScriptingEnumsWithParameterValues(
    const std::map<std::string, rclcpp::ParameterValue> & value_map, bool simulate = false);

  /**
   * @brief Update the global blackboard using parameter values.
   * @param value_map Map of parameter names and their respective values.
   * @param simulate Set to `true` to only validate.
   * @return `true` if updating is possible.
   */
  bool updateGlobalBlackboardWithParameterValues(
    const std::map<std::string, rclcpp::ParameterValue> & value_map, bool simulate = false);

  /**
   * @brief Create a callback that builds a behavior tree according to a specific request.
   *
   *
   * @param build_request Request that specifies how to build the behavior tree.
   * @param entry_point Single point of entry for behavior execution.
   * @param node_manifest Behavior tree node manifest.
   * @return Callback for creating the behavior tree.
   */
  TreeConstructor makeTreeConstructor(
    const std::string & build_request, const std::string & entry_point = "",
    const core::NodeManifest & node_manifest = {});

  /**
   * @brief Get the name of the build handler that is currently loaded (the `build_handler` parameter).
   * @return Fully qualified class name of the build handler, or `none`.
   */
  const std::string & getBuildHandlerName() const;

  /**
   * @brief Create a callback that builds a behavior tree using a specific build handler.
   *
   * If @p build_handler_name is empty or names the build handler that is currently loaded, this is the same as
   * makeTreeConstructor. `library` starts a tree of the behavior library and `none` builds without a build handler.
   * Otherwise, a temporary instance of the build handler serves this request only, so the loaded build handler (the
   * `build_handler` parameter) doesn't change.
   * @param build_handler_name Fully qualified class name of the build handler. Empty for the current one.
   * @param build_request Request that specifies how to build the behavior tree.
   * @param entry_point Single point of entry for behavior execution.
   * @param node_manifest Behavior tree node manifest.
   * @return Callback for creating the behavior tree.
   * @throw exceptions::TreeBuildError if the build handler is unknown or rejects the request, or if another build
   * handler is requested while the `Allow other build handlers` option is disabled.
   */
  TreeConstructor makeTreeConstructorWithBuildHandler(
    const std::string & build_handler_name, const std::string & build_request, const std::string & entry_point = "",
    const core::NodeManifest & node_manifest = {});

  /**
   * @brief Create a callback that builds the behavior tree described by a behavior specification.
   *
   * Decodes the node manifest of @p spec and passes the specification on to makeTreeConstructorWithBuildHandler.
   * @param spec Behavior to build.
   * @return Callback for creating the behavior tree.
   * @throw exceptions::TreeBuildError if the build handler is unknown or rejects the request, or if another build
   * handler is requested while the `Allow other build handlers` option is disabled.
   */
  TreeConstructor makeTreeConstructor(const BehaviorSpec & spec);

  /**
   * @brief Create a callback that builds a behavior tree of the behavior library.
   *
   * The callback uses a copy of the library, so trees that are set afterwards don't affect it.
   * @param entry_point Tree to build, optionally with initial blackboard values (`MyTree(key=value,...)`). If empty,
   * the entry point of the behavior that was set last is used.
   * @param node_manifest Additional behavior tree nodes to load.
   * @return Callback for creating the behavior tree.
   * @throw exceptions::TreeBuildError if the library is empty or doesn't contain the requested tree.
   */
  TreeConstructor makeTreeConstructorFromLibrary(
    const std::string & entry_point = "", const core::NodeManifest & node_manifest = {});

  /**
   * @brief Create a tree builder for building the behavior tree.
   * @return Shared pointer to the created tree builder.
   */
  core::TreeBuilder::SharedPtr createTreeBuilder();

  /**
   * @brief Reset the global blackboard and clear all entries.
   * @return `true` if blackboard was cleared, `false` if executor is not idle.
   */
  virtual bool clearGlobalBlackboard() override;

private:
  /* Internal callbacks */

  rcl_interfaces::msg::SetParametersResult on_set_parameters_callback_(
    const std::vector<rclcpp::Parameter> & parameters);

  void parameter_event_callback_(const rcl_interfaces::msg::ParameterEvent & event);

  rclcpp_action::GoalResponse handle_command_goal_(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const CommandActionContext::Goal> goal_ptr);
  rclcpp_action::CancelResponse handle_command_cancel_(
    std::shared_ptr<CommandActionContext::GoalHandle> goal_handle_ptr);
  void handle_command_accept_(std::shared_ptr<CommandActionContext::GoalHandle> goal_handle_ptr);

  void handle_set_behavior_(
    const std::shared_ptr<auto_apms_interfaces::srv::SetBehavior::Request> request,
    std::shared_ptr<auto_apms_interfaces::srv::SetBehavior::Response> response);

  void checkOtherBuildHandlerAllowed(const std::string & name) const;

  Tree constructTree(
    TreeBuildHandler * build_handler_ptr, const std::string & build_request, const std::string & entry_point,
    const core::NodeManifest & node_manifest, TreeBlackboardSharedPtr bb_ptr);

  std::vector<std::string> buildAndSetBehavior(
    TreeBuildHandler & build_handler, const std::string & build_handler_name, const std::string & build_request,
    const std::string & entry_point, const core::NodeManifest & node_manifest);

protected:
  /**
   * @brief Load a particular behavior tree build handler plugin as the executor's build handler.
   *
   * The executor calls this when the `build_handler` parameter changes. Set that parameter instead of calling this
   * directly, so the parameter reflects the loaded build handler.
   * @param name Fully qualified name of the build handler class. Set to `"none"` to unload.
   */
  void loadBuildHandler(const std::string & name);

  /**
   * @brief Create a temporary instance of a build handler that doesn't replace the loaded one.
   * @param name Fully qualified name of the build handler class.
   * @return New build handler instance.
   * @throw exceptions::TreeBuildError if the build handler is unknown or can't be created, or if the `Allow other build
   * handlers` option is disabled.
   */
  TreeBuildHandler::UniquePtr createTemporaryBuildHandler(const std::string & name);

  const Options executor_options_;
  ExecutorParameterListener executor_param_listener_;

  core::NodeRegistrationLoader::SharedPtr tree_node_loader_ptr_;
  TreeBuildHandlerLoader::UniquePtr build_handler_loader_ptr_;
  TreeBuildHandler::UniquePtr build_handler_ptr_;
  std::string current_build_handler_name_;
  std::map<std::string, int> scripting_enums_;
  std::map<std::string, rclcpp::ParameterValue> translated_global_blackboard_entries_;
  std::unique_ptr<core::TreeDocument> behavior_library_ptr_;
  std::string behavior_library_entry_point_;

private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_callback_handle_ptr_;
  std::shared_ptr<rclcpp::ParameterEventHandler> parameter_event_handler_ptr_;
  rclcpp::ParameterEventCallbackHandle::SharedPtr parameter_event_callback_handle_ptr_;

  // Command action interface (optional)
  rclcpp_action::Server<CommandActionContext::Type>::SharedPtr command_action_ptr_;
  rclcpp::TimerBase::SharedPtr command_timer_ptr_;

  // Clear blackboard service (optional)
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_blackboard_service_ptr_;

  // Set behavior service (optional)
  rclcpp::Service<auto_apms_interfaces::srv::SetBehavior>::SharedPtr set_behavior_service_ptr_;
  rclcpp::Service<auto_apms_interfaces::srv::GetBehaviorLibrary>::SharedPtr get_behavior_library_service_ptr_;
};

}  // namespace auto_apms_behavior_tree