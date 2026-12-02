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

#include <exception>
#include <filesystem>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "auto_apms_behavior_tree_core/node.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "rclcpp/parameter_map.hpp"

#define INPUT_KEY_NODE_NAME "node"
#define INPUT_KEY_FILE "file"
#define INPUT_KEY_ALLOW_EMPTY "allow_empty"
#define INPUT_KEY_RELOAD "reload"
#define INPUT_KEY_IGNORE "ignore"

namespace auto_apms_behavior_tree
{

/**
 * Sets the parameters that a ROS 2 parameter file holds for a node. The file has the usual format of `--params-file`:
 * node names with their `ros__parameters`, including the wildcards `/**` and `/*` (e.g.
 * `/**: my_node: ros__parameters: ...` applies to `my_node` in any namespace). Of all its entries, those that match the
 * targeted node's fully qualified name are set at once through the node's `set_parameters_atomically` service: either
 * all of them or none.
 *
 * By default the file is read once: when the tree is created if the file and the targeted node are known by then (a
 * literal or a blackboard entry set before), else at the first tick. The values are kept, the file is closed right
 * after reading, and later ticks send the same values (a changed file applies to a new tree). With `reload`, the file
 * is read again at every tick, so a tree that is kept applies a changed file. A changed file name (a blackboard entry)
 * is always read anew.
 *
 * Parameters named in `ignore` (separated by ';') are left out, e.g. `type`, which a ros2_control controller's file
 * holds for the controller manager but the controller does not declare (setting an undeclared parameter fails, and
 * with it the whole atomic call).
 *
 * The values keep the types of the file: a parameter declared as double needs `1.0`, not `1`. A file that cannot be
 * read or holds no parameters for the node (unless `allow_empty`) makes the node fail when ticked, as does a rejected
 * value.
 *
 * The targeted node is given like for SetParameter: by the input port `node` (a name or a blackboard entry set before
 * the tree is created; empty: this executor's node), or by the `topic` of a node manifest, e.g.
 * `(input:robot)/my_node/set_parameters_atomically`.
 */
class SetParametersFromFile : public core::RosServiceNode<rcl_interfaces::srv::SetParametersAtomically>
{
  static constexpr const char * SERVICE_SUFFIX = "/set_parameters_atomically";
  static constexpr const char * PACKAGE_PREFIX = "package://";

  // The parameters of a file for a node, as read
  struct Loaded
  {
    std::string file;      // As given (port value)
    std::string node_fqn;  // The node they were matched against
    std::string path;      // Resolved path
    std::vector<rclcpp::Parameter> parameters;
    std::string error;  // Not empty if the file could not be read
  };

public:
  SetParametersFromFile(const std::string & instance_name, const Config & config, const Context & context)
  : RosServiceNode(instance_name, config, context)
  {
    // Named by a node manifest's topic: the base class has created the client (or creates it on the first tick)
    if (context_.getRegistrationOptions().topic == core::NodeRegistrationOptions().topic) {
      std::string node_name = context_.getFullyQualifiedRosNodeName();
      if (
        config.input_ports.find(INPUT_KEY_NODE_NAME) != config.input_ports.end() &&
        !config.input_ports.at(INPUT_KEY_NODE_NAME).empty()) {
        const BT::Expected<std::string> expected_node_name = getInput<std::string>(INPUT_KEY_NODE_NAME);
        if (!expected_node_name || expected_node_name.value().empty()) {
          throw exceptions::RosNodeError(
            context_.getFullyQualifiedTreeNodeName(this) +
            " - Cannot determine the targeted ROS 2 node from input port '" + INPUT_KEY_NODE_NAME + "' (" +
            config.input_ports.at(INPUT_KEY_NODE_NAME) +
            "): " + (expected_node_name ? std::string("value is empty") : expected_node_name.error()) +
            ". A blackboard entry must be set before the tree is created.");
        }
        node_name = expected_node_name.value();
      }
      createClient(node_name + SERVICE_SUFFIX);
    }

    // Read the file now if it and the targeted node are known already (errors are reported when ticked)
    const BT::Expected<std::string> file = getInput<std::string>(INPUT_KEY_FILE);
    std::string node_fqn;
    if (file && !file.value().empty() && targetedNode(node_fqn)) {
      loaded_ = load(file.value(), node_fqn);
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>(
        INPUT_KEY_NODE_NAME,
        "Name of the targeted ROS 2 node (a blackboard entry must be set before the tree is created). Leave empty to "
        "target this executor's node."),
      BT::InputPort<std::string>(
        INPUT_KEY_FILE,
        "ROS 2 parameter file (YAML): an absolute path, or 'package://<package>/<path>' relative to the share "
        "directory of a package."),
      BT::InputPort<bool>(
        INPUT_KEY_RELOAD, false,
        "Read the file again at every tick. Otherwise it is read once (when the tree is created or at the first tick) "
        "and the values are kept."),
      BT::InputPort<std::string>(
        INPUT_KEY_IGNORE, "",
        "Names of parameters of the file to leave out, separated by ';' (e.g. 'type' for the file of a ros2_control "
        "controller)."),
      BT::InputPort<bool>(
        INPUT_KEY_ALLOW_EMPTY, false,
        "Succeed if the file has no parameters for the targeted node (else that is a failure, e.g. a misspelled "
        "node name)."),
    };
  }

  bool setRequest(Request::SharedPtr & request) override final
  {
    const std::string name = context_.getFullyQualifiedTreeNodeName(this);
    nothing_to_set_ = false;
    const BT::Expected<std::string> expected_file = getInput<std::string>(INPUT_KEY_FILE);
    if (!expected_file || expected_file.value().empty()) {
      RCLCPP_ERROR(logger_, "%s - Parameter file must not be empty.", name.c_str());
      return false;
    }
    std::string node_fqn;
    targetedNode(node_fqn);
    const BT::Expected<bool> reload = getInput<bool>(INPUT_KEY_RELOAD);
    if (
      !loaded_ || (reload && reload.value()) || loaded_->file != expected_file.value() ||
      loaded_->node_fqn != node_fqn) {
      loaded_ = load(expected_file.value(), node_fqn);
    }
    if (!loaded_->error.empty()) {
      RCLCPP_ERROR(logger_, "%s - %s", name.c_str(), loaded_->error.c_str());
      return false;
    }
    std::set<std::string> ignored;
    if (const BT::Expected<std::string> ignore = getInput<std::string>(INPUT_KEY_IGNORE); ignore) {
      std::stringstream names(ignore.value());
      for (std::string ignored_name; std::getline(names, ignored_name, ';');) {
        if (!ignored_name.empty()) ignored.insert(ignored_name);
      }
    }
    requested_ = 0;
    for (const rclcpp::Parameter & parameter : loaded_->parameters) {
      if (ignored.count(parameter.get_name())) continue;
      request->parameters.push_back(parameter.to_parameter_msg());
      ++requested_;
    }
    if (requested_ == 0) {
      const BT::Expected<bool> allow_empty = getInput<bool>(INPUT_KEY_ALLOW_EMPTY);
      if (!allow_empty || !allow_empty.value()) {
        RCLCPP_ERROR(
          logger_, "%s - The parameter file '%s' has no parameters for node '%s'.", name.c_str(), loaded_->path.c_str(),
          node_fqn.c_str());
        return false;
      }
      // The service rejects an empty request: nothing is sent and the node succeeds (see onFailure)
      RCLCPP_DEBUG(
        logger_, "%s - No parameters for node '%s' in '%s'", name.c_str(), node_fqn.c_str(), loaded_->path.c_str());
      nothing_to_set_ = true;
      return false;
    }
    return true;
  }

  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override final
  {
    if (!response->result.successful) {
      RCLCPP_ERROR(
        logger_, "%s - Failed to set the %zu parameters of '%s' via service '%s': %s",
        context_.getFullyQualifiedTreeNodeName(this).c_str(), requested_, loaded_->path.c_str(),
        getServiceName().c_str(), response->result.reason.c_str());
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_DEBUG(
      logger_, "%s - Set %zu parameters of '%s' via service '%s'", context_.getFullyQualifiedTreeNodeName(this).c_str(),
      requested_, loaded_->path.c_str(), getServiceName().c_str());
    return BT::NodeStatus::SUCCESS;
  }

  // A file that cannot be read or holds nothing for the node is a failure of the tick (logged in setRequest), not an
  // error of the tree: the tree may fall back to other values. With allow_empty, nothing to set is a success.
  BT::NodeStatus onFailure(core::ServiceNodeErrorCode error) override
  {
    if (error == core::INVALID_REQUEST) return nothing_to_set_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    return RosServiceNode::onFailure(error);
  }

private:
  // The fully qualified name of the targeted node: that of the service without its suffix. False while the client is
  // not created yet (a manifest topic whose blackboard entry is set at runtime).
  bool targetedNode(std::string & node_fqn)
  {
    node_fqn = getServiceName();
    if (node_fqn.empty() || node_fqn.front() != '/') return false;  // "unknown" without a client
    const std::string suffix = SERVICE_SUFFIX;
    if (
      node_fqn.size() >= suffix.size() &&
      node_fqn.compare(node_fqn.size() - suffix.size(), suffix.size(), suffix) == 0) {
      node_fqn.erase(node_fqn.size() - suffix.size());
    }
    return true;
  }

  // Reads the parameters of the file for the node (rcl's parser opens and closes the file)
  static Loaded load(const std::string & file, const std::string & node_fqn)
  {
    Loaded loaded;
    loaded.file = file;
    loaded.node_fqn = node_fqn;
    loaded.path = file;
    if (file.rfind(PACKAGE_PREFIX, 0) == 0) {
      const std::string rest = file.substr(std::string(PACKAGE_PREFIX).size());
      const size_t slash = rest.find('/');
      try {
        loaded.path = (std::filesystem::path(ament_index_cpp::get_package_share_directory(rest.substr(0, slash))) /
                       (slash == std::string::npos ? std::string() : rest.substr(slash + 1)))
                        .string();
      } catch (const std::exception & e) {
        loaded.error = "Cannot resolve '" + file + "': " + e.what();
        return loaded;
      }
    }
    try {
      loaded.parameters = rclcpp::parameters_from_map(
        rclcpp::parameter_map_from_yaml_file(loaded.path, node_fqn.c_str()), node_fqn.c_str());
    } catch (const std::exception & e) {
      loaded.error = "Cannot read the parameter file '" + loaded.path + "': " + e.what();
    }
    return loaded;
  }

  std::optional<Loaded> loaded_;
  bool nothing_to_set_ = false;
  size_t requested_ = 0;
};

}  // namespace auto_apms_behavior_tree

AUTO_APMS_BEHAVIOR_TREE_REGISTER_NODE(auto_apms_behavior_tree::SetParametersFromFile)
