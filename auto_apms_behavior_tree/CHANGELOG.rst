^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package auto_apms_behavior_tree
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.8.0 (2026-12-17)
------------------
* fix: allow registering trees with a node manifest file (#23)
* feat(ros2behavior): add --node-name to ros2 behavior run
* feat(behavior_tree): parameter nodes target nodes named by the blackboard or the manifest topic
* feat(behavior_tree): SetParametersFromFile sets a node's parameters from a parameter file
* fix(behavior_tree): resolve package:// with get_package_share_path (Rolling has no get_package_share_directory.hpp)
* feat(behavior_tree): behavior library in the executor, served by SetBehavior
* feat(behavior_tree): start library trees only with build handler 'library'
* feat(behavior_tree): preload the behavior library at startup
* feat(behavior_tree): behavior_library lists the library's trees, preload_behaviors preloads it
* refactor(behavior_tree): rename parameter behavior_library to tree_library
* refactor(behavior_tree): getTreeLibrary and clearTreeLibrary
* feat(behavior_tree): SetBehavior builds with a temporary build handler
* feat(behavior_tree): StartTreeExecutor goals use a temporary build handler
* feat(behavior_tree): check allow_other_build_handlers where temporary build handlers are created
* feat(interfaces): StartTreeExecutor goal constants BUILD_HANDLER_NONE and BUILD_HANDLER_LIBRARY
* revert(behavior_tree): name the parameter and methods behavior_library again
* feat(behavior_tree): destroy build handlers of single requests once the tree is built
* Clean build on all distros: warnings and plugins.xml escaping
* Executor: GetBehaviorLibrary service replaces the behavior_library parameter
* Executor: explain why a run failed
* Fix inserting trees from resources and building missions with contingencies
* Add BehaviorSpec and GenericTreeExecutorNode::makeTreeConstructor(BehaviorSpec)
* Contributors: Robin Müller


1.7.0 (2026-10-16)
------------------
* Allow embedding node registration options inline with the behavior tree xml (`#20 <https://github.com/AutoAPMS/auto-apms/issues/20>`_)
  * Add setter/getter for registration options specified inline the xml
  * add evaluation of inline registration options and introduce lazy port info cache
  * feature: add method to automatically set all inline registration options based on current node manifest of parent doc
* fix: resolve rolling regressions caused by upstream api changes
* Contributors: Robin Müller

1.6.0 (2026-10-16)
------------------
* add startExecution method to TreeExecutorBase that allows for providing a finished BT::Tree
* feature: add new include tag for including autoapms tree resources
* feat: add option to toggle tree executor's strict unkown parameter removal
* Merge pull request `#21 <https://github.com/AutoAPMS/auto-apms/issues/21>`_ from AutoAPMS/feature/node-manifest-parent-option
  Add parent field support to node registration options and tests
* Add parent field support to node registration options and tests
  - Introduced a parent field in NodeRegistrationOptions for inheritance.
  - Updated YAML encoding/decoding to handle parent field resolution.
  - Added tests for parent field functionality in NodeRegistrationOptions and NodeManifest.
  - Created a test node manifest for verifying parent field resolution.
* Add composition and lifecycle behavior tree nodes
* executor: make generic executor node more accessible when using composition
* cli: assume a default tick rate if no parameter is defined by the executor node
* cli: Replace keep_blackboard with clear_blackboard arg
  Co-authored-by: Copilot <copilot@github.com>
* cli: add namespace argument to behavior run and behavior node call commands
* Add PublishTwist standard node
* Contributors: Robin Müller

1.5.1 (2026-04-07)
------------------
* feature: add executor ctor accepting a shared node pointer
* Add tests for alias-only behavior resource lookup
* Fix linting
* Fix resource aliasing/lookup and shorthanding formats
* feature: allow encoding inital blackboard in entry point
* Contributors: Robin Müller

1.5.0 (2026-03-06)
------------------
* Merge pull request `#18 <https://github.com/AutoAPMS/auto-apms/issues/18>`_ from AutoAPMS/feature/event-based-executor
  Refactor: Tree executor modularity
* fix linting
* Merge branch 'feature/event-based-executor' of https://github.com/AutoAPMS/auto-apms into feature/event-based-executor
* Merge pull request `#19 <https://github.com/AutoAPMS/auto-apms/issues/19>`_ from AutoAPMS/copilot/sub-pr-18
  Fix race condition in ActionBasedTreeExecutorNode: per-goal TreeConstructor storage via UUID map
* Replace pending_tree_constructor\_ with UUID-keyed map to fix race condition
  Co-authored-by: robin-mueller <83639955+robin-mueller@users.noreply.github.com>
* Fix typos
* Merge branch 'feature/event-based-executor' of https://github.com/AutoAPMS/auto-apms into feature/event-based-executor
* Fix typo
* remove unused includes
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Fix linting
* Make executor names more concise
* Merge pull request `#17 <https://github.com/AutoAPMS/auto-apms/issues/17>`_ from AutoAPMS/feature/allow-custom-node-registration-plugins
  Allow customizing node registration classes
* Add convenience methods for custom tree constructor callbacks
* Unify executor options
* Add event based executors
* Add support for customizing the node registration class using pluginlib
* fix: remove project name prefix for executor_params library is ok since it is part of exported library with unique name
* fix: introduce namespaced shared library names to avoid name clashes in merged installs
* Add pre and post build callbacks for TreeExecutorNode
* feature: allow for skipping the executor node configurations when using ros2 behavior send
* feature: add more customization options to TreeExecutorNode
* Fix get parameter node to return fail status instead of throwing when parameter was not found and undeclared params are not allowed
* Merge pull request `#16 <https://github.com/AutoAPMS/auto-apms/issues/16>`_ from AutoAPMS/feature/node-element-iteration
  Feature: Add features for better node element parsing
* Add tests for node model types passed as template argument
* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller, copilot-swe-agent[bot]

* Fix linting
* Make executor names more concise
* Merge pull request `#17 <https://github.com/AutoAPMS/auto-apms/issues/17>`_ from AutoAPMS/feature/allow-custom-node-registration-plugins
  Allow customizing node registration classes
* Add convenience methods for custom tree constructor callbacks
* Unify executor options
* Add event based executors
* Add support for customizing the node registration class using pluginlib
* fix: remove project name prefix for executor_params library is ok since it is part of exported library with unique name
* fix: introduce namespaced shared library names to avoid name clashes in merged installs
* Add pre and post build callbacks for TreeExecutorNode
* feature: allow for skipping the executor node configurations when using ros2 behavior send
* feature: add more customization options to TreeExecutorNode
* Fix get parameter node to return fail status instead of throwing when parameter was not found and undeclared params are not allowed
* Merge pull request `#16 <https://github.com/AutoAPMS/auto-apms/issues/16>`_ from AutoAPMS/feature/node-element-iteration
  Feature: Add features for better node element parsing
* Add tests for node model types passed as template argument
* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller

1.4.2 (2026-02-03)
------------------
* Remove tinyxml2_vendor in favor of system dependency
* Contributors: Robin Müller

1.4.1 (2026-02-03)
------------------

1.4.0 (2026-01-30)
------------------
* Feat: Enable to use the CLI to define behaviors dynamically (`#14 <https://github.com/AutoAPMS/auto-apms/issues/14>`_)
  * Add build_request, entrypoint and node_manifest keyword args to run and send cli
  * Rename entrypoint to entry_point
  * Use hyphen instead of underscore for entry point in argparse arguments
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Rename forgotten entry point occurences
  * Update auto_apms_ros2behavior/auto_apms_ros2behavior/verb/send.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Update auto_apms_behavior_tree/auto_apms_behavior_tree/scripting.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Fix version number to match last release
* Fix: Avoid silently skipping registering nodes when another one with the same name was previously registered (`#12 <https://github.com/AutoAPMS/auto-apms/issues/12>`_)
  * Remove insufficient check for node equality
  * Update documentation for clarifying the decision of being more strict with duplicate node names
  * Add applyNodeNamespace methods and extend tests for the tree builder API
  * Fix typo
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Add tests for registering nodes using existing plugins
  * fix docs for newTreeFromResource
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Also apply namespace to bt factory registrations
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Add ament_cmake_copyright to all packages
* Change default integer type from int64_t to standard int for better compatibility
* Move auto_apms_simulation to seperate repo and update package manifests for ros index
* Change URLs after move to organization
* Move python scripting tools to auto_apms_behavior_tree package
* fix: Make RosPublisherNode waiting for at least one subscriber on init
* node: add PublishPose node
* [NodeManifest] Allow hiding node ports (`#9 <https://github.com/AutoAPMS/auto-apms/issues/9>`_)
  * Add method to write node model from NodeModelMap
  * Add registration option hidden_ports and TreeDocument implementation to hide port
  * Introduce individual job names in CI for each ROS 2 distro
  NOTE: Rolling build is currently broken since there is an issue with BT.CPP 4.8 and the tinyxml2 version on Ubuntu 24 systems
* Fix linting
* Add std_srvs nodes
* Contributors: Robin Müller

1.3.0 (2025-09-21)
------------------
* Rename connection to topic since it's the ros nomenclature
* Add support for port_defaults and description fields in node manifest
* Add native node model xml file
* Contributors: Robin Müller

1.2.0 (2025-08-17)
------------------
* Rename declare\_* to register\_* for clarity and consistency
* Update links to docs
* Refactor for multi distro build
* Add test for RosSubscriberNode
* Remove boost dependency
* Add RunBehavior launch action
* Fix linting
* Fix linting
* Refactor
* Add node sub verb
* Apply changes to auto_apms_mission
* Update ros2cli verbs
* Add entrypoint
* A lot of refactorings
* Add python api for more resources
* Add extra field to node registration options for customizing node implementations using additional parameters
* Explicitly set the build handler in run_tree executable
* Add std_srvs to export deps of auto_apms_behavior_tree
* Add clear_blackboard service for tree executor
* Support inheriting logging severity from parent logger in individual behavior tree nodes
* Contributors: Robin Müller

1.1.0 (2025-05-07)
------------------
* Update pre commits
* Don't update ros params after tick if new_parameters empty
* Add python dependencies to package.xml of auto_apms_simulation
* Contributors: Robin Müller

1.0.0 (2025-02-02)
------------------
* Update docs
* Add simple skill example
* Improve cmake configuration when building examples
* Extend API docs
* Add docs for tree document API
* Improvements for enabling hogwarts demo
* Update readme
* Optimize run_tree for pyrobosim
* Add lightweight package for simulation using pyrobosim
* Implement mission launch using multiple nodes
* Implement mission builder and verify functionality
* Fix mission builder. Currently without events
* Commit before TreeDocument and TreeBuilder refactor
* Add code generation for declared nodes using CMake
* Test set and get parameter nodes
* Improve TreeBuilder and refactor ROS behavior tree nodes
* Seperate TreeBuilder and TreeDocument API
* Improve mission builder
* Add mission framework
* Add mission orchestrator
* Improve cmake macros for metadata generation
* Fix bug when creating node models (Ambiguity check fails)
* Fix tinyxml2
* Fix build by using behaviortree_cpp package from ros index
* Add auto_apms_behavior_tree_core
* Renaming and bug fix
* Support type conversion for blackboard and enum parameters
* Add dynamic blackboard parameter support to tree executor server
* Add possibility to specify port values of nodes using TreeBuilder
* New clang format style
* Add run_tree_node executable
* Remove unnecessary parameters from node manifest and add ambuiguity check for node registration loader
* Rename auto_apms_core to auto_apms_util
* Polish tree executor
* Add node overrides
* Refactor node base classes
* Test tree executor
* Mostly renaming
* Add build directors
* Implement executor in run_behavior_tree
* Extend BTCreator and BTExecutorBase
* Executor base
* Introduce generic executable for running behavior trees
* Use own node base implementation
* Fix docs and ci
* Improve api docs
* Seperate to individual packages
* Contributors: Robin Müller
