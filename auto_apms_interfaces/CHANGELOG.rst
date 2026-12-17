^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package auto_apms_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.8.0 (2026-12-17)
------------------
* feat(behavior_tree): behavior library in the executor, served by SetBehavior
* feat(behavior_tree): start library trees only with build handler 'library'
* feat(behavior_tree): SetBehavior builds with a temporary build handler
* feat(behavior_tree): StartTreeExecutor goals use a temporary build handler
* feat(interfaces): StartTreeExecutor goal constants BUILD_HANDLER_NONE and BUILD_HANDLER_LIBRARY
* Clean build on all distros: warnings and plugins.xml escaping
* Executor: GetBehaviorLibrary service replaces the behavior_library parameter
* Contributors: Robin Müller


1.7.0 (2026-10-16)
------------------

1.6.0 (2026-10-16)
------------------
* add SetBehavior service
* Contributors: Robin Müller

1.5.1 (2026-04-07)
------------------

1.5.0 (2026-03-06)
------------------
* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller

* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller

1.4.2 (2026-02-03)
------------------

1.4.1 (2026-02-03)
------------------

1.4.0 (2026-01-30)
------------------
* Change entrypoint field of StartTreeExecutor to entry_point (could be a breaking change)

1.3.0 (2025-09-21)
------------------

1.2.0 (2025-08-17)
------------------
* Add test for RosSubscriberNode
* Remove boost dependency
* Refactor
* Update ros2cli verbs
* Add entrypoint
* Add std::vector<float> conversion from string for behavior trees
* Contributors: Robin Müller

1.1.0 (2025-05-07)
------------------
* Make GoTo node more general
* find_package(rosidl_default_generators) before geometry_msgs
* Contributors: Robin Müller

1.0.0 (2025-02-02)
------------------
* Add simple skill example
* Improve cmake configuration when building examples
* Commit before TreeDocument and TreeBuilder refactor
* Add mission framework
* Add mission orchestrator
* Renaming and bug fix
* Support type conversion for blackboard and enum parameters
* Add possibility to specify port values of nodes using TreeBuilder
* Rename auto_apms_core to auto_apms_util
* Add node overrides
* Test tree executor
* Add build directors
* Seperate to individual packages
* Change package.xml details
* Redesign resource system
* Contributors: Robin Müller
