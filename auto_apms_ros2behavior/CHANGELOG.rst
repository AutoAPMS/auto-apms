^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package auto_apms_ros2behavior
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.8.0 (2026-12-17)
------------------
* feat(ros2behavior): add --node-name to ros2 behavior run
* fix(ros2behavior): pass the manifest of --node-manifest to run and send
* feat(behavior_tree): start library trees only with build handler 'library'
* feat(behavior_tree): behavior_library lists the library's trees, preload_behaviors preloads it
* feat(behavior_tree): StartTreeExecutor goals use a temporary build handler
* feat(interfaces): StartTreeExecutor goal constants BUILD_HANDLER_NONE and BUILD_HANDLER_LIBRARY
* feat(ros2behavior): ros2 behavior run --executor runs a behavior with a running executor
* Contributors: Robin Müller


1.7.0 (2026-10-16)
------------------

1.6.0 (2026-10-16)
------------------
* feature: add new include tag for including autoapms tree resources
* hotfix: replace tests_require with extras_require to avoid warning
* cli: Replace keep_blackboard with clear_blackboard arg
  Co-authored-by: Copilot <copilot@github.com>
* cli: add namespace argument to behavior run and behavior node call commands
* Contributors: Robin Müller

1.5.1 (2026-04-07)
------------------

1.5.0 (2026-03-06)
------------------
* feature: allow for skipping the executor node configurations when using ros2 behavior send
* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller

* feature: allow for skipping the executor node configurations when using ros2 behavior send
* Merge for integrating small convencience test scripts for manual use
* Contributors: Robin Müller

1.4.2 (2026-02-03)
------------------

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
* Add ament_cmake_copyright to all packages
* Move auto_apms_simulation to seperate repo and update package manifests for ros index
* Improve ros2behavior cli by adding dynamic help messages
* Change URLs after move to organization
* Move python scripting tools to auto_apms_behavior_tree package
* Contributors: Robin Müller

1.3.0 (2025-09-21)
------------------
* Add support for port_defaults and description fields in node manifest
* Allow empty behavior identities with ros2 behavior run
* Contributors: Robin Müller

1.2.0 (2025-08-17)
------------------
* Refactor for multi distro build
* Fix linting
* Refactor
* Restructure examples
* Add node model parsing
* Add node sub verb
* Contributors: Robin Müller

1.1.0 (2025-05-07)
------------------

1.0.0 (2025-02-02)
------------------
