<p align="center">
  <img width="70%" alt="AutoAPMS" src="https://autoapms.github.io/auto-apms-guide/logo/autoapms_logo.svg">
</p>

<h3 align="center">Streamlining behaviors in ROS 2</h3>

<p align="center">
  Behavior trees fully integrated with ROS 2: build, register, compose and execute behaviors with ease.
</p>

<p align="center">
  <a href="https://autoapms.github.io/auto-apms-guide/introduction/about"><img alt="User Guide" src="https://img.shields.io/badge/docs-user%20guide-22a6b8?logo=readthedocs&logoColor=white"></a>
  <a href="https://autoapms.github.io/auto-apms/"><img alt="API Docs" src="https://img.shields.io/badge/docs-API-c2387a?logo=cplusplus&logoColor=white"></a>
  <a href="https://deepwiki.com/AutoAPMS/auto-apms"><img alt="Ask DeepWiki" src="https://deepwiki.com/badge.svg"></a>
  <a href="https://doi.org/10.5281/zenodo.14790307"><img alt="DOI" src="https://zenodo.org/badge/DOI/10.5281/zenodo.14790307.svg"></a>
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/github/license/AutoAPMS/auto-apms"></a>
</p>

<p align="center">
  <a href="https://index.ros.org/r/autoapms/#jazzy"><img alt="jazzy" src="https://img.shields.io/ros/v/jazzy/autoapms?logo=ros&label=jazzy"></a>
  <a href="https://index.ros.org/r/autoapms/#kilted"><img alt="kilted" src="https://img.shields.io/ros/v/kilted/autoapms?logo=ros&label=kilted"></a>
  <a href="https://index.ros.org/r/autoapms/#lyrical"><img alt="lyrical" src="https://img.shields.io/ros/v/lyrical/autoapms?logo=ros&label=lyrical"></a>
  <a href="https://index.ros.org/r/autoapms/#rolling"><img alt="rolling" src="https://img.shields.io/ros/v/rolling/autoapms?logo=ros&label=rolling"></a>
</p>

<p align="center">
  <a href="https://autoapms.github.io/auto-apms-guide/introduction/getting-started"><b>Getting Started</b></a> ·
  <a href="https://autoapms.github.io/auto-apms-guide/concept/fundamentals"><b>Fundamentals</b></a> ·
  <a href="https://autoapms.github.io/auto-apms-guide/tutorial/creating-a-behavior-from-scratch"><b>Creating a Behavior From Scratch</b></a> ·
  <a href="https://autoapms.github.io/auto-apms-guide/reference/behavior-tree-nodes"><b>Node Reference</b></a>
</p>

<p align="center">
  <img width="100%" alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior" src="./assets/autoapms_demo.svg">
</p>

## What is AutoAPMS?

<img align="right" width="340" alt="AutoAPMS architecture: the application sits on AutoAPMS, which connects BehaviorTree.CPP and ROS 2" src="./assets/autoapms_architecture.svg" />

**AutoAPMS** (Automated Action Planning and Management System) is a **heavily extensible** framework for **behavior-based ROS 2 applications**. It embeds [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) into ROS 2 and adds a deliberation layer on top of execution-level stacks such as PX4, ros2_control or Nav2.

With AutoAPMS you can:

- **Wrap ROS 2 interfaces as tree nodes**: turn actions, services and topics into reusable node plugins, often with a few lines of YAML instead of C++.
- **Compose behaviors**: write trees in XML, edit them graphically, or generate them in C++ with the builder API and custom build handlers.
- **Ship behaviors as resources**: register trees, nodes and behaviors in CMake, install them with your package and look them up by name on any robot.
- **Execute and control at runtime**: start behaviors through ROS 2 actions, then pause, resume, halt or terminate them, and swap the behavior the executor runs.
- **Plan missions with contingencies**: combine behaviors into missions that react to contingencies and emergencies with dedicated fallback behaviors.
- **Script and deploy from anywhere**: use the `ros2 behavior` CLI, the Python API or the web-based [AutoAPMS Studio](https://github.com/AutoAPMS/auto_apms_studio).

The goal: developing autonomous robots with behavior trees should be user-friendly and hard to get wrong.

<br clear="right"/>

## Highlights

<table>
  <tr>
    <td width="50%" valign="top"><img src="./assets/icons/resources.svg" width="44" alt=""><br><b>Resource management</b><br>Register trees, nodes and behaviors with <code>ament_cmake</code> and find them through the <code>ament_index</code></td>
    <td width="50%" valign="top"><img src="./assets/icons/plugins.svg" width="44" alt=""><br><b>Plugin-based design</b><br>Extend everything: node plugins, build handlers and custom behavior definitions</td>
  </tr>
  <tr>
    <td width="50%" valign="top"><img src="./assets/icons/builder.svg" width="44" alt=""><br><b>Builder API</b><br>Create and modify trees in C++, a supplement to BehaviorTree.CPP</td>
    <td width="50%" valign="top"><img src="./assets/icons/manifest.svg" width="44" alt=""><br><b>Node manifests</b><br>Register ROS 2 node plugins in YAML without writing a line of code</td>
  </tr>
  <tr>
    <td width="50%" valign="top"><img src="./assets/icons/executor.svg" width="44" alt=""><br><b>Behavior executor</b><br>A flexible, highly configurable engine for running behaviors as ROS 2 actions</td>
    <td width="50%" valign="top"><img src="./assets/icons/cli.svg" width="44" alt=""><br><b><code>ros2 behavior</code></b><br>Extends the ROS 2 CLI to list, inspect, run and set behaviors</td>
  </tr>
  <tr>
    <td width="50%" valign="top"><img src="./assets/icons/studio.svg" width="44" alt=""><br><b>AutoAPMS Studio</b><br>A <a href="https://github.com/AutoAPMS/auto_apms_studio">web-based editor</a> for designing and deploying behavior trees</td>
    <td width="50%" valign="top"><img src="./assets/icons/docs.svg" width="44" alt=""><br><b>Documentation</b><br>A comprehensive <a href="https://autoapms.github.io/auto-apms-guide/">User Guide</a> and <a href="https://autoapms.github.io/auto-apms/">API Docs</a></td>
  </tr>
</table>

## Getting Started

Install the binary packages for your ROS 2 distribution:

```bash
sudo apt install ros-$ROS_DISTRO-auto-apms-examples
```

This pulls in everything: the core API (`auto_apms_behavior_tree_core`), the standard nodes and behavior executor (`auto_apms_behavior_tree`) and the CLI (`auto_apms_ros2behavior`). Install them one by one if you need less.

<details>
<summary><b>Build from source instead</b></summary>
<br>

1. Create a [ROS 2 workspace](https://docs.ros.org/en/rolling/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) and clone this repository

    ```bash
    mkdir -p ros2_ws/src && cd ros2_ws
    git clone https://github.com/autoapms/auto-apms.git src/auto-apms
    ```

1. Install the dependencies (assuming ROS 2 is installed already)

    ```bash
    rosdep init  # skip if rosdep has been initialized before
    rosdep update
    rosdep install --from-paths src --ignore-src -y
    ```

1. Build all packages required for `auto_apms_examples`

    ```bash
    colcon build --packages-up-to auto_apms_examples --symlink-install
    source install/setup.bash
    ```

</details>

### Try it out

Run your first behavior with `ros2 behavior`:

```bash
ros2 behavior run auto_apms_examples::demo::HelloWorld --blackboard name:=Turtle
```

For more complex behaviors, see the [pyrobosim](https://github.com/sea-bass/pyrobosim) demo in [auto_apms_simulation](https://github.com/AutoAPMS/auto_apms_simulation).

## Command Line

`auto_apms_ros2behavior` adds the `ros2 behavior` command to the ROS 2 CLI:

| Command | What it does |
| :--- | :--- |
| `ros2 behavior list` | List all registered behaviors |
| `ros2 behavior show <behavior>` | Print the content of a behavior |
| `ros2 behavior run <behavior>` | Execute a behavior, in a new executor or in one that is already running |
| `ros2 behavior set <behavior>` | Add a behavior to the library of a running executor without starting it |
| `ros2 behavior node plugins` / `manifest` / `model` | Inspect node plugins, node manifests and node models |
| `ros2 behavior node call <manifest> <node>` | Execute a single behavior tree node |

Every command has `--help`, and tab completion works for registered behaviors and nodes.

![auto-apms-gif](https://github.com/user-attachments/assets/0039aa09-9448-4102-9eb3-38138a805728)

## Ecosystem

AutoAPMS connects to established ROS 2 stacks through dedicated extensions:

- [auto-apms-px4](https://github.com/AutoAPMS/auto-apms-px4): behavior tree nodes and modes for the PX4 Autopilot
- [auto_apms_ros2control](https://github.com/AutoAPMS/auto_apms_ros2control): plugins and extensions for ros2_control
- [auto_apms_nav2](https://github.com/AutoAPMS/auto_apms_nav2): a Nav2 compliant behavior tree navigator

Find the full list of repositories, including AutoAPMS Studio and simulation demos, at [github.com/AutoAPMS](https://github.com/AutoAPMS#repositories).

## Documentation

The [User Guide](https://autoapms.github.io/auto-apms-guide/introduction/about) covers concepts, tutorials and best practices. The [API Documentation](https://autoapms.github.io/auto-apms/) is generated with Doxygen (>= 1.10); build it locally from the repository root:

```bash
doxygen doc/Doxyfile
```

## Build Status

<p>
  <a href="https://github.com/AutoAPMS/auto-apms/actions/workflows/jazzy.yaml"><img alt="Jazzy" src="https://github.com/AutoAPMS/auto-apms/actions/workflows/jazzy.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto-apms/actions/workflows/kilted.yaml"><img alt="Kilted" src="https://github.com/AutoAPMS/auto-apms/actions/workflows/kilted.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto-apms/actions/workflows/lyrical.yaml"><img alt="Lyrical" src="https://github.com/AutoAPMS/auto-apms/actions/workflows/lyrical.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto-apms/actions/workflows/rolling.yaml"><img alt="Rolling" src="https://github.com/AutoAPMS/auto-apms/actions/workflows/rolling.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto-apms/actions/workflows/lint.yaml"><img alt="Lint" src="https://github.com/AutoAPMS/auto-apms/actions/workflows/lint.yaml/badge.svg"></a>
</p>

<details>
<summary><b>ROS 2 build farm</b></summary>

#### Repository Devel Build

| ROS 2 Jazzy | ROS 2 Kilted | ROS 2 Lyrical | ROS 2 Rolling |
| :---: | :---: | :---: | :---: |
| [![Build Status](https://build.ros2.org/job/Jdev__autoapms__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Jdev__autoapms__ubuntu_noble_amd64/) | [![Build Status](https://build.ros2.org/job/Kdev__autoapms__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Kdev__autoapms__ubuntu_noble_amd64/) | [![Build Status](https://build.ros2.org/job/Ldev__autoapms__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Ldev__autoapms__ubuntu_resolute_amd64/) | [![Build Status](https://build.ros2.org/job/Rdev__autoapms__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Rdev__autoapms__ubuntu_resolute_amd64/) |

#### Source Build

| Package | ROS 2 Jazzy | ROS 2 Kilted | ROS 2 Lyrical | ROS 2 Rolling |
| :---: | :---: | :---: | :---: | :---: |
| `auto_apms_interfaces` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_interfaces__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_interfaces__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_interfaces__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_interfaces__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_interfaces__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_interfaces__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_interfaces__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_interfaces__ubuntu_resolute__source/) |
| `auto_apms_util` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_util__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_util__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_util__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_util__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_util__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_util__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_util__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_util__ubuntu_resolute__source/) |
| `auto_apms_behavior_tree_core` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_behavior_tree_core__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_behavior_tree_core__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_behavior_tree_core__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_behavior_tree_core__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_behavior_tree_core__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_behavior_tree_core__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_behavior_tree_core__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_behavior_tree_core__ubuntu_resolute__source/) |
| `auto_apms_behavior_tree` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_behavior_tree__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_behavior_tree__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_behavior_tree__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_behavior_tree__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_behavior_tree__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_behavior_tree__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_behavior_tree__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_behavior_tree__ubuntu_resolute__source/) |
| `auto_apms_ros2behavior` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_ros2behavior__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_ros2behavior__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_ros2behavior__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_ros2behavior__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_ros2behavior__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_ros2behavior__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_ros2behavior__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_ros2behavior__ubuntu_resolute__source/) |
| `auto_apms_mission` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_mission__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_mission__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_mission__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_mission__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_mission__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_mission__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_mission__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_mission__ubuntu_resolute__source/) |
| `auto_apms_examples` | [![Build Status](https://build.ros2.org/job/Jsrc_uN__auto_apms_examples__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Jsrc_uN__auto_apms_examples__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Ksrc_uN__auto_apms_examples__ubuntu_noble__source/badge/icon)](https://build.ros2.org/job/Ksrc_uN__auto_apms_examples__ubuntu_noble__source/) | [![Build Status](https://build.ros2.org/job/Lsrc_uR__auto_apms_examples__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Lsrc_uR__auto_apms_examples__ubuntu_resolute__source/) | [![Build Status](https://build.ros2.org/job/Rsrc_uR__auto_apms_examples__ubuntu_resolute__source/badge/icon)](https://build.ros2.org/job/Rsrc_uR__auto_apms_examples__ubuntu_resolute__source/) |

#### Binary Build

##### AMD64
| Package | ROS 2 Jazzy | ROS 2 Kilted | ROS 2 Lyrical | ROS 2 Rolling |
| :---: | :---: | :---: | :---: | :---: |
| `auto_apms_interfaces` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_interfaces__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_interfaces__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_interfaces__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_interfaces__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_interfaces__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_interfaces__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_interfaces__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_interfaces__ubuntu_resolute_amd64__binary/) |
| `auto_apms_util` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_util__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_util__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_util__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_util__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_util__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_util__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_util__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_util__ubuntu_resolute_amd64__binary/) |
| `auto_apms_behavior_tree_core` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_behavior_tree_core__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_behavior_tree_core__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_behavior_tree_core__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_behavior_tree_core__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_behavior_tree_core__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_behavior_tree_core__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_behavior_tree_core__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_behavior_tree_core__ubuntu_resolute_amd64__binary/) |
| `auto_apms_behavior_tree` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_behavior_tree__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_behavior_tree__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_behavior_tree__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_behavior_tree__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_behavior_tree__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_behavior_tree__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_behavior_tree__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_behavior_tree__ubuntu_resolute_amd64__binary/) |
| `auto_apms_ros2behavior` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_ros2behavior__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_ros2behavior__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_ros2behavior__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_ros2behavior__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_ros2behavior__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_ros2behavior__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_ros2behavior__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_ros2behavior__ubuntu_resolute_amd64__binary/) |
| `auto_apms_mission` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_mission__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_mission__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_mission__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_mission__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_mission__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_mission__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_mission__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_mission__ubuntu_resolute_amd64__binary/) |
| `auto_apms_examples` | [![Build Status](https://build.ros2.org/job/Jbin_uN64__auto_apms_examples__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__auto_apms_examples__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__auto_apms_examples__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__auto_apms_examples__ubuntu_noble_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__auto_apms_examples__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__auto_apms_examples__ubuntu_resolute_amd64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__auto_apms_examples__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__auto_apms_examples__ubuntu_resolute_amd64__binary/) |

##### ARM64
| Package | ROS 2 Jazzy | ROS 2 Kilted | ROS 2 Lyrical | ROS 2 Rolling |
| :---: | :---: | :---: | :---: | :---: |
| `auto_apms_interfaces` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_interfaces__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_interfaces__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_interfaces__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_interfaces__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_interfaces__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_interfaces__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_interfaces__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_interfaces__ubuntu_resolute_arm64__binary/) |
| `auto_apms_util` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_util__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_util__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_util__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_util__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_util__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_util__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_util__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_util__ubuntu_resolute_arm64__binary/) |
| `auto_apms_behavior_tree_core` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_behavior_tree_core__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_behavior_tree_core__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_behavior_tree_core__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_behavior_tree_core__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_behavior_tree_core__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_behavior_tree_core__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_behavior_tree_core__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_behavior_tree_core__ubuntu_resolute_arm64__binary/) |
| `auto_apms_behavior_tree` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_behavior_tree__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_behavior_tree__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_behavior_tree__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_behavior_tree__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_behavior_tree__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_behavior_tree__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_behavior_tree__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_behavior_tree__ubuntu_resolute_arm64__binary/) |
| `auto_apms_ros2behavior` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_ros2behavior__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_ros2behavior__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_ros2behavior__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_ros2behavior__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_ros2behavior__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_ros2behavior__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_ros2behavior__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_ros2behavior__ubuntu_resolute_arm64__binary/) |
| `auto_apms_mission` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_mission__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_mission__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_mission__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_mission__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_mission__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_mission__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_mission__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_mission__ubuntu_resolute_arm64__binary/) |
| `auto_apms_examples` | [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_examples__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__auto_apms_examples__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_examples__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__auto_apms_examples__ubuntu_noble_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_examples__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__auto_apms_examples__ubuntu_resolute_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_examples__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__auto_apms_examples__ubuntu_resolute_arm64__binary/) |

##### RHEL x86_64
| Package | ROS 2 Jazzy (RHEL 9) | ROS 2 Kilted (RHEL 9) | ROS 2 Lyrical (RHEL 10) | ROS 2 Rolling (RHEL 10) |
| :---: | :---: | :---: | :---: | :---: |
| `auto_apms_interfaces` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_interfaces__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_interfaces__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_interfaces__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_interfaces__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_interfaces__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_interfaces__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_interfaces__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_interfaces__rhel_10_x86_64__binary/) |
| `auto_apms_util` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_util__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_util__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_util__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_util__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_util__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_util__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_util__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_util__rhel_10_x86_64__binary/) |
| `auto_apms_behavior_tree_core` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_behavior_tree_core__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_behavior_tree_core__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_behavior_tree_core__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_behavior_tree_core__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_behavior_tree_core__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_behavior_tree_core__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_behavior_tree_core__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_behavior_tree_core__rhel_10_x86_64__binary/) |
| `auto_apms_behavior_tree` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_behavior_tree__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_behavior_tree__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_behavior_tree__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_behavior_tree__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_behavior_tree__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_behavior_tree__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_behavior_tree__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_behavior_tree__rhel_10_x86_64__binary/) |
| `auto_apms_ros2behavior` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_ros2behavior__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_ros2behavior__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_ros2behavior__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_ros2behavior__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_ros2behavior__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_ros2behavior__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_ros2behavior__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_ros2behavior__rhel_10_x86_64__binary/) |
| `auto_apms_mission` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_mission__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_mission__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_mission__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_mission__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_mission__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_mission__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_mission__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_mission__rhel_10_x86_64__binary/) |
| `auto_apms_examples` | [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_examples__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__auto_apms_examples__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_examples__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Kbin_rhel_el964__auto_apms_examples__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_examples__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__auto_apms_examples__rhel_10_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_examples__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__auto_apms_examples__rhel_10_x86_64__binary/) |

</details>

## Star History

<a href="https://www.star-history.com/?repos=AutoAPMS%2Fauto-apms&type=date&legend=top-left">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/chart?repos=AutoAPMS/auto-apms&type=date&theme=dark&legend=top-left&sealed_token=2M2YDQoWvpKag320EjOcxfnSVrHXhcpnHl2J8VbJkz7D1uHvA8qiGgib1oUfEFwfJ7D6a5OqnCgdGmP3bpwvV-opXcYggYk4cBvMqNihoOQlJPUhGARlz6DvNtFYoIFrLd2y24BYcHGyb2sQTW3_H0PhVkLqMNQcL4IS2UwjeHPmiqCb9lN_-ttiya3r" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/chart?repos=AutoAPMS/auto-apms&type=date&legend=top-left&sealed_token=2M2YDQoWvpKag320EjOcxfnSVrHXhcpnHl2J8VbJkz7D1uHvA8qiGgib1oUfEFwfJ7D6a5OqnCgdGmP3bpwvV-opXcYggYk4cBvMqNihoOQlJPUhGARlz6DvNtFYoIFrLd2y24BYcHGyb2sQTW3_H0PhVkLqMNQcL4IS2UwjeHPmiqCb9lN_-ttiya3r" />
   <img alt="Star History Chart" src="https://api.star-history.com/chart?repos=AutoAPMS/auto-apms&type=date&legend=top-left&sealed_token=2M2YDQoWvpKag320EjOcxfnSVrHXhcpnHl2J8VbJkz7D1uHvA8qiGgib1oUfEFwfJ7D6a5OqnCgdGmP3bpwvV-opXcYggYk4cBvMqNihoOQlJPUhGARlz6DvNtFYoIFrLd2y24BYcHGyb2sQTW3_H0PhVkLqMNQcL4IS2UwjeHPmiqCb9lN_-ttiya3r" />
 </picture>
</a>

## Acknowledgements

This repository builds on [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) by Davide Faconti. Special thanks to him and the robotics community who made AutoAPMS possible in the first place!

### Funding

This project has received funding by the following research projects.

[emergenCITY](https://www.emergencity.de/) by [LOEWE initiative](https://wissenschaft.hessen.de/forschen/forschungsfoerderprogramm-loewe) in Hesse, Germany under [LOEWE/1/12/519/03/05.001(0016)/72]

<p align="center">
  <a href="https://www.emergencity.de/"><img src="./assets/emergenCITY_Logo_Horizontal_Color.svg" alt="emergenCITY" height="44"></a>
  &emsp;&emsp;
  <a href="https://wissenschaft.hessen.de/forschen/forschungsfoerderprogramm-loewe"><img src="./assets/LOEWE.svg" alt="LOEWE" height="50"></a>
</p>

This work was funded by the [European Regional Development Fund (ERDF)](https://ec.europa.eu/regional_policy/funding/erdf_en) and the [Hessian Ministry of Digitalisation and Innovation (Distr@l)](https://digitales.hessen.de/), as part of the [Hessian Drone Competence Centre (HDKZ)](https://drohnenkompetenzzentrum.org/).

<p align="center">
  <a href="https://drohnenkompetenzzentrum.org/"><img src="./assets/hdkz-logo-colored-blue-rgb.svg" alt="HDKZ" height="44"></a>
  &emsp;&emsp;
  <a href="https://ec.europa.eu/regional_policy/funding/erdf_en"><img src="./assets/DE_Co-fundedbytheEU_RGB_POS.png" alt="Co-funded by the European Union" height="44"></a>
  &emsp;&emsp;
  <a href="https://digitales.hessen.de/"><img src="./assets/HESSEN_Ministerien_Digitales_RGB_blau.svg" alt="Hessian Ministry of Digitalisation and Innovation" height="56"></a>
</p>
