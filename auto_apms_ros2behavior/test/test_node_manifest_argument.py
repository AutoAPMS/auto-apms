# Copyright 2026 Robin Müller
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Arguments of `ros2 behavior run` and `ros2 behavior send`. The --node-manifest argument is a node manifest resource;
the behavior functions expect its NodeManifest, which they dump into the build request. With --executor or
--start-action, `run` sends the behavior to a running executor."""

import argparse
from argparse import Namespace

import pytest
import yaml

from auto_apms_behavior_tree import scripting
from auto_apms_ros2behavior.verb import run, send


class FakeNodeManifest:
    def dump(self):
        return "manifest"


class FakeNodeManifestResource:
    # Stands in for NodeManifestResource, which needs the resource index
    def __init__(self):
        self.node_manifest = FakeNodeManifest()


def common_args(**overrides):
    args = dict(
        behavior=None,
        build_request="<root/>",
        build_handler="auto_apms_behavior_tree::TreeFromStringBuildHandler",
        entry_point="Tree",
        node_manifest=FakeNodeManifestResource(),
        blackboard=[],
        tick_rate=None,
        groot2_port=None,
        groot2_address=None,
        state_change_logger=None,
        logging=None,
        executor=None,
        start_action=None,
        clear_blackboard=False,
    )
    args.update(overrides)
    return Namespace(**args)


@pytest.fixture
def captured(monkeypatch):
    calls = {}

    def capture(**kwargs):
        calls.update(kwargs)
        return 0

    monkeypatch.setattr(run, "sync_run_generic_behavior_locally", capture)
    monkeypatch.setattr(run, "sync_run_generic_behavior_with_executor", capture)
    monkeypatch.setattr(send, "sync_run_generic_behavior_with_executor", capture)
    return calls


def test_run_passes_the_manifest_of_the_resource(captured):
    run.RunVerb().main(args=common_args(namespace=None, node_name=None))
    assert isinstance(captured["node_manifest"], FakeNodeManifest)
    assert captured["node_manifest"].dump() == "manifest"


def test_send_passes_the_manifest_of_the_resource(captured):
    verb = send.SendVerb()
    verb.action_executor_mapping = {}
    verb.main(args=common_args(action_name="/executor/start", executor="", clear_blackboard=False))
    assert isinstance(captured["node_manifest"], FakeNodeManifest)


def test_run_without_manifest_passes_none(captured):
    run.RunVerb().main(args=common_args(node_manifest=None, namespace=None, node_name=None))
    assert captured["node_manifest"] is None


def test_run_with_executor_sends_to_its_start_action(captured):
    run.RunVerb().main(args=common_args(namespace=None, node_name=None, executor="/robot/executor", tick_rate=0.05))
    assert captured["action_name"] == "/robot/executor/start"
    assert captured["executor_node_name"] == "/robot/executor"
    assert captured["static_params"] == {"tick_rate": 0.05}
    assert isinstance(captured["node_manifest"], FakeNodeManifest)


def test_run_with_start_action_only_sets_no_parameters(captured):
    run.RunVerb().main(args=common_args(namespace=None, node_name=None, start_action="/robot/run_mission"))
    assert captured["action_name"] == "/robot/run_mission"
    assert captured["executor_node_name"] is None


def test_run_rejects_options_of_the_other_mode(captured):
    with pytest.raises(argparse.ArgumentError):
        run.RunVerb().main(args=common_args(namespace="ns", node_name=None, executor="executor"))
    with pytest.raises(argparse.ArgumentError):
        run.RunVerb().main(args=common_args(namespace=None, node_name=None, clear_blackboard=True))


def test_static_parameters_are_valid_yaml(monkeypatch):
    argv = []
    monkeypatch.setattr(scripting, "get_executable_path", lambda **_: "")
    monkeypatch.setattr(scripting, "run_executable", lambda **kwargs: argv.extend(kwargs["argv"]))
    args = common_args(namespace=None, node_name=None, node_manifest=None, tick_rate=0.05, groot2_address="*")
    run.RunVerb().main(args=args)
    params = dict(argv[i + 1].split(":=", 1) for i, arg in enumerate(argv) if arg == "--param")
    assert {k: yaml.safe_load(v) for k, v in params.items()} == {
        "tick_rate": 0.05,
        "groot2_address": "*",
        "build_handler": args.build_handler,
    }
