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

import argparse
import inspect

from ros2cli.node.direct import DirectNode
from auto_apms_behavior_tree.resources import get_behavior_build_handler_plugins
from auto_apms_behavior_tree_core.resources import NodeManifestResource, get_node_manifest_resource_identities
from auto_apms_behavior_tree.scripting import GENERIC_NODE_NAME, call_set_behavior, find_set_behavior_services
from ..verb import VerbExtension
from ..api import add_behavior_resource_argument_to_parser, PrefixFilteredChoicesCompleter


class SetVerb(VerbExtension):
    """
    Add a behavior to the behavior library of a running executor without starting it.

    The trees are built by the executor and replace trees with the same names. Start them later with
    'ros2 behavior run --executor <executor> --build-handler library --entry-point <tree>'.
    Define the behavior with a behavior resource, with keyword arguments, or with both to override
    individual components of the resource.
    """

    def add_arguments(self, parser, cli_name):
        """Add arguments for the set verb."""
        parser.description = inspect.cleandoc(self.__doc__)
        service_arg = parser.add_argument(
            "service_name",
            type=str,
            help="Name of the SetBehavior service of the executor (usually '<executor_name>/set_behavior')",
        )
        service_arg.completer = PrefixFilteredChoicesCompleter(find_set_behavior_services())
        behavior_arg = add_behavior_resource_argument_to_parser(parser)
        behavior_arg.nargs = "?"
        parser.add_argument(
            "--build-request",
            type=str,
            help="Build request to be passed to the build handler. If a behavior resource identity is given, override the associated build request",
        )
        build_handler_arg = parser.add_argument(
            "--build-handler",
            type=str,
            help="Build handler to use. If a behavior resource identity is given, override the associated build handler",
            metavar="<namespace>::<class_name>",
        )
        build_handler_arg.completer = PrefixFilteredChoicesCompleter(get_behavior_build_handler_plugins())
        parser.add_argument(
            "--entry-point",
            type=str,
            help="Entry point used when starting from the library without one. If a behavior resource identity is given, override the associated entry point",
        )
        manifest_arg = parser.add_argument(
            "--node-manifest",
            type=NodeManifestResource,
            help="Node manifest resource for the nodes of the behavior. If a behavior resource identity is given, override the associated node manifest",
            metavar="IDENTITY",
        )
        manifest_arg.completer = PrefixFilteredChoicesCompleter(get_node_manifest_resource_identities())

    def main(self, *, args):
        """Main function for the set verb."""
        if not (args.behavior or args.build_request):
            raise argparse.ArgumentError(None, "Either a behavior resource or a build request must be specified.")

        build_request = args.build_request or (args.behavior.build_request if args.behavior else None)
        build_handler = args.build_handler or (args.behavior.default_build_handler if args.behavior else None)
        entry_point = args.entry_point or (args.behavior.entry_point if args.behavior else None)
        node_manifest = args.behavior.node_manifest if args.behavior else None
        if args.node_manifest:
            node_manifest = args.node_manifest.node_manifest

        with DirectNode(None, node_name=GENERIC_NODE_NAME) as node:
            response = call_set_behavior(
                node,
                args.service_name,
                build_request=build_request,
                build_handler=build_handler,
                entry_point=entry_point,
                node_manifest=node_manifest,
            )
        if not response.success:
            return f"Behavior was rejected: {response.message}"
        print(response.message)
        return 0
