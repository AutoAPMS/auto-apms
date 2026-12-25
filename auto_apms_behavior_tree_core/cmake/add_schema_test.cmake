# Copyright 2026 Robin Müller
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#
# Add a test that validates behavior tree files.
#
# The test checks the structure of the files as well as the names and the ports of the built-in nodes. All other nodes
# are accepted without checking their ports. Requires xmllint, so add <test_depend>libxml2-utils</test_depend> to your
# package.xml.
#
# :param ARGN: Behavior tree XML files.
# :type ARGN: list of files
#
# @public
#
function(auto_apms_behavior_tree_add_schema_test)
  find_program(XMLLINT xmllint REQUIRED)
  add_test(NAME ${PROJECT_NAME}_tree_schema
    COMMAND "${XMLLINT}" --noout --schema "${_AUTO_APMS_BEHAVIOR_TREE_CORE__TREE_SCHEMA_FILE}" ${ARGN}
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )
endfunction()
