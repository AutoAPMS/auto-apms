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

#include <iostream>
#include <stdexcept>
#include <string>

#include "auto_apms_behavior_tree_core/factory.hpp"
#include "auto_apms_behavior_tree_core/tree/tree_document.hpp"
#include "behaviortree_cpp/xml_parsing.h"

using auto_apms_behavior_tree::core::TreeDocument;
using tinyxml2::XMLElement;

namespace
{

/// Find a child by its tag and, if given, by its name
XMLElement & find(XMLElement & parent, const std::string & tag, const std::string & name = "")
{
  for (XMLElement * ele = parent.FirstChildElement(tag.c_str()); ele; ele = ele->NextSiblingElement(tag.c_str())) {
    if (name.empty() || ele->Attribute("name", name.c_str())) return *ele;
  }
  throw std::runtime_error("The schema of BehaviorTree.CPP has no " + tag + " " + name);
}

/// Add an element or attribute unless BehaviorTree.CPP already knows it
void add(XMLElement & parent, const std::string & tag, const std::string & name, const std::string & type)
{
  for (XMLElement * ele = parent.FirstChildElement(tag.c_str()); ele; ele = ele->NextSiblingElement(tag.c_str())) {
    if (ele->Attribute("name", name.c_str())) return;
  }
  XMLElement * const ele = parent.InsertNewChildElement(tag.c_str());
  ele->SetAttribute("name", name.c_str());
  ele->SetAttribute("type", type.c_str());
}

}  // namespace

/// Write the schema of BehaviorTree.CPP including what it misses to accept all valid behavior tree files of AutoAPMS
int main(int argc, char ** argv)
{
  try {
    if (argc != 2) throw std::runtime_error("Usage: create_tree_schema <output_file>");

    tinyxml2::XMLDocument doc;
    // Nodes that aren't built-in are accepted without checking their ports
    const std::string stock_schema = BT::writeTreeXSD(auto_apms_behavior_tree::core::createBehaviorTreeFactory(), true);
    if (doc.Parse(stock_schema.c_str()) != tinyxml2::XML_SUCCESS) throw std::runtime_error(doc.ErrorStr());
    XMLElement & schema = *doc.RootElement();

    // <include autoapms="package::file::tree"/>
    XMLElement & include = find(find(schema, "xs:element", TreeDocument::INCLUDE_ELEMENT_NAME), "xs:complexType");
    find(include, "xs:attribute", TreeDocument::INCLUDE_PATH_ATTRIBUTE_NAME).SetAttribute("use", "optional");
    add(include, "xs:attribute", TreeDocument::INCLUDE_RESOURCE_ATTRIBUTE_NAME, "xs:string");

    // Groot2 adds descriptions to nodes. BehaviorTree.CPP ignores them.
    add(find(schema, "xs:attributeGroup", "commonAttributeGroup"), "xs:attribute", "_description", "xs:string");

    // The node model may have default values for output ports and may describe the ports of trees
    XMLElement & output_port = find(schema, "xs:complexType", "outputPortType");
    add(find(find(output_port, "xs:simpleContent"), "xs:extension"), "xs:attribute", "default", "xs:string");
    add(
      find(find(schema, "xs:group", "treeNodesModelNodeGroup"), "xs:choice"), "xs:element",
      TreeDocument::SUBTREE_ELEMENT_NAME, "treeNodesModelNodeType");
    add(find(schema, "xs:complexType", "treeNodesModelNodeType"), "xs:attribute", "editable", "xs:boolean");

    if (doc.SaveFile(argv[1]) != tinyxml2::XML_SUCCESS) throw std::runtime_error(doc.ErrorStr());
  } catch (const std::exception & e) {
    std::cerr << "ERROR (create_tree_schema): " << e.what() << "\n";
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
