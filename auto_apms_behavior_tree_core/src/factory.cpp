// Copyright 2024 Robin Müller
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

#include "auto_apms_behavior_tree_core/factory.hpp"

#include <set>
#include <string>

#include "auto_apms_util/string.hpp"

namespace auto_apms_behavior_tree::core
{

BT::BehaviorTreeFactory createBehaviorTreeFactory()
{
  BT::BehaviorTreeFactory factory;
  for (const std::string & name :
       auto_apms_util::splitString(_AUTO_APMS_BEHAVIOR_TREE_CORE__EXCLUDED_NATIVE_NODE_NAMES, "|")) {
    // BT.CPP only unregisters nodes that are not in this set and offers no other way to change it. The cast is well
    // defined, because the set itself isn't const, and unregisterBuilder() throws if it no longer has an effect.
    // Substitution rules are no alternative: they would also replace nodes of other types whose instance name is
    // "Timeout".
    const_cast<std::set<std::string> &>(factory.builtinNodes()).erase(name);
    factory.unregisterBuilder(name);
  }
  return factory;
}

}  // namespace auto_apms_behavior_tree::core
