// Copyright 2025 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef BT_EXAMPLES__TEXT_UTILS_HPP_
#define BT_EXAMPLES__TEXT_UTILS_HPP_

#include <string>
#include <behaviortree_cpp/bt_factory.h>

namespace bt_examples
{

/**
 * @brief Expands blackboard references in a text.
 * 
 * Replaces {variable} with the value of the variable in the blackboard.
 * Example: "Hello {name}" -> "Hello Juan" if name="Juan"
 * 
 * @param text Text with variables in braces
 * @param blackboard Blackboard of the behavior tree
 * @return Text with the variables expanded
 */
std::string expandBlackboardVariables(
  const std::string & text,
  const BT::Blackboard::Ptr & blackboard);

/**
 * @brief Formats a semicolon-separated list in natural language.
 * 
 * Example: "water;coffee;tea" -> "water, coffee and tea"
 * 
 * @param text Text with items separated by semicolons
 * @return Text formatted as a natural-language list
 */
std::string formatSemicolonList(const std::string & text);

/**
 * @brief Applies all text formatting (expands variables and formats lists).
 * 
 * @param text Text to format
 * @param blackboard Blackboard of the behavior tree
 * @return Fully formatted text
 */
std::string formatText(
  const std::string & text,
  const BT::Blackboard::Ptr & blackboard);

}  // namespace bt_examples

#endif  // BT_EXAMPLES__TEXT_UTILS_HPP_
