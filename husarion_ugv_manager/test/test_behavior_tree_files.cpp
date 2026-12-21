// Copyright 2026 Husarion S.A.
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

#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "ament_index_cpp/get_package_share_path.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

#include "husarion_ugv_manager/behavior_tree_utils.hpp"

namespace
{

using PortDefaults = std::map<std::string, std::optional<std::string>>;

struct NodeModel
{
  std::string kind;
  PortDefaults ports;
};

// behaviortree_ros2 gives its service_name and topic_name ports these defaults to mark them as
// not set, see bt_service_node.hpp and bt_topic_sub_node.hpp.
bool IsRosNamePortUnset(const std::string & port_name, const std::string & default_value)
{
  return (port_name == "service_name" || port_name == "topic_name") &&
         (default_value.empty() || default_value == "__default__placeholder__");
}

std::string ReadFile(const std::filesystem::path & path)
{
  std::ifstream file(path);
  std::stringstream content;
  content << file.rdbuf();
  return content.str();
}

std::vector<std::string> SectionsOf(const std::string & xml, const std::string & tag)
{
  std::vector<std::string> sections;
  const std::regex section_regex("<" + tag + "(\\s[^>]*)?>([\\s\\S]*?)</" + tag + ">");
  for (std::sregex_iterator it(xml.begin(), xml.end(), section_regex), end; it != end; ++it) {
    sections.push_back((*it)[2].str());
  }
  return sections;
}

std::map<std::string, NodeModel> ParseTreeNodesModel(const std::string & xml)
{
  std::map<std::string, NodeModel> models;
  const std::regex node_regex(
    "<(Action|Condition|Decorator|Control)\\s+ID=\"([^\"]+)\"[^>]*?(/>|>([\\s\\S]*?)</\\1>)");
  const std::regex port_regex("<(input_port|output_port|inout_port)\\b([^>]*)>");
  const std::regex name_regex("\\bname=\"([^\"]+)\"");
  const std::regex default_regex("\\bdefault=\"([^\"]*)\"");
  for (const auto & section : SectionsOf(xml, "TreeNodesModel")) {
    for (std::sregex_iterator it(section.begin(), section.end(), node_regex), end; it != end;
         ++it) {
      NodeModel model{(*it)[1].str(), {}};
      const std::string body = (*it)[4].str();
      for (std::sregex_iterator port(body.begin(), body.end(), port_regex); port != end; ++port) {
        const std::string attributes = (*port)[2].str();
        std::smatch name;
        std::smatch default_value;
        if (!std::regex_search(attributes, name, name_regex)) {
          continue;
        }
        model.ports[name[1].str()] = std::regex_search(attributes, default_value, default_regex)
                                       ? std::optional<std::string>(default_value[1].str())
                                       : std::nullopt;
      }
      models[(*it)[2].str()] = model;
    }
  }
  return models;
}

std::set<std::string> TagsUsedInTrees(const std::string & xml)
{
  std::set<std::string> tags;
  const std::regex tag_regex("<([A-Za-z_][A-Za-z0-9_]*)[\\s/>]");
  for (const auto & section : SectionsOf(xml, "BehaviorTree")) {
    for (std::sregex_iterator it(section.begin(), section.end(), tag_regex), end; it != end; ++it) {
      tags.insert((*it)[1].str());
    }
  }
  return tags;
}

std::vector<std::string> ConfigList(const YAML::Node & params, const std::string & key)
{
  std::vector<std::string> values;
  for (const auto & value : params[key]) {
    values.push_back(value.as<std::string>());
  }
  return values;
}

}  // namespace

// Manager name and the default BehaviorTree project set in manager.launch.yaml.
using ManagerProject = std::pair<std::string, std::string>;

class TestBehaviorTreeFiles : public testing::TestWithParam<ManagerProject>
{
public:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

protected:
  void SetUp() override
  {
    share_dir_ = ament_index_cpp::get_package_share_path("husarion_ugv_manager");
    const auto & [manager, bt_project] = GetParam();
    const auto params = YAML::LoadFile(
      (share_dir_ / "config" / (manager + ".yaml")).string())["/**"][manager]["ros__parameters"];
    btproj_path_ = share_dir_ / "behavior_trees" / bt_project;

    node_ = std::make_shared<rclcpp::Node>("test_behavior_tree_files_" + manager);
    // No services run here: tree creation only has to finish, not reach them.
    husarion_ugv_manager::behavior_tree_utils::RegisterBehaviorTree(
      factory_, node_, btproj_path_.string(), ConfigList(params, "plugin_libs"),
      ConfigList(params, "ros_plugin_libs"), 0.01, 0.01);
  }

  std::vector<std::filesystem::path> ProjectFiles() const
  {
    std::vector<std::filesystem::path> files = {btproj_path_};
    const std::string btproj = ReadFile(btproj_path_);
    const std::regex include_regex("<include\\s+path=\"([^\"]+)\"");
    for (std::sregex_iterator it(btproj.begin(), btproj.end(), include_regex), end; it != end;
         ++it) {
      files.push_back(btproj_path_.parent_path() / (*it)[1].str());
    }
    return files;
  }

  bool IsCustomNode(const std::string & id) const
  {
    return factory_.manifests().count(id) > 0 && factory_.builtinNodes().count(id) == 0;
  }

  std::filesystem::path share_dir_;
  std::filesystem::path btproj_path_;
  rclcpp::Node::SharedPtr node_;
  BT::BehaviorTreeFactory factory_;
};

TEST_P(TestBehaviorTreeFiles, ModelsMatchRegisteredNodes)
{
  for (const auto & file : ProjectFiles()) {
    SCOPED_TRACE(file.string());
    ASSERT_TRUE(std::filesystem::exists(file));
    for (const auto & [id, model] : ParseTreeNodesModel(ReadFile(file))) {
      SCOPED_TRACE(id);
      ASSERT_TRUE(IsCustomNode(id)) << "Model of a node that is not loaded from plugin_libs or "
                                       "ros_plugin_libs";
      const auto & manifest = factory_.manifests().at(id);
      EXPECT_EQ(model.kind, BT::toStr(manifest.type));
      PortDefaults registered_ports;
      for (const auto & [port_name, info] : manifest.ports) {
        const bool has_default = !info.defaultValue().empty() &&
                                 !IsRosNamePortUnset(port_name, info.defaultValueString());
        registered_ports[port_name] =
          has_default ? std::optional<std::string>(info.defaultValueString()) : std::nullopt;
      }
      EXPECT_EQ(model.ports, registered_ports);
    }
  }
}

TEST_P(TestBehaviorTreeFiles, CustomNodesUsedInTreesHaveModels)
{
  const auto project_models = ParseTreeNodesModel(ReadFile(btproj_path_));
  for (const auto & file : ProjectFiles()) {
    SCOPED_TRACE(file.string());
    const std::string xml = ReadFile(file);
    const auto file_models = ParseTreeNodesModel(xml);
    for (const auto & tag : TagsUsedInTrees(xml)) {
      if (!IsCustomNode(tag)) {
        continue;
      }
      EXPECT_EQ(project_models.count(tag), 1u) << tag << " is missing in the .btproj models";
      EXPECT_EQ(file_models.count(tag), 1u) << tag << " is missing in the models of this file";
    }
  }
}

TEST_P(TestBehaviorTreeFiles, TreesCanBeCreated)
{
  for (const auto & tree_id : factory_.registeredBehaviorTrees()) {
    SCOPED_TRACE(tree_id);
    auto blackboard = BT::Blackboard::create();
    blackboard->set<rclcpp::Node::SharedPtr>("node", node_);
    EXPECT_NO_THROW(factory_.createTree(tree_id, blackboard));
  }
}

INSTANTIATE_TEST_SUITE_P(
  Managers, TestBehaviorTreeFiles,
  testing::Values(
    ManagerProject{"lights_manager", "LightsBT.btproj"},
    ManagerProject{"safety_manager", "SafetyBT.btproj"}));

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
