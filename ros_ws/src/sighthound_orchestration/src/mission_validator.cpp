/**
 * @file mission_validator.cpp
 * @brief Mission text helpers, and the validator that hands a mission to the checker.
 */

#include "sighthound_orchestration/mission_validator.hpp"

#include <tinyxml2.h>

#include <behaviortree_cpp/contrib/json.hpp>
#include <cctype>
#include <cstddef>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mission_checker.hpp"
#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/macro_library.hpp"
#include "sighthound_orchestration/text_values.hpp"

namespace sighthound_orchestration
{

bool isControlNode(std::string_view tag)
{
    return tag == "Sequence" || tag == "Fallback" || tag == "RetryUntilSuccessful"
           || tag == "Timeout" || tag == "ForceSuccess";
}

std::string stepIdOf(std::string_view name)
{
    if (name.size() < 3 || name.front() != 's')
    {
        return {};
    }
    std::size_t digits = 1;
    while (digits < name.size() && std::isdigit(static_cast<unsigned char>(name[digits])) != 0)
    {
        ++digits;
    }
    if (digits == 1 || digits >= name.size() || name[digits] != '_')
    {
        return {};
    }
    return std::string(name.substr(0, digits));
}

std::string withDecimalNumbers(const std::string & xml, const Catalog & catalog)
{
    tinyxml2::XMLDocument doc;
    if (doc.Parse(xml.c_str()) != tinyxml2::XML_SUCCESS || doc.RootElement() == nullptr)
    {
        return xml;
    }
    bool changed = false;
    std::vector<tinyxml2::XMLElement *> pending{doc.RootElement()};
    while (!pending.empty())
    {
        tinyxml2::XMLElement * element = pending.back();
        pending.pop_back();
        for (tinyxml2::XMLElement * child = element->FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement())
        {
            pending.push_back(child);
        }
        const char * id = element->Attribute("ID");
        if (id == nullptr || std::string_view(element->Name()) != "SubTree")
        {
            continue;
        }
        const Skill * skill = catalog.findByMacro(id);
        if (skill == nullptr)
        {
            continue;
        }
        for (const SkillArg & arg : skill->args)
        {
            const char * value = element->Attribute(arg.name.c_str());
            const auto number =
                value != nullptr && arg.format == "number" ? realNumber(value) : std::nullopt;
            if (!number)
            {
                continue;
            }
            std::string decimal = std::format("{}", *number);
            if (decimal.find_first_of(".eE") == std::string::npos)
            {
                decimal += ".0";
            }
            element->SetAttribute(arg.name.c_str(), decimal.c_str());
            changed = true;
        }
    }
    if (!changed)
    {
        return xml;
    }
    tinyxml2::XMLPrinter printer;
    doc.Print(&printer);
    return printer.CStr();
}

std::string diagnosticsJson(const std::vector<Diagnostic> & diagnostics)
{
    nlohmann::ordered_json array = nlohmann::ordered_json::array();
    for (const Diagnostic & d : diagnostics)
    {
        nlohmann::ordered_json entry;
        entry["code"] = d.code;
        entry["line"] = d.line;
        entry["node"] = d.node;
        entry["message"] = d.message;
        array.push_back(std::move(entry));
    }
    // A tag or a mission id is the client's, and nlohmann throws on a byte that is not UTF-8.
    return array.dump(-1, ' ', false, nlohmann::ordered_json::error_handler_t::replace);
}

MissionValidator::MissionValidator(Catalog catalog, MacroLibrary library, Limits limits)
    : catalog_(std::move(catalog)), library_(std::move(library)), limits_(limits)
{
    // validate() lets a mission name any catalog skill and the executor then looks its macro up,
    // so the two have to agree here, not only in a test.
    for (const Skill & skill : catalog_.skills())
    {
        if (library_.find(skill.macro) == nullptr)
        {
            throw std::invalid_argument(std::format(
                "the catalog offers {} but the macro library has no macro {}",
                skill.name,
                skill.macro));
        }
    }
    for (const Macro & macro : library_.macros())
    {
        if (catalog_.findByMacro(macro.id) == nullptr)
        {
            throw std::invalid_argument(
                std::format("the macro library has {} but no catalog skill runs it", macro.id));
        }
    }
    for (const Macro & macro : library_.macros())
    {
        for (const std::string & tag : macro.tags)
        {
            if (!isControlNode(tag))
            {
                internal_tags_.insert(tag);
            }
        }
    }
}

Validation MissionValidator::validate(
    std::string_view xml, std::optional<std::string_view> expected_sha256) const
{
    return checkMission(catalog_, library_, limits_, internal_tags_, xml, expected_sha256);
}

}  // namespace sighthound_orchestration
