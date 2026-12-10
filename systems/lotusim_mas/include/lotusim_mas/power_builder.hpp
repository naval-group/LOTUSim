/*
 * Copyright (c) 2026 Naval Group
 *
 * This program and the accompanying materials are made available under the
 * terms of the Eclipse Public License 2.0 which is available at
 * https://www.eclipse.org/legal/epl-2.0.
 *
 * SPDX-License-Identifier: EPL-2.0
 */
#pragma once

#include <tinyxml2.h>

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace lotusim::mas {

/**
 * applies the power providers to the SDF of a vessel, in scenario file.
 *
 *  - a provider that is in the model: <enabled>false</enabled> removes it;
 *    anything else is refused (turn it off and add a new one)
 *  - any other provider is new: type simple_battery, simple_generator or rpm_generator
 *    Missing params get the defaults with a warning and invalid values skip the provider.
 */
class PowerBuilder {
public:
    struct Result {
        int added = 0;
        int removed = 0;
        std::vector<std::string> warnings;
    };

    struct ParamDef {
        const char* key;
        const char* default_value;
        bool text;
    };

    static const std::vector<ParamDef>& paramsOf(const std::string& type)
    {
        static const std::vector<ParamDef> battery = {
            {"capacity_ah", "100", false},
            {"initial_soc", "0.95", false},
            {"voltage_min", "6", false},
            {"voltage_nominal", "12", false}};
        static const std::vector<ParamDef> generator = {
            {"fuel_type", "diesel", true},
            {"fuel_capacity", "100", false},
            {"fuel_level_start", "100", false},
            {"rated_output_w", "1000", false},
            {"efficiency", "0.5", false},
            {"voltage_nominal", "48", false}};
        static const std::vector<ParamDef> rpm_generator = {
            {"fuel_type", "diesel", true},
            {"fuel_capacity", "100", false},
            {"fuel_level_start", "100", false},
            {"rated_output_w", "1000", false},
            {"rated_rpm", "2000", false},
            {"efficiency", "0.5", false},
            {"voltage_nominal", "48", false}};
        static const std::vector<ParamDef> none;
        if (type == "simple_battery")
            return battery;
        if (type == "simple_generator")
            return generator;
        if (type == "rpm_generator")
            return rpm_generator;
        return none;
    }

    static Result apply(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* model,
        const tinyxml2::XMLElement* providers)
    {
        Result result;
        std::set<std::string> seen;

        for (const tinyxml2::XMLElement* cmd = providers->FirstChildElement("provider");
             cmd;
             cmd = cmd->NextSiblingElement("provider")) {
            const std::string name = attr(cmd, "name");
            const std::string type = attr(cmd, "type");

            if (name.empty()) {
                result.warnings.push_back("power provider skipped: no name");
                continue;
            }
            if (!seen.insert(name).second) {
                result.warnings.push_back(
                    "power provider skipped: duplicate name '" + name + "'");
                continue;
            }
            for (const auto* c = cmd->FirstChildElement(); c; c = c->NextSiblingElement())
                if (std::string(c->Name()) != "enabled" && std::string(c->Name()) != "param")
                    result.warnings.push_back(
                        "power provider '" + name + "': unknown key '" + c->Name() +
                        "' ignored");

            bool enabled = true;
            if (const auto* e = cmd->FirstChildElement("enabled")) {
                const std::string t = e->GetText() ? e->GetText() : "";
                if (t == "false" || t == "0")
                    enabled = false;
                else if (t != "true" && t != "1") {
                    result.warnings.push_back(
                        "power provider '" + name +
                        "' skipped: enabled must be true or false");
                    continue;
                }
            }

            if (tinyxml2::XMLElement* existing = findProvider(model, name)) {
                if (!enabled) {
                    model->DeleteChild(existing);
                    ++result.removed;
                } else {
                    result.warnings.push_back(
                        "power provider '" + name +
                        "' skipped: it is already in the model (use enabled: false "
                        "to remove it, then add a new one)");
                }
                continue;
            }
            if (!enabled) {
                result.warnings.push_back(
                    "power provider '" + name +
                    "' cannot be turned off: it is not in the model");
                continue;
            }

            std::string error;
            if (addProvider(doc, model, cmd, name, type, result, error))
                ++result.added;
            else
                result.warnings.push_back(
                    "power provider '" + name + "' skipped: " + error);
        }
        return result;
    }

private:
    static std::string attr(const tinyxml2::XMLElement* e, const char* n)
    {
        const char* v = e->Attribute(n);
        return v ? v : "";
    }

    static tinyxml2::XMLElement* findProvider(
        tinyxml2::XMLElement* model,
        const std::string& name)
    {
        for (auto* p = model->FirstChildElement("lotusim_power"); p;
             p = p->NextSiblingElement("lotusim_power")) {
            const auto* n = p->FirstChildElement("name");
            if (n && n->GetText() && name == n->GetText())
                return p;
        }
        return nullptr;
    }

    static bool parseNumber(const std::string& s, double& out)
    {
        if (s.empty())
            return false;
        char* end = nullptr;
        out = std::strtod(s.c_str(), &end);
        return end && *end == '\0' && std::isfinite(out);
    }

    static std::string formatNumber(double v)
    {
        std::ostringstream o;
        o << std::setprecision(10) << v;
        return o.str();
    }

    static bool addProvider(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* model,
        const tinyxml2::XMLElement* cmd,
        const std::string& name,
        const std::string& type,
        Result& result,
        std::string& error)
    {
        const auto& defs = paramsOf(type);
        if (defs.empty()) {
            error = "type must be simple_battery, simple_generator or rpm_generator";
            return false;
        }

        std::map<std::string, std::string> given;
        for (const auto* p = cmd->FirstChildElement("param"); p;
             p = p->NextSiblingElement("param")) {
            const char* k = p->Attribute("key");
            if (k)
                given[k] = p->GetText() ? p->GetText() : "";
        }
        std::set<std::string> known;
        for (const auto& d : defs)
            known.insert(d.key);
        for (const auto& [k, v] : given)
            if (!known.count(k))
                result.warnings.push_back(
                    "power provider '" + name + "': unknown param '" + k + "' ignored");

        std::vector<std::pair<std::string, std::string>> values;
        for (const auto& d : defs) {
            std::string value;
            auto it = given.find(d.key);
            if (it == given.end() || it->second.empty()) {
                value = d.default_value;
                result.warnings.push_back(
                    "power provider '" + name + "': " + d.key + " is missing, using " +
                    value);
            } else if (d.text) {
                value = it->second;
            } else {
                double v;
                if (!parseNumber(it->second, v) || v < 0) {
                    error = std::string(d.key) + " must be a number >= 0";
                    return false;
                }
                value = formatNumber(v);
            }
            values.emplace_back(d.key, value);
        }
        for (const auto& [k, v] : values) {
            if (k == "initial_soc") {
                const double s = std::atof(v.c_str());
                if (s > 1.0) {
                    error = "initial_soc must be between 0 and 1";
                    return false;
                }
            }
        }

        auto* power = doc.NewElement("lotusim_power");
        auto add = [&](const std::string& tag, const std::string& value) {
            auto* e = doc.NewElement(tag.c_str());
            e->SetText(value.c_str());
            power->InsertEndChild(e);
        };
        add("name", name);
        add("type", type);
        for (const auto& [k, v] : values)
            add(k, v);
        model->InsertEndChild(power);
        return true;
    }
};
}  // namespace lotusim::mas