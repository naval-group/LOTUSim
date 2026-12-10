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

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <string>

#include "lotusim_mas/sensor_parser.hpp"

/**
 * copies the power_providers list of a scenario agent into the <power_providers> block.
 * EntitySpawner validates it and builds the providers with PowerBuilder.
 *
 *   power_providers:
 *     - name: main_battery    # a provider of the model, removed from this vessel
 *       enabled: false
 *     - name: battery_2
 *       type: simple_battery
 *       params: { capacity_ah: 100, initial_soc: 0.95, voltage_min: 6, voltage_nominal: 12 }
 *
 * Block written:
 *   <power_providers>
 *     <provider name="main_battery"><enabled>false</enabled></provider>
 *     <provider name="battery_2" type="simple_battery">
 *       <param key="capacity_ah">100</param> ...</provider>
 *   </power_providers>
 */
namespace lotusim::scenario::power_parser {
using sensor_parser::escape;
using sensor_parser::isTagName;
using sensor_parser::text;

inline void appendPowerProviders(std::string& xml, const YAML::Node& node)
{
    if (!node || !node.IsSequence() || node.size() == 0)
        return;

    std::string block;
    for (const auto& p : node) {
        if (!p.IsMap()) {
            fprintf(stderr, "[ScenarioParser] power provider skipped: not a map\n");
            continue;
        }
        const std::string name = text(p["name"]);
        if (name.empty()) {
            fprintf(stderr, "[ScenarioParser] power provider skipped: no name\n");
            continue;
        }
        block += "<provider name=\"" + escape(name) + "\"";
        if (p["type"])
            block += " type=\"" + escape(text(p["type"])) + "\"";
        block += ">";

        for (const auto& kv : p) {
            const std::string key = text(kv.first);
            if (key == "name" || key == "type" || !kv.second.IsScalar())
                continue;
            if (!isTagName(key)) {
                fprintf(stderr, "[ScenarioParser] power provider '%s': key '%s' ignored\n",
                        name.c_str(), key.c_str());
                continue;
            }
            block += "<" + key + ">" + escape(text(kv.second)) + "</" + key + ">";
        }
        if (p["params"] && p["params"].IsMap())
            for (const auto& q : p["params"])
                block += "<param key=\"" + escape(text(q.first)) + "\">" +
                         escape(text(q.second)) + "</param>";
        block += "</provider>";
    }
    if (!block.empty())
        xml += "    <power_providers>" + block + "</power_providers>\n";
}
}  // namespace lotusim::scenario::power_parser