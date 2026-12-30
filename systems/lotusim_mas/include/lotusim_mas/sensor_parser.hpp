/*
 * Copyright (c) 2025 Naval Group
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

/**
 * Applies the sensors of a spawn command to the SDF of a vessel, in memory.
 * The model files are never written, so 2 vessels of the same model can have different sensors
 * The UI applies radar+ lidar at same time
 *
 *   sensors:
 *     - name: radar2
 *       type: radar
 *       update_rate: 1
 *       pose: [0, 0, 1, 0, 0, 0]
 *       lidar_sensor: radar2_lidar
 *       params: { psf_ellipse_width: 15000, psf_ellipse_height: 5000 }
 *     - name: radar2_lidar
 *       type: gpu_lidar
 *       update_rate: 10
 *       params: { range_min: 5, range_max: 100 }
 *     - name: imu2
 *       type: imu
 *       update_rate: 100
 *       noise: { angular_velocity: { mean: 0, stddev: 0.0001 } }
 *       power: { nominal_w: 4.0, priority: 3 }
 *     - name: ais_sensor          # a sensor of the model, removed from this vessel
 *       enabled: false
 *
 *  Block written
 *   <sensors>
 *     <sensor name="radar2" type="radar">
 *       <update_rate>1</update_rate>  <pose>0 0 1 0 0 0</pose>
 *       <lidar_sensor>radar2_lidar</lidar_sensor>
 *       <param key="psf_ellipse_width">15000</param> ...
 *     </sensor>
 *     <sensor name="radar2_lidar" type="gpu_lidar">
 *       <update_rate>10</update_rate>
 *       <param key="range_min">5</param> <param key="range_max">100</param> ...
 *     </sensor>
 *     <sensor name="imu2" type="imu"> ... <noise group="angular_velocity" mean="0" stddev="0.0001"/> </sensor>
 *     <sensor name="ais_sensor"><enabled>false</enabled></sensor>
 *   </sensors>
 */
namespace lotusim::scenario::sensor_parser {

inline std::string escape(const std::string& text)
{
    std::string out;
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out += c;
        }
    }
    return out;
}

// scalar as text or ""
inline std::string text(const YAML::Node& node)
{
    if (!node || !node.IsScalar())
        return "";
    try {
        return node.as<std::string>();
    } catch (const YAML::Exception&) {
        return "";
    }
}

inline bool isTagName(const std::string& s)
{
    if (s.empty() || !(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_'))
        return false;
    for (const char c : s)
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_'))
            return false;
    return true;
}

// appends <sensors>...</sensors> to xml (nothing if there are no sensors)
inline void appendSensors(std::string& xml, const YAML::Node& node)
{
    if (!node || !node.IsSequence() || node.size() == 0)
        return;

    std::string block;
    for (const auto& s : node) {
        if (!s.IsMap()) {
            fprintf(stderr, "[ScenarioParser] sensor skipped: not a map\n");
            continue;
        }
        const std::string name = text(s["name"]);
        if (name.empty()) {
            fprintf(stderr, "[ScenarioParser] sensor skipped: no name\n");
            continue;
        }

        block += "<sensor name=\"" + escape(name) + "\"";
        if (s["type"])
            block += " type=\"" + escape(text(s["type"])) + "\"";
        block += ">";

        // every other scalar key: enabled, always_on, update_rate, lidar_sensor, ...
        for (const auto& kv : s) {
            const std::string key = text(kv.first);
            if (key == "name" || key == "type" || !kv.second.IsScalar())
                continue;
            if (!isTagName(key)) {
                fprintf(
                    stderr,
                    "[ScenarioParser] sensor '%s': key '%s' ignored\n",
                    name.c_str(),
                    key.c_str());
                continue;
            }
            block += "<" + key + ">" + escape(text(kv.second)) + "</" + key + ">";
        }

        if (s["pose"] && s["pose"].IsSequence()) {
            std::string pose;
            for (std::size_t i = 0; i < s["pose"].size(); ++i)
                pose += (i ? " " : "") + text(s["pose"][i]);
            block += "<pose>" + escape(pose) + "</pose>";
        }

        if (s["power"] && s["power"].IsMap()) {
            std::string power;
            for (const auto& kv : s["power"]) {
                const std::string key = text(kv.first);
                if (isTagName(key) && kv.second.IsScalar())
                    power += "<" + key + ">" + escape(text(kv.second)) + "</" + key + ">";
            }
            block += "<power>" + power + "</power>";
        }

        if (s["params"] && s["params"].IsMap())
            for (const auto& p : s["params"])
                block += "<param key=\"" + escape(text(p.first)) + "\">" +
                         escape(text(p.second)) + "</param>";

        if (s["noise"] && s["noise"].IsMap())
            for (const auto& g : s["noise"])
                block += "<noise group=\"" + escape(text(g.first)) +
                         "\" mean=\"" + escape(text(g.second["mean"])) +
                         "\" stddev=\"" + escape(text(g.second["stddev"])) +
                         "\"/>";

        block += "</sensor>";
    }
    if (!block.empty())
        xml += "    <sensors>" + block + "</sensors>\n";
}
}  // namespace lotusim::scenario::sensor_parser