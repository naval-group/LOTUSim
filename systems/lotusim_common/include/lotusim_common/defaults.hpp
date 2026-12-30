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
#include <cstdlib>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace lotusim::common {

/**
 * sensors and power providers types that can be created, and the default value of each parameter.
 * SensorBuilder and PowerBuilder read it, so a default is written in one place only
 * loaded once at startup (EntitySpawner). Used for scenario creation as well.
 */
struct Defaults {
    struct Param {
        std::string key;
        std::string value;  // default
        bool text = false;  // a string (e.g. fuel type), else a number or true/false
        std::optional<double> min;
        std::optional<double> max;
    };
    struct Noise {
        std::string group;
        std::string path;
        bool per_axis = false;
    };
    struct SensorType {
        double update_rate = 10;
        std::vector<Param> params;
        std::vector<Noise> noise;
    };

    std::map<std::string, SensorType> sensors;
    std::optional<std::string> companion_of;  // sensor type that has the companion (radar)
    std::string companion_type;               // gpu_lidar
    SensorType companion;
    std::map<std::string, std::vector<Param>> power_providers;
    double sensor_nominal_w = 0;
    int sensor_priority = 0;

    bool empty() const { return sensors.empty() && power_providers.empty(); }

    const SensorType* sensor(const std::string& type) const
    {
        auto it = sensors.find(type);
        return it == sensors.end() ? nullptr : &it->second;
    }

    // sensor type the lidar is created with, or null
    const SensorType* companionSensor(const std::string& type) const
    {
        return (!companion_type.empty() && type == companion_type) ? &companion
                                                                   : nullptr;
    }

    const std::vector<Param>* provider(const std::string& type) const
    {
        auto it = power_providers.find(type);
        return it == power_providers.end() ? nullptr : &it->second;
    }

    static std::optional<Defaults> loadFromEnv(std::string& error)
    {
        const char* path = std::getenv("LOTUSIM_DEFAULTS_PATH");
        if (!path || !*path) {
            error = "LOTUSIM_DEFAULTS_PATH is not set";
            return std::nullopt;
        }
        return load(path, error);
    }

    static std::optional<Defaults> load(const std::string& path, std::string& error)
    {
        try {
            return fromYaml(YAML::LoadFile(path), error);
        } catch (const YAML::Exception& e) {
            error = path + ": " + e.what();
            return std::nullopt;
        }
    }

    static std::optional<Defaults> fromYaml(const YAML::Node& root, std::string& error)
    {
        try {
            Defaults d;
            const auto sp = root["sensor_power"];
            if (!sp || !sp["nominal_w"] || !sp["priority"]) {
                error = "sensor_power needs nominal_w and priority";
                return std::nullopt;
            }
            d.sensor_nominal_w = sp["nominal_w"].as<double>();
            d.sensor_priority = sp["priority"].as<int>();

            if (root["sensors"])
                for (const auto& kv : root["sensors"]) {
                    SensorType s = readSensor(kv.second);
                    d.sensors[kv.first.as<std::string>()] = s;
                    if (kv.second["companion"]) {
                        const auto& c = kv.second["companion"];
                        d.companion_of = kv.first.as<std::string>();
                        d.companion_type = c["type"].as<std::string>();
                        d.companion = readSensor(c);
                    }
                }
            if (root["power_providers"])
                for (const auto& kv : root["power_providers"])
                    d.power_providers[kv.first.as<std::string>()] = readParams(kv.second["params"]);
            return d;
        } catch (const YAML::Exception& e) {
            error = e.what();
            return std::nullopt;
        }
    }

private:
    static std::vector<Param> readParams(const YAML::Node& list)
    {
        std::vector<Param> out;
        if (!list)
            return out;
        for (const auto& p : list) {
            Param q;
            q.key = p["key"].as<std::string>();
            q.value = p["default"].as<std::string>();
            char* end = nullptr;
            std::strtod(q.value.c_str(), &end);
            q.text = !(end && *end == '\0' && !q.value.empty()) && q.value != "true" && q.value != "false";
            if (p["min"])
                q.min = p["min"].as<double>();
            if (p["max"])
                q.max = p["max"].as<double>();
            out.push_back(q);
        }
        return out;
    }

    static SensorType readSensor(const YAML::Node& n)
    {
        SensorType s;
        s.update_rate = n["update_rate"].as<double>();
        s.params = readParams(n["params"]);
        if (n["noise"])
            for (const auto& g : n["noise"]) {
                Noise x;
                x.group = g["key"].as<std::string>();
                x.path = g["sdf_path"].as<std::string>();
                x.per_axis = g["per_axis"] && g["per_axis"].as<bool>();
                s.noise.push_back(x);
            }
        return s;
    }
};
}  // namespace lotusim::common