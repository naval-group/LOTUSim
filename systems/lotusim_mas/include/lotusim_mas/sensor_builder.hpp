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

#include <tinyxml2.h>

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "lotusim_common/defaults.hpp"  

namespace lotusim::mas {
using Defaults = lotusim::common::Defaults;
/**
 * applies the sensors to the SDF of a vessel, in memory.
 * The model files are never written, so 2 vessels of the same model can have different sensors
 * The UI applies radar+ lidar at same time
 *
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
 *
 *  - a sensor that already exists in the model: <enabled>false</enabled> removes it
 *  - other added sensors are new. They are added to the "base_link" (or the first link)
 *  - a radar reads the lidar named in <lidar_sensor> (default "<radar>_lidar").
 *    Once all sensors are in, the radar gets that lidar's topic, 
 *    and its psf_max_range follows the lidar's range max unless given.
 *
 * Missing update_rate and missing lidar values fall back to the defaults. Invalid values skip the sensor.
 */
class SensorBuilder {
public:
    struct Context {
        std::string world;
        std::string vessel;
        const Defaults* defaults = nullptr;
    };

    struct Result {
        int added = 0;
        int overridden = 0;
        int removed = 0;
        std::vector<std::string> warnings;
    };

    static Result apply(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* model,
        const tinyxml2::XMLElement* sensors,
        const Context& ctx)
    {
        Result result;
        static const Defaults kNoDefaults;
        const Defaults& defaults = ctx.defaults ? *ctx.defaults : kNoDefaults;
        tinyxml2::XMLElement* link = targetLink(model);
        std::set<std::string> seen;
        std::vector<PendingRadar> radars;

        for (const tinyxml2::XMLElement* cmd = sensors->FirstChildElement("sensor");
             cmd; cmd = cmd->NextSiblingElement("sensor")) {
            const std::string name = attr(cmd, "name");
            const std::string type = attr(cmd, "type");

            if (!isValidName(name)) {
                result.warnings.push_back("sensor skipped: invalid name '" + name + "'");
                continue;
            }
            if (!seen.insert(name).second) {
                result.warnings.push_back("sensor skipped: duplicate name '" + name + "'");
                continue;
            }

            for (const auto* c = cmd->FirstChildElement(); c; c = c->NextSiblingElement())
                if (!isKnownKey(c->Name()))
                    result.warnings.push_back("sensor '" + name + "': unknown key '" + c->Name() + "' ignored");

            std::string error;
            bool enabled = true;
            if (auto t = childText(cmd, "enabled")){
                if (!parseBool(*t, enabled)) {
                    result.warnings.push_back(
                        "sensor '" + name + "' skipped: enabled must be true or false");
                    continue;
                }
            }
            if (tinyxml2::XMLElement* existing = findSensor(model, name)) {
                if (!enabled) {
                    existing->Parent()->DeleteChild(existing);
                    ++result.removed;
                } else if (overrideSensor(doc, existing, cmd, error)) {
                    if (cmd->FirstChildElement("power"))
                        result.warnings.push_back(
                            "sensor '" + name + "': power of a model sensor cannot be changed");
                    ++result.overridden;
                } else {
                    result.warnings.push_back(
                        "sensor '" + name + "' skipped: " + error);
                }
                continue;
            }
            if (!enabled) {
                result.warnings.push_back("sensor '" + name + "' cannot be turned off: it is not in the model");
                continue;
            }
            if (!link) {
                result.warnings.push_back("sensor '" + name + "' skipped: the model has no <link>");
                continue;
            }
            if (addSensor(doc, link, cmd, name, type, defaults, result, radars, error))
                ++result.added;
            else
                result.warnings.push_back("sensor '" + name + "' skipped: " + error);
        }
        resolveRadars(doc, model, ctx, radars, result);
        return result;
    }

private:
    struct PendingRadar {
        tinyxml2::XMLElement* sensor;
        std::string name;
        std::string lidar_name;
        bool has_psf_max_range;
    };

    static bool isKnownKey(const std::string& tag)
    {
        static const std::set<std::string> keys = {
            "enabled",
            "always_on",
            "update_rate",
            "pose",
            "lidar_sensor",
            "power",
            "param",
            "noise"};
        return keys.count(tag) > 0;
    }

    static std::string attr(const tinyxml2::XMLElement* e, const char* name)
    {
        const char* v = e ? e->Attribute(name) : nullptr;
        return v ? v : "";
    }

    static std::string formatNumber(double v)
    {
        std::ostringstream o;
        o << std::setprecision(12) << v;
        return o.str();
    }

    static bool parseNumber(const std::string& text, double& out)
    {
        if (text.empty())
            return false;
        char* end = nullptr;
        const double v = std::strtod(text.c_str(), &end);
        while (end && *end && std::isspace(static_cast<unsigned char>(*end)))
            ++end;
        if (!end || *end != '\0' || !std::isfinite(v))
            return false;
        out = v;
        return true;
    }

    static bool parseBool(const std::string& text, bool& out)
    {
        if (text == "true" || text == "1") {
            out = true;
            return true;
        }
        if (text == "false" || text == "0") {
            out = false;
            return true;
        }
        return false;
    }

    static bool isValidIdentifier(const std::string& s, bool allow_dash)
    {
        if (s.empty())
            return false;
        if (!(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_'))
            return false;
        for (const char c : s)
            if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || (allow_dash && c == '-')))
                return false;
        return true;
    }
    static bool isValidName(const std::string& s)
    {
        return isValidIdentifier(s, true);
    }

    static std::optional<std::string> childText(
        const tinyxml2::XMLElement* e,
        const char* tag)
    {
        const tinyxml2::XMLElement* c = e->FirstChildElement(tag);
        if (!c)
            return std::nullopt;
        const char* t = c->GetText();
        std::string s = t ? t : "";
        const auto b = s.find_first_not_of(" \t\r\n");
        const auto f = s.find_last_not_of(" \t\r\n");
        return b == std::string::npos ? std::string{} : s.substr(b, f - b + 1);
    }

    // x y z roll pitch yaw -> normalised text, or empty on error
    static std::string normalisePose(const std::string& text)
    {
        std::istringstream in(text);
        std::string tok, out;
        int count = 0;
        while (in >> tok) {
            double v;
            if (!parseNumber(tok, v))
                return {};
            out += (count ? " " : "") + formatNumber(v);
            ++count;
        }
        return count == 6 ? out : std::string{};
    }

    static tinyxml2::XMLElement* child(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* parent,
        const std::string& tag)
    {
        tinyxml2::XMLElement* e = doc.NewElement(tag.c_str());
        parent->InsertEndChild(e);
        return e;
    }

    static tinyxml2::XMLElement* text(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* parent,
        const std::string& tag,
        const std::string& value)
    {
        tinyxml2::XMLElement* e = child(doc, parent, tag);
        e->SetText(value.c_str());
        return e;
    }

    static tinyxml2::XMLElement* targetLink(tinyxml2::XMLElement* model)
    {
        tinyxml2::XMLElement* first = nullptr;
        for (auto* l = model->FirstChildElement("link"); l;
             l = l->NextSiblingElement("link")) {
            if (!first)
                first = l;
            if (attr(l, "name") == "base_link")
                return l;
        }
        return first;
    }

    static tinyxml2::XMLElement* findSensor(
        tinyxml2::XMLElement* model,
        const std::string& name)
    {
        for (auto* l = model->FirstChildElement("link"); l;
             l = l->NextSiblingElement("link"))
            for (auto* s = l->FirstChildElement("sensor"); s;
                 s = s->NextSiblingElement("sensor"))
                if (attr(s, "name") == name)
                    return s;
        return nullptr;
    }

    // <param key="k">v</param> children -> {k: v}. Values are numbers or true/false
    static bool readParams(
        const tinyxml2::XMLElement* parent,
        std::map<std::string, std::string>& out,
        std::string& error)
    {
        for (const auto* e = parent->FirstChildElement("param"); e; e = e->NextSiblingElement("param")) {
            const std::string key = attr(e, "key");
            if (!isValidIdentifier(key, false)) {
                error = "invalid parameter name '" + key + "'";
                return false;
            }
            const char* raw = e->GetText();
            std::string value = raw ? raw : "";
            double num;
            if (parseNumber(value, num))
                out[key] = formatNumber(num);
            else if (value == "true" || value == "false")
                out[key] = value;
            else {
                error = "parameter '" + key + "' must be a number or true/false";
                return false;
            }
        }
        return true;
    }

    // update_rate: missing -> the default of the type; present -> must be > 0
    static bool readRate(
        const tinyxml2::XMLElement* cmd,
        const std::string& name,
        double fallback,
        double& rate,
        Result& result,
        std::string& error)
    {
        auto t = childText(cmd, "update_rate");
        if (!t) {
            rate = fallback;
            result.warnings.push_back( "sensor '" + name + "': update_rate is missing, using " + formatNumber(fallback) + " Hz");
            return true;
        }
        if (!parseNumber(*t, rate) || rate <= 0) {
            error = "update_rate must be a positive number";
            return false;
        }
        return true;
    }

    // existing sensor: replace always_on / update_rate / pose
    static bool overrideSensor(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* existing,
        const tinyxml2::XMLElement* cmd,
        std::string& error)
    {
        std::map<std::string, std::string> values;
        if (auto t = childText(cmd, "always_on")) {
            bool b;
            if (!parseBool(*t, b)) {
                error = "always_on must be true or false";
                return false;
            }
            values["always_on"] = b ? "true" : "false";
        }
        if (auto t = childText(cmd, "update_rate")) {
            double v;
            if (!parseNumber(*t, v) || v <= 0) {
                error = "update_rate must be a positive number";
                return false;
            }
            values["update_rate"] = formatNumber(v);
        }
        if (auto t = childText(cmd, "pose")) {
            const std::string pose = normalisePose(*t);
            if (pose.empty()) {
                error = "pose needs 6 numbers";
                return false;
            }
            values["pose"] = pose;
        }
        if (values.empty()) {
            error = "it is already in the model and the entry changes nothing (use enabled: false to remove it)";
            return false;
        }
        for (const auto& [tag, value] : values) {
            while (auto* old = existing->FirstChildElement(tag.c_str()))
                existing->DeleteChild(old);
            text(doc, existing, tag, value);
        }
        return true;
    }

    // new sensor
    static tinyxml2::XMLElement* ensurePath(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* base,
        const std::string& path)
    {
        tinyxml2::XMLElement* cur = base;
        std::istringstream in(path);
        std::string seg;
        while (std::getline(in, seg, '/')) {
            tinyxml2::XMLElement* c = cur->FirstChildElement(seg.c_str());
            cur = c ? c : child(doc, cur, seg);
        }
        return cur;
    }

    static void addGaussian(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* parent,
        double mean,
        double stddev)
    {
        auto* n = child(doc, parent, "noise");
        n->SetAttribute("type", "gaussian");
        text(doc, n, "mean", formatNumber(mean));
        text(doc, n, "stddev", formatNumber(stddev));
    }

    static bool addSensor(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* link,
        const tinyxml2::XMLElement* cmd,
        const std::string& name,
        const std::string& type,
        const Defaults& defaults,
        Result& result,
        std::vector<PendingRadar>& radars,
        std::string& error)
    {
        if (defaults.empty()) {
            error = "lotusim_defaults.yaml is not loaded (check LOTUSIM_DEFAULTS_PATH)";
            return false;
        }
        const Defaults::SensorType* def = defaults.sensor(type);
        if (!def)
            def = defaults.companionSensor(type);
        const bool is_lidar = defaults.companionSensor(type) != nullptr;
        if (!def) {
            error = "it is not in the model and '" + type + "' is not a type listed in lotusim_defaults.yaml";
            return false;
        }

        double rate;
        if (!readRate(cmd, name, def->update_rate, rate, result, error))
            return false;
        std::string pose = "0 0 0 0 0 0";
        if (auto t = childText(cmd, "pose")) {
            pose = normalisePose(*t);
            if (pose.empty()) {
                error = "pose needs 6 numbers";
                return false;
            }
        }
        bool always_on = true;
        if (auto t = childText(cmd, "always_on"))
            if (!parseBool(*t, always_on)) {
                error = "always_on must be true or false";
                return false;
            }
        std::map<std::string, std::string> params;
        if (!readParams(cmd, params, error))
            return false;

        tinyxml2::XMLElement* sensor = doc.NewElement("sensor");
        sensor->SetAttribute("name", name.c_str());
        bool ok = is_lidar
                      ? buildLidar(doc, sensor, name, *def, params, result, error)
                      : buildCustom(doc, sensor, cmd, type, *def, params, error);
        if (!ok)
            return false;

        sensor->InsertFirstChild(text(doc, sensor, "pose", pose));
        sensor->InsertFirstChild(text(doc, sensor, "update_rate", formatNumber(rate)));
        sensor->InsertFirstChild(text(doc, sensor, "always_on", always_on ? "true" : "false"));

        if (type == "radar") {
            PendingRadar r;
            r.sensor = sensor;
            r.name = name;
            r.has_psf_max_range = params.count("psf_max_range") > 0;
            if (auto t = childText(cmd, "lidar_sensor"); t && !t->empty()) {
                r.lidar_name = *t;
            } else {
                r.lidar_name = name + "_lidar";
                result.warnings.push_back(
                    "sensor '" + name + "': lidar_sensor is missing, using '" +
                    r.lidar_name + "'");
            }
            radars.push_back(r);
        }
        if (const auto* pw = cmd->FirstChildElement("power")) {
            if (!addPower(doc, sensor, pw, name, defaults, result, error))
                return false;
        }
        link->InsertEndChild(sensor);
        return true;
    }

    // <power><nominal_w/><priority/></power> -> the <lotusim_power> consumer of the sensor
    // Missing values use defaults
    static bool addPower(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* sensor,
        const tinyxml2::XMLElement* power,
        const std::string& name,
        const Defaults& defaults,
        Result& result,
        std::string& error)
    {
        double nominal_w = defaults.sensor_nominal_w;
        long priority = defaults.sensor_priority;
        if (auto t = childText(power, "nominal_w")) {
            if (!parseNumber(*t, nominal_w) || nominal_w < 0) {
                error = "power: nominal_w must be a number >= 0";
                return false;
            }
        } else {
            result.warnings.push_back("sensor '" + name + "': power nominal_w is missing, using " + formatNumber(nominal_w));
        }
        if (auto t = childText(power, "priority")) {
            double p;
            if (!parseNumber(*t, p) || p != std::floor(p) || p < 1 || p > 4) {
                error = "power: priority must be 1, 2, 3 or 4";
                return false;
            }
            priority = static_cast<long>(p);
        } else {
            result.warnings.push_back("sensor '" + name + "': power priority is missing, using " + std::to_string(priority));
        }
        auto* lp = child(doc, sensor, "lotusim_power");
        text(doc, lp, "type", "sensor");
        text(doc, lp, "nominal_w", formatNumber(nominal_w));
        text(doc, lp, "priority", std::to_string(priority));
        return true;
    }

    // A sensor of the LOTUSim plugin: type="custom" gz:type="<type>".
    static bool buildCustom(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* sensor,
        const tinyxml2::XMLElement* cmd,
        const std::string& type,
        const Defaults::SensorType& def,
        const std::map<std::string, std::string>& params,
        std::string& error)
    {
        sensor->SetAttribute("type", "custom");
        sensor->SetAttribute("gz:type", type.c_str());
        for (const auto& [key, value] : params)
            text(doc, sensor, key, value);

        const auto& specs = def.noise;
        for (const auto* e = cmd->FirstChildElement("noise"); e;
             e = e->NextSiblingElement("noise")) {
            const std::string group = attr(e, "group");
            double mean, stddev;
            if (!parseNumber(attr(e, "mean"), mean) ||
                !parseNumber(attr(e, "stddev"), stddev) || stddev < 0) {
                error = "noise '" + group + "' needs a mean and a stddev >= 0";
                return false;
            }
            const Defaults::Noise* spec = nullptr;
            for (const auto& s : specs)
                if (group == s.group)
                    spec = &s;
            if (!spec) {
                error = "'" + type + "' has no noise group '" + group + "'";
                return false;
            }
            auto* where = ensurePath(doc, sensor, spec->path);
            if (spec->per_axis) {
                for (const char* axis : {"x", "y", "z"}) {
                    auto* a = where->FirstChildElement(axis);
                    addGaussian(
                        doc, a ? a : child(doc, where, axis), mean, stddev);
                }
            } else {
                addGaussian(doc, where, mean, stddev);
            }
        }
        return true;
    }

    // A gazebo gpu_lidar. Missing values use the companion defaults of lotusim_defaults.yaml, with a warning
    static bool buildLidar(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* sensor,
        const std::string& name,
        const Defaults::SensorType& def,
        const std::map<std::string, std::string>& given,
        Result& result,
        std::string& error)
    {
        std::map<std::string, std::string> v;
        std::string missing;
        for (const auto& p : def.params) {
            auto it = given.find(p.key);
            if (it == given.end()) {
                v[p.key] = p.value;
                missing += (missing.empty() ? "" : ", ") + p.key;
            } else {
                v[p.key] = it->second;
            }
        }
        for (const char* k :
             {"range_min", "range_max", "range_resolution", "horizontal_samples",
              "horizontal_resolution", "horizontal_min_angle",
              "horizontal_max_angle", "vertical_samples", "vertical_min_angle",
              "vertical_max_angle", "noise_stddev", "visualize"})
            if (!v.count(k)) {
                error = std::string("lotusim_defaults.yaml has no '") + k +
                        "' for the lidar";
                return false;
            }
        for (const auto& [key, value] : given)
            if (!v.count(key))
                result.warnings.push_back("sensor '" + name + "': unknown lidar value '" + key + "' ignored");
        if (!missing.empty())
            result.warnings.push_back("sensor '" + name + "': lidar values missing (" + missing + "), defaults used");

        std::map<std::string, double> n;
        for (const auto& [key, value] : v) {
            if (key == "visualize") {
                if (value != "true" && value != "false") {
                    error = "visualize must be true or false";
                    return false;
                }
            } else if (!parseNumber(value, n[key])) {
                error = "lidar value '" + key + "' must be a number";
                return false;
            }
        }
        if (n["range_min"] < 0 || n["range_max"] <= n["range_min"] ||
            n["range_resolution"] <= 0 || n["horizontal_samples"] < 1 ||
            n["vertical_samples"] < 1 || n["noise_stddev"] < 0) {
            error = "lidar values out of range (0 <= range_min < range_max, "
                    "resolution > 0, samples >= 1, noise_stddev >= 0)";
            return false;
        }

        auto i = [&](const char* k) {
            return std::to_string(static_cast<long>(std::lround(n[k])));
        };
        auto f = [&](const char* k) { return formatNumber(n[k]); };
        sensor->SetAttribute("type", "gpu_lidar");
        text(doc, sensor, "visualize", v["visualize"]);
        auto* ray = child(doc, sensor, "ray");
        auto* scan = child(doc, ray, "scan");
        auto* h = child(doc, scan, "horizontal");
        text(doc, h, "samples", i("horizontal_samples"));
        text(doc, h, "resolution", f("horizontal_resolution"));
        text(doc, h, "min_angle", f("horizontal_min_angle"));
        text(doc, h, "max_angle", f("horizontal_max_angle"));
        auto* vt = child(doc, scan, "vertical");
        text(doc, vt, "samples", i("vertical_samples"));
        text(doc, vt, "min_angle", f("vertical_min_angle"));
        text(doc, vt, "max_angle", f("vertical_max_angle"));
        auto* range = child(doc, ray, "range");
        text(doc, range, "min", f("range_min"));
        text(doc, range, "max", f("range_max"));
        text(doc, range, "resolution", f("range_resolution"));
        if (n["noise_stddev"] > 0) {
            auto* nz = child(doc, ray, "noise");
            text(doc, nz, "type", "gaussian");
            text(doc, nz, "mean", "0");
            text(doc, nz, "stddev", f("noise_stddev"));
        }
        return true;
    }

    // radars: point each one to its lidar, once all sensors are in
    static void resolveRadars(
        tinyxml2::XMLDocument& doc,
        tinyxml2::XMLElement* model,
        const Context& ctx,
        const std::vector<PendingRadar>& radars,
        Result& result)
    {
        for (const auto& r : radars) {
            auto drop = [&](const std::string& why) {
                r.sensor->Parent()->DeleteChild(r.sensor);
                --result.added;
                result.warnings.push_back(
                    "sensor '" + r.name + "' skipped: " + why);
            };
            if (ctx.world.empty() || ctx.vessel.empty()) {
                drop("the world or vessel name is unknown, the radar cannot find its lidar");
                continue;
            }
            tinyxml2::XMLElement* lidar = findSensor(model, r.lidar_name);
            if (!lidar) {
                drop("its lidar sensor '" + r.lidar_name + "' is not in the model or in the scenario");
                continue;
            }
            const auto* link = lidar->Parent()->ToElement();
            text(doc, r.sensor, "lidar_gz_topic",
                 "world/" + ctx.world + "/model/" + ctx.vessel + "/link/" +
                     attr(link, "name") + "/sensor/" + r.lidar_name +
                     "/scan/points");

            // psf_max_range follows the lidar's range max, unless given.
            if (!r.has_psf_max_range) {
                const auto* range_max =
                    lidar->FirstChildElement("ray")
                        ? lidar->FirstChildElement("ray")
                              ->FirstChildElement("range")
                        : nullptr;
                double v;
                if (range_max && range_max->FirstChildElement("max") &&
                    range_max->FirstChildElement("max")->GetText() &&
                    parseNumber(range_max->FirstChildElement("max")->GetText(), v))
                    text(doc, r.sensor, "psf_max_range", formatNumber(v));
            }
        }
    }
};
}  // namespace lotusim::mas