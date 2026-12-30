/*
 * Copyright (c) 2025 Naval Group
 *
 * This program and the accompanying materials are made available under the
 * terms of the Eclipse Public License 2.0 which is available at
 * https://www.eclipse.org/legal/epl-2.0.
 *
 * SPDX-License-Identifier: EPL-2.0
 */
#include "lotusim_mas/entity_spawner.hpp"

#include <tinyxml2.h>

#include <cstdlib>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Root.hh>

#include "lotusim_common/common.hpp"
#include "lotusim_mas/power_builder.hpp"
#include "lotusim_mas/sensor_builder.hpp"

namespace lotusim::mas {

// Temporarily silence sdf parse warnings for lotusim params.
// TODO: Long term fix by changing sdformat
static sdf::ParserConfig sdf_config()
{
    sdf::ParserConfig config = sdf::ParserConfig::GlobalConfig();
    config.SetUnrecognizedElementsPolicy(sdf::EnforcementPolicy::LOG);
    return config;
}

EntitySpawner::EntitySpawner(
    gz::sim::EntityComponentManager& ecm,
    gz::sim::Entity world_entity,
    std::shared_ptr<gz::sim::SdfEntityCreator> creator,
    std::shared_ptr<spdlog::logger> logger)
    : m_logger{std::move(logger)}
    , m_ecm{ecm}
    , m_world_entity{world_entity}
    , m_creator{creator}
{
    std::string defaults_error;
    m_defaults = common::Defaults::loadFromEnv(defaults_error);
    if (!m_defaults)
        m_logger->error("EntitySpawner: lotusim_defaults.yaml not loaded ({})", defaults_error);
}

std::optional<std::tuple<uint16_t, std::string>> EntitySpawner::addEntity(
    const lotusim_msgs::msg::MASCmd& msg)
{
    const common::Defaults* defaults = m_defaults ? &*m_defaults : nullptr;
    sdf::Root root;
    sdf::Errors errors;

    if (msg.model_name.empty()) {
        // Full SDF provided directly in sdf_string.
        errors = root.LoadSdfString(msg.sdf_string, sdf_config());
    } else {
        // Load model from disk; optionally inject a <lotus_param> block.
        const char* asset_path = std::getenv("LOTUSIM_MODELS_PATH");
        if (!asset_path) {
            m_logger->error(
                "EntitySpawner::addEntity: LOTUSIM_MODELS_PATH is not set.");
            return std::nullopt;
        }

        const std::string file_path =
            std::string(asset_path) + "/" + msg.model_name;

        if (msg.sdf_string.empty()) {
            // No lotus_param — load file as-is.
            errors = root.Load(file_path + "/model.sdf", sdf_config());
        } else {
            // Inject the <lotus_param> block into the loaded SDF.
            tinyxml2::XMLDocument sdf_doc;

            // Use the provided sdf_file inside the model folder.
            // If empty, default to "model.sdf".
            std::string sdf_filename =
                msg.sdf_file.empty() ? "model.sdf" : msg.sdf_file;
            m_logger->info(
                "EntitySpawner::addEntity: using sdf_file='{}' for model='{}'",
                sdf_filename,
                msg.model_name);
            const std::string file_path_sdf = (file_path + "/" + sdf_filename);
            if (sdf_doc.LoadFile(file_path_sdf.c_str()) !=
                tinyxml2::XML_SUCCESS) {
                m_logger->error(
                    "EntitySpawner::addEntity: Failed to load SDF file '{}'",
                    file_path_sdf);
                return std::nullopt;
            }

            tinyxml2::XMLElement* sdf_elem = sdf_doc.FirstChildElement("sdf");
            if (!sdf_elem) {
                m_logger->error(
                    "EntitySpawner::addEntity: No <sdf> element in '{}'",
                    file_path_sdf);
                return std::nullopt;
            }

            tinyxml2::XMLElement* model_elem =
                sdf_elem->FirstChildElement("model");
            if (!model_elem) {
                m_logger->error(
                    "EntitySpawner::addEntity: No <model> element in '{}'",
                    file_path_sdf);
                return std::nullopt;
            }

            tinyxml2::XMLDocument lotus_doc;
            lotus_doc.Parse(msg.sdf_string.c_str());
            tinyxml2::XMLElement* lotus_elem =
                lotus_doc.FirstChildElement("lotus_param");
            if (!lotus_elem) {
                m_logger->error(
                    "EntitySpawner::addEntity: Could not parse <lotus_param> "
                    "from sdf_string.");
                return std::nullopt;
            }
            
            // adds sensors to the model's links or overrides the ones the model already has.
            // apply it to the SDF, then remove it so it is not merged into <lotus_param> below.
            if (tinyxml2::XMLElement* sensors_elem = lotus_elem->FirstChildElement("sensors")) {
                std::string vessel = msg.vessel_name;
                if (vessel.empty()) {
                    const char* n = model_elem->Attribute("name");
                    vessel = n ? n : "";
                }
                vessel = resolveUniqueName(vessel);

                std::string world;
                if (const auto* n = m_ecm.Component<gz::sim::components::Name>(m_world_entity))
                    world = n->Data();
                const auto sensors_result = SensorBuilder::apply(
                    sdf_doc, model_elem, sensors_elem, {world, vessel, defaults});
                m_logger->info(
                    "EntitySpawner::addEntity: sensors for '{}': {} added, {} overridden",
                    vessel,
                    sensors_result.added,
                    sensors_result.overridden,
                    sensors_result.removed);
                for (const auto& w : sensors_result.warnings)
                    m_logger->warn("EntitySpawner::addEntity: {}", w);

                lotus_elem->DeleteChild(sensors_elem);
            }

            if (tinyxml2::XMLElement* power_elem = lotus_elem->FirstChildElement("power_providers")) {
                const auto power_result = PowerBuilder::apply(sdf_doc, model_elem, power_elem, defaults);
                m_logger->info("EntitySpawner::addEntity: power providers: {} added, {} removed", power_result.added, power_result.removed);
                for (const auto& w : power_result.warnings)
                    m_logger->warn("EntitySpawner::addEntity: {}", w);
                lotus_elem->DeleteChild(power_elem);
            }

            // The spawn command's <lotus_param> overwrites the model's own
            // <lotus_param>, block by block: each block in the command
            // replaces the model's blocks with the same tag, and the model's
            // other blocks (e.g. its <power_system>) are kept.
            tinyxml2::XMLElement* model_lotus =
                model_elem->FirstChildElement("lotus_param");
            if (!model_lotus)
                model_lotus = model_elem->InsertNewChildElement("lotus_param");

            // Delete everything first, then insert, so that repeated scenario
            // blocks with the same tag (e.g. several <sensor>) are all kept.
            for (const tinyxml2::XMLElement* block =
                     lotus_elem->FirstChildElement();
                 block;
                 block = block->NextSiblingElement()) {
                while (tinyxml2::XMLElement* old =
                           model_lotus->FirstChildElement(block->Name()))
                    model_lotus->DeleteChild(old);
            }
            for (const tinyxml2::XMLElement* block =
                     lotus_elem->FirstChildElement();
                 block;
                 block = block->NextSiblingElement()) {
                model_lotus->InsertEndChild(block->DeepClone(&sdf_doc));
            }

            tinyxml2::XMLPrinter printer;
            sdf_doc.Print(&printer);
            const std::string modified_sdf = printer.CStr();

            m_logger->debug(
                "EntitySpawner::addEntity: Modified SDF:\n{}",
                modified_sdf);

            errors = root.LoadSdfString(modified_sdf, sdf_config());
            if (!errors.empty()) {
                for (const auto& err : errors)
                    m_logger->error(
                        "EntitySpawner::addEntity: SDF error: {}",
                        err.Message());
                return std::nullopt;
            }
        }
    }

    if (!errors.empty()) {
        for (const auto& err : errors)
            m_logger->error("EntitySpawner::addEntity: {}", err.Message());
        return std::nullopt;
    }

    if (!root.Model()) {
        m_logger->error(
            "EntitySpawner::addEntity: SDF loaded but contains no model.");
        return std::nullopt;
    }

    sdf::Model model = *root.Model();

    // Determine final name: prefer msg.vessel_name, fall back to SDF name.
    std::string desired_name =
        msg.vessel_name.empty() ? model.Name() : msg.vessel_name;
    desired_name = resolveUniqueName(desired_name);
    model.SetName(desired_name);

    // Create entity in the simulation.
    gz::sim::Entity entity = m_creator->CreateEntities(&model);
    if (entity == gz::sim::kNullEntity) {
        m_logger->error(
            "EntitySpawner::addEntity: CreateEntities failed for '{}'",
            desired_name);
        return std::make_tuple(
            static_cast<uint16_t>(gz::sim::kNullEntity),
            std::string{});
    }

    m_creator->SetParent(entity, m_world_entity);
    // Reserve the name now so a later CREATE_CMD in the same PreUpdate batch
    // sees it; EachNew registers the same mapping again, idempotently.
    {
        std::unique_lock<std::shared_mutex> lock(m_variable_mutex);
        m_vessels_models[desired_name] = msg.model_name;
        m_vessels_entities[desired_name] = entity;
        m_vessels_names[entity] = desired_name;
    }
    m_logger->info(
        "EntitySpawner::addEntity: Created entity [{}] named '{}'",
        entity,
        desired_name);

    // Teleport to the requested pose.
    lotusim_msgs::msg::MASCmd move_msg = msg;
    move_msg.entity = entity;
    move_msg.cmd_type = lotusim_msgs::msg::MASCmd::MOVE_CMD;
    moveEntity(move_msg);

    return std::make_tuple(static_cast<uint16_t>(entity), desired_name);
}

bool EntitySpawner::moveEntity(const lotusim_msgs::msg::MASCmd& msg)
{
    try {
        gz::sim::Entity vessel_entity = gz::sim::kNullEntity;

        if (msg.entity) {
            vessel_entity = msg.entity;
        } else if (!msg.vessel_name.empty()) {
            std::shared_lock<std::shared_mutex> lock(m_variable_mutex);
            auto it = m_vessels_entities.find(msg.vessel_name);
            if (it != m_vessels_entities.end())
                vessel_entity = it->second;
        }

        if (vessel_entity == gz::sim::kNullEntity) {
            m_logger->error(
                "EntitySpawner::moveEntity: No entity or vessel_name provided "
                "(vessel='{}', entity={})",
                msg.vessel_name,
                msg.entity);
            return false;
        }

        gz::math::Pose3d pose(
            msg.vessel_position.position.x,
            msg.vessel_position.position.y,
            msg.vessel_position.position.z,
            msg.vessel_position.orientation.w,
            msg.vessel_position.orientation.x,
            msg.vessel_position.orientation.y,
            msg.vessel_position.orientation.z);

        // Override XY (and optionally Z) from geo-point if provided.
        if (msg.geo_point.latitude != 0.0 || msg.geo_point.longitude != 0.0 ||
            msg.geo_point.altitude != 0.0 || msg.heading != 0.0) {
            auto xyz_opt = lotusim::common::LatLongToXY(
                m_ecm,
                msg.geo_point.latitude,
                msg.geo_point.longitude,
                msg.geo_point.altitude);

            if (xyz_opt) {
                pose.Pos().X() = std::get<0>(*xyz_opt);
                pose.Pos().Y() = std::get<1>(*xyz_opt);
                pose.Pos().Z() = std::get<2>(*xyz_opt);
            } else {
                pose.Pos().Z() = msg.geo_point.altitude;
            }
            pose.Rot() = gz::math::Quaterniond(0.0, 0.0, msg.heading);
        }

        if (!m_ecm.SetComponentData<gz::sim::components::Pose>(
                vessel_entity,
                pose)) {
            m_logger->warn(
                "EntitySpawner::moveEntity: SetComponentData failed "
                "(vessel='{}', entity={})",
                msg.vessel_name,
                msg.entity);
        }

        m_ecm.SetChanged(
            vessel_entity,
            gz::sim::components::Pose::typeId,
            gz::sim::ComponentState::OneTimeChange);

    } catch (const std::out_of_range&) {
        m_logger->error(
            "EntitySpawner::moveEntity: Entity not found "
            "(vessel='{}', entity={})",
            msg.vessel_name,
            msg.entity);
        return false;
    } catch (...) {
        m_logger->error(
            "EntitySpawner::moveEntity: Unknown error "
            "(vessel='{}', entity={})",
            msg.vessel_name,
            msg.entity);
        return false;
    }
    return true;
}

bool EntitySpawner::deleteEntity(const lotusim_msgs::msg::MASCmd& msg)
{
    try {
        gz::sim::Entity vessel_entity = gz::sim::kNullEntity;
        {
            std::unique_lock<std::shared_mutex> lock(m_variable_mutex);

            if (msg.entity) {
                vessel_entity = msg.entity;
            } else if (!msg.vessel_name.empty()) {
                auto it = m_vessels_entities.find(msg.vessel_name);
                if (it != m_vessels_entities.end())
                    vessel_entity = it->second;
            }

            if (vessel_entity == gz::sim::kNullEntity) {
                m_logger->error(
                    "EntitySpawner::deleteEntity: No entity or vessel_name "
                    "provided (vessel='{}', entity={})",
                    msg.vessel_name,
                    msg.entity);
                return false;
            }

            // Remove from maps immediately so no one can reference the
            // entity between now and GZ processing the removal request.
            if (auto name_it = m_vessels_names.find(vessel_entity);
                name_it != m_vessels_names.end()) {
                m_vessels_entities.erase(name_it->second);
                m_vessels_models.erase(name_it->second);
                m_vessels_names.erase(name_it);
            }
        }

        m_creator->RequestRemoveEntity(vessel_entity);
        return true;

    } catch (...) {
        m_logger->error(
            "EntitySpawner::deleteEntity: Unknown error "
            "(vessel='{}', entity={})",
            msg.vessel_name,
            msg.entity);
        return false;
    }
}

void EntitySpawner::deleteAllEntities()
{
    std::unique_lock<std::shared_mutex> lock(m_variable_mutex);

    for (auto& [entity, name] : m_vessels_names) {
        m_creator->RequestRemoveEntity(entity);
        m_logger->info(
            "EntitySpawner::deleteAllEntities: Removing entity [{}] '{}'",
            entity,
            name);
    }
}

void EntitySpawner::registerNewEntity(
    gz::sim::Entity entity,
    const std::string& name)
{
    {
        std::unique_lock<std::shared_mutex> lock(m_variable_mutex);
        m_vessels_entities[name] = entity;
        m_vessels_names[entity] = name;
    }

    m_logger->info(
        "EntitySpawner::registerNewEntity: Registered entity [{}] '{}'",
        entity,
        name);
}

void EntitySpawner::unregisterEntity(gz::sim::Entity entity)
{
    std::unique_lock<std::shared_mutex> lock(m_variable_mutex);

    auto it = m_vessels_names.find(entity);
    if (it == m_vessels_names.end())
        return;

    m_logger->info(
        "EntitySpawner::unregisterEntity: Removed entity [{}] '{}'",
        entity,
        it->second);

    m_vessels_entities.erase(it->second);
    m_vessels_models.erase(it->second);
    m_vessels_names.erase(it);
}

std::array<double, 3> EntitySpawner::getVesselLinearVelocity(
    gz::sim::Entity entity) const
{
    auto comp =
        m_ecm.Component<gz::sim::components::WorldLinearVelocity>(entity);
    if (!comp)
        return {0.0, 0.0, 0.0};

    const auto& vel = comp->Data();
    return {vel.X(), vel.Y(), vel.Z()};
}

std::array<double, 3> EntitySpawner::getVesselAngularVelocity(
    gz::sim::Entity entity) const
{
    auto comp =
        m_ecm.Component<gz::sim::components::WorldAngularVelocity>(entity);
    if (!comp)
        return {0.0, 0.0, 0.0};

    const auto& vel = comp->Data();
    return {vel.X(), vel.Y(), vel.Z()};
}

std::string EntitySpawner::resolveUniqueName(const std::string& desired) const
{
    if (desired.empty())
        return desired;

    // Taken = registered or in the ECM
    // the registry covers entities created earlier in this batch, which the ECM only shows in the next cycle
    auto taken = [&](const std::string& name) {
        {
            std::shared_lock<std::shared_mutex> lock(m_variable_mutex);
            if (m_vessels_entities.find(name) != m_vessels_entities.end())
                return true;
        }
        return gz::sim::kNullEntity !=
               m_ecm.EntityByComponents(
                   gz::sim::components::Name(name),
                   gz::sim::components::ParentEntity(m_world_entity));
    };

    if (!taken(desired))
        return desired;

    std::string candidate;
    for (int i = 0;; ++i) {
        candidate = desired + "_" + std::to_string(i);
        if (!taken(candidate))
            return candidate;
    }
}

std::string EntitySpawner::modelName(const std::string& vessel_name) const
{
    std::shared_lock<std::shared_mutex> lock(m_variable_mutex);
    auto it = m_vessels_models.find(vessel_name);
    return it != m_vessels_models.end() ? it->second : std::string{};
}

}  // namespace lotusim::mas
