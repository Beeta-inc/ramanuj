#pragma once

#include <QUndoCommand>
#include <cstdio>
#include <cstring>
#include <functional>
#include "ramanuj/engine.h"

enum class EditorSelType {
    None = 0,
    Entity,
    Light,
    Npc,
    Terrain
};

struct EditorSelection {
    EditorSelType type = EditorSelType::None;
    u32 id = 0; /* Entity id, Light index, or NPC id */

    bool operator==(const EditorSelection& o) const { return type == o.type && id == o.id; }
    bool operator!=(const EditorSelection& o) const { return !(*this == o); }
    bool isValid() const { return type != EditorSelType::None; }
};

inline int findEntityIndexById(const rmj_map* map, u32 entityId) {
    if (!map) return -1;
    for (u32 i = 0; i < map->entity_count; ++i) {
        if (map->entities[i].id == entityId) return (int)i;
    }
    return -1;
}

inline u32 nextUniqueEntityId(const rmj_map* map) {
    u32 mx = 0;
    if (map) {
        for (u32 i = 0; i < map->entity_count; ++i) {
            if (map->entities[i].id > mx) mx = map->entities[i].id;
        }
    }
    return mx + 1;
}

struct EntityTransformSnapshot {
    char name[32]{};
    rmj_entity_mesh_kind mesh_kind = RMJ_MESH_CUBE;
    u32 custom_mesh_id = 0;
    rmj_vec3 pos{};
    rmj_quat rot{};
    rmj_vec3 scale{};
    u32 material_id = 0;
    bool is_static = false;
    bool has_physics = true;
    f32 mass = 1.0f;
    f32 restitution = 0.35f;
    f32 friction = 0.6f;
};

inline EntityTransformSnapshot snapshotFromEntity(const rmj_map_entity& ent) {
    EntityTransformSnapshot s{};
    std::snprintf(s.name, sizeof(s.name), "%s", ent.name);
    s.mesh_kind = ent.mesh_kind;
    s.custom_mesh_id = ent.custom_mesh_id;
    s.pos = ent.pos;
    s.rot = ent.rot;
    s.scale = ent.scale;
    s.material_id = ent.material_id;
    s.is_static = ent.is_static;
    s.has_physics = ent.has_physics;
    s.mass = ent.mass > 0.0f ? ent.mass : 1.0f;
    s.restitution = ent.restitution;
    s.friction = ent.friction;
    return s;
}

class CmdTransformEntity : public QUndoCommand {
public:
    CmdTransformEntity(
        rmj_engine* engine,
        u32 entityId,
        const EntityTransformSnapshot& before,
        const EntityTransformSnapshot& after,
        std::function<void()> onSync,
        const QString& text = "Transform Actor"
    )
        : QUndoCommand(text),
          m_engine(engine),
          m_entityId(entityId),
          m_before(before),
          m_after(after),
          m_onSync(std::move(onSync)) {}

    void undo() override { apply(m_before); }
    void redo() override { apply(m_after); }

    int id() const override { return 1001; }
    bool mergeWith(const QUndoCommand* other) override {
        const auto* o = dynamic_cast<const CmdTransformEntity*>(other);
        if (!o || o->m_entityId != m_entityId) return false;
        m_after = o->m_after;
        return true;
    }

private:
    void apply(const EntityTransformSnapshot& s) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        int idx = findEntityIndexById(map, m_entityId);
        if (idx < 0) return;
        rmj_map_entity& ent = map->entities[idx];
        std::snprintf(ent.name, sizeof(ent.name), "%s", s.name);
        ent.mesh_kind = s.mesh_kind;
        ent.custom_mesh_id = s.custom_mesh_id;
        ent.pos = s.pos;
        ent.rot = s.rot;
        ent.scale = s.scale;
        ent.material_id = s.material_id;
        ent.is_static = s.is_static;
        ent.has_physics = s.has_physics;
        ent.mass = s.mass;
        ent.restitution = s.restitution;
        ent.friction = s.friction;
        rmj_map_sync_entity_to_physics_ex(map, &ent, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync();
    }

    rmj_engine* m_engine;
    u32 m_entityId;
    EntityTransformSnapshot m_before;
    EntityTransformSnapshot m_after;
    std::function<void()> m_onSync;
};

class CmdEditMaterial : public QUndoCommand {
public:
    CmdEditMaterial(
        rmj_engine* engine,
        u32 matIdx,
        const rmj_material& before,
        const rmj_material& after,
        std::function<void()> onSync
    )
        : QUndoCommand("Edit PBR Material"),
          m_engine(engine),
          m_matIdx(matIdx),
          m_before(before),
          m_after(after),
          m_onSync(std::move(onSync)) {}

    void undo() override { apply(m_before); }
    void redo() override { apply(m_after); }

    int id() const override { return 1002; }
    bool mergeWith(const QUndoCommand* other) override {
        const auto* o = dynamic_cast<const CmdEditMaterial*>(other);
        if (!o || o->m_matIdx != m_matIdx) return false;
        m_after = o->m_after;
        return true;
    }

private:
    void apply(const rmj_material& m) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || m_matIdx >= map->material_count) return;
        map->materials[m_matIdx] = m;
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync();
    }

    rmj_engine* m_engine;
    u32 m_matIdx;
    rmj_material m_before;
    rmj_material m_after;
    std::function<void()> m_onSync;
};

class CmdAddEntity : public QUndoCommand {
public:
    CmdAddEntity(
        rmj_engine* engine,
        const rmj_map_entity& entDesc,
        std::function<void(EditorSelection sel)> onSync,
        const QString& text = "Spawn Actor"
    )
        : QUndoCommand(text),
          m_engine(engine),
          m_desc(entDesc),
          m_onSync(std::move(onSync)) {
        rmj_map* map = rmj_engine_get_map(engine);
        if (m_desc.id == 0) {
            m_desc.id = nextUniqueEntityId(map);
        }
        m_desc.physics_body_id = 0;
    }

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || !phys) return;
        u32 savedId = m_desc.id;
        rmj_map_add_entity(map, &m_desc);
        u32 idx = map->entity_count - 1;
        map->entities[idx].id = savedId;
        rmj_map_sync_entity_to_physics_ex(map, &map->entities[idx], phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync({EditorSelType::Entity, savedId});
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        int idx = findEntityIndexById(map, m_desc.id);
        if (idx < 0) return;
        rmj_map_remove_entity(map, (u32)idx, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        EditorSelection nextSel{};
        if (map->entity_count > 0) {
            u32 fallbackIdx = RMJ_MIN((u32)idx, map->entity_count - 1);
            nextSel = {EditorSelType::Entity, map->entities[fallbackIdx].id};
        }
        if (m_onSync) m_onSync(nextSel);
    }

private:
    rmj_engine* m_engine;
    rmj_map_entity m_desc;
    std::function<void(EditorSelection)> m_onSync;
};

class CmdDeleteEntity : public QUndoCommand {
public:
    CmdDeleteEntity(
        rmj_engine* engine,
        u32 entityId,
        std::function<void(EditorSelection sel)> onSync
    )
        : QUndoCommand("Delete Actor"),
          m_engine(engine),
          m_entityId(entityId),
          m_onSync(std::move(onSync)) {
        rmj_map* map = rmj_engine_get_map(engine);
        int idx = findEntityIndexById(map, entityId);
        if (idx >= 0) {
            m_savedIndex = (u32)idx;
            m_saved = map->entities[idx];
            m_saved.physics_body_id = 0;
        }
    }

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        int idx = findEntityIndexById(map, m_entityId);
        if (idx < 0) return;
        rmj_map_remove_entity(map, (u32)idx, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        EditorSelection nextSel{};
        if (map->entity_count > 0) {
            u32 pick = RMJ_MIN((u32)idx, map->entity_count - 1);
            nextSel = {EditorSelType::Entity, map->entities[pick].id};
        }
        if (m_onSync) m_onSync(nextSel);
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || m_saved.id == 0) return;
        rmj_map_entity copy = m_saved;
        copy.physics_body_id = 0;
        rmj_map_add_entity(map, &copy);
        u32 last = map->entity_count - 1;
        map->entities[last].id = m_saved.id;
        u32 insertAt = RMJ_MIN(m_savedIndex, last);
        if (insertAt < last) {
            rmj_map_entity tmp = map->entities[last];
            for (u32 i = last; i > insertAt; --i) {
                map->entities[i] = map->entities[i - 1];
            }
            map->entities[insertAt] = tmp;
        }
        rmj_map_sync_entity_to_physics_ex(map, &map->entities[insertAt], phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync({EditorSelType::Entity, m_saved.id});
    }

private:
    rmj_engine* m_engine;
    u32 m_entityId;
    u32 m_savedIndex = 0;
    rmj_map_entity m_saved{};
    std::function<void(EditorSelection)> m_onSync;
};

class CmdAddLight : public QUndoCommand {
public:
    CmdAddLight(
        rmj_engine* engine,
        const rmj_pt_light& lightDesc,
        std::function<void(EditorSelection sel)> onSync
    )
        : QUndoCommand("Add Point Light"),
          m_engine(engine),
          m_desc(lightDesc),
          m_onSync(std::move(onSync)) {}

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;
        m_index = rmj_map_add_light(map, &m_desc);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync({EditorSelType::Light, m_index});
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || map->light_count == 0) return;
        u32 rm = RMJ_MIN(m_index, map->light_count - 1);
        rmj_map_remove_light(map, rm);
        rmj_engine_mark_scene_dirty(m_engine);
        EditorSelection nextSel{};
        if (map->light_count > 0) nextSel = {EditorSelType::Light, RMJ_MIN(rm, map->light_count - 1)};
        if (m_onSync) m_onSync(nextSel);
    }

private:
    rmj_engine* m_engine;
    rmj_pt_light m_desc;
    u32 m_index = 0;
    std::function<void(EditorSelection)> m_onSync;
};

class CmdDeleteLight : public QUndoCommand {
public:
    CmdDeleteLight(
        rmj_engine* engine,
        u32 lightIdx,
        std::function<void(EditorSelection sel)> onSync
    )
        : QUndoCommand("Delete Point Light"),
          m_engine(engine),
          m_idx(lightIdx),
          m_onSync(std::move(onSync)) {
        rmj_map* map = rmj_engine_get_map(engine);
        if (map && lightIdx < map->light_count) m_saved = map->lights[lightIdx];
    }

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || m_idx >= map->light_count) return;
        rmj_map_remove_light(map, m_idx);
        rmj_engine_mark_scene_dirty(m_engine);
        EditorSelection nextSel{};
        if (map->light_count > 0) nextSel = {EditorSelType::Light, RMJ_MIN(m_idx, map->light_count - 1)};
        if (m_onSync) m_onSync(nextSel);
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;
        rmj_map_add_light(map, &m_saved);
        u32 last = map->light_count - 1;
        u32 ins = RMJ_MIN(m_idx, last);
        if (ins < last) {
            rmj_pt_light tmp = map->lights[last];
            for (u32 i = last; i > ins; --i) map->lights[i] = map->lights[i - 1];
            map->lights[ins] = tmp;
        }
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync({EditorSelType::Light, ins});
    }

private:
    rmj_engine* m_engine;
    u32 m_idx;
    rmj_pt_light m_saved{};
    std::function<void(EditorSelection)> m_onSync;
};

class CmdEditLight : public QUndoCommand {
public:
    CmdEditLight(
        rmj_engine* engine,
        u32 lightIdx,
        const rmj_pt_light& before,
        const rmj_pt_light& after,
        std::function<void()> onSync
    )
        : QUndoCommand("Edit Point Light"),
          m_engine(engine),
          m_idx(lightIdx),
          m_before(before),
          m_after(after),
          m_onSync(std::move(onSync)) {}

    void undo() override { apply(m_before); }
    void redo() override { apply(m_after); }
    int id() const override { return 1003; }
    bool mergeWith(const QUndoCommand* other) override {
        const auto* o = dynamic_cast<const CmdEditLight*>(other);
        if (!o || o->m_idx != m_idx) return false;
        m_after = o->m_after;
        return true;
    }

private:
    void apply(const rmj_pt_light& l) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || m_idx >= map->light_count) return;
        map->lights[m_idx] = l;
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync();
    }

    rmj_engine* m_engine;
    u32 m_idx;
    rmj_pt_light m_before;
    rmj_pt_light m_after;
    std::function<void()> m_onSync;
};

class CmdMoveNpc : public QUndoCommand {
public:
    CmdMoveNpc(
        rmj_engine* engine,
        u32 npcId,
        rmj_vec3 beforePos,
        f32 beforeYaw,
        rmj_vec3 afterPos,
        f32 afterYaw,
        std::function<void()> onSync
    )
        : QUndoCommand("Move AI NPC"),
          m_engine(engine),
          m_npcId(npcId),
          m_beforePos(beforePos),
          m_beforeYaw(beforeYaw),
          m_afterPos(afterPos),
          m_afterYaw(afterYaw),
          m_onSync(std::move(onSync)) {}

    void undo() override { apply(m_beforePos, m_beforeYaw); }
    void redo() override { apply(m_afterPos, m_afterYaw); }
    int id() const override { return 1004; }
    bool mergeWith(const QUndoCommand* other) override {
        const auto* o = dynamic_cast<const CmdMoveNpc*>(other);
        if (!o || o->m_npcId != m_npcId) return false;
        m_afterPos = o->m_afterPos;
        m_afterYaw = o->m_afterYaw;
        return true;
    }

private:
    void apply(rmj_vec3 p, f32 yaw) {
        rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_npc* npc = rmj_npc_get(nw, m_npcId);
        if (!npc) return;
        npc->pos = p;
        npc->yaw_rad = yaw;
        npc->patrol_a = p;
        npc->patrol_b = rmj_v3_add(p, rmj_v3(4.0f, 0.0f, 0.0f));
        rmj_npc_sync_pose(npc, phys);
        if (map) {
            for (u32 i = 0; i < map->npc_spawn_count; ++i) {
                if (std::strcmp(map->npc_spawns[i].name, npc->name) == 0) {
                    map->npc_spawns[i].pos = p;
                    map->npc_spawns[i].yaw_rad = yaw;
                    map->npc_spawns[i].patrol_a = npc->patrol_a;
                    map->npc_spawns[i].patrol_b = npc->patrol_b;
                    break;
                }
            }
        }
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync();
    }

    rmj_engine* m_engine;
    u32 m_npcId;
    rmj_vec3 m_beforePos;
    f32 m_beforeYaw;
    rmj_vec3 m_afterPos;
    f32 m_afterYaw;
    std::function<void()> m_onSync;
};
