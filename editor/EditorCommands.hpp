#pragma once

#include <QUndoCommand>
#include <functional>
#include "ramanuj/engine.h"

struct EntityTransformSnapshot {
    rmj_vec3 pos;
    rmj_quat rot;
    rmj_vec3 scale;
    u32 material_id;
    bool is_static;
};

class CmdTransformEntity : public QUndoCommand {
public:
    CmdTransformEntity(
        rmj_engine* engine,
        u32 entityIdx,
        const EntityTransformSnapshot& before,
        const EntityTransformSnapshot& after,
        std::function<void()> onSync,
        const QString& text = "Transform Entity"
    )
        : QUndoCommand(text),
          m_engine(engine),
          m_idx(entityIdx),
          m_before(before),
          m_after(after),
          m_onSync(std::move(onSync)) {}

    void undo() override { apply(m_before); }
    void redo() override { apply(m_after); }

    int id() const override { return 1001; }
    bool mergeWith(const QUndoCommand* other) override {
        const auto* o = dynamic_cast<const CmdTransformEntity*>(other);
        if (!o || o->m_idx != m_idx) return false;
        m_after = o->m_after;
        return true;
    }

private:
    void apply(const EntityTransformSnapshot& s) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || m_idx >= map->entity_count) return;
        rmj_map_entity& ent = map->entities[m_idx];
        ent.pos = s.pos;
        ent.rot = s.rot;
        ent.scale = s.scale;
        ent.material_id = s.material_id;
        ent.is_static = s.is_static;
        rmj_map_sync_entity_to_physics(&ent, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync();
    }

    rmj_engine* m_engine;
    u32 m_idx;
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
        std::function<void(int selectIdx)> onSync,
        const QString& text = "Spawn Entity"
    )
        : QUndoCommand(text),
          m_engine(engine),
          m_desc(entDesc),
          m_onSync(std::move(onSync)) {}

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || !phys) return;
        rmj_map_add_entity(map, &m_desc);
        u32 idx = map->entity_count - 1;
        rmj_map_sync_entity_to_physics(&map->entities[idx], phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync((int)idx);
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || map->entity_count == 0) return;
        rmj_map_remove_entity(map, map->entity_count - 1, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync((int)map->entity_count - 1);
    }

private:
    rmj_engine* m_engine;
    rmj_map_entity m_desc;
    std::function<void(int)> m_onSync;
};

class CmdDeleteEntity : public QUndoCommand {
public:
    CmdDeleteEntity(
        rmj_engine* engine,
        u32 entityIdx,
        std::function<void(int selectIdx)> onSync
    )
        : QUndoCommand("Delete Entity"),
          m_engine(engine),
          m_idx(entityIdx),
          m_onSync(std::move(onSync)) {
        rmj_map* map = rmj_engine_get_map(engine);
        if (map && entityIdx < map->entity_count) {
            m_saved = map->entities[entityIdx];
            m_saved.physics_body_id = 0;
        }
    }

    void redo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map || m_idx >= map->entity_count) return;
        rmj_map_remove_entity(map, m_idx, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        int nextSel = map->entity_count > 0 ? (int)RMJ_MIN(m_idx, map->entity_count - 1) : -1;
        if (m_onSync) m_onSync(nextSel);
    }

    void undo() override {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!map) return;
        rmj_map_add_entity(map, &m_saved);
        /* Move inserted item back to m_idx if needed to preserve outliner index */
        u32 last = map->entity_count - 1;
        if (m_idx < last) {
            rmj_map_entity tmp = map->entities[last];
            for (u32 i = last; i > m_idx; --i) {
                map->entities[i] = map->entities[i - 1];
            }
            map->entities[m_idx] = tmp;
        }
        rmj_map_entity& ent = map->entities[RMJ_MIN(m_idx, map->entity_count - 1)];
        rmj_map_sync_entity_to_physics(&ent, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_onSync) m_onSync((int)RMJ_MIN(m_idx, map->entity_count - 1));
    }

private:
    rmj_engine* m_engine;
    u32 m_idx;
    rmj_map_entity m_saved{};
    std::function<void(int)> m_onSync;
};
