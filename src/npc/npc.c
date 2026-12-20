#include "ramanuj/npc/npc.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/core/log.h"

#include <stdio.h>
#include <string.h>

struct rmj_npc_world {
    rmj_npc* npcs;
    u32 count;
    u32 capacity;
    u32 next_id;
    f32 faction_matrix[RMJ_FACTION_COUNT][RMJ_FACTION_COUNT];
    rmj_npc_stats stats;
};

static void init_default_factions(rmj_npc_world* nw) {
    for (u32 i = 0; i < RMJ_FACTION_COUNT; ++i) {
        for (u32 j = 0; j < RMJ_FACTION_COUNT; ++j) {
            nw->faction_matrix[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    /* Guard vs Raider: hostile; Guard vs Civilian/Player: friendly */
    rmj_npc_set_faction_relation(nw, RMJ_FACTION_GUARD, RMJ_FACTION_RAIDER, -0.95f);
    rmj_npc_set_faction_relation(nw, RMJ_FACTION_GUARD, RMJ_FACTION_CIVILIAN, 0.70f);
    rmj_npc_set_faction_relation(nw, RMJ_FACTION_GUARD, RMJ_FACTION_PLAYER, 0.50f);
    rmj_npc_set_faction_relation(nw, RMJ_FACTION_RAIDER, RMJ_FACTION_CIVILIAN, -0.75f);
    rmj_npc_set_faction_relation(nw, RMJ_FACTION_RAIDER, RMJ_FACTION_PLAYER, -0.90f);
}

rmj_npc_world* rmj_npc_world_create(u32 max_npcs) {
    rmj_npc_world* nw = (rmj_npc_world*)rmj_calloc(RMJ_MEM_NPC, 1, sizeof(rmj_npc_world));
    if (!nw) return NULL;
    nw->capacity = max_npcs ? max_npcs : 256;
    nw->npcs = (rmj_npc*)rmj_calloc(RMJ_MEM_NPC, nw->capacity, sizeof(rmj_npc));
    if (!nw->npcs) {
        rmj_free(RMJ_MEM_NPC, nw);
        return NULL;
    }
    nw->next_id = 1;
    init_default_factions(nw);
    return nw;
}

void rmj_npc_world_destroy(rmj_npc_world* nw) {
    if (!nw) return;
    rmj_free(RMJ_MEM_NPC, nw->npcs);
    rmj_free(RMJ_MEM_NPC, nw);
}

void rmj_npc_set_faction_relation(rmj_npc_world* nw, rmj_npc_faction a, rmj_npc_faction b, f32 relation) {
    if (!nw || a >= RMJ_FACTION_COUNT || b >= RMJ_FACTION_COUNT) return;
    f32 r = RMJ_CLAMP(relation, -1.0f, 1.0f);
    nw->faction_matrix[a][b] = r;
    nw->faction_matrix[b][a] = r;
}

f32 rmj_npc_get_faction_relation(const rmj_npc_world* nw, rmj_npc_faction a, rmj_npc_faction b) {
    if (!nw || a >= RMJ_FACTION_COUNT || b >= RMJ_FACTION_COUNT) return 0.0f;
    return nw->faction_matrix[a][b];
}

static u32 create_npc_capsule(rmj_npc* npc, rmj_physics_world* phys) {
    if (!phys) return 0;
    rmj_rigid_body rb;
    memset(&rb, 0, sizeof(rb));
    rb.pos = npc->pos;
    rb.rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad);
    rb.flags = RMJ_BODY_DYNAMIC;
    rb.mass = 75.0f;
    rb.restitution = 0.05f;
    rb.friction = 0.2f;
    rb.linear_damping = 0.1f;
    rb.angular_damping = 0.99f;
    rb.layer_mask = 2; /* NPC layer */
    rb.collide_mask = 0xFFFFFFFFu;
    rb.collider.type = RMJ_SHAPE_CAPSULE;
    rb.collider.data.capsule.radius = 0.35f;
    rb.collider.data.capsule.half_height = 0.55f;
    return rmj_physics_add_body(phys, &rb);
}

static void update_procedural_skeleton(rmj_npc* npc, f32 dt) {
    if (npc->ragdoll_active) return;

    f32 speed = sqrtf(npc->vel.x * npc->vel.x + npc->vel.z * npc->vel.z);
    if (speed > 0.1f) {
        npc->anim_phase += dt * speed * 3.5f;
        npc->anim_blend = RMJ_MIN(1.0f, npc->anim_blend + dt * 6.0f);
    } else {
        npc->anim_phase += dt * 1.5f;
        npc->anim_blend = RMJ_MAX(0.0f, npc->anim_blend - dt * 6.0f);
    }

    rmj_quat yaw_q = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad);
    f32 swing = sinf(npc->anim_phase) * 0.45f * npc->anim_blend;
    f32 bob = fabsf(cosf(npc->anim_phase)) * 0.04f * npc->anim_blend;

    /* Base bone offsets in local NPC space (aligned with k_bind_pos) */
    rmj_vec3 local_pos[RMJ_BONE_COUNT] = {
        [RMJ_BONE_PELVIS] = { 0.00f,  0.00f + bob, 0.0f},
        [RMJ_BONE_SPINE]  = { 0.00f,  0.38f + bob, 0.0f},
        [RMJ_BONE_HEAD]   = { 0.00f,  0.80f + bob, 0.0f},
        [RMJ_BONE_ARM_L]  = {-0.36f,  0.35f + bob, -swing * 0.35f},
        [RMJ_BONE_ARM_R]  = { 0.36f,  0.35f + bob,  swing * 0.35f},
        [RMJ_BONE_LEG_L]  = {-0.16f, -0.45f,        swing * 0.40f},
        [RMJ_BONE_LEG_R]  = { 0.16f, -0.45f,       -swing * 0.40f}
    };

    for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
        f32 limb_pitch = 0.0f;
        if (b == RMJ_BONE_ARM_L) limb_pitch =  swing * 0.6f;
        if (b == RMJ_BONE_ARM_R) limb_pitch = -swing * 0.6f;
        if (b == RMJ_BONE_LEG_L) limb_pitch = -swing * 0.7f;
        if (b == RMJ_BONE_LEG_R) limb_pitch =  swing * 0.7f;
        rmj_quat pitch_q = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), limb_pitch);
        npc->bones[b].world_pos = rmj_v3_add(npc->pos, rmj_quat_rotate(yaw_q, local_pos[b]));
        npc->bones[b].world_rot = rmj_quat_mul(yaw_q, pitch_q);
    }

    /* Layer 1 Cloth/Equipment spring physics */
    rmj_vec3 back = rmj_quat_rotate(yaw_q, rmj_v3(0.0f, -0.1f, -0.25f));
    rmj_vec3 target_cloth = rmj_v3_sub(back, rmj_v3_scale(npc->vel, 0.08f));
    rmj_vec3 spring_f = rmj_v3_scale(rmj_v3_sub(target_cloth, npc->equip.cloth_offset), 45.0f);
    npc->equip.cloth_vel = rmj_v3_scale(rmj_v3_add(npc->equip.cloth_vel, rmj_v3_scale(spring_f, dt)), 0.85f);
    npc->equip.cloth_offset = rmj_v3_add(npc->equip.cloth_offset, rmj_v3_scale(npc->equip.cloth_vel, dt));
}

u32 rmj_npc_spawn(rmj_npc_world* nw, const rmj_map_npc_spawn* spawn, rmj_physics_world* phys) {
    if (!nw || !spawn || nw->count >= nw->capacity) return 0;
    rmj_npc npc;
    memset(&npc, 0, sizeof(npc));

    npc.id = nw->next_id++;
    snprintf(npc.name, sizeof(npc.name), "%s", spawn->name[0] ? spawn->name : "npc");
    npc.alive = true;
    npc.pos = spawn->pos;
    npc.yaw_rad = spawn->yaw_rad;
    npc.move_speed = 2.6f;
    npc.health = 100.0f;
    npc.max_health = 100.0f;
    npc.stamina = 100.0f;

    npc.faction = (spawn->faction < RMJ_FACTION_COUNT) ? (rmj_npc_faction)spawn->faction : RMJ_FACTION_NEUTRAL;
    npc.vision_range = 18.0f;
    npc.vision_fov_rad = 1.85f; /* ~106 degrees */
    npc.hearing_range = 14.0f;

    npc.patrol_a = spawn->patrol_a;
    npc.patrol_b = spawn->patrol_b;
    npc.patrol_to_b = true;
    npc.nav_target = spawn->patrol_b;
    npc.active_goal = RMJ_GOAL_PATROL;

    /* Default daily schedule */
    npc.schedule_count = 3;
    npc.schedule[0] = (rmj_npc_schedule_entry){0.0f, 6.0f, RMJ_GOAL_REST, spawn->patrol_a};
    npc.schedule[1] = (rmj_npc_schedule_entry){6.0f, 18.0f, RMJ_GOAL_PATROL, spawn->patrol_b};
    npc.schedule[2] = (rmj_npc_schedule_entry){18.0f, 24.0f, RMJ_GOAL_WORK, spawn->patrol_a};

    /* Equipment & Hitbox setup */
    if (npc.faction == RMJ_FACTION_GUARD) {
        npc.equip.armor_rating = 0.55f;
        npc.equip.gear_weight_kg = 14.0f;
        npc.equip.primary_tint = rmj_v4(0.18f, 0.45f, 0.85f, 1.0f);
        npc.equip.accent_tint  = rmj_v4(0.85f, 0.78f, 0.35f, 1.0f);
    } else if (npc.faction == RMJ_FACTION_RAIDER) {
        npc.equip.armor_rating = 0.30f;
        npc.equip.gear_weight_kg = 8.0f;
        npc.equip.primary_tint = rmj_v4(0.85f, 0.22f, 0.18f, 1.0f);
        npc.equip.accent_tint  = rmj_v4(0.25f, 0.25f, 0.28f, 1.0f);
    } else {
        npc.equip.armor_rating = 0.10f;
        npc.equip.gear_weight_kg = 3.0f;
        npc.equip.primary_tint = rmj_v4(0.28f, 0.72f, 0.44f, 1.0f);
        npc.equip.accent_tint  = rmj_v4(0.75f, 0.65f, 0.55f, 1.0f);
    }

    static const f32 bone_radii[RMJ_BONE_COUNT] = {0.18f, 0.20f, 0.16f, 0.09f, 0.09f, 0.11f, 0.11f};
    static const f32 bone_len[RMJ_BONE_COUNT]   = {0.25f, 0.40f, 0.24f, 0.45f, 0.45f, 0.55f, 0.55f};
    static const f32 bone_dmg[RMJ_BONE_COUNT]   = {0.9f,  1.0f,  2.5f,  0.7f,  0.7f,  0.7f,  0.7f};
    for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
        npc.bones[b].radius = bone_radii[b];
        npc.bones[b].length = bone_len[b];
        npc.bones[b].damage_mult = bone_dmg[b];
    }

    npc.capsule_body_id = create_npc_capsule(&npc, phys);
    update_procedural_skeleton(&npc, 0.0f);

    nw->npcs[nw->count++] = npc;
    return npc.id;
}

void rmj_npc_populate_from_map(rmj_npc_world* nw, const rmj_map* map, rmj_physics_world* phys) {
    if (!nw || !map) return;
    for (u32 i = 0; i < map->npc_spawn_count; ++i) {
        rmj_npc_spawn(nw, &map->npc_spawns[i], phys);
    }
}

static void cleanup_npc_physics_bodies(rmj_npc* npc, rmj_physics_world* phys) {
    if (!npc || !phys) return;
    if (npc->capsule_body_id) {
        rmj_physics_remove_body(phys, npc->capsule_body_id);
        npc->capsule_body_id = 0;
    }
    for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
        if (npc->bones[b].ragdoll_body_id) {
            rmj_physics_remove_body(phys, npc->bones[b].ragdoll_body_id);
            npc->bones[b].ragdoll_body_id = 0;
        }
    }
}

bool rmj_npc_remove(rmj_npc_world* nw, u32 npc_id, rmj_physics_world* phys) {
    if (!nw) return false;
    for (u32 i = 0; i < nw->count; ++i) {
        if (nw->npcs[i].id == npc_id) {
            cleanup_npc_physics_bodies(&nw->npcs[i], phys);
            for (u32 j = i; j + 1 < nw->count; ++j) {
                nw->npcs[j] = nw->npcs[j + 1];
            }
            nw->count--;
            return true;
        }
    }
    return false;
}

void rmj_npc_clear(rmj_npc_world* nw, rmj_physics_world* phys) {
    if (!nw) return;
    for (u32 i = 0; i < nw->count; ++i) {
        cleanup_npc_physics_bodies(&nw->npcs[i], phys);
    }
    nw->count = 0;
}

void rmj_npc_sync_pose(rmj_npc* npc, rmj_physics_world* phys) {
    if (!npc) return;
    if (phys && npc->capsule_body_id) {
        rmj_rigid_body* rb = rmj_physics_get_body(phys, npc->capsule_body_id);
        if (rb) {
            rb->pos = npc->pos;
            rb->rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), npc->yaw_rad);
            rb->vel = rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_physics_update_body(phys, npc->capsule_body_id);
        }
    }
    update_procedural_skeleton(npc, 0.0f);
}

void rmj_npc_set_custom_mesh(rmj_npc_world* nw, u32 npc_id, u32 custom_mesh_id) {
    rmj_npc* npc = rmj_npc_get(nw, npc_id);
    if (npc) {
        npc->custom_mesh_id = custom_mesh_id;
        npc->resolved_scene_mesh_id = 0U;
    }
}

rmj_npc* rmj_npc_get(rmj_npc_world* nw, u32 npc_id) {
    if (!nw) return NULL;
    for (u32 i = 0; i < nw->count; ++i) {
        if (nw->npcs[i].id == npc_id) return &nw->npcs[i];
    }
    return NULL;
}

u32 rmj_npc_count(const rmj_npc_world* nw) {
    return nw ? nw->count : 0;
}

const rmj_npc* rmj_npc_at(const rmj_npc_world* nw, u32 index) {
    if (!nw || index >= nw->count) return NULL;
    return &nw->npcs[index];
}

static void record_memory(rmj_npc* npc, u32 subject_id, rmj_npc_faction faction, rmj_vec3 pos, f32 threat, f32 conf) {
    int free_slot = -1;
    int oldest_slot = 0;
    f32 max_age = -1.0f;
    for (int i = 0; i < RMJ_NPC_MAX_MEMORY; ++i) {
        if (npc->memory[i].active && npc->memory[i].subject_id == subject_id) {
            npc->memory[i].last_seen_pos = pos;
            npc->memory[i].threat_level = RMJ_MAX(npc->memory[i].threat_level, threat);
            npc->memory[i].confidence = RMJ_MAX(npc->memory[i].confidence, conf);
            npc->memory[i].time_since_seen = 0.0f;
            return;
        }
        if (!npc->memory[i].active && free_slot < 0) free_slot = i;
        if (npc->memory[i].time_since_seen > max_age) {
            max_age = npc->memory[i].time_since_seen;
            oldest_slot = i;
        }
    }
    int slot = (free_slot >= 0) ? free_slot : oldest_slot;
    npc->memory[slot] = (rmj_npc_memory_slot){
        .active = true,
        .subject_id = subject_id,
        .subject_faction = faction,
        .last_seen_pos = pos,
        .threat_level = threat,
        .confidence = conf,
        .time_since_seen = 0.0f
    };
}

void rmj_npc_emit_sound_event(rmj_npc_world* nw, rmj_vec3 origin, f32 loudness_radius, u32 source_id, rmj_npc_faction source_faction) {
    if (!nw || loudness_radius <= 0.0f) return;
    for (u32 i = 0; i < nw->count; ++i) {
        rmj_npc* npc = &nw->npcs[i];
        if (!npc->alive || npc->id == source_id) continue;
        f32 dist = rmj_v3_len(rmj_v3_sub(origin, npc->pos));
        if (dist <= loudness_radius) {
            f32 rel = rmj_npc_get_faction_relation(nw, npc->faction, source_faction);
            f32 threat = (rel < -0.2f) ? 0.75f : 0.35f;
            record_memory(npc, source_id, source_faction, origin, threat, 0.75f);
            npc->alertness = RMJ_MIN(1.0f, npc->alertness + 0.4f);
        }
    }
}

void rmj_npc_enable_ragdoll(rmj_npc_world* nw, u32 npc_id, rmj_physics_world* phys) {
    rmj_npc* npc = rmj_npc_get(nw, npc_id);
    if (!npc || npc->ragdoll_active || !phys) return;

    if (npc->capsule_body_id) {
        rmj_physics_remove_body(phys, npc->capsule_body_id);
        npc->capsule_body_id = 0;
    }

    npc->ragdoll_active = true;
    for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
        rmj_rigid_body rb;
        memset(&rb, 0, sizeof(rb));
        rb.pos = npc->bones[b].world_pos;
        rb.rot = npc->bones[b].world_rot;
        rb.vel = npc->vel;
        rb.flags = RMJ_BODY_DYNAMIC;
        rb.mass = (b <= RMJ_BONE_SPINE) ? 18.0f : 6.0f;
        rb.restitution = 0.1f;
        rb.friction = 0.8f;
        rb.linear_damping = 0.15f;
        rb.angular_damping = 0.25f;
        rb.layer_mask = 4;
        rb.collide_mask = 1; /* Collide with world/static environment */
        if (b == RMJ_BONE_HEAD || b == RMJ_BONE_PELVIS) {
            rb.collider.type = RMJ_SHAPE_SPHERE;
            rb.collider.data.sphere.radius = npc->bones[b].radius;
        } else {
            rb.collider.type = RMJ_SHAPE_CAPSULE;
            rb.collider.data.capsule.radius = npc->bones[b].radius;
            rb.collider.data.capsule.half_height = npc->bones[b].length * 0.4f;
        }
        npc->bones[b].ragdoll_body_id = rmj_physics_add_body(phys, &rb);
    }

    /* Connect joints: Pelvis->Spine, Spine->Head, Spine->Arms, Pelvis->Legs */
    static const u32 parents[RMJ_BONE_COUNT] = {
        0, RMJ_BONE_PELVIS, RMJ_BONE_SPINE,
        RMJ_BONE_SPINE, RMJ_BONE_SPINE,
        RMJ_BONE_PELVIS, RMJ_BONE_PELVIS
    };
    for (u32 b = 1; b < RMJ_BONE_COUNT; ++b) {
        u32 p = parents[b];
        if (!npc->bones[p].ragdoll_body_id || !npc->bones[b].ragdoll_body_id) continue;
        rmj_vec3 mid_w = rmj_v3_lerp(npc->bones[p].world_pos, npc->bones[b].world_pos, 0.5f);
        rmj_quat inv_a = {-npc->bones[p].world_rot.x, -npc->bones[p].world_rot.y, -npc->bones[p].world_rot.z, npc->bones[p].world_rot.w};
        rmj_quat inv_b = {-npc->bones[b].world_rot.x, -npc->bones[b].world_rot.y, -npc->bones[b].world_rot.z, npc->bones[b].world_rot.w};
        rmj_joint j = {
            .type = (b >= RMJ_BONE_LEG_L) ? RMJ_JOINT_HINGE : RMJ_JOINT_BALL_SOCKET,
            .body_a = npc->bones[p].ragdoll_body_id,
            .body_b = npc->bones[b].ragdoll_body_id,
            .local_anchor_a = rmj_quat_rotate(inv_a, rmj_v3_sub(mid_w, npc->bones[p].world_pos)),
            .local_anchor_b = rmj_quat_rotate(inv_b, rmj_v3_sub(mid_w, npc->bones[b].world_pos)),
            .local_axis_a = {1.0f, 0.0f, 0.0f},
            .stiffness = 0.9f,
            .disable_self_collision = true
        };
        rmj_physics_add_joint(phys, &j);
    }
}

bool rmj_npc_apply_damage(rmj_npc_world* nw, u32 npc_id, rmj_npc_bone_id bone, f32 base_damage, rmj_vec3 impulse, rmj_physics_world* phys) {
    rmj_npc* npc = rmj_npc_get(nw, npc_id);
    if (!npc || !npc->alive || bone >= RMJ_BONE_COUNT) return false;
    if (!(base_damage > 0.0f) || !isfinite(base_damage)) return false;

    f32 mult = npc->bones[bone].damage_mult;
    f32 armor_mit = 1.0f - (npc->equip.armor_rating * 0.65f);
    f32 final_dmg = base_damage * mult * armor_mit;
    npc->health = RMJ_MAX(0.0f, npc->health - final_dmg);
    npc->alertness = 1.0f;

    if (npc->health <= 0.0f) {
        npc->alive = false;
        rmj_npc_enable_ragdoll(nw, npc_id, phys);
        if (phys && npc->bones[bone].ragdoll_body_id) {
            rmj_physics_apply_impulse(phys, npc->bones[bone].ragdoll_body_id, impulse, npc->bones[bone].world_pos);
        }
        return true;
    } else if (phys && npc->capsule_body_id) {
        rmj_physics_apply_impulse(phys, npc->capsule_body_id, impulse, npc->pos);
    }
    return false;
}

static void update_perception_layer(
    rmj_npc_world* nw,
    rmj_npc* npc,
    f32 dt,
    const rmj_physics_world* phys
) {
    /* Decay existing memories */
    for (int i = 0; i < RMJ_NPC_MAX_MEMORY; ++i) {
        if (!npc->memory[i].active) continue;
        npc->memory[i].time_since_seen += dt;
        npc->memory[i].confidence -= dt * 0.08f;
        if (npc->memory[i].confidence <= 0.0f) {
            npc->memory[i].active = false;
        }
    }

    rmj_vec3 fwd = {sinf(npc->yaw_rad), 0.0f, cosf(npc->yaw_rad)};
    f32 cos_half_fov = cosf(npc->vision_fov_rad * 0.5f);
    rmj_vec3 eye = rmj_v3_add(npc->pos, rmj_v3(0.0f, 0.75f, 0.0f));

    for (u32 j = 0; j < nw->count; ++j) {
        const rmj_npc* other = &nw->npcs[j];
        if (other->id == npc->id || !other->alive) continue;

        rmj_vec3 to_other = rmj_v3_sub(other->pos, npc->pos);
        f32 dist = rmj_v3_len(to_other);
        if (dist > npc->vision_range || dist < 1e-4f) continue;

        rmj_vec3 dir = rmj_v3_scale(to_other, 1.0f / dist);
        if (rmj_v3_dot(fwd, dir) < cos_half_fov) continue;

        /* Line-of-sight occlusion raycast against static world geometry (layer 1) */
        if (phys) {
            rmj_ray los = {eye, dir, 0.1f, dist - 0.4f};
            rmj_physics_hit hit = rmj_physics_raycast(phys, los, 1, npc->capsule_body_id);
            if (hit.hit) continue;
        }

        f32 rel = rmj_npc_get_faction_relation(nw, npc->faction, other->faction);
        if (rel < -0.2f) {
            record_memory(npc, other->id, other->faction, other->pos, -rel, 1.0f);
            npc->alertness = RMJ_MIN(1.0f, npc->alertness + dt * 2.0f);
        }
    }

    npc->alertness = RMJ_MAX(0.0f, npc->alertness - dt * 0.05f);
}

static void update_cognition_layer(rmj_npc* npc, const rmj_map* map) {
    /* Find strongest active threat in memory */
    const rmj_npc_memory_slot* best_threat = NULL;
    f32 best_score = 0.0f;
    for (int i = 0; i < RMJ_NPC_MAX_MEMORY; ++i) {
        if (!npc->memory[i].active) continue;
        f32 s = npc->memory[i].threat_level * npc->memory[i].confidence;
        if (s > best_score) {
            best_score = s;
            best_threat = &npc->memory[i];
        }
    }

    if (best_threat && best_score > 0.25f) {
        npc->focused_target_id = best_threat->subject_id;
        if (npc->health < 25.0f || npc->faction == RMJ_FACTION_CIVILIAN) {
            npc->active_goal = RMJ_GOAL_FLEE;
            rmj_vec3 away = rmj_v3_norm(rmj_v3_sub(npc->pos, best_threat->last_seen_pos));
            npc->nav_target = rmj_v3_add(npc->pos, rmj_v3_scale(away, 8.0f));
        } else if (best_threat->time_since_seen < 1.5f) {
            npc->active_goal = RMJ_GOAL_ENGAGE;
            npc->nav_target = best_threat->last_seen_pos;
        } else {
            npc->active_goal = RMJ_GOAL_INVESTIGATE;
            npc->nav_target = best_threat->last_seen_pos;
        }
        return;
    }

    npc->focused_target_id = 0;

    /* Check daily schedule if map provides time_of_day */
    rmj_npc_goal sched_goal = RMJ_GOAL_PATROL;
    if (map && npc->schedule_count > 0) {
        f32 hr = fmodf(map->time_of_day_hours, 24.0f);
        if (hr < 0.0f) hr += 24.0f;
        for (u32 s = 0; s < npc->schedule_count; ++s) {
            f32 st = npc->schedule[s].start_hour;
            f32 en = npc->schedule[s].end_hour;
            bool active = (st <= en) ? (hr >= st && hr < en) : (hr >= st || hr < en);
            if (active) {
                sched_goal = npc->schedule[s].preferred_goal;
                if (sched_goal != RMJ_GOAL_PATROL) {
                    npc->nav_target = npc->schedule[s].target_pos;
                }
                break;
            }
        }
    }

    npc->active_goal = sched_goal;
    if (sched_goal == RMJ_GOAL_PATROL) {
        rmj_vec3 goal_pt = npc->patrol_to_b ? npc->patrol_b : npc->patrol_a;
        rmj_vec3 d = rmj_v3_sub(goal_pt, npc->pos);
        d.y = 0.0f;
        if (rmj_v3_len(d) < 0.8f) {
            npc->patrol_to_b = !npc->patrol_to_b;
            goal_pt = npc->patrol_to_b ? npc->patrol_b : npc->patrol_a;
        }
        npc->nav_target = goal_pt;
    }
}

void rmj_npc_world_update(
    rmj_npc_world* nw,
    f32 dt,
    rmj_vec3 viewer_pos,
    const rmj_map* map,
    rmj_physics_world* phys
) {
    if (!nw || dt <= 0.0f) return;
    u64 t0 = rmj_time_ns();

    rmj_npc_stats st;
    memset(&st, 0, sizeof(st));
    st.total_npcs = nw->count;

    for (u32 i = 0; i < nw->count; ++i) {
        rmj_npc* npc = &nw->npcs[i];

        if (!npc->alive) {
            if (npc->ragdoll_active && phys) {
                st.ragdoll_count++;
                for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
                    const rmj_rigid_body* rb = rmj_physics_get_body_const(phys, npc->bones[b].ragdoll_body_id);
                    if (rb) {
                        npc->bones[b].world_pos = rb->pos;
                        npc->bones[b].world_rot = rb->rot;
                    }
                }
                npc->pos = npc->bones[RMJ_BONE_PELVIS].world_pos;
            }
            continue;
        }
        st.alive_npcs++;

        /* Layer 0: Simulation LOD selection */
        npc->dist_to_viewer = rmj_v3_len(rmj_v3_sub(npc->pos, viewer_pos));
        rmj_npc_lod prev_lod = npc->lod;
        if (npc->dist_to_viewer < 20.0f) {
            npc->lod = RMJ_NPC_LOD0_FULL;
            st.lod0_count++;
        } else if (npc->dist_to_viewer < 45.0f) {
            npc->lod = RMJ_NPC_LOD1_REDUCED;
            st.lod1_count++;
        } else {
            npc->lod = RMJ_NPC_LOD2_MACRO;
            st.lod2_count++;
        }

        if (phys) {
            if (npc->lod == RMJ_NPC_LOD2_MACRO && prev_lod != RMJ_NPC_LOD2_MACRO && npc->capsule_body_id) {
                rmj_physics_remove_body(phys, npc->capsule_body_id);
                npc->capsule_body_id = 0;
            } else if (npc->lod != RMJ_NPC_LOD2_MACRO && !npc->capsule_body_id) {
                npc->capsule_body_id = create_npc_capsule(npc, phys);
            }
        }

        f32 ai_interval = (npc->lod == RMJ_NPC_LOD0_FULL) ? 0.0f : (npc->lod == RMJ_NPC_LOD1_REDUCED ? 0.066f : 0.5f);
        npc->ai_accum_dt += dt;
        bool run_ai = (npc->ai_accum_dt >= ai_interval);
        f32 ai_dt = run_ai ? npc->ai_accum_dt : 0.0f;
        if (run_ai) npc->ai_accum_dt = 0.0f;

        if (run_ai) {
            if (npc->lod != RMJ_NPC_LOD2_MACRO) {
                update_perception_layer(nw, npc, ai_dt, phys);
            }
            update_cognition_layer(npc, map);
        }

        /* Locomotion & Nav steering */
        rmj_vec3 to_target = rmj_v3_sub(npc->nav_target, npc->pos);
        to_target.y = 0.0f;
        f32 dist = rmj_v3_len(to_target);
        f32 speed_mult = (npc->active_goal == RMJ_GOAL_ENGAGE || npc->active_goal == RMJ_GOAL_FLEE) ? 1.45f : 1.0f;
        f32 weight_penalty = RMJ_CLAMP(1.0f - npc->equip.gear_weight_kg * 0.01f, 0.7f, 1.0f);
        f32 desired_speed = (dist > 0.35f && npc->active_goal != RMJ_GOAL_REST) ? (npc->move_speed * speed_mult * weight_penalty) : 0.0f;

        rmj_vec3 desired_vel = {0, 0, 0};
        if (desired_speed > 0.0f) {
            rmj_vec3 dir = rmj_v3_scale(to_target, 1.0f / dist);
            /* Check map nav cost ahead */
            if (map && rmj_map_sample_nav_cost(map, 0, rmj_v3_add(npc->pos, rmj_v3_scale(dir, 0.9f))) == 0) {
                dir = (rmj_vec3){-dir.z, 0.0f, dir.x}; /* Sidestep blocked cell */
            }
            desired_vel = rmj_v3_scale(dir, desired_speed);
            f32 target_yaw = atan2f(dir.x, dir.z);
            f32 dyaw = target_yaw - npc->yaw_rad;
            while (dyaw > RMJ_PI) dyaw -= 2.0f * RMJ_PI;
            while (dyaw < -RMJ_PI) dyaw += 2.0f * RMJ_PI;
            npc->yaw_rad += dyaw * RMJ_MIN(1.0f, dt * 8.0f);
        }

        if (npc->lod != RMJ_NPC_LOD2_MACRO && phys && npc->capsule_body_id) {
            rmj_rigid_body* rb = rmj_physics_get_body(phys, npc->capsule_body_id);
            if (rb) {
                rb->vel.x = desired_vel.x;
                rb->vel.z = desired_vel.z;
                rb->ang_vel = rmj_v3(0, 0, 0);
                rb->rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad);
                npc->pos = rb->pos;
                npc->vel = rb->vel;
            }
        } else {
            /* Macro LOD2 direct kinematic/statistical step */
            npc->vel = desired_vel;
            npc->pos = rmj_v3_add(npc->pos, rmj_v3_scale(desired_vel, dt));
            if (map) {
                npc->pos.y = rmj_map_sample_terrain_height(map, npc->pos.x, npc->pos.z) + 0.9f;
            }
        }

        if (npc->lod == RMJ_NPC_LOD0_FULL) {
            update_procedural_skeleton(npc, dt);
        } else if (npc->lod == RMJ_NPC_LOD1_REDUCED && run_ai) {
            update_procedural_skeleton(npc, ai_dt);
        }
    }

    st.update_time_ms = (f64)(rmj_time_ns() - t0) * 1e-6;
    nw->stats = st;
}

u32 rmj_npc_collect_render_instances(
    const rmj_npc_world* nw,
    u32 cube_mesh_id,
    u32 sphere_mesh_id,
    u32 capsule_mesh_id,
    u32 base_material_id,
    rmj_render_instance* out_instances,
    u32 max_instances
) {
    if (!nw || !out_instances || max_instances == 0) return 0;
    u32 count = 0;

    for (u32 i = 0; i < nw->count && count < max_instances; ++i) {
        const rmj_npc* npc = &nw->npcs[i];
        if (npc->lod == RMJ_NPC_LOD2_MACRO && !npc->ragdoll_active) {
            /* Macro LOD renders as a single marker capsule */
            out_instances[count++] = (rmj_render_instance){
                .mesh_id = capsule_mesh_id,
                .material_id = base_material_id,
                .transform = rmj_mat4_trs(npc->pos, rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad), rmj_v3(1.2f, 1.6f, 1.2f)),
                .tint = npc->equip.primary_tint
            };
            continue;
        }

        /* LOD0/1 or Ragdoll: render articulated skeleton bones + cloth layer */
        for (u32 b = 0; b < RMJ_BONE_COUNT && count < max_instances; ++b) {
            u32 mid = (b == RMJ_BONE_HEAD || b == RMJ_BONE_PELVIS) ? sphere_mesh_id : cube_mesh_id;
            f32 d = npc->bones[b].radius * 2.0f;
            rmj_vec3 sc = (b == RMJ_BONE_HEAD || b == RMJ_BONE_PELVIS)
                ? rmj_v3(d, d, d)
                : rmj_v3(d, npc->bones[b].length, d);
            out_instances[count++] = (rmj_render_instance){
                .mesh_id = mid,
                .material_id = base_material_id,
                .transform = rmj_mat4_trs(npc->bones[b].world_pos, npc->bones[b].world_rot, sc),
                .tint = (b == RMJ_BONE_HEAD) ? npc->equip.accent_tint : npc->equip.primary_tint
            };
        }
    }
    return count;
}

u32 rmj_npc_collect_skinned_instances(
    const rmj_npc_world* nw,
    u32 skinned_biped_mesh_id,
    u32 cube_mesh_id,
    u32 sphere_mesh_id,
    u32 capsule_mesh_id,
    u32 base_material_id,
    rmj_render_instance* out_instances,
    u32 max_instances,
    rmj_mat4* out_skin_matrices,
    u32 max_skin_matrices,
    u32* out_skin_matrix_count
) {
    if (out_skin_matrix_count) *out_skin_matrix_count = 0U;
    if (!nw || !out_instances || max_instances == 0U) return 0U;

    static const rmj_vec3 k_bind_pos[RMJ_BONE_COUNT] = {
        [RMJ_BONE_PELVIS] = { 0.00f,  0.00f, 0.0f},
        [RMJ_BONE_SPINE]  = { 0.00f,  0.38f, 0.0f},
        [RMJ_BONE_HEAD]   = { 0.00f,  0.80f, 0.0f},
        [RMJ_BONE_ARM_L]  = {-0.36f,  0.35f, 0.0f},
        [RMJ_BONE_ARM_R]  = { 0.36f,  0.35f, 0.0f},
        [RMJ_BONE_LEG_L]  = {-0.16f, -0.45f, 0.0f},
        [RMJ_BONE_LEG_R]  = { 0.16f, -0.45f, 0.0f}
    };

    u32 count = 0U;
    u32 skin_cursor = 0U;

    for (u32 i = 0; i < nw->count && count < max_instances; ++i) {
        const rmj_npc* npc = &nw->npcs[i];
        if (npc->lod == RMJ_NPC_LOD2_MACRO && !npc->ragdoll_active) {
            out_instances[count++] = (rmj_render_instance){
                .mesh_id = capsule_mesh_id,
                .material_id = base_material_id,
                .transform = rmj_mat4_trs(npc->pos, rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad), rmj_v3(1.2f, 1.6f, 1.2f)),
                .tint = npc->equip.primary_tint
            };
            continue;
        }

        if (out_skin_matrices && (skin_cursor + RMJ_BONE_COUNT) <= max_skin_matrices) {
            rmj_vec3 anchor = npc->ragdoll_active ? npc->bones[RMJ_BONE_PELVIS].world_pos : npc->pos;
            for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
                rmj_vec3 rel_pos = rmj_v3_sub(npc->bones[b].world_pos, anchor);
                rmj_mat4 pose = rmj_mat4_mul(
                    rmj_mat4_translate(rel_pos),
                    rmj_mat4_from_quat(npc->bones[b].world_rot)
                );
                rmj_mat4 inv_bind = rmj_mat4_translate(rmj_v3_scale(k_bind_pos[b], -1.0f));
                out_skin_matrices[skin_cursor + b] = rmj_mat4_mul(pose, inv_bind);
            }
            u32 target_mesh_id = (npc->resolved_scene_mesh_id > 0U)
                ? npc->resolved_scene_mesh_id
                : skinned_biped_mesh_id;
            out_instances[count++] = (rmj_render_instance){
                .mesh_id = target_mesh_id,
                .material_id = base_material_id,
                .transform = rmj_mat4_translate(anchor),
                .tint = (npc->resolved_scene_mesh_id > 0U) ? rmj_v4(1, 1, 1, 1) : npc->equip.primary_tint,
                .skin_offset = skin_cursor,
                .skin_count = RMJ_BONE_COUNT
            };
            skin_cursor += RMJ_BONE_COUNT;
        } else {
            /* Palette capacity fallback: articulated unskinned primitives */
            for (u32 b = 0; b < RMJ_BONE_COUNT && count < max_instances; ++b) {
                u32 mid = (b == RMJ_BONE_HEAD || b == RMJ_BONE_PELVIS) ? sphere_mesh_id : cube_mesh_id;
                f32 d = npc->bones[b].radius * 2.0f;
                rmj_vec3 sc = (b == RMJ_BONE_HEAD || b == RMJ_BONE_PELVIS)
                    ? rmj_v3(d, d, d)
                    : rmj_v3(d, npc->bones[b].length, d);
                out_instances[count++] = (rmj_render_instance){
                    .mesh_id = mid,
                    .material_id = base_material_id,
                    .transform = rmj_mat4_trs(npc->bones[b].world_pos, npc->bones[b].world_rot, sc),
                    .tint = (b == RMJ_BONE_HEAD) ? npc->equip.accent_tint : npc->equip.primary_tint
                };
            }
        }
    }

    if (out_skin_matrix_count) *out_skin_matrix_count = skin_cursor;
    return count;
}

u32 rmj_npc_collect_debug_lines(const rmj_npc_world* nw, rmj_debug_line* out_lines, u32 max_lines) {
    if (!nw || !out_lines || max_lines == 0) return 0;
    u32 count = 0;
    for (u32 i = 0; i < nw->count && count + 3 < max_lines; ++i) {
        const rmj_npc* npc = &nw->npcs[i];
        if (!npc->alive) continue;
        /* Vision cone rays */
        rmj_vec3 eye = rmj_v3_add(npc->pos, rmj_v3(0, 0.75f, 0));
        f32 half = npc->vision_fov_rad * 0.5f;
        rmj_vec3 left = {sinf(npc->yaw_rad - half), 0, cosf(npc->yaw_rad - half)};
        rmj_vec3 right = {sinf(npc->yaw_rad + half), 0, cosf(npc->yaw_rad + half)};
        rmj_vec4 col = npc->focused_target_id ? rmj_v4(1, 0.2f, 0.2f, 1) : rmj_v4(0.2f, 0.9f, 0.4f, 1);

        out_lines[count++] = (rmj_debug_line){eye, rmj_v3_add(eye, rmj_v3_scale(left, 4.0f)), col};
        out_lines[count++] = (rmj_debug_line){eye, rmj_v3_add(eye, rmj_v3_scale(right, 4.0f)), col};
        out_lines[count++] = (rmj_debug_line){npc->pos, npc->nav_target, rmj_v4(0.9f, 0.8f, 0.2f, 1)};
    }
    return count;
}

rmj_npc_stats rmj_npc_world_get_stats(const rmj_npc_world* nw) {
    if (!nw) {
        rmj_npc_stats empty = {0};
        return empty;
    }
    return nw->stats;
}
