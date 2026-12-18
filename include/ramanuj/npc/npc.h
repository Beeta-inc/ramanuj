#ifndef RAMANUJ_NPC_NPC_H
#define RAMANUJ_NPC_NPC_H

#include "../core/types.h"
#include "../physics/physics.h"
#include "../world/map.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Multi-Layer NPC System
 *   Layer 0: Simulation LOD (Full / Reduced / Macro)
 *   Layer 1: Character & Physics (Skeleton, Hitboxes, Cloth/Armor, Ragdoll)
 *   Layer 2: Perception & Memory (Vision cone + LoS, Hearing, Threat Memory, Factions)
 *   Layer 3: Cognition & Schedule (Utility/GOAP goals, Daily Schedule, Nav steering)
 * ============================================================================ */

typedef enum rmj_npc_lod {
    RMJ_NPC_LOD0_FULL    = 0, /* Full physics + skeleton + cloth + 60Hz AI */
    RMJ_NPC_LOD1_REDUCED = 1, /* Kinematic capsule + simplified bones + 15Hz AI */
    RMJ_NPC_LOD2_MACRO   = 2  /* Statistical/schedule position only, no physics body */
} rmj_npc_lod;

typedef enum rmj_npc_faction {
    RMJ_FACTION_NEUTRAL = 0,
    RMJ_FACTION_GUARD,
    RMJ_FACTION_RAIDER,
    RMJ_FACTION_CIVILIAN,
    RMJ_FACTION_PLAYER,
    RMJ_FACTION_COUNT
} rmj_npc_faction;

typedef enum rmj_npc_goal {
    RMJ_GOAL_IDLE = 0,
    RMJ_GOAL_PATROL,
    RMJ_GOAL_WORK,
    RMJ_GOAL_REST,
    RMJ_GOAL_INVESTIGATE,
    RMJ_GOAL_ENGAGE,
    RMJ_GOAL_FLEE
} rmj_npc_goal;

typedef enum rmj_npc_bone_id {
    RMJ_BONE_PELVIS = 0,
    RMJ_BONE_SPINE,
    RMJ_BONE_HEAD,
    RMJ_BONE_ARM_L,
    RMJ_BONE_ARM_R,
    RMJ_BONE_LEG_L,
    RMJ_BONE_LEG_R,
    RMJ_BONE_COUNT
} rmj_npc_bone_id;

typedef struct rmj_npc_bone {
    rmj_vec3 world_pos;
    rmj_quat world_rot;
    f32 radius;
    f32 length;
    f32 damage_mult;      /* Hitbox multiplier (e.g. Head = 2.5x, Torso = 1.0x, Limb = 0.7x) */
    u32 ragdoll_body_id;  /* 0 unless ragdoll is active */
} rmj_npc_bone;

typedef struct rmj_npc_equipment_layer {
    f32 armor_rating;     /* 0..1 mitigation */
    f32 gear_weight_kg;   /* Affects stamina & movement speed */
    rmj_vec3 cloth_offset;/* Velocity/wind-driven cape/cloth offset */
    rmj_vec3 cloth_vel;
    rmj_vec4 primary_tint;
    rmj_vec4 accent_tint;
} rmj_npc_equipment_layer;

#define RMJ_NPC_MAX_MEMORY 8

typedef struct rmj_npc_memory_slot {
    bool active;
    u32 subject_id;
    rmj_npc_faction subject_faction;
    rmj_vec3 last_seen_pos;
    f32 threat_level;     /* 0..1 */
    f32 confidence;       /* Decays over time when unseen */
    f32 time_since_seen;
} rmj_npc_memory_slot;

typedef struct rmj_npc_schedule_entry {
    f32 start_hour;
    f32 end_hour;
    rmj_npc_goal preferred_goal;
    rmj_vec3 target_pos;
} rmj_npc_schedule_entry;

typedef struct rmj_npc {
    u32 id;
    char name[32];
    bool alive;
    bool ragdoll_active;

    /* Transform & Locomotion */
    rmj_vec3 pos;
    rmj_vec3 vel;
    f32 yaw_rad;
    f32 move_speed;
    f32 health;
    f32 max_health;
    f32 stamina;
    f32 anim_phase;
    f32 anim_blend;

    /* Layer 0: Simulation LOD */
    rmj_npc_lod lod;
    f32 ai_accum_dt;
    f32 dist_to_viewer;

    /* Layer 1: Character, Skeleton, Hitboxes, Equipment/Cloth, Ragdoll */
    u32 capsule_body_id;
    u32 custom_mesh_id;         /* 0 = default SkinnedBiped, >0 = rmj_map custom_mesh_id */
    u32 resolved_scene_mesh_id; /* Runtime scene_meshes[] index (0 = use default) */
    rmj_npc_bone bones[RMJ_BONE_COUNT];
    rmj_npc_equipment_layer equip;

    /* Layer 2: Perception & Memory */
    rmj_npc_faction faction;
    f32 vision_range;
    f32 vision_fov_rad;
    f32 hearing_range;
    rmj_npc_memory_slot memory[RMJ_NPC_MAX_MEMORY];
    u32 focused_target_id;

    /* Layer 3: Cognition, Utility/GOAP & Schedule */
    rmj_npc_goal active_goal;
    rmj_vec3 nav_target;
    rmj_vec3 patrol_a;
    rmj_vec3 patrol_b;
    bool patrol_to_b;
    rmj_npc_schedule_entry schedule[4];
    u32 schedule_count;
    f32 alertness; /* 0..1 */
} rmj_npc;

typedef struct rmj_npc_stats {
    u32 total_npcs;
    u32 alive_npcs;
    u32 lod0_count;
    u32 lod1_count;
    u32 lod2_count;
    u32 ragdoll_count;
    f64 update_time_ms;
} rmj_npc_stats;

typedef struct rmj_npc_world rmj_npc_world;

rmj_npc_world* rmj_npc_world_create(u32 max_npcs);
void rmj_npc_world_destroy(rmj_npc_world* nw);

/* Faction relation matrix (-1.0 hostile, 0.0 neutral, +1.0 allied) */
void rmj_npc_set_faction_relation(rmj_npc_world* nw, rmj_npc_faction a, rmj_npc_faction b, f32 relation);
f32 rmj_npc_get_faction_relation(const rmj_npc_world* nw, rmj_npc_faction a, rmj_npc_faction b);

u32 rmj_npc_spawn(rmj_npc_world* nw, const rmj_map_npc_spawn* spawn, rmj_physics_world* phys);
void rmj_npc_populate_from_map(rmj_npc_world* nw, const rmj_map* map, rmj_physics_world* phys);
bool rmj_npc_remove(rmj_npc_world* nw, u32 npc_id, rmj_physics_world* phys);
void rmj_npc_clear(rmj_npc_world* nw, rmj_physics_world* phys);
void rmj_npc_sync_pose(rmj_npc* npc, rmj_physics_world* phys);
void rmj_npc_set_custom_mesh(rmj_npc_world* nw, u32 npc_id, u32 custom_mesh_id);

rmj_npc* rmj_npc_get(rmj_npc_world* nw, u32 npc_id);
u32 rmj_npc_count(const rmj_npc_world* nw);
const rmj_npc* rmj_npc_at(const rmj_npc_world* nw, u32 index);

/* Broadcast sound stimulus (footsteps, collisions, alerts) into Perception Layer */
void rmj_npc_emit_sound_event(rmj_npc_world* nw, rmj_vec3 origin, f32 loudness_radius, u32 source_id, rmj_npc_faction source_faction);

/* Damage a specific hitbox bone; triggers armor mitigation & ragdoll on lethal hit */
bool rmj_npc_apply_damage(rmj_npc_world* nw, u32 npc_id, rmj_npc_bone_id bone, f32 base_damage, rmj_vec3 impulse, rmj_physics_world* phys);

/* Trigger or recover ragdoll physics layer */
void rmj_npc_enable_ragdoll(rmj_npc_world* nw, u32 npc_id, rmj_physics_world* phys);

/* Multi-layer tick: updates LODs -> Perception/Memory -> Cognition/Schedule -> Locomotion/Skeleton/Cloth */
void rmj_npc_world_update(
    rmj_npc_world* nw,
    f32 dt,
    rmj_vec3 viewer_pos,
    const rmj_map* map,
    rmj_physics_world* phys
);

/* Collect debug lines (skeleton, vision cones, nav targets) and render instances for NPCs */
u32 rmj_npc_collect_render_instances(
    const rmj_npc_world* nw,
    u32 cube_mesh_id,
    u32 sphere_mesh_id,
    u32 capsule_mesh_id,
    u32 base_material_id,
    rmj_render_instance* out_instances,
    u32 max_instances
);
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
);
u32 rmj_npc_collect_debug_lines(
    const rmj_npc_world* nw,
    rmj_debug_line* out_lines,
    u32 max_lines
);

rmj_npc_stats rmj_npc_world_get_stats(const rmj_npc_world* nw);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_NPC_NPC_H */
