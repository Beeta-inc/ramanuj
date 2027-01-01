#include "ramanuj/core/log.h"
#include "ramanuj/physics/physics.h"
#include "ramanuj/runtime/runtime.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static rmj_physics_world* create_default_world(bool zero_g) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.zero_gravity = zero_g;
    wd.max_bodies = 128U;
    wd.max_vehicles = 8U;
    rmj_physics_world* w = NULL;
    if (!rmj_result_is_ok(rmj_physics_create(&wd, &w))) return NULL;
    return w;
}

/* Scenario 1: Dynamic body falls onto heightfield terrain and settles asleep. */
static int test_scenario1_fall_onto_terrain_and_sleep(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* 16x16 flat-with-gentle-hill heightfield centered near origin */
    rmj_f32 heights[16 * 16];
    for (int z = 0; z < 16; ++z) {
        for (int x = 0; x < 16; ++x) {
            heights[z * 16 + x] = 0.5f;
        }
    }
    rmj_phys_body_desc td = RMJ_DESC_INIT(rmj_phys_body_desc);
    td.type = RMJ_PHYS_BODY_STATIC;
    td.position = rmj_v3(-8.0f, 0.0f, -8.0f);
    td.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    td.shape.leaf.data.heightfield.heights = heights;
    td.shape.leaf.data.heightfield.width = 16U;
    td.shape.leaf.data.heightfield.depth = 16U;
    td.shape.leaf.data.heightfield.cell_size_x = 1.0f;
    td.shape.leaf.data.heightfield.cell_size_z = 1.0f;
    td.shape.leaf.data.heightfield.height_scale = 1.0f;
    rmj_phys_body_h terrain;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &td, &terrain)));

    rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
    sd.type = RMJ_PHYS_BODY_DYNAMIC;
    sd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    sd.shape.leaf.data.sphere.radius = 0.5f;
    sd.position = rmj_v3(0.0f, 4.0f, 0.0f);
    sd.mass = 2.0f;
    sd.restitution = 0.1f;
    sd.allow_sleep = true;
    rmj_phys_body_h ball;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &ball)));

    bool saw_enter = false;
    bool saw_stay = false;
    bool saw_exit_after_sleep = false;
    bool ever_slept = false;
    const rmj_f32 dt = 1.0f / 60.0f;
    for (int i = 0; i < 300; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, dt)));
        const rmj_phys_contact_event* evs = NULL;
        rmj_u32 ec = rmj_physics_get_contact_events(w, &evs);
        for (rmj_u32 e = 0U; e < ec; ++e) {
            if (evs[e].phase == RMJ_PHYS_CONTACT_ENTER) saw_enter = true;
            if (evs[e].phase == RMJ_PHYS_CONTACT_STAY) saw_stay = true;
            if (ever_slept && evs[e].phase == RMJ_PHYS_CONTACT_EXIT) saw_exit_after_sleep = true;
        }
        rmj_phys_body_state st;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, ball, &st)));
        if (st.sleeping) ever_slept = true;
    }

    rmj_phys_body_state final_st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, ball, &final_st)));
    ASSERT_TRUE(saw_enter && saw_stay);
    ASSERT_TRUE(final_st.sleeping);
    ASSERT_TRUE(!saw_exit_after_sleep);
    /* Terrain height 0.5 + sphere radius 0.5 => resting y ~ 1.0 */
    ASSERT_TRUE(fabsf(final_st.position.y - 1.0f) < 0.05f);

    /* Wake on impulse */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_impulse(w, ball, rmj_v3(0.0f, 10.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, ball, &final_st)));
    ASSERT_TRUE(!final_st.sleeping);

    rmj_physics_destroy(w);
    return 0;
}

/* Scenario 2: High-speed collision with CCD enabled must not tunnel thin wall. */
static int test_scenario2_ccd_no_tunnel(void) {
    rmj_physics_world* w = create_default_world(true);
    ASSERT_TRUE(w != NULL);

    rmj_phys_body_desc wall_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    wall_d.type = RMJ_PHYS_BODY_STATIC;
    wall_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    wall_d.shape.leaf.data.box.half_extents = rmj_v3(0.1f, 5.0f, 5.0f);
    wall_d.position = rmj_v3(5.0f, 0.0f, 0.0f);
    wall_d.restitution = 0.2f;
    rmj_phys_body_h wall;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &wall_d, &wall)));

    rmj_phys_body_desc proj_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    proj_d.type = RMJ_PHYS_BODY_DYNAMIC;
    proj_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    proj_d.shape.leaf.data.sphere.radius = 0.2f;
    proj_d.position = rmj_v3(0.0f, 0.0f, 0.0f);
    proj_d.linear_velocity = rmj_v3(120.0f, 0.0f, 0.0f); /* 2.0m per 1/60s tick vs 0.2m wall */
    proj_d.mass = 1.0f;
    proj_d.restitution = 0.2f;
    proj_d.enable_ccd = true;
    rmj_phys_body_h proj;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &proj_d, &proj)));

    rmj_u32 total_ccd = 0U;
    for (int i = 0; i < 15; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_physics_stats stats;
        rmj_physics_get_stats(w, &stats);
        total_ccd += stats.ccd_substeps;
    }

    rmj_phys_body_state st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, proj, &st)));
    ASSERT_TRUE(total_ccd > 0U);
    ASSERT_TRUE(st.position.x < 4.95f); /* Never tunneled past wall center at x=5.0 */
    ASSERT_TRUE(st.linear_velocity.x <= 0.0f); /* Stopped or bounced back */

    rmj_physics_destroy(w);
    return 0;
}

/* Scenario 3: Suspension vehicle drives across uneven heightfield terrain. */
static int test_scenario3_vehicle_uneven_terrain(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    rmj_f32 heights[32 * 64];
    for (int z = 0; z < 64; ++z) {
        for (int x = 0; x < 32; ++x) {
            /* Gentle rolling bumps along Z driving direction */
            heights[z * 32 + x] = 0.35f * sinf((rmj_f32)z * 0.25f);
        }
    }
    rmj_phys_body_desc td = RMJ_DESC_INIT(rmj_phys_body_desc);
    td.type = RMJ_PHYS_BODY_STATIC;
    td.position = rmj_v3(-16.0f, 0.0f, -48.0f);
    td.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    td.shape.leaf.data.heightfield.heights = heights;
    td.shape.leaf.data.heightfield.width = 32U;
    td.shape.leaf.data.heightfield.depth = 64U;
    td.shape.leaf.data.heightfield.cell_size_x = 1.0f;
    td.shape.leaf.data.heightfield.cell_size_z = 1.0f;
    td.shape.leaf.data.heightfield.height_scale = 1.0f;
    rmj_phys_body_h terrain;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &td, &terrain)));

    rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
    cd.type = RMJ_PHYS_BODY_DYNAMIC;
    cd.shape.type = RMJ_PHYS_SHAPE_BOX;
    cd.shape.leaf.data.box.half_extents = rmj_v3(0.9f, 0.45f, 2.0f);
    cd.position = rmj_v3(0.0f, 1.5f, 0.0f);
    cd.mass = 1200.0f;
    cd.linear_damping = 0.15f;
    cd.angular_damping = 0.4f;
    rmj_phys_body_h chassis;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &cd, &chassis)));

    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = chassis;
    vd.wheel_count = 4U;
    rmj_vec3 hps[4] = {
        { -0.95f, -0.2f, -1.4f }, { 0.95f, -0.2f, -1.4f },
        { -0.95f, -0.2f,  1.4f }, { 0.95f, -0.2f,  1.4f }
    };
    for (int i = 0; i < 4; ++i) {
        vd.wheels[i].hardpoint_local = hps[i];
        vd.wheels[i].rest_length = 0.65f;
        vd.wheels[i].wheel_radius = 0.35f;
        vd.wheels[i].suspension_stiffness = 22000.0f;
        vd.wheels[i].suspension_damping = 3800.0f;
        vd.wheels[i].max_force = 35000.0f;
        vd.wheels[i].tire_grip = 1.5f;
        vd.wheels[i].driven = true;
        vd.wheels[i].steerable = (i < 2);
    }
    rmj_phys_vehicle_h veh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &veh)));

    rmj_phys_vehicle_input vin = { 0.8f, 0.0f, 0.0f, 6500.0f, 8000.0f, 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, veh, &vin)));

    rmj_u32 grounded_ticks = 0U;
    for (int i = 0; i < 240; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_wheel_state ws;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, veh, 0U, &ws)));
        if (ws.grounded) grounded_ticks++;
    }

    rmj_phys_body_state st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, chassis, &st)));
    rmj_vec3 up = rmj_quat_rotate_v3(st.rotation, rmj_v3(0.0f, 1.0f, 0.0f));
    ASSERT_TRUE(grounded_ticks > 120U);
    ASSERT_TRUE(st.position.z < -8.0f); /* Drove substantially forward (-Z) over bumps */
    ASSERT_TRUE(st.position.y > 0.0f && st.position.y < 4.0f);
    ASSERT_TRUE(up.y > 0.7f); /* Remained upright */

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_destroy(w, veh)));
    rmj_physics_destroy(w);
    return 0;
}

/* Scenario 4: Character capsule traverses slope, climbs step, stops at steep wall. */
static int test_scenario4_character_slope_and_steps(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* Floor plane y=0 */
    rmj_phys_body_desc fl = RMJ_DESC_INIT(rmj_phys_body_desc);
    fl.type = RMJ_PHYS_BODY_STATIC;
    fl.shape.type = RMJ_PHYS_SHAPE_PLANE;
    fl.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    fl.shape.leaf.data.plane.distance = 0.0f;
    rmj_phys_body_h floor_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &fl, &floor_b)));

    /* Climbable step: height 0.25m (center y=0.125, he.y=0.125), x in [2, 6] */
    rmj_phys_body_desc step_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    step_d.type = RMJ_PHYS_BODY_STATIC;
    step_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    step_d.shape.leaf.data.box.half_extents = rmj_v3(2.0f, 0.125f, 4.0f);
    step_d.position = rmj_v3(4.0f, 0.125f, 0.0f);
    rmj_phys_body_h step_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &step_d, &step_b)));

    /* Too-tall wall/step: height 1.2m at x in [6.5, 8.5] */
    rmj_phys_body_desc wall_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    wall_d.type = RMJ_PHYS_BODY_STATIC;
    wall_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    wall_d.shape.leaf.data.box.half_extents = rmj_v3(1.0f, 0.6f, 4.0f);
    wall_d.position = rmj_v3(7.5f, 0.6f, 0.0f);
    rmj_phys_body_h wall_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &wall_d, &wall_b)));

    /* Character capsule (radius=0.35, half_height=0.55 => foot offset 0.90m) */
    rmj_phys_body_desc ch_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    ch_d.type = RMJ_PHYS_BODY_KINEMATIC;
    ch_d.shape.type = RMJ_PHYS_SHAPE_CAPSULE;
    ch_d.shape.leaf.data.capsule.radius = 0.35f;
    ch_d.shape.leaf.data.capsule.half_height = 0.55f;
    ch_d.position = rmj_v3(0.0f, 0.90f, 0.0f);
    ch_d.lock_rotation = true;
    rmj_phys_body_h ch;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ch_d, &ch)));

    rmj_phys_character_desc ccfg = { 45.0f, 0.35f, 0.02f };
    bool stepped = false;
    bool hit_tall_wall = false;
    rmj_phys_character_move_result mr;
    for (int i = 0; i < 120; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_character_move(
            w, ch, &ccfg, rmj_v3(5.0f, -1.0f, 0.0f), 1.0f / 60.0f, &mr)));
        if (mr.stepped_up) stepped = true;
        if (mr.hit_wall && mr.final_position.x > 5.5f) hit_tall_wall = true;
    }
    ASSERT_TRUE(stepped);
    ASSERT_TRUE(hit_tall_wall);
    ASSERT_TRUE(mr.final_position.x > 5.5f && mr.final_position.x < 6.4f);
    ASSERT_TRUE(fabsf(mr.final_position.y - (0.25f + 0.90f)) < 0.08f);

    /* Walkable 25-degree ramp in a separate lane (z = 12) */
    rmj_phys_body_desc ramp_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    ramp_d.type = RMJ_PHYS_BODY_STATIC;
    ramp_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    ramp_d.shape.leaf.data.box.half_extents = rmj_v3(3.0f, 0.1f, 2.0f);
    ramp_d.position = rmj_v3(3.5f, 1.1f, 12.0f);
    ramp_d.rotation = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), 25.0f * RMJ_DEG2RAD);
    rmj_phys_body_h ramp_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ramp_d, &ramp_b)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, ch, rmj_v3(0.5f, 0.90f, 12.0f), rmj_quat_id())));
    for (int i = 0; i < 90; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_character_move(
            w, ch, &ccfg, rmj_v3(3.0f, -1.5f, 0.0f), 1.0f / 60.0f, &mr)));
    }
    ASSERT_TRUE(mr.grounded);
    ASSERT_TRUE(mr.final_position.x > 3.5f);
    ASSERT_TRUE(mr.final_position.y > 1.8f); /* Clearly ascended the 25-degree slope */

    /* Reject NaN shape descriptor */
    rmj_phys_body_desc nan_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    nan_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    nan_d.shape.leaf.data.box.half_extents = rmj_v3(NAN, 1.0f, 1.0f);
    rmj_phys_body_h nan_b;
    ASSERT_TRUE(rmj_physics_body_create(w, &nan_d, &nan_b) == RMJ_ERR_INVALID_ARG);

    rmj_physics_destroy(w);
    return 0;
}

typedef struct phys_rt_ctx {
    rmj_physics_world* phys;
} phys_rt_ctx;

static void sys_physics_step(rmj_runtime* rt, rmj_f32 dt, void* user_data) {
    phys_rt_ctx* ctx = (phys_rt_ctx*)user_data;
    (void)rmj_physics_sync_static_from_ecs(ctx->phys, rmj_runtime_ecs(rt));
    (void)rmj_physics_step(ctx->phys, dt);
}

static void sys_physics_sync(rmj_runtime* rt, rmj_f32 dt, void* user_data) {
    (void)dt;
    phys_rt_ctx* ctx = (phys_rt_ctx*)user_data;
    (void)rmj_physics_sync_to_ecs(ctx->phys, rmj_runtime_ecs(rt));
}

static int test_queries_layers_triggers_and_ecs_sync(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* Layer mask filtering + trigger volume */
    const rmj_u32 LAYER_A = 1U << 1;
    const rmj_u32 LAYER_B = 1U << 2;

    rmj_phys_body_desc trig_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    trig_d.type = RMJ_PHYS_BODY_STATIC;
    trig_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    trig_d.shape.leaf.data.sphere.radius = 2.0f;
    trig_d.is_trigger = true;
    trig_d.layer = LAYER_A;
    trig_d.mask = LAYER_A;
    rmj_phys_body_h trig;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &trig_d, &trig)));

    rmj_phys_body_desc b1_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    b1_d.type = RMJ_PHYS_BODY_DYNAMIC;
    b1_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    b1_d.shape.leaf.data.sphere.radius = 0.5f;
    b1_d.layer = LAYER_A;
    b1_d.mask = LAYER_A;
    rmj_phys_body_h b1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b1_d, &b1)));

    rmj_phys_body_desc b2_d = b1_d;
    b2_d.layer = LAYER_B;
    b2_d.mask = LAYER_B;
    rmj_phys_body_h b2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b2_d, &b2)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    const rmj_phys_contact_event* evs = NULL;
    rmj_u32 ec = rmj_physics_get_contact_events(w, &evs);
    ASSERT_TRUE(ec == 1U && evs[0].is_trigger && evs[0].phase == RMJ_PHYS_CONTACT_ENTER);

    /* Overlap sphere filters by layer */
    rmj_phys_body_h hits[8];
    rmj_u32 found = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_overlap_sphere(w, rmj_v3(0.0f, 0.0f, 0.0f), 1.0f, LAYER_B, hits, 8U, &found)));
    ASSERT_TRUE(found == 1U && rmj_handle_eq(hits[0].handle, b2.handle));

    /* Triangle mesh raycast */
    rmj_vec3 tv[3] = { { -1.0f, 5.0f, -1.0f }, { 1.0f, 5.0f, -1.0f }, { 0.0f, 5.0f, 1.0f } };
    rmj_u32 ti[3] = { 0U, 2U, 1U };
    rmj_phys_body_desc tm_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    tm_d.type = RMJ_PHYS_BODY_STATIC;
    tm_d.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
    tm_d.shape.leaf.data.trimesh.vertices = tv;
    tm_d.shape.leaf.data.trimesh.vertex_count = 3U;
    tm_d.shape.leaf.data.trimesh.indices = ti;
    tm_d.shape.leaf.data.trimesh.index_count = 3U;
    tm_d.layer = LAYER_A;
    rmj_phys_body_h tm;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &tm_d, &tm)));

    rmj_phys_ray_hit rhit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(w, rmj_v3(0.0f, 10.0f, 0.0f), rmj_v3(0.0f, -1.0f, 0.0f),
                                                     20.0f, LAYER_A, RMJ_PHYS_BODY_INVALID, &rhit)));
    ASSERT_TRUE(rhit.hit && fabsf(rhit.distance - 5.0f) < 1e-4f);

    /* Stale handle rejected after destroy */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, b2)));
    ASSERT_TRUE(rmj_physics_body_validate(w, b2) == RMJ_ERR_STALE_HANDLE);

    /* Runtime + ECS parent/child sync verification */
    rmj_runtime* rt = NULL;
    rmj_runtime_desc rd = RMJ_DESC_INIT(rmj_runtime_desc);
    rd.headless = true;
    rd.worker_count = 1U;
    rd.fixed_dt = 1.0f / 60.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&rd, &rt)));

    rmj_ecs_world* ecs = rmj_runtime_ecs(rt);
    rmj_comp_id tid = RMJ_COMP_INVALID, hid = RMJ_COMP_INVALID, pid = RMJ_COMP_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, &tid, &hid)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_physics_component(ecs, &pid)));

    rmj_entity parent_e, child_e;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &parent_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &child_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, parent_e, rmj_transform_id())));
    rmj_transform child_tr = rmj_transform_id();
    child_tr.pos = rmj_v3(0.0f, 1.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, child_e, child_tr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(ecs, child_e, parent_e)));

    rmj_comp_physics_body pb = { b1, RMJ_PHYS_BODY_DYNAMIC, true };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ecs, parent_e, pid, &pb)));

    phys_rt_ctx ctx = { w };
    rmj_system_desc s1 = RMJ_DESC_INIT(rmj_system_desc);
    s1.name = "physics_step"; s1.phase = RMJ_SIM_PHASE_PHYSICS; s1.fn = sys_physics_step; s1.user_data = &ctx;
    rmj_system_desc s2 = RMJ_DESC_INIT(rmj_system_desc);
    s2.name = "physics_sync"; s2.phase = RMJ_SIM_PHASE_TRANSFORM_SYNC; s2.fn = sys_physics_sync; s2.user_data = &ctx;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s2)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(rt, 0.1f)));
    const rmj_comp_transform* p_out = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, parent_e, tid);
    const rmj_comp_transform* c_out = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, child_e, tid);
    ASSERT_TRUE(p_out && c_out);
    /* Parent fell under gravity; child world Y must remain exactly parent Y + 1.0 */
    ASSERT_TRUE(p_out->world.m[13] < -0.01f);
    ASSERT_TRUE(fabsf((c_out->world.m[13] - p_out->world.m[13]) - 1.0f) < 1e-4f);

    rmj_runtime_destroy(rt);
    rmj_physics_destroy(w);
    return 0;
}

static int test_wave1c_solver_and_narrowphase(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* Ground plane */
    rmj_phys_body_desc fl = RMJ_DESC_INIT(rmj_phys_body_desc);
    fl.type = RMJ_PHYS_BODY_STATIC;
    fl.shape.type = RMJ_PHYS_SHAPE_PLANE;
    fl.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    fl.shape.leaf.data.plane.distance = 0.0f;
    rmj_phys_body_h floor_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &fl, &floor_b)));

    /* 3-box vertical stack tests Sutherland-Hodgman 4-pt manifold + accumulated SI + warm starting */
    rmj_phys_body_h boxes[3];
    for (int i = 0; i < 3; ++i) {
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC;
        bd.shape.type = RMJ_PHYS_SHAPE_BOX;
        bd.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
        bd.position = rmj_v3(0.0f, 0.5f + (rmj_f32)i * 1.02f, 0.0f);
        bd.mass = 2.0f;
        bd.friction = 0.7f;
        bd.restitution = 0.0f;
        bd.allow_sleep = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &boxes[i])));
    }

    bool saw_positive_impulse = false;
    for (int s = 0; s < 300; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        const rmj_phys_contact_event* evs = NULL;
        rmj_u32 ec = rmj_physics_get_contact_events(w, &evs);
        for (rmj_u32 e = 0U; e < ec; ++e) {
            if (!evs[e].is_trigger && evs[e].normal_impulse > 0.05f) {
                saw_positive_impulse = true;
            }
        }
    }
    ASSERT_TRUE(saw_positive_impulse);
    rmj_phys_body_state b0, b1, b2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, boxes[0], &b0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, boxes[1], &b1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, boxes[2], &b2)));
    ASSERT_TRUE(fabsf(b0.position.y - 0.5f) < 0.06f);
    ASSERT_TRUE(fabsf(b1.position.y - 1.5f) < 0.08f);
    ASSERT_TRUE(fabsf(b2.position.y - 2.5f) < 0.12f);
    ASSERT_TRUE(fabsf(b2.position.x) < 0.15f && fabsf(b2.position.z) < 0.15f);

    /* Convex hull GJK/EPA collision against static trimesh floor at x=20 */
    rmj_vec3 tv[4] = {
        { 15.0f, 0.0f, -5.0f }, { 25.0f, 0.0f, -5.0f },
        { 25.0f, 0.0f,  5.0f }, { 15.0f, 0.0f,  5.0f }
    };
    rmj_u32 ti[6] = { 0U, 2U, 1U, 0U, 3U, 2U };
    rmj_phys_body_desc tm_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    tm_d.type = RMJ_PHYS_BODY_STATIC;
    tm_d.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
    tm_d.shape.leaf.data.trimesh.vertices = tv;
    tm_d.shape.leaf.data.trimesh.vertex_count = 4U;
    tm_d.shape.leaf.data.trimesh.indices = ti;
    tm_d.shape.leaf.data.trimesh.index_count = 6U;
    rmj_phys_body_h tm_floor;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &tm_d, &tm_floor)));

    rmj_vec3 cv_pts[8] = {
        { -0.4f, -0.4f, -0.4f }, { 0.4f, -0.4f, -0.4f }, { -0.4f, 0.4f, -0.4f }, { 0.4f, 0.4f, -0.4f },
        { -0.4f, -0.4f,  0.4f }, { 0.4f, -0.4f,  0.4f }, { -0.4f, 0.4f,  0.4f }, { 0.4f, 0.4f,  0.4f }
    };
    rmj_phys_body_desc cv_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    cv_d.type = RMJ_PHYS_BODY_DYNAMIC;
    cv_d.shape.type = RMJ_PHYS_SHAPE_CONVEX_HULL;
    cv_d.shape.leaf.data.convex.points = cv_pts;
    cv_d.shape.leaf.data.convex.point_count = 8U;
    cv_d.position = rmj_v3(20.0f, 1.5f, 0.0f);
    cv_d.mass = 1.0f;
    rmj_phys_body_h cv_body;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &cv_d, &cv_body)));
    for (int s = 0; s < 120; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_phys_body_state cv_st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, cv_body, &cv_st)));
    ASSERT_TRUE(fabsf(cv_st.position.y - 0.4f) < 0.08f);

    /* Exact 2D DDA heightfield raycast (vertical & angled) */
    rmj_f32 hf_h[4 * 4];
    for (int i = 0; i < 16; ++i) hf_h[i] = 2.0f;
    rmj_phys_body_desc hfd = RMJ_DESC_INIT(rmj_phys_body_desc);
    hfd.type = RMJ_PHYS_BODY_STATIC;
    hfd.position = rmj_v3(50.0f, 0.0f, 50.0f);
    hfd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    hfd.shape.leaf.data.heightfield.heights = hf_h;
    hfd.shape.leaf.data.heightfield.width = 4U;
    hfd.shape.leaf.data.heightfield.depth = 4U;
    hfd.shape.leaf.data.heightfield.cell_size_x = 1.0f;
    hfd.shape.leaf.data.heightfield.cell_size_z = 1.0f;
    hfd.shape.leaf.data.heightfield.height_scale = 1.0f;
    rmj_phys_body_h hfb;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hfd, &hfb)));
    rmj_phys_ray_hit rhit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(w, rmj_v3(51.5f, 10.0f, 51.5f),
                                                     rmj_v3(0.0f, -1.0f, 0.0f), 20.0f, 0U,
                                                     RMJ_PHYS_BODY_INVALID, &rhit)));
    ASSERT_TRUE(rhit.hit && fabsf(rhit.distance - 8.0f) < 1e-3f);

    /* Vehicle auto-detaches when chassis destroyed */
    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = boxes[0];
    vd.wheel_count = 1U;
    vd.wheels[0].hardpoint_local = rmj_v3(0.0f, 0.0f, 0.0f);
    vd.wheels[0].rest_length = 0.5f;
    vd.wheels[0].wheel_radius = 0.3f;
    vd.wheels[0].suspension_stiffness = 1000.0f;
    vd.wheels[0].suspension_damping = 100.0f;
    rmj_phys_vehicle_h vh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, boxes[0])));
    ASSERT_TRUE(rmj_physics_vehicle_destroy(w, vh) == RMJ_ERR_STALE_HANDLE);

    /* NaN rejection on setters */
    ASSERT_TRUE(rmj_physics_body_add_force(w, boxes[1], rmj_v3(NAN, 0.0f, 0.0f)) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_physics_body_set_pose(w, boxes[1], rmj_v3(0.0f, INFINITY, 0.0f), rmj_quat_id()) == RMJ_ERR_INVALID_ARG);

    rmj_physics_destroy(w);
    return 0;
}

static int test_wave2b_bvh_and_joints(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* 1. Distance joint pendulum maintains exact length under gravity */
    rmj_phys_body_desc anchor_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    anchor_d.type = RMJ_PHYS_BODY_STATIC;
    anchor_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    anchor_d.shape.leaf.data.sphere.radius = 0.2f;
    anchor_d.position = rmj_v3(0.0f, 10.0f, 0.0f);
    rmj_phys_body_h anchor, bob;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &anchor_d, &anchor)));

    rmj_phys_body_desc bob_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    bob_d.type = RMJ_PHYS_BODY_DYNAMIC;
    bob_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    bob_d.shape.leaf.data.sphere.radius = 0.3f;
    bob_d.position = rmj_v3(2.0f, 10.0f, 0.0f);
    bob_d.mass = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bob_d, &bob)));

    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_DISTANCE;
    jd.body_a = anchor;
    jd.body_b = bob;
    jd.distance = -1.0f; /* capture initial 2.0m distance */
    jd.stiffness = 0.25f;
    rmj_phys_joint_h jh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));

    for (int i = 0; i < 180; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_phys_body_state bst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bob, &bst)));
    rmj_f32 dist = rmj_v3_len(rmj_v3_sub(bst.position, rmj_v3(0.0f, 10.0f, 0.0f)));
    ASSERT_TRUE(fabsf(dist - 2.0f) < 0.08f);
    ASSERT_TRUE(bst.position.y < 10.0f);

    /* Ball-socket joint auto-detach on body destroy */
    rmj_phys_body_desc b2_d = bob_d;
    b2_d.position = rmj_v3(0.0f, 7.0f, 0.0f);
    rmj_phys_body_h b2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b2_d, &b2)));
    rmj_phys_joint_desc bsd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    bsd.type = RMJ_PHYS_JOINT_BALL_SOCKET;
    bsd.body_a = bob;
    bsd.body_b = b2;
    bsd.local_anchor_a = rmj_v3(0.0f, -0.5f, 0.0f);
    bsd.local_anchor_b = rmj_v3(0.0f, 0.5f, 0.0f);
    rmj_phys_joint_h bsh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &bsd, &bsh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, b2)));
    ASSERT_TRUE(rmj_physics_joint_destroy(w, bsh) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_destroy(w, jh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, bob)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, anchor)));

    /* 2. Static TriMesh BVH (512 triangles in 16x16 grid) raycast */
    rmj_vec3 verts[17 * 17];
    rmj_u32 indices[16 * 16 * 6];
    for (rmj_u32 z = 0; z <= 16; ++z) {
        for (rmj_u32 x = 0; x <= 16; ++x) {
            verts[z * 17 + x] = rmj_v3((rmj_f32)x - 8.0f, 0.0f, (rmj_f32)z - 8.0f);
        }
    }
    rmj_u32 ic = 0U;
    for (rmj_u32 z = 0; z < 16; ++z) {
        for (rmj_u32 x = 0; x < 16; ++x) {
            rmj_u32 i0 = z * 17 + x, i1 = i0 + 1, i2 = i0 + 17, i3 = i2 + 1;
            indices[ic++] = i0; indices[ic++] = i2; indices[ic++] = i1;
            indices[ic++] = i1; indices[ic++] = i2; indices[ic++] = i3;
        }
    }
    rmj_phys_body_desc tm_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    tm_d.type = RMJ_PHYS_BODY_STATIC;
    tm_d.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
    tm_d.shape.leaf.data.trimesh.vertices = verts;
    tm_d.shape.leaf.data.trimesh.vertex_count = 17 * 17;
    tm_d.shape.leaf.data.trimesh.indices = indices;
    tm_d.shape.leaf.data.trimesh.index_count = ic;
    rmj_phys_body_h tm;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &tm_d, &tm)));

    rmj_phys_ray_hit hit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        w, rmj_v3(2.25f, 5.0f, -1.5f), rmj_v3(0.0f, -1.0f, 0.0f), 20.0f, 0U, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && fabsf(hit.distance - 5.0f) < 0.01f && hit.normal.y > 0.99f);

    /* 3. Split DBVT broadphase prunes distant dynamic bodies (0 narrowphase pairs!) */
    for (int k = 0; k < 64; ++k) {
        rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
        sd.type = RMJ_PHYS_BODY_DYNAMIC;
        sd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        sd.shape.leaf.data.sphere.radius = 0.5f;
        sd.position = rmj_v3((rmj_f32)(k * 10 + 100), 10.0f, 0.0f);
        rmj_phys_body_h sh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &sh)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_physics_stats st;
    rmj_physics_get_stats(w, &st);
    ASSERT_TRUE(st.broadphase_pairs == 0U);

    rmj_physics_destroy(w);
    return 0;
}

static int test_v2_joints_ragdoll_and_destruction(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* 1. HINGE joint with angular limits [-0.5, +0.5] and reversible angular motor */
    rmj_phys_body_desc post_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    post_d.type = RMJ_PHYS_BODY_STATIC;
    post_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    post_d.shape.leaf.data.box.half_extents = rmj_v3(0.2f, 1.0f, 0.2f);
    post_d.position = rmj_v3(0.0f, 5.0f, 0.0f);
    rmj_phys_body_h post, door;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &post_d, &post)));

    rmj_phys_body_desc door_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    door_d.type = RMJ_PHYS_BODY_DYNAMIC;
    door_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    door_d.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 1.0f, 0.05f);
    door_d.position = rmj_v3(0.7f, 5.0f, 0.0f);
    door_d.mass = 2.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &door_d, &door)));

    rmj_phys_joint_desc hd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    hd.type = RMJ_PHYS_JOINT_HINGE;
    hd.body_a = post;
    hd.body_b = door;
    hd.local_anchor_a = rmj_v3(0.2f, 0.0f, 0.0f);
    hd.local_anchor_b = rmj_v3(-0.5f, 0.0f, 0.0f);
    hd.local_axis_a = rmj_v3(0.0f, 1.0f, 0.0f);
    hd.enable_limits = true;
    hd.min_angle_rad = 0.5f;
    hd.max_angle_rad = -0.5f; /* invalid */
    rmj_phys_joint_h hinge;
    ASSERT_TRUE(rmj_physics_joint_create(w, &hd, &hinge) == RMJ_ERR_INVALID_ARG);

    hd.min_angle_rad = -0.5f;
    hd.max_angle_rad = 0.5f;
    hd.enable_motor = true;
    hd.motor_target_vel = 3.0f;
    hd.max_motor_torque = 50.0f;
    hd.stiffness = 0.3f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &hd, &hinge)));

    for (int i = 0; i < 90; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_phys_joint_state jst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, hinge, &jst)));
    ASSERT_TRUE(jst.active && !jst.broken);
    ASSERT_TRUE(jst.angle_rad > 0.35f && jst.angle_rad < 0.62f);

    /* Reverse motor drives door to lower limit */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_set_motor(w, hinge, true, -3.0f, 50.0f)));
    for (int i = 0; i < 120; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, hinge, &jst)));
    ASSERT_TRUE(jst.angle_rad < -0.35f && jst.angle_rad > -0.62f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_destroy(w, hinge)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, door)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, post)));

    /* 2. CONE_TWIST + HINGE ragdoll arm chain under gravity & lateral impulse */
    rmj_phys_body_desc limb_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    limb_d.type = RMJ_PHYS_BODY_STATIC;
    limb_d.shape.type = RMJ_PHYS_SHAPE_CAPSULE;
    limb_d.shape.leaf.data.capsule.radius = 0.15f;
    limb_d.shape.leaf.data.capsule.half_height = 0.3f;
    limb_d.position = rmj_v3(0.0f, 8.0f, 0.0f);
    rmj_phys_body_h torso, upper, fore;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &limb_d, &torso)));
    limb_d.type = RMJ_PHYS_BODY_DYNAMIC;
    limb_d.mass = 3.0f;
    limb_d.position = rmj_v3(0.0f, 7.1f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &limb_d, &upper)));
    limb_d.mass = 2.0f;
    limb_d.position = rmj_v3(0.0f, 6.2f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &limb_d, &fore)));

    rmj_phys_joint_desc ct = RMJ_DESC_INIT(rmj_phys_joint_desc);
    ct.type = RMJ_PHYS_JOINT_CONE_TWIST;
    ct.body_a = torso;
    ct.body_b = upper;
    ct.local_anchor_a = rmj_v3(0.0f, -0.45f, 0.0f);
    ct.local_anchor_b = rmj_v3(0.0f,  0.45f, 0.0f);
    ct.local_axis_a = rmj_v3(0.0f, -1.0f, 0.0f);
    ct.enable_limits = true;
    ct.swing_limit_rad = 0.6f;
    ct.twist_limit_rad = 0.4f;
    rmj_phys_joint_h shoulder, elbow;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &ct, &shoulder)));

    rmj_phys_joint_desc el = RMJ_DESC_INIT(rmj_phys_joint_desc);
    el.type = RMJ_PHYS_JOINT_HINGE;
    el.body_a = upper;
    el.body_b = fore;
    el.local_anchor_a = rmj_v3(0.0f, -0.45f, 0.0f);
    el.local_anchor_b = rmj_v3(0.0f,  0.45f, 0.0f);
    el.local_axis_a = rmj_v3(1.0f, 0.0f, 0.0f);
    el.enable_limits = true;
    el.min_angle_rad = 0.0f;
    el.max_angle_rad = 1.6f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &el, &elbow)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_impulse(w, fore, rmj_v3(20.0f, 0.0f, 15.0f))));
    for (int i = 0; i < 180; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, shoulder, &jst)));
    ASSERT_TRUE(isfinite(jst.angle_rad) && jst.angle_rad < 0.85f);
    ASSERT_TRUE(isfinite(jst.twist_rad) && fabsf(jst.twist_rad) < 0.65f);
    rmj_phys_body_state u_st, f_st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, upper, &u_st)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, fore, &f_st)));
    ASSERT_TRUE(isfinite(u_st.position.x) && isfinite(f_st.position.y) && f_st.position.y > 5.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, fore)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, upper)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, torso)));

    /* 3. FIXED breakable weld + wake propagation + RMJ_PHYS_DESTRUCT_JOINT_BROKEN */
    rmj_phys_body_desc w_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    w_d.type = RMJ_PHYS_BODY_STATIC;
    w_d.shape.type = RMJ_PHYS_SHAPE_BOX;
    w_d.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
    w_d.position = rmj_v3(0.0f, 10.0f, 0.0f);
    rmj_phys_body_h wall_a, wall_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &w_d, &wall_a)));
    w_d.type = RMJ_PHYS_BODY_DYNAMIC;
    w_d.mass = 2.0f;
    w_d.position = rmj_v3(1.0f, 10.0f, 0.0f);
    w_d.allow_sleep = true;
    w_d.start_sleeping = true;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &w_d, &wall_b)));

    rmj_phys_joint_desc fx = RMJ_DESC_INIT(rmj_phys_joint_desc);
    fx.type = RMJ_PHYS_JOINT_FIXED;
    fx.body_a = wall_a;
    fx.body_b = wall_b;
    fx.local_anchor_a = rmj_v3(0.5f, 0.0f, 0.0f);
    fx.local_anchor_b = rmj_v3(-0.5f, 0.0f, 0.0f);
    fx.stiffness = 0.35f;
    fx.break_force = 200.0f;
    rmj_phys_joint_h weld;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &fx, &weld)));

    for (int i = 0; i < 60; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, weld, &jst)));
    ASSERT_TRUE(jst.active && !jst.broken);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, wall_b, &u_st)));
    ASSERT_TRUE(rmj_v3_len(rmj_v3_sub(u_st.position, rmj_v3(1.0f, 10.0f, 0.0f))) < 0.08f);

    /* Blast exceeds 200N weld limit -> snaps joint & emits destruction event */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_impulse(w, wall_b, rmj_v3(40.0f, 0.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, weld, &jst)));
    ASSERT_TRUE(!jst.active && jst.broken);
    const rmj_phys_destruction_event* devs = NULL;
    rmj_u32 dcnt = rmj_physics_get_destruction_events(w, &devs);
    ASSERT_TRUE(dcnt == 1U && devs[0].type == RMJ_PHYS_DESTRUCT_JOINT_BROKEN);
    ASSERT_TRUE(rmj_handle_eq(devs[0].joint.handle, weld.handle));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, wall_b)));
    ASSERT_TRUE(rmj_physics_joint_get_state(w, weld, &jst) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, wall_a)));

    /* 4. Fragile body impact fracture emits exactly ONE RMJ_PHYS_DESTRUCT_BODY_FRACTURED per step */
    rmj_phys_body_desc pl = RMJ_DESC_INIT(rmj_phys_body_desc);
    pl.type = RMJ_PHYS_BODY_STATIC;
    pl.shape.type = RMJ_PHYS_SHAPE_PLANE;
    pl.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    pl.shape.leaf.data.plane.distance = 0.0f;
    rmj_phys_body_h floor_b, fragile;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pl, &floor_b)));

    rmj_phys_body_desc fr = RMJ_DESC_INIT(rmj_phys_body_desc);
    fr.type = RMJ_PHYS_BODY_DYNAMIC;
    fr.shape.type = RMJ_PHYS_SHAPE_BOX;
    fr.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
    fr.position = rmj_v3(0.0f, 6.0f, 0.0f);
    fr.mass = 2.0f;
    fr.break_impulse = 12.0f; /* exceeds any single flat-corner (~5.2 N*s), below summed manifold (~20.8 N*s) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &fr, &fragile)));

    rmj_u32 fracture_hits = 0U;
    for (int i = 0; i < 120; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        dcnt = rmj_physics_get_destruction_events(w, &devs);
        if (dcnt > 0U) {
            ASSERT_TRUE(dcnt == 1U && devs[0].type == RMJ_PHYS_DESTRUCT_BODY_FRACTURED);
            ASSERT_TRUE(rmj_handle_eq(devs[0].body_a.handle, fragile.handle));
            ASSERT_TRUE(devs[0].impulse > 12.0f && devs[0].normal.y > 0.9f);
            fracture_hits++;
            break;
        }
    }
    ASSERT_TRUE(fracture_hits == 1U);

    rmj_physics_destroy(w);
    return 0;
}

static int test_v2_hardening_and_12bone_ragdoll(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* 1. break_torque snaps FIXED weld under pure torque impulse (break_force == 0) */
    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.shape.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.4f, 0.4f);
    bd.position = rmj_v3(0.0f, 10.0f, 0.0f);
    rmj_phys_body_h ba, bb;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &ba)));
    bd.type = RMJ_PHYS_BODY_DYNAMIC;
    bd.mass = 2.0f;
    bd.position = rmj_v3(0.8f, 10.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bb)));

    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_FIXED;
    jd.body_a = ba;
    jd.body_b = bb;
    jd.local_anchor_a = rmj_v3(0.4f, 0.0f, 0.0f);
    jd.local_anchor_b = rmj_v3(-0.4f, 0.0f, 0.0f);
    jd.stiffness = 0.35f;
    jd.break_force = 0.0f;
    jd.break_torque = 100.0f;
    rmj_phys_joint_h tjoint;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &tjoint)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_torque(w, bb, rmj_v3(500.0f, 0.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_phys_joint_state jst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, tjoint, &jst)));
    ASSERT_TRUE(!jst.active && jst.broken && jst.reaction_torque > 100.0f);
    const rmj_phys_destruction_event* devs = NULL;
    rmj_u32 dcnt = rmj_physics_get_destruction_events(w, &devs);
    ASSERT_TRUE(dcnt == 1U && devs[0].type == RMJ_PHYS_DESTRUCT_JOINT_BROKEN && devs[0].torque > 100.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, bb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, ba)));

    /* 2. Full-component 1-step wake propagation in reverse joint order */
    rmj_physics_world* w_zg = create_default_world(true);
    ASSERT_TRUE(w_zg != NULL);
    rmj_phys_body_h zchain[4];
    for (int i = 0; i < 4; ++i) {
        rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
        cd.type = RMJ_PHYS_BODY_DYNAMIC;
        cd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        cd.shape.leaf.data.sphere.radius = 0.25f;
        cd.position = rmj_v3((rmj_f32)i * 1.0f, 5.0f, 0.0f);
        cd.mass = 1.0f;
        cd.allow_sleep = true;
        cd.start_sleeping = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w_zg, &cd, &zchain[i])));
    }
    for (int i = 2; i >= 0; --i) {
        rmj_phys_joint_desc cd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        cd.type = RMJ_PHYS_JOINT_DISTANCE;
        cd.body_a = zchain[i];
        cd.body_b = zchain[i + 1];
        cd.distance = 1.0f;
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w_zg, &cd, &jh)));
    }
    /* Let all 4 fall asleep under zero gravity (sleep_time_sec = 0.5) */
    for (int s = 0; s < 60; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w_zg, 1.0f / 60.0f)));
    rmj_phys_body_state bs;
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w_zg, zchain[i], &bs)));
        ASSERT_TRUE(bs.sleeping);
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_wake(w_zg, zchain[0])));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w_zg, 1.0f / 60.0f)));
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w_zg, zchain[i], &bs)));
        ASSERT_TRUE(!bs.sleeping); /* entire chain woke in ONE step */
    }
    rmj_physics_destroy(w_zg);

    /* 3. Full 12-bone free-falling dynamic ragdoll onto uneven heightfield + ECS sync */
    rmj_f32 hf_data[16 * 16];
    for (rmj_u32 z = 0; z < 16; ++z) {
        for (rmj_u32 x = 0; x < 16; ++x) {
            hf_data[z * 16 + x] = 0.35f * sinf((rmj_f32)x * 0.45f) + 0.25f * cosf((rmj_f32)z * 0.4f);
        }
    }
    rmj_phys_body_desc hfd = RMJ_DESC_INIT(rmj_phys_body_desc);
    hfd.type = RMJ_PHYS_BODY_STATIC;
    hfd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    hfd.shape.leaf.data.heightfield = (rmj_phys_heightfield_desc){
        hf_data, 16U, 16U, 1.0f, 1.0f, 1.0f
    };
    hfd.position = rmj_v3(-8.0f, 0.0f, -8.0f);
    rmj_phys_body_h terrain;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hfd, &terrain)));

    rmj_ecs_world* ecs = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, NULL, NULL)));
    rmj_comp_id phys_cid = RMJ_COMP_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_physics_component(ecs, &phys_cid)));

    enum {
        B_PELVIS = 0, B_SPINE, B_CHEST, B_HEAD,
        B_UA_L, B_FA_L, B_UA_R, B_FA_R,
        B_TH_L, B_CA_L, B_TH_R, B_CA_R,
        B_COUNT
    };
    const rmj_vec3 pos[B_COUNT] = {
        {  0.0f, 5.0f, 0.0f }, /* pelvis */
        {  0.0f, 5.45f, 0.0f }, /* spine */
        {  0.0f, 5.9f, 0.0f },  /* chest */
        {  0.0f, 6.45f, 0.0f }, /* head */
        { -0.45f, 5.8f, 0.0f }, /* L upper arm */
        { -0.45f, 5.15f, 0.0f },/* L forearm */
        {  0.45f, 5.8f, 0.0f }, /* R upper arm */
        {  0.45f, 5.15f, 0.0f },/* R forearm */
        { -0.2f, 4.35f, 0.0f }, /* L thigh */
        { -0.2f, 3.65f, 0.0f }, /* L calf */
        {  0.2f, 4.35f, 0.0f }, /* R thigh */
        {  0.2f, 3.65f, 0.0f }  /* R calf */
    };
    rmj_phys_body_h bones[B_COUNT];
    rmj_entity ents[B_COUNT];
    for (int i = 0; i < B_COUNT; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &ents[i])));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, ents[i], (rmj_transform){
            pos[i], rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
        })));
        rmj_phys_body_desc b = RMJ_DESC_INIT(rmj_phys_body_desc);
        b.type = RMJ_PHYS_BODY_DYNAMIC;
        b.entity = ents[i];
        b.shape.type = (i == B_HEAD) ? RMJ_PHYS_SHAPE_SPHERE : RMJ_PHYS_SHAPE_CAPSULE;
        if (i == B_HEAD) {
            b.shape.leaf.data.sphere.radius = 0.2f;
        } else {
            b.shape.leaf.data.capsule.radius = 0.12f;
            b.shape.leaf.data.capsule.half_height = 0.18f;
        }
        b.position = pos[i];
        b.mass = (i == B_PELVIS || i == B_CHEST) ? 8.0f : 3.0f;
        b.linear_damping = 0.15f;
        b.angular_damping = 0.25f;
        b.allow_sleep = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b, &bones[i])));
        rmj_comp_physics_body pcomp = { bones[i], RMJ_PHYS_BODY_DYNAMIC, true };
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ecs, ents[i], phys_cid, &pcomp)));
    }
    const struct { int a, b; rmj_phys_joint_type t; rmj_vec3 la, lb, ax; rmj_f32 l0, l1; } links[] = {
        { B_PELVIS, B_SPINE, RMJ_PHYS_JOINT_CONE_TWIST, { 0, 0.22f, 0 }, { 0,-0.22f, 0 }, { 0, 1, 0 }, 0.5f, 0.35f },
        { B_SPINE,  B_CHEST, RMJ_PHYS_JOINT_CONE_TWIST, { 0, 0.22f, 0 }, { 0,-0.22f, 0 }, { 0, 1, 0 }, 0.5f, 0.35f },
        { B_CHEST,  B_HEAD,  RMJ_PHYS_JOINT_CONE_TWIST, { 0, 0.30f, 0 }, { 0,-0.22f, 0 }, { 0, 1, 0 }, 0.7f, 0.5f  },
        { B_CHEST,  B_UA_L,  RMJ_PHYS_JOINT_CONE_TWIST, {-0.30f,0.1f,0}, { 0, 0.25f, 0 }, { 0,-1, 0 }, 1.2f, 0.6f  },
        { B_UA_L,   B_FA_L,  RMJ_PHYS_JOINT_HINGE,      { 0,-0.32f, 0 }, { 0, 0.32f, 0 }, { 1, 0, 0 }, 0.0f, 2.0f  },
        { B_CHEST,  B_UA_R,  RMJ_PHYS_JOINT_CONE_TWIST, { 0.30f,0.1f,0}, { 0, 0.25f, 0 }, { 0,-1, 0 }, 1.2f, 0.6f  },
        { B_UA_R,   B_FA_R,  RMJ_PHYS_JOINT_HINGE,      { 0,-0.32f, 0 }, { 0, 0.32f, 0 }, { 1, 0, 0 }, 0.0f, 2.0f  },
        { B_PELVIS, B_TH_L,  RMJ_PHYS_JOINT_CONE_TWIST, {-0.2f,-0.25f,0},{ 0, 0.32f, 0 }, { 0,-1, 0 }, 1.0f, 0.4f  },
        { B_TH_L,   B_CA_L,  RMJ_PHYS_JOINT_HINGE,      { 0,-0.35f, 0 }, { 0, 0.35f, 0 }, { 1, 0, 0 },-2.0f, 0.0f  },
        { B_PELVIS, B_TH_R,  RMJ_PHYS_JOINT_CONE_TWIST, { 0.2f,-0.25f,0},{ 0, 0.32f, 0 }, { 0,-1, 0 }, 1.0f, 0.4f  },
        { B_TH_R,   B_CA_R,  RMJ_PHYS_JOINT_HINGE,      { 0,-0.35f, 0 }, { 0, 0.35f, 0 }, { 1, 0, 0 },-2.0f, 0.0f  }
    };
    for (rmj_usize i = 0U; i < sizeof(links) / sizeof(links[0]); ++i) {
        rmj_phys_joint_desc rj = RMJ_DESC_INIT(rmj_phys_joint_desc);
        rj.type = links[i].t;
        rj.body_a = bones[links[i].a];
        rj.body_b = bones[links[i].b];
        rj.local_anchor_a = links[i].la;
        rj.local_anchor_b = links[i].lb;
        rj.local_axis_a = links[i].ax;
        rj.enable_limits = true;
        if (links[i].t == RMJ_PHYS_JOINT_CONE_TWIST) {
            rj.swing_limit_rad = links[i].l0;
            rj.twist_limit_rad = links[i].l1;
        } else {
            rj.min_angle_rad = links[i].l0;
            rj.max_angle_rad = links[i].l1;
        }
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &rj, &jh)));
    }

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_impulse(w, bones[B_CHEST], rmj_v3(6.0f, 0.0f, 4.0f))));
    for (int s = 0; s < 240; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_sync_to_ecs(w, ecs)));

    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    for (int i = 0; i < B_COUNT; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bones[i], &bs)));
        ASSERT_TRUE(isfinite(bs.position.x) && isfinite(bs.position.y) && isfinite(bs.position.z));
        ASSERT_TRUE(bs.position.y > -2.0f && bs.position.y < 5.0f);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, ents[i], tid);
        ASSERT_TRUE(tr && fabsf(tr->world.m[13] - bs.position.y) < 1e-4f);
    }

    rmj_ecs_world_destroy(ecs);
    rmj_physics_destroy(w);
    return 0;
}

static int test_phase_a_batch3_regressions(void) {
    rmj_physics_world* w = create_default_world(false);
    ASSERT_TRUE(w != NULL);

    /* PA-014: Reject dynamic plane & tiny fixed_dt floor */
    rmj_phys_body_desc pd = RMJ_DESC_INIT(rmj_phys_body_desc);
    pd.type = RMJ_PHYS_BODY_DYNAMIC;
    pd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    pd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    pd.mass = 1.0f;
    rmj_phys_body_h bad_h;
    ASSERT_TRUE(rmj_physics_body_create(w, &pd, &bad_h) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_physics_step(w, 1e-8f) == RMJ_ERR_INVALID_ARG);

    /* PA-014: Small dynamic box retains non-zero angular response under off-center impulse */
    rmj_phys_body_desc sm = RMJ_DESC_INIT(rmj_phys_body_desc);
    sm.type = RMJ_PHYS_BODY_DYNAMIC;
    sm.shape.type = RMJ_PHYS_SHAPE_BOX;
    sm.shape.leaf.data.box.half_extents = rmj_v3(0.02f, 0.02f, 0.02f);
    sm.mass = 0.05f;
    sm.position = rmj_v3(0.0f, 5.0f, 0.0f);
    rmj_phys_body_h small_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sm, &small_b)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_force_at_point(
        w, small_b, rmj_v3(0.0f, 0.0f, 1.0f), rmj_v3(0.02f, 5.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_phys_body_state sst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, small_b, &sst)));
    ASSERT_TRUE(rmj_v3_len(sst.angular_velocity) > 0.1f);

    /* PA-012: character_move syncs DBVT proxy so raycast hits character at new position */
    rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
    cd.type = RMJ_PHYS_BODY_KINEMATIC;
    cd.shape.type = RMJ_PHYS_SHAPE_CAPSULE;
    cd.shape.leaf.data.capsule.radius = 0.4f;
    cd.shape.leaf.data.capsule.half_height = 0.6f;
    cd.position = rmj_v3(20.0f, 1.0f, 20.0f);
    rmj_phys_body_h char_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &cd, &char_b)));
    rmj_phys_character_desc ccfg = { 0 };
    rmj_phys_character_move_result mres;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_character_move(w, char_b, &ccfg, rmj_v3(10.0f, 0.0f, 0.0f), 1.0f, &mres)));
    rmj_phys_ray_hit hit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        w, rmj_v3(30.0f, 5.0f, 20.0f), rmj_v3(0.0f, -1.0f, 0.0f), 10.0f, 0U, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && rmj_handle_eq(hit.body.handle, char_b.handle));

    /* PA-017: Vehicle rejects negative brake/engine forces */
    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = small_b;
    vd.wheel_count = 1U;
    vd.wheels[0].rest_length = 0.5f;
    vd.wheels[0].wheel_radius = 0.3f;
    vd.wheels[0].suspension_stiffness = 100.0f;
    vd.wheels[0].suspension_damping = 10.0f;
    rmj_phys_vehicle_h vh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh)));
    rmj_phys_vehicle_input bad_in = { 1.0f, -0.5f, 0.0f, 100.0f, 100.0f, 0 };
    ASSERT_TRUE(rmj_physics_vehicle_set_input(w, vh, &bad_in) == RMJ_ERR_INVALID_ARG);
    bad_in = (rmj_phys_vehicle_input){ 1.0f, 0.0f, 0.0f, -100.0f, 100.0f, 0 };
    ASSERT_TRUE(rmj_physics_vehicle_set_input(w, vh, &bad_in) == RMJ_ERR_INVALID_ARG);
    bad_in = (rmj_phys_vehicle_input){ 1.0f, 0.0f, 0.0f, 100.0f, -10.0f, 0 };
    ASSERT_TRUE(rmj_physics_vehicle_set_input(w, vh, &bad_in) == RMJ_ERR_INVALID_ARG);

    /* PA-014/Joints: Destroying a joint wakes a sleeping dynamic partner */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, small_b, rmj_v3(0.0f, 5.0f, 0.0f), rmj_quat_id())));
    rmj_phys_body_desc anchor_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    anchor_d.type = RMJ_PHYS_BODY_STATIC;
    anchor_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    anchor_d.shape.leaf.data.sphere.radius = 0.1f;
    anchor_d.position = rmj_v3(0.0f, 6.0f, 0.0f);
    rmj_phys_body_h anc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &anchor_d, &anc)));
    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_DISTANCE;
    jd.body_a = anc; jd.body_b = small_b; jd.distance = 1.0f;
    rmj_phys_joint_h jh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_destroy(w, jh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, small_b, &sst)));
    ASSERT_TRUE(!sst.sleeping);

    rmj_physics_destroy(w);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_scenario1_fall_onto_terrain_and_sleep() == 0);
    printf("[PASS] Scenario 1: Dynamic body falls onto heightfield & sleeps\n");

    ASSERT_TRUE(test_scenario2_ccd_no_tunnel() == 0);
    printf("[PASS] Scenario 2: High-speed CCD collision prevents tunneling\n");

    ASSERT_TRUE(test_scenario3_vehicle_uneven_terrain() == 0);
    printf("[PASS] Scenario 3: Suspension vehicle traverses uneven terrain\n");

    ASSERT_TRUE(test_scenario4_character_slope_and_steps() == 0);
    printf("[PASS] Scenario 4: Character climbs steps & blocks on tall wall\n");

    ASSERT_TRUE(test_queries_layers_triggers_and_ecs_sync() == 0);
    printf("[PASS] Layers, triggers, trimesh raycast, stale handles & ECS subtree sync\n");

    ASSERT_TRUE(test_wave1c_solver_and_narrowphase() == 0);
    printf("[PASS] Wave 1C: 3-box SI stack, solved impulse events, GJK/EPA convex-trimesh, HF DDA, vehicle detach & NaN\n");

    ASSERT_TRUE(test_wave2b_bvh_and_joints() == 0);
    printf("[PASS] Wave 2B: split DBVT broadphase, 512-tri static BVH raycast & distance/ball-socket joints\n");

    ASSERT_TRUE(test_v2_joints_ragdoll_and_destruction() == 0);
    printf("[PASS] T2.2 Physics v2: HINGE motor/limits, CONE_TWIST ragdoll chain, breakable FIXED weld & summed-manifold fracture\n");

    ASSERT_TRUE(test_v2_hardening_and_12bone_ragdoll() == 0);
    printf("[PASS] T2.2 Hardening: break_torque, 1-step full-chain wake & 12-bone ragdoll on uneven terrain + ECS sync\n");

    ASSERT_TRUE(test_phase_a_batch3_regressions() == 0);
    printf("[PASS] Phase A Batch 3 regressions: static-only guard, tiny dt floor, small inertia, DBVT char sync, vehicle inputs & joint wake\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All physics tests passed!\n");
    return 0;
}
