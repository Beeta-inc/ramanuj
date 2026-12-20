#include "ramanuj/physics/physics.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/core/log.h"

#include <string.h>

#define MAX_CONTACTS_PER_STEP 4096

typedef struct contact_pair {
    u32 idx_a;
    u32 idx_b;
    rmj_contact_point pts[4];
    u32 pt_count;
} contact_pair;

struct rmj_physics_world {
    rmj_rigid_body* bodies;
    u32 body_count;
    u32 max_bodies;
    u32 next_body_id;

    rmj_joint* joints;
    u32 joint_count;
    u32 max_joints;
    u32 next_joint_id;

    contact_pair* contacts;
    u32 contact_count;

    rmj_vec3 gravity;
    u32 solver_iterations;
    u32 substeps;
    f32 fixed_dt;
    f32 accumulator;

    rmj_physics_stats stats;
};

static rmj_vec3 compute_inv_inertia(rmj_collider col, f32 mass) {
    if (mass <= 0.0f) return rmj_v3(0.0f, 0.0f, 0.0f);
    switch (col.type) {
        case RMJ_SHAPE_SPHERE: {
            f32 r = RMJ_MAX(col.data.sphere.radius, 0.05f);
            f32 i = 0.4f * mass * r * r;
            f32 inv = 1.0f / i;
            return rmj_v3(inv, inv, inv);
        }
        case RMJ_SHAPE_BOX: {
            f32 sx = col.data.box.half_extents.x * 2.0f;
            f32 sy = col.data.box.half_extents.y * 2.0f;
            f32 sz = col.data.box.half_extents.z * 2.0f;
            f32 ix = (1.0f / 12.0f) * mass * (sy * sy + sz * sz);
            f32 iy = (1.0f / 12.0f) * mass * (sx * sx + sz * sz);
            f32 iz = (1.0f / 12.0f) * mass * (sx * sx + sy * sy);
            return rmj_v3(1.0f / RMJ_MAX(ix, 1e-4f), 1.0f / RMJ_MAX(iy, 1e-4f), 1.0f / RMJ_MAX(iz, 1e-4f));
        }
        case RMJ_SHAPE_CAPSULE: {
            f32 r = RMJ_MAX(col.data.capsule.radius, 0.05f);
            f32 h = col.data.capsule.half_height * 2.0f + 2.0f * r;
            f32 ix = (1.0f / 12.0f) * mass * (3.0f * r * r + h * h);
            f32 iy = 0.5f * mass * r * r;
            return rmj_v3(1.0f / RMJ_MAX(ix, 1e-4f), 1.0f / RMJ_MAX(iy, 1e-4f), 1.0f / RMJ_MAX(ix, 1e-4f));
        }
        default:
            return rmj_v3(0.0f, 0.0f, 0.0f);
    }
}

static void update_body_aabb(rmj_rigid_body* b) {
    switch (b->collider.type) {
        case RMJ_SHAPE_SPHERE: {
            f32 r = b->collider.data.sphere.radius;
            b->world_aabb.min = rmj_v3_sub(b->pos, rmj_v3(r, r, r));
            b->world_aabb.max = rmj_v3_add(b->pos, rmj_v3(r, r, r));
            break;
        }
        case RMJ_SHAPE_CAPSULE: {
            f32 r = b->collider.data.capsule.radius;
            rmj_vec3 axis = rmj_quat_rotate(b->rot, rmj_v3(0.0f, b->collider.data.capsule.half_height, 0.0f));
            rmj_vec3 p0 = rmj_v3_sub(b->pos, axis);
            rmj_vec3 p1 = rmj_v3_add(b->pos, axis);
            b->world_aabb.min = rmj_v3_sub(rmj_v3_min(p0, p1), rmj_v3(r, r, r));
            b->world_aabb.max = rmj_v3_add(rmj_v3_max(p0, p1), rmj_v3(r, r, r));
            break;
        }
        case RMJ_SHAPE_BOX: {
            rmj_mat4 rotm = rmj_mat4_from_quat(b->rot);
            rmj_vec3 he = b->collider.data.box.half_extents;
            rmj_vec3 ex = {
                fabsf(rotm.m[0]) * he.x + fabsf(rotm.m[4]) * he.y + fabsf(rotm.m[8])  * he.z,
                fabsf(rotm.m[1]) * he.x + fabsf(rotm.m[5]) * he.y + fabsf(rotm.m[9])  * he.z,
                fabsf(rotm.m[2]) * he.x + fabsf(rotm.m[6]) * he.y + fabsf(rotm.m[10]) * he.z
            };
            b->world_aabb.min = rmj_v3_sub(b->pos, ex);
            b->world_aabb.max = rmj_v3_add(b->pos, ex);
            break;
        }
        case RMJ_SHAPE_PLANE:
        default:
            b->world_aabb.min = rmj_v3(-1e6f, -1e6f, -1e6f);
            b->world_aabb.max = rmj_v3( 1e6f,  1e6f,  1e6f);
            break;
    }
}

static bool aabb_overlap(rmj_aabb a, rmj_aabb b) {
    return (a.min.x <= b.max.x && a.max.x >= b.min.x) &&
           (a.min.y <= b.max.y && a.max.y >= b.min.y) &&
           (a.min.z <= b.max.z && a.max.z >= b.min.z);
}

static rmj_vec3 apply_world_inv_inertia(const rmj_rigid_body* b, rmj_vec3 v) {
    if (b->inv_mass == 0.0f) return rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_quat inv_q = {-b->rot.x, -b->rot.y, -b->rot.z, b->rot.w};
    rmj_vec3 local = rmj_quat_rotate(inv_q, v);
    local = rmj_v3_mul(local, b->inv_inertia_local);
    return rmj_quat_rotate(b->rot, local);
}

rmj_physics_world* rmj_physics_create(const rmj_physics_desc* desc) {
    rmj_physics_world* w = (rmj_physics_world*)rmj_calloc(RMJ_MEM_PHYSICS, 1, sizeof(rmj_physics_world));
    if (!w) return NULL;

    w->max_bodies = (desc && desc->max_bodies) ? desc->max_bodies : 4096;
    w->max_joints = (desc && desc->max_joints) ? desc->max_joints : 1024;
    w->gravity = desc ? desc->gravity : rmj_v3(0.0f, -9.81f, 0.0f);
    w->solver_iterations = (desc && desc->solver_iterations) ? desc->solver_iterations : 10;
    w->substeps = (desc && desc->substeps) ? desc->substeps : 4;
    w->fixed_dt = (desc && desc->fixed_dt > 0.0f) ? desc->fixed_dt : (1.0f / 60.0f);

    w->bodies = (rmj_rigid_body*)rmj_calloc(RMJ_MEM_PHYSICS, w->max_bodies, sizeof(rmj_rigid_body));
    w->joints = (rmj_joint*)rmj_calloc(RMJ_MEM_PHYSICS, w->max_joints, sizeof(rmj_joint));
    w->contacts = (contact_pair*)rmj_calloc(RMJ_MEM_PHYSICS, MAX_CONTACTS_PER_STEP, sizeof(contact_pair));
    w->next_body_id = 1;
    w->next_joint_id = 1;

    if (!w->bodies || !w->joints || !w->contacts) {
        rmj_physics_destroy(w);
        return NULL;
    }
    return w;
}

void rmj_physics_destroy(rmj_physics_world* world) {
    if (!world) return;
    rmj_free(RMJ_MEM_PHYSICS, world->bodies);
    rmj_free(RMJ_MEM_PHYSICS, world->joints);
    rmj_free(RMJ_MEM_PHYSICS, world->contacts);
    rmj_free(RMJ_MEM_PHYSICS, world);
}

void rmj_physics_clear(rmj_physics_world* world) {
    if (!world) return;
    world->body_count = 0;
    world->joint_count = 0;
    world->contact_count = 0;
    world->accumulator = 0.0f;
}

static int find_body_index(const rmj_physics_world* world, u32 body_id) {
    for (u32 i = 0; i < world->body_count; ++i) {
        if (world->bodies[i].id == body_id) return (int)i;
    }
    return -1;
}

static void refresh_body_mass_and_bounds(rmj_rigid_body* b) {
    b->rot = rmj_quat_norm(b->rot);
    if (b->layer_mask == 0) b->layer_mask = 1;
    if (b->collide_mask == 0) b->collide_mask = 0xFFFFFFFFu;

    if (b->flags & (RMJ_BODY_STATIC | RMJ_BODY_KINEMATIC)) {
        b->mass = 0.0f;
        b->inv_mass = 0.0f;
        b->inv_inertia_local = rmj_v3(0.0f, 0.0f, 0.0f);
        b->vel = rmj_v3(0.0f, 0.0f, 0.0f);
        b->ang_vel = rmj_v3(0.0f, 0.0f, 0.0f);
    } else {
        if (b->mass <= 0.0f) b->mass = 1.0f;
        b->inv_mass = 1.0f / b->mass;
        b->inv_inertia_local = compute_inv_inertia(b->collider, b->mass);
        b->flags &= ~RMJ_BODY_SLEEPING;
    }

    if (b->linear_damping < 0.0f) b->linear_damping = 0.02f;
    if (b->angular_damping < 0.0f) b->angular_damping = 0.04f;
    if (b->friction < 0.0f) b->friction = 0.55f;
    update_body_aabb(b);
}

u32 rmj_physics_add_body(rmj_physics_world* world, const rmj_rigid_body* body_desc) {
    if (!world || !body_desc || world->body_count >= world->max_bodies) return 0;
    rmj_rigid_body b = *body_desc;
    b.id = world->next_body_id++;
    refresh_body_mass_and_bounds(&b);
    world->bodies[world->body_count++] = b;
    return b.id;
}

bool rmj_physics_remove_body(rmj_physics_world* world, u32 body_id) {
    if (!world) return false;
    int idx = find_body_index(world, body_id);
    if (idx < 0) return false;
    world->bodies[idx] = world->bodies[--world->body_count];
    for (u32 j = 0; j < world->joint_count;) {
        if (world->joints[j].body_a == body_id || world->joints[j].body_b == body_id) {
            world->joints[j] = world->joints[--world->joint_count];
        } else {
            j++;
        }
    }
    world->contact_count = 0;
    return true;
}

void rmj_physics_update_body(rmj_physics_world* world, u32 body_id) {
    rmj_rigid_body* b = rmj_physics_get_body(world, body_id);
    if (b) refresh_body_mass_and_bounds(b);
}

rmj_rigid_body* rmj_physics_get_body(rmj_physics_world* world, u32 body_id) {
    if (!world) return NULL;
    int idx = find_body_index(world, body_id);
    return (idx >= 0) ? &world->bodies[idx] : NULL;
}

const rmj_rigid_body* rmj_physics_get_body_const(const rmj_physics_world* world, u32 body_id) {
    if (!world) return NULL;
    int idx = find_body_index(world, body_id);
    return (idx >= 0) ? &world->bodies[idx] : NULL;
}

u32 rmj_physics_body_count(const rmj_physics_world* world) {
    return world ? world->body_count : 0;
}

rmj_rigid_body* rmj_physics_body_at(rmj_physics_world* world, u32 index) {
    if (!world || index >= world->body_count) return NULL;
    return &world->bodies[index];
}

u32 rmj_physics_add_joint(rmj_physics_world* world, const rmj_joint* joint_desc) {
    if (!world || !joint_desc || world->joint_count >= world->max_joints) return 0;
    rmj_joint j = *joint_desc;
    j.id = world->next_joint_id++;
    if (j.stiffness <= 0.0f) j.stiffness = 0.85f;
    if (j.max_impulse <= 0.0f) j.max_impulse = 1e6f;
    world->joints[world->joint_count++] = j;
    return j.id;
}

void rmj_physics_apply_force(rmj_physics_world* world, u32 body_id, rmj_vec3 force) {
    rmj_rigid_body* b = rmj_physics_get_body(world, body_id);
    if (!b || b->inv_mass == 0.0f) return;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    b->flags &= ~RMJ_BODY_SLEEPING;
}

void rmj_physics_apply_impulse(rmj_physics_world* world, u32 body_id, rmj_vec3 impulse, rmj_vec3 world_point) {
    rmj_rigid_body* b = rmj_physics_get_body(world, body_id);
    if (!b || b->inv_mass == 0.0f) return;
    b->vel = rmj_v3_add(b->vel, rmj_v3_scale(impulse, b->inv_mass));
    rmj_vec3 r = rmj_v3_sub(world_point, b->pos);
    rmj_vec3 ang = apply_world_inv_inertia(b, rmj_v3_cross(r, impulse));
    b->ang_vel = rmj_v3_add(b->ang_vel, ang);
    b->flags &= ~RMJ_BODY_SLEEPING;
}

/* --- Collision Helpers --- */

static rmj_vec3 closest_pt_on_segment(rmj_vec3 a, rmj_vec3 b, rmj_vec3 p) {
    rmj_vec3 ab = rmj_v3_sub(b, a);
    f32 denom = rmj_v3_len_sq(ab);
    if (denom < 1e-8f) return a;
    f32 t = RMJ_CLAMP(rmj_v3_dot(rmj_v3_sub(p, a), ab) / denom, 0.0f, 1.0f);
    return rmj_v3_add(a, rmj_v3_scale(ab, t));
}

static void closest_pts_segments(rmj_vec3 p1, rmj_vec3 q1, rmj_vec3 p2, rmj_vec3 q2, rmj_vec3* c1, rmj_vec3* c2) {
    rmj_vec3 d1 = rmj_v3_sub(q1, p1);
    rmj_vec3 d2 = rmj_v3_sub(q2, p2);
    rmj_vec3 r = rmj_v3_sub(p1, p2);
    f32 a = rmj_v3_len_sq(d1);
    f32 e = rmj_v3_len_sq(d2);
    f32 f = rmj_v3_dot(d2, r);
    f32 s = 0.0f, t = 0.0f;

    if (a <= 1e-6f && e <= 1e-6f) {
        *c1 = p1; *c2 = p2; return;
    }
    if (a <= 1e-6f) {
        t = RMJ_CLAMP(f / e, 0.0f, 1.0f);
    } else {
        f32 c = rmj_v3_dot(d1, r);
        if (e <= 1e-6f) {
            s = RMJ_CLAMP(-c / a, 0.0f, 1.0f);
        } else {
            f32 b = rmj_v3_dot(d1, d2);
            f32 denom = a * e - b * b;
            s = (denom != 0.0f) ? RMJ_CLAMP((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = RMJ_CLAMP(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = RMJ_CLAMP((b - c) / a, 0.0f, 1.0f);
            }
        }
    }
    *c1 = rmj_v3_add(p1, rmj_v3_scale(d1, s));
    *c2 = rmj_v3_add(p2, rmj_v3_scale(d2, t));
}

static rmj_vec3 closest_pt_obb(const rmj_rigid_body* box, rmj_vec3 p) {
    rmj_quat inv_q = {-box->rot.x, -box->rot.y, -box->rot.z, box->rot.w};
    rmj_vec3 local = rmj_quat_rotate(inv_q, rmj_v3_sub(p, box->pos));
    rmj_vec3 he = box->collider.data.box.half_extents;
    rmj_vec3 clamped = {
        RMJ_CLAMP(local.x, -he.x, he.x),
        RMJ_CLAMP(local.y, -he.y, he.y),
        RMJ_CLAMP(local.z, -he.z, he.z)
    };
    return rmj_v3_add(box->pos, rmj_quat_rotate(box->rot, clamped));
}

static bool collide_sphere_sphere(rmj_vec3 pa, f32 ra, rmj_vec3 pb, f32 rb, contact_pair* cp) {
    rmj_vec3 d = rmj_v3_sub(pb, pa);
    f32 dist2 = rmj_v3_len_sq(d);
    f32 rsum = ra + rb;
    if (dist2 >= rsum * rsum) return false;
    f32 dist = sqrtf(dist2);
    rmj_vec3 n = (dist > 1e-5f) ? rmj_v3_scale(d, 1.0f / dist) : rmj_v3(0.0f, 1.0f, 0.0f);
    cp->pts[0].normal = n;
    cp->pts[0].penetration = rsum - dist;
    cp->pts[0].pos = rmj_v3_add(pa, rmj_v3_scale(n, ra - cp->pts[0].penetration * 0.5f));
    cp->pt_count = 1;
    return true;
}

static bool collide_sphere_box(rmj_vec3 sp, f32 sr, const rmj_rigid_body* box, contact_pair* cp, bool flip) {
    rmj_vec3 cl = closest_pt_obb(box, sp);
    rmj_vec3 d = rmj_v3_sub(cl, sp);
    f32 dist2 = rmj_v3_len_sq(d);
    if (dist2 > sr * sr) return false;

    f32 dist = sqrtf(dist2);
    rmj_vec3 n;
    f32 pen;
    if (dist > 1e-5f) {
        n = rmj_v3_scale(d, 1.0f / dist);
        pen = sr - dist;
    } else {
        /* Sphere center inside OBB: pick closest face */
        rmj_quat inv_q = {-box->rot.x, -box->rot.y, -box->rot.z, box->rot.w};
        rmj_vec3 local = rmj_quat_rotate(inv_q, rmj_v3_sub(sp, box->pos));
        rmj_vec3 he = box->collider.data.box.half_extents;
        f32 dx = he.x - fabsf(local.x);
        f32 dy = he.y - fabsf(local.y);
        f32 dz = he.z - fabsf(local.z);
        rmj_vec3 ln = {0.0f, 0.0f, 0.0f};
        f32 min_d = dx;
        if (dx <= dy && dx <= dz) { ln.x = local.x >= 0 ? -1.0f : 1.0f; min_d = dx; }
        else if (dy <= dz) { ln.y = local.y >= 0 ? -1.0f : 1.0f; min_d = dy; }
        else { ln.z = local.z >= 0 ? -1.0f : 1.0f; min_d = dz; }
        n = rmj_quat_rotate(box->rot, ln);
        pen = sr + min_d;
    }
    if (flip) n = rmj_v3_scale(n, -1.0f);
    cp->pts[0].normal = n;
    cp->pts[0].penetration = pen;
    cp->pts[0].pos = cl;
    cp->pt_count = 1;
    return true;
}

static bool collide_box_box(const rmj_rigid_body* a, const rmj_rigid_body* b, contact_pair* cp) {
    rmj_mat4 ma = rmj_mat4_from_quat(a->rot);
    rmj_mat4 mb = rmj_mat4_from_quat(b->rot);
    rmj_vec3 ax[3] = {
        {ma.m[0], ma.m[1], ma.m[2]},
        {ma.m[4], ma.m[5], ma.m[6]},
        {ma.m[8], ma.m[9], ma.m[10]}
    };
    rmj_vec3 bx[3] = {
        {mb.m[0], mb.m[1], mb.m[2]},
        {mb.m[4], mb.m[5], mb.m[6]},
        {mb.m[8], mb.m[9], mb.m[10]}
    };
    f32 ea[3] = {a->collider.data.box.half_extents.x, a->collider.data.box.half_extents.y, a->collider.data.box.half_extents.z};
    f32 eb[3] = {b->collider.data.box.half_extents.x, b->collider.data.box.half_extents.y, b->collider.data.box.half_extents.z};

    rmj_vec3 to_b = rmj_v3_sub(b->pos, a->pos);
    f32 best_pen = 1e30f;
    rmj_vec3 best_axis = {0.0f, 1.0f, 0.0f};

    /* Test 6 face axes */
    for (int i = 0; i < 3; ++i) {
        rmj_vec3 L = ax[i];
        f32 ra = ea[i];
        f32 rb = eb[0] * fabsf(rmj_v3_dot(L, bx[0])) +
                 eb[1] * fabsf(rmj_v3_dot(L, bx[1])) +
                 eb[2] * fabsf(rmj_v3_dot(L, bx[2]));
        f32 dist = fabsf(rmj_v3_dot(to_b, L));
        f32 pen = (ra + rb) - dist;
        if (pen <= 0.0f) return false;
        if (pen < best_pen) {
            best_pen = pen;
            best_axis = (rmj_v3_dot(to_b, L) >= 0.0f) ? L : rmj_v3_scale(L, -1.0f);
        }
    }
    for (int i = 0; i < 3; ++i) {
        rmj_vec3 L = bx[i];
        f32 ra = ea[0] * fabsf(rmj_v3_dot(L, ax[0])) +
                 ea[1] * fabsf(rmj_v3_dot(L, ax[1])) +
                 ea[2] * fabsf(rmj_v3_dot(L, ax[2]));
        f32 rb = eb[i];
        f32 dist = fabsf(rmj_v3_dot(to_b, L));
        f32 pen = (ra + rb) - dist;
        if (pen <= 0.0f) return false;
        if (pen < best_pen) {
            best_pen = pen;
            best_axis = (rmj_v3_dot(to_b, L) >= 0.0f) ? L : rmj_v3_scale(L, -1.0f);
        }
    }

    /* Test 9 edge-edge cross axes */
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rmj_vec3 c = rmj_v3_cross(ax[i], bx[j]);
            f32 len2 = rmj_v3_len_sq(c);
            if (len2 < 1e-5f) continue;
            rmj_vec3 L = rmj_v3_scale(c, 1.0f / sqrtf(len2));
            f32 ra = ea[0] * fabsf(rmj_v3_dot(L, ax[0])) +
                     ea[1] * fabsf(rmj_v3_dot(L, ax[1])) +
                     ea[2] * fabsf(rmj_v3_dot(L, ax[2]));
            f32 rb = eb[0] * fabsf(rmj_v3_dot(L, bx[0])) +
                     eb[1] * fabsf(rmj_v3_dot(L, bx[1])) +
                     eb[2] * fabsf(rmj_v3_dot(L, bx[2]));
            f32 dist = fabsf(rmj_v3_dot(to_b, L));
            f32 pen = (ra + rb) - dist;
            if (pen <= 0.0f) return false;
            if (pen < best_pen * 0.98f) {
                best_pen = pen;
                best_axis = (rmj_v3_dot(to_b, L) >= 0.0f) ? L : rmj_v3_scale(L, -1.0f);
            }
        }
    }

    /* Generate up to 4 support vertices from both boxes projected along best_axis */
    u32 count = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                if (count >= 4) break;
                rmj_vec3 v_b = rmj_v3_add(b->pos, rmj_v3_add(
                    rmj_v3_scale(bx[0], (f32)sx * eb[0]),
                    rmj_v3_add(rmj_v3_scale(bx[1], (f32)sy * eb[1]), rmj_v3_scale(bx[2], (f32)sz * eb[2]))
                ));
                rmj_vec3 cl = closest_pt_obb(a, v_b);
                if (rmj_v3_len_sq(rmj_v3_sub(v_b, cl)) <= (best_pen + 0.02f) * (best_pen + 0.02f)) {
                    cp->pts[count].pos = rmj_v3_lerp(v_b, cl, 0.5f);
                    cp->pts[count].normal = best_axis;
                    cp->pts[count].penetration = best_pen;
                    count++;
                }
            }
        }
    }
    if (count == 0) {
        cp->pts[0].pos = rmj_v3_add(a->pos, rmj_v3_scale(to_b, 0.5f));
        cp->pts[0].normal = best_axis;
        cp->pts[0].penetration = best_pen;
        count = 1;
    }
    cp->pt_count = count;
    return true;
}

static bool collide_shape_plane(const rmj_rigid_body* body, const rmj_rigid_body* plane, contact_pair* cp, bool flip) {
    rmj_vec3 pn = rmj_v3_norm(plane->collider.data.plane.normal);
    f32 pd = plane->collider.data.plane.distance;
    rmj_vec3 n_out = flip ? pn : rmj_v3_scale(pn, -1.0f);

    if (body->collider.type == RMJ_SHAPE_SPHERE) {
        f32 r = body->collider.data.sphere.radius;
        f32 sdist = rmj_v3_dot(body->pos, pn) - pd;
        if (sdist >= r) return false;
        cp->pts[0].normal = n_out;
        cp->pts[0].penetration = r - sdist;
        cp->pts[0].pos = rmj_v3_sub(body->pos, rmj_v3_scale(pn, sdist));
        cp->pt_count = 1;
        return true;
    }
    if (body->collider.type == RMJ_SHAPE_CAPSULE) {
        f32 r = body->collider.data.capsule.radius;
        rmj_vec3 axis = rmj_quat_rotate(body->rot, rmj_v3(0.0f, body->collider.data.capsule.half_height, 0.0f));
        rmj_vec3 ends[2] = {rmj_v3_sub(body->pos, axis), rmj_v3_add(body->pos, axis)};
        u32 cnt = 0;
        for (int i = 0; i < 2; ++i) {
            f32 sdist = rmj_v3_dot(ends[i], pn) - pd;
            if (sdist < r) {
                cp->pts[cnt].normal = n_out;
                cp->pts[cnt].penetration = r - sdist;
                cp->pts[cnt].pos = rmj_v3_sub(ends[i], rmj_v3_scale(pn, sdist));
                cnt++;
            }
        }
        cp->pt_count = cnt;
        return cnt > 0;
    }
    if (body->collider.type == RMJ_SHAPE_BOX) {
        rmj_vec3 he = body->collider.data.box.half_extents;
        u32 cnt = 0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                for (int sz = -1; sz <= 1; sz += 2) {
                    rmj_vec3 local = {(f32)sx * he.x, (f32)sy * he.y, (f32)sz * he.z};
                    rmj_vec3 wp = rmj_v3_add(body->pos, rmj_quat_rotate(body->rot, local));
                    f32 sdist = rmj_v3_dot(wp, pn) - pd;
                    if (sdist < 0.0f && cnt < 4) {
                        cp->pts[cnt].normal = n_out;
                        cp->pts[cnt].penetration = -sdist;
                        cp->pts[cnt].pos = wp;
                        cnt++;
                    }
                }
            }
        }
        cp->pt_count = cnt;
        return cnt > 0;
    }
    return false;
}

static void capsule_endpoints(const rmj_rigid_body* b, rmj_vec3* out_a, rmj_vec3* out_b) {
    rmj_vec3 axis = rmj_quat_rotate(b->rot, rmj_v3(0.0f, b->collider.data.capsule.half_height, 0.0f));
    *out_a = rmj_v3_sub(b->pos, axis);
    *out_b = rmj_v3_add(b->pos, axis);
}

static bool detect_collision(const rmj_rigid_body* a, const rmj_rigid_body* b, contact_pair* cp) {
    memset(cp, 0, sizeof(*cp));

    if (a->collider.type == RMJ_SHAPE_PLANE && b->collider.type != RMJ_SHAPE_PLANE) {
        return collide_shape_plane(b, a, cp, true);
    }
    if (b->collider.type == RMJ_SHAPE_PLANE && a->collider.type != RMJ_SHAPE_PLANE) {
        return collide_shape_plane(a, b, cp, false);
    }
    if (a->collider.type == RMJ_SHAPE_PLANE && b->collider.type == RMJ_SHAPE_PLANE) {
        return false;
    }

    if (a->collider.type == RMJ_SHAPE_SPHERE && b->collider.type == RMJ_SHAPE_SPHERE) {
        return collide_sphere_sphere(a->pos, a->collider.data.sphere.radius,
                                     b->pos, b->collider.data.sphere.radius, cp);
    }
    if (a->collider.type == RMJ_SHAPE_SPHERE && b->collider.type == RMJ_SHAPE_BOX) {
        return collide_sphere_box(a->pos, a->collider.data.sphere.radius, b, cp, false);
    }
    if (a->collider.type == RMJ_SHAPE_BOX && b->collider.type == RMJ_SHAPE_SPHERE) {
        return collide_sphere_box(b->pos, b->collider.data.sphere.radius, a, cp, true);
    }
    if (a->collider.type == RMJ_SHAPE_BOX && b->collider.type == RMJ_SHAPE_BOX) {
        return collide_box_box(a, b, cp);
    }
    if (a->collider.type == RMJ_SHAPE_CAPSULE && b->collider.type == RMJ_SHAPE_CAPSULE) {
        rmj_vec3 a0, a1, b0, b1, c1, c2;
        capsule_endpoints(a, &a0, &a1);
        capsule_endpoints(b, &b0, &b1);
        closest_pts_segments(a0, a1, b0, b1, &c1, &c2);
        return collide_sphere_sphere(c1, a->collider.data.capsule.radius,
                                     c2, b->collider.data.capsule.radius, cp);
    }
    if (a->collider.type == RMJ_SHAPE_CAPSULE && b->collider.type == RMJ_SHAPE_SPHERE) {
        rmj_vec3 a0, a1;
        capsule_endpoints(a, &a0, &a1);
        rmj_vec3 cl = closest_pt_on_segment(a0, a1, b->pos);
        return collide_sphere_sphere(cl, a->collider.data.capsule.radius,
                                     b->pos, b->collider.data.sphere.radius, cp);
    }
    if (a->collider.type == RMJ_SHAPE_SPHERE && b->collider.type == RMJ_SHAPE_CAPSULE) {
        rmj_vec3 b0, b1;
        capsule_endpoints(b, &b0, &b1);
        rmj_vec3 cl = closest_pt_on_segment(b0, b1, a->pos);
        return collide_sphere_sphere(a->pos, a->collider.data.sphere.radius,
                                     cl, b->collider.data.capsule.radius, cp);
    }
    if (a->collider.type == RMJ_SHAPE_CAPSULE && b->collider.type == RMJ_SHAPE_BOX) {
        rmj_vec3 a0, a1;
        capsule_endpoints(a, &a0, &a1);
        rmj_vec3 cl = rmj_v3_lerp(a0, a1, 0.5f);
        for (int iter = 0; iter < 8; ++iter) {
            rmj_vec3 box_pt = closest_pt_obb(b, cl);
            cl = closest_pt_on_segment(a0, a1, box_pt);
        }
        return collide_sphere_box(cl, a->collider.data.capsule.radius, b, cp, false);
    }
    if (a->collider.type == RMJ_SHAPE_BOX && b->collider.type == RMJ_SHAPE_CAPSULE) {
        rmj_vec3 b0, b1;
        capsule_endpoints(b, &b0, &b1);
        rmj_vec3 cl = rmj_v3_lerp(b0, b1, 0.5f);
        for (int iter = 0; iter < 8; ++iter) {
            rmj_vec3 box_pt = closest_pt_obb(a, cl);
            cl = closest_pt_on_segment(b0, b1, box_pt);
        }
        return collide_sphere_box(cl, b->collider.data.capsule.radius, a, cp, true);
    }
    return false;
}

static bool bodies_share_disabled_joint(const rmj_physics_world* w, u32 id_a, u32 id_b) {
    for (u32 i = 0; i < w->joint_count; ++i) {
        const rmj_joint* j = &w->joints[i];
        if (!j->disable_self_collision) continue;
        if ((j->body_a == id_a && j->body_b == id_b) || (j->body_a == id_b && j->body_b == id_a)) {
            return true;
        }
    }
    return false;
}

static void solve_joint(rmj_physics_world* w, const rmj_joint* j, f32 dt) {
    int ia = find_body_index(w, j->body_a);
    int ib = find_body_index(w, j->body_b);
    if (ia < 0 || ib < 0) return;

    rmj_rigid_body* a = &w->bodies[ia];
    rmj_rigid_body* b = &w->bodies[ib];
    if (a->inv_mass == 0.0f && b->inv_mass == 0.0f) return;

    rmj_vec3 ra = rmj_quat_rotate(a->rot, j->local_anchor_a);
    rmj_vec3 rb = rmj_quat_rotate(b->rot, j->local_anchor_b);
    rmj_vec3 pa = rmj_v3_add(a->pos, ra);
    rmj_vec3 pb = rmj_v3_add(b->pos, rb);

    rmj_vec3 diff = rmj_v3_sub(pb, pa);
    f32 dist = rmj_v3_len(diff);

    rmj_vec3 va = rmj_v3_add(a->vel, rmj_v3_cross(a->ang_vel, ra));
    rmj_vec3 vb = rmj_v3_add(b->vel, rmj_v3_cross(b->ang_vel, rb));
    rmj_vec3 rel_v = rmj_v3_sub(vb, va);

    if (j->type == RMJ_JOINT_DISTANCE) {
        if (dist < 1e-6f) return;
        rmj_vec3 n = rmj_v3_scale(diff, 1.0f / dist);
        f32 err = dist - j->target_distance;
        f32 bias = (j->stiffness * 0.25f / dt) * err;

        rmj_vec3 rxa = rmj_v3_cross(ra, n);
        rmj_vec3 rxb = rmj_v3_cross(rb, n);
        f32 k = a->inv_mass + b->inv_mass +
                rmj_v3_dot(rxa, apply_world_inv_inertia(a, rxa)) +
                rmj_v3_dot(rxb, apply_world_inv_inertia(b, rxb));
        if (k < 1e-7f) return;

        f32 lambda = -(rmj_v3_dot(rel_v, n) + bias) / k;
        lambda = RMJ_CLAMP(lambda, -j->max_impulse, j->max_impulse);
        rmj_vec3 imp = rmj_v3_scale(n, lambda);

        a->vel = rmj_v3_sub(a->vel, rmj_v3_scale(imp, a->inv_mass));
        a->ang_vel = rmj_v3_sub(a->ang_vel, apply_world_inv_inertia(a, rmj_v3_cross(ra, imp)));
        b->vel = rmj_v3_add(b->vel, rmj_v3_scale(imp, b->inv_mass));
        b->ang_vel = rmj_v3_add(b->ang_vel, apply_world_inv_inertia(b, rmj_v3_cross(rb, imp)));
    } else {
        /* Ball-Socket & Hinge positional anchor enforcement along 3 axes */
        rmj_vec3 bias = rmj_v3_scale(diff, j->stiffness * 0.25f / dt);
        rmj_vec3 target_dv = rmj_v3_add(rel_v, bias);
        f32 k_approx = a->inv_mass + b->inv_mass + 0.05f;
        rmj_vec3 imp = rmj_v3_scale(target_dv, -1.0f / k_approx);

        a->vel = rmj_v3_sub(a->vel, rmj_v3_scale(imp, a->inv_mass));
        a->ang_vel = rmj_v3_sub(a->ang_vel, apply_world_inv_inertia(a, rmj_v3_cross(ra, imp)));
        b->vel = rmj_v3_add(b->vel, rmj_v3_scale(imp, b->inv_mass));
        b->ang_vel = rmj_v3_add(b->ang_vel, apply_world_inv_inertia(b, rmj_v3_cross(rb, imp)));

        if (j->type == RMJ_JOINT_HINGE) {
            rmj_vec3 ax_a = rmj_quat_rotate(a->rot, j->local_axis_a);
            rmj_vec3 ax_b = rmj_quat_rotate(b->rot, j->local_axis_a);
            rmj_vec3 align_err = rmj_v3_cross(ax_a, ax_b);
            a->ang_vel = rmj_v3_add(a->ang_vel, rmj_v3_scale(align_err, 0.15f));
            b->ang_vel = rmj_v3_sub(b->ang_vel, rmj_v3_scale(align_err, 0.15f));
        }
    }
}

static void step_substep(rmj_physics_world* w, f32 sub_dt) {
    /* 1. Integrate forces -> velocities */
    for (u32 i = 0; i < w->body_count; ++i) {
        rmj_rigid_body* b = &w->bodies[i];
        if (b->inv_mass == 0.0f) continue;

        rmj_vec3 acc = rmj_v3_add(w->gravity, rmj_v3_scale(b->force_accum, b->inv_mass));
        b->vel = rmj_v3_add(b->vel, rmj_v3_scale(acc, sub_dt));
        b->ang_vel = rmj_v3_add(b->ang_vel, rmj_v3_scale(apply_world_inv_inertia(b, b->torque_accum), sub_dt));

        f32 ld = RMJ_MAX(0.0f, 1.0f - b->linear_damping * sub_dt);
        f32 ad = RMJ_MAX(0.0f, 1.0f - b->angular_damping * sub_dt);
        b->vel = rmj_v3_scale(b->vel, ld);
        b->ang_vel = rmj_v3_scale(b->ang_vel, ad);

        b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        update_body_aabb(b);
    }

    /* 2. Broadphase + Narrowphase contact generation */
    w->contact_count = 0;
    for (u32 i = 0; i < w->body_count; ++i) {
        for (u32 j = i + 1; j < w->body_count; ++j) {
            rmj_rigid_body* a = &w->bodies[i];
            rmj_rigid_body* b = &w->bodies[j];
            if (a->inv_mass == 0.0f && b->inv_mass == 0.0f) continue;
            if ((a->layer_mask & b->collide_mask) == 0 || (b->layer_mask & a->collide_mask) == 0) continue;
            if (!aabb_overlap(a->world_aabb, b->world_aabb)) continue;
            if (bodies_share_disabled_joint(w, a->id, b->id)) continue;

            if (w->contact_count >= MAX_CONTACTS_PER_STEP) break;
            contact_pair cp;
            if (detect_collision(a, b, &cp)) {
                cp.idx_a = i;
                cp.idx_b = j;
                w->contacts[w->contact_count++] = cp;
            }
        }
    }

    /* 3. Sequential Impulse Solver (Contacts + Joints) */
    const f32 baumgarte = 0.22f;
    const f32 slop = 0.004f;

    for (u32 iter = 0; iter < w->solver_iterations; ++iter) {
        for (u32 c = 0; c < w->contact_count; ++c) {
            contact_pair* cp = &w->contacts[c];
            rmj_rigid_body* a = &w->bodies[cp->idx_a];
            rmj_rigid_body* b = &w->bodies[cp->idx_b];
            f32 e = (iter == 0) ? RMJ_MAX(a->restitution, b->restitution) : 0.0f;
            f32 mu = sqrtf(RMJ_MAX(0.0f, a->friction * b->friction));

            for (u32 p = 0; p < cp->pt_count; ++p) {
                rmj_contact_point* pt = &cp->pts[p];
                rmj_vec3 ra = rmj_v3_sub(pt->pos, a->pos);
                rmj_vec3 rb = rmj_v3_sub(pt->pos, b->pos);

                rmj_vec3 va = rmj_v3_add(a->vel, rmj_v3_cross(a->ang_vel, ra));
                rmj_vec3 vb = rmj_v3_add(b->vel, rmj_v3_cross(b->ang_vel, rb));
                rmj_vec3 rv = rmj_v3_sub(vb, va);

                f32 vn = rmj_v3_dot(rv, pt->normal);
                rmj_vec3 rxa = rmj_v3_cross(ra, pt->normal);
                rmj_vec3 rxb = rmj_v3_cross(rb, pt->normal);
                f32 k_n = a->inv_mass + b->inv_mass +
                          rmj_v3_dot(rxa, apply_world_inv_inertia(a, rxa)) +
                          rmj_v3_dot(rxb, apply_world_inv_inertia(b, rxb));
                if (k_n < 1e-7f) continue;

                f32 pos_bias = (baumgarte / sub_dt) * RMJ_MAX(pt->penetration - slop, 0.0f);
                f32 bounce_bias = (vn < -1.0f) ? (-e * vn) : 0.0f;
                f32 d_lambda = (-vn + RMJ_MAX(pos_bias, bounce_bias)) / k_n;

                f32 old_imp = pt->normal_impulse;
                pt->normal_impulse = RMJ_MAX(old_imp + d_lambda, 0.0f);
                f32 apply_n = pt->normal_impulse - old_imp;

                rmj_vec3 imp_n = rmj_v3_scale(pt->normal, apply_n);
                a->vel = rmj_v3_sub(a->vel, rmj_v3_scale(imp_n, a->inv_mass));
                a->ang_vel = rmj_v3_sub(a->ang_vel, apply_world_inv_inertia(a, rmj_v3_cross(ra, imp_n)));
                b->vel = rmj_v3_add(b->vel, rmj_v3_scale(imp_n, b->inv_mass));
                b->ang_vel = rmj_v3_add(b->ang_vel, apply_world_inv_inertia(b, rmj_v3_cross(rb, imp_n)));

                /* Friction impulse along tangent */
                va = rmj_v3_add(a->vel, rmj_v3_cross(a->ang_vel, ra));
                vb = rmj_v3_add(b->vel, rmj_v3_cross(b->ang_vel, rb));
                rv = rmj_v3_sub(vb, va);
                rmj_vec3 t = rmj_v3_sub(rv, rmj_v3_scale(pt->normal, rmj_v3_dot(rv, pt->normal)));
                f32 tlen = rmj_v3_len(t);
                if (tlen > 1e-5f) {
                    t = rmj_v3_scale(t, 1.0f / tlen);
                    rmj_vec3 trxa = rmj_v3_cross(ra, t);
                    rmj_vec3 trxb = rmj_v3_cross(rb, t);
                    f32 k_t = a->inv_mass + b->inv_mass +
                              rmj_v3_dot(trxa, apply_world_inv_inertia(a, trxa)) +
                              rmj_v3_dot(trxb, apply_world_inv_inertia(b, trxb));
                    if (k_t > 1e-7f) {
                        f32 jt = -rmj_v3_dot(rv, t) / k_t;
                        f32 max_f = mu * pt->normal_impulse;
                        f32 old_t = pt->tangent_impulse[0];
                        pt->tangent_impulse[0] = RMJ_CLAMP(old_t + jt, -max_f, max_f);
                        f32 apply_t = pt->tangent_impulse[0] - old_t;
                        rmj_vec3 imp_t = rmj_v3_scale(t, apply_t);
                        a->vel = rmj_v3_sub(a->vel, rmj_v3_scale(imp_t, a->inv_mass));
                        a->ang_vel = rmj_v3_sub(a->ang_vel, apply_world_inv_inertia(a, rmj_v3_cross(ra, imp_t)));
                        b->vel = rmj_v3_add(b->vel, rmj_v3_scale(imp_t, b->inv_mass));
                        b->ang_vel = rmj_v3_add(b->ang_vel, apply_world_inv_inertia(b, rmj_v3_cross(rb, imp_t)));
                    }
                }
            }
        }

        for (u32 j = 0; j < w->joint_count; ++j) {
            solve_joint(w, &w->joints[j], sub_dt);
        }
    }

    /* 4. Semi-implicit Euler position & quaternion orientation integration */
    for (u32 i = 0; i < w->body_count; ++i) {
        rmj_rigid_body* b = &w->bodies[i];
        if (b->inv_mass == 0.0f) continue;

        b->pos = rmj_v3_add(b->pos, rmj_v3_scale(b->vel, sub_dt));
        rmj_quat dq = {
            b->ang_vel.x * 0.5f * sub_dt,
            b->ang_vel.y * 0.5f * sub_dt,
            b->ang_vel.z * 0.5f * sub_dt,
            0.0f
        };
        rmj_quat spin = rmj_quat_mul(dq, b->rot);
        b->rot = rmj_quat_norm((rmj_quat){
            b->rot.x + spin.x,
            b->rot.y + spin.y,
            b->rot.z + spin.z,
            b->rot.w + spin.w
        });
        update_body_aabb(b);
    }
}

void rmj_physics_step(rmj_physics_world* world, f32 dt) {
    if (!world || dt <= 0.0f) return;
    u64 t0 = rmj_time_ns();

    world->accumulator += RMJ_MIN(dt, 0.1f);
    u32 steps_taken = 0;
    while (world->accumulator >= world->fixed_dt && steps_taken < 4) {
        f32 sub_dt = world->fixed_dt / (f32)world->substeps;
        for (u32 s = 0; s < world->substeps; ++s) {
            step_substep(world, sub_dt);
        }
        world->accumulator -= world->fixed_dt;
        steps_taken++;
    }

    u32 active = 0;
    for (u32 i = 0; i < world->body_count; ++i) {
        if (world->bodies[i].inv_mass > 0.0f) active++;
    }

    world->stats.body_count = world->body_count;
    world->stats.active_bodies = active;
    world->stats.joint_count = world->joint_count;
    world->stats.contact_count = world->contact_count;
    world->stats.substeps_last_step = steps_taken * world->substeps;
    world->stats.step_time_ms = (f64)(rmj_time_ns() - t0) * 1e-6;
}

static bool ray_sphere(rmj_ray ray, rmj_vec3 center, f32 radius, f32* out_t, rmj_vec3* out_n) {
    rmj_vec3 oc = rmj_v3_sub(ray.origin, center);
    f32 b = rmj_v3_dot(oc, ray.dir);
    f32 c = rmj_v3_dot(oc, oc) - radius * radius;
    f32 disc = b * b - c;
    if (disc < 0.0f) return false;
    f32 sq = sqrtf(disc);
    f32 t = -b - sq;
    if (t < ray.t_min) t = -b + sq;
    if (t < ray.t_min || t > ray.t_max) return false;
    *out_t = t;
    rmj_vec3 hp = rmj_v3_add(ray.origin, rmj_v3_scale(ray.dir, t));
    *out_n = rmj_v3_norm(rmj_v3_sub(hp, center));
    return true;
}

static bool ray_capsule(rmj_ray ray, rmj_vec3 p0, rmj_vec3 p1, f32 radius, f32* out_t, rmj_vec3* out_n) {
    rmj_vec3 ba = rmj_v3_sub(p1, p0);
    f32 ba_len2 = rmj_v3_len_sq(ba);
    if (ba_len2 < 1e-8f) {
        return ray_sphere(ray, p0, radius, out_t, out_n);
    }
    rmj_vec3 oa = rmj_v3_sub(ray.origin, p0);
    f32 baba = ba_len2;
    f32 bard = rmj_v3_dot(ba, ray.dir);
    f32 baoa = rmj_v3_dot(ba, oa);
    f32 rdoa = rmj_v3_dot(ray.dir, oa);
    f32 oaoa = rmj_v3_dot(oa, oa);

    bool hit = false;
    f32 best_t = ray.t_max + 1.0f;
    rmj_vec3 best_n = {0.0f, 1.0f, 0.0f};

    /* Infinite cylinder clipped to [0, baba] */
    f32 a = baba - bard * bard;
    f32 b = baba * rdoa - baoa * bard;
    f32 c = baba * oaoa - baoa * baoa - radius * radius * baba;
    if (fabsf(a) > 1e-6f) {
        f32 disc = b * b - a * c;
        if (disc >= 0.0f) {
            f32 sq = sqrtf(disc);
            f32 ts[2] = {(-b - sq) / a, (-b + sq) / a};
            for (int k = 0; k < 2; ++k) {
                f32 t = ts[k];
                if (t < ray.t_min || t > ray.t_max || t >= best_t) continue;
                f32 y = baoa + t * bard;
                if (y >= 0.0f && y <= baba) {
                    rmj_vec3 hp = rmj_v3_add(ray.origin, rmj_v3_scale(ray.dir, t));
                    rmj_vec3 axis_pt = rmj_v3_add(p0, rmj_v3_scale(ba, y / baba));
                    best_t = t;
                    best_n = rmj_v3_norm(rmj_v3_sub(hp, axis_pt));
                    hit = true;
                    break;
                }
            }
        }
    }

    /* End caps */
    rmj_vec3 caps[2] = {p0, p1};
    for (int k = 0; k < 2; ++k) {
        f32 ct = 0.0f;
        rmj_vec3 cn = {0.0f, 1.0f, 0.0f};
        if (ray_sphere(ray, caps[k], radius, &ct, &cn) && ct < best_t) {
            best_t = ct;
            best_n = cn;
            hit = true;
        }
    }

    if (hit) {
        *out_t = best_t;
        *out_n = best_n;
    }
    return hit;
}

static bool ray_obb(rmj_ray ray, const rmj_rigid_body* box, f32 pad_radius, f32* out_t, rmj_vec3* out_n) {
    rmj_quat inv_q = {-box->rot.x, -box->rot.y, -box->rot.z, box->rot.w};
    rmj_vec3 lo = rmj_quat_rotate(inv_q, rmj_v3_sub(ray.origin, box->pos));
    rmj_vec3 ld = rmj_quat_rotate(inv_q, ray.dir);
    rmj_vec3 he = rmj_v3_add(box->collider.data.box.half_extents, rmj_v3(pad_radius, pad_radius, pad_radius));

    f32 tmin = ray.t_min, tmax = ray.t_max;
    rmj_vec3 ln = {0.0f, 1.0f, 0.0f};
    f32* o_arr = &lo.x;
    f32* d_arr = &ld.x;
    f32* h_arr = &he.x;

    for (int i = 0; i < 3; ++i) {
        if (fabsf(d_arr[i]) < 1e-7f) {
            if (o_arr[i] < -h_arr[i] || o_arr[i] > h_arr[i]) return false;
        } else {
            f32 inv = 1.0f / d_arr[i];
            f32 t1 = (-h_arr[i] - o_arr[i]) * inv;
            f32 t2 = ( h_arr[i] - o_arr[i]) * inv;
            rmj_vec3 n1 = {0, 0, 0};
            (&n1.x)[i] = (inv >= 0.0f) ? -1.0f : 1.0f;
            if (t1 > t2) { f32 tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) { tmin = t1; ln = n1; }
            if (t2 < tmax) { tmax = t2; }
            if (tmin > tmax) return false;
        }
    }
    *out_t = tmin;
    *out_n = rmj_quat_rotate(box->rot, ln);
    return true;
}

static rmj_physics_hit sphere_sweep_range(
    const rmj_physics_world* world,
    rmj_vec3 start,
    rmj_vec3 dir,
    f32 radius,
    f32 t_min,
    f32 max_dist,
    u32 layer_mask,
    u32 ignore_body_id
) {
    rmj_physics_hit best;
    memset(&best, 0, sizeof(best));
    best.distance = max_dist;
    if (!world) return best;

    rmj_ray ray = {start, rmj_v3_norm(dir), t_min, max_dist};
    for (u32 i = 0; i < world->body_count; ++i) {
        const rmj_rigid_body* b = &world->bodies[i];
        if (b->id == ignore_body_id) continue;
        if (layer_mask && (b->layer_mask & layer_mask) == 0) continue;

        f32 t = 0.0f;
        rmj_vec3 n = {0.0f, 1.0f, 0.0f};
        bool hit = false;

        switch (b->collider.type) {
            case RMJ_SHAPE_SPHERE:
                hit = ray_sphere(ray, b->pos, b->collider.data.sphere.radius + radius, &t, &n);
                break;
            case RMJ_SHAPE_BOX:
                hit = ray_obb(ray, b, radius, &t, &n);
                break;
            case RMJ_SHAPE_CAPSULE: {
                rmj_vec3 p0, p1;
                capsule_endpoints(b, &p0, &p1);
                hit = ray_capsule(ray, p0, p1, b->collider.data.capsule.radius + radius, &t, &n);
                break;
            }
            case RMJ_SHAPE_PLANE: {
                rmj_vec3 pn = rmj_v3_norm(b->collider.data.plane.normal);
                f32 denom = rmj_v3_dot(ray.dir, pn);
                if (fabsf(denom) > 1e-6f) {
                    f32 dist = ((b->collider.data.plane.distance + radius) - rmj_v3_dot(ray.origin, pn)) / denom;
                    if (dist >= ray.t_min && dist <= ray.t_max) {
                        t = dist;
                        n = pn;
                        hit = true;
                    }
                }
                break;
            }
        }

        if (hit && t < best.distance) {
            best.hit = true;
            best.body_id = b->id;
            best.distance = t;
            best.point = rmj_v3_add(ray.origin, rmj_v3_scale(ray.dir, t));
            best.normal = n;
        }
    }
    return best;
}

rmj_physics_hit rmj_physics_sphere_sweep(
    const rmj_physics_world* world,
    rmj_vec3 start,
    rmj_vec3 dir,
    f32 radius,
    f32 max_dist,
    u32 layer_mask,
    u32 ignore_body_id
) {
    return sphere_sweep_range(world, start, dir, radius, 0.0f, max_dist, layer_mask, ignore_body_id);
}

rmj_physics_hit rmj_physics_raycast(const rmj_physics_world* world, rmj_ray ray, u32 layer_mask, u32 ignore_body_id) {
    return sphere_sweep_range(world, ray.origin, ray.dir, 0.0f, ray.t_min, ray.t_max, layer_mask, ignore_body_id);
}

rmj_physics_stats rmj_physics_get_stats(const rmj_physics_world* world) {
    if (!world) {
        rmj_physics_stats empty = {0};
        return empty;
    }
    return world->stats;
}

void rmj_physics_set_gravity(rmj_physics_world* world, rmj_vec3 gravity) {
    if (world) world->gravity = gravity;
}

rmj_vec3 rmj_physics_get_gravity(const rmj_physics_world* world) {
    return world ? world->gravity : rmj_v3(0.0f, -9.81f, 0.0f);
}

void rmj_vehicle_init(rmj_vehicle* v, u32 chassis_body_id, bool offroad_truck) {
    if (!v) return;
    memset(v, 0, sizeof(*v));
    v->chassis_body_id = chassis_body_id;
    v->wheel_radius = offroad_truck ? 0.50f : 0.40f;
    v->suspension_rest = offroad_truck ? 0.65f : 0.45f;
    v->spring_stiffness = offroad_truck ? 38000.0f : 34000.0f;
    v->spring_damping = offroad_truck ? 4800.0f : 4200.0f;
    v->max_engine_force = offroad_truck ? 16500.0f : 19500.0f;
    v->max_brake_force = 24000.0f;
    v->max_steer_rad = 0.56f;
    v->gear = 1;
    v->rpm = 900.0f;

    f32 track_x = offroad_truck ? 1.05f : 0.96f;
    f32 front_z = -1.42f;
    f32 rear_z = 1.42f;
    f32 mount_y = -0.10f;

    v->wheels[0].local_offset = rmj_v3(-track_x, mount_y, front_z);
    v->wheels[0].is_front_steer = true;  v->wheels[0].is_driven = offroad_truck;
    v->wheels[1].local_offset = rmj_v3( track_x, mount_y, front_z);
    v->wheels[1].is_front_steer = true;  v->wheels[1].is_driven = offroad_truck;
    v->wheels[2].local_offset = rmj_v3(-track_x, mount_y, rear_z);
    v->wheels[2].is_front_steer = false; v->wheels[2].is_driven = true;
    v->wheels[3].local_offset = rmj_v3( track_x, mount_y, rear_z);
    v->wheels[3].is_front_steer = false; v->wheels[3].is_driven = true;
    for (int i = 0; i < 4; ++i) v->wheels[i].prev_length = v->suspension_rest;
}

void rmj_vehicle_set_input(rmj_vehicle* v, f32 throttle, f32 steering, bool handbrake, bool nitro_boost) {
    if (!v) return;
    v->throttle = RMJ_CLAMP(throttle, -1.0f, 1.0f);
    v->steering = RMJ_CLAMP(steering, -1.0f, 1.0f);
    v->handbrake = handbrake;
    v->nitro_boost = nitro_boost;
}

void rmj_vehicle_step(
    rmj_vehicle* v,
    rmj_physics_world* world,
    f32 dt,
    f32 (*sample_terrain)(const void*, f32, f32),
    const void* terrain_ctx
) {
    if (!v || !world || dt <= 0.0f) return;
    rmj_rigid_body* ch = rmj_physics_get_body(world, v->chassis_body_id);
    if (!ch || ch->inv_mass <= 0.0f) return;
    ch->flags &= ~RMJ_BODY_SLEEPING;

    rmj_vec3 fwd = rmj_v3_norm(rmj_quat_rotate(ch->rot, rmj_v3(0.0f, 0.0f, -1.0f)));
    rmj_vec3 up  = rmj_v3_norm(rmj_quat_rotate(ch->rot, rmj_v3(0.0f, 1.0f,  0.0f)));
    rmj_vec3 right = rmj_v3_norm(rmj_quat_rotate(ch->rot, rmj_v3(1.0f, 0.0f, 0.0f)));
    rmj_vec3 ray_dir = rmj_v3_scale(up, -1.0f);

    f32 fwd_speed = rmj_v3_dot(ch->vel, fwd);
    v->speed_mps = fwd_speed;
    f32 abs_speed = fabsf(fwd_speed);
    f32 steer_scale = 1.0f / (1.0f + abs_speed * 0.045f);
    f32 steer_ang = v->steering * v->max_steer_rad * steer_scale;
    f32 ray_len = v->suspension_rest + v->wheel_radius;

    for (int i = 0; i < 4; ++i) {
        rmj_vehicle_wheel* w = &v->wheels[i];
        rmj_vec3 mount_w = rmj_v3_add(ch->pos, rmj_quat_rotate(ch->rot, w->local_offset));
        rmj_ray ray = {mount_w, ray_dir, 0.0f, ray_len};
        rmj_physics_hit hit = rmj_physics_raycast(world, ray, 0U, v->chassis_body_id);

        f32 hit_dist = hit.hit ? hit.distance : (ray_len + 10.0f);
        rmj_vec3 hit_pt = hit.point;
        if (sample_terrain && terrain_ctx) {
            f32 th = sample_terrain(terrain_ctx, mount_w.x, mount_w.z);
            f32 td = mount_w.y - th;
            if (td >= -0.35f && td < hit_dist) {
                hit_dist = RMJ_MAX(0.0f, td);
                hit_pt = rmj_v3(mount_w.x, th, mount_w.z);
                hit.hit = true;
            }
        }

        if (hit.hit && hit_dist <= ray_len) {
            w->grounded = true;
            w->contact_point = hit_pt;
            f32 cur_len = RMJ_CLAMP(hit_dist - v->wheel_radius, 0.0f, v->suspension_rest);
            f32 comp = RMJ_CLAMP(1.0f - (cur_len / RMJ_MAX(v->suspension_rest, 0.05f)), 0.0f, 1.0f);
            f32 vel_spring = (w->prev_length - cur_len) / RMJ_MAX(dt, 1e-4f);
            w->prev_length = cur_len;
            w->compression = comp;

            f32 susp_f = v->spring_stiffness * (v->suspension_rest - cur_len) + v->spring_damping * vel_spring;
            susp_f = RMJ_CLAMP(susp_f, 0.0f, ch->mass * 32.0f);
            rmj_physics_apply_impulse(world, v->chassis_body_id, rmj_v3_scale(up, susp_f * dt), mount_w);

            f32 w_steer = w->is_front_steer ? steer_ang : 0.0f;
            w->steer_angle = w_steer;
            rmj_quat sq = rmj_quat_from_axis_angle(up, w_steer);
            rmj_vec3 w_fwd = rmj_v3_norm(rmj_quat_rotate(sq, fwd));
            rmj_vec3 w_right = rmj_v3_norm(rmj_quat_rotate(sq, right));

            rmj_vec3 r_arm = rmj_v3_sub(mount_w, ch->pos);
            rmj_vec3 pt_vel = rmj_v3_add(ch->vel, rmj_v3_cross(ch->ang_vel, r_arm));

            /* Drive / Brake / Rolling resistance */
            f32 drive_f = 0.0f;
            if (w->is_driven) {
                f32 boost = v->nitro_boost ? 1.85f : 1.0f;
                if (fabsf(v->throttle) > 0.05f) {
                    if (v->throttle * fwd_speed < -1.5f) {
                        drive_f = v->throttle * v->max_brake_force * 0.35f;
                    } else {
                        drive_f = v->throttle * v->max_engine_force * boost * 0.35f;
                    }
                }
            }
            if (v->handbrake && !w->is_front_steer) {
                drive_f += -RMJ_CLAMP(rmj_v3_dot(pt_vel, w_fwd), -10.0f, 10.0f) * ch->mass * 2.5f;
            }
            drive_f -= rmj_v3_dot(pt_vel, w_fwd) * 14.0f;
            rmj_physics_apply_impulse(world, v->chassis_body_id, rmj_v3_scale(w_fwd, drive_f * dt), hit_pt);

            /* Lateral cornering grip (reduced on handbrake rear axle for drifting) */
            f32 lat_vel = rmj_v3_dot(pt_vel, w_right);
            f32 grip = (v->handbrake && !w->is_front_steer) ? 2.2f : 8.5f;
            f32 lat_f = -lat_vel * (ch->mass * 0.25f) * grip;
            lat_f = RMJ_CLAMP(lat_f, -ch->mass * 18.0f, ch->mass * 18.0f);
            rmj_physics_apply_impulse(world, v->chassis_body_id, rmj_v3_scale(w_right, lat_f * dt), mount_w);
        } else {
            w->grounded = false;
            w->compression = 0.0f;
            w->prev_length = v->suspension_rest;
            w->steer_angle = w->is_front_steer ? steer_ang : 0.0f;
        }
        w->spin_angle += (fwd_speed / RMJ_MAX(v->wheel_radius, 0.1f)) * dt;
    }

    /* Gentle anti-roll / upright stabilizing torque */
    if (up.y < 0.75f) {
        rmj_vec3 corr = rmj_v3_cross(up, rmj_v3(0.0f, 1.0f, 0.0f));
        ch->ang_vel = rmj_v3_add(ch->ang_vel, rmj_v3_scale(corr, 4.0f * dt));
    }
    ch->ang_vel = rmj_v3_scale(ch->ang_vel, RMJ_MAX(0.0f, 1.0f - 1.4f * dt));

    f32 kmh = abs_speed * 3.6f;
    v->gear = (v->throttle < -0.1f && fwd_speed < -0.5f) ? -1 : RMJ_CLAMP(1 + (int)(kmh / 26.0f), 1, 6);
    f32 gear_frac = fmodf(kmh, 26.0f) / 26.0f;
    v->rpm = RMJ_CLAMP(950.0f + gear_frac * 5600.0f + fabsf(v->throttle) * 1400.0f + (v->nitro_boost ? 900.0f : 0.0f), 850.0f, 8200.0f);
}
