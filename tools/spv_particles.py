"""
SPIR-V 1.0 GPU Compute Shader for Ramanuj Engine Particle Simulation.
Dispatched directly on Vulkan compute-capable GPUs (e.g. AMD RADV / NVIDIA / Intel).
"""
from spv_y2_shaders import (
    SpvHelper,
    OpName, OpDecorate, OpMemberDecorate,
    OpTypeVector, OpTypeStruct, OpTypeFunction,
    OpVariable, OpAccessChain,
    OpConvertUToF, OpIAdd, OpIMul,
    OpFOrdLessThan, OpFOrdGreaterThan, OpFOrdGreaterThanEqual, OpLogicalAnd, OpSelect,
    OpLabel, OpBranch, OpBranchConditional, OpSelectionMerge, OpReturn,
    OpCapability, OpMemoryModel, OpEntryPoint, OpExecutionMode,
    CapShader, SCUniform, SCInput, SCPushConstant,
    DecBuiltIn, DecBinding, DecDescriptorSet, DecBufferBlock, DecBlock, DecOffset, DecArrayStride,
)

# Extra SPIR-V opcodes/constants not exported by spv_y2_shaders.py
OpTypeRuntimeArray = 29
OpFunction = 54
OpFunctionEnd = 56
ExecGLCompute = 5
ModeLocalSize = 17
BuiltInGlobalInvocationId = 28

# GLSL.std.450 trig instructions (SPIR-V spec)
GLSL_Sin = 13
GLSL_Cos = 14


def make_particle_sim_comp(builder_cls):
    from gen_spirv import encode_str
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)  # Logical, GLSL450
    h = SpvHelper(b)

    # Storage buffer: layout(std430, set=0, binding=0) buffer Particles { vec4 data[]; };
    t_rt_v4 = b.id()
    b.inst(b.types_consts, OpTypeRuntimeArray, t_rt_v4, h.t_v4)
    b.inst(b.annotations, OpDecorate, t_rt_v4, DecArrayStride, 16)

    t_buf = b.id()
    b.inst(b.types_consts, OpTypeStruct, t_buf, t_rt_v4)
    b.inst(b.annotations, OpDecorate, t_buf, DecBufferBlock)
    b.inst(b.annotations, OpMemberDecorate, t_buf, 0, DecOffset, 0)

    v_buf = b.id()
    b.inst(b.globals, OpVariable, h.ptr(SCUniform, t_buf), v_buf, SCUniform)
    b.inst(b.annotations, OpDecorate, v_buf, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_buf, DecBinding, 0)

    # Push constants: 4 x vec4 = 64 bytes
    # p0 = (dt, sim_time, gravity, drag)
    # p1 = (vortex, bounce, float(count), floor_y)
    # p2 = (emitter_x, emitter_y, emitter_z, speed)
    # p3 = (spread, base_life, base_size, turbulence)
    t_pc = b.id()
    b.inst(b.types_consts, OpTypeStruct, t_pc, h.t_v4, h.t_v4, h.t_v4, h.t_v4)
    b.inst(b.annotations, OpDecorate, t_pc, DecBlock)
    for m in range(4):
        b.inst(b.annotations, OpMemberDecorate, t_pc, m, DecOffset, m * 16)

    v_pc = b.id()
    b.inst(b.globals, OpVariable, h.ptr(SCPushConstant, t_pc), v_pc, SCPushConstant)

    # Built-in GlobalInvocationID
    t_v3u = b.id()
    b.inst(b.types_consts, OpTypeVector, t_v3u, h.t_u32, 3)
    v_gid = b.id()
    b.inst(b.globals, OpVariable, h.ptr(SCInput, t_v3u), v_gid, SCInput)
    b.inst(b.annotations, OpDecorate, v_gid, DecBuiltIn, BuiltInGlobalInvocationId)

    # Function main
    t_fn = h.t_fn
    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecGLCompute, fn, *encode_str("main"), v_gid)
    b.inst(b.exec_modes, OpExecutionMode, fn, ModeLocalSize, 64, 1, 1)

    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, t_fn)
    lbl_entry = b.id()
    b.inst(b.funcs, OpLabel, lbl_entry)

    # Load GlobalInvocationID.x
    gid = h.load(t_v3u, v_gid)
    idx_u = h.ext(h.t_u32, gid, 0)
    idx_f = h.op(OpConvertUToF, h.t_f32, idx_u)

    # Load push constants
    p0 = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(0)))
    p1 = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(1)))
    p2 = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(2)))
    p3 = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(3)))

    dt        = h.ext(h.t_f32, p0, 0)
    sim_time  = h.ext(h.t_f32, p0, 1)
    gravity   = h.ext(h.t_f32, p0, 2)
    drag      = h.ext(h.t_f32, p0, 3)

    vortex    = h.ext(h.t_f32, p1, 0)
    bounce    = h.ext(h.t_f32, p1, 1)
    count_f   = h.ext(h.t_f32, p1, 2)
    floor_y   = h.ext(h.t_f32, p1, 3)

    em_x      = h.ext(h.t_f32, p2, 0)
    em_y      = h.ext(h.t_f32, p2, 1)
    em_z      = h.ext(h.t_f32, p2, 2)
    speed     = h.ext(h.t_f32, p2, 3)

    spread    = h.ext(h.t_f32, p3, 0)
    base_life = h.ext(h.t_f32, p3, 1)
    base_size = h.ext(h.t_f32, p3, 2)
    turb      = h.ext(h.t_f32, p3, 3)

    # Bounds check: if (idx_f >= count_f) return;
    oob = h.op(OpFOrdGreaterThanEqual, h.t_bool, idx_f, count_f)
    lbl_oob = b.id()
    lbl_ok = b.id()
    lbl_end_fn = b.id()
    b.inst(b.funcs, OpSelectionMerge, lbl_end_fn, 0)
    b.inst(b.funcs, OpBranchConditional, oob, lbl_oob, lbl_ok)

    b.inst(b.funcs, OpLabel, lbl_oob)
    b.inst(b.funcs, OpReturn)

    b.inst(b.funcs, OpLabel, lbl_ok)
    base_u = h.op(OpIMul, h.t_u32, idx_u, h.cu(3))
    ptr_p = h.chain(h.t_v4, SCUniform, v_buf, h.ci(0), base_u)
    ptr_v = h.chain(h.t_v4, SCUniform, v_buf, h.ci(0), h.op(OpIAdd, h.t_u32, base_u, h.cu(1)))
    ptr_c = h.chain(h.t_v4, SCUniform, v_buf, h.ci(0), h.op(OpIAdd, h.t_u32, base_u, h.cu(2)))

    pv = h.load(h.t_v4, ptr_p)
    vv = h.load(h.t_v4, ptr_v)
    cv = h.load(h.t_v4, ptr_c)

    px = h.ext(h.t_f32, pv, 0); py = h.ext(h.t_f32, pv, 1); pz = h.ext(h.t_f32, pv, 2); age = h.ext(h.t_f32, pv, 3)
    vx = h.ext(h.t_f32, vv, 0); vy = h.ext(h.t_f32, vv, 1); vz = h.ext(h.t_f32, vv, 2); max_age = h.ext(h.t_f32, vv, 3)
    cr = h.ext(h.t_f32, cv, 0); cg = h.ext(h.t_f32, cv, 1); cb = h.ext(h.t_f32, cv, 2)

    new_age = h.add(h.t_f32, age, dt)
    dead = h.op(OpFOrdGreaterThanEqual, h.t_bool, new_age, max_age)

    lbl_dead = b.id()
    lbl_respawn = b.id()
    lbl_stay_dead = b.id()
    lbl_dead_done = b.id()
    lbl_step = b.id()
    lbl_done = b.id()
    b.inst(b.funcs, OpSelectionMerge, lbl_done, 0)
    b.inst(b.funcs, OpBranchConditional, dead, lbl_dead, lbl_step)

    # --- Dead branch: respawn only when emitter active (base_life > 0) ---
    b.inst(b.funcs, OpLabel, lbl_dead)
    can_respawn = h.op(OpFOrdGreaterThan, h.t_bool, base_life, h.cf(0.0))
    b.inst(b.funcs, OpSelectionMerge, lbl_dead_done, 0)
    b.inst(b.funcs, OpBranchConditional, can_respawn, lbl_respawn, lbl_stay_dead)

    # --- Respawn branch (deterministic GPU trig hash) ---
    def gpu_fract(x):
        return h.sub(h.t_f32, x, h.ffloor(h.t_f32, x))

    b.inst(b.funcs, OpLabel, lbl_respawn)
    s1 = h.add(h.t_f32, idx_f, h.mul(h.t_f32, sim_time, h.cf(13.7)))
    s2 = h.add(h.t_f32, h.add(h.t_f32, idx_f, h.mul(h.t_f32, sim_time, h.cf(7.3))), h.cf(1.9))
    s3 = h.add(h.t_f32, h.add(h.t_f32, idx_f, h.mul(h.t_f32, sim_time, h.cf(19.1))), h.cf(4.3))
    r1_01 = gpu_fract(h.mul(h.t_f32, h.glsl(h.t_f32, GLSL_Sin, h.mul(h.t_f32, s1, h.cf(12.9898))), h.cf(4375.5453)))
    r2_01 = gpu_fract(h.mul(h.t_f32, h.glsl(h.t_f32, GLSL_Sin, h.mul(h.t_f32, s2, h.cf(78.2330))), h.cf(1234.6789)))
    r3_01 = gpu_fract(h.mul(h.t_f32, h.glsl(h.t_f32, GLSL_Sin, h.mul(h.t_f32, s3, h.cf(39.4250))), h.cf(2987.5432)))
    r1 = h.sub(h.t_f32, h.mul(h.t_f32, r1_01, h.cf(2.0)), h.cf(1.0))
    r3 = h.sub(h.t_f32, h.mul(h.t_f32, r3_01, h.cf(2.0)), h.cf(1.0))

    npx = h.add(h.t_f32, em_x, h.mul(h.t_f32, r1, h.cf(0.25)))
    npy = h.add(h.t_f32, em_y, h.mul(h.t_f32, r2_01, h.cf(0.18)))
    npz = h.add(h.t_f32, em_z, h.mul(h.t_f32, r3, h.cf(0.25)))

    lat_s = h.mul(h.t_f32, h.mul(h.t_f32, spread, speed), h.cf(0.45))
    nvx = h.mul(h.t_f32, r1, lat_s)
    nvy = h.mul(h.t_f32, h.add(h.t_f32, h.cf(0.55), h.mul(h.t_f32, r2_01, h.cf(0.65))), speed)
    nvz = h.mul(h.t_f32, r3, lat_s)
    nlife = h.fmax(h.t_f32, h.cf(0.15), h.mul(h.t_f32, base_life, h.add(h.t_f32, h.cf(0.7), h.mul(h.t_f32, r2_01, h.cf(0.6)))))

    h.store(ptr_p, h.v4(npx, npy, npz, h.cf(0.0)))
    h.store(ptr_v, h.v4(nvx, nvy, nvz, nlife))
    h.store(ptr_c, h.v4(cr, cg, cb, base_size))
    b.inst(b.funcs, OpBranch, lbl_dead_done)

    # --- Stay dead when paused (base_life <= 0.0) ---
    b.inst(b.funcs, OpLabel, lbl_stay_dead)
    h.store(ptr_p, h.v4(px, py, pz, max_age))
    b.inst(b.funcs, OpBranch, lbl_dead_done)

    b.inst(b.funcs, OpLabel, lbl_dead_done)
    b.inst(b.funcs, OpBranch, lbl_done)

    # --- Integrate branch ---
    b.inst(b.funcs, OpLabel, lbl_step)
    vy1 = h.add(h.t_f32, vy, h.mul(h.t_f32, gravity, dt))

    # Curl-style harmonic turbulence
    tx = h.glsl(h.t_f32, GLSL_Sin, h.add(h.t_f32, h.add(h.t_f32, h.mul(h.t_f32, py, h.cf(2.3)), h.mul(h.t_f32, sim_time, h.cf(3.7))), pz))
    ty = h.glsl(h.t_f32, GLSL_Cos, h.add(h.t_f32, h.sub(h.t_f32, h.mul(h.t_f32, px, h.cf(2.1)), h.mul(h.t_f32, sim_time, h.cf(2.9))), h.mul(h.t_f32, pz, h.cf(1.4))))
    tz = h.glsl(h.t_f32, GLSL_Cos, h.sub(h.t_f32, h.add(h.t_f32, h.mul(h.t_f32, py, h.cf(2.5)), h.mul(h.t_f32, sim_time, h.cf(3.3))), px))
    t_scale = h.mul(h.t_f32, turb, dt)
    vx1 = h.add(h.t_f32, vx, h.mul(h.t_f32, h.mul(h.t_f32, tx, h.cf(2.4)), t_scale))
    vy2 = h.add(h.t_f32, vy1, h.mul(h.t_f32, h.mul(h.t_f32, ty, h.cf(1.4)), t_scale))
    vz1 = h.add(h.t_f32, vz, h.mul(h.t_f32, h.mul(h.t_f32, tz, h.cf(2.4)), t_scale))

    # Vortex swirl around emitter XZ
    dx = h.sub(h.t_f32, px, em_x)
    dz = h.sub(h.t_f32, pz, em_z)
    dist_xz = h.fmax(h.t_f32, h.cf(0.45), h.fsqrt(h.t_f32, h.add(h.t_f32, h.mul(h.t_f32, dx, dx), h.mul(h.t_f32, dz, dz))))
    inv_r = h.div(h.t_f32, h.cf(1.0), dist_xz)
    v_sc = h.mul(h.t_f32, h.mul(h.t_f32, vortex, dt), h.cf(1.8))
    vx2 = h.add(h.t_f32, vx1, h.mul(h.t_f32, h.mul(h.t_f32, h.fneg(h.t_f32, dz), inv_r), v_sc))
    vz2 = h.add(h.t_f32, vz1, h.mul(h.t_f32, h.mul(h.t_f32, dx, inv_r), v_sc))

    # Linear drag
    damp = h.fmax(h.t_f32, h.cf(0.0), h.sub(h.t_f32, h.cf(1.0), h.mul(h.t_f32, drag, dt)))
    vx3 = h.mul(h.t_f32, vx2, damp)
    vy3 = h.mul(h.t_f32, vy2, damp)
    vz3 = h.mul(h.t_f32, vz2, damp)

    # Position update
    px1 = h.add(h.t_f32, px, h.mul(h.t_f32, vx3, dt))
    py1 = h.add(h.t_f32, py, h.mul(h.t_f32, vy3, dt))
    pz1 = h.add(h.t_f32, pz, h.mul(h.t_f32, vz3, dt))

    # Ground bounce (branchless select)
    b_on = h.op(OpFOrdGreaterThan, h.t_bool, bounce, h.cf(0.01))
    b_low = h.op(OpFOrdLessThan, h.t_bool, py1, floor_y)
    b_down = h.op(OpFOrdLessThan, h.t_bool, vy3, h.cf(0.0))
    do_b = h.op(OpLogicalAnd, h.t_bool, b_on, h.op(OpLogicalAnd, h.t_bool, b_low, b_down))

    py_out = h.op(OpSelect, h.t_f32, do_b, floor_y, py1)
    vy_out = h.op(OpSelect, h.t_f32, do_b, h.mul(h.t_f32, h.fneg(h.t_f32, vy3), bounce), vy3)
    vx_out = h.op(OpSelect, h.t_f32, do_b, h.mul(h.t_f32, vx3, h.cf(0.85)), vx3)
    vz_out = h.op(OpSelect, h.t_f32, do_b, h.mul(h.t_f32, vz3, h.cf(0.85)), vz3)

    h.store(ptr_p, h.v4(px1, py_out, pz1, new_age))
    h.store(ptr_v, h.v4(vx_out, vy_out, vz_out, max_age))
    b.inst(b.funcs, OpBranch, lbl_done)

    b.inst(b.funcs, OpLabel, lbl_done)
    b.inst(b.funcs, OpBranch, lbl_end_fn)

    b.inst(b.funcs, OpLabel, lbl_end_fn)
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()
