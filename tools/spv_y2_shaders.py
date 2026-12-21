"""
SPIR-V 1.0 shader generators for Year 2 H1:
  - shadow_vert / shadow_frag (CSM 2x2 depth atlas pass)
  - hdr_pbr_vert / hdr_pbr_frag (Clustered Forward Cook-Torrance GGX PBR + CSM 3x3 PCF)
  - tonemap_frag (Exposure + ACES Filmic / Reinhard / Linear + sRGB encoding)
"""
import struct

# Core SPIR-V opcodes & constants used across Y2 shaders
OpName = 5
OpDecorate = 71
OpMemberDecorate = 72
OpTypeVoid = 19
OpTypeBool = 20
OpTypeInt = 21
OpTypeFloat = 22
OpTypeVector = 23
OpTypeMatrix = 24
OpTypeImage = 25
OpTypeSampledImage = 27
OpTypeArray = 28
OpTypeStruct = 30
OpTypePointer = 32
OpTypeFunction = 33
OpConstant = 43
OpConstantComposite = 44
OpFunction = 54
OpFunctionEnd = 56
OpVariable = 59
OpLoad = 61
OpStore = 62
OpAccessChain = 65
OpVectorShuffle = 79
OpCompositeConstruct = 80
OpCompositeExtract = 81
OpImageSampleImplicitLod = 87
OpImageSampleExplicitLod = 88
OpDPdx = 207
OpDPdy = 208
OpFNegate = 127
OpFAdd = 129
OpFSub = 131
OpFMul = 133
OpFDiv = 136
OpVectorTimesScalar = 142
OpMatrixTimesVector = 145
OpVectorTimesMatrix = 146
OpDot = 148
OpConvertFToS = 110
OpConvertSToF = 111
OpConvertUToF = 112
OpBitcast = 124
OpIAdd = 128
OpIMul = 132
OpFOrdEqual = 180
OpFOrdNotEqual = 182
OpFOrdLessThan = 184
OpFOrdGreaterThan = 186
OpFOrdLessThanEqual = 188
OpFOrdGreaterThanEqual = 190
OpIEqual = 170
OpINotEqual = 171
OpULessThan = 176
OpSLessThan = 177
OpLogicalOr = 166
OpLogicalAnd = 167
OpSelect = 169
OpLoopMerge = 246
OpSelectionMerge = 247
OpLabel = 248
OpBranch = 249
OpBranchConditional = 250
OpReturn = 253

OpCapability = 17
OpExtInstImport = 11
OpExtInst = 12
OpMemoryModel = 14
OpEntryPoint = 15
OpExecutionMode = 16

CapShader = 1
ExecVertex = 0
ExecFragment = 4
ModeOriginUpperLeft = 7

SCUniformConstant = 0
SCInput = 1
SCUniform = 2
SCOutput = 3
SCFunction = 7
SCPushConstant = 9

DecBlock = 2
DecBufferBlock = 3
DecColMajor = 5
DecArrayStride = 6
DecMatrixStride = 7
DecBuiltIn = 11
DecLocation = 30
DecBinding = 33
DecDescriptorSet = 34
DecOffset = 35
DecNonWritable = 24

BuiltInPosition = 0

# GLSL.std.450 extended instruction IDs
GLSL_FAbs = 4
GLSL_FMin = 37
GLSL_FMax = 40
GLSL_FClamp = 43
GLSL_FMix = 46
GLSL_Floor = 8
GLSL_Pow = 26
GLSL_Exp = 27
GLSL_Log = 28
GLSL_Sqrt = 31
GLSL_Normalize = 69
GLSL_Cross = 68


def f32_bits(val):
    return struct.unpack("<I", struct.pack("<f", float(val)))[0]


def encode_str(s):
    b = s.encode("utf-8") + b"\x00"
    while len(b) % 4 != 0:
        b += b"\x00"
    return list(struct.unpack(f"<{len(b)//4}I", b))


class SpvHelper:
    def __init__(self, b):
        self.b = b
        self.consts = {}
        self.ptrs = {}
        self.t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, self.t_void)
        self.t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, self.t_fn, self.t_void)
        self.t_bool = b.id(); b.inst(b.types_consts, OpTypeBool, self.t_bool)
        self.t_i32 = b.id(); b.inst(b.types_consts, OpTypeInt, self.t_i32, 32, 1)
        self.t_u32 = b.id(); b.inst(b.types_consts, OpTypeInt, self.t_u32, 32, 0)
        self.t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, self.t_f32, 32)
        self.t_v2 = b.id(); b.inst(b.types_consts, OpTypeVector, self.t_v2, self.t_f32, 2)
        self.t_v3 = b.id(); b.inst(b.types_consts, OpTypeVector, self.t_v3, self.t_f32, 3)
        self.t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, self.t_v4, self.t_f32, 4)
        self.t_iv4 = b.id(); b.inst(b.types_consts, OpTypeVector, self.t_iv4, self.t_i32, 4)
        self.t_uv4 = b.id(); b.inst(b.types_consts, OpTypeVector, self.t_uv4, self.t_u32, 4)
        self.t_m4 = b.id(); b.inst(b.types_consts, OpTypeMatrix, self.t_m4, self.t_v4, 4)
        self.ext_glsl = b.id()
        b.inst(b.ext_imports, OpExtInstImport, self.ext_glsl, *encode_str("GLSL.std.450"))

    def ptr(self, sc, ty):
        k = (sc, ty)
        if k not in self.ptrs:
            p = self.b.id()
            self.b.inst(self.b.types_consts, OpTypePointer, p, sc, ty)
            self.ptrs[k] = p
        return self.ptrs[k]

    def cf(self, val):
        bits = f32_bits(val)
        k = ("f", bits)
        if k not in self.consts:
            cid = self.b.id()
            self.b.inst(self.b.types_consts, OpConstant, self.t_f32, cid, bits)
            self.consts[k] = cid
        return self.consts[k]

    def ci(self, val):
        bits = val & 0xFFFFFFFF
        k = ("i", bits)
        if k not in self.consts:
            cid = self.b.id()
            self.b.inst(self.b.types_consts, OpConstant, self.t_i32, cid, bits)
            self.consts[k] = cid
        return self.consts[k]

    def cu(self, val):
        bits = val & 0xFFFFFFFF
        k = ("u", bits)
        if k not in self.consts:
            cid = self.b.id()
            self.b.inst(self.b.types_consts, OpConstant, self.t_u32, cid, bits)
            self.consts[k] = cid
        return self.consts[k]

    def cv3(self, x, y, z):
        k = ("cv3", f32_bits(x), f32_bits(y), f32_bits(z))
        if k not in self.consts:
            cid = self.b.id()
            self.b.inst(self.b.types_consts, OpConstantComposite, self.t_v3, cid, self.cf(x), self.cf(y), self.cf(z))
            self.consts[k] = cid
        return self.consts[k]

    def op(self, opcode, rtype, *args):
        rid = self.b.id()
        self.b.inst(self.b.funcs, opcode, rtype, rid, *args)
        return rid

    def glsl(self, rtype, inst_id, *args):
        rid = self.b.id()
        self.b.inst(self.b.funcs, OpExtInst, rtype, rid, self.ext_glsl, inst_id, *args)
        return rid

    def load(self, ty, ptr_id):
        return self.op(OpLoad, ty, ptr_id)

    def store(self, ptr_id, val_id):
        self.b.inst(self.b.funcs, OpStore, ptr_id, val_id)

    def chain(self, res_ty, sc, base_ptr, *idxs):
        return self.op(OpAccessChain, self.ptr(sc, res_ty), base_ptr, *idxs)

    def ext(self, rtype, vec, idx):
        return self.op(OpCompositeExtract, rtype, vec, idx)

    def v2(self, x, y):
        return self.op(OpCompositeConstruct, self.t_v2, x, y)

    def v3(self, x, y, z):
        return self.op(OpCompositeConstruct, self.t_v3, x, y, z)

    def v4(self, x, y, z, w):
        return self.op(OpCompositeConstruct, self.t_v4, x, y, z, w)

    def splat3(self, scalar):
        return self.v3(scalar, scalar, scalar)

    def add(self, ty, a, b): return self.op(OpFAdd, ty, a, b)
    def sub(self, ty, a, b): return self.op(OpFSub, ty, a, b)
    def mul(self, ty, a, b): return self.op(OpFMul, ty, a, b)
    def div(self, ty, a, b): return self.op(OpFDiv, ty, a, b)
    def vscale(self, vty, v, s): return self.op(OpVectorTimesScalar, vty, v, s)
    def fneg(self, ty, a): return self.op(OpFNegate, ty, a)
    def fabs(self, ty, a): return self.glsl(ty, GLSL_FAbs, a)
    def fdot(self, a, b): return self.op(OpDot, self.t_f32, a, b)
    def fnorm(self, a): return self.glsl(self.t_v3, GLSL_Normalize, a)
    def fcross(self, a, b): return self.glsl(self.t_v3, GLSL_Cross, a, b)
    def fmax(self, ty, a, b): return self.glsl(ty, GLSL_FMax, a, b)
    def fmin(self, ty, a, b): return self.glsl(ty, GLSL_FMin, a, b)
    def fclamp(self, ty, x, lo, hi): return self.glsl(ty, GLSL_FClamp, x, lo, hi)
    def fpow(self, ty, x, y): return self.glsl(ty, GLSL_Pow, x, y)
    def fsqrt(self, ty, x): return self.glsl(ty, GLSL_Sqrt, x)
    def flog(self, ty, x): return self.glsl(ty, GLSL_Log, x)
    def ffloor(self, ty, x): return self.glsl(ty, GLSL_Floor, x)
    def fmix(self, ty, x, y, a): return self.glsl(ty, GLSL_FMix, x, y, a)


def make_shadow_vert(builder_cls):
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)
    h = SpvHelper(b)

    t_pc, t_ubo, _ = declare_frame_ubo_and_pc(b, h)

    v_in_pos = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3),  v_in_pos, SCInput)
    v_in_nrm = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3),  v_in_nrm, SCInput)
    v_in_uv  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v2),  v_in_uv,  SCInput)
    v_in_col = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4),  v_in_col, SCInput)
    v_in_jnt = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_uv4), v_in_jnt, SCInput)
    v_in_wgt = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4),  v_in_wgt, SCInput)
    v_out_pos = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v4), v_out_pos, SCOutput)
    v_pc  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCPushConstant, t_pc), v_pc, SCPushConstant)
    v_ubo = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniform, t_ubo), v_ubo, SCUniform)

    b.inst(b.annotations, OpDecorate, v_in_pos, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_in_nrm, DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_in_uv,  DecLocation, 2)
    b.inst(b.annotations, OpDecorate, v_in_col, DecLocation, 3)
    b.inst(b.annotations, OpDecorate, v_in_jnt, DecLocation, 4)
    b.inst(b.annotations, OpDecorate, v_in_wgt, DecLocation, 5)
    b.inst(b.annotations, OpDecorate, v_out_pos, DecBuiltIn, BuiltInPosition)
    b.inst(b.annotations, OpDecorate, v_ubo, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_ubo, DecBinding, 0)

    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecVertex, fn, *encode_str("main"),
           v_in_pos, v_in_nrm, v_in_uv, v_in_col, v_in_jnt, v_in_wgt, v_out_pos)

    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, h.t_fn)
    b.inst(b.funcs, OpLabel, b.id())

    var_p = h.op(OpVariable, h.ptr(SCFunction, h.t_v4), SCFunction)
    p3 = h.load(h.t_v3, v_in_pos)
    raw_p4 = h.v4(h.ext(h.t_f32, p3, 0), h.ext(h.t_f32, p3, 1), h.ext(h.t_f32, p3, 2), h.cf(1.0))
    jnt4 = h.load(h.t_uv4, v_in_jnt)
    wgt4 = h.load(h.t_v4,  v_in_wgt)

    p4, _ = emit_gpu_skin(b, h, v_ubo, v_pc, var_p, None, raw_p4, None, jnt4, wgt4)
    mvp = h.load(h.t_m4, h.chain(h.t_m4, SCPushConstant, v_pc, h.ci(0)))
    clip = h.op(OpMatrixTimesVector, h.t_v4, mvp, p4)
    h.store(v_out_pos, clip)
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()


def make_shadow_frag(builder_cls):
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)
    h = SpvHelper(b)
    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecFragment, fn, *encode_str("main"))
    b.inst(b.exec_modes, OpExecutionMode, fn, ModeOriginUpperLeft)
    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, h.t_fn)
    b.inst(b.funcs, OpLabel, b.id())
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()


def make_tonemap_frag(builder_cls):
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)
    h = SpvHelper(b)

    t_img = b.id(); b.inst(b.types_consts, OpTypeImage, t_img, h.t_f32, 1, 0, 0, 0, 1, 0)
    t_samp = b.id(); b.inst(b.types_consts, OpTypeSampledImage, t_samp, t_img)

    t_pc = b.id(); b.inst(b.types_consts, OpTypeStruct, t_pc, h.t_f32, h.t_i32)
    b.inst(b.annotations, OpDecorate, t_pc, DecBlock)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 1, DecOffset, 4)

    v_uv  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v2), v_uv, SCInput)
    v_out = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v4), v_out, SCOutput)
    v_tex = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_tex, SCUniformConstant)
    v_pc  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCPushConstant, t_pc), v_pc, SCPushConstant)

    b.inst(b.annotations, OpDecorate, v_uv, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_out, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_tex, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_tex, DecBinding, 0)

    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecFragment, fn, *encode_str("main"), v_uv, v_out)
    b.inst(b.exec_modes, OpExecutionMode, fn, ModeOriginUpperLeft)

    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, h.t_fn)
    b.inst(b.funcs, OpLabel, b.id())

    uv = h.load(h.t_v2, v_uv)
    tex = h.load(t_samp, v_tex)
    c4 = h.op(OpImageSampleImplicitLod, h.t_v4, tex, uv)
    hdr = h.v3(h.ext(h.t_f32, c4, 0), h.ext(h.t_f32, c4, 1), h.ext(h.t_f32, c4, 2))
    exp = h.load(h.t_f32, h.chain(h.t_f32, SCPushConstant, v_pc, h.ci(0)))
    op_id = h.load(h.t_i32, h.chain(h.t_i32, SCPushConstant, v_pc, h.ci(1)))

    zero3 = h.cv3(0.0, 0.0, 0.0)
    one3 = h.cv3(1.0, 1.0, 1.0)

    # Op == 2 -> Linear clamp pass-through (no curve/gamma)
    is_none = h.op(OpIEqual, h.t_bool, op_id, h.ci(2))
    is_rein = h.op(OpIEqual, h.t_bool, op_id, h.ci(1))

    x = h.vscale(h.t_v3, h.fmax(h.t_v3, hdr, zero3), exp)
    # Reinhard: x / (1 + x)
    rein = h.div(h.t_v3, x, h.add(h.t_v3, one3, x))
    # ACES Filmic: clamp((x*(2.51*x+0.03)) / (x*(2.43*x+0.59)+0.14), 0, 1)
    num = h.mul(h.t_v3, x, h.add(h.t_v3, h.vscale(h.t_v3, x, h.cf(2.51)), h.cv3(0.03, 0.03, 0.03)))
    den = h.add(h.t_v3, h.mul(h.t_v3, x, h.add(h.t_v3, h.vscale(h.t_v3, x, h.cf(2.43)), h.cv3(0.59, 0.59, 0.59))), h.cv3(0.14, 0.14, 0.14))
    aces = h.fclamp(h.t_v3, h.div(h.t_v3, num, den), zero3, one3)

    tonemapped = h.op(OpSelect, h.t_v3, is_rein, rein, aces)
    srgb = h.fpow(h.t_v3, h.fclamp(h.t_v3, tonemapped, h.cv3(1e-6, 1e-6, 1e-6), one3), h.cv3(1.0 / 2.2, 1.0 / 2.2, 1.0 / 2.2))
    lin_clamp = h.fclamp(h.t_v3, hdr, zero3, one3)
    final3 = h.op(OpSelect, h.t_v3, is_none, lin_clamp, srgb)

    out4 = h.v4(h.ext(h.t_f32, final3, 0), h.ext(h.t_f32, final3, 1), h.ext(h.t_f32, final3, 2), h.ext(h.t_f32, c4, 3))
    h.store(v_out, out4)
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()


def declare_frame_ubo_and_pc(b, h):
    # PushConstants (128B):
    #   0: mat4 model (0), 1: vec4 albedo_rough (64), 2: vec4 emit_metal (80), 3: float ao (96),
    #   4: uint has_nrm (100), 5: float uv_sx (104), 6: float uv_sy (108),
    #   7: uint skin_offset (112), 8: uint skin_count (116), 9: uint pad0 (120), 10: uint pad1 (124)
    t_pc = b.id()
    b.inst(b.types_consts, OpTypeStruct, t_pc,
           h.t_m4, h.t_v4, h.t_v4, h.t_f32, h.t_u32, h.t_f32, h.t_f32,
           h.t_u32, h.t_u32, h.t_u32, h.t_u32)
    b.inst(b.annotations, OpDecorate, t_pc, DecBlock)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 0, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 0, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 1, DecOffset, 64)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 2, DecOffset, 80)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 3, DecOffset, 96)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 4, DecOffset, 100)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 5, DecOffset, 104)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 6, DecOffset, 108)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 7, DecOffset, 112)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 8, DecOffset, 116)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 9, DecOffset, 120)
    b.inst(b.annotations, OpMemberDecorate, t_pc, 10, DecOffset, 124)

    # FrameUBO (10288B):
    #  0: view (0), 1: proj (64), 2: cam_pos_near (128), 3: sun_dir_int (144), 4: sun_col_far (160),
    #  5: csm_meta (176), 6: csm_splits (192), 7: mat4 csm_vp[4] (208),
    #  8: ivec4 pt_shadow_idx (464), 9: vec4 pt_shadow_meta (480),
    #  10: vec4 pt_shadow_pos_rad[4] (496), 11: mat4 pt_shadow_vp[24] (560),
    #  12: mat4 skin_bones[128] (2096)
    t_arr_csm = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_csm, h.t_m4, h.cu(4))
    b.inst(b.annotations, OpDecorate, t_arr_csm, DecArrayStride, 64)
    t_arr_pt_pr = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_pt_pr, h.t_v4, h.cu(4))
    b.inst(b.annotations, OpDecorate, t_arr_pt_pr, DecArrayStride, 16)
    t_arr_pt_vp = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_pt_vp, h.t_m4, h.cu(24))
    b.inst(b.annotations, OpDecorate, t_arr_pt_vp, DecArrayStride, 64)
    t_arr_skin = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_skin, h.t_m4, h.cu(128))
    b.inst(b.annotations, OpDecorate, t_arr_skin, DecArrayStride, 64)

    t_ubo = b.id()
    b.inst(b.types_consts, OpTypeStruct, t_ubo,
           h.t_m4, h.t_m4, h.t_v4, h.t_v4, h.t_v4, h.t_v4, h.t_v4, t_arr_csm,
           h.t_iv4, h.t_v4, t_arr_pt_pr, t_arr_pt_vp, t_arr_skin)
    b.inst(b.annotations, OpDecorate, t_ubo, DecBlock)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 0, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 0, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 1, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 1, DecOffset, 64)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 1, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 2, DecOffset, 128)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 3, DecOffset, 144)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 4, DecOffset, 160)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 5, DecOffset, 176)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 6, DecOffset, 192)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 7, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 7, DecOffset, 208)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 7, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 8, DecOffset, 464)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 9, DecOffset, 480)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 10, DecOffset, 496)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 11, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 11, DecOffset, 560)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 11, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 12, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 12, DecOffset, 2096)
    b.inst(b.annotations, OpMemberDecorate, t_ubo, 12, DecMatrixStride, 16)

    return t_pc, t_ubo, t_arr_csm


def emit_gpu_skin(b, h, v_ubo, v_pc, var_p, var_n, p4, n3, jnt4, wgt4):
    h.store(var_p, p4)
    if var_n is not None:
        h.store(var_n, n3)

    skin_off = h.load(h.t_u32, h.chain(h.t_u32, SCPushConstant, v_pc, h.ci(7)))
    skin_cnt = h.load(h.t_u32, h.chain(h.t_u32, SCPushConstant, v_pc, h.ci(8)))
    wsum = h.add(h.t_f32, h.add(h.t_f32, h.ext(h.t_f32, wgt4, 0), h.ext(h.t_f32, wgt4, 1)),
                 h.add(h.t_f32, h.ext(h.t_f32, wgt4, 2), h.ext(h.t_f32, wgt4, 3)))
    has_cnt = h.op(OpINotEqual, h.t_bool, skin_cnt, h.cu(0))
    has_wgt = h.op(OpFOrdGreaterThan, h.t_bool, wsum, h.cf(0.001))
    do_skin = h.op(OpLogicalAnd, h.t_bool, has_cnt, has_wgt)

    lbl_then = b.id()
    lbl_merge = b.id()
    b.inst(b.funcs, OpSelectionMerge, lbl_merge, 0)
    b.inst(b.funcs, OpBranchConditional, do_skin, lbl_then, lbl_merge)

    b.inst(b.funcs, OpLabel, lbl_then)
    inv_w = h.div(h.t_f32, h.cf(1.0), wsum)
    n4 = h.v4(h.ext(h.t_f32, n3, 0), h.ext(h.t_f32, n3, 1), h.ext(h.t_f32, n3, 2), h.cf(0.0)) if var_n is not None else None
    acc_p = h.v4(h.cf(0.0), h.cf(0.0), h.cf(0.0), h.cf(0.0))
    acc_n = h.v4(h.cf(0.0), h.cf(0.0), h.cf(0.0), h.cf(0.0)) if var_n is not None else None
    for k in range(4):
        jk_raw = h.op(OpIAdd, h.t_u32, skin_off, h.ext(h.t_u32, jnt4, k))
        jk = h.op(OpSelect, h.t_u32, h.op(OpULessThan, h.t_bool, jk_raw, h.cu(128)), jk_raw, h.cu(127))
        bm = h.load(h.t_m4, h.chain(h.t_m4, SCUniform, v_ubo, h.ci(12), jk))
        wk = h.mul(h.t_f32, h.ext(h.t_f32, wgt4, k), inv_w)
        bp = h.vscale(h.t_v4, h.op(OpMatrixTimesVector, h.t_v4, bm, p4), wk)
        acc_p = h.add(h.t_v4, acc_p, bp)
        if var_n is not None:
            bn = h.vscale(h.t_v4, h.op(OpMatrixTimesVector, h.t_v4, bm, n4), wk)
            acc_n = h.add(h.t_v4, acc_n, bn)

    h.store(var_p, h.v4(h.ext(h.t_f32, acc_p, 0), h.ext(h.t_f32, acc_p, 1), h.ext(h.t_f32, acc_p, 2), h.cf(1.0)))
    if var_n is not None:
        sn3 = h.fnorm(h.v3(h.ext(h.t_f32, acc_n, 0), h.ext(h.t_f32, acc_n, 1), h.ext(h.t_f32, acc_n, 2)))
        h.store(var_n, sn3)
    b.inst(b.funcs, OpBranch, lbl_merge)

    b.inst(b.funcs, OpLabel, lbl_merge)
    out_p = h.load(h.t_v4, var_p)
    out_n = h.load(h.t_v3, var_n) if var_n is not None else None
    return out_p, out_n


def make_hdr_pbr_vert(builder_cls):
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)
    h = SpvHelper(b)

    t_pc, t_ubo, _ = declare_frame_ubo_and_pc(b, h)

    v_in_pos = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3),  v_in_pos, SCInput)
    v_in_nrm = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3),  v_in_nrm, SCInput)
    v_in_uv  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v2),  v_in_uv,  SCInput)
    v_in_col = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4),  v_in_col, SCInput)
    v_in_jnt = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_uv4), v_in_jnt, SCInput)
    v_in_wgt = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4),  v_in_wgt, SCInput)

    v_out_pos  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v4), v_out_pos,  SCOutput)
    v_out_wp   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v3), v_out_wp,   SCOutput)
    v_out_wn   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v3), v_out_wn,   SCOutput)
    v_out_uv   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v2), v_out_uv,   SCOutput)
    v_out_col  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v4), v_out_col,  SCOutput)
    v_out_vz   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_f32), v_out_vz,  SCOutput)

    v_pc  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCPushConstant, t_pc), v_pc, SCPushConstant)
    v_ubo = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniform, t_ubo), v_ubo, SCUniform)

    b.inst(b.annotations, OpDecorate, v_in_pos, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_in_nrm, DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_in_uv,  DecLocation, 2)
    b.inst(b.annotations, OpDecorate, v_in_col, DecLocation, 3)
    b.inst(b.annotations, OpDecorate, v_in_jnt, DecLocation, 4)
    b.inst(b.annotations, OpDecorate, v_in_wgt, DecLocation, 5)

    b.inst(b.annotations, OpDecorate, v_out_pos, DecBuiltIn, BuiltInPosition)
    b.inst(b.annotations, OpDecorate, v_out_wp,  DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_out_wn,  DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_out_uv,  DecLocation, 2)
    b.inst(b.annotations, OpDecorate, v_out_col, DecLocation, 3)
    b.inst(b.annotations, OpDecorate, v_out_vz,  DecLocation, 4)

    b.inst(b.annotations, OpDecorate, v_ubo, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_ubo, DecBinding, 0)

    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecVertex, fn, *encode_str("main"),
           v_in_pos, v_in_nrm, v_in_uv, v_in_col, v_in_jnt, v_in_wgt,
           v_out_pos, v_out_wp, v_out_wn, v_out_uv, v_out_col, v_out_vz)

    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, h.t_fn)
    b.inst(b.funcs, OpLabel, b.id())

    var_p = h.op(OpVariable, h.ptr(SCFunction, h.t_v4), SCFunction)
    var_n = h.op(OpVariable, h.ptr(SCFunction, h.t_v3), SCFunction)

    pos3 = h.load(h.t_v3, v_in_pos)
    raw_pos4 = h.v4(h.ext(h.t_f32, pos3, 0), h.ext(h.t_f32, pos3, 1), h.ext(h.t_f32, pos3, 2), h.cf(1.0))
    raw_nrm3 = h.load(h.t_v3, v_in_nrm)
    jnt4 = h.load(h.t_uv4, v_in_jnt)
    wgt4 = h.load(h.t_v4,  v_in_wgt)

    pos4, nrm3 = emit_gpu_skin(b, h, v_ubo, v_pc, var_p, var_n, raw_pos4, raw_nrm3, jnt4, wgt4)

    model = h.load(h.t_m4, h.chain(h.t_m4, SCPushConstant, v_pc, h.ci(0)))
    view  = h.load(h.t_m4, h.chain(h.t_m4, SCUniform, v_ubo, h.ci(0)))
    proj  = h.load(h.t_m4, h.chain(h.t_m4, SCUniform, v_ubo, h.ci(1)))

    wp4 = h.op(OpMatrixTimesVector, h.t_v4, model, pos4)
    wp3 = h.v3(h.ext(h.t_f32, wp4, 0), h.ext(h.t_f32, wp4, 1), h.ext(h.t_f32, wp4, 2))
    h.store(v_out_wp, wp3)

    vp4 = h.op(OpMatrixTimesVector, h.t_v4, view, wp4)
    clip = h.op(OpMatrixTimesVector, h.t_v4, proj, vp4)
    h.store(v_out_pos, clip)
    vz = h.fneg(h.t_f32, h.ext(h.t_f32, vp4, 2))
    h.store(v_out_vz, vz)

    # Exact cofactor normal matrix of upper 3x3 of model (handles arbitrary non-uniform scales!)
    m0_4 = h.ext(h.t_v4, model, 0)
    m1_4 = h.ext(h.t_v4, model, 1)
    m2_4 = h.ext(h.t_v4, model, 2)
    m0 = h.v3(h.ext(h.t_f32, m0_4, 0), h.ext(h.t_f32, m0_4, 1), h.ext(h.t_f32, m0_4, 2))
    m1 = h.v3(h.ext(h.t_f32, m1_4, 0), h.ext(h.t_f32, m1_4, 1), h.ext(h.t_f32, m1_4, 2))
    m2 = h.v3(h.ext(h.t_f32, m2_4, 0), h.ext(h.t_f32, m2_4, 1), h.ext(h.t_f32, m2_4, 2))
    cf0 = h.fcross(m1, m2)
    cf1 = h.fcross(m2, m0)
    cf2 = h.fcross(m0, m1)
    det = h.fdot(m0, cf0)
    det_sign = h.op(OpSelect, h.t_f32, h.op(OpFOrdLessThan, h.t_bool, det, h.cf(0.0)), h.cf(-1.0), h.cf(1.0))

    nx_c = h.vscale(h.t_v3, cf0, h.ext(h.t_f32, nrm3, 0))
    ny_c = h.vscale(h.t_v3, cf1, h.ext(h.t_f32, nrm3, 1))
    nz_c = h.vscale(h.t_v3, cf2, h.ext(h.t_f32, nrm3, 2))
    wn3 = h.fnorm(h.vscale(h.t_v3, h.add(h.t_v3, h.add(h.t_v3, nx_c, ny_c), nz_c), det_sign))
    h.store(v_out_wn, wn3)

    uv = h.load(h.t_v2, v_in_uv)
    uv_sx_raw = h.load(h.t_f32, h.chain(h.t_f32, SCPushConstant, v_pc, h.ci(5)))
    uv_sy_raw = h.load(h.t_f32, h.chain(h.t_f32, SCPushConstant, v_pc, h.ci(6)))
    uv_sx = h.op(OpSelect, h.t_f32, h.op(OpFOrdGreaterThan, h.t_bool, uv_sx_raw, h.cf(0.0)), uv_sx_raw, h.cf(1.0))
    uv_sy = h.op(OpSelect, h.t_f32, h.op(OpFOrdGreaterThan, h.t_bool, uv_sy_raw, h.cf(0.0)), uv_sy_raw, h.cf(1.0))
    h.store(v_out_uv, h.mul(h.t_v2, uv, h.v2(uv_sx, uv_sy)))

    in_col = h.load(h.t_v4, v_in_col)
    alb_r = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(1)))
    comb_rgb = h.mul(h.t_v3,
                     h.v3(h.ext(h.t_f32, in_col, 0), h.ext(h.t_f32, in_col, 1), h.ext(h.t_f32, in_col, 2)),
                     h.v3(h.ext(h.t_f32, alb_r, 0), h.ext(h.t_f32, alb_r, 1), h.ext(h.t_f32, alb_r, 2)))
    h.store(v_out_col, h.v4(h.ext(h.t_f32, comb_rgb, 0), h.ext(h.t_f32, comb_rgb, 1), h.ext(h.t_f32, comb_rgb, 2), h.ext(h.t_f32, in_col, 3)))

    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()


def make_hdr_pbr_frag(builder_cls):
    b = builder_cls()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)
    h = SpvHelper(b)

    t_pc, t_ubo, _ = declare_frame_ubo_and_pc(b, h)

    # Cluster SSBO (std430 using BufferBlock + SCUniform for pure SPIR-V 1.0 compat)
    t_gpu_light = b.id(); b.inst(b.types_consts, OpTypeStruct, t_gpu_light, h.t_v4, h.t_v4)
    b.inst(b.annotations, OpMemberDecorate, t_gpu_light, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_gpu_light, 1, DecOffset, 16)
    t_arr_lights = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_lights, t_gpu_light, h.cu(128))
    b.inst(b.annotations, OpDecorate, t_arr_lights, DecArrayStride, 32)

    t_cell = b.id(); b.inst(b.types_consts, OpTypeStruct, t_cell, h.t_u32, h.t_u32)
    b.inst(b.annotations, OpMemberDecorate, t_cell, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_cell, 1, DecOffset, 4)
    t_arr_cells = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_cells, t_cell, h.cu(2048))
    b.inst(b.annotations, OpDecorate, t_arr_cells, DecArrayStride, 8)

    t_arr_indices = b.id(); b.inst(b.types_consts, OpTypeArray, t_arr_indices, h.t_u32, h.cu(16384))
    b.inst(b.annotations, OpDecorate, t_arr_indices, DecArrayStride, 4)

    t_ssbo = b.id()
    b.inst(b.types_consts, OpTypeStruct, t_ssbo,
           h.t_u32, h.t_u32, h.t_u32, h.t_u32,
           t_arr_lights, t_arr_cells, t_arr_indices,
           h.t_u32, h.t_f32, h.t_f32, h.t_u32)
    b.inst(b.annotations, OpDecorate, t_ssbo, DecBufferBlock)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 1, DecOffset, 4)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 2, DecOffset, 8)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 3, DecOffset, 12)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 4, DecOffset, 16)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 5, DecOffset, 4112)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 6, DecOffset, 20496)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 7, DecOffset, 86032)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 8, DecOffset, 86036)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 9, DecOffset, 86040)
    b.inst(b.annotations, OpMemberDecorate, t_ssbo, 10, DecOffset, 86044)

    t_img = b.id(); b.inst(b.types_consts, OpTypeImage, t_img, h.t_f32, 1, 0, 0, 0, 1, 0)
    t_samp = b.id(); b.inst(b.types_consts, OpTypeSampledImage, t_samp, t_img)

    # Inputs/outputs
    v_in_wp  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3), v_in_wp, SCInput)
    v_in_wn  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v3), v_in_wn, SCInput)
    v_in_uv  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v2), v_in_uv, SCInput)
    v_in_col = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4), v_in_col, SCInput)
    v_in_vz  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_f32), v_in_vz, SCInput)
    v_fragcoord = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCInput, h.t_v4), v_fragcoord, SCInput)
    v_out    = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCOutput, h.t_v4), v_out, SCOutput)

    v_pc     = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCPushConstant, t_pc), v_pc, SCPushConstant)
    v_ubo    = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniform, t_ubo), v_ubo, SCUniform)
    v_ssbo   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniform, t_ssbo), v_ssbo, SCUniform)
    v_shadow = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_shadow, SCUniformConstant)
    v_t_alb  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_t_alb, SCUniformConstant)
    v_t_nrm  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_t_nrm, SCUniformConstant)
    v_t_mr   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_t_mr, SCUniformConstant)
    v_t_ao   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_t_ao, SCUniformConstant)
    v_t_em   = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_t_em, SCUniformConstant)
    v_pt_sh  = b.id(); b.inst(b.globals, OpVariable, h.ptr(SCUniformConstant, t_samp), v_pt_sh, SCUniformConstant)

    b.inst(b.annotations, OpDecorate, v_in_wp, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_in_wn, DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_in_uv, DecLocation, 2)
    b.inst(b.annotations, OpDecorate, v_in_col, DecLocation, 3)
    b.inst(b.annotations, OpDecorate, v_in_vz, DecLocation, 4)
    b.inst(b.annotations, OpDecorate, v_fragcoord, DecBuiltIn, 15) # FragCoord
    b.inst(b.annotations, OpDecorate, v_out, DecLocation, 0)

    for binding, var in [(0, v_ubo), (1, v_ssbo), (2, v_shadow), (3, v_t_alb),
                         (4, v_t_nrm), (5, v_t_mr), (6, v_t_ao), (7, v_t_em), (8, v_pt_sh)]:
        b.inst(b.annotations, OpDecorate, var, DecDescriptorSet, 0)
        b.inst(b.annotations, OpDecorate, var, DecBinding, binding)
    b.inst(b.annotations, OpDecorate, v_ssbo, DecNonWritable)

    fn = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecFragment, fn, *encode_str("main"),
           v_in_wp, v_in_wn, v_in_uv, v_in_col, v_in_vz, v_fragcoord, v_out)
    b.inst(b.exec_modes, OpExecutionMode, fn, ModeOriginUpperLeft)

    b.inst(b.funcs, OpFunction, h.t_void, fn, 0, h.t_fn)
    b.inst(b.funcs, OpLabel, b.id())

    # Declare function-scope loop / accumulator variables in entry block (SPIR-V rule!)
    var_lo     = h.op(OpVariable, h.ptr(SCFunction, h.t_v3), SCFunction)
    var_vis    = h.op(OpVariable, h.ptr(SCFunction, h.t_f32), SCFunction)
    var_pcf_dy = h.op(OpVariable, h.ptr(SCFunction, h.t_i32), SCFunction)
    var_pcf_dx = h.op(OpVariable, h.ptr(SCFunction, h.t_i32), SCFunction)
    var_li     = h.op(OpVariable, h.ptr(SCFunction, h.t_u32), SCFunction)
    var_pt_vis = h.op(OpVariable, h.ptr(SCFunction, h.t_f32), SCFunction)
    var_pt_dy  = h.op(OpVariable, h.ptr(SCFunction, h.t_i32), SCFunction)
    var_pt_dx  = h.op(OpVariable, h.ptr(SCFunction, h.t_i32), SCFunction)

    wp = h.load(h.t_v3, v_in_wp)
    wn_raw = h.fnorm(h.load(h.t_v3, v_in_wn))
    uv = h.load(h.t_v2, v_in_uv)
    col4 = h.load(h.t_v4, v_in_col)
    vz = h.load(h.t_f32, v_in_vz)

    dp1 = h.op(OpDPdx, h.t_v3, wp)
    dp2 = h.fneg(h.t_v3, h.op(OpDPdy, h.t_v3, wp))
    dnx = h.op(OpDPdx, h.t_v3, wn_raw)
    dny = h.op(OpDPdy, h.t_v3, wn_raw)
    duv1 = h.op(OpDPdx, h.t_v2, uv)
    duv2 = h.fneg(h.t_v2, h.op(OpDPdy, h.t_v2, uv))

    tex_alb = h.op(OpImageSampleImplicitLod, h.t_v4, h.load(t_samp, v_t_alb), uv)
    tex_nrm = h.op(OpImageSampleImplicitLod, h.t_v4, h.load(t_samp, v_t_nrm), uv)
    tex_mr  = h.op(OpImageSampleImplicitLod, h.t_v4, h.load(t_samp, v_t_mr), uv)
    tex_ao  = h.op(OpImageSampleImplicitLod, h.t_v4, h.load(t_samp, v_t_ao), uv)
    tex_em  = h.op(OpImageSampleImplicitLod, h.t_v4, h.load(t_samp, v_t_em), uv)

    albedo = h.mul(h.t_v3,
                   h.v3(h.ext(h.t_f32, col4, 0), h.ext(h.t_f32, col4, 1), h.ext(h.t_f32, col4, 2)),
                   h.v3(h.ext(h.t_f32, tex_alb, 0), h.ext(h.t_f32, tex_alb, 1), h.ext(h.t_f32, tex_alb, 2)))
    alb_r = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(1)))
    em_m  = h.load(h.t_v4, h.chain(h.t_v4, SCPushConstant, v_pc, h.ci(2)))
    pc_ao = h.load(h.t_f32, h.chain(h.t_f32, SCPushConstant, v_pc, h.ci(3)))
    has_nm = h.load(h.t_u32, h.chain(h.t_u32, SCPushConstant, v_pc, h.ci(4)))

    rough = h.fclamp(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, alb_r, 3), h.ext(h.t_f32, tex_mr, 1)), h.cf(0.045), h.cf(1.0))
    metal = h.fclamp(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, em_m, 3), h.ext(h.t_f32, tex_mr, 2)), h.cf(0.0), h.cf(1.0))
    ao    = h.fclamp(h.t_f32, h.mul(h.t_f32, pc_ao, h.ext(h.t_f32, tex_ao, 0)), h.cf(0.0), h.cf(1.0))
    emission = h.mul(h.t_v3,
                     h.v3(h.ext(h.t_f32, em_m, 0), h.ext(h.t_f32, em_m, 1), h.ext(h.t_f32, em_m, 2)),
                     h.v3(h.ext(h.t_f32, tex_em, 0), h.ext(h.t_f32, tex_em, 1), h.ext(h.t_f32, tex_em, 2)))

    dp2perp = h.fcross(dp2, wn_raw)
    dp1perp = h.fcross(wn_raw, dp1)
    T_raw = h.add(h.t_v3, h.vscale(h.t_v3, dp2perp, h.ext(h.t_f32, duv1, 0)), h.vscale(h.t_v3, dp1perp, h.ext(h.t_f32, duv2, 0)))
    B_raw = h.add(h.t_v3, h.vscale(h.t_v3, dp2perp, h.ext(h.t_f32, duv1, 1)), h.vscale(h.t_v3, dp1perp, h.ext(h.t_f32, duv2, 1)))
    invmax = h.fmax(h.t_f32, h.fmax(h.t_f32, h.fdot(T_raw, T_raw), h.fdot(B_raw, B_raw)), h.cf(1e-8))
    inv_len = h.div(h.t_f32, h.cf(1.0), h.fsqrt(h.t_f32, invmax))
    T = h.vscale(h.t_v3, T_raw, inv_len)
    B = h.vscale(h.t_v3, B_raw, inv_len)
    nm_ts = h.sub(h.t_v3,
                  h.vscale(h.t_v3, h.v3(h.ext(h.t_f32, tex_nrm, 0), h.ext(h.t_f32, tex_nrm, 1), h.ext(h.t_f32, tex_nrm, 2)), h.cf(2.0)),
                  h.cv3(1.0, 1.0, 1.0))
    wn_mapped = h.fnorm(h.add(h.t_v3,
                              h.add(h.t_v3, h.vscale(h.t_v3, T, h.ext(h.t_f32, nm_ts, 0)), h.vscale(h.t_v3, B, h.ext(h.t_f32, nm_ts, 1))),
                              h.vscale(h.t_v3, wn_raw, h.ext(h.t_f32, nm_ts, 2))))
    use_nm = h.op(OpINotEqual, h.t_bool, has_nm, h.cu(0))
    t_bv3 = b.id(); b.inst(b.types_consts, OpTypeVector, t_bv3, h.t_bool, 3)
    use_nm3 = h.op(OpCompositeConstruct, t_bv3, use_nm, use_nm, use_nm)
    n = h.op(OpSelect, h.t_v3, use_nm3, wn_mapped, wn_raw)

    cam_near = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(2)))
    cam_pos = h.v3(h.ext(h.t_f32, cam_near, 0), h.ext(h.t_f32, cam_near, 1), h.ext(h.t_f32, cam_near, 2))
    v = h.fnorm(h.sub(h.t_v3, cam_pos, wp))
    ndotv = h.fmax(h.t_f32, h.fdot(n, v), h.cf(1e-4))
    f0 = h.fmix(h.t_v3, h.cv3(0.04, 0.04, 0.04), albedo, h.splat3(metal))

    def eval_brdf(l_dir, radiance):
        ndotl = h.fmax(h.t_f32, h.fdot(n, l_dir), h.cf(0.0))
        halfv = h.fnorm(h.add(h.t_v3, v, l_dir))
        ndoth = h.fmax(h.t_f32, h.fdot(n, halfv), h.cf(0.0))
        hdotv = h.fmax(h.t_f32, h.fdot(halfv, v), h.cf(0.0))

        a = h.mul(h.t_f32, rough, rough)
        a2 = h.mul(h.t_f32, a, a)
        d_term = h.add(h.t_f32, h.mul(h.t_f32, h.mul(h.t_f32, ndoth, ndoth), h.sub(h.t_f32, a2, h.cf(1.0))), h.cf(1.0))
        ndf = h.div(h.t_f32, a2, h.fmax(h.t_f32, h.mul(h.t_f32, h.cf(3.14159265), h.mul(h.t_f32, d_term, d_term)), h.cf(1e-6)))

        rp1 = h.add(h.t_f32, rough, h.cf(1.0))
        k = h.mul(h.t_f32, h.mul(h.t_f32, rp1, rp1), h.cf(0.125))
        omk = h.sub(h.t_f32, h.cf(1.0), k)
        g1 = h.div(h.t_f32, ndotv, h.fmax(h.t_f32, h.add(h.t_f32, h.mul(h.t_f32, ndotv, omk), k), h.cf(1e-6)))
        g2 = h.div(h.t_f32, ndotl, h.fmax(h.t_f32, h.add(h.t_f32, h.mul(h.t_f32, ndotl, omk), k), h.cf(1e-6)))
        geom = h.mul(h.t_f32, g1, g2)

        f_base = h.fclamp(h.t_f32, h.sub(h.t_f32, h.cf(1.0), hdotv), h.cf(0.0), h.cf(1.0))
        f2 = h.mul(h.t_f32, f_base, f_base)
        f5 = h.mul(h.t_f32, h.mul(h.t_f32, f2, f2), f_base)
        F = h.add(h.t_v3, f0, h.vscale(h.t_v3, h.sub(h.t_v3, h.cv3(1.0, 1.0, 1.0), f0), f5))

        spec = h.vscale(h.t_v3, F, h.div(h.t_f32, h.mul(h.t_f32, ndf, geom), h.fmax(h.t_f32, h.mul(h.t_f32, h.cf(4.0), h.mul(h.t_f32, ndotv, ndotl)), h.cf(1e-4))))
        kD = h.vscale(h.t_v3, h.sub(h.t_v3, h.cv3(1.0, 1.0, 1.0), F), h.sub(h.t_f32, h.cf(1.0), metal))
        diff = h.vscale(h.t_v3, h.mul(h.t_v3, kD, albedo), h.cf(1.0 / 3.14159265))
        return h.vscale(h.t_v3, h.mul(h.t_v3, h.add(h.t_v3, diff, spec), radiance), ndotl)

    # 1. Directional Sun + 4-Cascade 2x2 Atlas Shadow Sampling (3x3 PCF)
    sun_dir_int = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(3)))
    sun_col_far = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(4)))
    csm_meta    = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(5)))
    csm_splits  = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(6)))

    sun_dir = h.fnorm(h.v3(h.ext(h.t_f32, sun_dir_int, 0), h.ext(h.t_f32, sun_dir_int, 1), h.ext(h.t_f32, sun_dir_int, 2)))
    sun_int = h.ext(h.t_f32, sun_dir_int, 3)
    sun_col = h.v3(h.ext(h.t_f32, sun_col_far, 0), h.ext(h.t_f32, sun_col_far, 1), h.ext(h.t_f32, sun_col_far, 2))
    sres = h.fmax(h.t_f32, h.ext(h.t_f32, csm_meta, 0), h.cf(1.0))
    dbias = h.ext(h.t_f32, csm_meta, 1)

    c_idx = h.ci(3)
    c_idx = h.op(OpSelect, h.t_i32, h.op(OpFOrdLessThanEqual, h.t_bool, vz, h.ext(h.t_f32, csm_splits, 2)), h.ci(2), c_idx)
    c_idx = h.op(OpSelect, h.t_i32, h.op(OpFOrdLessThanEqual, h.t_bool, vz, h.ext(h.t_f32, csm_splits, 1)), h.ci(1), c_idx)
    c_idx = h.op(OpSelect, h.t_i32, h.op(OpFOrdLessThanEqual, h.t_bool, vz, h.ext(h.t_f32, csm_splits, 0)), h.ci(0), c_idx)

    csm_vp = h.load(h.t_m4, h.chain(h.t_m4, SCUniform, v_ubo, h.ci(7), c_idx))
    ndotl_sun = h.fclamp(h.t_f32, h.fdot(n, sun_dir), h.cf(0.0), h.cf(1.0))
    normal_off = h.add(h.t_f32, h.mul(h.t_f32, h.cf(0.03), h.sub(h.t_f32, h.cf(1.0), ndotl_sun)), h.cf(0.01))
    wp_biased = h.add(h.t_v3, wp, h.vscale(h.t_v3, n, normal_off))
    lclip = h.op(OpMatrixTimesVector, h.t_v4, csm_vp, h.v4(h.ext(h.t_f32, wp_biased, 0), h.ext(h.t_f32, wp_biased, 1), h.ext(h.t_f32, wp_biased, 2), h.cf(1.0)))
    lu = h.add(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, lclip, 0), h.cf(0.5)), h.cf(0.5))
    lv = h.add(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, lclip, 1), h.cf(0.5)), h.cf(0.5))
    lz = h.ext(h.t_f32, lclip, 2)

    in_u = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, lu, h.cf(0.0)), h.op(OpFOrdLessThanEqual, h.t_bool, lu, h.cf(1.0)))
    in_v = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, lv, h.cf(0.0)), h.op(OpFOrdLessThanEqual, h.t_bool, lv, h.cf(1.0)))
    in_z = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThan, h.t_bool, lz, h.cf(0.0)), h.op(OpFOrdLessThan, h.t_bool, lz, h.cf(1.0)))
    in_sh = h.op(OpLogicalAnd, h.t_bool, in_u, h.op(OpLogicalAnd, h.t_bool, in_v, in_z))

    qx = h.op(OpSelect, h.t_f32, h.op(OpIEqual, h.t_bool, h.op(199, h.t_i32, c_idx, h.ci(1)), h.ci(1)), h.cf(0.5), h.cf(0.0))
    qy = h.op(OpSelect, h.t_f32, h.op(OpSLessThan, h.t_bool, h.ci(1), c_idx), h.cf(0.5), h.cf(0.0))
    atlas_u = h.add(h.t_f32, qx, h.mul(h.t_f32, lu, h.cf(0.5)))
    atlas_v = h.add(h.t_f32, qy, h.mul(h.t_f32, lv, h.cf(0.5)))
    texel_step = h.div(h.t_f32, h.cf(0.5), sres)
    bias = h.fmax(h.t_f32, h.mul(h.t_f32, dbias, h.sub(h.t_f32, h.cf(1.0), ndotl_sun)), h.cf(0.0008))

    h.store(var_vis, h.cf(1.0))

    lbl_sh_then = b.id()
    lbl_sh_merge = b.id()
    b.inst(b.funcs, OpSelectionMerge, lbl_sh_merge, 0)
    b.inst(b.funcs, OpBranchConditional, in_sh, lbl_sh_then, lbl_sh_merge)

    b.inst(b.funcs, OpLabel, lbl_sh_then)
    sh_samp = h.load(t_samp, v_shadow)
    sum_var = var_vis
    h.store(sum_var, h.cf(0.0))

    h.store(var_pcf_dy, h.ci(-1))
    dy_hdr = b.id(); dy_body = b.id(); dy_cont = b.id(); dy_merge = b.id()
    b.inst(b.funcs, OpBranch, dy_hdr)
    b.inst(b.funcs, OpLabel, dy_hdr)
    dy_val = h.load(h.t_i32, var_pcf_dy)
    dy_cond = h.op(OpSLessThan, h.t_bool, dy_val, h.ci(2))
    b.inst(b.funcs, OpLoopMerge, dy_merge, dy_cont, 0)
    b.inst(b.funcs, OpBranchConditional, dy_cond, dy_body, dy_merge)

    b.inst(b.funcs, OpLabel, dy_body)
    h.store(var_pcf_dx, h.ci(-1))
    dx_hdr = b.id(); dx_body = b.id(); dx_cont = b.id(); dx_merge = b.id()
    b.inst(b.funcs, OpBranch, dx_hdr)
    b.inst(b.funcs, OpLabel, dx_hdr)
    dx_val = h.load(h.t_i32, var_pcf_dx)
    dx_cond = h.op(OpSLessThan, h.t_bool, dx_val, h.ci(2))
    b.inst(b.funcs, OpLoopMerge, dx_merge, dx_cont, 0)
    b.inst(b.funcs, OpBranchConditional, dx_cond, dx_body, dx_merge)

    b.inst(b.funcs, OpLabel, dx_body)
    f_dx = h.op(OpConvertSToF, h.t_f32, dx_val)
    f_dy = h.op(OpConvertSToF, h.t_f32, dy_val)
    half_ts = h.mul(h.t_f32, h.cf(0.5), texel_step)
    su = h.fclamp(h.t_f32, h.add(h.t_f32, atlas_u, h.mul(h.t_f32, f_dx, texel_step)), h.add(h.t_f32, qx, half_ts), h.sub(h.t_f32, h.add(h.t_f32, qx, h.cf(0.5)), half_ts))
    sv = h.fclamp(h.t_f32, h.add(h.t_f32, atlas_v, h.mul(h.t_f32, f_dy, texel_step)), h.add(h.t_f32, qy, half_ts), h.sub(h.t_f32, h.add(h.t_f32, qy, h.cf(0.5)), half_ts))
    s4 = h.op(OpImageSampleExplicitLod, h.t_v4, sh_samp, h.v2(su, sv), 2, h.cf(0.0))
    map_d = h.ext(h.t_f32, s4, 0)
    lit_cmp = h.op(OpFOrdLessThanEqual, h.t_bool, h.sub(h.t_f32, lz, bias), map_d)
    contrib = h.op(OpSelect, h.t_f32, lit_cmp, h.cf(1.0 / 9.0), h.cf(0.0))
    h.store(sum_var, h.add(h.t_f32, h.load(h.t_f32, sum_var), contrib))
    b.inst(b.funcs, OpBranch, dx_cont)

    b.inst(b.funcs, OpLabel, dx_cont)
    h.store(var_pcf_dx, h.op(OpIAdd, h.t_i32, h.load(h.t_i32, var_pcf_dx), h.ci(1)))
    b.inst(b.funcs, OpBranch, dx_hdr)
    b.inst(b.funcs, OpLabel, dx_merge)
    b.inst(b.funcs, OpBranch, dy_cont)

    b.inst(b.funcs, OpLabel, dy_cont)
    h.store(var_pcf_dy, h.op(OpIAdd, h.t_i32, h.load(h.t_i32, var_pcf_dy), h.ci(1)))
    b.inst(b.funcs, OpBranch, dy_hdr)
    b.inst(b.funcs, OpLabel, dy_merge)
    b.inst(b.funcs, OpBranch, lbl_sh_merge)

    b.inst(b.funcs, OpLabel, lbl_sh_merge)
    vis = h.load(h.t_f32, var_vis)
    sun_lo = eval_brdf(sun_dir, h.vscale(h.t_v3, sun_col, h.mul(h.t_f32, sun_int, vis)))
    h.store(var_lo, sun_lo)

    # 2. Clustered Point Light Loop + Per-Point-Light 6-Face Shadow Sampling
    pt_sh_idx4 = h.load(h.t_iv4, h.chain(h.t_iv4, SCUniform, v_ubo, h.ci(8)))
    pt_sh_meta = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ubo, h.ci(9)))
    pt_fres    = h.fmax(h.t_f32, h.ext(h.t_f32, pt_sh_meta, 0), h.cf(1.0))
    pt_dbias   = h.ext(h.t_f32, pt_sh_meta, 1)

    l_count = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(0)))
    cx_max = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(1)))
    cy_max = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(2)))
    cz_max = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(3)))
    near_z = h.fmax(h.t_f32, h.load(h.t_f32, h.chain(h.t_f32, SCUniform, v_ssbo, h.ci(8))), h.cf(0.05))
    far_z  = h.fmax(h.t_f32, h.load(h.t_f32, h.chain(h.t_f32, SCUniform, v_ssbo, h.ci(9))), h.cf(1.0))

    sw = h.fmax(h.t_f32, h.ext(h.t_f32, csm_meta, 2), h.cf(1.0))
    sh = h.fmax(h.t_f32, h.ext(h.t_f32, csm_meta, 3), h.cf(1.0))
    fc = h.load(h.t_v4, v_fragcoord)
    nx = h.fclamp(h.t_f32, h.div(h.t_f32, h.ext(h.t_f32, fc, 0), sw), h.cf(0.0), h.cf(0.999))
    ny = h.fclamp(h.t_f32, h.div(h.t_f32, h.ext(h.t_f32, fc, 1), sh), h.cf(0.0), h.cf(0.999))

    f_cx = h.op(OpConvertUToF, h.t_f32, cx_max)
    f_cy = h.op(OpConvertUToF, h.t_f32, cy_max)
    f_cz = h.op(OpConvertUToF, h.t_f32, cz_max)
    zt = h.fclamp(h.t_f32, h.div(h.t_f32, h.flog(h.t_f32, h.div(h.t_f32, h.fmax(h.t_f32, vz, near_z), near_z)), h.flog(h.t_f32, h.div(h.t_f32, far_z, near_z))), h.cf(0.0), h.cf(0.999))

    icx = h.op(OpConvertFToS, h.t_i32, h.ffloor(h.t_f32, h.mul(h.t_f32, nx, f_cx)))
    icy = h.op(OpConvertFToS, h.t_i32, h.ffloor(h.t_f32, h.mul(h.t_f32, ny, f_cy)))
    icz = h.op(OpConvertFToS, h.t_i32, h.ffloor(h.t_f32, h.mul(h.t_f32, zt, f_cz)))

    ucx_m = h.op(OpConvertFToS, h.t_i32, f_cx)
    ucy_m = h.op(OpConvertFToS, h.t_i32, f_cy)
    cell_idx_i = h.op(OpIAdd, h.t_i32, h.op(OpIMul, h.t_i32, h.op(OpIAdd, h.t_i32, h.op(OpIMul, h.t_i32, icz, ucy_m), icy), ucx_m), icx)

    cell_off = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(5), cell_idx_i, h.ci(0)))
    cell_cnt = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(5), cell_idx_i, h.ci(1)))
    has_lights = h.op(OpINotEqual, h.t_bool, l_count, h.cu(0))
    eff_cnt = h.op(OpSelect, h.t_u32, has_lights, cell_cnt, h.cu(0))

    h.store(var_li, h.cu(0))
    l_hdr = b.id(); l_body = b.id(); l_cont = b.id(); l_merge = b.id()
    b.inst(b.funcs, OpBranch, l_hdr)
    b.inst(b.funcs, OpLabel, l_hdr)
    li_val = h.load(h.t_u32, var_li)
    l_cond = h.op(OpULessThan, h.t_bool, li_val, eff_cnt)
    b.inst(b.funcs, OpLoopMerge, l_merge, l_cont, 0)
    b.inst(b.funcs, OpBranchConditional, l_cond, l_body, l_merge)

    b.inst(b.funcs, OpLabel, l_body)
    idx_slot = h.op(OpIAdd, h.t_u32, cell_off, li_val)
    light_idx = h.load(h.t_u32, h.chain(h.t_u32, SCUniform, v_ssbo, h.ci(6), idx_slot))
    pr = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ssbo, h.ci(4), light_idx, h.ci(0)))
    ci4 = h.load(h.t_v4, h.chain(h.t_v4, SCUniform, v_ssbo, h.ci(4), light_idx, h.ci(1)))

    lpos = h.v3(h.ext(h.t_f32, pr, 0), h.ext(h.t_f32, pr, 1), h.ext(h.t_f32, pr, 2))
    lrad_max = h.fmax(h.t_f32, h.ext(h.t_f32, pr, 3), h.cf(0.1))
    delta = h.sub(h.t_v3, lpos, wp)
    dist2 = h.fdot(delta, delta)
    dist = h.fsqrt(h.t_f32, h.fmax(h.t_f32, dist2, h.cf(1e-4)))
    ldir = h.vscale(h.t_v3, delta, h.div(h.t_f32, h.cf(1.0), dist))

    ratio = h.div(h.t_f32, dist, lrad_max)
    r2 = h.mul(h.t_f32, ratio, ratio)
    win = h.fmax(h.t_f32, h.sub(h.t_f32, h.cf(1.0), h.mul(h.t_f32, r2, r2)), h.cf(0.0))
    atten = h.div(h.t_f32, h.mul(h.t_f32, win, win), h.add(h.t_f32, dist2, h.cf(1.0)))

    # Check if light_idx maps to a shadow-casting point light slot 0..3
    li_i = h.op(OpBitcast, h.t_i32, light_idx)
    sh_slot = h.ci(-1)
    sh_slot = h.op(OpSelect, h.t_i32, h.op(OpIEqual, h.t_bool, h.ext(h.t_i32, pt_sh_idx4, 3), li_i), h.ci(3), sh_slot)
    sh_slot = h.op(OpSelect, h.t_i32, h.op(OpIEqual, h.t_bool, h.ext(h.t_i32, pt_sh_idx4, 2), li_i), h.ci(2), sh_slot)
    sh_slot = h.op(OpSelect, h.t_i32, h.op(OpIEqual, h.t_bool, h.ext(h.t_i32, pt_sh_idx4, 1), li_i), h.ci(1), sh_slot)
    sh_slot = h.op(OpSelect, h.t_i32, h.op(OpIEqual, h.t_bool, h.ext(h.t_i32, pt_sh_idx4, 0), li_i), h.ci(0), sh_slot)

    h.store(var_pt_vis, h.cf(1.0))
    has_pt_sh = h.op(OpSLessThan, h.t_bool, h.ci(-1), sh_slot)
    pt_sh_then = b.id(); pt_sh_merge = b.id()
    b.inst(b.funcs, OpSelectionMerge, pt_sh_merge, 0)
    b.inst(b.funcs, OpBranchConditional, has_pt_sh, pt_sh_then, pt_sh_merge)

    b.inst(b.funcs, OpLabel, pt_sh_then)
    ndotl_pt = h.fclamp(h.t_f32, h.fdot(n, ldir), h.cf(0.0), h.cf(1.0))
    pt_noff = h.add(h.t_f32, h.mul(h.t_f32, h.cf(0.035), h.sub(h.t_f32, h.cf(1.0), ndotl_pt)), h.cf(0.015))
    wp_ptb = h.add(h.t_v3, wp, h.vscale(h.t_v3, n, pt_noff))
    d_pt = h.sub(h.t_v3, wp_ptb, lpos)
    dx_f = h.ext(h.t_f32, d_pt, 0)
    dy_f = h.ext(h.t_f32, d_pt, 1)
    dz_f = h.ext(h.t_f32, d_pt, 2)
    ax = h.fabs(h.t_f32, dx_f)
    ay = h.fabs(h.t_f32, dy_f)
    az = h.fabs(h.t_f32, dz_f)

    fx = h.op(OpSelect, h.t_i32, h.op(OpFOrdGreaterThanEqual, h.t_bool, dx_f, h.cf(0.0)), h.ci(0), h.ci(1))
    fy = h.op(OpSelect, h.t_i32, h.op(OpFOrdGreaterThanEqual, h.t_bool, dy_f, h.cf(0.0)), h.ci(2), h.ci(3))
    fz = h.op(OpSelect, h.t_i32, h.op(OpFOrdGreaterThanEqual, h.t_bool, dz_f, h.cf(0.0)), h.ci(4), h.ci(5))
    x_dom = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, ax, ay), h.op(OpFOrdGreaterThanEqual, h.t_bool, ax, az))
    y_dom = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, ay, ax), h.op(OpFOrdGreaterThanEqual, h.t_bool, ay, az))
    face_i = h.op(OpSelect, h.t_i32, x_dom, fx, h.op(OpSelect, h.t_i32, y_dom, fy, fz))

    vp_idx = h.op(OpIAdd, h.t_i32, h.op(OpIMul, h.t_i32, sh_slot, h.ci(6)), face_i)
    pt_vp = h.load(h.t_m4, h.chain(h.t_m4, SCUniform, v_ubo, h.ci(11), vp_idx))
    pclip = h.op(OpMatrixTimesVector, h.t_v4, pt_vp, h.v4(h.ext(h.t_f32, wp_ptb, 0), h.ext(h.t_f32, wp_ptb, 1), h.ext(h.t_f32, wp_ptb, 2), h.cf(1.0)))
    pw = h.ext(h.t_f32, pclip, 3)
    piw = h.div(h.t_f32, h.cf(1.0), h.fmax(h.t_f32, pw, h.cf(1e-5)))
    plu = h.add(h.t_f32, h.mul(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, pclip, 0), piw), h.cf(0.5)), h.cf(0.5))
    plv = h.add(h.t_f32, h.mul(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, pclip, 1), piw), h.cf(0.5)), h.cf(0.5))
    plz = h.mul(h.t_f32, h.ext(h.t_f32, pclip, 2), piw)

    in_pw = h.op(OpFOrdGreaterThan, h.t_bool, pw, h.cf(1e-5))
    in_pu = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, plu, h.cf(0.0)), h.op(OpFOrdLessThanEqual, h.t_bool, plu, h.cf(1.0)))
    in_pv = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThanEqual, h.t_bool, plv, h.cf(0.0)), h.op(OpFOrdLessThanEqual, h.t_bool, plv, h.cf(1.0)))
    in_pz = h.op(OpLogicalAnd, h.t_bool, h.op(OpFOrdGreaterThan, h.t_bool, plz, h.cf(0.0)), h.op(OpFOrdLessThan, h.t_bool, plz, h.cf(1.0)))
    in_pt = h.op(OpLogicalAnd, h.t_bool, in_pw, h.op(OpLogicalAnd, h.t_bool, in_pu, h.op(OpLogicalAnd, h.t_bool, in_pv, in_pz)))

    tile_w = h.cf(1.0 / 6.0)
    tile_h = h.cf(1.0 / 4.0)
    tx0 = h.mul(h.t_f32, h.op(OpConvertSToF, h.t_f32, face_i), tile_w)
    ty0 = h.mul(h.t_f32, h.op(OpConvertSToF, h.t_f32, sh_slot), tile_h)
    pt_au = h.add(h.t_f32, tx0, h.mul(h.t_f32, plu, tile_w))
    pt_av = h.add(h.t_f32, ty0, h.mul(h.t_f32, plv, tile_h))
    step_u = h.div(h.t_f32, tile_w, pt_fres)
    step_v = h.div(h.t_f32, tile_h, pt_fres)
    pt_bias = h.fmax(h.t_f32, h.mul(h.t_f32, pt_dbias, h.sub(h.t_f32, h.cf(1.0), ndotl_pt)), h.cf(0.00008))

    pt_in_then = b.id(); pt_in_merge = b.id()
    b.inst(b.funcs, OpSelectionMerge, pt_in_merge, 0)
    b.inst(b.funcs, OpBranchConditional, in_pt, pt_in_then, pt_in_merge)

    b.inst(b.funcs, OpLabel, pt_in_then)
    pt_samp = h.load(t_samp, v_pt_sh)
    h.store(var_pt_vis, h.cf(0.0))

    h.store(var_pt_dy, h.ci(-1))
    pdy_hdr = b.id(); pdy_body = b.id(); pdy_cont = b.id(); pdy_merge = b.id()
    b.inst(b.funcs, OpBranch, pdy_hdr)
    b.inst(b.funcs, OpLabel, pdy_hdr)
    pdy_v = h.load(h.t_i32, var_pt_dy)
    pdy_cond = h.op(OpSLessThan, h.t_bool, pdy_v, h.ci(2))
    b.inst(b.funcs, OpLoopMerge, pdy_merge, pdy_cont, 0)
    b.inst(b.funcs, OpBranchConditional, pdy_cond, pdy_body, pdy_merge)

    b.inst(b.funcs, OpLabel, pdy_body)
    h.store(var_pt_dx, h.ci(-1))
    pdx_hdr = b.id(); pdx_body = b.id(); pdx_cont = b.id(); pdx_merge = b.id()
    b.inst(b.funcs, OpBranch, pdx_hdr)
    b.inst(b.funcs, OpLabel, pdx_hdr)
    pdx_v = h.load(h.t_i32, var_pt_dx)
    pdx_cond = h.op(OpSLessThan, h.t_bool, pdx_v, h.ci(2))
    b.inst(b.funcs, OpLoopMerge, pdx_merge, pdx_cont, 0)
    b.inst(b.funcs, OpBranchConditional, pdx_cond, pdx_body, pdx_merge)

    b.inst(b.funcs, OpLabel, pdx_body)
    half_su = h.mul(h.t_f32, h.cf(0.5), step_u)
    half_sv = h.mul(h.t_f32, h.cf(0.5), step_v)
    psu = h.fclamp(h.t_f32, h.add(h.t_f32, pt_au, h.mul(h.t_f32, h.op(OpConvertSToF, h.t_f32, pdx_v), step_u)), h.add(h.t_f32, tx0, half_su), h.sub(h.t_f32, h.add(h.t_f32, tx0, tile_w), half_su))
    psv = h.fclamp(h.t_f32, h.add(h.t_f32, pt_av, h.mul(h.t_f32, h.op(OpConvertSToF, h.t_f32, pdy_v), step_v)), h.add(h.t_f32, ty0, half_sv), h.sub(h.t_f32, h.add(h.t_f32, ty0, tile_h), half_sv))
    ps4 = h.op(OpImageSampleExplicitLod, h.t_v4, pt_samp, h.v2(psu, psv), 2, h.cf(0.0))
    pmap_d = h.ext(h.t_f32, ps4, 0)
    plit_c = h.op(OpFOrdLessThanEqual, h.t_bool, h.sub(h.t_f32, plz, pt_bias), pmap_d)
    pcontrib = h.op(OpSelect, h.t_f32, plit_c, h.cf(1.0 / 9.0), h.cf(0.0))
    h.store(var_pt_vis, h.add(h.t_f32, h.load(h.t_f32, var_pt_vis), pcontrib))
    b.inst(b.funcs, OpBranch, pdx_cont)

    b.inst(b.funcs, OpLabel, pdx_cont)
    h.store(var_pt_dx, h.op(OpIAdd, h.t_i32, h.load(h.t_i32, var_pt_dx), h.ci(1)))
    b.inst(b.funcs, OpBranch, pdx_hdr)
    b.inst(b.funcs, OpLabel, pdx_merge)
    b.inst(b.funcs, OpBranch, pdy_cont)

    b.inst(b.funcs, OpLabel, pdy_cont)
    h.store(var_pt_dy, h.op(OpIAdd, h.t_i32, h.load(h.t_i32, var_pt_dy), h.ci(1)))
    b.inst(b.funcs, OpBranch, pdy_hdr)
    b.inst(b.funcs, OpLabel, pdy_merge)
    b.inst(b.funcs, OpBranch, pt_in_merge)

    b.inst(b.funcs, OpLabel, pt_in_merge)
    b.inst(b.funcs, OpBranch, pt_sh_merge)

    b.inst(b.funcs, OpLabel, pt_sh_merge)
    pt_vis = h.load(h.t_f32, var_pt_vis)

    lcol = h.v3(h.ext(h.t_f32, ci4, 0), h.ext(h.t_f32, ci4, 1), h.ext(h.t_f32, ci4, 2))
    lrad = h.vscale(h.t_v3, lcol, h.mul(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, ci4, 3), atten), pt_vis))
    pt_lo = eval_brdf(ldir, lrad)
    h.store(var_lo, h.add(h.t_v3, h.load(h.t_v3, var_lo), pt_lo))
    b.inst(b.funcs, OpBranch, l_cont)

    b.inst(b.funcs, OpLabel, l_cont)
    h.store(var_li, h.op(OpIAdd, h.t_i32 if False else h.t_u32, h.load(h.t_u32, var_li), h.cu(1)))
    b.inst(b.funcs, OpBranch, l_hdr)

    b.inst(b.funcs, OpLabel, l_merge)

    hemi = h.add(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, n, 1), h.cf(0.5)), h.cf(0.5))
    sky = h.fmix(h.t_v3, h.cv3(0.05, 0.05, 0.06), h.cv3(0.14, 0.18, 0.25), h.splat3(hemi))
    amb = h.vscale(h.t_v3, h.mul(h.t_v3, sky, albedo), h.mul(h.t_f32, h.sub(h.t_f32, h.cf(1.0), h.mul(h.t_f32, metal, h.cf(0.65))), ao))
    hdr_total = h.add(h.t_v3, h.add(h.t_v3, amb, h.load(h.t_v3, var_lo)), emission)
    geo_mode = h.load(h.t_u32, h.chain(h.t_u32, SCPushConstant, v_pc, h.ci(9)))

    def sel3(cond_b, a3, b3):
        c3 = h.op(OpCompositeConstruct, t_bv3, cond_b, cond_b, cond_b)
        return h.op(OpSelect, h.t_v3, c3, a3, b3)

    clay_k = h.cv3(0.453459, 0.786000, 0.423228)
    clay_d = h.fclamp(h.t_f32, h.fdot(n, clay_k), h.cf(0.0), h.cf(1.0))
    clay_h = h.add(h.t_f32, h.mul(h.t_f32, h.ext(h.t_f32, n, 1), h.cf(0.5)), h.cf(0.5))
    clay_l = h.add(h.t_f32, h.cf(0.22), h.add(h.t_f32, h.mul(h.t_f32, clay_d, h.cf(0.65)), h.mul(h.t_f32, clay_h, h.cf(0.20))))
    clay_rgb = h.vscale(h.t_v3, h.cv3(0.46, 0.45, 0.44), clay_l)

    norm_rgb = h.fclamp(h.t_v3, h.add(h.t_v3, h.vscale(h.t_v3, n, h.cf(0.5)), h.cv3(0.5, 0.5, 0.5)), h.cv3(0.0, 0.0, 0.0), h.cv3(1.0, 1.0, 1.0))

    slope_v = h.sub(h.t_f32, h.cf(1.0), h.fclamp(h.t_f32, h.ext(h.t_f32, n, 1), h.cf(0.0), h.cf(1.0)))
    st1 = h.fclamp(h.t_f32, h.mul(h.t_f32, slope_v, h.cf(2.0)), h.cf(0.0), h.cf(1.0))
    st2 = h.fclamp(h.t_f32, h.mul(h.t_f32, h.sub(h.t_f32, slope_v, h.cf(0.5)), h.cf(2.0)), h.cf(0.0), h.cf(1.0))
    slope_low = h.fmix(h.t_v3, h.cv3(0.10, 0.68, 0.30), h.cv3(0.92, 0.72, 0.15), h.splat3(st1))
    slope_rgb = h.fmix(h.t_v3, slope_low, h.cv3(0.90, 0.15, 0.12), h.splat3(st2))

    curv_num = h.sub(h.t_f32, h.fdot(dnx, dp1), h.fdot(dny, dp2))
    curv_den = h.fmax(h.t_f32, h.fsqrt(h.t_f32, h.add(h.t_f32, h.fdot(dp1, dp1), h.fdot(dp2, dp2))), h.cf(1e-4))
    curv_k = h.fclamp(h.t_f32, h.mul(h.t_f32, h.div(h.t_f32, curv_num, curv_den), h.cf(2.0)), h.cf(-1.0), h.cf(1.0))
    curv_pos = h.fmax(h.t_f32, curv_k, h.cf(0.0))
    curv_neg = h.fmax(h.t_f32, h.fneg(h.t_f32, curv_k), h.cf(0.0))
    curv_raw = h.add(h.t_v3,
                     h.add(h.t_v3, h.cv3(0.35, 0.35, 0.38), h.vscale(h.t_v3, h.cv3(0.60, 0.10, -0.26), curv_pos)),
                     h.vscale(h.t_v3, h.cv3(-0.25, 0.15, 0.57), curv_neg))
    curv_rgb = h.fclamp(h.t_v3, curv_raw, h.cv3(0.0, 0.0, 0.0), h.cv3(1.0, 1.0, 1.0))

    final_hdr = hdr_total
    final_hdr = sel3(h.op(OpIEqual, h.t_bool, geo_mode, h.cu(1)), clay_rgb, final_hdr)
    final_hdr = sel3(h.op(OpIEqual, h.t_bool, geo_mode, h.cu(2)), norm_rgb, final_hdr)
    final_hdr = sel3(h.op(OpIEqual, h.t_bool, geo_mode, h.cu(3)), slope_rgb, final_hdr)
    final_hdr = sel3(h.op(OpIEqual, h.t_bool, geo_mode, h.cu(4)), curv_rgb, final_hdr)

    out4 = h.v4(h.ext(h.t_f32, final_hdr, 0), h.ext(h.t_f32, final_hdr, 1), h.ext(h.t_f32, final_hdr, 2), h.cf(1.0))
    h.store(v_out, out4)
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()
