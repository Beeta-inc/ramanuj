#!/usr/bin/env python3
"""
Minimal zero-dependency SPIR-V 1.0 binary emitter for Ramanuj Engine.
Generates src/render/spirv_embed.c so `make` compiles cleanly with pure gcc.
"""
import os
import struct
import subprocess
import tempfile

SPV_MAGIC = 0x07230203
SPV_VERSION_1_0 = 0x00010000
SPV_GENERATOR = 0x00000000

# Opcodes
OpNop = 0
OpSource = 3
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
OpTypePointer = 32
OpTypeFunction = 33
OpTypeStruct = 30
OpConstant = 43
OpConstantComposite = 44
OpFunction = 54
OpFunctionEnd = 56
OpVariable = 59
OpLoad = 61
OpStore = 62
OpAccessChain = 65
OpCompositeConstruct = 80
OpCompositeExtract = 81
OpVectorShuffle = 79
OpFAdd = 129
OpFSub = 131
OpFMul = 133
OpVectorTimesScalar = 142
OpMatrixTimesVector = 145
OpDot = 148
OpConvertSToF = 111
OpBitwiseAnd = 199
OpShiftRightLogical = 194
OpImageSampleImplicitLod = 87
OpImageWrite = 99
OpLabel = 248
OpReturn = 253
OpCapability = 17
OpMemoryModel = 14
OpEntryPoint = 15
OpExecutionMode = 16
OpExtInstImport = 11
OpExtInst = 12

# Capabilities
CapShader = 1
# Execution models
ExecVertex = 0
ExecFragment = 4
ExecGLCompute = 5
# Execution modes
ModeOriginUpperLeft = 7
ModeLocalSize = 17
# Storage classes
SCUniformConstant = 0
SCInput = 1
SCOutput = 3
SCFunction = 7
SCPushConstant = 9
# Decorations
DecBuiltIn = 11
DecLocation = 30
DecBinding = 33
DecDescriptorSet = 34
DecBlock = 2
DecColMajor = 5
DecMatrixStride = 7
DecOffset = 35
# BuiltIns
BuiltInPosition = 0
BuiltInVertexIndex = 42
BuiltInGlobalInvocationId = 28

def encode_str(s):
    b = s.encode('utf-8') + b'\x00'
    while len(b) % 4 != 0:
        b += b'\x00'
    return list(struct.unpack(f'<{len(b)//4}I', b))

class SpvBuilder:
    def __init__(self):
        self.next_id = 1
        self.caps = []
        self.ext_imports = []
        self.memory_model = []
        self.entry_points = []
        self.exec_modes = []
        self.annotations = []
        self.types_consts = []
        self.globals = []
        self.funcs = []

    def id(self):
        i = self.next_id
        self.next_id += 1
        return i

    def inst(self, buf, op, *words):
        wc = 1 + len(words)
        buf.append((wc << 16) | op)
        buf.extend(words)

    def build(self):
        out = [SPV_MAGIC, SPV_VERSION_1_0, SPV_GENERATOR, self.next_id, 0]
        out.extend(self.caps)
        out.extend(self.ext_imports)
        out.extend(self.memory_model)
        out.extend(self.entry_points)
        out.extend(self.exec_modes)
        out.extend(self.annotations)
        out.extend(self.types_consts)
        out.extend(self.globals)
        out.extend(self.funcs)
        return out

def make_fullscreen_vert():
    b = SpvBuilder()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1) # Logical, GLSL450

    t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, t_void)
    t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, t_fn, t_void)
    t_i32 = b.id(); b.inst(b.types_consts, OpTypeInt, t_i32, 32, 1)
    t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, t_f32, 32)
    t_v2 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v2, t_f32, 2)
    t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v4, t_f32, 4)

    t_ptr_in_i32 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_i32, SCInput, t_i32)
    t_ptr_out_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v4, SCOutput, t_v4)
    t_ptr_out_v2 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v2, SCOutput, t_v2)

    c_0 = b.id(); b.inst(b.types_consts, OpConstant, t_i32, c_0, 0)
    c_1 = b.id(); b.inst(b.types_consts, OpConstant, t_i32, c_1, 1)
    c_2 = b.id(); b.inst(b.types_consts, OpConstant, t_i32, c_2, 2)
    c_f0 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f0, 0x00000000)
    c_f1 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f1, 0x3f800000)
    c_f2 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f2, 0x40000000)
    c_fm1 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_fm1, 0xbf800000)

    v_vidx = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_i32, v_vidx, SCInput)
    v_pos = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v4, v_pos, SCOutput)
    v_uv = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v2, v_uv, SCOutput)

    b.inst(b.annotations, OpDecorate, v_vidx, DecBuiltIn, BuiltInVertexIndex)
    b.inst(b.annotations, OpDecorate, v_pos, DecBuiltIn, BuiltInPosition)
    b.inst(b.annotations, OpDecorate, v_uv, DecLocation, 0)

    fn_main = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecVertex, fn_main, *encode_str("main"), v_vidx, v_pos, v_uv)

    b.inst(b.funcs, OpFunction, t_void, fn_main, 0, t_fn)
    lbl = b.id(); b.inst(b.funcs, OpLabel, lbl)

    # uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2) -> using shift right / and:
    # u = float((idx & 1) * 2), v = float(idx & 2)
    idx = b.id(); b.inst(b.funcs, OpLoad, t_i32, idx, v_vidx)
    # Use: ix = (idx & 1), iy = (idx >> 1) & 1 -> * 2.0
    ix = b.id(); b.inst(b.funcs, OpBitwiseAnd, t_i32, ix, idx, c_1)
    ish = b.id(); b.inst(b.funcs, OpShiftRightLogical, t_i32, ish, idx, c_1)
    iy = b.id(); b.inst(b.funcs, OpBitwiseAnd, t_i32, iy, ish, c_1)
    fx = b.id(); b.inst(b.funcs, OpConvertSToF, t_f32, fx, ix)
    fy = b.id(); b.inst(b.funcs, OpConvertSToF, t_f32, fy, iy)
    u = b.id(); b.inst(b.funcs, OpFMul, t_f32, u, fx, c_f2)
    v = b.id(); b.inst(b.funcs, OpFMul, t_f32, v, fy, c_f2)
    uv = b.id(); b.inst(b.funcs, OpCompositeConstruct, t_v2, uv, u, v)
    b.inst(b.funcs, OpStore, v_uv, uv)

    # pos = vec4(u*2 - 1, v*2 - 1, 0, 1)
    u2 = b.id(); b.inst(b.funcs, OpFMul, t_f32, u2, u, c_f2)
    px = b.id(); b.inst(b.funcs, OpFSub, t_f32, px, u2, c_f1)
    v2 = b.id(); b.inst(b.funcs, OpFMul, t_f32, v2, v, c_f2)
    py = b.id(); b.inst(b.funcs, OpFSub, t_f32, py, v2, c_f1)
    pos = b.id(); b.inst(b.funcs, OpCompositeConstruct, t_v4, pos, px, py, c_f0, c_f1)
    b.inst(b.funcs, OpStore, v_pos, pos)

    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()

def make_fullscreen_frag():
    b = SpvBuilder()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)

    t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, t_void)
    t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, t_fn, t_void)
    t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, t_f32, 32)
    t_v2 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v2, t_f32, 2)
    t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v4, t_f32, 4)
    # OpTypeImage: Result, Sampled Type, Dim(2D=1), Depth(0), Arrayed(0), MS(0), Sampled(1), ImageFormat(Unknown=0)
    t_img = b.id(); b.inst(b.types_consts, OpTypeImage, t_img, t_f32, 1, 0, 0, 0, 1, 0)
    t_samp_img = b.id(); b.inst(b.types_consts, OpTypeSampledImage, t_samp_img, t_img)

    t_ptr_in_v2 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v2, SCInput, t_v2)
    t_ptr_out_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v4, SCOutput, t_v4)
    t_ptr_uni_samp = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_uni_samp, SCUniformConstant, t_samp_img)

    v_uv = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v2, v_uv, SCInput)
    v_out = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v4, v_out, SCOutput)
    v_tex = b.id(); b.inst(b.globals, OpVariable, t_ptr_uni_samp, v_tex, SCUniformConstant)

    b.inst(b.annotations, OpDecorate, v_uv, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_out, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_tex, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_tex, DecBinding, 0)

    fn_main = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecFragment, fn_main, *encode_str("main"), v_uv, v_out)
    b.inst(b.exec_modes, OpExecutionMode, fn_main, ModeOriginUpperLeft)

    b.inst(b.funcs, OpFunction, t_void, fn_main, 0, t_fn)
    lbl = b.id(); b.inst(b.funcs, OpLabel, lbl)
    tex = b.id(); b.inst(b.funcs, OpLoad, t_samp_img, tex, v_tex)
    uv = b.id(); b.inst(b.funcs, OpLoad, t_v2, uv, v_uv)
    col = b.id(); b.inst(b.funcs, OpImageSampleImplicitLod, t_v4, col, tex, uv)
    b.inst(b.funcs, OpStore, v_out, col)
    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()

def make_raster_vert():
    b = SpvBuilder()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)

    t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, t_void)
    t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, t_fn, t_void)
    t_i32 = b.id(); b.inst(b.types_consts, OpTypeInt, t_i32, 32, 1)
    t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, t_f32, 32)
    t_v2 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v2, t_f32, 2)
    t_v3 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v3, t_f32, 3)
    t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v4, t_f32, 4)
    t_m4 = b.id(); b.inst(b.types_consts, OpTypeMatrix, t_m4, t_v4, 4)
    t_pc_struct = b.id(); b.inst(b.types_consts, OpTypeStruct, t_pc_struct, t_m4, t_v4)

    t_ptr_in_v3 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v3, SCInput, t_v3)
    t_ptr_in_v2 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v2, SCInput, t_v2)
    t_ptr_in_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v4, SCInput, t_v4)
    t_ptr_out_v3 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v3, SCOutput, t_v3)
    t_ptr_out_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v4, SCOutput, t_v4)
    t_ptr_pc = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_pc, SCPushConstant, t_pc_struct)
    t_ptr_pc_m4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_pc_m4, SCPushConstant, t_m4)
    t_ptr_pc_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_pc_v4, SCPushConstant, t_v4)

    c_0 = b.id(); b.inst(b.types_consts, OpConstant, t_i32, c_0, 0)
    c_1 = b.id(); b.inst(b.types_consts, OpConstant, t_i32, c_1, 1)
    c_f1 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f1, 0x3f800000)

    v_in_pos = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v3, v_in_pos, SCInput)
    v_in_nrm = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v3, v_in_nrm, SCInput)
    v_in_uv  = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v2, v_in_uv,  SCInput)
    v_in_col = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v4, v_in_col, SCInput)

    v_out_pos = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v4, v_out_pos, SCOutput)
    v_out_nrm = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v3, v_out_nrm, SCOutput)
    v_out_col = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v4, v_out_col, SCOutput)
    v_pc = b.id(); b.inst(b.globals, OpVariable, t_ptr_pc, v_pc, SCPushConstant)

    b.inst(b.annotations, OpDecorate, v_in_pos, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_in_nrm, DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_in_uv,  DecLocation, 2)
    b.inst(b.annotations, OpDecorate, v_in_col, DecLocation, 3)

    b.inst(b.annotations, OpDecorate, v_out_pos, DecBuiltIn, BuiltInPosition)
    b.inst(b.annotations, OpDecorate, v_out_nrm, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_out_col, DecLocation, 1)

    b.inst(b.annotations, OpDecorate, t_pc_struct, DecBlock)
    b.inst(b.annotations, OpMemberDecorate, t_pc_struct, 0, DecColMajor)
    b.inst(b.annotations, OpMemberDecorate, t_pc_struct, 0, DecOffset, 0)
    b.inst(b.annotations, OpMemberDecorate, t_pc_struct, 0, DecMatrixStride, 16)
    b.inst(b.annotations, OpMemberDecorate, t_pc_struct, 1, DecOffset, 64)

    fn_main = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecVertex, fn_main, *encode_str("main"),
           v_in_pos, v_in_nrm, v_in_uv, v_in_col, v_out_pos, v_out_nrm, v_out_col)

    b.inst(b.funcs, OpFunction, t_void, fn_main, 0, t_fn)
    lbl = b.id(); b.inst(b.funcs, OpLabel, lbl)

    pos3 = b.id(); b.inst(b.funcs, OpLoad, t_v3, pos3, v_in_pos)
    px = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, px, pos3, 0)
    py = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, py, pos3, 1)
    pz = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, pz, pos3, 2)
    pos4 = b.id(); b.inst(b.funcs, OpCompositeConstruct, t_v4, pos4, px, py, pz, c_f1)

    p_mvp = b.id(); b.inst(b.funcs, OpAccessChain, t_ptr_pc_m4, p_mvp, v_pc, c_0)
    mvp = b.id(); b.inst(b.funcs, OpLoad, t_m4, mvp, p_mvp)
    clip = b.id(); b.inst(b.funcs, OpMatrixTimesVector, t_v4, clip, mvp, pos4)
    b.inst(b.funcs, OpStore, v_out_pos, clip)

    nrm = b.id(); b.inst(b.funcs, OpLoad, t_v3, nrm, v_in_nrm)
    b.inst(b.funcs, OpStore, v_out_nrm, nrm)
    col = b.id(); b.inst(b.funcs, OpLoad, t_v4, col, v_in_col)
    p_tint = b.id(); b.inst(b.funcs, OpAccessChain, t_ptr_pc_v4, p_tint, v_pc, c_1)
    tint = b.id(); b.inst(b.funcs, OpLoad, t_v4, tint, p_tint)
    tcol = b.id(); b.inst(b.funcs, OpFMul, t_v4, tcol, col, tint)
    b.inst(b.funcs, OpStore, v_out_col, tcol)

    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()

def make_raster_frag():
    b = SpvBuilder()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)

    t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, t_void)
    t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, t_fn, t_void)
    t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, t_f32, 32)
    t_v3 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v3, t_f32, 3)
    t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v4, t_f32, 4)

    t_ptr_in_v3 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v3, SCInput, t_v3)
    t_ptr_in_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_v4, SCInput, t_v4)
    t_ptr_out_v4 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_out_v4, SCOutput, t_v4)

    c_lx = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_lx, 0x3ee66666) # 0.45
    c_ly = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_ly, 0x3f400000) # 0.75
    c_lz = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_lz, 0x3f000000) # 0.50
    c_amb = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_amb, 0x3e99999a) # 0.30
    c_half = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_half, 0x3f000000) # 0.5
    c_f1 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f1, 0x3f800000)
    c_ldir = b.id(); b.inst(b.types_consts, OpConstantComposite, t_v3, c_ldir, c_lx, c_ly, c_lz)

    v_nrm = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v3, v_nrm, SCInput)
    v_col = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_v4, v_col, SCInput)
    v_out = b.id(); b.inst(b.globals, OpVariable, t_ptr_out_v4, v_out, SCOutput)

    b.inst(b.annotations, OpDecorate, v_nrm, DecLocation, 0)
    b.inst(b.annotations, OpDecorate, v_col, DecLocation, 1)
    b.inst(b.annotations, OpDecorate, v_out, DecLocation, 0)

    fn_main = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecFragment, fn_main, *encode_str("main"), v_nrm, v_col, v_out)
    b.inst(b.exec_modes, OpExecutionMode, fn_main, ModeOriginUpperLeft)

    b.inst(b.funcs, OpFunction, t_void, fn_main, 0, t_fn)
    lbl = b.id(); b.inst(b.funcs, OpLabel, lbl)

    nrm = b.id(); b.inst(b.funcs, OpLoad, t_v3, nrm, v_nrm)
    col = b.id(); b.inst(b.funcs, OpLoad, t_v4, col, v_col)
    ndotl = b.id(); b.inst(b.funcs, OpDot, t_f32, ndotl, nrm, c_ldir)
    # wrap lighting: 0.3 + 0.5 * (ndotl * 0.5 + 0.5)
    h1 = b.id(); b.inst(b.funcs, OpFMul, t_f32, h1, ndotl, c_half)
    h2 = b.id(); b.inst(b.funcs, OpFAdd, t_f32, h2, h1, c_half)
    lit = b.id(); b.inst(b.funcs, OpFAdd, t_f32, lit, h2, c_amb)
    shaded = b.id(); b.inst(b.funcs, OpVectorTimesScalar, t_v4, shaded, col, lit)
    r = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, r, shaded, 0)
    g = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, g, shaded, 1)
    bl = b.id(); b.inst(b.funcs, OpCompositeExtract, t_f32, bl, shaded, 2)
    outc = b.id(); b.inst(b.funcs, OpCompositeConstruct, t_v4, outc, r, g, bl, c_f1)
    b.inst(b.funcs, OpStore, v_out, outc)

    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()

def make_compute_clear():
    b = SpvBuilder()
    b.inst(b.caps, OpCapability, CapShader)
    b.inst(b.memory_model, OpMemoryModel, 0, 1)

    t_void = b.id(); b.inst(b.types_consts, OpTypeVoid, t_void)
    t_fn = b.id(); b.inst(b.types_consts, OpTypeFunction, t_fn, t_void)
    t_u32 = b.id(); b.inst(b.types_consts, OpTypeInt, t_u32, 32, 0)
    t_f32 = b.id(); b.inst(b.types_consts, OpTypeFloat, t_f32, 32)
    t_uv3 = b.id(); b.inst(b.types_consts, OpTypeVector, t_uv3, t_u32, 3)
    t_uv2 = b.id(); b.inst(b.types_consts, OpTypeVector, t_uv2, t_u32, 2)
    t_v4 = b.id(); b.inst(b.types_consts, OpTypeVector, t_v4, t_f32, 4)
    # Storage image rgba8 (ImageFormat Rgba8 = 4, Sampled = 2)
    t_img = b.id(); b.inst(b.types_consts, OpTypeImage, t_img, t_f32, 1, 0, 0, 0, 2, 4)
    t_ptr_img = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_img, SCUniformConstant, t_img)
    t_ptr_in_uv3 = b.id(); b.inst(b.types_consts, OpTypePointer, t_ptr_in_uv3, SCInput, t_uv3)

    c_01 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_01, 0x3dcccccd)
    c_02 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_02, 0x3e4ccccd)
    c_04 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_04, 0x3ecccccd)
    c_f1 = b.id(); b.inst(b.types_consts, OpConstant, t_f32, c_f1, 0x3f800000)
    c_col = b.id(); b.inst(b.types_consts, OpConstantComposite, t_v4, c_col, c_01, c_02, c_04, c_f1)

    v_img = b.id(); b.inst(b.globals, OpVariable, t_ptr_img, v_img, SCUniformConstant)
    v_gid = b.id(); b.inst(b.globals, OpVariable, t_ptr_in_uv3, v_gid, SCInput)

    b.inst(b.annotations, OpDecorate, v_img, DecDescriptorSet, 0)
    b.inst(b.annotations, OpDecorate, v_img, DecBinding, 0)
    b.inst(b.annotations, OpDecorate, v_gid, DecBuiltIn, BuiltInGlobalInvocationId)

    fn_main = b.id()
    b.inst(b.entry_points, OpEntryPoint, ExecGLCompute, fn_main, *encode_str("main"), v_gid)
    b.inst(b.exec_modes, OpExecutionMode, fn_main, ModeLocalSize, 8, 8, 1)

    b.inst(b.funcs, OpFunction, t_void, fn_main, 0, t_fn)
    lbl = b.id(); b.inst(b.funcs, OpLabel, lbl)

    img = b.id(); b.inst(b.funcs, OpLoad, t_img, img, v_img)
    gid = b.id(); b.inst(b.funcs, OpLoad, t_uv3, gid, v_gid)
    gx = b.id(); b.inst(b.funcs, OpCompositeExtract, t_u32, gx, gid, 0)
    gy = b.id(); b.inst(b.funcs, OpCompositeExtract, t_u32, gy, gid, 1)
    coord = b.id(); b.inst(b.funcs, OpCompositeConstruct, t_uv2, coord, gx, gy)
    b.inst(b.funcs, OpImageWrite, img, coord, c_col)

    b.inst(b.funcs, OpReturn)
    b.inst(b.funcs, OpFunctionEnd)
    return b.build()

def fmt_arr(name, words):
    lines = [f"static const u32 {name}[] = {{"]
    for i in range(0, len(words), 8):
        chunk = ", ".join(f"0x{w:08x}u" for w in words[i:i+8])
        lines.append(f"    {chunk},")
    lines.append("};")
    return "\n".join(lines)

from spv_y2_shaders import (
    make_shadow_vert,
    make_shadow_frag,
    make_hdr_pbr_vert,
    make_hdr_pbr_frag,
)
from spv_particles import make_particle_sim_comp

def compile_glsl_spv(shader_path):
    with tempfile.NamedTemporaryFile(suffix=".spv", delete=False) as tf:
        spv_path = tf.name
    try:
        subprocess.run(
            ["glslangValidator", "-V", "--target-env", "vulkan1.0", "-o", spv_path, shader_path],
            check=True,
        )
        subprocess.run(
            ["spirv-val", "--target-env", "vulkan1.0", spv_path],
            check=True,
        )
        with open(spv_path, "rb") as f:
            data = f.read()
        count = len(data) // 4
        return list(struct.unpack("<" + "I" * count, data))
    finally:
        if os.path.exists(spv_path):
            os.unlink(spv_path)

def main():
    fs_v = make_fullscreen_vert()
    fs_f = make_fullscreen_frag()
    r_v = make_raster_vert()
    r_f = make_raster_frag()
    c_c = make_compute_clear()
    sh_v = make_shadow_vert(SpvBuilder)
    sh_f = make_shadow_frag(SpvBuilder)
    pbr_v = make_hdr_pbr_vert(SpvBuilder)
    pbr_f = make_hdr_pbr_frag(SpvBuilder)
    tm_f = compile_glsl_spv("tools/shaders/tonemap_sky.frag")
    ps_c = make_particle_sim_comp(SpvBuilder)
    pt_c = compile_glsl_spv("tools/shaders/bvh_pathtrace.comp")
    te_c = compile_glsl_spv("tools/shaders/terrain_erode.comp")

    with open("tools/shaders/bvh_pathtrace.comp", "r") as f:
        pt_src = f.read()
    if pt_src.startswith("#version 450"):
        pt_gl_src = "#version 430 core\n#define RMJ_OPENGL 1" + pt_src[len("#version 450"):]
    else:
        pt_gl_src = pt_src

    with open("tools/shaders/terrain_erode.comp", "r") as f:
        te_src = f.read()
    if te_src.startswith("#version 450"):
        te_gl_src = "#version 430 core\n#define RMJ_OPENGL 1" + te_src[len("#version 450"):]
    else:
        te_gl_src = te_src

    def fmt_c_str(name, text):
        escaped_lines = []
        for ln in text.splitlines():
            escaped = ln.replace("\\", "\\\\").replace('"', '\\"')
            escaped_lines.append(f'    "{escaped}\\n"')
        return f"static const char {name}[] =\n" + "\n".join(escaped_lines) + ";"

    c_src = f"""/* Auto-generated by tools/gen_spirv.py — zero-dependency embedded SPIR-V 1.0 */
#include "ramanuj/render/spirv_embed.h"
#include "ramanuj/core/alloc.h"
#include <stdio.h>

{fmt_arr("g_spv_fullscreen_vert", fs_v)}

{fmt_arr("g_spv_fullscreen_frag", fs_f)}

{fmt_arr("g_spv_raster_vert", r_v)}

{fmt_arr("g_spv_raster_frag", r_f)}

{fmt_arr("g_spv_compute_clear_comp", c_c)}

{fmt_arr("g_spv_shadow_vert", sh_v)}

{fmt_arr("g_spv_shadow_frag", sh_f)}

{fmt_arr("g_spv_hdr_pbr_vert", pbr_v)}

{fmt_arr("g_spv_hdr_pbr_frag", pbr_f)}

{fmt_arr("g_spv_tonemap_frag", tm_f)}

{fmt_arr("g_spv_particle_sim_comp", ps_c)}

{fmt_arr("g_spv_pathtrace_comp", pt_c)}

{fmt_c_str("g_glsl430_pathtrace_comp", pt_gl_src)}

{fmt_arr("g_spv_terrain_erode_comp", te_c)}

{fmt_c_str("g_glsl430_terrain_erode_comp", te_gl_src)}

rmj_spv_blob rmj_spv_get_fullscreen_vert(void) {{
    return (rmj_spv_blob){{g_spv_fullscreen_vert, RMJ_ARRAY_COUNT(g_spv_fullscreen_vert), sizeof(g_spv_fullscreen_vert)}};
}}

rmj_spv_blob rmj_spv_get_fullscreen_frag(void) {{
    return (rmj_spv_blob){{g_spv_fullscreen_frag, RMJ_ARRAY_COUNT(g_spv_fullscreen_frag), sizeof(g_spv_fullscreen_frag)}};
}}

rmj_spv_blob rmj_spv_get_raster_vert(void) {{
    return (rmj_spv_blob){{g_spv_raster_vert, RMJ_ARRAY_COUNT(g_spv_raster_vert), sizeof(g_spv_raster_vert)}};
}}

rmj_spv_blob rmj_spv_get_raster_frag(void) {{
    return (rmj_spv_blob){{g_spv_raster_frag, RMJ_ARRAY_COUNT(g_spv_raster_frag), sizeof(g_spv_raster_frag)}};
}}

rmj_spv_blob rmj_spv_get_compute_clear_comp(void) {{
    return (rmj_spv_blob){{g_spv_compute_clear_comp, RMJ_ARRAY_COUNT(g_spv_compute_clear_comp), sizeof(g_spv_compute_clear_comp)}};
}}

rmj_spv_blob rmj_spv_get_shadow_vert(void) {{
    return (rmj_spv_blob){{g_spv_shadow_vert, RMJ_ARRAY_COUNT(g_spv_shadow_vert), sizeof(g_spv_shadow_vert)}};
}}

rmj_spv_blob rmj_spv_get_shadow_frag(void) {{
    return (rmj_spv_blob){{g_spv_shadow_frag, RMJ_ARRAY_COUNT(g_spv_shadow_frag), sizeof(g_spv_shadow_frag)}};
}}

rmj_spv_blob rmj_spv_get_hdr_pbr_vert(void) {{
    return (rmj_spv_blob){{g_spv_hdr_pbr_vert, RMJ_ARRAY_COUNT(g_spv_hdr_pbr_vert), sizeof(g_spv_hdr_pbr_vert)}};
}}

rmj_spv_blob rmj_spv_get_hdr_pbr_frag(void) {{
    return (rmj_spv_blob){{g_spv_hdr_pbr_frag, RMJ_ARRAY_COUNT(g_spv_hdr_pbr_frag), sizeof(g_spv_hdr_pbr_frag)}};
}}

rmj_spv_blob rmj_spv_get_tonemap_frag(void) {{
    return (rmj_spv_blob){{g_spv_tonemap_frag, RMJ_ARRAY_COUNT(g_spv_tonemap_frag), sizeof(g_spv_tonemap_frag)}};
}}

rmj_spv_blob rmj_spv_get_particle_sim_comp(void) {{
    return (rmj_spv_blob){{g_spv_particle_sim_comp, RMJ_ARRAY_COUNT(g_spv_particle_sim_comp), sizeof(g_spv_particle_sim_comp)}};
}}

rmj_spv_blob rmj_spv_get_pathtrace_comp(void) {{
    return (rmj_spv_blob){{g_spv_pathtrace_comp, RMJ_ARRAY_COUNT(g_spv_pathtrace_comp), sizeof(g_spv_pathtrace_comp)}};
}}

const char* rmj_spv_get_pathtrace_glsl430(void) {{
    return g_glsl430_pathtrace_comp;
}}

rmj_spv_blob rmj_spv_get_terrain_erode_comp(void) {{
    return (rmj_spv_blob){{g_spv_terrain_erode_comp, RMJ_ARRAY_COUNT(g_spv_terrain_erode_comp), sizeof(g_spv_terrain_erode_comp)}};
}}

const char* rmj_spv_get_terrain_erode_glsl430(void) {{
    return g_glsl430_terrain_erode_comp;
}}

bool rmj_spv_load_file(const char* path, u32** out_words, size_t* out_byte_size) {{
    if (!path || !out_words || !out_byte_size) return false;
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || (sz % 4) != 0) {{
        fclose(f);
        return false;
    }}
    u32* buf = (u32*)rmj_alloc(RMJ_MEM_RENDER, (size_t)sz);
    if (!buf) {{
        fclose(f);
        return false;
    }}
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {{
        rmj_free(RMJ_MEM_RENDER, buf);
        fclose(f);
        return false;
    }}
    fclose(f);
    *out_words = buf;
    *out_byte_size = (size_t)sz;
    return true;
}}
"""
    with open("src/render/spirv_embed.c", "w") as f:
        f.write(c_src)
    print("Generated src/render/spirv_embed.c successfully.")

if __name__ == "__main__":
    main()
