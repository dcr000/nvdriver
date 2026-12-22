#!/usr/bin/env python3
"""DRAFT: short CUDA load on P100 (stock or nvidia_rs), no torch/nvcc.

Usage: python3 stock_load.py --devices 0,1 --seconds 5 [--blocks 56] [--threads 256]
Uses the driver API (libcuda.so.1) and PTX sm_60: all threads run a dependent FMA chain
for the given time (by %globaltimer), then write the result. Prints JSON with timing/errors.
Not run on the server (py_compile only).
"""
import argparse
import ctypes
import json
import math
import sys
import time

PTX = r"""
.version 6.0
.target sm_60
.address_size 64

.visible .entry fma_burn(
    .param .u64 param_out,
    .param .u64 param_ns
)
{
    .reg .u64 %rd<10>;
    .reg .u32 %r<4>;
    .reg .f32 %f<4>;
    .reg .pred %p<2>;
    ld.param.u64 %rd1, [param_out];
    ld.param.u64 %rd2, [param_ns];
    mov.u64 %rd3, %globaltimer;
    mov.u32 %r1, %tid.x;
    cvt.rn.f32.u32 %f1, %r1;
    mov.f32 %f2, 0f3F800001;
    mov.f32 %f3, 0f3F7FFFFF;
LOOP:
    fma.rn.f32 %f2, %f2, %f3, %f1;
    fma.rn.f32 %f3, %f3, %f2, %f1;
    fma.rn.f32 %f2, %f2, %f3, %f1;
    fma.rn.f32 %f3, %f3, %f2, %f1;
    mov.u64 %rd4, %globaltimer;
    sub.u64 %rd5, %rd4, %rd3;
    setp.lt.u64 %p1, %rd5, %rd2;
    @%p1 bra LOOP;
    cvt.rzi.u32.f32 %r2, %f2;
    mul.wide.u32 %rd6, %r1, 4;
    add.u64 %rd6, %rd1, %rd6;
    st.global.u32 [%rd6], %r2;
    ret;
}
"""


def seconds(text):
    """--seconds: the kernel gets nanoseconds as an unsigned 64-bit number."""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a number: {text!r}") from None
    if not math.isfinite(value) or not 0 <= value * 1e9 < 2 ** 64:
        raise argparse.ArgumentTypeError(f"must be finite, not negative and below 2^64 ns: {text}")
    return value


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--devices", default="0,1")
    ap.add_argument("--seconds", type=seconds, default=5.0)
    ap.add_argument("--blocks", type=int, default=56)
    ap.add_argument("--threads", type=int, default=256)
    args = ap.parse_args(argv)

    cu = ctypes.c_int
    u32 = ctypes.c_uint
    sz = ctypes.c_size_t
    u64t = ctypes.c_ulonglong
    vp = ctypes.c_void_p
    try:
        lib = ctypes.CDLL("libcuda.so.1")
    except OSError as exc:
        print(json.dumps({"error": f"libcuda: {exc}"}))
        return 2

    def bind(name, restype, argtypes):
        fn = getattr(lib, name)
        fn.restype = restype
        fn.argtypes = argtypes
        return fn

    cuInit = bind("cuInit", cu, [u32])
    cuDeviceGet = bind("cuDeviceGet", cu, [ctypes.POINTER(cu), cu])
    cuDeviceGetName = bind("cuDeviceGetName", cu, [ctypes.c_char_p, cu, cu])
    cuDevicePrimaryCtxRetain = bind("cuDevicePrimaryCtxRetain", cu, [ctypes.POINTER(vp), cu])
    cuCtxSetCurrent = bind("cuCtxSetCurrent", cu, [vp])
    cuModuleLoadData = bind("cuModuleLoadData", cu, [ctypes.POINTER(vp), vp])
    cuModuleGetFunction = bind("cuModuleGetFunction", cu, [ctypes.POINTER(vp), vp, ctypes.c_char_p])
    cuMemAlloc_v2 = bind("cuMemAlloc_v2", cu, [ctypes.POINTER(u64t), sz])
    cuLaunchKernel = bind("cuLaunchKernel", cu, [vp, u32, u32, u32, u32, u32, u32, u32, vp,
                                                 ctypes.POINTER(vp), ctypes.POINTER(vp)])
    cuCtxSynchronize = bind("cuCtxSynchronize", cu, [])
    cuMemFree_v2 = bind("cuMemFree_v2", cu, [u64t])

    rc = cuInit(0)
    if rc != 0:
        print(json.dumps({"error": f"cuInit rc=0x{rc & 0xffffffff:x}"}))
        return 2
    results = []
    img = ctypes.create_string_buffer(PTX.encode() + b"\x00")
    duration_ns = int(args.seconds * 1e9)
    for text in args.devices.split(","):
        if not text.strip():
            continue
        ordinal = int(text)
        dev = cu(0)
        rc = cuDeviceGet(ctypes.byref(dev), ordinal)
        if rc != 0:
            results.append({"ordinal": ordinal, "error": f"cuDeviceGet rc={rc}"})
            continue
        name = ctypes.create_string_buffer(128)
        cuDeviceGetName(name, 128, dev)
        ctx = vp()
        rc = cuDevicePrimaryCtxRetain(ctypes.byref(ctx), dev.value)
        if rc != 0:
            results.append({"ordinal": ordinal, "error": f"cuDevicePrimaryCtxRetain rc={rc}"})
            continue
        cuCtxSetCurrent(ctx.value)
        mod = vp()
        rc = cuModuleLoadData(ctypes.byref(mod), ctypes.cast(img, vp))
        if rc != 0:
            results.append({"ordinal": ordinal, "error": f"cuModuleLoadData rc=0x{rc & 0xffffffff:x}"})
            continue
        func = vp()
        rc = cuModuleGetFunction(ctypes.byref(func), mod.value, b"fma_burn")
        if rc != 0:
            results.append({"ordinal": ordinal, "error": f"cuModuleGetFunction rc={rc}"})
            continue
        out = u64t(0)
        rc = cuMemAlloc_v2(ctypes.byref(out), args.blocks * args.threads * 4)
        if rc != 0:
            results.append({"ordinal": ordinal, "error": f"cuMemAlloc rc={rc}"})
            continue
        p_out = u64t(out.value)
        p_ns = u64t(duration_ns)
        params = (vp * 2)()
        params[0] = ctypes.cast(ctypes.pointer(p_out), vp)
        params[1] = ctypes.cast(ctypes.pointer(p_ns), vp)
        t0 = time.monotonic()
        rc = cuLaunchKernel(func, args.blocks, 1, 1, args.threads, 1, 1, 0, None, params, None)
        rc_sync = cuCtxSynchronize() if rc == 0 else rc
        dt = time.monotonic() - t0
        cuMemFree_v2(out.value)
        results.append({"ordinal": ordinal, "name": name.value.decode("utf-8", "replace"),
                        "seconds": round(dt, 3), "rc": rc_sync})
    print(json.dumps({"devices": results}))
    return 0 if all("error" not in r and r.get("rc") == 0 for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
