"""Replay equal inputs against the two public interfaces; reference hashes stay independent."""
import ctypes
import math
import sys

Float = ctypes.c_float
Unsigned = ctypes.c_uint32


def load(path):
    lib = ctypes.CDLL(path)
    lib.probe_init.argtypes = [Float, Float]
    lib.probe_init.restype = None
    lib.probe_rebase.argtypes = []
    lib.probe_rebase.restype = ctypes.c_int
    lib.probe_sample.argtypes = [
        Unsigned, Float, Float, ctypes.POINTER(Float), ctypes.POINTER(Unsigned)
    ]
    lib.probe_sample.restype = None
    return lib


def distance_deg(left, right):
    left_norm = math.hypot(*left)
    right_norm = math.hypot(*right)
    u = [value / left_norm for value in left]
    v = [value / right_norm for value in right]
    if sum(a * b for a, b in zip(u, v)) < 0:
        v = [-w for w in v]
    return math.degrees(4 * math.asin(min(1., math.dist(u, v) / 2)))


def compare(ref, fast, dt, tau, rebase_at=()):
    for lib in (ref, fast):
        lib.probe_init(dt, tau)
    out = [(Float * 7)(), (Float * 7)()]
    flags = [(Unsigned * 3)(), (Unsigned * 3)()]
    max_angle = max_bias = 0.
    for step in range(18000):
        if step in rebase_at and not (ref.probe_rebase() and fast.probe_rebase()):
            raise ValueError(f"bias rebase failed at {step}")
        sample = step % 9000 + 1
        weight = 1. if step < 9000 else (0., .5, 1.)[step // 200 % 3]
        for lib, values, status in zip((ref, fast), out, flags):
            lib.probe_sample(sample, dt, weight, values, status)
        if flags[0][:] != flags[1][:] or flags[0][2] > 1:
            raise ValueError(f"state mismatch at {step}, {flags[0][:]}, {flags[1][:]}")
        if not all(math.isfinite(x) for row in out for x in row):
            raise ValueError(f"nonfinite output at {step}")
        max_angle = max(max_angle, distance_deg(out[0][:4], out[1][:4]))
        for a, b in zip(out[0][4:], out[1][4:]):
            max_bias = max(max_bias, math.degrees(abs(a - b)))
    print(f"dt={dt:g} tau={tau:g} rebases={len(rebase_at)} max attitude {max_angle:.6g} deg, bias {max_bias:.6g} deg/s")
    if max_angle > .02 or max_bias > .001:
        raise ValueError("exceeded differential replay tolerance")


if __name__ == "__main__":
    reference, candidate = map(load, sys.argv[1:])
    for period, tau_s in ((.001, 3.), (.0005, 3.), (.004, 3.), (.001, .0001),
                          (.001, .00051), (.001, .05), (.001, 15.), (.001, 1000.)):
        compare(reference, candidate, period, tau_s)
    # Separate averaging windows, then an active filter beside a fresh one.
    compare(reference, candidate, .001, 3., rebase_at=(127, 3400, 7800))
