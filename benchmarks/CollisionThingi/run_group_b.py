#!/usr/bin/env python3
"""Group B real-data benchmark & independent exact/bounded judge (#3423):
  Collision: MeshSweepCollision (conservative default & ExactCertification=true),
  ContinuousCollision (MinSeparation=0 and 1e-3), and ExactContinuousCollision
  on 10 pilot + 100 unseen random Thingi10K pairs (4 motions each) + 20-pair stress group (5 regimes).

Zero geometry3Sharp code is used in the judge.
Independent judge components:
  - judge_ccd.cpp (standalone C++17, zero external deps): 16-sub-step conservative AABB BVH +
    provably sound 6/8-corner convex-hull separation prefilter + static t=0 triangle-pair filter.
  - Exact algebraic narrow phase (Python int/Fraction + SymPy BSD-3-Clause Poly.factor_list/intervals):
    exact integer coplanarity polynomial, exact Bernstein hull, exact Vincent-Collins-Akritas
    real-root isolation, exact polynomial-remainder/interval sign certification, coplanar P===0 solver.
  - Exact primal-dual G3 distance certifier (SciPy BSD-3-Clause HiGHS LP + exact Fraction primal/dual
    bounds + exact Fraction vertex fallback).
  - Independent outward-rounded interval branch-and-bound (math.nextafter) + exact Fraction LP
    witnesses for MinSeparation > 0 (never uses sampling to prove a miss).

No mesh files, geometry or local paths are written to JSONL logs, summaries, or commits.
"""
import argparse
import contextlib
import csv
import hashlib
import heapq
import json
import math
import os
import re
import signal
import statistics as st
import struct
import subprocess
import sys
import tempfile
import time
from collections import Counter
from fractions import Fraction

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    np = None
    HAS_NUMPY = False

try:
    from scipy.optimize import linprog
    HAS_SCIPY = True
except ImportError:
    linprog = None
    HAS_SCIPY = False

try:
    import sympy as sp
    _SYM_T = sp.Symbol("t")
    HAS_SYMPY = True
except ImportError:
    sp = None
    _SYM_T = None
    HAS_SYMPY = False

HAS_JUDGE_DEPS = HAS_NUMPY and HAS_SCIPY and HAS_SYMPY

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "BooleanComparison", "data"))
import thingi_pairs as tp

TOOL = os.environ.get(
    "G3_COLLISION_TOOL",
    os.path.join(HERE, "bin", "Release", "net10.0", "CollisionThingi.dll"),
)
JUDGE_BIN = os.environ.get(
    "G3_COLLISION_JUDGE",
    os.path.join(HERE, "bin", "Release", "judge_ccd"),
)

SEED_GROUP_B = 2026122301
MIN_TRIS = 1
MAX_TRIS = 20000
PILOT_PAIRS = 10
MAIN_PAIRS = 100
STRESS_PAIRS = 20
TOTAL_PAIRS = PILOT_PAIRS + MAIN_PAIRS + STRESS_PAIRS

MAIN_MOTIONS = ("clear_hit", "near_miss", "grazing", "start_touch_or_overlap")
STRESS_REGIMES = ("grazing_cubic", "thin_parts", "fast_motion", "start_in_contact", "far_utm")

SWEEP_TIMEOUT_S = 60.0
PAIR_TIMEOUT_S = 300.0
JUDGE_TIMEOUT_S = 120.0
QUERY_BATCH_TIMEOUT_S = 60.0

UTM_SHIFT = (500000.0, 5600000.0, 350.0)

# Thingi10K IDs cited in tests/ or PlaneCutThingi.KNOWN (excluded from unseen random draw)
DEV_EXCLUDED_IDS = frozenset({
    "36088", "36371", "38498", "40118", "42322", "42327", "59196", "59375",
    "79241", "84623", "97588", "99911", "100606", "105335", "116068", "119829",
    "119830", "135363", "140511", "196125", "239188", "357788", "472122",
    "814760", "1211691", "1514498",
})


class _CaseTimeout(Exception):
    pass


@contextlib.contextmanager
def _time_limit(seconds):
    """Enforce wall-clock time limit on a Python judge step (POSIX SIGALRM + monotonic fallback)."""
    if seconds is None:
        yield
        return
    if seconds <= 0.0:
        raise _CaseTimeout("time budget already exhausted")
    t0 = time.monotonic()
    use_alarm = hasattr(signal, "setitimer") and hasattr(signal, "SIGALRM")
    if use_alarm:
        def _handler(_signum, _frame):
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")

        prev_handler = signal.signal(signal.SIGALRM, _handler)
        prev_timer = signal.setitimer(signal.ITIMER_REAL, float(seconds))
        try:
            yield
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0.0)
            signal.signal(signal.SIGALRM, prev_handler)
            if prev_timer[0] > 0.0:
                rem = max(1e-6, prev_timer[0] - (time.monotonic() - t0))
                signal.setitimer(signal.ITIMER_REAL, rem, prev_timer[1])
    else:
        yield
        if (time.monotonic() - t0) > seconds:
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")


def sanitize_text(s):
    if not s:
        return ""
    s = re.sub(r"(?<![A-Za-z0-9_])/(?:[^\s\"':;/]+/)+[^\s\"':;/]+", "<path>", str(s))
    s = re.sub(r"[A-Za-z]:\\[^\s\"':;]+", "<path>", s)
    return s[:240]


def file_sha256(path):
    if not path or not os.path.exists(path):
        return ""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def is_git_dirty(pathspecs=None):
    try:
        cmd = ["git", "status", "--porcelain"]
        if pathspecs:
            cmd.extend(["--", *pathspecs])
        out = subprocess.check_output(cmd, cwd=REPO, text=True).strip()
        return bool(out)
    except Exception:
        return True


def git_sha(mark_dirty=True):
    try:
        sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
        if mark_dirty and is_git_dirty():
            return sha + "-dirty"
        return sha
    except Exception:
        return "unknown"


def library_commit():
    """Latest commit touching code outside benchmarks/ and docs/, with -dirty if any such file is modified."""
    try:
        sha = subprocess.check_output(
            ["git", "log", "-n", "1", "--format=%H", "--", ":^benchmarks/", ":^docs/"],
            cwd=REPO,
            text=True,
        ).strip()
        if not sha:
            sha = git_sha(mark_dirty=False)
        if is_git_dirty([":^benchmarks/", ":^docs/"]):
            return sha + "-dirty"
        return sha
    except Exception:
        return "unknown"


def collect_provenance():
    lib_dll = os.path.join(os.path.dirname(TOOL), "geometry3Sharp.dll")
    return {
        "commit": git_sha(mark_dirty=True),
        "library_commit": library_commit(),
        "harness_sha256": file_sha256(os.path.abspath(__file__)),
        "driver_sha256": file_sha256(os.path.join(HERE, "Program.cs")),
        "judge_cpp_sha256": file_sha256(os.path.join(HERE, "judge_ccd.cpp")),
        "library_dll_sha256": file_sha256(lib_dll),
    }


def wilson(k, n):
    if n <= 0:
        return (0.0, 0.0)
    z = 1.959963984540054
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    lo = 0.0 if k == 0 else max(0.0, center - half)
    hi = 1.0 if k == n else min(1.0, center + half)
    return (lo, hi)


def parse_json_double(v):
    if isinstance(v, (int, float)):
        return float(v)
    if v == "Inf":
        return math.inf
    if v == "-Inf":
        return -math.inf
    if v == "NaN":
        return math.nan
    return float(v)


def seeded_shuffle(items, seed):
    arr = list(items)
    rng = tp.SplitMix64(seed)
    for i in range(len(arr) - 1, 0, -1):
        j = rng.below(i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


# =============================================================================
# 1. Exact Algebraic Arithmetic & Polynomial Engine (Zero geometry3Sharp code)
# =============================================================================

def _trim_poly(c):
    """Trim trailing zeros of coefficient tuple (c0, c1, ..., cd) representing sum c_k t^k."""
    i = len(c) - 1
    while i >= 0 and c[i] == 0:
        i -= 1
    return tuple(c[: i + 1])


def _prim_poly(c):
    """Make integer polynomial primitive with positive leading coefficient."""
    c = _trim_poly(c)
    if not c:
        return ()
    g = 0
    for x in c:
        g = math.gcd(g, abs(x))
    if g > 1:
        c = tuple(x // g for x in c)
    if c[-1] < 0:
        c = tuple(-x for x in c)
    return c


def _poly_eval_frac(c, t_frac):
    """Exact Horner evaluation of polynomial c (c0..cd) at Fraction t_frac."""
    if not c:
        return Fraction(0)
    acc = Fraction(c[-1])
    for k in range(len(c) - 2, -1, -1):
        acc = acc * t_frac + c[k]
    return acc


def _poly_sign_frac(c, t_frac):
    v = _poly_eval_frac(c, t_frac)
    return 1 if v > 0 else (-1 if v < 0 else 0)


def _poly_rem_frac(a, b):
    """Exact polynomial remainder a(t) mod b(t) over QQ, ascending power order."""
    a = [Fraction(x) for x in _trim_poly(a)]
    b = [Fraction(x) for x in _trim_poly(b)]
    if not b:
        raise ZeroDivisionError("polynomial division by zero")
    db = len(b) - 1
    lb = b[-1]
    while len(a) - 1 >= db and a:
        if a[-1] != 0:
            factor = a[-1] / lb
            shift = len(a) - 1 - db
            for i in range(db + 1):
                a[shift + i] -= factor * b[i]
        a.pop()
    while a and a[-1] == 0:
        a.pop()
    return tuple(a)


def _poly_interval_sign(c, lo, hi):
    """Exact Fraction interval enclosure of c(t) for t in [lo, hi] (0 <= lo <= hi).
    Returns +1 if strictly > 0, -1 if strictly < 0, else 0 (undetermined)."""
    if not c:
        return 0
    iv_lo = Fraction(c[0])
    iv_hi = Fraction(c[0])
    p_lo = Fraction(1)
    p_hi = Fraction(1)
    for k in range(1, len(c)):
        p_lo *= lo
        p_hi *= hi
        ck = c[k]
        if ck > 0:
            iv_lo += ck * p_lo
            iv_hi += ck * p_hi
        elif ck < 0:
            iv_lo += ck * p_hi
            iv_hi += ck * p_lo
    if iv_lo > 0:
        return 1
    if iv_hi < 0:
        return -1
    return 0


class ExactTime:
    """Exact contact time in [0, 1]: either a Fraction or a unique real root of a primitive
    irreducible integer polynomial S(t) (deg 2 or 3, LC > 0) isolated in (lo, hi) with S(lo)*S(hi) < 0."""

    __slots__ = ("is_rational", "frac", "poly", "lo", "hi", "lo_sign")

    def __init__(self, frac=None, poly=None, lo=None, hi=None, lo_sign=0):
        if frac is not None:
            self.is_rational = True
            self.frac = frac if isinstance(frac, Fraction) else Fraction(frac)
            self.poly = ()
            self.lo = self.frac
            self.hi = self.frac
            self.lo_sign = 0
        else:
            self.is_rational = False
            self.frac = None
            self.poly = _prim_poly(poly)
            self.lo = lo if isinstance(lo, Fraction) else Fraction(lo)
            self.hi = hi if isinstance(hi, Fraction) else Fraction(hi)
            s_lo = lo_sign if lo_sign != 0 else _poly_sign_frac(self.poly, self.lo)
            s_hi = _poly_sign_frac(self.poly, self.hi)
            if s_lo == 0 or s_hi == 0 or s_lo * s_hi >= 0:
                raise ValueError(f"Invalid algebraic root isolating interval [{self.lo}, {self.hi}] for {self.poly}")
            self.lo_sign = s_lo

    def refine_step(self):
        if self.is_rational:
            return
        mid = (self.lo + self.hi) / 2
        sm = _poly_sign_frac(self.poly, mid)
        if sm == 0:
            # Should not happen for irreducible deg >= 2, but handle safely
            self.is_rational = True
            self.frac = mid
            self.lo = mid
            self.hi = mid
            self.lo_sign = 0
            return
        if sm == self.lo_sign:
            self.lo = mid
        else:
            self.hi = mid

    def refine_to(self, max_width):
        if self.is_rational:
            return
        while (self.hi - self.lo) > max_width:
            self.refine_step()

    def approx_float(self):
        if self.is_rational:
            return float(self.frac)
        self.refine_to(Fraction(1, 1 << 60))
        return float((self.lo + self.hi) / 2)

    def compare_to_fraction(self, q):
        """Return -1 if self < q, 0 if self == q, +1 if self > q."""
        if self.is_rational:
            return -1 if self.frac < q else (1 if self.frac > q else 0)
        if q <= self.lo:
            return 1
        if q >= self.hi:
            return -1
        sq = _poly_sign_frac(self.poly, q)
        if sq == 0:
            return 0
        return 1 if sq == self.lo_sign else -1

    def compare_to_double(self, x):
        if math.isnan(x):
            raise ValueError("Cannot compare ExactTime to NaN")
        if math.isinf(x):
            return -1 if x > 0 else 1
        return self.compare_to_fraction(Fraction.from_float(x))

    def compare_to(self, other):
        if self.is_rational and other.is_rational:
            return -1 if self.frac < other.frac else (1 if self.frac > other.frac else 0)
        if self.is_rational:
            return -other.compare_to_fraction(self.frac)
        if other.is_rational:
            return self.compare_to_fraction(other.frac)
        # Both algebraic
        if self.hi <= other.lo:
            return -1
        if other.hi <= self.lo:
            return 1
        if self.poly == other.poly:
            ov_lo = max(self.lo, other.lo)
            ov_hi = min(self.hi, other.hi)
            if ov_lo < ov_hi:
                s1 = _poly_sign_frac(self.poly, ov_lo)
                s2 = _poly_sign_frac(self.poly, ov_hi)
                if s1 * s2 < 0:
                    return 0
        # Distinct roots: bisect until intervals separate
        for _ in range(512):
            self.refine_step()
            other.refine_step()
            if self.is_rational or other.is_rational:
                return self.compare_to(other)
            if self.hi <= other.lo:
                return -1
            if other.hi <= self.lo:
                return 1
        raise RuntimeError("Failed to separate distinct algebraic roots")

    def sign_of_poly(self, q_coeffs):
        """Exact sign (-1, 0, +1) of integer polynomial q_coeffs at this ExactTime."""
        q_coeffs = _trim_poly(q_coeffs)
        if not q_coeffs:
            return 0
        if self.is_rational:
            return _poly_sign_frac(q_coeffs, self.frac)
        rem = _poly_rem_frac(q_coeffs, self.poly)
        if not rem:
            return 0
        # Since self.poly is irreducible and does not divide q_coeffs, q(t*) != 0.
        # Refine isolating interval until interval arithmetic certifies the sign.
        while True:
            s = _poly_interval_sign(q_coeffs, self.lo, self.hi)
            if s != 0:
                return s
            self.refine_step()
            if self.is_rational:
                return _poly_sign_frac(q_coeffs, self.frac)

    def __repr__(self):
        if self.is_rational:
            return f"ExactTime({self.frac})"
        return f"ExactTime(poly={self.poly}, [{float(self.lo):.12g}, {float(self.hi):.12g}])"


EXACT_ZERO = ExactTime(Fraction(0))
EXACT_ONE = ExactTime(Fraction(1))


def _lin_mul(a, b):
    """Multiply two linear polynomials (a0, a1) * (b0, b1) -> quadratic (c0, c1, c2)."""
    return (a[0] * b[0], a[0] * b[1] + a[1] * b[0], a[1] * b[1])


def _quad_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _quad_mul_lin(q, l):
    """Multiply quadratic (q0, q1, q2) by linear (l0, l1) -> cubic (c0, c1, c2, c3)."""
    return (
        q[0] * l[0],
        q[0] * l[1] + q[1] * l[0],
        q[1] * l[1] + q[2] * l[0],
        q[2] * l[1],
    )


def _poly_add(a, b):
    n = max(len(a), len(b))
    out = []
    for i in range(n):
        va = a[i] if i < len(a) else 0
        vb = b[i] if i < len(b) else 0
        out.append(va + vb)
    return tuple(out)


def _poly_sub(a, b):
    n = max(len(a), len(b))
    out = []
    for i in range(n):
        va = a[i] if i < len(a) else 0
        vb = b[i] if i < len(b) else 0
        out.append(va - vb)
    return tuple(out)


def _cross_lin(u, v):
    """Cross product of two linear 3-vectors u(t), v(t); returns 3 quadratic tuples."""
    return (
        _quad_sub(_lin_mul(u[1], v[2]), _lin_mul(u[2], v[1])),
        _quad_sub(_lin_mul(u[2], v[0]), _lin_mul(u[0], v[2])),
        _quad_sub(_lin_mul(u[0], v[1]), _lin_mul(u[1], v[0])),
    )


def _bernstein_cubic_excludes_zero(c):
    """Exact integer Bernstein hull test for cubic P(t) = c0 + c1*t + c2*t^2 + c3*t^3 on [0, 1].
    Returns True ONLY if strictly positive or strictly negative on all of [0, 1]."""
    c0, c1, c2, c3 = c
    b0 = 3 * c0
    b1 = 3 * c0 + c1
    b2 = 3 * c0 + 2 * c1 + c2
    b3 = 3 * (c0 + c1 + c2 + c3)
    return (b0 > 0 and b1 > 0 and b2 > 0 and b3 > 0) or (b0 < 0 and b1 < 0 and b2 < 0 and b3 < 0)


def _real_roots_in_unit(coeffs, include_zero=False):
    """Return all distinct exact real roots of integer polynomial coeffs=(c0..cd) in (0, 1] (or [0, 1]),
    sorted in strictly increasing order as ExactTime objects."""
    c = _prim_poly(coeffs)
    if not c:
        return []
    deg = len(c) - 1
    if deg == 0:
        return []

    roots = []
    # Factor out powers of t (root at 0).
    tz = 0
    while tz < len(c) and c[tz] == 0:
        tz += 1
    if tz > 0:
        if include_zero:
            roots.append(EXACT_ZERO)
        c = _prim_poly(c[tz:])
        deg = len(c) - 1
        if deg <= 0:
            return roots

    # Check root at t = 1 by synthetic division if sum(c) == 0.
    has_one = False
    while deg >= 1 and sum(c) == 0:
        has_one = True
        # Divide c(t) by (t - 1) in ascending order: q_{d-1} = c_d, q_k = c_{k+1} + q_{k+1}
        q = [0] * deg
        q[deg - 1] = c[deg]
        for k in range(deg - 2, -1, -1):
            q[k] = c[k + 1] + q[k + 1]
        c = _prim_poly(q)
        deg = len(c) - 1

    if deg == 1:
        r = Fraction(-c[0], c[1])
        if (r > 0 or (include_zero and r == 0)) and r <= 1:
            roots.append(ExactTime(r))
    elif deg == 2:
        c0, c1, c2 = c  # c2 > 0
        disc = c1 * c1 - 4 * c2 * c0
        if disc == 0:
            r = Fraction(-c1, 2 * c2)
            if 0 < r <= 1:
                roots.append(ExactTime(r))
        elif disc > 0:
            isq = math.isqrt(disc)
            if isq * isq == disc:
                for sign in (-1, 1):
                    r = Fraction(-c1 + sign * isq, 2 * c2)
                    if 0 < r <= 1:
                        roots.append(ExactTime(r))
            else:
                # Irreducible quadratic over QQ (c2 > 0), roots separated by vertex v = -c1 / (2*c2).
                v = Fraction(-c1, 2 * c2)
                # Left root in (-inf, v), right root in (v, +inf).
                # Since c is irreducible deg 2, c(0) != 0, c(1) != 0, c(v) < 0.
                # Left root is in (0, 1) iff 0 < v and c(0) > 0 and (v <= 1 or c(1) < 0).
                if v > 0:
                    hi_l = min(v, Fraction(1))
                    if _poly_sign_frac(c, Fraction(0)) > 0 and _poly_sign_frac(c, hi_l) < 0:
                        roots.append(ExactTime(poly=c, lo=Fraction(0), hi=hi_l, lo_sign=1))
                # Right root is in (0, 1) iff v < 1 and c(1) > 0 and (v >= 0 or c(0) < 0).
                if v < 1:
                    lo_r = max(v, Fraction(0))
                    if _poly_sign_frac(c, lo_r) < 0 and _poly_sign_frac(c, Fraction(1)) > 0:
                        roots.append(ExactTime(poly=c, lo=lo_r, hi=Fraction(1), lo_sign=-1))
    elif deg >= 3:
        if not HAS_SYMPY:
            raise RuntimeError("SymPy is required to isolate degree >= 3 real algebraic roots")
        # SymPy takes descending coefficients [c_d, ..., c_0]
        poly_sp = sp.Poly(list(reversed(c)), _SYM_T, domain=sp.ZZ)
        _, factors = poly_sp.factor_list()
        for f, _mult in factors:
            fc_desc = [int(x) for x in f.all_coeffs()]
            fc = _prim_poly(list(reversed(fc_desc)))
            fdeg = len(fc) - 1
            if fdeg == 1:
                r = Fraction(-fc[0], fc[1])
                if 0 < r <= 1:
                    roots.append(ExactTime(r))
            elif fdeg >= 2:
                ivs = f.intervals(inf=0, sup=1)
                for (lo_sp, hi_sp), _m in ivs:
                    lo_f = Fraction(int(lo_sp.p), int(lo_sp.q))
                    hi_f = Fraction(int(hi_sp.p), int(hi_sp.q))
                    if lo_f == hi_f:
                        if 0 < lo_f <= 1:
                            roots.append(ExactTime(lo_f))
                    else:
                        if hi_f > 0 and lo_f < 1:
                            lo_c = max(lo_f, Fraction(0))
                            hi_c = min(hi_f, Fraction(1))
                            # Since f is irreducible deg >= 2, f(0) != 0 and f(1) != 0.
                            s_lo = _poly_sign_frac(fc, lo_c)
                            s_hi = _poly_sign_frac(fc, hi_c)
                            if s_lo * s_hi < 0:
                                roots.append(ExactTime(poly=fc, lo=lo_c, hi=hi_c, lo_sign=s_lo))

    if has_one:
        roots.append(EXACT_ONE)

    # Sort and deduplicate using exact ExactTime comparison
    if len(roots) <= 1:
        return roots
    from functools import cmp_to_key
    roots.sort(key=cmp_to_key(lambda a, b: a.compare_to(b)))
    dedup = [roots[0]]
    for r in roots[1:]:
        if r.compare_to(dedup[-1]) != 0:
            dedup.append(r)
    return dedup


def _scale_float_points_to_ints(s_pts, e_pts):
    """Per-axis exact power-of-2 scaling of 4 start + 4 end float64 3D points to exact Python ints.
    Returns (s_int, e_int), each a list of 4 tuples of 3 ints."""
    s_int = [[0, 0, 0] for _ in range(4)]
    e_int = [[0, 0, 0] for _ in range(4)]
    for axis in range(3):
        vals = [s_pts[i][axis] for i in range(4)] + [e_pts[i][axis] for i in range(4)]
        fracs = [Fraction.from_float(float(v)) for v in vals]
        # Every finite binary64 has denominator 2^k; max denominator is the LCM of denominators.
        max_den = 1
        for f in fracs:
            if f.denominator > max_den:
                max_den = f.denominator
        for i in range(4):
            s_int[i][axis] = int(fracs[i] * max_den)
            e_int[i][axis] = int(fracs[4 + i] * max_den)
    return [tuple(p) for p in s_int], [tuple(p) for p in e_int]


def _static_contact_rational(vf, e1, e2, r):
    """Exact check whether u*e1 + v*e2 = r has a solution (u, v) in Omega, where e1, e2, r are
    3-tuples of exact int or Fraction. Handles non-degenerate, collinear, and degenerate cases."""
    nx = e1[1] * e2[2] - e1[2] * e2[1]
    ny = e1[2] * e2[0] - e1[0] * e2[2]
    nz = e1[0] * e2[1] - e1[1] * e2[0]
    # Coplanarity check: r . (e1 x e2) == 0
    if r[0] * nx + r[1] * ny + r[2] * nz != 0:
        return False

    # Non-degenerate: pick non-zero normal component
    for k, nk in ((0, nx), (1, ny), (2, nz)):
        if nk != 0:
            i = (k + 1) % 3
            j = (k + 2) % 3
            # u * e1_i + v * e2_i = r_i, u * e1_j + v * e2_j = r_j; det = nk
            u_num = r[i] * e2[j] - r[j] * e2[i]
            v_num = e1[i] * r[j] - e1[j] * r[i]
            if nk < 0:
                nk = -nk
                u_num = -u_num
                v_num = -v_num
            if vf:
                return u_num >= 0 and v_num >= 0 and (u_num + v_num) <= nk
            else:
                return 0 <= u_num <= nk and 0 <= v_num <= nk

    # Degenerate: e1 and e2 are parallel (e1 x e2 == 0).
    # First check r lies on the span of e1, e2: e1 x r == 0 and e2 x r == 0.
    if (e1[1] * r[2] - e1[2] * r[1] != 0 or
            e1[2] * r[0] - e1[0] * r[2] != 0 or
            e1[0] * r[1] - e1[1] * r[0] != 0):
        return False
    if (e2[1] * r[2] - e2[2] * r[1] != 0 or
            e2[2] * r[0] - e2[0] * r[2] != 0 or
            e2[0] * r[1] - e2[1] * r[0] != 0):
        return False

    # Pick a non-zero coordinate of e1 or e2 to project to 1D.
    axis = -1
    for c in range(3):
        if e1[c] != 0 or e2[c] != 0:
            axis = c
            break
    if axis == -1:
        # e1 == e2 == 0 -> contact iff r == 0.
        return r[0] == 0 and r[1] == 0 and r[2] == 0

    a = e1[axis]
    b = e2[axis]
    rv = r[axis]
    if vf:
        lo = min(0, a, b)
        hi = max(0, a, b)
    else:
        lo = min(0, a) + min(0, b)
        hi = max(0, a) + max(0, b)
    return lo <= rv <= hi


def _static_contact_at_exact_time(vf, e1_lin, e2_lin, r_lin, n_quad, t_exact):
    """Exact check whether u*E1(t*) + v*E2(t*) = R(t*) has a solution in Omega at ExactTime t*."""
    if t_exact.is_rational:
        tf = t_exact.frac
        e1 = tuple(a0 + a1 * tf for a0, a1 in e1_lin)
        e2 = tuple(a0 + a1 * tf for a0, a1 in e2_lin)
        r = tuple(a0 + a1 * tf for a0, a1 in r_lin)
        return _static_contact_rational(vf, e1, e2, r)

    # Algebraic root t* of irreducible polynomial S(t) (callers guarantee coplanarity P(t*) == 0):
    # Check if any component N_k(t*) != 0.
    for k in range(3):
        s_nk = t_exact.sign_of_poly(n_quad[k])
        if s_nk != 0:
            i = (k + 1) % 3
            j = (k + 2) % 3
            u_poly = _quad_sub(_lin_mul(r_lin[i], e2_lin[j]), _lin_mul(r_lin[j], e2_lin[i]))
            v_poly = _quad_sub(_lin_mul(e1_lin[i], r_lin[j]), _lin_mul(e1_lin[j], r_lin[i]))
            s_u = t_exact.sign_of_poly(u_poly) * s_nk
            s_v = t_exact.sign_of_poly(v_poly) * s_nk
            if s_u < 0 or s_v < 0:
                return False
            if vf:
                w_poly = _poly_sub(_poly_sub(n_quad[k], u_poly), v_poly)
                return t_exact.sign_of_poly(w_poly) * s_nk >= 0
            else:
                du_poly = _poly_sub(n_quad[k], u_poly)
                dv_poly = _poly_sub(n_quad[k], v_poly)
                return (t_exact.sign_of_poly(du_poly) * s_nk >= 0 and
                        t_exact.sign_of_poly(dv_poly) * s_nk >= 0)

    # Degenerate at t*: N(t*) == 0 (all 3 components vanish at t*).
    c1 = _cross_lin(e1_lin, r_lin)
    c2 = _cross_lin(e2_lin, r_lin)
    for k in range(3):
        if t_exact.sign_of_poly(c1[k]) != 0 or t_exact.sign_of_poly(c2[k]) != 0:
            return False

    axis = -1
    for c in range(3):
        if t_exact.sign_of_poly(e1_lin[c]) != 0 or t_exact.sign_of_poly(e2_lin[c]) != 0:
            axis = c
            break
    if axis == -1:
        return all(t_exact.sign_of_poly(r_lin[c]) == 0 for c in range(3))

    # 1D interval containment at t* via exact polynomial signs:
    e1p = e1_lin[axis]
    e2p = e2_lin[axis]
    rp = r_lin[axis]
    if vf:
        # Image of Omega is conv{0, e1, e2}; r in [min(0,e1,e2), max(0,e1,e2)]
        # iff not (r < 0 and r < e1 and r < e2) and not (r > 0 and r > e1 and r > e2).
        s0 = t_exact.sign_of_poly(rp)  # sign(r - 0)
        s1 = t_exact.sign_of_poly(_poly_sub(rp, e1p))  # sign(r - e1)
        s2 = t_exact.sign_of_poly(_poly_sub(rp, e2p))  # sign(r - e2)
        if (s0 < 0 and s1 < 0 and s2 < 0) or (s0 > 0 and s1 > 0 and s2 > 0):
            return False
        return True
    else:
        # Image of [0,1]^2 is conv{0, e1, e2, e1+e2}.
        e12p = _poly_add(e1p, e2p)
        s0 = t_exact.sign_of_poly(rp)
        s1 = t_exact.sign_of_poly(_poly_sub(rp, e1p))
        s2 = t_exact.sign_of_poly(_poly_sub(rp, e2p))
        s3 = t_exact.sign_of_poly(_poly_sub(rp, e12p))
        if (s0 < 0 and s1 < 0 and s2 < 0 and s3 < 0) or (s0 > 0 and s1 > 0 and s2 > 0 and s3 > 0):
            return False
        return True


def exact_ccd_zero_sep(vf, s_pts, e_pts, upper_bound=None):
    """Independent exact algebraic solver for MinSeparation == 0 over [0, 1].
    s_pts, e_pts: 4 sequences of 3 floats each:
      vf=True:  (p, a, b, c)
      vf=False: (a, b, c, d)
    upper_bound: optional ExactTime; if provided, only needs to find contacts strictly earlier than upper_bound
                 (returns None if no contact occurs at t < upper_bound).
    Returns ExactTime of earliest contact in [0, 1], or None if proven NoCollision.
    """
    si, ei = _scale_float_points_to_ints(s_pts, e_pts)

    # Build linear vector polynomials E1(t), E2(t), R(t) with exact int coefficients (c0, c1):
    # VF: E1 = b - a, E2 = c - a, R = p - a
    # EE: E1 = b - a, E2 = c - d, R = c - a
    def make_lin(idx_pos, idx_neg):
        return tuple(
            (si[idx_pos][c] - si[idx_neg][c],
             (ei[idx_pos][c] - ei[idx_neg][c]) - (si[idx_pos][c] - si[idx_neg][c]))
            for c in range(3)
        )

    if vf:
        e1_lin = make_lin(2, 1)
        e2_lin = make_lin(3, 1)
        r_lin = make_lin(0, 1)
    else:
        e1_lin = make_lin(1, 0)
        e2_lin = make_lin(2, 3)
        r_lin = make_lin(2, 0)

    # Step 1: Always check t = 0 exactly first.
    e1_0 = (e1_lin[0][0], e1_lin[1][0], e1_lin[2][0])
    e2_0 = (e2_lin[0][0], e2_lin[1][0], e2_lin[2][0])
    r_0 = (r_lin[0][0], r_lin[1][0], r_lin[2][0])
    if _static_contact_rational(vf, e1_0, e2_0, r_0):
        return EXACT_ZERO

    # If upper_bound is already 0, nothing strictly earlier can exist.
    if upper_bound is not None and upper_bound.compare_to_fraction(Fraction(0)) == 0:
        return None

    # Step 2: Exact integer coplanarity polynomial P(t) = det(E1(t), E2(t), R(t)).
    n_quad = _cross_lin(e1_lin, e2_lin)
    t0 = _quad_mul_lin(n_quad[0], r_lin[0])
    t1 = _quad_mul_lin(n_quad[1], r_lin[1])
    t2 = _quad_mul_lin(n_quad[2], r_lin[2])
    p_cubic = (t0[0] + t1[0] + t2[0], t0[1] + t1[1] + t2[1], t0[2] + t1[2] + t2[2], t0[3] + t1[3] + t2[3])

    if any(x != 0 for x in p_cubic):
        # Fast exact Bernstein hull reject on [0, 1].
        if _bernstein_cubic_excludes_zero(p_cubic):
            return None
        roots = _real_roots_in_unit(p_cubic, include_zero=False)
        for r in roots:
            if upper_bound is not None and r.compare_to(upper_bound) >= 0:
                break
            if _static_contact_at_exact_time(vf, e1_lin, e2_lin, r_lin, n_quad, r):
                return r
        return None

    # Step 3: P(t) === 0 identically (coplanar throughout [0, 1]).
    # Since t = 0 is NOT in contact and the contact set is closed, the earliest contact t* in (0, 1]
    # MUST occur at a boundary event of Omega, a degeneracy N(t) = 0, a 1D endpoint coincidence, or t = 1.
    crit_polys = []
    # Degeneracy transitions N(t) = E1 x E2 = 0
    for k in range(3):
        if any(x != 0 for x in n_quad[k]):
            crit_polys.append(n_quad[k])

    # Boundary cross-products & vertex-difference equations
    if vf:
        # Edges of triangle: (a,b), (b,c), (c,a) against p
        edges_pairs = ((0, 1, 2, 1), (0, 2, 3, 2), (0, 3, 1, 3))
        diff_pairs = ((0, 1), (0, 2), (0, 3), (2, 1), (3, 1), (3, 2))
    else:
        # Endpoints a,b against cd; endpoints c,d against ab
        edges_pairs = ((0, 2, 3, 2), (1, 2, 3, 2), (2, 0, 1, 0), (3, 0, 1, 0))
        diff_pairs = ((0, 2), (0, 3), (1, 2), (1, 3), (1, 0), (3, 2))

    for i0, i1, j0, j1 in edges_pairs:
        u = make_lin(i0, i1)
        v = make_lin(j0, j1)
        cr = _cross_lin(u, v)
        for k in range(3):
            if any(x != 0 for x in cr[k]):
                crit_polys.append(cr[k])
    for i0, i1 in diff_pairs:
        d = make_lin(i0, i1)
        for k in range(3):
            if any(x != 0 for x in d[k]):
                crit_polys.append(d[k])

    cand_roots = [EXACT_ONE]
    for cp in crit_polys:
        cand_roots.extend(_real_roots_in_unit(cp, include_zero=False))

    from functools import cmp_to_key
    cand_roots.sort(key=cmp_to_key(lambda a, b: a.compare_to(b)))
    unique_roots = []
    for r in cand_roots:
        if not unique_roots or r.compare_to(unique_roots[-1]) != 0:
            unique_roots.append(r)

    for r in unique_roots:
        if upper_bound is not None and r.compare_to(upper_bound) >= 0:
            break
        if _static_contact_at_exact_time(vf, e1_lin, e2_lin, r_lin, n_quad, r):
            return r
    return None


# =============================================================================
# 2. Exact Static t = 0 Triangle-Triangle Piercing Check (Independent)
# =============================================================================

def _seg_tri_intersect_exact(p0, p1, a, b, c):
    """Exact Fraction check whether closed 3D segment [p0, p1] intersects closed triangle (a, b, c).
    Uses exact_ccd_zero_sep with moving point p(t) = p0 + t*(p1 - p0) against static triangle (a, b, c) —
    mathematically identical to segment-triangle intersection!"""
    return exact_ccd_zero_sep(True, (p0, a, b, c), (p1, a, b, c)) is not None


def exact_static_tri_tri_intersect(ta_pts, tb_pts):
    """Exact Fraction test whether two closed 3D triangles ta_pts=(a0,a1,a2) and tb_pts=(b0,b1,b2) intersect.
    Necessary & sufficient: some edge of A intersects B, or some edge of B intersects A."""
    a0, a1, a2 = ta_pts
    b0, b1, b2 = tb_pts
    for p0, p1 in ((a0, a1), (a1, a2), (a2, a0)):
        if _seg_tri_intersect_exact(p0, p1, b0, b1, b2):
            return True
    for p0, p1 in ((b0, b1), (b1, b2), (b2, b0)):
        if _seg_tri_intersect_exact(p0, p1, a0, a1, a2):
            return True
    return False


# =============================================================================
# 3. Exact Primal-Dual G3 Distance Certifier at Fixed Time t
# =============================================================================

def _eval_linear_at_t_frac(vf, s_pts, e_pts, t_frac):
    """Return exact Fraction 3-tuples (E1, E2, R) at fixed Fraction t_frac."""
    pts = [
        tuple(
            Fraction.from_float(float(s_pts[i][c])) * (1 - t_frac)
            + Fraction.from_float(float(e_pts[i][c])) * t_frac
            for c in range(3)
        )
        for i in range(4)
    ]
    if vf:
        e1 = tuple(pts[2][c] - pts[1][c] for c in range(3))
        e2 = tuple(pts[3][c] - pts[1][c] for c in range(3))
        r = tuple(pts[0][c] - pts[1][c] for c in range(3))
    else:
        e1 = tuple(pts[1][c] - pts[0][c] for c in range(3))
        e2 = tuple(pts[2][c] - pts[3][c] for c in range(3))
        r = tuple(pts[2][c] - pts[0][c] for c in range(3))
    return e1, e2, r


def _linf_at_uv(e1, e2, r, u, v):
    return max(abs(r[c] - u * e1[c] - v * e2[c]) for c in range(3))


def _project_uv_omega_frac(vf, u, v):
    uf = Fraction.from_float(float(u))
    vf_val = Fraction.from_float(float(v))
    if uf < 0:
        uf = Fraction(0)
    if vf_val < 0:
        vf_val = Fraction(0)
    if vf:
        s = uf + vf_val
        if s > 1:
            uf = uf / s
            vf_val = vf_val / s
    else:
        if uf > 1:
            uf = Fraction(1)
        if vf_val > 1:
            vf_val = Fraction(1)
    return uf, vf_val


def _exact_lp_vertex_enumeration(vf, e1, e2, r):
    """Exact Fraction solver for min_{(u,v) in Omega} ||r - u*e1 - v*e2||_inf
    by enumerating all basic feasible vertices of the 3-variable (u, v, d) LP.
    At most C(10, 3) = 120 (VF) or C(11, 3) = 165 (EE) 3x3 linear systems — 100% exact, zero floating point."""
    # Inequalities: a_u * u + a_v * v + a_d * d <= rhs
    ineqs = []
    for c in range(3):
        ineqs.append((-e1[c], -e2[c], Fraction(-1), -r[c]))
        ineqs.append((e1[c], e2[c], Fraction(-1), r[c]))
    ineqs.append((Fraction(-1), Fraction(0), Fraction(0), Fraction(0)))  # u >= 0
    ineqs.append((Fraction(0), Fraction(-1), Fraction(0), Fraction(0)))  # v >= 0
    ineqs.append((Fraction(0), Fraction(0), Fraction(-1), Fraction(0)))  # d >= 0
    if vf:
        ineqs.append((Fraction(1), Fraction(1), Fraction(0), Fraction(1)))  # u + v <= 1
    else:
        ineqs.append((Fraction(1), Fraction(0), Fraction(0), Fraction(1)))  # u <= 1
        ineqs.append((Fraction(0), Fraction(1), Fraction(0), Fraction(1)))  # v <= 1

    best_d = None
    best_uv = (Fraction(0), Fraction(0))
    # Always check Omega corners
    corners = [(Fraction(0), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))]
    if not vf:
        corners.append((Fraction(1), Fraction(1)))
    for uc, vc in corners:
        dc = _linf_at_uv(e1, e2, r, uc, vc)
        if best_d is None or dc < best_d:
            best_d = dc
            best_uv = (uc, vc)

    m = len(ineqs)
    for i in range(m):
        a1, b1, c1, r1 = ineqs[i]
        for j in range(i + 1, m):
            a2, b2, c2, r2 = ineqs[j]
            for k in range(j + 1, m):
                a3, b3, c3, r3 = ineqs[k]
                det = (
                    a1 * (b2 * c3 - b3 * c2)
                    - b1 * (a2 * c3 - a3 * c2)
                    + c1 * (a2 * b3 - a3 * b2)
                )
                if det == 0:
                    continue
                u = (
                    r1 * (b2 * c3 - b3 * c2)
                    - b1 * (r2 * c3 - r3 * c2)
                    + c1 * (r2 * b3 - r3 * b2)
                ) / det
                v = (
                    a1 * (r2 * c3 - r3 * c2)
                    - r1 * (a2 * c3 - a3 * c2)
                    + c1 * (a2 * r3 - a3 * r2)
                ) / det
                if u < 0 or v < 0:
                    continue
                if vf:
                    if u + v > 1:
                        continue
                else:
                    if u > 1 or v > 1:
                        continue
                d_val = _linf_at_uv(e1, e2, r, u, v)
                if best_d is None or d_val < best_d:
                    best_d = d_val
                    best_uv = (u, v)
    return best_d, best_uv


def exact_linf_distance_at_t(vf, s_pts, e_pts, t_frac, threshold=None):
    """Certified L_inf distance d*(t) = min_{(u,v) in Omega} ||F(t, u, v)||_inf at exact Fraction t_frac.
    Returns (d_lower, d_upper, best_uv), all exact Fractions with d_lower <= d*(t) <= d_upper.
    If threshold (Fraction) is provided and HiGHS primal/dual gap straddles threshold,
    falls back to exact Fraction LP vertex enumeration so d_lower == d_upper == d*(t) exactly."""
    e1, e2, r = _eval_linear_at_t_frac(vf, s_pts, e_pts, t_frac)
    if not HAS_SCIPY or not HAS_NUMPY:
        d_ex, uv_ex = _exact_lp_vertex_enumeration(vf, e1, e2, r)
        return d_ex, d_ex, uv_ex

    e1f = [float(x) for x in e1]
    e2f = [float(x) for x in e2]
    rf = [float(x) for x in r]

    # Variables: x = [u, v, d]
    # Constraints:
    #   for c=0..2: -e1[c]*u - e2[c]*v - d <= -r[c]  (r - u*e1 - v*e2 <= d)
    #   for c=0..2: +e1[c]*u + e2[c]*v - d <= +r[c]  (-(r - u*e1 - v*e2) <= d)
    A_ub = [
        [-e1f[0], -e2f[0], -1.0],
        [-e1f[1], -e2f[1], -1.0],
        [-e1f[2], -e2f[2], -1.0],
        [e1f[0], e2f[0], -1.0],
        [e1f[1], e2f[1], -1.0],
        [e1f[2], e2f[2], -1.0],
    ]
    b_ub = [-rf[0], -rf[1], -rf[2], rf[0], rf[1], rf[2]]
    if vf:
        A_ub.append([1.0, 1.0, 0.0])
        b_ub.append(1.0)
        bounds = [(0.0, 1.0), (0.0, 1.0), (0.0, None)]
    else:
        bounds = [(0.0, 1.0), (0.0, 1.0), (0.0, None)]

    res = linprog([0.0, 0.0, 1.0], A_ub=A_ub, b_ub=b_ub, bounds=bounds, method="highs")
    if res.success and res.x is not None and all(math.isfinite(float(v)) for v in res.x):
        uf, vf_val = _project_uv_omega_frac(vf, res.x[0], res.x[1])
        d_upper = _linf_at_uv(e1, e2, r, uf, vf_val)

        # Dual lower bound via L1 unit ball: for ANY w with ||w||_1 <= 1,
        # min_{(u,v) in Omega} ||F(u,v)||_inf >= min_{corner in vertices(Omega)} (w . F(corner)).
        d_lower = Fraction(0)
        marg = getattr(getattr(res, "ineqlin", None), "marginals", None)
        if marg is not None and len(marg) >= 6:
            # In scipy linprog minimization, marginals <= 0; dual multipliers y = -marg >= 0.
            y = [max(0.0, -float(marg[i])) for i in range(6)]
            w_raw = [Fraction.from_float(y[c] - y[3 + c]) for c in range(3)]
            w1 = abs(w_raw[0]) + abs(w_raw[1]) + abs(w_raw[2])
            if w1 > 0:
                w = [wc / w1 for wc in w_raw]
                corners = [(Fraction(0), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))]
                if not vf:
                    corners.append((Fraction(1), Fraction(1)))
                vals = []
                for uc, vc in corners:
                    fvec = (r[0] - uc * e1[0] - vc * e2[0],
                            r[1] - uc * e1[1] - vc * e2[1],
                            r[2] - uc * e1[2] - vc * e2[2])
                    vals.append(w[0] * fvec[0] + w[1] * fvec[1] + w[2] * fvec[2])
                d_lower = max(Fraction(0), min(vals))
                # Also check -w in case sign flipped
                vals_neg = [-val for val in vals]
                d_lower = max(d_lower, min(vals_neg))

        if threshold is None or d_upper <= threshold or d_lower > threshold:
            return d_lower, d_upper, (uf, vf_val)

    # Exact fallback if HiGHS failed or primal-dual gap straddles threshold
    d_ex, uv_ex = _exact_lp_vertex_enumeration(vf, e1, e2, r)
    return d_ex, d_ex, uv_ex


def check_g3_holds(vf, s_pts, e_pts, near_contact_time, min_sep, tol_reached, error_bound):
    """Exact certification of G3: min_{(u,v) in Omega} ||F(t_nc, u, v)||_inf <= ms + 2*err + tol.
    Returns (holds_bool, d_lower_float, d_upper_float, bound_float)."""
    if not (math.isfinite(near_contact_time) and 0.0 <= near_contact_time <= 1.0):
        return (False, math.inf, math.inf, 0.0)
    if not (math.isfinite(min_sep) and math.isfinite(tol_reached) and math.isfinite(error_bound)):
        return (False, math.inf, math.inf, 0.0)
    t_frac = Fraction.from_float(float(near_contact_time))
    bound = (
        Fraction.from_float(float(min_sep))
        + 2 * Fraction.from_float(float(error_bound))
        + Fraction.from_float(float(tol_reached))
    )
    d_lo, d_hi, _ = exact_linf_distance_at_t(vf, s_pts, e_pts, t_frac, threshold=bound)
    return (d_hi <= bound, float(d_lo), float(d_hi), float(bound))


# =============================================================================
# 4. Independent Outward-Rounded Interval Branch-and-Bound for MinSeparation > 0
# =============================================================================

def _ia_add(a_lo, a_hi, b_lo, b_hi):
    return (math.nextafter(a_lo + b_lo, -math.inf), math.nextafter(a_hi + b_hi, math.inf))


def _ia_sub(a_lo, a_hi, b_lo, b_hi):
    return (math.nextafter(a_lo - b_hi, -math.inf), math.nextafter(a_hi - b_lo, math.inf))


def _ia_mul(a_lo, a_hi, b_lo, b_hi):
    p1 = a_lo * b_lo
    p2 = a_lo * b_hi
    p3 = a_hi * b_lo
    p4 = a_hi * b_hi
    return (
        math.nextafter(min(p1, p2, p3, p4), -math.inf),
        math.nextafter(max(p1, p2, p3, p4), math.inf),
    )


def _eval_f_corner_ia(vf, s_pts, e_pts, t, u, v, axis):
    """Outward-rounded interval enclosure of F_axis(t, u, v) at exact dyadic floats (t, u, v)."""
    omt_lo, omt_hi = _ia_sub(1.0, 1.0, t, t)

    def pt_ia(idx):
        s = float(s_pts[idx][axis])
        e = float(e_pts[idx][axis])
        a_lo, a_hi = _ia_mul(omt_lo, omt_hi, s, s)
        b_lo, b_hi = _ia_mul(t, t, e, e)
        return _ia_add(a_lo, a_hi, b_lo, b_hi)

    p0 = pt_ia(0)
    p1 = pt_ia(1)
    p2 = pt_ia(2)
    p3 = pt_ia(3)
    if vf:
        # p0 - ((1 - u - v)*p1 + u*p2 + v*p3)
        w_lo, w_hi = _ia_sub(1.0, 1.0, u, u)
        w_lo, w_hi = _ia_sub(w_lo, w_hi, v, v)
        t1 = _ia_mul(w_lo, w_hi, p1[0], p1[1])
        t2 = _ia_mul(u, u, p2[0], p2[1])
        t3 = _ia_mul(v, v, p3[0], p3[1])
        s12 = _ia_add(t1[0], t1[1], t2[0], t2[1])
        tri = _ia_add(s12[0], s12[1], t3[0], t3[1])
        return _ia_sub(p0[0], p0[1], tri[0], tri[1])
    else:
        # ((1-u)*p0 + u*p1) - ((1-v)*p2 + v*p3)
        omu = _ia_sub(1.0, 1.0, u, u)
        omv = _ia_sub(1.0, 1.0, v, v)
        ea = _ia_add(*_ia_mul(omu[0], omu[1], p0[0], p0[1]), *_ia_mul(u, u, p1[0], p1[1]))
        eb = _ia_add(*_ia_mul(omv[0], omv[1], p2[0], p2[1]), *_ia_mul(v, v, p3[0], p3[1]))
        return _ia_sub(ea[0], ea[1], eb[0], eb[1])


def _clipped_uv_vertices(vf, u0, u1, v0, v1):
    """Exact vertices of ([u0, u1] x [v0, v1]) intersected with Omega."""
    if not vf:
        return ((u0, v0), (u1, v0), (u0, v1), (u1, v1))
    if u0 + v0 > 1.0:
        return ()
    if u1 + v1 <= 1.0:
        return ((u0, v0), (u1, v0), (u0, v1), (u1, v1))
    # Clip [u0, u1] x [v0, v1] against u + v <= 1
    pts = [(u0, v0)]
    if u1 + v0 <= 1.0:
        pts.append((u1, v0))
        pts.append((u1, 1.0 - u1))
    else:
        pts.append((1.0 - v0, v0))
    if u0 + v1 <= 1.0:
        pts.append((1.0 - v1, v1))
        pts.append((u0, v1))
    else:
        pts.append((u0, 1.0 - u0))
    return tuple(pts)


def _box_separated_ia(vf, s_pts, e_pts, t0, t1, u0, u1, v0, v1, ms):
    """Sound outward-rounded interval inclusion check: returns True ONLY if
    ||F(t, u, v)||_inf > ms for ALL (t, u, v) in ([t0, t1] x ([u0, u1] x [v0, v1] cap Omega)).
    Since F is affine in t and affine in (u, v), its image is in the convex hull of the clipped
    polygon vertices evaluated at t0 and t1."""
    uvs = _clipped_uv_vertices(vf, u0, u1, v0, v1)
    if not uvs:
        return True
    for axis in range(3):
        mn = math.inf
        mx = -math.inf
        for t in (t0, t1):
            for u, v in uvs:
                lo, hi = _eval_f_corner_ia(vf, s_pts, e_pts, t, u, v, axis)
                if lo < mn:
                    mn = lo
                if hi > mx:
                    mx = hi
        if mn > ms or mx < -ms:
            return True
    return False


def independent_ccd_positive_sep(vf, s_pts, e_pts, min_sep, hint_t=None, time_tol=1e-7, max_boxes=50000):
    """Independent certified solver for MinSeparation > 0 over [0, 1] x Omega.
    Uses 1D exact-Fraction Lipschitz branch-and-bound on t in [0, 1] (no sampling ever proves a miss):
      - For any subinterval [t0, t1] with midpoint t_m and half-width h = (t1 - t0) / 2:
        Since F(t, u, v) is affine in t and affine in (u, v),
          ||F(t, u, v) - F(t_m, u, v)||_inf <= h * M_vel  for all t in [t0, t1], (u, v) in Omega,
        where M_vel = max_{c in corners(Omega)} ||F(1, c) - F(0, c)||_inf (exact Fraction).
      - Exact primal-dual LP at t_m returns (d_lo, d_hi) with d_lo <= d*(t_m) <= d_hi:
          * If d_hi <= min_sep: t_m is a proven exact Hit witness (tightens upper bound on t*).
          * If d_lo - h * M_vel > min_sep: [t0, t1] is mathematically proven Miss and pruned.
      - Returns ("miss", None, None) ONLY when every subinterval of [0, 1] is certified > min_sep.
      - Returns ("hit", t_lo_float, t_hi_float) with proven t_lo <= t* <= t_hi.
      - Returns ("uncertain", t_lo_float, None) only if max_boxes is exceeded without proving either.
    """
    ms_frac = Fraction.from_float(float(min_sep))

    # 1. Exact check at t = 0 first.
    _, d_hi_0, _ = exact_linf_distance_at_t(vf, s_pts, e_pts, Fraction(0), threshold=ms_frac)
    if d_hi_0 <= ms_frac:
        return ("hit", 0.0, 0.0)

    # 2. Fast whole-domain outward-rounded separation check.
    if _box_separated_ia(vf, s_pts, e_pts, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, min_sep):
        return ("miss", None, None)

    # 3. Exact Fraction Lipschitz bound M_vel = max_{corner in Omega} ||F(1, corner) - F(0, corner)||_inf.
    e1_0, e2_0, r_0 = _eval_linear_at_t_frac(vf, s_pts, e_pts, Fraction(0))
    e1_1, e2_1, r_1 = _eval_linear_at_t_frac(vf, s_pts, e_pts, Fraction(1))
    de1 = tuple(e1_1[c] - e1_0[c] for c in range(3))
    de2 = tuple(e2_1[c] - e2_0[c] for c in range(3))
    dr = tuple(r_1[c] - r_0[c] for c in range(3))
    corners = [(Fraction(0), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))]
    if not vf:
        corners.append((Fraction(1), Fraction(1)))
    m_vel = max(_linf_at_uv(de1, de2, dr, uc, vc) for uc, vc in corners)
    if m_vel == 0:
        # Stationary primitive pair: d*(t) == d*(0) > min_sep identically on [0, 1].
        return ("miss", None, None)

    best_hit_t = None

    def _probe_hit(t_cand):
        nonlocal best_hit_t
        if t_cand is None or not math.isfinite(t_cand):
            return
        t_cand = float(t_cand)
        if t_cand <= 0.0 or t_cand > 1.0:
            return
        if best_hit_t is not None and t_cand >= best_hit_t:
            return
        _, d_hi, _ = exact_linf_distance_at_t(vf, s_pts, e_pts, Fraction.from_float(t_cand), threshold=ms_frac)
        if d_hi <= ms_frac:
            best_hit_t = t_cand

    # Optional hit-witness probe at hint_t (only proves Hit, NEVER Miss!)
    if hint_t is not None and math.isfinite(hint_t) and 0.0 <= hint_t <= 1.0:
        _probe_hit(hint_t)
        if best_hit_t is None:
            _probe_hit(min(1.0, float(hint_t) + 0.5 * time_tol))
    _probe_hit(1.0)

    # 4. Priority queue of 1D time intervals ordered by earliest t0: (t0_float, seq, t0_frac, t1_frac)
    # Using exact dyadic Fractions for endpoints prevents any midpoint rounding drift.
    heap = [(0.0, 0, Fraction(0), Fraction(1))]
    seq = 1
    boxes = 0
    min_dt_frac = Fraction(1, 1 << 50)

    while heap and boxes < max_boxes:
        t0_f, _, t0_q, t1_q = heapq.heappop(heap)
        if best_hit_t is not None and t0_f >= best_hit_t:
            return ("hit", best_hit_t, best_hit_t)
        if best_hit_t is not None and (best_hit_t - t0_f) <= time_tol:
            return ("hit", t0_f, best_hit_t)
        boxes += 1

        # Fast sound outward-rounded interval reject on [t0, t1] x Omega
        t1_f = float(t1_q)
        if _box_separated_ia(vf, s_pts, e_pts, t0_f, t1_f, 0.0, 1.0, 0.0, 1.0, min_sep):
            continue

        t_mid_q = (t0_q + t1_q) / 2
        half_dt = (t1_q - t0_q) / 2
        prune_thresh = ms_frac + half_dt * m_vel

        d_lo, d_hi, _ = exact_linf_distance_at_t(vf, s_pts, e_pts, t_mid_q, threshold=prune_thresh)
        # If primal-dual gap straddles ms_frac, refine exactly so we never miss a Hit witness at t_mid_q.
        if d_lo <= ms_frac < d_hi:
            d_lo, d_hi, _ = exact_linf_distance_at_t(vf, s_pts, e_pts, t_mid_q, threshold=ms_frac)

        if d_hi <= ms_frac:
            tm_f = float(t_mid_q)
            if best_hit_t is None or tm_f < best_hit_t:
                best_hit_t = tm_f
            if (best_hit_t - t0_f) <= time_tol:
                return ("hit", t0_f, best_hit_t)
            # Only the left half [t0, t_mid] can hold an earlier hit than t_mid!
            if (t_mid_q - t0_q) > min_dt_frac:
                heapq.heappush(heap, (t0_f, seq, t0_q, t_mid_q))
                seq += 1
            else:
                return ("hit", t0_f, best_hit_t)
            continue

        # Sound exact Lipschitz pruning: for all t in [t0, t1], d*(t) >= d_lo - half_dt * m_vel > ms_frac.
        if d_lo > prune_thresh:
            continue

        # When interval width reaches time_tol without a hit witness yet, probe just past t1
        # (only proves Hit via exact Fraction LP, never Miss) to handle hits immediately to the right of a dyadic boundary.
        if best_hit_t is None and (t1_f - t0_f) <= time_tol:
            _probe_hit(min(1.0, t1_f + 0.5 * time_tol))
            if best_hit_t is not None and (best_hit_t - t0_f) <= time_tol:
                return ("hit", t0_f, best_hit_t)

        if (t1_q - t0_q) <= min_dt_frac:
            # Reached 2^-50 subdivision floor without proving separation -> check endpoints & report uncertain if still no hit.
            _probe_hit(t0_f)
            _probe_hit(t1_f)
            if best_hit_t is not None:
                return ("hit", min(t0_f, best_hit_t), best_hit_t)
            return ("uncertain", t0_f, None)

        # Bisect [t0, t1] into [t0, t_mid] and [t_mid, t1]
        tm_f = float(t_mid_q)
        heapq.heappush(heap, (t0_f, seq, t0_q, t_mid_q))
        seq += 1
        if best_hit_t is None or tm_f < best_hit_t:
            heapq.heappush(heap, (tm_f, seq, t_mid_q, t1_q))
            seq += 1

    if not heap:
        if best_hit_t is not None:
            return ("hit", best_hit_t, best_hit_t)
        return ("miss", None, None)

    t_lo = heap[0][0]
    if best_hit_t is not None:
        return ("hit", min(t_lo, best_hit_t), best_hit_t)
    return ("uncertain", t_lo, None)


# =============================================================================
# 5. Binary I/O for G3M1, G3CC, G3CD, G3Q1 (Strict Validation)
# =============================================================================

def read_g3m1(path):
    """Read compact mesh binary (magic G3M1) -> (verts[N,3] float64, tris[T,3] int32, edges[E,2] int32)."""
    if not HAS_NUMPY:
        raise RuntimeError("NumPy required to read G3M1 mesh")
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 24:
        raise ValueError("G3M1 file too short")
    magic = data[:4]
    ver, nV, nT, nE, _res = struct.unpack_from("<5I", data, 4)
    if magic != b"G3M1" or ver != 1:
        raise ValueError("Invalid G3M1 header")
    expected = 24 + nV * 24 + nT * 12 + nE * 8
    if len(data) != expected:
        raise ValueError(f"G3M1 size mismatch: got {len(data)}, expected {expected}")
    off = 24
    verts = np.frombuffer(data, dtype="<f8", count=nV * 3, offset=off).reshape((nV, 3)).copy()
    off += nV * 24
    tris = np.frombuffer(data, dtype="<i4", count=nT * 3, offset=off).reshape((nT, 3)).copy()
    off += nT * 12
    edges = np.frombuffer(data, dtype="<i4", count=nE * 2, offset=off).reshape((nE, 2)).copy()
    if not np.all(np.isfinite(verts)):
        raise ValueError("Non-finite vertex in G3M1")
    if nT > 0 and (tris.min() < 0 or tris.max() >= nV):
        raise ValueError("Triangle index out of bounds in G3M1")
    if nE > 0 and (edges.min() < 0 or edges.max() >= nV):
        raise ValueError("Edge index out of bounds in G3M1")
    return verts, tris, edges


def write_g3cc(path, a_start, a_end, a_tris, a_edges, b_start, b_end, b_tris, b_edges):
    """Write bit-exact G3CC scene binary."""
    if not HAS_NUMPY:
        raise RuntimeError("NumPy required to write G3CC")
    a_start = np.ascontiguousarray(a_start, dtype="<f8")
    a_end = np.ascontiguousarray(a_end, dtype="<f8")
    a_tris = np.ascontiguousarray(a_tris, dtype="<i4")
    a_edges = np.ascontiguousarray(a_edges, dtype="<i4")
    b_start = np.ascontiguousarray(b_start, dtype="<f8")
    b_end = np.ascontiguousarray(b_end, dtype="<f8")
    b_tris = np.ascontiguousarray(b_tris, dtype="<i4")
    b_edges = np.ascontiguousarray(b_edges, dtype="<i4")

    if a_start.shape != a_end.shape or b_start.shape != b_end.shape:
        raise ValueError("Start/end vertex shapes mismatch")
    if not (np.all(np.isfinite(a_start)) and np.all(np.isfinite(a_end)) and
            np.all(np.isfinite(b_start)) and np.all(np.isfinite(b_end))):
        raise ValueError("Non-finite coordinate in write_g3cc")

    hdr = struct.pack(
        "<4s7IQ",
        b"G3CC", 1,
        len(a_start), len(a_tris), len(a_edges),
        len(b_start), len(b_tris), len(b_edges),
        0,
    )
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(a_start.tobytes())
        f.write(a_end.tobytes())
        f.write(a_tris.tobytes())
        f.write(a_edges.tobytes())
        f.write(b_start.tobytes())
        f.write(b_end.tobytes())
        f.write(b_tris.tobytes())
        f.write(b_edges.tobytes())


def read_g3cd(path):
    """Read judge_ccd binary candidate output (magic G3CD v2)."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 64:
        raise ValueError("G3CD file too short")
    magic = data[:4]
    ver = struct.unpack_from("<I", data, 4)[0]
    if magic != b"G3CD" or ver != 2:
        raise ValueError("Invalid G3CD header")
    n_vfa, n_vfb, n_ee, n_st, bvh_vfa, bvh_vfb, bvh_ee = struct.unpack_from("<7Q", data, 8)
    expected = 64 + (n_vfa + n_vfb + n_ee) * 12 + n_st * 8
    if len(data) != expected:
        raise ValueError(f"G3CD size mismatch: got {len(data)}, expected {expected}")

    def read_triples(offset, count):
        if count == 0:
            return np.empty((0, 3), dtype="<i4") if HAS_NUMPY else []
        if HAS_NUMPY:
            arr = np.frombuffer(data, dtype="<i4", count=count * 3, offset=offset).reshape((count, 3)).copy()
            if arr[:, 2].min() < 0 or arr[:, 2].max() >= 64:
                raise ValueError("G3CD substep bucket out of range")
            return arr
        out = []
        for i in range(count):
            a, b, k = struct.unpack_from("<3i", data, offset + i * 12)
            if k < 0 or k >= 64:
                raise ValueError("G3CD substep bucket out of range")
            out.append((a, b, k))
        return out

    def read_pairs(offset, count):
        if count == 0:
            return np.empty((0, 2), dtype="<i4") if HAS_NUMPY else []
        if HAS_NUMPY:
            return np.frombuffer(data, dtype="<i4", count=count * 2, offset=offset).reshape((count, 2)).copy()
        out = []
        for i in range(count):
            a, b = struct.unpack_from("<2i", data, offset + i * 8)
            out.append((a, b))
        return out

    off = 64
    vf_a = read_triples(off, n_vfa); off += n_vfa * 12
    vf_b = read_triples(off, n_vfb); off += n_vfb * 12
    ee = read_triples(off, n_ee); off += n_ee * 12
    static_tris = read_pairs(off, n_st)
    return {
        "vf_a": vf_a,
        "vf_b": vf_b,
        "ee": ee,
        "static_tris": static_tris,
        "bvh_counts": {"vf_a": bvh_vfa, "vf_b": bvh_vfb, "ee": bvh_ee},
    }


def write_g3q1(path, queries, min_sep=0.0, run_exact=True):
    """Write binary batch of direct primitive queries (magic G3Q1).
    queries: list of (vf_bool, s_pts[4x3], e_pts[4x3])."""
    flags = 1 if (run_exact and min_sep == 0.0) else 0
    hdr = struct.pack("<4s3Id", b"G3Q1", 1, len(queries), flags, float(min_sep))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "wb") as f:
        f.write(hdr)
        for vf, s_pts, e_pts in queries:
            f.write(struct.pack("<2I", 0 if vf else 1, 0))
            flat = []
            for p in s_pts:
                flat.extend((float(p[0]), float(p[1]), float(p[2])))
            for p in e_pts:
                flat.extend((float(p[0]), float(p[1]), float(p[2])))
            f.write(struct.pack("<24d", *flat))


# =============================================================================
# 6. Verdict Classifier (Matches Pre-Registration on #3423 Verbatim)
# =============================================================================

def classify_conservative_verdict(
    true_state,
    t_star,
    lib_status,
    toi,
    near_contact_time,
    g3_ok_at_near_contact,
    t_star_bracket=None,
):
    """Classify conservative ContinuousCollision / MeshSweepCollision result per pre-registered rules.
    true_state: "hit" | "miss" | "uncertain"
    t_star: ExactTime (when true_state == "hit" and min_sep == 0) or None (when using t_star_bracket)
    t_star_bracket: (t_lo_float, t_hi_float) when min_sep > 0 and true_state == "hit"
    g3_ok_at_near_contact: bool (independently certified via exact primal-dual LP)
    Returns (verdict, detail_str).
    """
    if true_state == "uncertain":
        return ("judge_uncertain", "independent judge exceeded budget")

    if lib_status == "InvalidInput":
        return ("refused", "InvalidInput on valid finite input")

    if true_state == "hit":
        if lib_status == "NoCollision":
            return ("missed_hit", "reported NoCollision on proven hit (violates G1)")
        if lib_status == "IterationLimit":
            if not (math.isfinite(toi) and 0.0 <= toi <= 1.0):
                return ("wrong_toi", f"IterationLimit with invalid TOI={toi}")
            if t_star is not None:
                if t_star.compare_to_double(toi) < 0:
                    return ("wrong_toi", f"IterationLimit TOI={toi:.16g} > t* (violates G2)")
            elif t_star_bracket is not None:
                if toi > t_star_bracket[1]:
                    return ("wrong_toi", f"IterationLimit TOI={toi:.16g} > t*_hi={t_star_bracket[1]:.16g}")
            return ("refused", "IterationLimit with valid G2 lower bound")
        if lib_status != "Collision":
            return ("crash", f"unexpected status {lib_status}")

        if not (math.isfinite(toi) and math.isfinite(near_contact_time)):
            return ("wrong_toi", "non-finite TOI or NearContactTime on Collision")
        if not (0.0 <= toi <= 1.0 and 0.0 <= near_contact_time <= 1.0):
            return ("wrong_toi", f"out-of-range TOI={toi:.17g} or NearContactTime={near_contact_time:.17g}")

        # Strict G2 check: TOI <= t*
        bracket_unconverged = False
        if t_star is not None:
            if t_star.compare_to_double(toi) < 0:
                return ("wrong_toi", f"TOI={toi:.17g} > exact t*={t_star.approx_float():.17g} (violates G2)")
            t_approx = t_star.approx_float()
            t_hi_ref = t_approx
            t_lo_ref = t_approx
        else:
            if t_star_bracket is None or len(t_star_bracket) != 2:
                return ("judge_crash", "missing t_star_bracket on positive-separation hit")
            t_lo_ref, t_hi_ref = t_star_bracket
            if not (math.isfinite(t_lo_ref) and math.isfinite(t_hi_ref)) or t_lo_ref > t_hi_ref:
                return ("judge_crash", f"invalid t_star_bracket={t_star_bracket!r}")
            if toi > t_hi_ref:
                return ("wrong_toi", f"TOI={toi:.17g} > t*_hi={t_hi_ref:.17g} (violates G2)")
            if (t_hi_ref - t_lo_ref) > 1e-6:
                bracket_unconverged = True

        if near_contact_time < toi:
            return ("wrong_toi", f"NearContactTime={near_contact_time:.17g} < TOI={toi:.17g}")
        if not g3_ok_at_near_contact:
            return ("wrong_toi", f"NearContactTime={near_contact_time:.17g} violates G3 distance bound on Collision")

        if (t_lo_ref - toi) > 1e-4:
            # Permitted ONLY if justified by an independently verified G3-near contact at NearContactTime
            # close to TOI (e.g., shallow grazing entering G3 tolerance band before exact touch).
            if (near_contact_time - toi) <= 1e-4:
                if bracket_unconverged:
                    return (
                        "judge_uncertain",
                        f"unconverged positive-separation hit bracket width={t_hi_ref - t_lo_ref:.6g} > 1e-6",
                    )
                return ("right", "early conservative G3-near contact within tolerance band")
            return (
                "wrong_toi",
                f"t*-TOI={t_lo_ref - toi:.6g} > 1e-4 without justified G3-near contact near TOI "
                f"(NCT-TOI={near_contact_time - toi:.6g}, g3_ok={g3_ok_at_near_contact})",
            )
        if bracket_unconverged:
            return (
                "judge_uncertain",
                f"unconverged positive-separation hit bracket width={t_hi_ref - t_lo_ref:.6g} > 1e-6",
            )
        return ("right", "ok")

    if true_state != "miss":
        return ("judge_crash", f"unexpected true_state={true_state!r}")

    if lib_status == "NoCollision":
        return ("right", "ok")
    if lib_status == "IterationLimit":
        return ("refused", "IterationLimit on proven miss")
    if lib_status == "Collision":
        if not (math.isfinite(toi) and math.isfinite(near_contact_time)):
            return ("false_hit", "non-finite TOI or NearContactTime on false Collision")
        if not (0.0 <= toi <= near_contact_time <= 1.0):
            return (
                "false_hit",
                f"invalid TOI={toi:.17g} or NearContactTime={near_contact_time:.17g} on false Collision",
            )
        if g3_ok_at_near_contact:
            return ("false_hit_within_g3", "conservative false positive within G3 bound")
        return ("false_hit", "reported Collision on proven miss violating G3 distance bound")
    return ("crash", f"unexpected status {lib_status}")


def classify_exact_verdict(true_state, t_star, lib_status, time_lo, time_hi):
    """Classify ExactContinuousCollision / MeshSweepCollision(ExactCertification=true) per pre-registered rules."""
    if true_state == "uncertain":
        return ("judge_uncertain", "independent judge exceeded budget")
    if lib_status == "InvalidInput":
        return ("refused", "InvalidInput on valid finite input")
    if lib_status == "IterationLimit":
        return ("refused", "unexpected IterationLimit in exact mode")

    if true_state == "hit":
        if lib_status == "NoCollision":
            return ("missed_hit", "exact mode reported NoCollision on proven hit")
        if lib_status != "Collision":
            return ("crash", f"unexpected status {lib_status}")
        if not (math.isfinite(time_lo) and math.isfinite(time_hi)):
            return ("wrong_toi", "non-finite TimeLo or TimeHi in exact mode")
        if not (0.0 <= time_lo <= 1.0 and 0.0 <= time_hi <= 1.0):
            return ("wrong_toi", f"out-of-range exact bracket [{time_lo:.17g}, {time_hi:.17g}]")
        if t_star.compare_to_double(time_lo) < 0:
            return ("wrong_toi", f"TimeLo={time_lo:.17g} > exact t*={t_star.approx_float():.17g}")
        if t_star.compare_to_double(time_hi) > 0:
            return ("wrong_toi", f"TimeHi={time_hi:.17g} < exact t*={t_star.approx_float():.17g}")
        t_approx = t_star.approx_float()
        ulp = math.ulp(max(t_approx, 1e-300))
        if (time_hi - time_lo) > 2.0 * ulp:
            return ("wrong_toi", f"exact bracket too wide: TimeHi-TimeLo={time_hi - time_lo:.6g} > 2*ULP={2.0 * ulp:.6g}")
        if abs(time_lo - t_approx) > 1e-12:
            return ("wrong_toi", f"|TimeLo - t*|={abs(time_lo - t_approx):.6g} > 1e-12")
        return ("right", "ok")

    if true_state != "miss":
        return ("judge_crash", f"unexpected true_state={true_state!r}")

    if lib_status == "NoCollision":
        return ("right", "ok")
    if lib_status == "Collision":
        return ("false_hit", "exact mode reported Collision on proven miss")
    return ("crash", f"unexpected status {lib_status}")


# =============================================================================
# 7. Independent Sweep Judge (C++17 Broad Phase + Python Exact Narrow Phase)
# =============================================================================

def run_judge_candidates(
    g3cc_path,
    pad=0.0,
    max_substep=63,
    brute_force=False,
    no_prefilter=False,
    do_static=True,
    timeout_s=JUDGE_TIMEOUT_S,
):
    """Run independent C++17 judge_ccd broad phase and return candidate dict."""
    if not os.path.exists(JUDGE_BIN):
        raise FileNotFoundError(f"judge_ccd binary not found at {JUDGE_BIN}; compile judge_ccd.cpp first")
    with tempfile.NamedTemporaryFile(suffix=".g3cd", delete=False) as tf:
        out_path = tf.name
    try:
        cmd = [
            JUDGE_BIN, "candidates", g3cc_path,
            "--bin-out", out_path,
            "--pad", repr(float(pad)),
            "--max-substep", str(int(max_substep)),
        ]
        if brute_force:
            cmd.append("--brute-force")
        if no_prefilter:
            cmd.append("--no-prefilter")
        if not do_static:
            cmd.append("--no-static")
        t0 = time.perf_counter()
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if proc.returncode != 0:
            raise RuntimeError(f"judge_ccd failed (rc={proc.returncode}): {sanitize_text(proc.stderr)}")
        cands = read_g3cd(out_path)
        cands["broad_ms"] = elapsed_ms
        return cands
    finally:
        if os.path.exists(out_path):
            os.unlink(out_path)


def _vf_pts_from_scene(a_start, a_end, a_tris, b_start, b_end, b_tris, first_of_a, vid, tid):
    if first_of_a:
        t = b_tris[tid]
        s = (a_start[vid], b_start[t[0]], b_start[t[1]], b_start[t[2]])
        e = (a_end[vid], b_end[t[0]], b_end[t[1]], b_end[t[2]])
    else:
        t = a_tris[tid]
        s = (b_start[vid], a_start[t[0]], a_start[t[1]], a_start[t[2]])
        e = (b_end[vid], a_end[t[0]], a_end[t[1]], a_end[t[2]])
    return s, e


def _ee_pts_from_scene(a_start, a_end, a_edges, b_start, b_end, b_edges, ea, eb):
    e0 = a_edges[ea]
    e1 = b_edges[eb]
    s = (a_start[e0[0]], a_start[e0[1]], b_start[e1[0]], b_start[e1[1]])
    e = (a_end[e0[0]], a_end[e0[1]], b_end[e1[0]], b_end[e1[1]])
    return s, e


def _max_substep_for_exact_time(t_exact):
    """Smallest fine bucket cap k_max in [0, 63] such that [0, (k_max+1)/64) strictly covers [0, t_exact).
    Returns -1 only if t_exact == 0 (no earlier contact possible)."""
    if t_exact.compare_to_fraction(Fraction(0)) == 0:
        return -1
    # Binary search smallest k in 1..64 with t_exact <= k/64
    lo, hi = 1, 64
    while lo < hi:
        mid = (lo + hi) // 2
        if t_exact.compare_to_fraction(Fraction(mid, 64)) <= 0:
            hi = mid
        else:
            lo = mid + 1
    return min(63, lo - 1)


def judge_sweep_exact(
    g3cc_path,
    a_start, a_end, a_tris, a_edges,
    b_start, b_end, b_tris, b_edges,
    extra_contacts=None,
    brute_force=False,
    check_static_piercing=True,
    timeout_s=JUDGE_TIMEOUT_S,
):
    """Independently certify exact earliest VF/EE contact time t* in [0, 1] (or proven None)
    plus exact static t=0 triangle-triangle piercing boolean, under a hard wall-clock budget."""
    t0 = time.perf_counter()

    best_t = None
    best_pair = None
    tested_vf_a = set()
    tested_vf_b = set()
    tested_ee = set()

    def try_pair(vf, s_pts, e_pts, tag):
        nonlocal best_t, best_pair
        t_hit = exact_ccd_zero_sep(vf, s_pts, e_pts, upper_bound=best_t)
        if t_hit is not None:
            if best_t is None or t_hit.compare_to(best_t) < 0:
                best_t = t_hit
                best_pair = tag

    # Step 1: Independently verify any library-reported contacts FIRST using exact_ccd_zero_sep.
    # If an exact contact is certified at t*, we safely cap judge_ccd's search to [0, t*)!
    if extra_contacts:
        rem_pre = None if timeout_s is None else (timeout_s - (time.perf_counter() - t0))
        with _time_limit(rem_pre):
            for c in extra_contacts:
                if c.get("kind") == "vf":
                    foa = bool(c["first_of_a"])
                    vid = int(c["v"])
                    tid = int(c["second"])
                    if foa:
                        if not (0 <= vid < len(a_start) and 0 <= tid < len(b_tris)):
                            continue
                        t_verts = b_tris[tid]
                        s = (a_start[vid], b_start[t_verts[0]], b_start[t_verts[1]], b_start[t_verts[2]])
                        e = (a_end[vid], b_end[t_verts[0]], b_end[t_verts[1]], b_end[t_verts[2]])
                        tested_vf_a.add((vid, tid))
                    else:
                        if not (0 <= vid < len(b_start) and 0 <= tid < len(a_tris)):
                            continue
                        t_verts = a_tris[tid]
                        s = (b_start[vid], a_start[t_verts[0]], a_start[t_verts[1]], a_start[t_verts[2]])
                        e = (b_end[vid], a_end[t_verts[0]], a_end[t_verts[1]], a_end[t_verts[2]])
                        tested_vf_b.add((vid, tid))
                    try_pair(True, s, e, ("vf", foa, vid, tid))
                elif c.get("kind") == "ee":
                    e1 = c["e1"]
                    e2 = c["e2"]
                    if bool(c["first_of_a"]):
                        s = (a_start[e1[0]], a_start[e1[1]], b_start[e2[0]], b_start[e2[1]])
                        e = (a_end[e1[0]], a_end[e1[1]], b_end[e2[0]], b_end[e2[1]])
                    else:
                        s = (b_start[e1[0]], b_start[e1[1]], a_start[e2[0]], a_start[e2[1]])
                        e = (b_end[e1[0]], b_end[e1[1]], a_end[e2[0]], a_end[e2[1]])
                    try_pair(False, s, e, ("ee", bool(c["first_of_a"]), tuple(e1), tuple(e2)))
                if best_t is not None and best_t.compare_to_fraction(Fraction(0)) == 0:
                    break

    # If exact_ccd_zero_sep already proved t* == 0 (and not running brute-force comparison),
    # no earlier contact can exist and t=0 VF/EE contact already implies static t=0 intersection!
    if not brute_force and best_t is not None and best_t.compare_to_fraction(Fraction(0)) == 0:
        total_ms = (time.perf_counter() - t0) * 1000.0
        return {
            "true_state": "hit",
            "t_star": best_t,
            "t_star_float": 0.0,
            "best_pair": best_pair,
            "static_t0_piercing": bool(check_static_piercing),
            "judge_cands": {"vf_a": 0, "vf_b": 0, "ee": 0, "static_tris": 0, "exact_checked": 0},
            "broad_ms": 0.0,
            "judge_ms": total_ms,
        }

    # Step 2: Run independent C++17 judge_ccd over [0, (max_substep + 1)/64)
    max_substep = 63 if (brute_force or best_t is None) else _max_substep_for_exact_time(best_t)
    rem_cpp = None if timeout_s is None else max(0.05, timeout_s - (time.perf_counter() - t0))
    cands = run_judge_candidates(
        g3cc_path,
        pad=0.0,
        max_substep=max(0, max_substep),
        brute_force=brute_force,
        do_static=check_static_piercing,
        timeout_s=rem_cpp,
    )

    rem_s = None if timeout_s is None else (timeout_s - (time.perf_counter() - t0))
    exact_checked = 0
    static_piercing = False

    with _time_limit(rem_s):
        # Step 3: Process all three candidate streams in strictly increasing fine bucket order k = 0..63.
        # Every pair in bucket k was proven separated by judge_ccd on [0, k/64], so once best_t <= k/64,
        # no remaining pair can have an earlier contact and we may stop cleanly!
        vf_a = cands["vf_a"]
        vf_b = cands["vf_b"]
        ee = cands["ee"]
        ia = ib = ie = 0
        na, nb, ne = len(vf_a), len(vf_b), len(ee)

        for k in range(64):
            if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                break
            while ia < na and vf_a[ia][2] == k:
                va, tb, _ = vf_a[ia]
                ia += 1
                key = (int(va), int(tb))
                if key in tested_vf_a:
                    continue
                exact_checked += 1
                s, e = _vf_pts_from_scene(a_start, a_end, a_tris, b_start, b_end, b_tris, True, key[0], key[1])
                try_pair(True, s, e, ("vf", True, key[0], key[1]))
                if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                    break
            if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                break
            while ib < nb and vf_b[ib][2] == k:
                vb, ta, _ = vf_b[ib]
                ib += 1
                key = (int(vb), int(ta))
                if key in tested_vf_b:
                    continue
                exact_checked += 1
                s, e = _vf_pts_from_scene(a_start, a_end, a_tris, b_start, b_end, b_tris, False, key[0], key[1])
                try_pair(True, s, e, ("vf", False, key[0], key[1]))
                if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                    break
            if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                break
            while ie < ne and ee[ie][2] == k:
                ea_i, eb_i, _ = ee[ie]
                ie += 1
                key = (int(ea_i), int(eb_i))
                if key in tested_ee:
                    continue
                exact_checked += 1
                s, e = _ee_pts_from_scene(a_start, a_end, a_edges, b_start, b_end, b_edges, key[0], key[1])
                try_pair(False, s, e, ("ee", True, key[0], key[1]))
                if best_t is not None and best_t.compare_to_fraction(Fraction(k, 64)) <= 0:
                    break

        # Independent exact static t=0 triangle-triangle piercing check
        if check_static_piercing:
            if best_t is not None and best_t.compare_to_fraction(Fraction(0)) == 0:
                # A t=0 VF or EE contact already proves static intersection at t=0
                static_piercing = True
            else:
                for ta, tb in cands["static_tris"]:
                    ta_v = a_tris[int(ta)]
                    tb_v = b_tris[int(tb)]
                    pa = (a_start[ta_v[0]], a_start[ta_v[1]], a_start[ta_v[2]])
                    pb = (b_start[tb_v[0]], b_start[tb_v[1]], b_start[tb_v[2]])
                    if exact_static_tri_tri_intersect(pa, pb):
                        static_piercing = True
                        break

    total_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "true_state": "hit" if best_t is not None else "miss",
        "t_star": best_t,
        "t_star_float": best_t.approx_float() if best_t is not None else None,
        "best_pair": best_pair,
        "static_t0_piercing": static_piercing,
        "judge_cands": {
            "vf_a": len(cands["vf_a"]),
            "vf_b": len(cands["vf_b"]),
            "ee": len(cands["ee"]),
            "static_tris": len(cands["static_tris"]),
            "exact_checked": exact_checked,
        },
        "broad_ms": cands["broad_ms"],
        "judge_ms": total_ms,
    }


def check_sweep_contacts_g3(a_start, a_end, b_start, b_end, contacts, earliest_nct, min_sep=0.0):
    """Verify whether any reported Collision contact at earliest_nct satisfies G3."""
    if not contacts or not math.isfinite(earliest_nct):
        return False
    for c in contacts:
        if c.get("status") != "Collision":
            continue
        nct = parse_json_double(c["near_contact_time"])
        if not math.isfinite(nct):
            continue
        # Only contacts at (or within 1e-15 of) earliest_nct justify EarliestNearContactTime
        if abs(nct - earliest_nct) > 1e-15:
            continue
        tol_r = parse_json_double(c["tolerance_reached"])
        err_b = parse_json_double(c["error_bound"])
        if c["kind"] == "vf":
            vid = int(c["v"])
            tv = c["tri"]
            if bool(c["first_of_a"]):
                s = (a_start[vid], b_start[tv[0]], b_start[tv[1]], b_start[tv[2]])
                e = (a_end[vid], b_end[tv[0]], b_end[tv[1]], b_end[tv[2]])
            else:
                s = (b_start[vid], a_start[tv[0]], a_start[tv[1]], a_start[tv[2]])
                e = (b_end[vid], a_end[tv[0]], a_end[tv[1]], a_end[tv[2]])
            ok, _, _, _ = check_g3_holds(True, s, e, nct, min_sep, tol_r, err_b)
        else:
            e1 = c["e1"]
            e2 = c["e2"]
            if bool(c["first_of_a"]):
                s = (a_start[e1[0]], a_start[e1[1]], b_start[e2[0]], b_start[e2[1]])
                e = (a_end[e1[0]], a_end[e1[1]], b_end[e2[0]], b_end[e2[1]])
            else:
                s = (b_start[e1[0]], b_start[e1[1]], a_start[e2[0]], a_start[e2[1]])
                e = (b_end[e1[0]], b_end[e1[1]], a_end[e2[0]], a_end[e2[1]])
            ok, _, _, _ = check_g3_holds(False, s, e, nct, min_sep, tol_r, err_b)
        if ok:
            return True
    return False


# =============================================================================
# 8. Deterministic Geometry & Motion Builder (Matches Pre-Registration)
# =============================================================================

def _quat_to_rotmat(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def _axis_angle_rotmat(axis, angle_rad):
    ax = np.asarray(axis, dtype=np.float64)
    ax = ax / np.linalg.norm(ax)
    x, y, z = ax
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    t = 1.0 - c
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ], dtype=np.float64)


def _make_pair_frame(pair_idx):
    """Deterministic seeded 3D rotation for B + orthonormal frame (u, v, w) + rotation axis."""
    rng = tp.SplitMix64(SEED_GROUP_B ^ (0x9E3779B97F4A7C15 * (pair_idx + 1)))
    # Uniform random rotation for B (Shoemake)
    u1, u2, u3 = rng.uniform(), rng.uniform(), rng.uniform()
    s1, s2 = math.sqrt(1.0 - u1), math.sqrt(u1)
    q = (
        s1 * math.sin(2 * math.pi * u2),
        s1 * math.cos(2 * math.pi * u2),
        s2 * math.sin(2 * math.pi * u3),
        s2 * math.cos(2 * math.pi * u3),
    )
    rot_b = _quat_to_rotmat(*q)

    # Seeded random unit approach direction u on S^2
    z = 2.0 * rng.uniform() - 1.0
    phi = 2.0 * math.pi * rng.uniform()
    r_xy = math.sqrt(max(0.0, 1.0 - z * z))
    u = np.array([r_xy * math.cos(phi), r_xy * math.sin(phi), z], dtype=np.float64)
    u /= np.linalg.norm(u)

    # Orthogonal unit vector v in plane perpendicular to u
    ref = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(u, ref)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    theta = 2.0 * math.pi * rng.uniform()
    v = math.cos(theta) * e1 + math.sin(theta) * e2
    v /= np.linalg.norm(v)
    w = np.cross(u, v)
    w /= np.linalg.norm(w)
    return rot_b, u, v, w


def normalize_mesh(verts):
    """Center at AABB midpoint and scale uniformly to bounding-box diagonal 1.0."""
    vmin = verts.min(axis=0)
    vmax = verts.max(axis=0)
    diag = float(np.linalg.norm(vmax - vmin))
    if not math.isfinite(diag) or diag <= 0.0:
        raise ValueError("Degenerate zero-diagonal mesh")
    center = 0.5 * (vmin + vmax)
    return (verts - center) / diag


def find_exact_contact_shift_along_u(a_verts, a_tris, a_edges, b_verts, b_tris, b_edges, u, v, w, work_dir):
    """Compute (a_aligned, s0) where a_aligned is A (plus minimal transverse offset if A shoots
    through a hole of B) and s0 is the exact first-contact shift along +u, computed via our
    independent exact judge (zero geometry3Sharp collision code)."""
    def sweep_for_shift(av):
        pa = av @ u
        pb = b_verts @ u
        s_sep = float(pb.min() - pa.max()) - 0.50
        span = float(pb.max() - pa.min()) + 1.00
        a0 = av + s_sep * u
        a1 = av + (s_sep + span) * u
        g3cc = os.path.join(work_dir, "_find_s0.g3cc")
        write_g3cc(g3cc, a0, a1, a_tris, a_edges, b_verts, b_verts, b_tris, b_edges)
        j = judge_sweep_exact(
            g3cc, a0, a1, a_tris, a_edges, b_verts, b_verts, b_tris, b_edges,
            check_static_piercing=False,
        )
        if j["true_state"] == "hit":
            return s_sep + j["t_star_float"] * span
        return None

    s0 = sweep_for_shift(a_verts)
    if s0 is not None:
        return a_verts, s0

    # Rare case (e.g. torus/frame): align vertex closest to centroid of A with vertex closest to centroid of B in (v, w)
    ca = a_verts.mean(axis=0)
    cb = b_verts.mean(axis=0)
    pa_ref = a_verts[int(np.argmin(np.sum((a_verts - ca) ** 2, axis=1)))]
    pb_ref = b_verts[int(np.argmin(np.sum((b_verts - cb) ** 2, axis=1)))]
    diff = pb_ref - pa_ref
    delta_vw = float(diff @ v) * v + float(diff @ w) * w
    a_shifted = a_verts + delta_vw
    s0 = sweep_for_shift(a_shifted)
    if s0 is None:
        raise RuntimeError("Failed to find contact shift along u even after vertex alignment")
    return a_shifted, s0


def build_motion_scene(pair_idx, motion, a_norm, a_tris, a_edges, b_norm, b_tris, b_edges, u, v, w, a_u, s0, work_dir):
    """Build (a_start, a_end, b_start, b_end, sub_regime_label) matching pre-registration verbatim."""
    # Helper for support-plane contact alignment along direction d_axis:
    # Shift B so q_min = argmin(B . d_axis) sits at (0,0,0), and A so p_max = argmax(A . d_axis) sits at (0,0,0).
    # Then p_max(t_touch) == q_min == (0,0,0) BIT-EXACTLY in float64!
    def support_align(av, bv, d_axis):
        ia = int(np.argmax(av @ d_axis))
        ib = int(np.argmin(bv @ d_axis))
        ac = av - av[ia]
        bc = bv - bv[ib]
        # Force exact zero on extremal vertices
        ac[ia] = 0.0
        bc[ib] = 0.0
        return ac, bc, ia, ib

    even = (pair_idx % 2 == 0)

    if motion == "clear_hit":
        # Starts separated by 0.30 along u, moves +0.80*u; odd pairs add 10 deg linearized rotation on A.
        a_start = a_u + (s0 - 0.30) * u
        if even:
            a_end = a_u + (s0 + 0.50) * u
            sub = "rigid"
        else:
            rot10 = _axis_angle_rotmat(w, math.radians(10.0))
            a_cen = a_u.mean(axis=0)
            a_end = ((a_u - a_cen) @ rot10.T) + a_cen + (s0 + 0.50) * u
            sub = "rot10"
        return a_start, a_end, b_norm.copy(), b_norm.copy(), sub

    if motion == "near_miss":
        gap = 1e-3 if even else 1e-4
        ac, bc, _, _ = support_align(a_norm, b_norm, v)
        a_start = ac - gap * v - 1.2 * u
        a_end = ac - gap * v + 1.2 * u
        return a_start, a_end, bc, bc.copy(), f"gap_{gap:.0e}"

    if motion == "grazing":
        ac, bc, ia, _ = support_align(a_norm, b_norm, v)
        d = 0.6 * u
        if even:
            # Exact tangential hit at t = 0.5: a_start[ia] = -d, a_end[ia] = +d => midpoint == 0 == bc[ib]
            a_start = ac - d
            a_end = ac + d
            a_start[ia] = -d
            a_end[ia] = d
            return a_start, a_end, bc, bc.copy(), "exact_hit"
        else:
            # 25 pairs at 1e-5, 25 pairs at 1e-7
            gap = 1e-5 if ((pair_idx // 2) % 2 == 0) else 1e-7
            a_start = ac - gap * v - d
            a_end = ac - gap * v + d
            return a_start, a_end, bc, bc.copy(), f"miss_{gap:.0e}"

    if motion == "start_touch_or_overlap":
        if even:
            # Exact t=0 boundary touch along u; half move strictly apart (-0.20*u), half tangentially (+0.20*v)
            ac, bc, _, _ = support_align(a_norm, b_norm, u)
            if (pair_idx // 2) % 2 == 0:
                a_end = ac - 0.20 * u
                sub = "touch_apart"
            else:
                a_end = ac + 0.20 * v
                sub = "touch_tangent"
            return ac, a_end, bc, bc.copy(), sub
        else:
            # Already overlapping by 0.15 along u, moving +0.30*u; half with 5 deg linearized rotation
            a_start = a_u + (s0 + 0.15) * u
            if (pair_idx // 2) % 2 == 0:
                a_end = a_u + (s0 + 0.45) * u
                sub = "overlap_rigid"
            else:
                rot5 = _axis_angle_rotmat(w, math.radians(5.0))
                a_cen = a_u.mean(axis=0)
                a_end = ((a_u - a_cen) @ rot5.T) + a_cen + (s0 + 0.45) * u
                sub = "overlap_rot5"
            return a_start, a_end, b_norm.copy(), b_norm.copy(), sub

    # --- Stress regimes (20 separate pairs) ---
    if motion == "grazing_cubic":
        # 15 deg linearized rotation around v-axis (-7.5 deg at t=0, +7.5 deg at t=1)
        ac, bc, ia, _ = support_align(a_norm, b_norm, v)
        r_m = _axis_angle_rotmat(v, math.radians(-7.5))
        r_p = _axis_angle_rotmat(v, math.radians(+7.5))
        d = 0.6 * u
        if even:
            a_start = (ac @ r_m.T) - d
            a_end = (ac @ r_p.T) + d
            a_start[ia] = -d
            a_end[ia] = d
            return a_start, a_end, bc, bc.copy(), "cubic_hit"
        else:
            gap = 1e-7
            a_start = (ac @ r_m.T) - gap * v - d
            a_end = (ac @ r_p.T) - gap * v + d
            return a_start, a_end, bc, bc.copy(), "cubic_miss_1e-7"

    if motion == "thin_parts":
        # Squash B to thickness 1e-4 along u
        b_proj = (b_norm @ u)[:, None]
        b_thin = b_norm + (1e-4 - 1.0) * b_proj * u[None, :]
        if even:
            a_tu, s0_t = find_exact_contact_shift_along_u(a_norm, a_tris, a_edges, b_thin, b_tris, b_edges, u, v, w, work_dir)
            a_start = a_tu + (s0_t - 0.50) * u
            a_end = a_tu + (s0_t + 0.50) * u
            return a_start, a_end, b_thin, b_thin.copy(), "thin_hit"
        else:
            ac, bc, _, _ = support_align(a_norm, b_thin, v)
            a_start = ac - 1e-5 * v - 0.6 * u
            a_end = ac - 1e-5 * v + 0.6 * u
            return a_start, a_end, bc, bc.copy(), "thin_miss_1e-5"

    if motion == "fast_motion":
        if even:
            a_start = a_u + (s0 - 25.0) * u
            a_end = a_u + (s0 + 25.0) * u
            return a_start, a_end, b_norm.copy(), b_norm.copy(), "fast_hit_50x"
        else:
            ac, bc, _, _ = support_align(a_norm, b_norm, v)
            a_start = ac - 1e-3 * v - 25.0 * u
            a_end = ac - 1e-3 * v + 25.0 * u
            return a_start, a_end, bc, bc.copy(), "fast_miss_50x"

    if motion == "start_in_contact":
        if even:
            ac, bc, _, _ = support_align(a_norm, b_norm, u)
            a_end = ac - 0.50 * u
            return ac, a_end, bc, bc.copy(), "touch_apart_0.5"
        else:
            a_start = a_u + (s0 + 0.15) * u
            return a_start, a_start.copy(), b_norm.copy(), b_norm.copy(), "static_piercing"

    if motion == "far_utm":
        shift = np.array(UTM_SHIFT, dtype=np.float64)
        if even:
            a_start = a_u + (s0 - 0.30) * u + shift
            a_end = a_u + (s0 + 0.50) * u + shift
            b0 = b_norm + shift
            return a_start, a_end, b0, b0.copy(), "utm_hit"
        else:
            ac, bc, _, _ = support_align(a_norm, b_norm, v)
            a_start = ac - 1e-4 * v - 1.2 * u + shift
            a_end = ac - 1e-4 * v + 1.2 * u + shift
            b0 = bc + shift
            return a_start, a_end, b0, b0.copy(), "utm_miss_1e-4"

    raise ValueError(f"Unknown motion: {motion}")


# =============================================================================
# 9. C# Driver Wrappers
# =============================================================================

def run_extract_mesh(in_mesh_path, out_g3m1_path):
    proc = subprocess.run(
        ["dotnet", TOOL, "extract-mesh", in_mesh_path, out_g3m1_path],
        capture_output=True, text=True, timeout=60.0,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"extract-mesh failed (rc={proc.returncode}): {sanitize_text(proc.stderr)}")
    return json.loads(proc.stdout.strip().splitlines()[-1])


def run_csharp_sweep(g3cc_path, modes="both", min_sep=0.0, timeout_s=SWEEP_TIMEOUT_S):
    proc = subprocess.run(
        ["dotnet", TOOL, "run-sweep", g3cc_path, "--modes", modes, "--min-sep", repr(float(min_sep))],
        capture_output=True, text=True, timeout=timeout_s,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"run-sweep failed (rc={proc.returncode}): {sanitize_text(proc.stderr)}")
    return json.loads(proc.stdout.strip().splitlines()[-1])


def run_csharp_queries(g3q1_path, timeout_s=QUERY_BATCH_TIMEOUT_S):
    proc = subprocess.run(
        ["dotnet", TOOL, "run-queries", g3q1_path],
        capture_output=True, text=True, timeout=timeout_s,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"run-queries failed (rc={proc.returncode}): {sanitize_text(proc.stderr)}")
    return json.loads(proc.stdout.strip().splitlines()[-1])


# =============================================================================
# 10. Mandatory Self-Check (2 Canaries + 10 Planted Errors)
# =============================================================================

def _make_unit_box_mesh(origin=(0.0, 0.0, 0.0)):
    """Procedural unit cube [0,1]^3 shifted by origin -> (verts, tris, edges)."""
    ox, oy, oz = origin
    verts = np.array([
        [ox, oy, oz], [ox + 1, oy, oz], [ox + 1, oy + 1, oz], [ox, oy + 1, oz],
        [ox, oy, oz + 1], [ox + 1, oy, oz + 1], [ox + 1, oy + 1, oz + 1], [ox, oy + 1, oz + 1],
    ], dtype=np.float64)
    tris = np.array([
        [0, 2, 1], [0, 3, 2],  # z=0
        [4, 5, 6], [4, 6, 7],  # z=1
        [0, 1, 5], [0, 5, 4],  # y=0
        [2, 3, 7], [2, 7, 6],  # y=1
        [0, 4, 7], [0, 7, 3],  # x=0
        [1, 2, 6], [1, 6, 5],  # x=1
    ], dtype=np.int32)
    eset = set()
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            eset.add((min(int(u), int(v)), max(int(u), int(v))))
    edges = np.array(sorted(eset), dtype=np.int32)
    return verts, tris, edges


def run_selfcheck(verbose=True):
    """Run mandatory self-check: 2 analytic canaries (cross-checked vs brute force) + 10 planted errors.
    Raises AssertionError if ANY canary fails or ANY planted error escapes detection."""
    if not HAS_JUDGE_DEPS:
        raise RuntimeError("selfcheck requires numpy, scipy, and sympy")
    if not os.path.exists(TOOL):
        raise FileNotFoundError(f"C# tool not built at {TOOL}")
    if not os.path.exists(JUDGE_BIN):
        raise FileNotFoundError(f"C++ judge not compiled at {JUDGE_BIN}")

    checks = []
    with tempfile.TemporaryDirectory(prefix="g3_group_b_selfcheck_") as tmp:
        # -----------------------------------------------------------------
        # CANARY 1: Procedural unit-box sweep (4 motions), BVH vs brute-force + real C# sweep
        # -----------------------------------------------------------------
        va_base, ta, ea = _make_unit_box_mesh((0.0, 0.0, 0.0))
        vb_base, tb, eb = _make_unit_box_mesh((0.0, 0.0, 0.0))

        box_cases = [
            # (name, a_start, a_end, expected_state, expected_t_frac)
            ("hit_t025", va_base + np.array([-1.25, 0.0, 0.0]), va_base + np.array([-0.25, 0.0, 0.0]), "hit", Fraction(1, 4)),
            ("miss_1e-3", va_base + np.array([-1.5, 1.001, 0.0]), va_base + np.array([1.5, 1.001, 0.0]), "miss", None),
            ("grazing_t05", va_base + np.array([-1.5, 1.0, 0.0]), va_base + np.array([0.5, 1.0, 0.0]), "hit", Fraction(1, 4)),
            ("start_touch_apart", va_base + np.array([-1.0, 0.0, 0.0]), va_base + np.array([-1.5, 0.0, 0.0]), "hit", Fraction(0)),
        ]
        # Note on grazing_t05: at t=0, A_x in [-1.5, -0.5], B_x in [0, 1]; moves +2*x -> touches x=0 at t = 0.5/2.0 = 0.25!
        saved_hit_box = None
        saved_miss_box = None

        for cname, a0, a1, exp_state, exp_t in box_cases:
            g3cc = os.path.join(tmp, f"canary_{cname}.g3cc")
            write_g3cc(g3cc, a0, a1, ta, ea, vb_base, vb_base, tb, eb)
            j_bvh = judge_sweep_exact(g3cc, a0, a1, ta, ea, vb_base, vb_base, tb, eb, brute_force=False)
            j_bf = judge_sweep_exact(g3cc, a0, a1, ta, ea, vb_base, vb_base, tb, eb, brute_force=True)
            assert j_bvh["true_state"] == exp_state and j_bf["true_state"] == exp_state, f"canary {cname} state mismatch"
            if exp_state == "hit":
                assert j_bvh["t_star"].compare_to_fraction(exp_t) == 0, f"canary {cname} BVH t* mismatch: {j_bvh['t_star']} vs {exp_t}"
                assert j_bf["t_star"].compare_to_fraction(exp_t) == 0, f"canary {cname} BF t* mismatch"

            lib = run_csharp_sweep(g3cc, modes="both")
            cons = lib["conservative"]
            ex = lib["exact"]
            g3_ok = check_sweep_contacts_g3(a0, a1, vb_base, vb_base, cons["contacts"], parse_json_double(cons["earliest_near_contact_time"]))
            v_c, d_c = classify_conservative_verdict(
                j_bvh["true_state"], j_bvh["t_star"], cons["status"],
                parse_json_double(cons["earliest_toi"]), parse_json_double(cons["earliest_near_contact_time"]), g3_ok
            )
            v_e, d_e = classify_exact_verdict(
                j_bvh["true_state"], j_bvh["t_star"], ex["status"],
                parse_json_double(ex["exact_time_lo"]), parse_json_double(ex["exact_time_hi"])
            )
            assert v_c == "right", f"canary {cname} conservative failed: {v_c} ({d_c})"
            assert v_e == "right", f"canary {cname} exact failed: {v_e} ({d_e})"
            if cname == "hit_t025":
                saved_hit_box = (j_bvh, a0, a1, cons, ex)
            if cname == "miss_1e-3":
                saved_miss_box = (j_bvh, a0, a1, cons, ex)
        checks.append(("canary_1_box_sweep_4motions_bvh_eq_bf", "PASS"))

        # -----------------------------------------------------------------
        # CANARY 2: Analytic irreducible degree-3 cubic VF query (8t^3 - t^2 - 9t + 3 = 0)
        # a(t)=(0,0,0), b(t)=(1,t,0), c(t)=(t,1,t), p(t)=(0.25, 0.125, 0.375 - t)
        # Exact root in (0, 0.5): t* ≈ 0.3413158380455628...
        # -----------------------------------------------------------------
        cub_s = ((0.25, 0.125, 0.375), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        cub_e = ((0.25, 0.125, -0.625), (0.0, 0.0, 0.0), (1.0, 1.0, 0.0), (1.0, 1.0, 1.0))
        t_cub = exact_ccd_zero_sep(True, cub_s, cub_e)
        assert t_cub is not None and not t_cub.is_rational, f"Expected irreducible cubic root, got {t_cub}"
        assert t_cub.poly == (3, -9, -1, 8), f"Unexpected cubic poly {t_cub.poly}"
        t_cub_f = t_cub.approx_float()
        assert abs(8 * t_cub_f ** 3 - t_cub_f ** 2 - 9 * t_cub_f + 3) < 1e-12 and 0.3 < t_cub_f < 0.4
        qpath = os.path.join(tmp, "canary_cubic.g3q1")
        write_g3q1(qpath, [(True, cub_s, cub_e)], min_sep=0.0, run_exact=True)
        qres = run_csharp_queries(qpath)["results"][0]
        g3_cub = check_g3_holds(
            True, cub_s, cub_e,
            parse_json_double(qres["near_contact_time"]), 0.0,
            parse_json_double(qres["tolerance_reached"]), parse_json_double(qres["error_bound"]),
        )[0]
        vc_cub, dc_cub = classify_conservative_verdict(
            "hit", t_cub, qres["status"],
            parse_json_double(qres["toi"]), parse_json_double(qres["near_contact_time"]), g3_cub
        )
        ve_cub, de_cub = classify_exact_verdict(
            "hit", t_cub, qres["exact"]["status"],
            parse_json_double(qres["exact"]["time_lo"]), parse_json_double(qres["exact"]["time_hi"])
        )
        assert vc_cub == "right", f"canary cubic conservative failed: {vc_cub} ({dc_cub})"
        assert ve_cub == "right", f"canary cubic exact failed: {ve_cub} ({de_cub})"
        checks.append(("canary_2_irreducible_cubic_irrational_root", "PASS"))

        # -----------------------------------------------------------------
        # 10 PLANTED ERRORS (Must ALL be caught with exact expected verdicts!)
        # -----------------------------------------------------------------
        # Planted 1: Missed VF hit (t* = 0.25) -> must detect missed_hit
        vf_hit_s = ((0.25, 0.25, 0.25), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        vf_hit_e = ((0.25, 0.25, -0.75), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        t_vf = exact_ccd_zero_sep(True, vf_hit_s, vf_hit_e)
        assert t_vf is not None and t_vf.compare_to_fraction(Fraction(1, 4)) == 0
        v1, _ = classify_conservative_verdict("hit", t_vf, "NoCollision", math.inf, math.inf, False)
        assert v1 == "missed_hit", f"planted 1 failed: {v1}"
        checks.append(("planted_01_miss_vf", "CAUGHT:missed_hit"))

        # Planted 2: Missed EE hit (t* = 0.5) -> must detect missed_hit
        ee_hit_s = ((0.0, 0.5, 0.5), (1.0, 0.5, 0.5), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        ee_hit_e = ((0.0, 0.5, -0.5), (1.0, 0.5, -0.5), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        t_ee = exact_ccd_zero_sep(False, ee_hit_s, ee_hit_e)
        assert t_ee is not None and t_ee.compare_to_fraction(Fraction(1, 2)) == 0
        v2, _ = classify_exact_verdict("hit", t_ee, "NoCollision", math.inf, math.inf)
        assert v2 == "missed_hit", f"planted 2 failed: {v2}"
        checks.append(("planted_02_miss_ee", "CAUGHT:missed_hit"))

        # Planted 3: Missed mesh sweep hit -> must detect missed_hit
        j_hb, _, _, _, _ = saved_hit_box
        v3, _ = classify_conservative_verdict(j_hb["true_state"], j_hb["t_star"], "NoCollision", math.inf, math.inf, False)
        assert v3 == "missed_hit", f"planted 3 failed: {v3}"
        checks.append(("planted_03_miss_sweep", "CAUGHT:missed_hit"))

        # Planted 4: Missed MinSeparation = 1e-3 hit (closest L_inf distance = 5e-4 < 1e-3, ms=0 is miss!)
        ms_s = ((0.25, 0.25, 0.0005), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        ms_e = ((0.25, 0.25, 0.0005), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        assert exact_ccd_zero_sep(True, ms_s, ms_e) is None
        st_ms, tlo_ms, thi_ms = independent_ccd_positive_sep(True, ms_s, ms_e, 1e-3)
        assert st_ms == "hit" and tlo_ms == 0.0 and thi_ms == 0.0
        v4, _ = classify_conservative_verdict("hit", None, "NoCollision", math.inf, math.inf, False, t_star_bracket=(tlo_ms, thi_ms))
        assert v4 == "missed_hit", f"planted 4 failed: {v4}"
        checks.append(("planted_04_miss_minsep", "CAUGHT:missed_hit"))

        # Planted 5: Far false hit violating G3 (true gap = 0.1, reported tol = 1e-6) -> must detect false_hit
        miss_far_s = ((0.25, 0.25, 0.1), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        miss_far_e = ((0.25, 0.25, 0.2), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        assert exact_ccd_zero_sep(True, miss_far_s, miss_far_e) is None
        g3_far, _, _, _ = check_g3_holds(True, miss_far_s, miss_far_e, 0.0, 0.0, 1e-6, 1e-12)
        assert g3_far is False, "G3 should fail on gap=0.1 with tol=1e-6"
        v5, _ = classify_conservative_verdict("miss", None, "Collision", 0.0, 0.0, g3_far)
        assert v5 == "false_hit", f"planted 5 failed: {v5}"
        checks.append(("planted_05_false_hit_far_g3_violation", "CAUGHT:false_hit"))

        # Planted 6: Tight miss (gap = 1e-7) -> conservative with tol=1e-5 => false_hit_within_g3; exact => false_hit
        miss_tight_s = ((0.25, 0.25, 1e-7), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        miss_tight_e = ((0.25, 0.25, 1e-7), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        assert exact_ccd_zero_sep(True, miss_tight_s, miss_tight_e) is None
        g3_tight, _, _, _ = check_g3_holds(True, miss_tight_s, miss_tight_e, 0.5, 0.0, 1e-5, 1e-12)
        assert g3_tight is True, "G3 should hold on gap=1e-7 with tol=1e-5"
        v6c, _ = classify_conservative_verdict("miss", None, "Collision", 0.5, 0.5, g3_tight)
        v6e, _ = classify_exact_verdict("miss", None, "Collision", 0.5, 0.5)
        assert v6c == "false_hit_within_g3" and v6e == "false_hit", f"planted 6 failed: {v6c}, {v6e}"
        checks.append(("planted_06_false_hit_g3_vs_exact", "CAUGHT:false_hit_within_g3+false_hit"))

        # Planted 7: False hit on exact mesh sweep miss -> must detect false_hit
        j_mb, _, _, _, _ = saved_miss_box
        v7, _ = classify_exact_verdict(j_mb["true_state"], j_mb["t_star"], "Collision", 0.5, 0.5)
        assert v7 == "false_hit", f"planted 7 failed: {v7}"
        checks.append(("planted_07_false_hit_sweep_exact", "CAUGHT:false_hit"))

        # Planted 8: Strictly late TOI violating G2 (t* = 0.25, reported TOI = 0.26) -> must detect wrong_toi
        v8, _ = classify_conservative_verdict("hit", t_vf, "Collision", 0.26, 0.26, True)
        assert v8 == "wrong_toi", f"planted 8 failed: {v8}"
        checks.append(("planted_08_wrong_toi_late_g2", "CAUGHT:wrong_toi"))

        # Planted 9: Overly loose TOI (t* = 0.25, reported TOI = 0.0, NCT = 0.25 -> NCT - TOI = 0.25 > 1e-4)
        # AND (TOI = 0.0, NCT = 0.0 where G3 fails at t=0) -> both must detect wrong_toi
        g3_t0, _, _, _ = check_g3_holds(True, vf_hit_s, vf_hit_e, 0.0, 0.0, 1e-6, 1e-12)
        assert g3_t0 is False
        v9a, _ = classify_conservative_verdict("hit", t_vf, "Collision", 0.0, 0.25, True)
        v9b, _ = classify_conservative_verdict("hit", t_vf, "Collision", 0.0, 0.0, g3_t0)
        assert v9a == "wrong_toi" and v9b == "wrong_toi", f"planted 9 failed: {v9a}, {v9b}"
        checks.append(("planted_09_wrong_toi_loose", "CAUGHT:wrong_toi"))

        # Planted 10: Exact bracket too wide OR TimeLo shifted 1 ULP past irrational cubic t* -> must detect wrong_toi
        ex_lo = parse_json_double(qres["exact"]["time_lo"])
        ex_hi = parse_json_double(qres["exact"]["time_hi"])
        v10a, _ = classify_exact_verdict("hit", t_cub, "Collision", ex_lo, ex_lo + 1e-6)
        v10b, _ = classify_exact_verdict("hit", t_cub, "Collision", ex_hi, math.nextafter(ex_hi, math.inf))
        assert v10a == "wrong_toi" and v10b == "wrong_toi", f"planted 10 failed: {v10a}, {v10b}"
        checks.append(("planted_10_wrong_toi_exact_bracket", "CAUGHT:wrong_toi"))

    if verbose:
        prov = collect_provenance()
        print(
            f"selfcheck PASSED ({len(checks)}/12 checks, commit={prov['commit']}, "
            f"lib={prov['library_commit'][:12]}, harness={prov['harness_sha256'][:12]}, "
            f"judge_cpp={prov['judge_cpp_sha256'][:12]}):"
        )
        for name, res in checks:
            print(f"  [OK] {name}: {res}")
    return checks


# =============================================================================
# 11. Plan, Fetch, Run Sweeps, Run Direct Queries, and Summarize
# =============================================================================

def load_thingi_metadata(data_dir):
    """Ensure Thingi10K raw_files.tsv and geometry_data.csv exist in data_dir."""
    os.makedirs(data_dir, exist_ok=True)
    raw_list = tp.file_list(data_dir)
    meta_csv = os.path.join(data_dir, "geometry_data.csv")
    if not os.path.exists(meta_csv):
        tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta_csv)
    return raw_list, meta_csv


def cmd_plan(args):
    data_dir = args.data_dir
    raw_list, meta_csv = load_thingi_metadata(data_dir)
    # Build map id -> raw path (tp.file_list returns dict[id -> rel_path])
    if isinstance(raw_list, dict):
        id_to_raw = dict(raw_list)
    else:
        id_to_raw = {}
        for rel in raw_list:
            base = os.path.basename(rel)
            mid = base.split(".")[0]
            if mid not in id_to_raw:
                id_to_raw[mid] = rel

    eligible = []
    with open(meta_csv, "r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            mid = r["file_id"].strip()
            if mid in DEV_EXCLUDED_IDS or mid not in id_to_raw:
                continue
            try:
                nf = int(float(r["num_faces"]))
            except (ValueError, KeyError):
                continue
            if MIN_TRIS <= nf <= MAX_TRIS:
                eligible.append((mid, nf, id_to_raw[mid]))
    eligible.sort(key=lambda x: int(x[0]))
    shuffled = seeded_shuffle(eligible, SEED_GROUP_B)
    need_models = TOTAL_PAIRS * 2
    if len(shuffled) < need_models:
        raise RuntimeError(f"Only {len(shuffled)} eligible models, need {need_models}")
    picked = shuffled[:need_models]

    plan_path = os.path.join(data_dir, "pairs_plan.csv")
    with open(plan_path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["idx", "split", "id_a", "faces_a", "raw_a", "id_b", "faces_b", "raw_b"])
        for i in range(TOTAL_PAIRS):
            if i < PILOT_PAIRS:
                split = "pilot"
            elif i < PILOT_PAIRS + MAIN_PAIRS:
                split = "main"
            else:
                split = "stress"
            ma = picked[2 * i]
            mb = picked[2 * i + 1]
            w.writerow([i, split, ma[0], ma[1], ma[2], mb[0], mb[1], mb[2]])
    print(f"Planned {TOTAL_PAIRS} disjoint pairs ({PILOT_PAIRS} pilot, {MAIN_PAIRS} main, {STRESS_PAIRS} stress) "
          f"from {len(eligible)} eligible models (seed={SEED_GROUP_B}).")


def load_plan(data_dir, split=None):
    plan_path = os.path.join(data_dir, "pairs_plan.csv")
    rows = []
    with open(plan_path, "r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            r["idx"] = int(r["idx"])
            r["faces_a"] = int(r["faces_a"])
            r["faces_b"] = int(r["faces_b"])
            if split is None or r["split"] == split:
                rows.append(r)
    return rows


def cmd_fetch(args):
    data_dir = args.data_dir
    rows = load_plan(data_dir, args.split)
    mesh_dir = os.path.join(data_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)

    # Collect unique (id, raw_path) to fetch
    todo = {}
    for r in rows:
        todo[r["id_a"]] = r["raw_a"]
        todo[r["id_b"]] = r["raw_b"]

    # Reuse already-cached files from --cache-dir if supplied
    cache_dir = getattr(args, "cache_dir", None)
    fetched = 0
    reused = 0
    for mid, rel in sorted(todo.items(), key=lambda x: int(x[0])):
        dst = os.path.join(mesh_dir, os.path.basename(rel))
        if os.path.exists(dst):
            reused += 1
            continue
        if cache_dir:
            cand = os.path.join(cache_dir, os.path.basename(rel))
            if os.path.exists(cand):
                os.symlink(os.path.abspath(cand), dst)
                reused += 1
                continue
        url = f"{tp.BASE}/resolve/main/{rel}"
        tp.fetch_file(url, dst)
        fetched += 1
    print(f"Split={args.split}: {len(todo)} unique meshes ready ({reused} cached/reused, {fetched} downloaded).")


def _load_or_extract_mesh(data_dir, mid, raw_rel):
    mesh_path = os.path.join(data_dir, "meshes", os.path.basename(raw_rel))
    if not os.path.exists(mesh_path):
        raise FileNotFoundError(f"missing mesh for Thingi10K id {mid}")
    cache_dir = os.path.join(data_dir, "g3m1")
    os.makedirs(cache_dir, exist_ok=True)
    g3m1_path = os.path.join(cache_dir, f"{mid}.g3m1")
    if not os.path.exists(g3m1_path):
        info = run_extract_mesh(mesh_path, g3m1_path)
        if not info.get("ok"):
            raise ValueError(f"extract-mesh failed for id {mid}: {info.get('error', 'unknown')}")
    return read_g3m1(g3m1_path)


def _load_done_keys(jsonl_path, key_fn):
    done = set()
    if not os.path.exists(jsonl_path):
        return done
    with open(jsonl_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            # Never poison resume set with missing_input rows
            if (
                rec.get("verdict") == "missing_input"
                or rec.get("conservative_verdict") == "missing_input"
                or any(q.get("c_verdict") == "missing_input" for q in rec.get("queries", []))
            ):
                continue
            done.add(key_fn(rec))
    return done


def _append_jsonl(path, obj):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(obj, sort_keys=True) + "\n")


def _select_direct_queries(
    pair_idx, motion, g3cc_path,
    a_start, a_end, a_tris, a_edges,
    b_start, b_end, b_tris, b_edges,
    n_queries,
    timeout_s=JUDGE_TIMEOUT_S,
):
    """Select n_queries deterministic VF/EE primitive pairs for direct ContinuousCollision testing.
    Uses independent broad-phase candidates at pad=0.01 (so near-misses and grazing misses yield
    rich close VF and EE pairs), falling back to seeded random pairs if fewer close candidates exist."""
    cands = run_judge_candidates(
        g3cc_path, pad=0.01, no_prefilter=False, do_static=False, timeout_s=timeout_s
    )
    # Use deterministic hash independent of PYTHONHASHSEED
    m_tag = sum((i + 1) * ord(ch) for i, ch in enumerate(motion))
    rng = tp.SplitMix64(SEED_GROUP_B ^ (0xD1B54A32D192ED03 * (pair_idx + 17)) ^ (0x9E3779B97F4A7C15 * m_tag))

    # Build bounded sample directly by index (O(1) memory even for huge candidate sets)
    # Balance ~50% VF and ~50% EE
    n_vf = n_queries // 2
    n_ee = n_queries - n_vf

    vf_a_arr = cands["vf_a"]
    vf_b_arr = cands["vf_b"]
    ee_arr = cands["ee"]
    n_vfa = len(vf_a_arr)
    n_vf_total = n_vfa + len(vf_b_arr)
    n_ee_total = len(ee_arr)

    def get_vf_item(j):
        if j < n_vfa:
            row_c = vf_a_arr[j]
            return ("vf_a", int(row_c[0]), int(row_c[1]))
        row_c = vf_b_arr[j - n_vfa]
        return ("vf_b", int(row_c[0]), int(row_c[1]))

    def get_ee_item(j):
        row_c = ee_arr[j]
        return (int(row_c[0]), int(row_c[1]))

    # Prefer closer pairs by sorting a bounded sample by mid-time centroid distance
    def sample_indexed(total_n, getter, k, dist_fn):
        if total_n <= 0:
            return []
        if total_n <= k:
            return [getter(i) for i in range(total_n)]
        # Draw up to 256 candidates uniformly with SplitMix64, then pick half closest + half uniform
        cap = min(total_n, 256)
        chosen_idx = set()
        sub = []
        for _ in range(cap * 3):
            if len(sub) >= cap:
                break
            j = rng.below(total_n)
            if j not in chosen_idx:
                chosen_idx.add(j)
                sub.append(getter(j))
        sub.sort(key=dist_fn)
        n_close = max(1, k // 2)
        out = list(sub[:n_close])
        rest = sub[n_close:]
        for item in rest:
            if len(out) >= k:
                break
            out.append(item)
        return out[:k]

    def vf_mid_dist(item):
        side, vid, tid = item
        if side == "vf_a":
            pm = 0.5 * (a_start[vid] + a_end[vid])
            t = b_tris[tid]
            tm = (b_start[t[0]] + b_start[t[1]] + b_start[t[2]] + b_end[t[0]] + b_end[t[1]] + b_end[t[2]]) / 6.0
        else:
            pm = 0.5 * (b_start[vid] + b_end[vid])
            t = a_tris[tid]
            tm = (a_start[t[0]] + a_start[t[1]] + a_start[t[2]] + a_end[t[0]] + a_end[t[1]] + a_end[t[2]]) / 6.0
        d = pm - tm
        return float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])

    def ee_mid_dist(item):
        ea, eb = item
        e0 = a_edges[ea]
        e1 = b_edges[eb]
        m0 = 0.25 * (a_start[e0[0]] + a_start[e0[1]] + a_end[e0[0]] + a_end[e0[1]])
        m1 = 0.25 * (b_start[e1[0]] + b_start[e1[1]] + b_end[e1[0]] + b_end[e1[1]])
        d = m0 - m1
        return float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])

    picked_vf = sample_indexed(n_vf_total, get_vf_item, n_vf, vf_mid_dist)
    picked_ee = sample_indexed(n_ee_total, get_ee_item, n_ee, ee_mid_dist)

    # Pad with deterministic random pairs if close pool was smaller than requested
    while len(picked_vf) < n_vf:
        if rng.below(2) == 0:
            picked_vf.append(("vf_a", rng.below(len(a_start)), rng.below(len(b_tris))))
        else:
            picked_vf.append(("vf_b", rng.below(len(b_start)), rng.below(len(a_tris))))
    while len(picked_ee) < n_ee:
        picked_ee.append((rng.below(len(a_edges)), rng.below(len(b_edges))))

    out = []
    for side, vid, tid in picked_vf:
        foa = (side == "vf_a")
        s, e = _vf_pts_from_scene(a_start, a_end, a_tris, b_start, b_end, b_tris, foa, vid, tid)
        out.append((True, s, e, f"{side}:{vid}:{tid}"))
    for ea, eb in picked_ee:
        s, e = _ee_pts_from_scene(a_start, a_end, a_edges, b_start, b_end, b_edges, ea, eb)
        out.append((False, s, e, f"ee:{ea}:{eb}"))
    return out


def _make_stub_query_rows(n_items, verdict, detail, has_exact):
    out = []
    for qi in range(n_items):
        row = {
            "q": qi,
            "kind": "vf" if qi < (n_items // 2) else "ee",
            "tag": "unavailable",
            "c_verdict": verdict,
            "c_detail": detail,
        }
        if has_exact:
            row["e_verdict"] = verdict
            row["e_detail"] = detail
        out.append(row)
    return out


def cmd_run(args):
    """Run sweeps and/or direct queries for a split (pilot / main / stress)."""
    if not HAS_JUDGE_DEPS:
        raise RuntimeError("numpy, scipy, and sympy are required to run measurements")
    prov = collect_provenance()
    if not getattr(args, "allow_dirty", False) and (
        prov["commit"].endswith("-dirty") or prov["library_commit"].endswith("-dirty")
    ):
        raise RuntimeError(
            "Refusing to run official benchmark on a dirty git working tree "
            f"(commit={prov['commit']}, library_commit={prov['library_commit']}). "
            "Commit changes first or pass --allow-dirty for exploratory runs."
        )
    if not args.skip_selfcheck:
        run_selfcheck(verbose=True)

    data_dir = args.data_dir
    split = args.split
    rows = load_plan(data_dir, split)
    if args.limit:
        rows = rows[: args.limit]
    motions = STRESS_REGIMES if split == "stress" else MAIN_MOTIONS

    sweeps_log = os.path.join(data_dir, f"sweeps_{split}.jsonl")
    queries0_log = os.path.join(data_dir, f"queries_ms0_{split}.jsonl")
    queries_ms_log = os.path.join(data_dir, f"queries_ms1e-3_{split}.jsonl")

    done_sweeps = _load_done_keys(sweeps_log, lambda r: (r["idx"], r["motion"])) if args.do_sweeps else set()
    done_q0 = _load_done_keys(queries0_log, lambda r: (r["idx"], r["motion"])) if args.do_queries else set()
    done_qms = _load_done_keys(queries_ms_log, lambda r: (r["idx"], r["motion"])) if args.do_queries else set()

    def _emit_motion_failure(row, m, verdict, err_msg, need_s, need_q0_m, need_qms_m):
        idx = row["idx"]
        n_q0 = 10 if split == "stress" else 5
        n_qms = 0 if split == "stress" else (3 if m in ("near_miss", "grazing") else 2)
        if need_s:
            _append_jsonl(sweeps_log, {
                **prov, "split": split, "idx": idx,
                "id_a": row["id_a"], "id_b": row["id_b"], "motion": m,
                "conservative_verdict": verdict, "exact_verdict": verdict,
                "conservative_detail": err_msg, "exact_detail": err_msg,
                "error": err_msg,
            })
            if verdict != "missing_input":
                done_sweeps.add((idx, m))
        if need_q0_m:
            _append_jsonl(queries0_log, {
                **prov, "split": split, "idx": idx,
                "id_a": row["id_a"], "id_b": row["id_b"],
                "motion": m, "min_sep": 0.0,
                "queries": _make_stub_query_rows(n_q0, verdict, err_msg, has_exact=True),
            })
            if verdict != "missing_input":
                done_q0.add((idx, m))
        if need_qms_m and n_qms > 0:
            _append_jsonl(queries_ms_log, {
                **prov, "split": split, "idx": idx,
                "id_a": row["id_a"], "id_b": row["id_b"],
                "motion": m, "min_sep": 1e-3,
                "queries": _make_stub_query_rows(n_qms, verdict, err_msg, has_exact=False),
            })
            if verdict != "missing_input":
                done_qms.add((idx, m))

    with tempfile.TemporaryDirectory(prefix="g3_group_b_work_") as work_dir:
        for row in rows:
            idx = row["idx"]
            need_any_sweep = args.do_sweeps and any((idx, m) not in done_sweeps for m in motions)
            need_any_q0 = args.do_queries and any((idx, m) not in done_q0 for m in motions)
            need_any_qms = args.do_queries and (split != "stress") and any((idx, m) not in done_qms for m in motions)
            if not (need_any_sweep or need_any_q0 or need_any_qms):
                continue

            pair_t0 = time.monotonic()

            # Load & normalize pair A, B
            try:
                va_raw, ta, ea = _load_or_extract_mesh(data_dir, row["id_a"], row["raw_a"])
                vb_raw, tb, eb = _load_or_extract_mesh(data_dir, row["id_b"], row["raw_b"])
                if (
                    len(va_raw) == 0 or len(ta) == 0 or len(ea) == 0
                    or len(vb_raw) == 0 or len(tb) == 0 or len(eb) == 0
                ):
                    raise ValueError("empty mesh (zero vertices, triangles, or edges)")
                rot_b, u, v, w = _make_pair_frame(idx)
                a_norm = normalize_mesh(va_raw)
                b_norm = normalize_mesh(vb_raw) @ rot_b.T
                a_u, s0 = find_exact_contact_shift_along_u(a_norm, ta, ea, b_norm, tb, eb, u, v, w, work_dir)
            except FileNotFoundError as exc:
                msg = sanitize_text(exc)
                for m in motions:
                    _emit_motion_failure(
                        row, m, "missing_input", msg,
                        args.do_sweeps and (idx, m) not in done_sweeps,
                        args.do_queries and (idx, m) not in done_q0,
                        args.do_queries and (split != "stress") and (idx, m) not in done_qms,
                    )
                continue
            except (subprocess.TimeoutExpired, _CaseTimeout) as exc:
                msg = sanitize_text(f"pair_setup_timeout: {exc}")
                for m in motions:
                    _emit_motion_failure(
                        row, m, "judge_timeout", msg,
                        args.do_sweeps and (idx, m) not in done_sweeps,
                        args.do_queries and (idx, m) not in done_q0,
                        args.do_queries and (split != "stress") and (idx, m) not in done_qms,
                    )
                continue
            except Exception as exc:
                msg = sanitize_text(f"pair_setup: {type(exc).__name__}: {exc}")
                for m in motions:
                    _emit_motion_failure(
                        row, m, "crash", msg,
                        args.do_sweeps and (idx, m) not in done_sweeps,
                        args.do_queries and (idx, m) not in done_q0,
                        args.do_queries and (split != "stress") and (idx, m) not in done_qms,
                    )
                continue

            for m in motions:
                need_s = args.do_sweeps and (idx, m) not in done_sweeps
                need_q0_m = args.do_queries and (idx, m) not in done_q0
                need_qms_m = args.do_queries and (split != "stress") and (idx, m) not in done_qms
                if not (need_s or need_q0_m or need_qms_m):
                    continue

                rem_pair = PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)
                if rem_pair <= 0.0:
                    _emit_motion_failure(
                        row, m, "timeout", f"pair exceeded {PAIR_TIMEOUT_S}s limit",
                        need_s, need_q0_m, need_qms_m,
                    )
                    continue

                g3cc_path = os.path.join(work_dir, f"p{idx}_{m}.g3cc")
                try:
                    a0, a1, b0, b1, sub_label = build_motion_scene(
                        idx, m, a_norm, ta, ea, b_norm, tb, eb, u, v, w, a_u, s0, work_dir
                    )
                    write_g3cc(g3cc_path, a0, a1, ta, ea, b0, b1, tb, eb)
                except (subprocess.TimeoutExpired, _CaseTimeout) as exc:
                    _emit_motion_failure(
                        row, m, "judge_timeout", sanitize_text(f"motion_build_timeout: {exc}"),
                        need_s, need_q0_m, need_qms_m,
                    )
                    continue
                except Exception as exc:
                    _emit_motion_failure(
                        row, m, "crash", sanitize_text(f"motion_build: {type(exc).__name__}: {exc}"),
                        need_s, need_q0_m, need_qms_m,
                    )
                    continue

                # --- 1. MeshSweepCollision (conservative + exact) ---
                if need_s:
                    rec = {
                        **prov, "split": split, "idx": idx,
                        "id_a": row["id_a"], "id_b": row["id_b"],
                        "faces_a": len(ta), "faces_b": len(tb),
                        "motion": m, "sub_regime": sub_label,
                    }
                    # Run conservative and exact separately so one timeout cannot mask the other
                    cons_res = None
                    ex_res = None
                    try:
                        rem_s = max(0.05, min(SWEEP_TIMEOUT_S, PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)))
                        cons_res = run_csharp_sweep(g3cc_path, modes="conservative", timeout_s=rem_s)["conservative"]
                    except subprocess.TimeoutExpired:
                        rec["conservative_verdict"] = "timeout"
                        rec["conservative_detail"] = f"exceeded {SWEEP_TIMEOUT_S}s sweep / {PAIR_TIMEOUT_S}s pair limit"
                    except Exception as exc:
                        rec["conservative_verdict"] = "crash"
                        rec["conservative_detail"] = sanitize_text(f"{type(exc).__name__}: {exc}")

                    try:
                        rem_s = max(0.05, min(SWEEP_TIMEOUT_S, PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)))
                        ex_res = run_csharp_sweep(g3cc_path, modes="exact", timeout_s=rem_s)["exact"]
                    except subprocess.TimeoutExpired:
                        rec["exact_verdict"] = "timeout"
                        rec["exact_detail"] = f"exceeded {SWEEP_TIMEOUT_S}s sweep / {PAIR_TIMEOUT_S}s pair limit"
                    except Exception as exc:
                        rec["exact_verdict"] = "crash"
                        rec["exact_detail"] = sanitize_text(f"{type(exc).__name__}: {exc}")

                    # Independent exact judge (only needed if at least one C# mode returned a result)
                    j = None
                    if cons_res is None and ex_res is None:
                        rec["true_state"] = "unjudged_both_modes_failed"
                    else:
                        extra_contacts = []
                        if cons_res and cons_res.get("contacts"):
                            extra_contacts.extend(cons_res["contacts"])
                        if ex_res and ex_res.get("contacts"):
                            extra_contacts.extend(ex_res["contacts"])
                        try:
                            j_budget = max(0.05, min(JUDGE_TIMEOUT_S, PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)))
                            j = judge_sweep_exact(
                                g3cc_path, a0, a1, ta, ea, b0, b1, tb, eb,
                                extra_contacts=extra_contacts,
                                check_static_piercing=True,
                                timeout_s=j_budget,
                            )
                        except (subprocess.TimeoutExpired, _CaseTimeout):
                            rec["true_state"] = "judge_timeout"
                            rec.setdefault("conservative_verdict", "judge_timeout")
                            rec.setdefault("exact_verdict", "judge_timeout")
                            rec.setdefault("conservative_detail", f"judge exceeded {JUDGE_TIMEOUT_S}s limit")
                            rec.setdefault("exact_detail", f"judge exceeded {JUDGE_TIMEOUT_S}s limit")
                        except Exception as exc:
                            rec["true_state"] = "judge_crash"
                            rec["judge_error"] = sanitize_text(f"{type(exc).__name__}: {exc}")
                            rec.setdefault("conservative_verdict", "judge_crash")
                            rec.setdefault("exact_verdict", "judge_crash")

                    if j is not None:
                        rec["true_state"] = j["true_state"]
                        rec["t_star"] = j["t_star_float"]
                        rec["static_t0_piercing"] = j["static_t0_piercing"]
                        rec["judge_ms"] = round(j["judge_ms"], 3)
                        rec["judge_cands"] = j["judge_cands"]

                        if cons_res is not None:
                            c_toi = parse_json_double(cons_res["earliest_toi"])
                            c_nct = parse_json_double(cons_res["earliest_near_contact_time"])
                            g3_ok = check_sweep_contacts_g3(a0, a1, b0, b1, cons_res["contacts"], c_nct, 0.0)
                            vc, dc = classify_conservative_verdict(
                                j["true_state"], j["t_star"], cons_res["status"], c_toi, c_nct, g3_ok
                            )
                            rec["conservative_status"] = cons_res["status"]
                            rec["conservative_verdict"] = vc
                            rec["conservative_detail"] = dc
                            rec["conservative_toi"] = None if not math.isfinite(c_toi) else c_toi
                            rec["conservative_nct"] = None if not math.isfinite(c_nct) else c_nct
                            rec["conservative_ms"] = round(float(cons_res["elapsed_ms"]), 3)
                            rec["conservative_cands"] = int(cons_res["candidate_pairs"])
                            rec["conservative_g3_ok"] = g3_ok

                        if ex_res is not None:
                            e_lo = parse_json_double(ex_res["exact_time_lo"])
                            e_hi = parse_json_double(ex_res["exact_time_hi"])
                            ve, de = classify_exact_verdict(
                                j["true_state"], j["t_star"], ex_res["status"], e_lo, e_hi
                            )
                            rec["exact_status"] = ex_res["status"]
                            rec["exact_verdict"] = ve
                            rec["exact_detail"] = de
                            rec["exact_time_lo"] = None if not math.isfinite(e_lo) else e_lo
                            rec["exact_time_hi"] = None if not math.isfinite(e_hi) else e_hi
                            rec["exact_ms"] = round(float(ex_res["elapsed_ms"]), 3)
                            rec["exact_cands"] = int(ex_res["candidate_pairs"])

                    _append_jsonl(sweeps_log, rec)
                    done_sweeps.add((idx, m))
                    if args.verbose:
                        print(
                            f"[{split}] pair={idx:03d} ({row['id_a']},{row['id_b']}) {m:22s} ({sub_label:15s}) "
                            f"true={rec.get('true_state', '?'):4s} pierc={int(bool(rec.get('static_t0_piercing')))} | "
                            f"cons={str(rec.get('conservative_verdict')):19s} ({rec.get('conservative_ms', 0):6.1f}ms) | "
                            f"exact={str(rec.get('exact_verdict')):10s} ({rec.get('exact_ms', 0):6.1f}ms) | "
                            f"judge={rec.get('judge_ms', 0):6.1f}ms",
                            flush=True,
                        )

                # --- 2. Direct ContinuousCollision & ExactContinuousCollision queries ---
                if need_q0_m or need_qms_m:
                    # main/pilot: 5 queries per motion at ms=0 (20/pair = 2000 total on main)
                    #             + 2 or 3 queries per motion at ms=1e-3 (10/pair = 1000 total on main)
                    # stress:     10 queries per regime at ms=0 (50/pair = 1000 total on stress)
                    n_q0 = 10 if split == "stress" else 5
                    n_qms = 0 if split == "stress" else (3 if m in ("near_miss", "grazing") else 2)
                    n_sel = max(n_q0, n_qms)
                    rem_pair = PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)
                    if rem_pair <= 0.0:
                        _emit_motion_failure(
                            row, m, "timeout", f"pair exceeded {PAIR_TIMEOUT_S}s limit",
                            False, need_q0_m, need_qms_m,
                        )
                        continue
                    try:
                        selected = _select_direct_queries(
                            idx, m, g3cc_path, a0, a1, ta, ea, b0, b1, tb, eb, n_sel,
                            timeout_s=min(JUDGE_TIMEOUT_S, rem_pair),
                        )
                    except (subprocess.TimeoutExpired, _CaseTimeout) as exc:
                        _emit_motion_failure(
                            row, m, "judge_timeout", sanitize_text(f"select_queries_timeout: {exc}"),
                            False, need_q0_m, need_qms_m,
                        )
                        continue
                    except Exception as exc:
                        _emit_motion_failure(
                            row, m, "judge_crash", sanitize_text(f"select_queries: {type(exc).__name__}: {exc}"),
                            False, need_q0_m, need_qms_m,
                        )
                        continue

                    if need_q0_m:
                        q0_items = selected[:n_q0]
                        q0_path = os.path.join(work_dir, f"q0_{idx}_{m}.g3q1")
                        write_g3q1(q0_path, [(x[0], x[1], x[2]) for x in q0_items], min_sep=0.0, run_exact=True)
                        rows_q0 = []
                        q0_t0 = time.perf_counter()
                        q0_budget = max(0.05, min(QUERY_BATCH_TIMEOUT_S, PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)))
                        try:
                            q0_out = run_csharp_queries(q0_path, timeout_s=q0_budget)["results"]
                            if len(q0_out) != len(q0_items):
                                raise RuntimeError(f"driver returned {len(q0_out)} query results for {len(q0_items)} inputs")
                        except subprocess.TimeoutExpired:
                            for qi, (vf_flag, _, _, tag) in enumerate(q0_items):
                                rows_q0.append({
                                    "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                    "c_verdict": "timeout", "c_detail": f"exceeded {QUERY_BATCH_TIMEOUT_S}s",
                                    "e_verdict": "timeout", "e_detail": f"exceeded {QUERY_BATCH_TIMEOUT_S}s",
                                })
                            q0_out = None
                        except Exception as exc:
                            msg = sanitize_text(f"{type(exc).__name__}: {exc}")
                            for qi, (vf_flag, _, _, tag) in enumerate(q0_items):
                                rows_q0.append({
                                    "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                    "c_verdict": "crash", "c_detail": msg,
                                    "e_verdict": "crash", "e_detail": msg,
                                })
                            q0_out = None
                        if q0_out is not None:
                            rem_q0 = min(JUDGE_TIMEOUT_S, max(0.0, q0_budget - (time.perf_counter() - q0_t0)))
                            try:
                                with _time_limit(rem_q0):
                                    for qi, ((vf_flag, sp_, ep_, tag), r_lib) in enumerate(zip(q0_items, q0_out)):
                                        t_st = exact_ccd_zero_sep(vf_flag, sp_, ep_)
                                        true_s = "hit" if t_st is not None else "miss"
                                        toi = parse_json_double(r_lib["toi"])
                                        nct = parse_json_double(r_lib["near_contact_time"])
                                        tol_r = parse_json_double(r_lib["tolerance_reached"])
                                        err_b = parse_json_double(r_lib["error_bound"])
                                        g3_ok = (
                                            check_g3_holds(vf_flag, sp_, ep_, nct, 0.0, tol_r, err_b)[0]
                                            if r_lib["status"] == "Collision"
                                            else False
                                        )
                                        vc, dc = classify_conservative_verdict(true_s, t_st, r_lib["status"], toi, nct, g3_ok)
                                        ex_lib = r_lib["exact"]
                                        elo = parse_json_double(ex_lib["time_lo"])
                                        ehi = parse_json_double(ex_lib["time_hi"])
                                        ve, de = classify_exact_verdict(true_s, t_st, ex_lib["status"], elo, ehi)
                                        rows_q0.append({
                                            "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                            "true_state": true_s,
                                            "t_star": t_st.approx_float() if t_st is not None else None,
                                            "c_status": r_lib["status"], "c_verdict": vc, "c_detail": dc,
                                            "c_ms": round(float(r_lib["elapsed_ms"]), 4),
                                            "e_status": ex_lib["status"], "e_verdict": ve, "e_detail": de,
                                            "e_ms": round(float(ex_lib["elapsed_ms"]), 4),
                                        })
                            except _CaseTimeout:
                                for qi in range(len(rows_q0), len(q0_items)):
                                    vf_flag, _, _, tag = q0_items[qi]
                                    rows_q0.append({
                                        "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                        "true_state": "judge_timeout",
                                        "c_verdict": "judge_timeout", "c_detail": f"judge exceeded {QUERY_BATCH_TIMEOUT_S}s batch budget",
                                        "e_verdict": "judge_timeout", "e_detail": f"judge exceeded {QUERY_BATCH_TIMEOUT_S}s batch budget",
                                    })
                        _append_jsonl(queries0_log, {
                            **prov, "split": split, "idx": idx,
                            "id_a": row["id_a"], "id_b": row["id_b"],
                            "motion": m, "sub_regime": sub_label,
                            "min_sep": 0.0, "queries": rows_q0,
                        })
                        done_q0.add((idx, m))

                    if need_qms_m and n_qms > 0:
                        vf_sel = [x for x in selected if x[0]]
                        ee_sel = [x for x in selected if not x[0]]
                        want_vf = n_qms // 2
                        want_ee = n_qms - want_vf
                        qms_items = vf_sel[:want_vf] + ee_sel[:want_ee]
                        if len(qms_items) < n_qms:
                            used_tags = {x[3] for x in qms_items}
                            for x in selected:
                                if len(qms_items) >= n_qms:
                                    break
                                if x[3] not in used_tags:
                                    qms_items.append(x)
                                    used_tags.add(x[3])
                        qms_path = os.path.join(work_dir, f"qms_{idx}_{m}.g3q1")
                        write_g3q1(qms_path, [(x[0], x[1], x[2]) for x in qms_items], min_sep=1e-3, run_exact=False)
                        rows_qms = []
                        qms_t0 = time.perf_counter()
                        qms_budget = max(0.05, min(QUERY_BATCH_TIMEOUT_S, PAIR_TIMEOUT_S - (time.monotonic() - pair_t0)))
                        try:
                            qms_out = run_csharp_queries(qms_path, timeout_s=qms_budget)["results"]
                            if len(qms_out) != len(qms_items):
                                raise RuntimeError(f"driver returned {len(qms_out)} query results for {len(qms_items)} inputs")
                        except subprocess.TimeoutExpired:
                            for qi, (vf_flag, _, _, tag) in enumerate(qms_items):
                                rows_qms.append({
                                    "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                    "c_verdict": "timeout", "c_detail": f"exceeded {QUERY_BATCH_TIMEOUT_S}s",
                                })
                            qms_out = None
                        except Exception as exc:
                            msg = sanitize_text(f"{type(exc).__name__}: {exc}")
                            for qi, (vf_flag, _, _, tag) in enumerate(qms_items):
                                rows_qms.append({
                                    "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                    "c_verdict": "crash", "c_detail": msg,
                                })
                            qms_out = None
                        if qms_out is not None:
                            rem_qms = min(JUDGE_TIMEOUT_S, max(0.0, qms_budget - (time.perf_counter() - qms_t0)))
                            try:
                                with _time_limit(rem_qms):
                                    for qi, ((vf_flag, sp_, ep_, tag), r_lib) in enumerate(zip(qms_items, qms_out)):
                                        toi = parse_json_double(r_lib["toi"])
                                        nct = parse_json_double(r_lib["near_contact_time"])
                                        tol_r = parse_json_double(r_lib["tolerance_reached"])
                                        err_b = parse_json_double(r_lib["error_bound"])
                                        hint = nct if (r_lib["status"] == "Collision" and math.isfinite(nct)) else None
                                        true_s, tlo_j, thi_j = independent_ccd_positive_sep(vf_flag, sp_, ep_, 1e-3, hint_t=hint)
                                        g3_ok = (
                                            check_g3_holds(vf_flag, sp_, ep_, nct, 1e-3, tol_r, err_b)[0]
                                            if r_lib["status"] == "Collision"
                                            else False
                                        )
                                        vc, dc = classify_conservative_verdict(
                                            true_s, None, r_lib["status"], toi, nct, g3_ok,
                                            t_star_bracket=(tlo_j, thi_j) if true_s == "hit" else None,
                                        )
                                        rows_qms.append({
                                            "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                            "true_state": true_s,
                                            "t_star_lo": tlo_j, "t_star_hi": thi_j,
                                            "c_status": r_lib["status"], "c_verdict": vc, "c_detail": dc,
                                            "c_ms": round(float(r_lib["elapsed_ms"]), 4),
                                        })
                            except _CaseTimeout:
                                for qi in range(len(rows_qms), len(qms_items)):
                                    vf_flag, _, _, tag = qms_items[qi]
                                    rows_qms.append({
                                        "q": qi, "kind": "vf" if vf_flag else "ee", "tag": tag,
                                        "true_state": "judge_timeout",
                                        "c_verdict": "judge_timeout", "c_detail": f"judge exceeded {QUERY_BATCH_TIMEOUT_S}s batch budget",
                                    })
                        _append_jsonl(queries_ms_log, {
                            **prov, "split": split, "idx": idx,
                            "id_a": row["id_a"], "id_b": row["id_b"],
                            "motion": m, "sub_regime": sub_label,
                            "min_sep": 1e-3, "queries": rows_qms,
                        })
                        done_qms.add((idx, m))


_PROVENANCE_KEYS = (
    "commit",
    "library_commit",
    "harness_sha256",
    "driver_sha256",
    "judge_cpp_sha256",
    "library_dll_sha256",
)


def _dedup_jsonl(path, key_fn, allow_mixed_commits=False):
    by_key = {}
    if not os.path.exists(path):
        return [], {k: [] for k in _PROVENANCE_KEYS}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            by_key[key_fn(rec)] = rec
    rows = list(by_key.values())
    prov = {k: sorted({r[k] for r in rows if k in r and r[k]}) for k in _PROVENANCE_KEYS}
    if rows and not allow_mixed_commits:
        for k in _PROVENANCE_KEYS:
            missing = sum(1 for r in rows if not r.get(k))
            if missing:
                raise ValueError(
                    f"Missing or empty {k} provenance in {missing}/{len(rows)} rows; "
                    "rerun cleanly on a single commit or pass --allow-mixed-commits"
                )
            if len(prov[k]) > 1:
                raise ValueError(
                    f"Mixed {k} values detected in log ({prov[k]}); "
                    "rerun cleanly on a single commit or pass --allow-mixed-commits"
                )
    return rows, prov


def _fmt_prov_banner(prov):
    def _one(key, trunc=12):
        vals = prov.get(key) or []
        if not vals:
            return "none"
        return ",".join(v[:trunc] if trunc else v for v in vals)

    return (
        f"commit={_one('commit', 0)} lib={_one('library_commit', 12)} "
        f"harness={_one('harness_sha256')} driver={_one('driver_sha256')} "
        f"judge_cpp={_one('judge_cpp_sha256')} dll={_one('library_dll_sha256')}"
    )


def _fmt_rate_ci(k, n):
    lo, hi = wilson(k, n)
    pct = 100.0 * k / n if n else 0.0
    return f"{k}/{n} ({pct:5.1f}%, [{100*lo:4.1f}%, {100*hi:4.1f}%])"


def _fmt_times(ms_list):
    if not ms_list:
        return "n/a"
    med = st.median(ms_list)
    mx = max(ms_list)
    return f"med {med:.2f} ms, max {mx:.2f} ms"


def summarize_sweeps(path, label, allow_mixed_commits=False):
    rows, prov = _dedup_jsonl(path, lambda r: (r["idx"], r["motion"]), allow_mixed_commits=allow_mixed_commits)
    if not rows:
        print(f"\n=== {label}: no rows ===")
        return
    print(f"\n=== {label} (n={len(rows)}, {_fmt_prov_banner(prov)}) ===")
    if any(c.endswith("-dirty") for c in prov.get("commit", [])):
        print("  WARNING: dirty commit recorded in log!")

    known_sweep_verdicts = {
        "right", "missed_hit", "false_hit", "false_hit_within_g3",
        "wrong_toi", "refused", "timeout", "crash",
        "judge_timeout", "judge_crash", "judge_uncertain", "missing_input",
    }
    for mode, vkey, tkey in (
        ("MeshSweepCollision (conservative)", "conservative_verdict", "conservative_ms"),
        ("MeshSweepCollision (ExactCertification=true)", "exact_verdict", "exact_ms"),
    ):
        print(f"\n  -- {mode} --")
        groups = [("ALL", rows)]
        for m in sorted({r["motion"] for r in rows}):
            groups.append((m, [r for r in rows if r["motion"] == m]))
        for gname, grows in groups:
            cnt = Counter(r.get(vkey, "missing") for r in grows)
            n = len(grows)
            times = [r[tkey] for r in grows if isinstance(r.get(tkey), (int, float))]
            j_issues = cnt["judge_timeout"] + cnt["judge_crash"] + cnt["judge_uncertain"] + cnt["missing_input"]
            other = sum(v for k, v in cnt.items() if k not in known_sweep_verdicts)
            extra = (f" j_err={j_issues}" if j_issues else "") + (f" other={other}" if other else "")
            print(
                f"    {gname:24s} | right={_fmt_rate_ci(cnt['right'], n)} | "
                f"missed={cnt['missed_hit']} false={cnt['false_hit']} g3_fp={cnt['false_hit_within_g3']} "
                f"wrong_toi={cnt['wrong_toi']} ref={cnt['refused']} to={cnt['timeout']} cr={cnt['crash']}{extra} | "
                f"{_fmt_times(times)}"
            )
        # List every non-right, non-g3_fp anomaly explicitly
        bad = [r for r in rows if r.get(vkey) not in ("right", "false_hit_within_g3")]
        if bad:
            print(f"    ANOMALIES ({len(bad)}):")
            for r in bad[:30]:
                print(
                    f"      idx={r['idx']} ({r['id_a']},{r['id_b']}) {r['motion']}/{r.get('sub_regime')} "
                    f"verdict={r.get(vkey)} true={r.get('true_state')} t*={r.get('t_star')} "
                    f"detail={r.get(vkey.replace('_verdict', '_detail'))}"
                )

    # Separate static t=0 piercing report on start-contact / overlap motions
    st_rows = [r for r in rows if r["motion"] in ("start_touch_or_overlap", "start_in_contact")]
    if st_rows:
        print("\n  -- Static t=0 triangle-triangle piercing vs VF/EE contact --")
        for sub in sorted({r.get("sub_regime", "?") for r in st_rows}):
            sr = [r for r in st_rows if r.get("sub_regime") == sub]
            n = len(sr)
            pierce = sum(1 for r in sr if r.get("static_t0_piercing"))
            vf_hit = sum(1 for r in sr if r.get("true_state") == "hit")
            vf_t0 = sum(1 for r in sr if r.get("true_state") == "hit" and r.get("t_star") == 0.0)
            pierce_no_vfee = sum(1 for r in sr if r.get("static_t0_piercing") and r.get("true_state") == "miss")
            pierce_late_vfee = sum(
                1 for r in sr if r.get("static_t0_piercing") and r.get("true_state") == "hit" and (r.get("t_star") or 0.0) > 0.0
            )
            print(
                f"    {sub:18s} (n={n:2d}): static_t0_piercing={pierce}/{n}, "
                f"vf_ee_hit={vf_hit}/{n} (at t=0: {vf_t0}/{n}), "
                f"piercing_with_NO_vfee_hit={pierce_no_vfee}/{n}, piercing_with_late_vfee_t>0={pierce_late_vfee}/{n}"
            )


def summarize_queries(path, label, has_exact=True, allow_mixed_commits=False):
    rows, prov = _dedup_jsonl(path, lambda r: (r["idx"], r["motion"]), allow_mixed_commits=allow_mixed_commits)
    if not rows:
        print(f"\n=== {label}: no rows ===")
        return
    flat = []
    for r in rows:
        for q in r.get("queries", []):
            q_copy = dict(q)
            q_copy["idx"] = r["idx"]
            q_copy["id_a"] = r["id_a"]
            q_copy["id_b"] = r["id_b"]
            q_copy["motion"] = r["motion"]
            q_copy["sub_regime"] = r.get("sub_regime")
            flat.append(q_copy)
    print(f"\n=== {label} (queries={len(flat)}, batches={len(rows)}, {_fmt_prov_banner(prov)}) ===")
    if any(c.endswith("-dirty") for c in prov.get("commit", [])):
        print("  WARNING: dirty commit recorded in log!")
    known_query_verdicts = {
        "right", "missed_hit", "false_hit", "false_hit_within_g3",
        "wrong_toi", "refused", "timeout", "crash",
        "judge_timeout", "judge_crash", "judge_uncertain", "missing_input",
    }
    modes = [("ContinuousCollision", "c_verdict", "c_ms", "c_detail")]
    if has_exact:
        modes.append(("ExactContinuousCollision", "e_verdict", "e_ms", "e_detail"))
    for mname, vkey, tkey, dkey in modes:
        print(f"\n  -- {mname} --")
        groups = [("ALL", flat), ("VF", [q for q in flat if q["kind"] == "vf"]), ("EE", [q for q in flat if q["kind"] == "ee"])]
        for m in sorted({q["motion"] for q in flat}):
            groups.append((m, [q for q in flat if q["motion"] == m]))
        for gname, grows in groups:
            cnt = Counter(q.get(vkey, "missing") for q in grows)
            n = len(grows)
            times = [q[tkey] for q in grows if isinstance(q.get(tkey), (int, float))]
            j_issues = cnt["judge_timeout"] + cnt["judge_crash"] + cnt["missing_input"]
            other = sum(v for k, v in cnt.items() if k not in known_query_verdicts)
            extra = (f" j_err={j_issues}" if j_issues else "") + (f" other={other}" if other else "")
            print(
                f"    {gname:24s} | right={_fmt_rate_ci(cnt['right'], n)} | "
                f"missed={cnt['missed_hit']} false={cnt['false_hit']} g3_fp={cnt['false_hit_within_g3']} "
                f"wrong_toi={cnt['wrong_toi']} ref={cnt['refused']} to={cnt['timeout']} cr={cnt['crash']} "
                f"unc={cnt['judge_uncertain']}{extra} | "
                f"{_fmt_times(times)}"
            )
        bad = [q for q in flat if q.get(vkey) not in ("right", "false_hit_within_g3")]
        if bad:
            print(f"    ANOMALIES ({len(bad)}):")
            for q in bad[:20]:
                print(
                    f"      idx={q['idx']} ({q['id_a']},{q['id_b']}) {q['motion']} {q['tag']} "
                    f"verdict={q.get(vkey)} true={q.get('true_state')} detail={q.get(dkey)}"
                )


def cmd_summary(args):
    d = args.data_dir
    allow_mixed = getattr(args, "allow_mixed_commits", False)
    for split in args.splits:
        summarize_sweeps(
            os.path.join(d, f"sweeps_{split}.jsonl"),
            f"Sweeps ({split})",
            allow_mixed_commits=allow_mixed,
        )
        summarize_queries(
            os.path.join(d, f"queries_ms0_{split}.jsonl"),
            f"Direct Queries ms=0 ({split})",
            has_exact=True,
            allow_mixed_commits=allow_mixed,
        )
        if split != "stress":
            summarize_queries(
                os.path.join(d, f"queries_ms1e-3_{split}.jsonl"),
                f"Direct Queries ms=1e-3 ({split})",
                has_exact=False,
                allow_mixed_commits=allow_mixed,
            )


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Group B collision benchmark & independent exact judge (#3423)",
        allow_abbrev=False,
    )
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("selfcheck", help="Run mandatory 2-canary + 10-planted-error judge self-check", allow_abbrev=False)

    p_plan = sub.add_parser("plan", help="Generate deterministic pilot/main/stress Thingi10K pair list", allow_abbrev=False)
    p_plan.add_argument("--data-dir", required=True)

    p_fetch = sub.add_parser("fetch", help="Download Thingi10K meshes for a split", allow_abbrev=False)
    p_fetch.add_argument("--data-dir", required=True)
    p_fetch.add_argument("--split", choices=("pilot", "main", "stress"), required=True)
    p_fetch.add_argument("--cache-dir", default=None, help="Optional existing mesh cache directory to symlink from")

    p_run = sub.add_parser("run", help="Run sweeps and/or direct queries for a split", allow_abbrev=False)
    p_run.add_argument("--data-dir", required=True)
    p_run.add_argument("--split", choices=("pilot", "main", "stress"), required=True)
    p_run.add_argument("--sweeps-only", action="store_true")
    p_run.add_argument("--queries-only", action="store_true")
    p_run.add_argument("--limit", type=int, default=None)
    p_run.add_argument("--skip-selfcheck", action="store_true")
    p_run.add_argument("--allow-dirty", action="store_true", help="Permit running on an uncommitted git tree")
    p_run.add_argument("--verbose", action="store_true", default=True)

    p_sum = sub.add_parser("summary", help="Print verdict tables with 95%% Wilson intervals and timings", allow_abbrev=False)
    p_sum.add_argument("--data-dir", required=True)
    p_sum.add_argument("--splits", nargs="+", choices=("pilot", "main", "stress"), default=["pilot", "main", "stress"])
    p_sum.add_argument("--allow-mixed-commits", action="store_true", help="Allow summarizing logs with mixed commits/hashes")

    args = ap.parse_args(argv)
    if args.cmd == "selfcheck":
        run_selfcheck(verbose=True)
    elif args.cmd == "plan":
        cmd_plan(args)
    elif args.cmd == "fetch":
        cmd_fetch(args)
    elif args.cmd == "run":
        if args.sweeps_only and args.queries_only:
            ap.error("--sweeps-only and --queries-only are mutually exclusive")
        args.do_sweeps = not args.queries_only
        args.do_queries = not args.sweeps_only
        cmd_run(args)
    elif args.cmd == "summary":
        cmd_summary(args)


if __name__ == "__main__":
    main()
