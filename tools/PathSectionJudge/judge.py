#!/usr/bin/env python3
"""Standalone exact oracle and judge for geometry3Sharp PathSection (Issue #3923).

Uses ONLY Python 3 standard library and exact rational arithmetic
(fractions.Fraction converted losslessly from IEEE-754 binary64 floats).
Zero dependency on geometry3Sharp library code.

Tests every triangle of every mesh against every path segment from first
principles, enforcing every rule registered in Issue #3923:
  - exact Orient2d side classification (no tolerances)
  - Crossing, VerticalCrossing, EdgeInCurtain, TriangleInCurtain (including
    3-, 4-, and 5-gon convex clips and collinear 1D clips), VertexInCurtain,
    and PointTouch
  - canonical endpoint orientation and canonical path ordering
  - exact uncovered station gaps (with exact path-vertex merging rule)
  - explicit per-mesh and top-level statuses (nothing left out silently)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from fractions import Fraction
import json
import math
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

KIND_ORDER: Dict[str, int] = {
    "Crossing": 0,
    "VerticalCrossing": 1,
    "EdgeInCurtain": 2,
    "TriangleInCurtain": 3,
    "VertexInCurtain": 4,
    "PointTouch": 5,
}

POINT_KINDS = frozenset({"VertexInCurtain", "PointTouch"})
VALID_UP_AXES = frozenset({"Z", "Y", "X"})
VALID_TOP_STATUSES = frozenset(
    {"Ok", "PartialFailure", "InvalidInput", "NonFiniteCoordinate", "Cancelled"}
)
VALID_MESH_STATUSES = frozenset(
    {"Ok", "NoIntersection", "EmptyOrNullMesh", "NonFiniteCoordinate", "Cancelled"}
)

EPS_MACH = Fraction(1, 1 << 52)


def _parse_float(val: Any) -> float:
    """Parse a JSON number or string token ('NaN', 'Infinity', '-Infinity')."""
    if isinstance(val, bool):
        raise ValueError(f"Expected numeric value, got bool: {val!r}")
    if isinstance(val, (int, float)):
        return float(val)
    if isinstance(val, str):
        low = val.strip().lower()
        if low == "nan":
            return float("nan")
        if low in ("inf", "+inf", "infinity", "+infinity"):
            return float("inf")
        if low in ("-inf", "-infinity"):
            return float("-inf")
        return float(val)
    raise ValueError(f"Expected numeric value, got {type(val).__name__}: {val!r}")


def _to_fraction(x: float) -> Fraction:
    """Lossless conversion of a finite IEEE-754 double to exact Fraction."""
    if not math.isfinite(x):
        raise ValueError(f"Non-finite float cannot be converted to Fraction: {x!r}")
    return Fraction(x)


def _exact_sqrt_fraction(val: Fraction, bits: int = 256) -> Fraction:
    """Return a dyadic Fraction approximating sqrt(val) to at least `bits` bits.

    Works across the entire IEEE-754 double range (subnormals to 1e308) with
    zero overflow or underflow. Exact for perfect rational squares when the
    square root is a dyadic rational representable at the shifted grid.
    """
    if val < 0:
        raise ValueError(f"Cannot take sqrt of negative Fraction: {val}")
    if val == 0:
        return Fraction(0)
    n = val.numerator
    d = val.denominator
    # val = n / d is approximately 2^(2*k)
    k = (n.bit_length() - d.bit_length()) // 2
    m = bits - k
    shift = 2 * m
    if shift >= 0:
        scaled = (n << shift) // d
    else:
        scaled = n // (d << (-shift))
    r = math.isqrt(scaled)
    if m >= 0:
        return Fraction(r, 1 << m)
    return Fraction(r << (-m), 1)


def _hypot_invariant_double(dx: float, dy: float) -> float:
    """Overflow-, underflow-, and 2^k-scaling-invariant Euclidean norm."""
    ax = abs(dx)
    ay = abs(dy)
    m = ax if ax >= ay else ay
    if m == 0.0:
        return 0.0
    r = (ay if ax >= ay else ax) / m
    return m * math.sqrt(1.0 + r * r)


def _segment_length_double(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    if math.isinf(dx) or math.isinf(dy):
        dx = b[0] * 0.5 - a[0] * 0.5
        dy = b[1] * 0.5 - a[1] * 0.5
        return 2.0 * _hypot_invariant_double(dx, dy)
    return _hypot_invariant_double(dx, dy)


def _to_plan_height(
    v: Tuple[Fraction, Fraction, Fraction], up_axis: str
) -> Tuple[Fraction, Fraction, Fraction]:
    """Project (x, y, z) to right-handed plan-height (u, v, h) per TerrainUpAxis."""
    x, y, z = v
    if up_axis == "Z":
        return (x, y, z)
    if up_axis == "Y":
        return (z, x, y)
    if up_axis == "X":
        return (y, z, x)
    raise ValueError(f"Undefined UpAxis: {up_axis!r}")


def orient2d(
    a: Tuple[Fraction, Fraction],
    b: Tuple[Fraction, Fraction],
    c: Tuple[Fraction, Fraction],
) -> int:
    """Exact 2D orientation sign of (a, b, c) in {-1, 0, +1}."""
    det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    if det > 0:
        return 1
    if det < 0:
        return -1
    return 0


def _param_on_line(
    a: Tuple[Fraction, Fraction],
    b: Tuple[Fraction, Fraction],
    p: Tuple[Fraction, Fraction],
) -> Fraction:
    """Exact line parameter t such that p = a + t * (b - a), assuming p on line AB."""
    du = b[0] - a[0]
    dv = b[1] - a[1]
    if du != 0:
        return (p[0] - a[0]) / du
    if dv != 0:
        return (p[1] - a[1]) / dv
    raise ValueError("Zero-length segment passed to _param_on_line")


def _edge_plane_crossing(
    a: Tuple[Fraction, Fraction],
    b: Tuple[Fraction, Fraction],
    vp: Tuple[Fraction, Fraction, Fraction],
    vq: Tuple[Fraction, Fraction, Fraction],
) -> Tuple[Fraction, Fraction]:
    """Exact (t, h) where segment vp->vq strictly crosses vertical plane AB."""
    du = b[0] - a[0]
    dv = b[1] - a[1]
    dp = du * (vp[1] - a[1]) - dv * (vp[0] - a[0])
    dq = du * (vq[1] - a[1]) - dv * (vq[0] - a[0])
    if (dp > 0 and dq > 0) or (dp < 0 and dq < 0) or dp == 0 or dq == 0:
        raise ValueError("Edge does not strictly cross vertical plane AB")
    alpha = dp / (dp - dq)
    u = vp[0] + alpha * (vq[0] - vp[0])
    v = vp[1] + alpha * (vq[1] - vp[1])
    h = vp[2] + alpha * (vq[2] - vp[2])
    t = _param_on_line(a, b, (u, v))
    return (t, h)


def _clip_segment_to_unit_t(
    p0: Tuple[Fraction, Fraction], p1: Tuple[Fraction, Fraction]
) -> Optional[Tuple[Tuple[Fraction, Fraction], Tuple[Fraction, Fraction]]]:
    """Clip closed segment p0--p1 in (t, h)-space to strip 0 <= t <= 1.

    Returns canonically oriented ((t0, h0), (t1, h1)) with (t0, h0) <= (t1, h1),
    or None if empty.
    """
    t0, h0 = p0
    t1, h1 = p1
    if t0 == t1:
        if t0 < 0 or t0 > 1:
            return None
        if h0 <= h1:
            return ((t0, h0), (t1, h1))
        return ((t1, h1), (t0, h0))

    if t0 > t1:
        t0, h0, t1, h1 = t1, h1, t0, h0

    if t1 < 0 or t0 > 1:
        return None

    dt = t1 - t0
    dh = h1 - h0
    zero = Fraction(0)
    one = Fraction(1)

    if t0 < zero:
        ct0 = zero
        ch0 = h0 + (zero - t0) * dh / dt
    else:
        ct0, ch0 = t0, h0

    if t1 > one:
        ct1 = one
        ch1 = h0 + (one - t0) * dh / dt
    else:
        ct1, ch1 = t1, h1

    if ct0 == ct1:
        # Clipped to a single boundary point t = 0 or t = 1 (ch0 == ch1).
        return ((ct0, ch0), (ct0, ch0))
    return ((ct0, ch0), (ct1, ch1))


def _clip_polygon_halfplane_t_ge(
    poly: List[Tuple[Fraction, Fraction]], bound: Fraction
) -> List[Tuple[Fraction, Fraction]]:
    """Sutherland-Hodgman clip of polygon in (t, h) against t >= bound."""
    if not poly:
        return []
    out: List[Tuple[Fraction, Fraction]] = []
    n = len(poly)
    for i in range(n):
        cur = poly[i]
        nxt = poly[(i + 1) % n]
        cur_in = cur[0] >= bound
        nxt_in = nxt[0] >= bound
        if cur_in:
            out.append(cur)
        if cur_in != nxt_in:
            # Strict crossing of t == bound (cur[0] != nxt[0]).
            alpha = (bound - cur[0]) / (nxt[0] - cur[0])
            ch = cur[1] + alpha * (nxt[1] - cur[1])
            out.append((bound, ch))
    return _dedup_ring(out)


def _clip_polygon_halfplane_t_le(
    poly: List[Tuple[Fraction, Fraction]], bound: Fraction
) -> List[Tuple[Fraction, Fraction]]:
    """Sutherland-Hodgman clip of polygon in (t, h) against t <= bound."""
    if not poly:
        return []
    out: List[Tuple[Fraction, Fraction]] = []
    n = len(poly)
    for i in range(n):
        cur = poly[i]
        nxt = poly[(i + 1) % n]
        cur_in = cur[0] <= bound
        nxt_in = nxt[0] <= bound
        if cur_in:
            out.append(cur)
        if cur_in != nxt_in:
            alpha = (bound - cur[0]) / (nxt[0] - cur[0])
            ch = cur[1] + alpha * (nxt[1] - cur[1])
            out.append((bound, ch))
    return _dedup_ring(out)


def _dedup_ring(pts: List[Tuple[Fraction, Fraction]]) -> List[Tuple[Fraction, Fraction]]:
    """Remove consecutive duplicates (including wrap-around) and collinear interior vertices."""
    if not pts:
        return []
    dedup: List[Tuple[Fraction, Fraction]] = []
    for p in pts:
        if not dedup or p != dedup[-1]:
            dedup.append(p)
    if len(dedup) > 1 and dedup[-1] == dedup[0]:
        dedup.pop()
    if len(dedup) <= 2:
        return dedup

    # Remove any redundant collinear interior vertices on the convex boundary.
    changed = True
    while changed and len(dedup) >= 3:
        changed = False
        m = len(dedup)
        cleaned: List[Tuple[Fraction, Fraction]] = []
        for i in range(m):
            prev_p = dedup[(i - 1) % m]
            cur_p = dedup[i]
            next_p = dedup[(i + 1) % m]
            cross = (cur_p[0] - prev_p[0]) * (next_p[1] - cur_p[1]) - (
                cur_p[1] - prev_p[1]
            ) * (next_p[0] - cur_p[0])
            if cross == 0:
                changed = True
            else:
                cleaned.append(cur_p)
        if not cleaned:
            # All remaining vertices were mutually collinear; reduce to extreme endpoints.
            lo = min(dedup)
            hi = max(dedup)
            return [lo] if lo == hi else [lo, hi]
        dedup = cleaned
    return dedup


def _canonical_edge(
    p0: Tuple[Fraction, Fraction], p1: Tuple[Fraction, Fraction]
) -> Tuple[Tuple[Fraction, Fraction], Tuple[Fraction, Fraction]]:
    return (p0, p1) if p0 <= p1 else (p1, p0)


@dataclass(frozen=True)
class ExactSegment:
    path_segment_index: int
    triangle_id: int
    kind: str
    t0: Fraction
    h0: Fraction
    t1: Fraction
    h1: Fraction
    start_station: Fraction
    end_station: Fraction
    tri_height_scale: Fraction

    def sort_key(self) -> Tuple[Any, ...]:
        return (
            self.path_segment_index,
            self.t0,
            self.t1,
            self.h0,
            self.h1,
            KIND_ORDER[self.kind],
            self.triangle_id,
        )

    def to_candidate_dict(self) -> Dict[str, Any]:
        return {
            "path_segment_index": self.path_segment_index,
            "triangle_id": self.triangle_id,
            "kind": self.kind,
            "start_station": float(self.start_station),
            "start_height": float(self.h0),
            "end_station": float(self.end_station),
            "end_height": float(self.h1),
        }


@dataclass(frozen=True)
class ExactGap:
    start_station: Fraction
    end_station: Fraction

    def to_candidate_dict(self) -> Dict[str, Any]:
        return {
            "start_station": float(self.start_station),
            "end_station": float(self.end_station),
        }


@dataclass(frozen=True)
class ExactMeshResult:
    mesh_index: int
    status: str
    message: str
    segments: Tuple[ExactSegment, ...]
    gaps: Tuple[ExactGap, ...]

    def to_candidate_dict(self) -> Dict[str, Any]:
        return {
            "mesh_index": self.mesh_index,
            "status": self.status,
            "segments": [s.to_candidate_dict() for s in self.segments],
            "gaps": [g.to_candidate_dict() for g in self.gaps],
        }


@dataclass(frozen=True)
class ExactSceneResult:
    status: str
    message: str
    total_length: Fraction
    num_path_segments: int
    results: Tuple[ExactMeshResult, ...]

    def to_candidate_dict(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "total_length": float(self.total_length),
            "results": [r.to_candidate_dict() for r in self.results],
        }


def _intersect_triangle_with_panel(
    tid: int,
    v0: Tuple[Fraction, Fraction, Fraction],
    v1: Tuple[Fraction, Fraction, Fraction],
    v2: Tuple[Fraction, Fraction, Fraction],
    k: int,
    a: Tuple[Fraction, Fraction],
    b: Tuple[Fraction, Fraction],
    seg_start: Fraction,
    seg_len: Fraction,
    seg_end: Fraction,
) -> List[ExactSegment]:
    """Exact intersection of one 3D triangle (in (u, v, h)) with curtain panel k."""
    verts = (v0, v1, v2)
    h_scale = max(abs(v0[2]), abs(v1[2]), abs(v2[2]))

    def make_seg(
        kind: str, p0: Tuple[Fraction, Fraction], p1: Tuple[Fraction, Fraction]
    ) -> ExactSegment:
        c0, c1 = _canonical_edge(p0, p1)
        st0 = (
            seg_start
            if c0[0] == 0
            else (seg_end if c0[0] == 1 else seg_start + c0[0] * seg_len)
        )
        st1 = (
            seg_start
            if c1[0] == 0
            else (seg_end if c1[0] == 1 else seg_start + c1[0] * seg_len)
        )
        return ExactSegment(
            path_segment_index=k,
            triangle_id=tid,
            kind=kind,
            t0=c0[0],
            h0=c0[1],
            t1=c1[0],
            h1=c1[1],
            start_station=st0,
            end_station=st1,
            tri_height_scale=h_scale,
        )

    signs = [
        orient2d(a, b, (v0[0], v0[1])),
        orient2d(a, b, (v1[0], v1[1])),
        orient2d(a, b, (v2[0], v2[1])),
    ]
    zeros = [i for i, s in enumerate(signs) if s == 0]
    pos = [i for i, s in enumerate(signs) if s > 0]
    neg = [i for i, s in enumerate(signs) if s < 0]

    # Case 0: strictly on one side
    if not zeros and (not pos or not neg):
        return []

    # Case 1: transverse crossing (strictly on both sides)
    if pos and neg:
        if len(zeros) == 0:
            # 2 on one side, 1 on the other -> 2 strictly crossing edges
            alone = pos[0] if len(pos) == 1 else neg[0]
            others = neg if len(pos) == 1 else pos
            qa = _edge_plane_crossing(a, b, verts[alone], verts[others[0]])
            qb = _edge_plane_crossing(a, b, verts[alone], verts[others[1]])
        else:
            # (0, +1, -1): 1 vertex on plane, opposite edge strictly crosses
            zi = zeros[0]
            zv = verts[zi]
            qa = (_param_on_line(a, b, (zv[0], zv[1])), zv[2])
            qb = _edge_plane_crossing(a, b, verts[pos[0]], verts[neg[0]])

        clipped = _clip_segment_to_unit_t(qa, qb)
        if clipped is None:
            return []
        c0, c1 = clipped
        if c0[0] < c1[0]:
            return [make_seg("Crossing", c0, c1)]
        if c0[1] < c1[1]:
            return [make_seg("VerticalCrossing", c0, c1)]
        return [make_seg("PointTouch", c0, c1)]

    # Case 2: exactly 1 vertex in curtain, other 2 strictly on same side
    if len(zeros) == 1:
        zv = verts[zeros[0]]
        t0 = _param_on_line(a, b, (zv[0], zv[1]))
        if t0 < 0 or t0 > 1:
            return []
        pt = (t0, zv[2])
        return [make_seg("VertexInCurtain", pt, pt)]

    # Case 3: exactly 2 vertices in curtain, 3rd strictly off plane
    if len(zeros) == 2:
        va = verts[zeros[0]]
        vb = verts[zeros[1]]
        pa = (_param_on_line(a, b, (va[0], va[1])), va[2])
        pb = (_param_on_line(a, b, (vb[0], vb[1])), vb[2])
        clipped = _clip_segment_to_unit_t(pa, pb)
        if clipped is None:
            return []
        c0, c1 = clipped
        if c0 == c1:
            return [make_seg("PointTouch", c0, c1)]
        return [make_seg("EdgeInCurtain", c0, c1)]

    # Case 4: all 3 vertices in curtain (whole triangle coplanar with vertical plane)
    p0 = (_param_on_line(a, b, (v0[0], v0[1])), v0[2])
    p1 = (_param_on_line(a, b, (v1[0], v1[1])), v1[2])
    p2 = (_param_on_line(a, b, (v2[0], v2[1])), v2[2])

    twice_area = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0])
    if twice_area == 0:
        # Degenerate collinear or coincident coplanar triangle -> convex hull is a segment
        lo = min(p0, p1, p2)
        hi = max(p0, p1, p2)
        clipped = _clip_segment_to_unit_t(lo, hi)
        if clipped is None:
            return []
        c0, c1 = clipped
        if c0 == c1:
            return [make_seg("PointTouch", c0, c1)]
        return [make_seg("TriangleInCurtain", c0, c1)]

    poly = [p0, p1, p2] if twice_area > 0 else [p0, p2, p1]
    poly = _clip_polygon_halfplane_t_ge(poly, Fraction(0))
    poly = _clip_polygon_halfplane_t_le(poly, Fraction(1))

    if len(poly) == 0:
        return []
    if len(poly) == 1:
        return [make_seg("PointTouch", poly[0], poly[0])]
    if len(poly) == 2:
        return [make_seg("TriangleInCurtain", poly[0], poly[1])]

    # Positive-area clipped convex polygon (3, 4, or 5 vertices)
    out: List[ExactSegment] = []
    m = len(poly)
    for i in range(m):
        out.append(make_seg("TriangleInCurtain", poly[i], poly[(i + 1) % m]))
    return out


def _compute_panel_gaps(
    panel_segs: Sequence[ExactSegment],
    seg_start: Fraction,
    seg_len: Fraction,
    seg_end: Fraction,
) -> Tuple[List[ExactGap], bool, bool]:
    """Return (panel_gaps, start_covered, end_covered) using exact rational t in [0, 1]."""
    zero = Fraction(0)
    one = Fraction(1)
    if not panel_segs:
        return ([ExactGap(seg_start, seg_end)], False, False)

    intervals = sorted((s.t0, s.t1) for s in panel_segs)
    merged: List[Tuple[Fraction, Fraction]] = []
    cur_lo, cur_hi = intervals[0]
    for lo, hi in intervals[1:]:
        if lo <= cur_hi:
            if hi > cur_hi:
                cur_hi = hi
        else:
            merged.append((cur_lo, cur_hi))
            cur_lo, cur_hi = lo, hi
    merged.append((cur_lo, cur_hi))

    start_covered = merged[0][0] == zero
    end_covered = merged[-1][1] == one

    def t_to_station(t: Fraction) -> Fraction:
        if t == zero:
            return seg_start
        if t == one:
            return seg_end
        return seg_start + t * seg_len

    gaps: List[ExactGap] = []
    if merged[0][0] > zero:
        gaps.append(ExactGap(seg_start, t_to_station(merged[0][0])))
    for i in range(len(merged) - 1):
        a_gap = merged[i][1]
        b_gap = merged[i + 1][0]
        if a_gap < b_gap:
            gaps.append(ExactGap(t_to_station(a_gap), t_to_station(b_gap)))
    if merged[-1][1] < one:
        gaps.append(ExactGap(t_to_station(merged[-1][1]), seg_end))

    return (gaps, start_covered, end_covered)


def solve_exact(scene: Dict[str, Any]) -> ExactSceneResult:
    """Compute the exact oracle PathSection result for a scene (brute-force)."""
    up_axis = scene.get("up_axis", "Z")
    if up_axis not in VALID_UP_AXES:
        return ExactSceneResult(
            status="InvalidInput",
            message=f"undefined UpAxis: {up_axis!r}",
            total_length=Fraction(0),
            num_path_segments=0,
            results=(),
        )

    meshes = scene.get("meshes")
    if meshes is None or not isinstance(meshes, list) or len(meshes) == 0:
        return ExactSceneResult(
            status="InvalidInput",
            message="Meshes must be a non-empty list",
            total_length=Fraction(0),
            num_path_segments=0,
            results=(),
        )

    raw_path = scene.get("path")
    if raw_path is None or not isinstance(raw_path, list) or len(raw_path) < 2:
        return ExactSceneResult(
            status="InvalidInput",
            message="Path must contain at least 2 points",
            total_length=Fraction(0),
            num_path_segments=0,
            results=(),
        )

    path_dbl: List[Tuple[float, float]] = []
    path_frac: List[Tuple[Fraction, Fraction]] = []
    for i, pt in enumerate(raw_path):
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            return ExactSceneResult(
                status="InvalidInput",
                message=f"Path point {i} must be a 2-element coordinate pair",
                total_length=Fraction(0),
                num_path_segments=0,
                results=(),
            )
        px = _parse_float(pt[0])
        py = _parse_float(pt[1])
        if not math.isfinite(px) or not math.isfinite(py):
            return ExactSceneResult(
                status="NonFiniteCoordinate",
                message=f"Path point {i} has a non-finite coordinate",
                total_length=Fraction(0),
                num_path_segments=0,
                results=(),
            )
        path_dbl.append((px, py))
        path_frac.append((_to_fraction(px), _to_fraction(py)))

    num_segs = len(path_frac) - 1
    seg_starts: List[Fraction] = []
    seg_lens: List[Fraction] = []
    seg_ends: List[Fraction] = []
    cum_frac = Fraction(0)
    cum_dbl = 0.0
    for k in range(num_segs):
        a_f, b_f = path_frac[k], path_frac[k + 1]
        if a_f == b_f:
            return ExactSceneResult(
                status="InvalidInput",
                message=f"Path segment {k} has zero length (duplicate consecutive vertices)",
                total_length=Fraction(0),
                num_path_segments=0,
                results=(),
            )
        seg_len_dbl = _segment_length_double(path_dbl[k], path_dbl[k + 1])
        if not math.isfinite(seg_len_dbl) or not math.isfinite(cum_dbl + seg_len_dbl):
            return ExactSceneResult(
                status="NonFiniteCoordinate",
                message="cumulative path station overflows finite double",
                total_length=Fraction(0),
                num_path_segments=0,
                results=(),
            )
        du = b_f[0] - a_f[0]
        dv = b_f[1] - a_f[1]
        len_exact = _exact_sqrt_fraction(du * du + dv * dv)
        seg_starts.append(cum_frac)
        seg_lens.append(len_exact)
        cum_frac = cum_frac + len_exact
        seg_ends.append(cum_frac)
        cum_dbl = cum_dbl + seg_len_dbl

    total_length = cum_frac

    mesh_results: List[ExactMeshResult] = []
    any_mesh_error = False

    for mi, mesh in enumerate(meshes):
        if mesh is None:
            any_mesh_error = True
            mesh_results.append(
                ExactMeshResult(
                    mesh_index=mi,
                    status="EmptyOrNullMesh",
                    message=f"mesh {mi} is null",
                    segments=(),
                    gaps=(),
                )
            )
            continue

        raw_verts = mesh.get("vertices") or []
        raw_tris = mesh.get("triangles") or []
        if len(raw_tris) == 0:
            any_mesh_error = True
            mesh_results.append(
                ExactMeshResult(
                    mesh_index=mi,
                    status="EmptyOrNullMesh",
                    message=f"mesh {mi} has no triangles",
                    segments=(),
                    gaps=(),
                )
            )
            continue

        # Validate all vertices referenced by triangles (matches TerrainProfile & spec).
        used_vids = set()
        parsed_tris: List[Tuple[int, int, int, int]] = []
        for idx, t in enumerate(raw_tris):
            if isinstance(t, dict):
                tid = int(t["id"])
                a_id, b_id, c_id = (int(t["verts"][0]), int(t["verts"][1]), int(t["verts"][2]))
            else:
                tid = idx
                a_id, b_id, c_id = (int(t[0]), int(t[1]), int(t[2]))
            parsed_tris.append((tid, a_id, b_id, c_id))
            used_vids.add(a_id)
            used_vids.add(b_id)
            used_vids.add(c_id)

        verts_uvh: Dict[int, Tuple[Fraction, Fraction, Fraction]] = {}
        non_finite_vid: Optional[int] = None
        for vid in sorted(used_vids):
            rv = raw_verts[vid]
            vx = _parse_float(rv[0])
            vy = _parse_float(rv[1])
            vz = _parse_float(rv[2])
            if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz)):
                non_finite_vid = vid
                break
            verts_uvh[vid] = _to_plan_height(
                (_to_fraction(vx), _to_fraction(vy), _to_fraction(vz)), up_axis
            )

        if non_finite_vid is not None:
            any_mesh_error = True
            mesh_results.append(
                ExactMeshResult(
                    mesh_index=mi,
                    status="NonFiniteCoordinate",
                    message=f"mesh {mi} vertex {non_finite_vid} has a non-finite coordinate",
                    segments=(),
                    gaps=(),
                )
            )
            continue

        all_segments: List[ExactSegment] = []
        all_gaps: List[ExactGap] = []
        prev_end_covered = True  # no merge before segment 0

        for k in range(num_segs):
            a_f = path_frac[k]
            b_f = path_frac[k + 1]
            panel_segs: List[ExactSegment] = []
            for tid, a_id, b_id, c_id in parsed_tris:
                hits = _intersect_triangle_with_panel(
                    tid,
                    verts_uvh[a_id],
                    verts_uvh[b_id],
                    verts_uvh[c_id],
                    k,
                    a_f,
                    b_f,
                    seg_starts[k],
                    seg_lens[k],
                    seg_ends[k],
                )
                if hits:
                    panel_segs.extend(hits)

            panel_segs.sort(key=lambda s: s.sort_key())
            all_segments.extend(panel_segs)

            panel_gaps, start_covered, end_covered = _compute_panel_gaps(
                panel_segs, seg_starts[k], seg_lens[k], seg_ends[k]
            )
            for g in panel_gaps:
                if (
                    all_gaps
                    and all_gaps[-1].end_station == g.start_station
                    and not prev_end_covered
                    and not start_covered
                ):
                    all_gaps[-1] = ExactGap(all_gaps[-1].start_station, g.end_station)
                else:
                    all_gaps.append(g)
                # Only the very first gap of panel k touches the join at seg_starts[k].
                start_covered = True
            prev_end_covered = end_covered

        mesh_status = "Ok" if all_segments else "NoIntersection"
        mesh_results.append(
            ExactMeshResult(
                mesh_index=mi,
                status=mesh_status,
                message="",
                segments=tuple(all_segments),
                gaps=tuple(all_gaps),
            )
        )

    top_status = "PartialFailure" if any_mesh_error else "Ok"
    return ExactSceneResult(
        status=top_status,
        message="" if not any_mesh_error else "one or more meshes failed validation",
        total_length=total_length,
        num_path_segments=num_segs,
        results=tuple(mesh_results),
    )


def _try_parse_float(val: Any) -> Optional[float]:
    try:
        return _parse_float(val)
    except (ValueError, TypeError):
        return None


def verify_candidate(scene: Dict[str, Any], candidate: Dict[str, Any]) -> List[str]:
    """Compare a candidate PathSection output against the exact brute-force oracle.

    Returns a list of violation descriptions. Empty list means PASS (0 violations).
    """
    oracle = solve_exact(scene)
    violations: List[str] = []

    cand_status = candidate.get("status")
    if cand_status not in VALID_TOP_STATUSES:
        violations.append(f"top status invalid: {cand_status!r}")
        return violations
    if cand_status != oracle.status:
        violations.append(
            f"top status mismatch: expected {oracle.status!r}, got {cand_status!r}"
        )
        return violations

    # On global failure, results must be empty and total_length must be 0.
    if oracle.status in ("InvalidInput", "NonFiniteCoordinate", "Cancelled"):
        cand_results = candidate.get("results", [])
        if cand_results:
            violations.append(
                f"global failure {oracle.status!r} must have empty results, got {len(cand_results)}"
            )
        cand_len = _try_parse_float(candidate.get("total_length", 0.0))
        if cand_len is None or cand_len != 0.0:
            violations.append(
                f"global failure {oracle.status!r} must have total_length 0.0, got {candidate.get('total_length')!r}"
            )
        return violations

    station_tol = Fraction(64 * (oracle.num_path_segments + 2)) * EPS_MACH * oracle.total_length

    cand_total_len = _try_parse_float(candidate.get("total_length"))
    if cand_total_len is None or not math.isfinite(cand_total_len):
        violations.append(f"total_length is missing or non-finite: {candidate.get('total_length')!r}")
    else:
        err = abs(_to_fraction(cand_total_len) - oracle.total_length)
        if err > station_tol:
            violations.append(
                f"total_length error {float(err):.3e} exceeds bound {float(station_tol):.3e} "
                f"(expected {float(oracle.total_length)!r}, got {cand_total_len!r})"
            )

    cand_results = candidate.get("results")
    if not isinstance(cand_results, list):
        violations.append("candidate 'results' is missing or not a list")
        return violations
    if len(cand_results) != len(oracle.results):
        violations.append(
            f"mesh result count mismatch: expected {len(oracle.results)}, got {len(cand_results)}"
        )
        return violations

    for mi, (exp_m, got_m) in enumerate(zip(oracle.results, cand_results)):
        prefix = f"mesh[{mi}]"
        if not isinstance(got_m, dict):
            violations.append(f"{prefix}: entry is not an object")
            continue
        if got_m.get("mesh_index") != mi:
            violations.append(
                f"{prefix}: mesh_index mismatch: expected {mi}, got {got_m.get('mesh_index')!r}"
            )

        got_status = got_m.get("status")
        if got_status not in VALID_MESH_STATUSES:
            violations.append(f"{prefix}: invalid mesh status {got_status!r}")
            continue
        if got_status != exp_m.status:
            violations.append(
                f"{prefix}: status mismatch: expected {exp_m.status!r}, got {got_status!r}"
            )
            continue

        got_segs = got_m.get("segments")
        got_gaps = got_m.get("gaps")
        if not isinstance(got_segs, list) or not isinstance(got_gaps, list):
            violations.append(f"{prefix}: segments or gaps missing / not a list")
            continue

        if exp_m.status in ("EmptyOrNullMesh", "NonFiniteCoordinate", "Cancelled"):
            if len(got_segs) != 0:
                violations.append(
                    f"{prefix}: error status {exp_m.status!r} must emit 0 segments, got {len(got_segs)}"
                )
            if len(got_gaps) != 0:
                violations.append(
                    f"{prefix}: error status {exp_m.status!r} must emit 0 gaps, got {len(got_gaps)}"
                )
            continue

        # 1. Check segment count and per-segment invariants + exact 1-to-1 match.
        if len(got_segs) != len(exp_m.segments):
            violations.append(
                f"{prefix}: segment count mismatch: expected {len(exp_m.segments)}, got {len(got_segs)}"
            )
            exp_ids = [(s.path_segment_index, s.triangle_id, s.kind) for s in exp_m.segments]
            got_ids = [
                (g.get("path_segment_index"), g.get("triangle_id"), g.get("kind"))
                if isinstance(g, dict)
                else None
                for g in got_segs
            ]
            violations.append(f"{prefix}: expected keys={exp_ids[:10]}, got keys={got_ids[:10]}")
        else:
            prev_seg_idx = -1
            prev_start_st = -math.inf
            shared: Dict[Any, str] = {}
            for si, (es, gs) in enumerate(zip(exp_m.segments, got_segs)):
                sp = f"{prefix}.seg[{si}]"
                if not isinstance(gs, dict):
                    violations.append(f"{sp}: entry is not an object")
                    continue
                g_k = gs.get("path_segment_index")
                g_tid = gs.get("triangle_id")
                g_kind = gs.get("kind")
                if g_k != es.path_segment_index:
                    violations.append(
                        f"{sp}: path_segment_index mismatch: expected {es.path_segment_index}, got {g_k!r}"
                    )
                if g_tid != es.triangle_id:
                    violations.append(
                        f"{sp}: triangle_id mismatch: expected {es.triangle_id}, got {g_tid!r}"
                    )
                if g_kind != es.kind:
                    violations.append(
                        f"{sp}: kind mismatch: expected {es.kind!r}, got {g_kind!r}"
                    )

                s0 = _try_parse_float(gs.get("start_station"))
                h0 = _try_parse_float(gs.get("start_height"))
                s1 = _try_parse_float(gs.get("end_station"))
                h1 = _try_parse_float(gs.get("end_height"))
                if any(x is None or not math.isfinite(x) for x in (s0, h0, s1, h1)):
                    violations.append(f"{sp}: missing or non-finite coordinate in {(s0, h0, s1, h1)!r}")
                    continue
                assert s0 is not None and h0 is not None and s1 is not None and h1 is not None

                # Canonical endpoint orientation checks.
                if s1 < s0:
                    violations.append(
                        f"{sp}: reversed stations: start_station={s0!r} > end_station={s1!r}"
                    )
                if es.t0 == es.t1:
                    if s0 != s1:
                        violations.append(
                            f"{sp}: kind {es.kind!r} requires start_station == end_station, got {s0!r} != {s1!r}"
                        )
                    if h1 < h0:
                        violations.append(
                            f"{sp}: reversed heights on vertical/point segment: {h0!r} > {h1!r}"
                        )
                if es.kind in POINT_KINDS and (s0 != s1 or h0 != h1):
                    violations.append(
                        f"{sp}: point contact {es.kind!r} must have identical start and end, got ({s0},{h0})->({s1},{h1})"
                    )

                # Monotonic path order in rounded StartStation.
                if g_k == prev_seg_idx and s0 < prev_start_st:
                    violations.append(
                        f"{sp}: out of path order within segment {g_k}: {s0!r} < prev {prev_start_st!r}"
                    )
                prev_seg_idx = g_k if isinstance(g_k, int) else prev_seg_idx
                prev_start_st = s0

                # Points with exactly the same value must have bit-identical doubles.
                for st, h, sv, hv in ((es.start_station, es.h0, s0, h0), (es.end_station, es.h1, s1, h1)):
                    for key, val in ((st, sv), ((st, h), hv)):
                        first = shared.setdefault(key, val.hex())
                        if first != val.hex():
                            violations.append(
                                f"{sp}: a shared point has two numbers: {float.fromhex(first)!r} and {val!r}"
                            )

                # Tight exact numeric bounds for station and height.
                s0_tol = Fraction(0) if es.start_station == 0 else station_tol
                s1_tol = Fraction(0) if es.end_station == 0 else station_tol
                e_s0 = abs(_to_fraction(s0) - es.start_station)
                e_s1 = abs(_to_fraction(s1) - es.end_station)
                if e_s0 > s0_tol:
                    violations.append(
                        f"{sp}: start_station error {float(e_s0):.3e} > {float(s0_tol):.3e} "
                        f"(expected {float(es.start_station)!r}, got {s0!r})"
                    )
                if e_s1 > s1_tol:
                    violations.append(
                        f"{sp}: end_station error {float(e_s1):.3e} > {float(s1_tol):.3e} "
                        f"(expected {float(es.end_station)!r}, got {s1!r})"
                    )

                h_tol = (
                    Fraction(0)
                    if es.tri_height_scale == 0
                    # A subnormal result cannot be closer than one step of the grid.
                    else max(Fraction(64) * EPS_MACH * es.tri_height_scale, Fraction(1, 1 << 1074))
                )
                e_h0 = abs(_to_fraction(h0) - es.h0)
                e_h1 = abs(_to_fraction(h1) - es.h1)
                if e_h0 > h_tol:
                    violations.append(
                        f"{sp}: start_height error {float(e_h0):.3e} > {float(h_tol):.3e} "
                        f"(expected {float(es.h0)!r}, got {h0!r})"
                    )
                if e_h1 > h_tol:
                    violations.append(
                        f"{sp}: end_height error {float(e_h1):.3e} > {float(h_tol):.3e} "
                        f"(expected {float(es.h1)!r}, got {h1!r})"
                    )

        # 2. Check gaps count, monotonicity, and exact station bounds.
        if len(got_gaps) != len(exp_m.gaps):
            violations.append(
                f"{prefix}: gap count mismatch: expected {len(exp_m.gaps)}, got {len(got_gaps)}"
            )
        else:
            prev_gap_end = -math.inf
            for gi, (eg, gg) in enumerate(zip(exp_m.gaps, got_gaps)):
                gp = f"{prefix}.gap[{gi}]"
                if not isinstance(gg, dict):
                    violations.append(f"{gp}: entry is not an object")
                    continue
                gs0 = _try_parse_float(gg.get("start_station"))
                gs1 = _try_parse_float(gg.get("end_station"))
                if gs0 is None or gs1 is None or not (math.isfinite(gs0) and math.isfinite(gs1)):
                    violations.append(f"{gp}: missing or non-finite gap bounds ({gs0!r}, {gs1!r})")
                    continue
                if gs1 < gs0:
                    violations.append(f"{gp}: reversed gap: {gs0!r} > {gs1!r}")
                if gs0 < prev_gap_end:
                    violations.append(
                        f"{gp}: overlapping or unsorted gaps: {gs0!r} < prev end {prev_gap_end!r}"
                    )
                prev_gap_end = gs1

                g0_tol = Fraction(0) if eg.start_station == 0 else station_tol
                g1_tol = Fraction(0) if eg.end_station == 0 else station_tol
                e_g0 = abs(_to_fraction(gs0) - eg.start_station)
                e_g1 = abs(_to_fraction(gs1) - eg.end_station)
                if e_g0 > g0_tol:
                    violations.append(
                        f"{gp}: start_station error {float(e_g0):.3e} > {float(g0_tol):.3e} "
                        f"(expected {float(eg.start_station)!r}, got {gs0!r})"
                    )
                if e_g1 > g1_tol:
                    violations.append(
                        f"{gp}: end_station error {float(e_g1):.3e} > {float(g1_tol):.3e} "
                        f"(expected {float(eg.end_station)!r}, got {gs1!r})"
                    )

        if exp_m.status == "NoIntersection" and len(got_gaps) == 1 and isinstance(got_gaps[0], dict):
            g0_val = _try_parse_float(got_gaps[0].get("start_station"))
            if g0_val != 0.0:
                violations.append(f"{prefix}: NoIntersection gap must start at 0.0")

    return violations


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Standalone exact oracle and judge for PathSection (Issue #3923)."
    )
    parser.add_argument("--input", required=True, help="Path to scene JSON file.")
    parser.add_argument(
        "--candidate",
        help="Path to candidate output JSON file to verify against the exact oracle.",
    )
    parser.add_argument(
        "--solve",
        action="store_true",
        help="Emit the exact oracle output JSON to stdout.",
    )
    args = parser.parse_args(argv)

    with open(args.input, "r", encoding="utf-8") as f:
        scene = json.load(f)

    if args.solve:
        res = solve_exact(scene)
        json.dump(res.to_candidate_dict(), sys.stdout, indent=2)
        sys.stdout.write("\n")
        return 0

    if not args.candidate:
        parser.error("Specify either --solve or --candidate <file>.")

    with open(args.candidate, "r", encoding="utf-8") as f:
        candidate = json.load(f)

    violations = verify_candidate(scene, candidate)
    if violations:
        for v in violations:
            sys.stderr.write(f"VIOLATION: {v}\n")
        return 1
    sys.stdout.write("PASS (0 violations)\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
