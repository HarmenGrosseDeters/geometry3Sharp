#!/usr/bin/env python3
"""Self-test and planted-error rejection suite for tools/PathSectionJudge/judge.py.

Verifies:
  1. Hand-computed closed-form exact results for every geometric case and
     degeneracy registered in Issue #3923 (Crossing, VerticalCrossing,
     EdgeInCurtain, TriangleInCurtain 3/4/5-gon & collinear, VertexInCurtain,
     PointTouch, gaps, bends, self-crossings, sparse triangle IDs, UTM,
     2^k scaling invariance, UpAxis X/Y/Z, and multi-mesh statuses).
  2. Canary acceptance (0 violations on exact output).
  3. 100% rejection of 22 distinct planted error classes (including subtle
     1e-11 coordinate drift, MeshIsoCurves-style dropped vertex/edge/coplanar
     contacts, swapped path order, gap merge bugs, and silent mesh omissions).
  4. CLI round-trip (--solve and --candidate exit codes).
"""

from __future__ import annotations

import copy
from fractions import Fraction
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge  # noqa: E402


def _make_box_mesh(
    x0: float, y0: float, z0: float, x1: float, y1: float, z1: float, id_offset: int = 0
):
    """Closed axis-aligned box (8 vertices, 12 triangles)."""
    verts = [
        [x0, y0, z0],  # 0
        [x1, y0, z0],  # 1
        [x1, y1, z0],  # 2
        [x0, y1, z0],  # 3
        [x0, y0, z1],  # 4
        [x1, y0, z1],  # 5
        [x1, y1, z1],  # 6
        [x0, y1, z1],  # 7
    ]
    raw_tris = [
        # bottom (z0)
        (0, 2, 1),
        (0, 3, 2),
        # top (z1)
        (4, 5, 6),
        (4, 6, 7),
        # front (y0)
        (0, 1, 5),
        (0, 5, 4),
        # back (y1)
        (2, 3, 7),
        (2, 7, 6),
        # left (x0)
        (0, 4, 7),
        (0, 7, 3),
        # right (x1)
        (1, 2, 6),
        (1, 6, 5),
    ]
    tris = [{"id": id_offset + i, "verts": list(t)} for i, t in enumerate(raw_tris)]
    return {"vertices": verts, "triangles": tris}


def _scale_scene(scene: dict, factor: float) -> dict:
    """Uniformly scale all finite path and mesh coordinates by factor."""
    out = copy.deepcopy(scene)
    out["path"] = [[p[0] * factor, p[1] * factor] for p in out["path"]]
    for m in out["meshes"]:
        if m is None:
            continue
        for v in m["vertices"]:
            if all(isinstance(c, (int, float)) and math.isfinite(c) for c in v):
                v[0] *= factor
                v[1] *= factor
                v[2] *= factor
    return out


def _build_rich_canary_scene() -> dict:
    """Multi-mesh scene exercising every segment kind, gap rule, and mesh status."""
    # Mesh 0: combined terrain + vertical wall + vertex graze + shared edge + 5-gon coplanar wall + bend touch
    verts0 = [
        # Crossing triangle (tid=10): spans x in [1, 3], y in [-1, 1], h = x
        [1.0, -1.0, 1.0],   # 0
        [3.0, -1.0, 3.0],   # 1
        [2.0, 1.0, 2.0],    # 2
        # Vertical wall crossing transversely at x=4, h in [0, 5] (tid=20)
        [4.0, -1.0, 0.0],   # 3
        [4.0, 1.0, 0.0],    # 4
        [4.0, 1.0, 5.0],    # 5
        # Isolated VertexInCurtain at x=5, y=0, h=7 (tid=30)
        [5.0, 0.0, 7.0],    # 6
        [4.5, 2.0, 7.0],    # 7
        [5.5, 2.0, 7.0],    # 8
        # Shared EdgeInCurtain along y=0, x in [6, 8], h from 1 to 3 (tid=40 on +y, tid=41 on -y)
        [6.0, 0.0, 1.0],    # 9
        [8.0, 0.0, 3.0],    # 10
        [7.0, 1.0, 2.0],    # 11
        [7.0, -1.0, 2.0],   # 12
        # Coplanar vertical triangle on segment 1 (x=10, y in [0, 2]) yielding a 5-gon clip!
        # Along segment 1: A=(10,0), B=(10,2) -> t = y / 2.
        # Vertices in (t, h): (-1, 0) -> y=-2; (2, 0) -> y=4; (0.5, 6) -> y=1.
        [10.0, -2.0, 0.0],  # 13
        [10.0, 4.0, 0.0],   # 14
        [10.0, 1.0, 6.0],   # 15
        # PointTouch at segment 0 start x=0, y=0, h=9 (edge in curtain from x=-2 to x=0, tid=60)
        [-2.0, 0.0, 5.0],   # 16
        [0.0, 0.0, 9.0],    # 17
        [-1.0, 1.0, 7.0],   # 18
    ]
    tris0 = [
        {"id": 10, "verts": [0, 1, 2]},
        {"id": 20, "verts": [3, 4, 5]},
        {"id": 30, "verts": [6, 7, 8]},
        {"id": 40, "verts": [9, 10, 11]},
        {"id": 41, "verts": [9, 12, 10]},
        {"id": 50, "verts": [13, 14, 15]},
        {"id": 60, "verts": [16, 17, 18]},
    ]
    mesh0 = {"vertices": verts0, "triangles": tris0}

    # Mesh 1: closed box cut cleanly by segment 0 (x in [2, 6], y in [-1, 1], z in [-2, 3])
    mesh1 = _make_box_mesh(2.0, -1.0, -2.0, 6.0, 1.0, 3.0, id_offset=100)

    # Mesh 2: valid mesh that completely misses the curtain -> NoIntersection
    mesh2 = _make_box_mesh(50.0, 50.0, 0.0, 52.0, 52.0, 2.0, id_offset=200)

    # Mesh 3: empty mesh -> EmptyOrNullMesh
    mesh3 = {"vertices": [[0.0, 0.0, 0.0]], "triangles": []}

    # Mesh 4: null mesh -> EmptyOrNullMesh
    mesh4 = None

    # Mesh 5: non-finite vertex referenced by triangle -> NonFiniteCoordinate
    mesh5 = {
        "vertices": [[0.0, 0.0, 0.0], [1.0, "NaN", 0.0], [1.0, 1.0, 0.0]],
        "triangles": [{"id": 0, "verts": [0, 1, 2]}],
    }

    return {
        "up_axis": "Z",
        # 3 segments: (0,0)->(10,0) [len 10], (10,0)->(10,2) [len 2], (10,2)->(14,2) [len 4]
        "path": [[0.0, 0.0], [10.0, 0.0], [10.0, 2.0], [14.0, 2.0]],
        "meshes": [mesh0, mesh1, mesh2, mesh3, mesh4, mesh5],
    }


class TestExactOracleGeometry(unittest.TestCase):
    def test_sloped_triangle_diagonal_path_exact_values(self):
        # Triangle covering [0,2]x[0,2] with z = x + 2*y; path (0,0)->(2,2) (length 2*sqrt(2)).
        scene = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [2.0, 2.0]],
            "meshes": [
                {
                    "vertices": [[0.0, 0.0, 0.0], [2.0, 0.0, 2.0], [2.0, 2.0, 6.0], [0.0, 2.0, 4.0]],
                    "triangles": [
                        {"id": 7, "verts": [0, 1, 2]},
                        {"id": 9, "verts": [0, 2, 3]},
                    ],
                }
            ],
        }
        res = judge.solve_exact(scene)
        self.assertEqual(res.status, "Ok")
        self.assertAlmostEqual(float(res.total_length), 2.0 * math.sqrt(2.0), places=15)
        m = res.results[0]
        self.assertEqual(m.status, "Ok")
        self.assertEqual(len(m.gaps), 0)
        # Diagonal edge (0,0)-(2,2) lies IN the curtain for BOTH triangles -> 2 EdgeInCurtain records!
        self.assertEqual(len(m.segments), 2)
        self.assertEqual([s.triangle_id for s in m.segments], [7, 9])
        for s in m.segments:
            self.assertEqual(s.kind, "EdgeInCurtain")
            self.assertEqual(s.t0, Fraction(0))
            self.assertEqual(s.t1, Fraction(1))
            self.assertEqual(s.h0, Fraction(0))
            self.assertEqual(s.h1, Fraction(6))

    def test_closed_solid_interior_cut_and_coplanar_side_cut(self):
        box = _make_box_mesh(1.0, -1.0, 0.0, 3.0, 1.0, 4.0)
        # Cut straight through y=0 from x=0 to x=4:
        #   bottom (2 tris) + top (2 tris) cross diagonally -> 4 Crossing segments
        #   left (x=1) and right (x=3) walls: each has 2 vertical triangles meeting at diagonal
        #     of the vertical face -> each vertical face's 2 tris split height [0, 4] at h=2!
        scene = {"up_axis": "Z", "path": [[0.0, 0.0], [4.0, 0.0]], "meshes": [box]}
        res = judge.solve_exact(scene)
        self.assertEqual(res.status, "Ok")
        m = res.results[0]
        self.assertEqual(m.status, "Ok")
        kinds = {}
        for s in m.segments:
            kinds[s.kind] = kinds.get(s.kind, 0) + 1
        self.assertEqual(kinds.get("Crossing"), 4)
        self.assertEqual(kinds.get("VerticalCrossing"), 4)
        # Gaps: [0, 1] and [3, 4]
        self.assertEqual([(g.start_station, g.end_station) for g in m.gaps], [(0, 1), (3, 4)])
        self.assertEqual(judge.verify_candidate(scene, res.to_candidate_dict()), [])

        # Cut right along the front face y=-1 from x=0 to x=4:
        #   front face (2 tris) -> TriangleInCurtain (3 edges each = 6 segments)
        #   bottom (1 tri has edge 0-1 in curtain, 1 tri has vertex 0 in curtain)
        #   top (1 tri has edge 4-5 in curtain, 1 tri has vertex 4 in curtain)
        #   left wall (1 tri has vertical edge 0-4 in curtain, 1 tri has vertex 0 in curtain)
        #   right wall (1 tri has vertical edge 1-5 in curtain, 1 tri has vertex 1 in curtain)
        scene_side = {"up_axis": "Z", "path": [[0.0, -1.0], [4.0, -1.0]], "meshes": [box]}
        res_side = judge.solve_exact(scene_side)
        m_side = res_side.results[0]
        side_kinds = {}
        for s in m_side.segments:
            side_kinds[s.kind] = side_kinds.get(s.kind, 0) + 1
        self.assertEqual(side_kinds.get("TriangleInCurtain"), 6)
        self.assertEqual(side_kinds.get("EdgeInCurtain"), 4)
        self.assertEqual(side_kinds.get("VertexInCurtain"), 4)
        self.assertEqual([(g.start_station, g.end_station) for g in m_side.gaps], [(0, 1), (3, 4)])
        self.assertEqual(judge.verify_candidate(scene_side, res_side.to_candidate_dict()), [])

    def test_coplanar_triangle_all_clip_shapes_3gon_4gon_5gon_edge_corner_collinear(self):
        # Path along y=0, x in [0, 1] (so t = x).
        # 0: 3-gon fully inside [0.2, 0.8]
        # 1: 4-gon clipped on left x=-1..0.5
        # 2: 5-gon (pentagon!) clipped on both x=0 and x=1: (-1,0), (2,0), (0.5,2)
        # 3: boundary edge only on x=0: (-1,0), (0,0), (0,3)
        # 4: single corner only at x=1: (1,2), (2,0), (2,4)
        # 5: collinear degenerate coplanar triangle: (-1,0), (0.5,1.5), (2,3) -> 1 segment (0,1)->(1,2)
        # 6: triple-coincident vertex at (0.5, 4) -> PointTouch
        # 7: coplanar outside [0, 1]: (2,0), (3,0), (2.5,1) -> empty
        verts = [
            # 0: 3-gon
            [0.2, 0.0, 0.0], [0.8, 0.0, 0.0], [0.5, 0.0, 1.0],
            # 1: 4-gon
            [-1.0, 0.0, 0.0], [0.5, 0.0, 0.0], [0.5, 0.0, 3.0],
            # 2: 5-gon
            [-1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.5, 0.0, 2.0],
            # 3: edge on t=0
            [-1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 3.0],
            # 4: corner on t=1
            [1.0, 0.0, 2.0], [2.0, 0.0, 0.0], [2.0, 0.0, 4.0],
            # 5: collinear
            [-1.0, 0.0, 0.0], [0.5, 0.0, 1.5], [2.0, 0.0, 3.0],
            # 6: triple-coincident
            [0.5, 0.0, 4.0],
            # 7: outside
            [2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [2.5, 0.0, 1.0],
        ]
        tris = [
            {"id": 0, "verts": [0, 1, 2]},
            {"id": 1, "verts": [3, 4, 5]},
            {"id": 2, "verts": [6, 7, 8]},
            {"id": 3, "verts": [9, 10, 11]},
            {"id": 4, "verts": [12, 13, 14]},
            {"id": 5, "verts": [15, 16, 17]},
            {"id": 6, "verts": [18, 18, 18]},
            {"id": 7, "verts": [19, 20, 21]},
        ]
        scene = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [1.0, 0.0]],
            "meshes": [{"vertices": verts, "triangles": tris}],
        }
        res = judge.solve_exact(scene)
        by_tid = {}
        for s in res.results[0].segments:
            by_tid.setdefault(s.triangle_id, []).append(s)

        self.assertEqual(len(by_tid[0]), 3)
        self.assertEqual(len(by_tid[1]), 4)
        self.assertEqual(len(by_tid[2]), 5)  # Pentagon!
        # Check exact rational 4/3 heights on the pentagon clip!
        pent_edges = {(s.t0, s.h0, s.t1, s.h1) for s in by_tid[2]}
        expected_pent = {
            (Fraction(0), Fraction(0), Fraction(0), Fraction(4, 3)),
            (Fraction(0), Fraction(0), Fraction(1), Fraction(0)),
            (Fraction(0), Fraction(4, 3), Fraction(1, 2), Fraction(2)),
            (Fraction(1, 2), Fraction(2), Fraction(1), Fraction(4, 3)),
            (Fraction(1), Fraction(0), Fraction(1), Fraction(4, 3)),
        }
        self.assertEqual(pent_edges, expected_pent)

        self.assertEqual(len(by_tid[3]), 1)
        self.assertEqual(by_tid[3][0].kind, "TriangleInCurtain")
        self.assertEqual((by_tid[3][0].t0, by_tid[3][0].h0, by_tid[3][0].t1, by_tid[3][0].h1), (0, 0, 0, 3))

        self.assertEqual(len(by_tid[4]), 1)
        self.assertEqual(by_tid[4][0].kind, "PointTouch")
        self.assertEqual((by_tid[4][0].t0, by_tid[4][0].h0), (1, 2))

        self.assertEqual(len(by_tid[5]), 1)
        self.assertEqual(by_tid[5][0].kind, "TriangleInCurtain")
        self.assertEqual((by_tid[5][0].t0, by_tid[5][0].h0, by_tid[5][0].t1, by_tid[5][0].h1), (0, 1, 1, 2))

        self.assertEqual(len(by_tid[6]), 1)
        self.assertEqual(by_tid[6][0].kind, "PointTouch")
        self.assertEqual((by_tid[6][0].t0, by_tid[6][0].h0), (Fraction(1, 2), Fraction(4)))

        self.assertNotIn(7, by_tid)
        self.assertEqual(judge.verify_candidate(scene, res.to_candidate_dict()), [])

    def test_vertex_graze_splits_gap_and_bend_gap_merge_rules(self):
        # Path (0,0)->(4,0)->(4,4) (total length 8).
        # Case A: vertex touches at (2,0) -> gaps [0,2] and [2,8] (merged across bend (4,0)!).
        tri_mid = {
            "vertices": [[2.0, 0.0, 5.0], [1.5, 1.0, 5.0], [2.5, 1.0, 5.0]],
            "triangles": [{"id": 1, "verts": [0, 1, 2]}],
        }
        scene_a = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0]],
            "meshes": [tri_mid],
        }
        res_a = judge.solve_exact(scene_a)
        self.assertEqual(len(res_a.results[0].segments), 1)
        self.assertEqual(res_a.results[0].segments[0].kind, "VertexInCurtain")
        self.assertEqual(
            [(g.start_station, g.end_station) for g in res_a.results[0].gaps],
            [(Fraction(0), Fraction(2)), (Fraction(2), Fraction(8))],
        )

        # Case B: vertex touches right at the bend (4,0) -> gaps [0,4] and [4,8] (MUST NOT merge!).
        tri_bend = {
            "vertices": [[4.0, 0.0, 5.0], [5.0, -1.0, 5.0], [5.0, -2.0, 5.0]],
            "triangles": [{"id": 2, "verts": [0, 1, 2]}],
        }
        scene_b = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0]],
            "meshes": [tri_bend],
        }
        res_b = judge.solve_exact(scene_b)
        self.assertEqual(len(res_b.results[0].segments), 2)  # once on panel 0 (t=1), once on panel 1 (t=0)
        self.assertEqual(
            [(g.start_station, g.end_station) for g in res_b.results[0].gaps],
            [(Fraction(0), Fraction(4)), (Fraction(4), Fraction(8))],
        )

    def test_exact_orient2d_sub_ulp_offset_and_utm_coordinates(self):
        # Vertex at y = 2^-53 is strictly off y=0; exact Orient2d MUST NOT treat it as on-curtain!
        eps = math.ldexp(1.0, -53)
        mesh_miss = {
            "vertices": [[0.5, eps, 1.0], [0.0, 1.0, 1.0], [1.0, 1.0, 1.0]],
            "triangles": [{"id": 0, "verts": [0, 1, 2]}],
        }
        scene_miss = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [1.0, 0.0]],
            "meshes": [mesh_miss],
        }
        res_miss = judge.solve_exact(scene_miss)
        self.assertEqual(res_miss.results[0].status, "NoIntersection")

        # UTM shift (632117.25, 5712043.5, 113.75): crossing at exact midpoint x0+0.5, z0+1.5
        ux, uy, uz = 632117.25, 5712043.5, 113.75
        mesh_utm = {
            "vertices": [
                [ux + 0.0, uy - 1.0, uz + 0.0],
                [ux + 1.0, uy + 1.0, uz + 2.0],
                [ux + 1.0, uy - 1.0, uz + 2.0],
            ],
            "triangles": [{"id": 3, "verts": [0, 1, 2]}],
        }
        scene_utm = {
            "up_axis": "Z",
            "path": [[ux, uy], [ux + 2.0, uy]],
            "meshes": [mesh_utm],
        }
        res_utm = judge.solve_exact(scene_utm)
        seg = res_utm.results[0].segments[0]
        self.assertEqual(seg.kind, "Crossing")
        self.assertEqual(seg.t0, Fraction(1, 4))
        self.assertEqual(seg.t1, Fraction(1, 2))
        self.assertEqual(seg.h0, Fraction(uz) + Fraction(1))
        self.assertEqual(seg.h1, Fraction(uz) + Fraction(2))
        self.assertEqual(judge.verify_candidate(scene_utm, res_utm.to_candidate_dict()), [])

    def test_power_of_two_scaling_invariance_and_up_axis_equivalence(self):
        base = _build_rich_canary_scene()
        # Keep only the 3 valid meshes for scaling comparison
        base["meshes"] = base["meshes"][:3]
        ref = judge.solve_exact(base)

        for exp in (-30, -10, -1, 1, 10, 30):
            s = math.ldexp(1.0, exp)
            sf = Fraction(s)
            scaled_scene = _scale_scene(base, s)
            got = judge.solve_exact(scaled_scene)
            self.assertEqual(got.status, ref.status)
            self.assertEqual(got.total_length, ref.total_length * sf)
            for mr, mg in zip(ref.results, got.results):
                self.assertEqual(mg.status, mr.status)
                self.assertEqual(len(mg.segments), len(mr.segments))
                for sr, sg in zip(mr.segments, mg.segments):
                    self.assertEqual(
                        (sg.path_segment_index, sg.triangle_id, sg.kind, sg.t0, sg.t1),
                        (sr.path_segment_index, sr.triangle_id, sr.kind, sr.t0, sr.t1),
                    )
                    self.assertEqual(sg.h0, sr.h0 * sf)
                    self.assertEqual(sg.h1, sr.h1 * sf)
                self.assertEqual(len(mg.gaps), len(mr.gaps))
                for gr, gg in zip(mr.gaps, mg.gaps):
                    self.assertEqual(gg.start_station, gr.start_station * sf)
                    self.assertEqual(gg.end_station, gr.end_station * sf)

        # UpAxis Y and X cyclic coordinate permutations must produce identical results
        for axis in ("Y", "X"):
            rot = copy.deepcopy(base)
            rot["up_axis"] = axis
            for m in rot["meshes"]:
                new_verts = []
                for x, y, z in m["vertices"]:
                    if axis == "Y":
                        # ToPlanHeight(Y): (z, x, y) == (u, v, h) => x_new=v=y, y_new=h=z, z_new=u=x
                        new_verts.append([y, z, x])
                    else:
                        # ToPlanHeight(X): (y, z, x) == (u, v, h) => x_new=h=z, y_new=u=x, z_new=v=y
                        new_verts.append([z, x, y])
                m["vertices"] = new_verts
            got = judge.solve_exact(rot)
            self.assertEqual(got.to_candidate_dict(), ref.to_candidate_dict())

    def test_non_manifold_fan_and_foldback_self_crossing_path(self):
        # 3 open sheets sharing one edge (0,0,1)-(2,0,3) along y=0
        fan = {
            "vertices": [
                [0.0, 0.0, 1.0],
                [2.0, 0.0, 3.0],
                [1.0, 1.0, 5.0],
                [1.0, -1.0, 5.0],
                [1.0, 1.0, -2.0],
            ],
            "triangles": [
                {"id": 11, "verts": [0, 1, 2]},
                {"id": 22, "verts": [0, 1, 3]},
                {"id": 33, "verts": [0, 1, 4]},
            ],
        }
        # Foldback path: (0,0)->(2,0)->(0,0) cuts all 3 sheets twice!
        scene = {
            "up_axis": "Z",
            "path": [[0.0, 0.0], [2.0, 0.0], [0.0, 0.0]],
            "meshes": [fan],
        }
        res = judge.solve_exact(scene)
        segs = res.results[0].segments
        self.assertEqual(len(segs), 6)
        self.assertEqual(
            [(s.path_segment_index, s.triangle_id, s.kind) for s in segs],
            [
                (0, 11, "EdgeInCurtain"),
                (0, 22, "EdgeInCurtain"),
                (0, 33, "EdgeInCurtain"),
                (1, 11, "EdgeInCurtain"),
                (1, 22, "EdgeInCurtain"),
                (1, 33, "EdgeInCurtain"),
            ],
        )
        # On segment 1 (reversed direction), height goes from 3 (at station 2) down to 1 (at station 4)
        self.assertEqual((segs[3].h0, segs[3].h1), (Fraction(3), Fraction(1)))

    def test_global_validation_and_unused_nan_vertex(self):
        good_mesh = _make_box_mesh(0.0, -1.0, 0.0, 2.0, 1.0, 2.0)

        # Zero-length path segment -> InvalidInput
        res_zero = judge.solve_exact(
            {"up_axis": "Z", "path": [[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [2.0, 0.0]], "meshes": [good_mesh]}
        )
        self.assertEqual(res_zero.status, "InvalidInput")
        self.assertEqual(res_zero.results, ())

        # Single path point -> InvalidInput
        res_short = judge.solve_exact({"up_axis": "Z", "path": [[0.0, 0.0]], "meshes": [good_mesh]})
        self.assertEqual(res_short.status, "InvalidInput")

        # Empty meshes list -> InvalidInput
        res_no_mesh = judge.solve_exact({"up_axis": "Z", "path": [[0.0, 0.0], [1.0, 0.0]], "meshes": []})
        self.assertEqual(res_no_mesh.status, "InvalidInput")

        # Non-finite path coordinate -> NonFiniteCoordinate
        res_nan_path = judge.solve_exact(
            {"up_axis": "Z", "path": [[0.0, 0.0], ["Infinity", 0.0]], "meshes": [good_mesh]}
        )
        self.assertEqual(res_nan_path.status, "NonFiniteCoordinate")

        # Overflowing cumulative path station -> NonFiniteCoordinate
        res_ovf = judge.solve_exact(
            {"up_axis": "Z", "path": [[-1e308, 0.0], [1e308, 0.0]], "meshes": [good_mesh]}
        )
        self.assertEqual(res_ovf.status, "NonFiniteCoordinate")

        # Unused NaN vertex NOT referenced by any triangle -> valid mesh!
        mesh_unused_nan = copy.deepcopy(good_mesh)
        mesh_unused_nan["vertices"].append(["NaN", "Infinity", 0.0])
        res_unused = judge.solve_exact(
            {"up_axis": "Z", "path": [[0.0, 0.0], [2.0, 0.0]], "meshes": [mesh_unused_nan]}
        )
        self.assertEqual(res_unused.status, "Ok")
        self.assertEqual(res_unused.results[0].status, "Ok")


class TestOracleSelfConsistency(unittest.TestCase):
    """Independent algebraic laws verifying the exact oracle itself has zero logic bugs."""

    def test_vertex_permutation_and_triangle_shuffle_invariance(self):
        base = _build_rich_canary_scene()
        base["meshes"] = base["meshes"][:2]
        ref = judge.solve_exact(base)

        # Rotate/swap every triangle's vertex order across all 6 permutations of (0,1,2)
        perms = [(0, 1, 2), (1, 2, 0), (2, 0, 1), (0, 2, 1), (2, 1, 0), (1, 0, 2)]
        for p in perms[1:]:
            mut = copy.deepcopy(base)
            for m in mut["meshes"]:
                m["triangles"] = [
                    {"id": t["id"], "verts": [t["verts"][p[0]], t["verts"][p[1]], t["verts"][p[2]]]}
                    for t in reversed(m["triangles"])
                ]
            got = judge.solve_exact(mut)
            self.assertEqual(got, ref, f"Oracle depended on vertex permutation {p} or triangle order!")

    def test_path_reversal_duality(self):
        # For a valid multi-segment path P_0..P_K, reversing to P_K..P_0 maps:
        #   panel k -> panel (K - 1 - k), t -> 1 - t, gap [a, b] -> [L - b, L - a].
        base = _build_rich_canary_scene()
        base["meshes"] = base["meshes"][:3]
        ref = judge.solve_exact(base)

        rev_scene = copy.deepcopy(base)
        rev_scene["path"] = list(reversed(base["path"]))
        rev = judge.solve_exact(rev_scene)

        self.assertEqual(rev.status, ref.status)
        self.assertAlmostEqual(float(rev.total_length), float(ref.total_length), places=14)
        K = ref.num_path_segments

        for mr, mv in zip(ref.results, rev.results):
            self.assertEqual(mv.status, mr.status)
            self.assertEqual(len(mv.segments), len(mr.segments))
            exp_rev_set = set()
            for s in mr.segments:
                rk = K - 1 - s.path_segment_index
                rt0, rh0 = Fraction(1) - s.t1, s.h1
                rt1, rh1 = Fraction(1) - s.t0, s.h0
                if (rt0, rh0) > (rt1, rh1):
                    rt0, rh0, rt1, rh1 = rt1, rh1, rt0, rh0
                exp_rev_set.add((rk, s.triangle_id, s.kind, rt0, rh0, rt1, rh1))
            got_rev_set = {
                (s.path_segment_index, s.triangle_id, s.kind, s.t0, s.h0, s.t1, s.h1)
                for s in mv.segments
            }
            self.assertEqual(got_rev_set, exp_rev_set)

            self.assertEqual(len(mv.gaps), len(mr.gaps))
            L = ref.total_length
            for gr, gv in zip(reversed(mr.gaps), mv.gaps):
                self.assertAlmostEqual(float(gv.start_station), float(L - gr.end_station), places=13)
                self.assertAlmostEqual(float(gv.end_station), float(L - gr.start_station), places=13)

    def test_tilted_solid_exact_3d_barycentric_containment(self):
        # Tilt a unit cube by 37 deg around X, 23 deg around Y, 31 deg around Z (hard non-axis-aligned pose).
        box = _make_box_mesh(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0)
        rx, ry, rz = math.radians(37.0), math.radians(23.0), math.radians(31.0)
        cx, sx = math.cos(rx), math.sin(rx)
        cy, sy = math.cos(ry), math.sin(ry)
        cz, sz = math.cos(rz), math.sin(rz)
        tilted_verts = []
        for x, y, z in box["vertices"]:
            y1, z1 = cx * y - sx * z, sx * y + cx * z
            x2, z2 = cy * x + sy * z1, -sy * x + cy * z1
            x3, y3 = cz * x2 - sz * y1, sz * x2 + cz * y1
            tilted_verts.append([x3, y3, z2])
        box["vertices"] = tilted_verts

        scene = {
            "up_axis": "Z",
            "path": [[-2.0, -0.3], [0.2, 0.1], [2.0, -0.4]],
            "meshes": [box],
        }
        res = judge.solve_exact(scene)
        self.assertEqual(res.status, "Ok")
        m = res.results[0]
        self.assertEqual(m.status, "Ok")
        self.assertGreater(len(m.segments), 0)

        # Independently verify EVERY emitted endpoint lies EXACTLY in its source 3D triangle
        # (via exact Fraction 3D cross-product / barycentric test) and on its curtain panel.
        path_f = [(Fraction(p[0]), Fraction(p[1])) for p in scene["path"]]
        verts_f = [(Fraction(v[0]), Fraction(v[1]), Fraction(v[2])) for v in box["vertices"]]
        tri_map = {t["id"]: t["verts"] for t in box["triangles"]}

        def sub3(a, b):
            return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

        def cross3(a, b):
            return (
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            )

        def dot3(a, b):
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

        for seg in m.segments:
            a_p = path_f[seg.path_segment_index]
            b_p = path_f[seg.path_segment_index + 1]
            ia, ib, ic = tri_map[seg.triangle_id]
            va, vb, vc = verts_f[ia], verts_f[ib], verts_f[ic]
            n = cross3(sub3(vb, va), sub3(vc, va))
            n2 = dot3(n, n)
            self.assertGreater(n2, 0)

            for t_val, h_val in ((seg.t0, seg.h0), (seg.t1, seg.h1)):
                self.assertGreaterEqual(t_val, 0)
                self.assertLessEqual(t_val, 1)
                pu = a_p[0] + t_val * (b_p[0] - a_p[0])
                pv = a_p[1] + t_val * (b_p[1] - a_p[1])
                self.assertEqual(judge.orient2d(a_p, b_p, (pu, pv)), 0)
                p3 = (pu, pv, h_val)
                # Coplanarity with triangle plane: exact 0
                self.assertEqual(dot3(n, sub3(p3, va)), 0)
                # Exact barycentric weights in [0, 1] summing to 1
                w0 = dot3(cross3(sub3(vc, vb), sub3(p3, vb)), n)
                w1 = dot3(cross3(sub3(va, vc), sub3(p3, vc)), n)
                w2 = dot3(cross3(sub3(vb, va), sub3(p3, va)), n)
                self.assertGreaterEqual(w0, 0)
                self.assertGreaterEqual(w1, 0)
                self.assertGreaterEqual(w2, 0)
                self.assertEqual(w0 + w1 + w2, n2)


class TestPlantedErrorRejection(unittest.TestCase):
    """Every planted error class must be caught and rejected by judge.verify_candidate."""

    def setUp(self) -> None:
        self.scene = _build_rich_canary_scene()
        self.exact = judge.solve_exact(self.scene)
        self.canary = self.exact.to_candidate_dict()

    def _assert_rejected(self, mutated: dict, label: str) -> None:
        violations = judge.verify_candidate(self.scene, mutated)
        self.assertGreater(
            len(violations),
            0,
            f"Planted error {label!r} was NOT rejected by verify_candidate!",
        )

    def test_canary_passes_zero_violations(self):
        self.assertEqual(self.exact.status, "PartialFailure")
        self.assertEqual([r.status for r in self.exact.results], [
            "Ok", "Ok", "NoIntersection", "EmptyOrNullMesh", "EmptyOrNullMesh", "NonFiniteCoordinate"
        ])
        violations = judge.verify_candidate(self.scene, self.canary)
        self.assertEqual(violations, [])

    def test_all_planted_error_classes_rejected(self):
        m0_segs = self.canary["results"][0]["segments"]
        idx_crossing = next(i for i, s in enumerate(m0_segs) if s["kind"] == "Crossing")
        idx_vertical = next(i for i, s in enumerate(m0_segs) if s["kind"] == "VerticalCrossing")
        idx_vertex = next(i for i, s in enumerate(m0_segs) if s["kind"] == "VertexInCurtain")
        idx_edge = next(i for i, s in enumerate(m0_segs) if s["kind"] == "EdgeInCurtain")
        idx_tri = next(i for i, s in enumerate(m0_segs) if s["kind"] == "TriangleInCurtain")
        idx_point = next(i for i, s in enumerate(m0_segs) if s["kind"] == "PointTouch")

        # 1. Missing Crossing segment
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].pop(idx_crossing)
        self._assert_rejected(c, "missing_crossing")

        # 2. Spurious duplicated segment
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].append(copy.deepcopy(m0_segs[idx_crossing]))
        self._assert_rejected(c, "spurious_segment")

        # 3. Wrong TriangleId
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_crossing]["triangle_id"] += 1
        self._assert_rejected(c, "wrong_triangle_id")

        # 4. Wrong Kind (EdgeInCurtain -> Crossing)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_edge]["kind"] = "Crossing"
        self._assert_rejected(c, "wrong_kind_edge_as_crossing")

        # 5. Wrong Kind (VertexInCurtain -> PointTouch)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_vertex]["kind"] = "PointTouch"
        self._assert_rejected(c, "wrong_kind_vertex_as_point")

        # 6. Wrong PathSegmentIndex
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_crossing]["path_segment_index"] = 1
        self._assert_rejected(c, "wrong_path_segment_index")

        # 7. Subtle station drift (1e-11)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_crossing]["start_station"] += 1e-11
        self._assert_rejected(c, "subtle_station_drift_1e-11")

        # 8. Subtle height drift (1e-11)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_crossing]["end_height"] += 1e-11
        self._assert_rejected(c, "subtle_height_drift_1e-11")

        # 9. Reversed endpoints on Crossing
        c = copy.deepcopy(self.canary)
        s = c["results"][0]["segments"][idx_crossing]
        s["start_station"], s["end_station"] = s["end_station"], s["start_station"]
        s["start_height"], s["end_height"] = s["end_height"], s["start_height"]
        self._assert_rejected(c, "reversed_crossing_endpoints")

        # 10. Reversed heights on VerticalCrossing
        c = copy.deepcopy(self.canary)
        s = c["results"][0]["segments"][idx_vertical]
        s["start_height"], s["end_height"] = s["end_height"], s["start_height"]
        self._assert_rejected(c, "reversed_vertical_heights")

        # 11. Non-identical endpoints on PointTouch
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_point]["end_height"] += 1e-12
        self._assert_rejected(c, "non_identical_point_touch")

        # 12. Swapped path order (two segments at different stations)
        c = copy.deepcopy(self.canary)
        segs = c["results"][0]["segments"]
        segs[idx_crossing], segs[idx_vertical] = segs[idx_vertical], segs[idx_crossing]
        self._assert_rejected(c, "swapped_path_order")

        # 13. Swapped TriangleId tie-break order on shared EdgeInCurtain (tid 40 vs tid 41)
        c = copy.deepcopy(self.canary)
        segs = c["results"][0]["segments"]
        self.assertEqual(segs[idx_edge]["triangle_id"], 40)
        self.assertEqual(segs[idx_edge + 1]["triangle_id"], 41)
        segs[idx_edge], segs[idx_edge + 1] = segs[idx_edge + 1], segs[idx_edge]
        self._assert_rejected(c, "swapped_shared_edge_tid_order")

        # 14. Dropped VertexInCurtain (MeshIsoCurves-style bug)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].pop(idx_vertex)
        self._assert_rejected(c, "dropped_vertex_in_curtain")

        # 15. Dropped second triangle of shared EdgeInCurtain (DGraph3 dedup bug)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].pop(idx_edge + 1)
        self._assert_rejected(c, "dropped_shared_edge_second_triangle")

        # 16. Dropped 1 of 5 edges of pentagon TriangleInCurtain
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].pop(idx_tri)
        self._assert_rejected(c, "dropped_pentagon_coplanar_edge")

        # 17. Dropped VerticalCrossing (height-field-only bug)
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"].pop(idx_vertical)
        self._assert_rejected(c, "dropped_vertical_crossing")

        # 18. Missing Gap
        c = copy.deepcopy(self.canary)
        c["results"][0]["gaps"].pop(0)
        self._assert_rejected(c, "missing_gap")

        # 19. Wrongly merged two gaps across VertexInCurtain (x=5 splits gap [4, 6] into [4, 5] and [5, 6])
        c = copy.deepcopy(self.canary)
        gaps = c["results"][0]["gaps"]
        split_idx = next(
            i for i in range(len(gaps) - 1) if gaps[i]["end_station"] == gaps[i + 1]["start_station"]
        )
        merged_gap = {
            "start_station": gaps[split_idx]["start_station"],
            "end_station": gaps[split_idx + 1]["end_station"],
        }
        gaps[split_idx : split_idx + 2] = [merged_gap]
        self._assert_rejected(c, "wrongly_merged_gap_across_vertex_touch")

        # 20. Subtle gap endpoint drift (1e-11)
        c = copy.deepcopy(self.canary)
        c["results"][0]["gaps"][0]["end_station"] += 1e-11
        self._assert_rejected(c, "subtle_gap_drift_1e-11")

        # 21. Silent omission / wrong status on NaN mesh or top-level PartialFailure hidden as Ok
        c = copy.deepcopy(self.canary)
        c["status"] = "Ok"
        self._assert_rejected(c, "hidden_partial_failure_top_status")

        c = copy.deepcopy(self.canary)
        c["results"][5]["status"] = "NoIntersection"
        self._assert_rejected(c, "nan_mesh_mislabeled_no_intersection")

        c = copy.deepcopy(self.canary)
        c["results"].pop(5)
        self._assert_rejected(c, "omitted_mesh_result")

        # 22. Leaked NaN coordinate and wrong total_length
        c = copy.deepcopy(self.canary)
        c["results"][0]["segments"][idx_crossing]["start_height"] = "NaN"
        self._assert_rejected(c, "leaked_nan_height")

        c = copy.deepcopy(self.canary)
        c["total_length"] += 1e-10
        self._assert_rejected(c, "wrong_total_length")

    def test_shared_point_with_two_numbers_rejected(self):
        """One ulp is inside every tolerance; the equality rule alone rejects it."""
        # Two triangles of a flat square, cut across their common edge.
        scene = {
            "meshes": [{
                "vertices": [[0, 0, 0.3], [1, 0, 0.3], [1, 1, 0.3], [0, 1, 0.3]],
                "triangles": [[0, 1, 2], [0, 2, 3]],
            }],
            "path": [[-1.0, 0.3], [2.0, 0.7]],
            "up_axis": "Z",
        }
        good = judge.solve_exact(scene).to_candidate_dict()
        self.assertEqual(judge.verify_candidate(scene, good), [])
        for key, shift in (("end_station", math.inf), ("end_height", math.inf)):
            bad = copy.deepcopy(good)
            seg = bad["results"][0]["segments"][0]
            seg[key] = math.nextafter(seg[key], shift)
            violations = judge.verify_candidate(scene, bad)
            self.assertTrue(any("two numbers" in v for v in violations), violations)
            self.assertTrue(all("two numbers" in v or "gap" in v for v in violations), violations)

    def test_cli_round_trip_pass_and_fail(self):
        judge_py = os.path.join(os.path.dirname(os.path.abspath(__file__)), "judge.py")
        with tempfile.TemporaryDirectory() as tmp:
            scene_path = os.path.join(tmp, "scene.json")
            good_path = os.path.join(tmp, "good.json")
            bad_path = os.path.join(tmp, "bad.json")
            with open(scene_path, "w", encoding="utf-8") as f:
                json.dump(self.scene, f)

            solve_proc = subprocess.run(
                [sys.executable, judge_py, "--input", scene_path, "--solve"],
                check=True,
                capture_output=True,
                text=True,
            )
            with open(good_path, "w", encoding="utf-8") as f:
                f.write(solve_proc.stdout)

            pass_proc = subprocess.run(
                [sys.executable, judge_py, "--input", scene_path, "--candidate", good_path],
                capture_output=True,
                text=True,
            )
            self.assertEqual(pass_proc.returncode, 0, pass_proc.stderr)
            self.assertIn("PASS", pass_proc.stdout)

            bad = json.loads(solve_proc.stdout)
            bad["results"][0]["segments"].pop()
            with open(bad_path, "w", encoding="utf-8") as f:
                json.dump(bad, f)

            fail_proc = subprocess.run(
                [sys.executable, judge_py, "--input", scene_path, "--candidate", bad_path],
                capture_output=True,
                text=True,
            )
            self.assertEqual(fail_proc.returncode, 1)
            self.assertIn("VIOLATION", fail_proc.stderr)


if __name__ == "__main__":
    unittest.main()
