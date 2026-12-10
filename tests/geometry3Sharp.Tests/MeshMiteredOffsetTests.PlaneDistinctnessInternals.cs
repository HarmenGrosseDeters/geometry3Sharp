// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshMiteredOffsetTests_PlaneDistinctnessInternals
    {
        [Fact]
        public void IsSameOffsetPlane_MatchesSinglePlaneDistinctnessContract()
        {
            Vector3d z = Vector3d.AxisZ;
            Vector3d tilted = new Vector3d(5e-6, 0.0, 1.0).Normalized;
            Assert.True(z.Dot(tilted) > MeshMiteredOffset.CoplanarDotThreshold);

            // Same valid patch ID => same plane regardless of slight normal tilt.
            Assert.True(MeshMiteredOffset.is_same_offset_plane(0, z, 0, tilted));

            // Distinct valid patches with identical canonical normals (disconnected coplanar faces) => same plane (kills M2).
            Assert.True(MeshMiteredOffset.is_same_offset_plane(0, z, 1, z));

            // Distinct valid patches with slightly different canonical normals => distinct planes (kills M3).
            Assert.False(MeshMiteredOffset.is_same_offset_plane(0, z, 1, tilted));

            // Invalid/unassigned negative patch IDs must never match by sentinel equality (kills M4).
            Assert.False(MeshMiteredOffset.is_same_offset_plane(-1, Vector3d.AxisX, -1, z));

            // Invalid/unassigned negative patch IDs still match when their normals are identical (kills M2).
            Assert.True(MeshMiteredOffset.is_same_offset_plane(-1, z, -1, z));
        }

        [Fact]
        public void CollectViolatedUmbrellaPlanes_PatchSplitWithinCoplanarThreshold_ClipsEndpoint()
        {
            // Minimal edge wedge (idA=0 at origin -> idB=1 at (1,0,0)) between refTriA=0 (n1=+z) and refTriB=1 (n2).
            // A 3rd umbrella face tid=2 (patchId=2 != 0) tilts slightly toward -edgeUnit and into the long miter,
            // satisfying n3.Dot(n1) > CoplanarDotThreshold while still forming a distinct capping plane (kills M6).
            var dst = new DMesh3();
            var pa = new Vector3d(0.0, 0.0, 0.0);
            var pb = new Vector3d(1.0, 0.0, 0.0);
            var pc0 = new Vector3d(0.0, 1.0, 0.0);
            var n1 = Vector3d.AxisZ;
            var n2 = new Vector3d(0.0, Math.Sin(0.01), -Math.Cos(0.01));
            var n3 = new Vector3d(-5e-6, 1.2e-5, 1.0).Normalized;
            Assert.True(n3.Dot(n1) > MeshMiteredOffset.CoplanarDotThreshold);

            var faceNormals = new[] { n1, n2, n3 };
            var patchId = new[] { 0, 1, 2 };
            var vertUmbrellas = new List<List<int>>[2];
            vertUmbrellas[0] = new List<List<int>> { new List<int> { 0, 1, 2 } };
            vertUmbrellas[1] = new List<List<int>> { new List<int> { 0, 1 } };

            long Key(int v, int t) => (((long)v) << 32) | (uint)t;
            var vertTriToUmb = new Dictionary<long, int> {
                [Key(0, 0)] = 0,
                [Key(0, 1)] = 0,
                [Key(0, 2)] = 0,
                [Key(1, 0)] = 0,
                [Key(1, 1)] = 0
            };

            bool nonPos = false;
            bool ok = MeshMiteredOffset.emit_edge_wedge(
                dst, pa, pb, idA: 0, idB: 1, pc0, n1, n2,
                d: 0.05, miterLimit: 250.0, isNegSide: false, refTriA: 0, refTriB: 1,
                vertUmbrellas, vertTriToUmb, faceNormals,
                out _, out _, out bool wasEndpointClipped, ref nonPos, patchId);

            Assert.True(ok);
            Assert.True(wasEndpointClipped, "distinct patchId plane within CoplanarDotThreshold must clip the protruding miter");
        }

        [Fact]
        public void TryEmitC1ConvexCorner_TwoDistinctPatchesWithinCoplanarThreshold_KeepsBothPlanes()
        {
            // Strictly convex 4-triangle corner at v=0=(0,0,0):
            //   t0=(0,3,4) (+x), t1=(0,4,1) (+y), t2=(0,1,2) (0, +6e-6, 1), t3=(0,2,3) (+6e-6, 0, 1).
            // Notice t2 and t3 belong to distinct patchIds (2 != 3) and their normals satisfy dot > CoplanarDotThreshold.
            // Option 2 preserves all 4 planes so C1 cap-matching succeeds along edge (0,2); Mutant M5 collapses t2/t3
            // into 3 normals and fails the cap match (kills M5).
            Vector3d[] verts = {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(-1.0, 0.0, 0.0),
                new Vector3d(-1.0, -1.0, 6e-6),
                new Vector3d(0.0, -1.0, 0.0),
                new Vector3d(0.0, 0.0, -1.0),
            };
            var tris = new List<Index3i> {
                new Index3i(0, 3, 4),
                new Index3i(0, 4, 1),
                new Index3i(0, 1, 2),
                new Index3i(0, 2, 3),
            };
            var faceNormals = new Vector3d[4];
            for (int t = 0; t < 4; ++t) {
                Index3i f = tris[t];
                faceNormals[t] = (verts[f.b] - verts[f.a]).Cross(verts[f.c] - verts[f.a]).Normalized;
            }
            Assert.True(faceNormals[2].Dot(faceNormals[3]) > MeshMiteredOffset.CoplanarDotThreshold);

            int[] patchId = { 0, 1, 2, 3 };
            var umbrella = new List<int> { 0, 1, 2, 3 };
            var umbSet = new HashSet<int>(umbrella);
            var vertUmbrellas = new List<List<int>>[verts.Length];
            vertUmbrellas[0] = new List<List<int>> { umbrella };
            long vtKey(int vv, int tt) => (((long)vv) << 32) | (uint)tt;
            var vertTriToUmb = new Dictionary<long, int> {
                [vtKey(0, 0)] = 0,
                [vtKey(0, 1)] = 0,
                [vtKey(0, 2)] = 0,
                [vtKey(0, 3)] = 0
            };

            long EdgeKey(int a, int b) => a < b ? ((((long)a) << 32) | (uint)b) : ((((long)b) << 32) | (uint)a);
            var edgeInc = new Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>>();
            void AddEdge(int tri, int u, int w, int opp)
            {
                long k = EdgeKey(u, w);
                if (!edgeInc.TryGetValue(k, out var list))
                    edgeInc[k] = list = new List<MeshMiteredOffset.HalfEdgeInc>(2);
                list.Add(new MeshMiteredOffset.HalfEdgeInc { tri = tri, u = u, v = w, opp = opp });
            }
            for (int t = 0; t < 4; ++t) {
                Index3i f = tris[t];
                AddEdge(t, f.a, f.b, f.c);
                AddEdge(t, f.b, f.c, f.a);
                AddEdge(t, f.c, f.a, f.b);
            }

            const double d = 0.05;
            const double ml = 4.0;
            var wedgeDst = new DMesh3();
            var convEdges = new List<MeshMiteredOffset.ConvexEdgeInfo>(4);
            var extraPlanes = new List<(Vector3d n, double rhs)>();
            bool nonPos = false;
            foreach (int w in new[] { 1, 2, 3, 4 }) {
                var inc = edgeInc[EdgeKey(0, w)];
                var e0 = inc[0];
                var e1 = inc[1];
                int orient = ExactPredicates.Orient3d(verts[e0.u], verts[e0.v], verts[e0.opp], verts[e1.opp]);
                Assert.True(orient < 0, $"expected convex edge (0,{w}), orient={orient}");
                bool wOk = MeshMiteredOffset.emit_edge_wedge(
                    wedgeDst, verts[e0.u], verts[e0.v], e0.u, e0.v, verts[e0.opp],
                    faceNormals[e0.tri], faceNormals[e1.tri], d, ml, isNegSide: false,
                    e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormals,
                    out var bevel, out var prof, out bool clipped, ref nonPos, patchId);
                Assert.True(wOk);
                Assert.False(clipped);
                convEdges.Add(new MeshMiteredOffset.ConvexEdgeInfo {
                    triA = e0.tri,
                    triB = e1.tri,
                    endU = e0.u,
                    endV = e0.v,
                    bevel = bevel,
                    profileWorkOffsets = prof,
                    wasEndpointClipped = false
                });
                if (bevel.HasValue)
                    extraPlanes.Add(bevel.Value);
            }

            var c1Dst = new DMesh3();
            var c1Kinds = new List<byte>();
            bool c1Ok = MeshMiteredOffset.try_emit_c1_convex_corner(
                c1Dst, v: 0, umbrella, umbSet, verts, tris, faceNormals, patchId,
                edgeInc, +1.0, convEdges, extraPlanes, d, ml, c1Kinds);

            Assert.True(c1Ok, "try_emit_c1_convex_corner must keep both distinct patches within CoplanarDotThreshold (kills M5)");
        }
    }
}
