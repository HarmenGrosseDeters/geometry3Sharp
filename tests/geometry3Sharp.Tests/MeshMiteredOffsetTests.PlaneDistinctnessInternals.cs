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

        static long TriPairKey(int t0, int t1) =>
            t0 < t1 ? ((((long)t0) << 32) | (uint)t1) : ((((long)t1) << 32) | (uint)t0);

        static MeshMiteredOffset.BisectorCapData BuildBisectorCapsForTestMesh(
            DMesh3 mesh, HashSet<long> preventMergeTriPairs, double dWork, double miterLimit)
        {
            int nv = mesh.MaxVertexID;
            int nt = mesh.MaxTriangleID;
            Assert.Equal(mesh.VertexCount, nv);
            Assert.Equal(mesh.TriangleCount, nt);

            var workVerts = new Vector3d[nv];
            for (int v = 0; v < nv; ++v)
                workVerts[v] = mesh.GetVertex(v);

            var tris = new List<Index3i>(nt);
            var faceValid = new bool[nt];
            var faceNormal = new Vector3d[nt];
            var vertTris = new List<int>[nv];
            for (int v = 0; v < nv; ++v)
                vertTris[v] = new List<int>();

            long EdgeKey(int a, int b) => a < b ? ((((long)a) << 32) | (uint)b) : ((((long)b) << 32) | (uint)a);
            long VtKey(int vv, int tt) => (((long)vv) << 32) | (uint)tt;
            var edgeInc = new Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>>();
            void AddEdge(int tri, int u, int w, int opp)
            {
                long k = EdgeKey(u, w);
                if (!edgeInc.TryGetValue(k, out var list))
                    edgeInc[k] = list = new List<MeshMiteredOffset.HalfEdgeInc>(2);
                list.Add(new MeshMiteredOffset.HalfEdgeInc { tri = tri, u = u, v = w, opp = opp });
            }

            var vertAdj = new Dictionary<long, List<int>>();
            void AddLink(int vv, int t0, int t1)
            {
                void AddOne(int a, int b)
                {
                    long kk = VtKey(vv, a);
                    if (!vertAdj.TryGetValue(kk, out var lst))
                        vertAdj[kk] = lst = new List<int>(2);
                    lst.Add(b);
                }
                AddOne(t0, t1);
                AddOne(t1, t0);
            }

            for (int t = 0; t < nt; ++t) {
                Index3i f = mesh.GetTriangle(t);
                tris.Add(f);
                faceValid[t] = true;
                faceNormal[t] = (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]).Normalized;
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
                AddEdge(t, f.a, f.b, f.c);
                AddEdge(t, f.b, f.c, f.a);
                AddEdge(t, f.c, f.a, f.b);
            }

            var coplanarAdj = new List<int>[nt];
            for (int t = 0; t < nt; ++t)
                coplanarAdj[t] = new List<int>(3);

            foreach (var kv in edgeInc) {
                Assert.Equal(2, kv.Value.Count);
                var e0 = kv.Value[0];
                var e1 = kv.Value[1];
                Assert.True(e0.u == e1.v && e0.v == e1.u);
                AddLink(e0.u, e0.tri, e1.tri);
                AddLink(e0.v, e0.tri, e1.tri);
                if (preventMergeTriPairs != null && preventMergeTriPairs.Contains(TriPairKey(e0.tri, e1.tri)))
                    continue;
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > MeshMiteredOffset.CoplanarDotThreshold) {
                    coplanarAdj[e0.tri].Add(e1.tri);
                    coplanarAdj[e1.tri].Add(e0.tri);
                }
            }

            var patchId = new int[nt];
            for (int t = 0; t < nt; ++t)
                patchId[t] = -1;
            int nextPatch = 0;
            var pQueue = new Queue<int>();
            var members = new List<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (patchId[seed] >= 0) continue;
                int pid = nextPatch++;
                Vector3d seedNormal = faceNormal[seed];
                patchId[seed] = pid;
                members.Clear();
                pQueue.Clear();
                pQueue.Enqueue(seed);
                while (pQueue.Count > 0) {
                    int cur = pQueue.Dequeue();
                    members.Add(cur);
                    foreach (int nb in coplanarAdj[cur]) {
                        if (patchId[nb] >= 0) continue;
                        if (seedNormal.Dot(faceNormal[nb]) > MeshMiteredOffset.CoplanarDotThreshold) {
                            patchId[nb] = pid;
                            pQueue.Enqueue(nb);
                        }
                    }
                }
                if (members.Count > 1) {
                    members.Sort();
                    Vector3d weighted = Vector3d.Zero;
                    foreach (int mid in members) {
                        Index3i f = tris[mid];
                        weighted += (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]);
                    }
                    double len = weighted.Length;
                    if (len > 0.0 && MathUtil.IsFinite(len)) {
                        Vector3d canon = weighted / len;
                        foreach (int mid in members)
                            faceNormal[mid] = canon;
                    }
                }
            }

            var vertUmbrellas = new List<List<int>>[nv];
            var vertTriToUmb = new Dictionary<long, int>();
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                var visited = new HashSet<int>();
                var umbs = new List<List<int>>();
                foreach (int startTri in vertTris[v]) {
                    if (!visited.Add(startTri)) continue;
                    var umb = new List<int> { startTri };
                    var q = new Queue<int>();
                    q.Enqueue(startTri);
                    while (q.Count > 0) {
                        int cur = q.Dequeue();
                        if (!vertAdj.TryGetValue(VtKey(v, cur), out var nbs)) continue;
                        foreach (int nb in nbs) {
                            if (visited.Add(nb)) {
                                umb.Add(nb);
                                q.Enqueue(nb);
                            }
                        }
                    }
                    int ui = umbs.Count;
                    umbs.Add(umb);
                    foreach (int tid in umb)
                        vertTriToUmb[VtKey(v, tid)] = ui;
                }
                vertUmbrellas[v] = umbs;
            }

            var op = new MeshMiteredOffset { BisectorCapsSkipYieldGate = true };
            return op.build_bisector_caps(
                workVerts, tris, faceValid, faceNormal, patchId, edgeInc,
                vertTris, vertUmbrellas, vertTriToUmb, vertBoundaryEdges: null,
                dWork, miterLimit, doPos: true, doNeg: true);
        }

        [Fact]
        public void BisectorCaps_DistributiveCap_SplitPatchWithinCoplanarThreshold_BuildsCap()
        {
            // M10 killer: 4-triangle fan around v=0=(0,0,0) with patchId=[0,1,2,2].
            // t0 and t1 belong to distinct patches whose normals satisfy dot > CoplanarDotThreshold while meeting
            // convexly along edge w1. Option 2 sees 3 patches (np=3) and builds the cap; Mutant M10 merges edgeType[1]
            // to flat (0), collapsing np to 2 < 3 and returning null.
            Vector3d[] verts = {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, -5e-6 / 0.6, -2.5e-6),
                new Vector3d(0.0, 1.0, -0.3),
                new Vector3d(-1.0, -5e-6 / 0.6, -2.5e-6),
                new Vector3d(0.0, -1.0, -0.3),
            };
            var cycF = new List<int> { 0, 1, 2, 3 };
            var cycW = new List<int> { 1, 2, 3, 4 };
            var tris = new[] {
                new Index3i(0, 1, 2),
                new Index3i(0, 2, 3),
                new Index3i(0, 3, 4),
                new Index3i(0, 4, 1),
            };
            var fn = new Vector3d[4];
            for (int t = 0; t < 4; ++t) {
                Index3i f = tris[t];
                fn[t] = (verts[f.b] - verts[f.a]).Cross(verts[f.c] - verts[f.a]).Normalized;
            }
            Assert.True(fn[0].Dot(fn[1]) > MeshMiteredOffset.CoplanarDotThreshold);
            Assert.True(fn[2] == fn[3]);
            Assert.True(ExactPredicates.Orient3d(verts[0], verts[2], verts[3], verts[1]) < 0);
            int[] patchId = { 0, 1, 2, 2 };

            var posCap = MeshMiteredOffset.build_vertex_distributive_cap(
                0, cycF, cycW, verts, fn, patchId, d: 0.05, rhs: +1.0, B: 64.0, maxNormR: 3.99);
            Assert.NotNull(posCap);
            Assert.Equal(4, posCap.Count);

            var negCap = MeshMiteredOffset.build_vertex_distributive_cap(
                0, cycF, cycW, verts, fn, patchId, d: 0.05, rhs: -1.0, B: 64.0, maxNormR: 3.99);
            Assert.NotNull(negCap);
            Assert.Equal(4, negCap.Count);
        }

        [Fact]
        public void BisectorCaps_UniqueNormals_SplitPatchWithinCoplanarThreshold_KeepsVertexCap()
        {
            // M7 killer: closed 6-vertex bipyramid north pole v=0 has the exact 4-triangle 3-patch fan (t0, t1 split
            // within CoplanarDotThreshold), paired with a disjoint cube-sphere component so build_bisector_caps has
            // interior core vertices and returns data. Option 2 keeps all 3 unique normals at v so IsCapVert[0] == true;
            // Mutant M7 deduplicates t0/t1 into 2 < 3 normals and sets IsCapVert[0] = false.
            var mesh = new DMesh3();
            int v = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int w0 = mesh.AppendVertex(new Vector3d(1.0, -5e-6 / 0.6, -2.5e-6));
            int w1 = mesh.AppendVertex(new Vector3d(0.0, 1.0, -0.3));
            int w2 = mesh.AppendVertex(new Vector3d(-1.0, -5e-6 / 0.6, -2.5e-6));
            int w3 = mesh.AppendVertex(new Vector3d(0.0, -1.0, -0.3));
            int s = mesh.AppendVertex(new Vector3d(0.0, 0.0, -1.0));
            int t0 = mesh.AppendTriangle(v, w0, w1);
            int t1 = mesh.AppendTriangle(v, w1, w2);
            int t2 = mesh.AppendTriangle(v, w2, w3);
            int t3 = mesh.AppendTriangle(v, w3, w0);
            mesh.AppendTriangle(s, w1, w0);
            mesh.AppendTriangle(s, w2, w1);
            mesh.AppendTriangle(s, w3, w2);
            mesh.AppendTriangle(s, w0, w3);

            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(10.0, 0.0, 0.0));
            var vMap = new int[sphere.MaxVertexID];
            foreach (int sv in sphere.VertexIndices())
                vMap[sv] = mesh.AppendVertex(sphere.GetVertex(sv));
            foreach (int st in sphere.TriangleIndices()) {
                Index3i f = sphere.GetTriangle(st);
                mesh.AppendTriangle(vMap[f.a], vMap[f.b], vMap[f.c]);
            }

            var preventMerge = new HashSet<long> { TriPairKey(t0, t1) };
            var data = BuildBisectorCapsForTestMesh(mesh, preventMerge, dWork: 0.05, miterLimit: 4.0);
            Assert.NotNull(data);
            Assert.True(data.InteriorCoreVertCount > 0);
            Assert.True(data.IsCapVert[v], "split-patch M7 apex must retain IsCapVert[v] == true");
        }

        [Fact]
        public void BisectorCaps_Step2b_AdjacentSplitPatchWithinCoplanarThreshold_DoesNotDemoteCoreFace()
        {
            // M9 killer: closed smooth dome where non-core border triangle tA=(r1[0],r2[0],r2[1]) meets core triangle
            // tB=(r1[0],r2[1],r1[1]) across edge (r1[0],r2[1]) with a ~6e-6 rad inward tilt on r2[0] and distinct
            // patchIds (patchId[tA] != patchId[tB]). Option 2 treats the edge as non-flat so Step 2b keeps IsCoreFace[tB]
            // true; Mutant M9 checks Dot > CoplanarDotThreshold and demotes tB.
            const int slices = 8;
            var mesh = new DMesh3();
            int apex = mesh.AppendVertex(new Vector3d(0, 0, 1.0));
            var r0 = new int[slices];
            var r1 = new int[slices];
            var r2 = new int[slices];
            var r3 = new int[slices];
            var rb = new int[slices];
            double[] th = { 20.0 * Math.PI / 180.0, 42.0 * Math.PI / 180.0, 64.0 * Math.PI / 180.0, 76.0 * Math.PI / 180.0 };
            for (int i = 0; i < slices; ++i) {
                double phi = 2.0 * Math.PI * i / slices;
                double c = Math.Cos(phi), s = Math.Sin(phi);
                r0[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[0]) * c, Math.Sin(th[0]) * s, Math.Cos(th[0])));
                r1[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[1]) * c, Math.Sin(th[1]) * s, Math.Cos(th[1])));
                r2[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[2]) * c, Math.Sin(th[2]) * s, Math.Cos(th[2])));
                r3[i] = i == 0
                    ? mesh.AppendVertex(new Vector3d(0.35, 0.0, 0.20))
                    : mesh.AppendVertex(new Vector3d(Math.Sin(th[3]) * c, Math.Sin(th[3]) * s, Math.Cos(th[3])));
                rb[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[3]) * c, Math.Sin(th[3]) * s, 0.0));
            }
            int botCenter = mesh.AppendVertex(new Vector3d(0, 0, 0.0));

            int tA = -1, tB = -1;
            for (int i = 0; i < slices; ++i) {
                int i1 = (i + 1) % slices;
                mesh.AppendTriangle(apex, r0[i], r0[i1]);
                mesh.AppendTriangle(r0[i], r1[i], r1[i1]);
                mesh.AppendTriangle(r0[i], r1[i1], r0[i1]);
                int taId = mesh.AppendTriangle(r1[i], r2[i], r2[i1]);
                int tbId = mesh.AppendTriangle(r1[i], r2[i1], r1[i1]);
                if (i == 0) {
                    tA = taId;
                    tB = tbId;
                }
                mesh.AppendTriangle(r2[i], r3[i], r3[i1]);
                mesh.AppendTriangle(r2[i], r3[i1], r2[i1]);
                mesh.AppendTriangle(r3[i], rb[i], rb[i1]);
                mesh.AppendTriangle(r3[i], rb[i1], r3[i1]);
                mesh.AppendTriangle(botCenter, rb[i1], rb[i]);
            }

            Vector3d nB = (mesh.GetVertex(r2[1]) - mesh.GetVertex(r1[0])).Cross(mesh.GetVertex(r1[1]) - mesh.GetVertex(r1[0])).Normalized;
            mesh.SetVertex(r2[0], mesh.GetVertex(r2[0]) - 3e-6 * nB);
            Vector3d nA = (mesh.GetVertex(r2[0]) - mesh.GetVertex(r1[0])).Cross(mesh.GetVertex(r2[1]) - mesh.GetVertex(r1[0])).Normalized;
            Assert.True(nA.Dot(nB) > MeshMiteredOffset.CoplanarDotThreshold);
            Assert.NotEqual(0, ExactPredicates.Orient3d(
                mesh.GetVertex(r1[0]), mesh.GetVertex(r2[1]), mesh.GetVertex(r1[1]), mesh.GetVertex(r2[0])));

            var preventMerge = new HashSet<long> { TriPairKey(tA, tB) };
            var data = BuildBisectorCapsForTestMesh(mesh, preventMerge, dWork: 0.08, miterLimit: 4.0);
            Assert.NotNull(data);
            Assert.True(data.InteriorCoreVertCount > 0);
            Assert.False(data.IsCapVert[r2[0]]);
            Assert.False(data.IsCoreFace[tA]);
            Assert.True(data.IsCoreFace[tB], "Step 2b must not demote core face tB across a distinct split-patch edge (kills M9)");
        }

        [Fact]
        public void CollectViolatedUmbrellaPlanes_TwoDistinctViolatedEndpointPlanesWithinCoplanarThreshold_ClipsAgainstBoth()
        {
            // M13 killer: two distinct endpoint capping planes n3 (patch 2) and n4 (patch 3) at pa=(0,0,0)
            // both violate the acute wedge miter and satisfy n3.Dot(n4) > CoplanarDotThreshold.
            // Option 2 retains both clipPlanes entries so every emitted vertex satisfies n4.(p - pa) <= d + eps;
            // Mutant M13 deduplicates n4 as a duplicate of n3, leaving vertices protruding past n4 by ~6e-6.
            var dst = new DMesh3();
            var pa = new Vector3d(0.0, 0.0, 0.0);
            var pb = new Vector3d(1.0, 0.0, 0.0);
            var pc0 = new Vector3d(0.0, 1.0, 0.0);
            var n1 = Vector3d.AxisZ;
            var n2 = new Vector3d(0.0, Math.Sin(0.01), -Math.Cos(0.01));
            var n3 = new Vector3d(-0.5, 0.5, Math.Sqrt(0.5)).Normalized;
            var n4 = new Vector3d(-0.5, 0.5 + 1e-5, Math.Sqrt(0.5)).Normalized;
            Assert.True(n3.Dot(n4) > MeshMiteredOffset.CoplanarDotThreshold);

            const double d = 0.05;
            var faceNormals = new[] { n1, n2, n3, n4 };
            var patchId = new[] { 0, 1, 2, 3 };
            var vertUmbrellas = new List<List<int>>[2];
            vertUmbrellas[0] = new List<List<int>> { new List<int> { 0, 1, 2, 3 } };
            vertUmbrellas[1] = new List<List<int>> { new List<int> { 0, 1 } };

            long Key(int v, int t) => (((long)v) << 32) | (uint)t;
            var vertTriToUmb = new Dictionary<long, int> {
                [Key(0, 0)] = 0,
                [Key(0, 1)] = 0,
                [Key(0, 2)] = 0,
                [Key(0, 3)] = 0,
                [Key(1, 0)] = 0,
                [Key(1, 1)] = 0
            };

            bool nonPos = false;
            bool ok = MeshMiteredOffset.emit_edge_wedge(
                dst, pa, pb, idA: 0, idB: 1, pc0, n1, n2,
                d: d, miterLimit: 250.0, isNegSide: false, refTriA: 0, refTriB: 1,
                vertUmbrellas, vertTriToUmb, faceNormals,
                out _, out _, out bool wasEndpointClipped, ref nonPos, patchId);

            Assert.True(ok);
            Assert.True(wasEndpointClipped);
            double maxExcess = double.NegativeInfinity;
            foreach (int vid in dst.VertexIndices())
                maxExcess = Math.Max(maxExcess, n4.Dot(dst.GetVertex(vid) - pa) - d);
            Assert.True(maxExcess <= 1e-8, $"emitted wedge protruded past distinct clip plane n4 by {maxExcess:E3} (kills M13)");
        }
    }
}
