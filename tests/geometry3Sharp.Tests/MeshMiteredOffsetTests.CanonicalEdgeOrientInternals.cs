// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshMiteredOffsetTests_CanonicalEdgeOrientInternals
    {
        static int BuildManifoldData(
            DMesh3 mesh, out Vector3d[] workVerts, out List<Index3i> tris,
            out bool[] faceValid, out int[] patchId, out Vector3d[] faceNormal,
            out Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>> edgeInc,
            out List<int>[] vertTris, out List<List<int>>[] vertUmbrellas, out Dictionary<long, int> vertTriToUmb)
        {
            int nv = mesh.MaxVertexID;
            int nt = mesh.MaxTriangleID;
            Assert.Equal(mesh.VertexCount, nv);
            Assert.Equal(mesh.TriangleCount, nt);

            workVerts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i)
                workVerts[i] = mesh.GetVertex(i);

            tris = new List<Index3i>(nt);
            faceValid = new bool[nt];
            faceNormal = new Vector3d[nt];
            vertTris = new List<int>[nv];
            for (int i = 0; i < nv; ++i)
                vertTris[i] = new List<int>();

            long EdgeKey(int a, int b) => a < b ? ((((long)a) << 32) | (uint)b) : ((((long)b) << 32) | (uint)a);
            long VtKey(int vv, int tt) => (((long)vv) << 32) | (uint)tt;
            var edgeIncLocal = new Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>>();
            void AddEdge(int tri, int a, int b, int opp)
            {
                long k = EdgeKey(a, b);
                if (!edgeIncLocal.TryGetValue(k, out var list))
                    edgeIncLocal[k] = list = new List<MeshMiteredOffset.HalfEdgeInc>(2);
                list.Add(new MeshMiteredOffset.HalfEdgeInc { tri = tri, u = a, v = b, opp = opp });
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
            edgeInc = edgeIncLocal;

            var coplanarAdj = new List<int>[nt];
            for (int t = 0; t < nt; ++t)
                coplanarAdj[t] = new List<int>(3);

            foreach (var kv in edgeIncLocal) {
                Assert.Equal(2, kv.Value.Count);
                var e0 = kv.Value[0];
                var e1 = kv.Value[1];
                Assert.True(e0.u == e1.v && e0.v == e1.u);
                AddLink(e0.u, e0.tri, e1.tri);
                AddLink(e0.v, e0.tri, e1.tri);
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > MeshMiteredOffset.CoplanarDotThreshold) {
                    coplanarAdj[e0.tri].Add(e1.tri);
                    coplanarAdj[e1.tri].Add(e0.tri);
                }
            }

            patchId = new int[nt];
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

            vertUmbrellas = new List<List<int>>[nv];
            vertTriToUmb = new Dictionary<long, int>();
            for (int vid = 0; vid < nv; ++vid) {
                var visited = new HashSet<int>();
                var umbs = new List<List<int>>();
                foreach (int startTri in vertTris[vid]) {
                    if (!visited.Add(startTri)) continue;
                    var umb = new List<int> { startTri };
                    var q = new Queue<int>();
                    q.Enqueue(startTri);
                    while (q.Count > 0) {
                        int cur = q.Dequeue();
                        if (!vertAdj.TryGetValue(VtKey(vid, cur), out var nbs)) continue;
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
                        vertTriToUmb[VtKey(vid, tid)] = ui;
                }
                vertUmbrellas[vid] = umbs;
            }
            return nextPatch;
        }

        static int BuildBipyramidWithCoreSphere(
            Vector3d[] ringW, Vector3d sPos, out Vector3d[] workVerts, out List<Index3i> tris,
            out bool[] faceValid, out int[] patchId, out Vector3d[] faceNormal,
            out Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>> edgeInc,
            out List<int>[] vertTris, out List<List<int>>[] vertUmbrellas, out Dictionary<long, int> vertTriToUmb)
        {
            var mesh = new DMesh3();
            int v = mesh.AppendVertex(Vector3d.Zero);
            var wIds = new int[ringW.Length];
            for (int i = 0; i < ringW.Length; ++i)
                wIds[i] = mesh.AppendVertex(ringW[i]);
            int s = mesh.AppendVertex(sPos);

            for (int i = 0; i < ringW.Length; ++i)
                mesh.AppendTriangle(v, wIds[i], wIds[(i + 1) % ringW.Length]);
            for (int i = 0; i < ringW.Length; ++i)
                mesh.AppendTriangle(s, wIds[(i + 1) % ringW.Length], wIds[i]);

            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(10.0, 0.0, 0.0));
            var vMap = new int[sphere.MaxVertexID];
            foreach (int sv in sphere.VertexIndices())
                vMap[sv] = mesh.AppendVertex(sphere.GetVertex(sv));
            foreach (int st in sphere.TriangleIndices()) {
                Index3i f = sphere.GetTriangle(st);
                mesh.AppendTriangle(vMap[f.a], vMap[f.b], vMap[f.c]);
            }

            return BuildManifoldData(
                mesh, out workVerts, out tris, out faceValid, out patchId, out faceNormal,
                out edgeInc, out vertTris, out vertUmbrellas, out vertTriToUmb);
        }

        [Fact]
        public void ManifoldEdgeOrient_MatchesContractAcrossSameHemisphereObtuseAndRazor()
        {
            // 1. Same-hemisphere canonical dihedral flip at non-zero pa (kills M1, M2, M4, M5):
            // Raw vertices curve toward -Z (Orient3d == -1), while canonical normals at angle 4e-5 rad
            // (< CoplanarDotThreshold) curve toward +Z (+1).
            var pa = new Vector3d(10.0, 20.0, 30.0);
            var pb = pa + new Vector3d(1.0, 0.0, 0.0);
            var pc0 = pa + new Vector3d(0.0, 1.0, -1e-6);
            var pc1 = pa + new Vector3d(0.0, -1.0, -2e-6);
            var n0 = new Vector3d(0.0, -2e-5, 1.0).Normalized;
            var n1 = new Vector3d(0.0, +2e-5, 1.0).Normalized;
            Assert.True(n0.Dot(n1) > 0.0);
            Assert.True(n0.Dot(n1) < MeshMiteredOffset.CoplanarDotThreshold);
            Assert.Equal(-1, ExactPredicates.Orient3d(pa, pb, pc0, pc1));
            Assert.Equal(+1, MeshMiteredOffset.manifold_edge_orient(pa, pb, pc0, pc1, n0, n1));

            // Half-edge reversal preserves dihedral sign; swapping only adjacent sides negates it.
            Assert.Equal(+1, MeshMiteredOffset.manifold_edge_orient(pb, pa, pc1, pc0, n1, n0));
            Assert.Equal(-1, MeshMiteredOffset.manifold_edge_orient(pa, pb, pc1, pc0, n1, n0));

            // 2. Longitudinal-only normal difference along the edge axis produces 0 even if raw vertices perturb Z.
            var lon0 = new Vector3d(1e-5, 0.0, 1.0).Normalized;
            var lon1 = new Vector3d(-1e-5, 0.0, 1.0).Normalized;
            Assert.NotEqual(0, ExactPredicates.Orient3d(pa, pb, pc0, pc1));
            Assert.Equal(0, MeshMiteredOffset.manifold_edge_orient(pa, pb, pc0, pc1, lon0, lon1));

            // 3. Exact 180-degree razor fold (n0.Dot(n1) <= 0.0) with 1-ulp lateral noise on n1 must stay 0 (kills M3).
            var z0 = Vector3d.Zero;
            var e1 = new Vector3d(1.0, 0.0, 0.0);
            var q0 = new Vector3d(0.0, 1.0, 0.0);
            var q1 = new Vector3d(0.0, 1.0, 0.0);
            var rz0 = new Vector3d(0.0, 0.0, 1.0);
            var rz1 = new Vector3d(0.0, 1e-16, -1.0).Normalized;
            Assert.True(rz0.Dot(rz1) <= 0.0);
            Assert.Equal(0, ExactPredicates.Orient3d(z0, e1, q0, q1));
            Assert.NotEqual(0, -ExactPredicates.Orient3d(Vector3d.Zero, e1 - z0, rz0, rz1));
            Assert.Equal(0, MeshMiteredOffset.manifold_edge_orient(z0, e1, q0, q1, rz0, rz1));

            // 4. Thin blade folding slightly past 180 degrees keeps exact raw Orient3d sign (kills M3, M5).
            var blade1 = new Vector3d(0.0, 1.0, -1e-12);
            var oppN0 = new Vector3d(0.0, 0.0, 1.0);
            var oppN1 = new Vector3d(0.0, 0.0, -1.0);
            Assert.True(oppN0.Dot(oppN1) <= 0.0);
            Assert.Equal(-1, ExactPredicates.Orient3d(z0, e1, q0, blade1));
            Assert.Equal(-1, MeshMiteredOffset.manifold_edge_orient(z0, e1, q0, blade1, oppN0, oppN1));
        }

        [Fact]
        public void BisectorCaps_Step1_CanonicalDihedralFlip_ChecksEndpointClipOnCanonicalSide()
        {
            // Pyramid apex v=0 with spoke w1=(0,1,0) whose raw vertices (w0, w1, w2) lie exact on z=0
            // (raw Orient3d == 0), while canonical normals fn[t0..t3] align their intersection rays
            // within dot > 0.999 of ringW and make (v, w1) convex (orient == -1) with miter violated by n2/n3.
            // Canonical Step 1 catches the endpoint clip on w1 (IsCapVert[0] == false);
            // Mutant M6 sees raw Orient3d == 0, skips the clip check on w1, and sets IsCapVert[0] == true (kills M6).
            Vector3d n0 = new Vector3d(+0.09, 0.0, 1.0).Normalized;
            Vector3d n1 = new Vector3d(-0.09, 0.0, 1.0).Normalized;
            Vector3d n2 = new Vector3d(-0.01, -0.015, 1.0).Normalized;
            Vector3d n3 = new Vector3d(+0.01, -0.015, 1.0).Normalized;
            Vector3d r0 = n0.Cross(n3).Normalized;
            Vector3d r2 = n2.Cross(n1).Normalized;
            Vector3d r3 = n3.Cross(n2).Normalized;
            var ringW = new[] {
                new Vector3d(r0.x, r0.y, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(r2.x, r2.y, 0.0),
                r3,
            };
            int nextP = BuildBipyramidWithCoreSphere(
                ringW, new Vector3d(0.0, 0.0, -1.0),
                out var workVerts, out var tris, out var faceValid, out var patchId, out var faceNormal,
                out var edgeInc, out var vertTris, out var vertUmbrellas, out var vertTriToUmb);

            // Assign distinct patchIds and canonical normals n0..n3 to the top fan t0..t3.
            faceNormal[0] = n0;
            faceNormal[1] = n1;
            faceNormal[2] = n2;
            faceNormal[3] = n3;
            for (int t = 0; t < 4; ++t)
                patchId[t] = nextP + t;

            Assert.Equal(0, ExactPredicates.Orient3d(workVerts[0], workVerts[2], workVerts[3], workVerts[1]));
            Assert.Equal(-1, MeshMiteredOffset.manifold_edge_orient(
                workVerts[0], workVerts[2], workVerts[3], workVerts[1], faceNormal[1], faceNormal[0]));

            var op = new MeshMiteredOffset { BisectorCapsSkipYieldGate = true };
            var data = op.build_bisector_caps(
                workVerts, tris, faceValid, faceNormal, patchId, edgeInc,
                vertTris, vertUmbrellas, vertTriToUmb, vertBoundaryEdges: null,
                dWork: 0.05, miterLimit: 4.0, doPos: true, doNeg: true);

            Assert.NotNull(data);
            Assert.True(data.InteriorCoreVertCount > 0);
            Assert.False(data.IsCapVert[0], "Step 1 must run endpoint clip on the canonical +n convex edge w1 (kills M6)");
        }

        [Fact]
        public void BisectorCaps_Step2b_CanonicalLongitudinalZero_DemotesAdjacentCoreFace()
        {
            // Closed 4-ring smooth dome with border face tA=(r1[0], r2[1], r1[1]) and core face tB=(r0[0], r1[0], r1[1])
            // sharing axis-aligned Y edge (r1[0], r1[1]). Raw vertices around (r1[0], r1[1]) curve smoothly (raw Orient3d != 0),
            // while canonical normals of tA and tB differ ONLY symmetrically in Y along (r1[0], r1[1]) within
            // CoplanarDotThreshold (exact manifold_edge_orient == 0). Step 2b treats the edge as flat and demotes core face tB;
            // Mutant M7 leaves IsCoreFace[tB] == true (kills M7).
            const int slices = 8;
            double[] th = {
                29.0 * Math.PI / 180.0,
                29.8 * Math.PI / 180.0,
                30.2 * Math.PI / 180.0,
                58.0 * Math.PI / 180.0,
            };

            var mesh = new DMesh3();
            int apex = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            var r0 = new int[slices];
            var r1 = new int[slices];
            var r2 = new int[slices];
            var r3 = new int[slices];
            var rb = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double phi = (2.0 * i - 1.0) * Math.PI / slices;
                double c = Math.Cos(Math.Abs(phi)), s = Math.Sin(phi);
                r0[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[0]) * c, Math.Sin(th[0]) * s, Math.Cos(th[0])));
                r1[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[1]) * c, Math.Sin(th[1]) * s, Math.Cos(th[1])));
                r2[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[2]) * c, Math.Sin(th[2]) * s, Math.Cos(th[2])));
                Vector3d p3 = i == 1
                    ? new Vector3d(0.25 * c, 0.25 * s, 0.20)
                    : new Vector3d(Math.Sin(th[3]) * c, Math.Sin(th[3]) * s, Math.Cos(th[3]));
                r3[i] = mesh.AppendVertex(p3);
                rb[i] = mesh.AppendVertex(new Vector3d(Math.Sin(th[3]) * c, Math.Sin(th[3]) * s, 0.0));
            }
            // Enforce exact bit-for-bit x and z equality across r1[0], r1[1] so (r1[1] - r1[0]) is purely along +Y.
            Vector3d p1_0 = mesh.GetVertex(r1[0]);
            mesh.SetVertex(r1[1], new Vector3d(p1_0.x, -p1_0.y, p1_0.z));

            int botC = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));

            int tA = -1, tB = -1;
            for (int i = 0; i < slices; ++i) {
                int i1 = (i + 1) % slices;
                mesh.AppendTriangle(apex, r0[i], r0[i1]);
                int q0 = mesh.AppendTriangle(r0[i], r1[i], r1[i1]);
                mesh.AppendTriangle(r0[i], r1[i1], r0[i1]);
                mesh.AppendTriangle(r1[i], r2[i], r2[i1]);
                int m1 = mesh.AppendTriangle(r1[i], r2[i1], r1[i1]);
                if (i == 0) {
                    tB = q0;
                    tA = m1;
                }
                mesh.AppendTriangle(r2[i], r3[i], r3[i1]);
                mesh.AppendTriangle(r2[i], r3[i1], r2[i1]);
                mesh.AppendTriangle(r3[i], rb[i], rb[i1]);
                mesh.AppendTriangle(r3[i], rb[i1], r3[i1]);
                mesh.AppendTriangle(botC, rb[i1], rb[i]);
            }

            BuildManifoldData(
                mesh, out var workVerts, out var tris, out var faceValid, out var patchId, out var faceNormal,
                out var edgeInc, out var vertTris, out var vertUmbrellas, out var vertTriToUmb);

            int pB = patchId[tB];
            int pA = patchId[tA];
            Assert.NotEqual(pA, pB);

            // Override canonical normals for all faces in patch pB and pA with exact Y-symmetric perturbations of tB's normal
            // so (faceNormal[tB] x faceNormal[tA]) lies purely in XZ perpendicular to (r1[1] - r1[0]) = (0, dy, 0).
            Vector3d baseN = faceNormal[tB];
            Vector3d newNB = new Vector3d(baseN.x, +4e-6, baseN.z).Normalized;
            Vector3d newNA = new Vector3d(baseN.x, -4e-6, baseN.z).Normalized;
            for (int t = 0; t < tris.Count; ++t) {
                if (patchId[t] == pB)
                    faceNormal[t] = newNB;
                else if (patchId[t] == pA)
                    faceNormal[t] = newNA;
            }
            Assert.True(faceNormal[tA].Dot(faceNormal[tB]) > MeshMiteredOffset.CoplanarDotThreshold);
            Assert.NotEqual(0, ExactPredicates.Orient3d(workVerts[r1[0]], workVerts[r1[1]], workVerts[r0[0]], workVerts[r2[1]]));
            Assert.Equal(0, MeshMiteredOffset.manifold_edge_orient(
                workVerts[r1[0]], workVerts[r1[1]], workVerts[r0[0]], workVerts[r2[1]], faceNormal[tB], faceNormal[tA]));

            var op = new MeshMiteredOffset { BisectorCapsSkipYieldGate = true };
            var data = op.build_bisector_caps(
                workVerts, tris, faceValid, faceNormal, patchId, edgeInc,
                vertTris, vertUmbrellas, vertTriToUmb, vertBoundaryEdges: null,
                dWork: 0.01, miterLimit: 4.0, doPos: true, doNeg: true);

            Assert.NotNull(data);
            Assert.True(data.InteriorCoreVertCount > 0);
            Assert.True(data.IsCapVert[r0[0]]);
            Assert.True(data.IsCapVert[r1[0]]);
            Assert.True(data.IsCapVert[r1[1]]);
            Assert.False(data.IsCapVert[r2[1]]);
            Assert.False(data.IsCoreFace[tA]);
            Assert.False(data.IsCoreFace[tB], "Step 2b must demote tB across canonical longitudinal-only zero edge (kills M7)");
        }

        [Fact]
        public void BisectorCaps_DistributiveCap_CanonicalDihedralFlip_UsesCanonicalEdgeType()
        {
            // 4-triangle fan around v=0=(0,0,0) with patchId={0,1,2,3}:
            // Raw vertices give Orient3d = [+0.3, +2e-5, +0.3, -0.15] => edgeType = [-1, -1, -1, +1] (1 group => null under M8).
            // Canonical normals fn[0], fn[1] flip edge 1 (v, w1) to orient < 0 (edgeType[1] = +1) => [-1, +1, -1, +1]
            // (2 groups => non-null valid distributive cap). Kills M8.
            Vector3d[] verts = {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, -0.5, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(-1.0, 0.0, +2e-5),
                new Vector3d(-0.2, -1.0, +0.3),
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
            Assert.True(ExactPredicates.Orient3d(verts[0], verts[cycW[1]], verts[cycW[2]], verts[cycW[0]]) > 0);

            // Tilt fn[0] and fn[1] so edge (0, cycW[1]) is canonically convex (+n convex, o < 0 => edgeType = +1)
            // while keeping all four fan normals consistent on the +Z dome.
            fn[0] = new Vector3d(+3e-5, 0.0, 1.0).Normalized;
            fn[1] = new Vector3d(-1e-5, 0.0, 1.0).Normalized;
            Assert.True(MeshMiteredOffset.manifold_edge_orient(
                verts[0], verts[cycW[1]], verts[cycW[2]], verts[cycW[0]], fn[1], fn[0]) < 0);

            int[] patchId = { 0, 1, 2, 3 };
            var posCap = MeshMiteredOffset.build_vertex_distributive_cap(
                0, cycF, cycW, verts, fn, patchId, d: 0.05, rhs: +1.0, B: 64.0, maxNormR: 3.99);
            Assert.NotNull(posCap);
            Assert.Equal(4, posCap.Count);
        }
    }
}
