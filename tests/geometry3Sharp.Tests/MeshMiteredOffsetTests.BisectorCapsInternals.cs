// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal unit tests and A/B equivalence checks for #2299 bisector-cap decomposition,
    /// kept separate from <see cref="MeshMiteredOffsetTests_BisectorCaps"/> so
    /// tools/new_tests_on_base.py can compile and run the public-API tests against origin/master.
    /// </summary>
    public class MeshMiteredOffsetTests_BisectorCapsInternals
    {
        static DMesh3 MakeSingleSphere(int edgeVertices, double radius = 0.6)
        {
            return new Sphere3Generator_NormalizedCube {
                Radius = radius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeTwoIntersectingSpheres(int edgeVertices)
        {
            DMesh3 s1 = MakeSingleSphere(edgeVertices, 0.6);
            DMesh3 s2 = MakeSingleSphere(edgeVertices, 0.5);
            MeshTransforms.Translate(s2, new Vector3d(0.7, 0.2, 0.1));
            var eb = new ExactMeshBoolean(s1, s2, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        static DMesh3 MakeTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.35)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j;
                    int b = i1 * minorSegs + j;
                    int c = i1 * minorSegs + j1;
                    int d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static DMesh3 MakeOpenHemisphere(int edgeVertices, double radius = 0.6)
        {
            DMesh3 sphere = MakeSingleSphere(edgeVertices, radius);
            var hemi = new DMesh3();
            var vmap = new Dictionary<int, int>();
            int MapV(int vid)
            {
                if (!vmap.TryGetValue(vid, out int nid)) {
                    nid = hemi.AppendVertex(sphere.GetVertex(vid));
                    vmap[vid] = nid;
                }
                return nid;
            }
            foreach (int tid in sphere.TriangleIndices()) {
                Index3i f = sphere.GetTriangle(tid);
                Vector3d c = (sphere.GetVertex(f.a) + sphere.GetVertex(f.b) + sphere.GetVertex(f.c)) / 3.0;
                if (c.z >= 0.0)
                    hemi.AppendTriangle(MapV(f.a), MapV(f.b), MapV(f.c));
            }
            return hemi;
        }

        static double SignedVolume(DMesh3 mesh)
        {
            double v = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                v += mesh.GetVertex(f.a).Dot(mesh.GetVertex(f.b).Cross(mesh.GetVertex(f.c)));
            }
            return v / 6.0;
        }

        static double HausdorffApprox(DMesh3 a, DMesh3 b)
        {
            double MaxOneWay(DMesh3 src, DMesh3 dst)
            {
                var tree = new DMeshAABBTree3(dst, autoBuild: true);
                double maxD = 0.0;
                foreach (int vid in src.VertexIndices()) {
                    Vector3d p = src.GetVertex(vid);
                    int nearT = tree.FindNearestTriangle(p);
                    double d = Math.Sqrt(MeshQueries.TriDistanceSqr(dst, nearT, p));
                    if (d > maxD) maxD = d;
                }
                return maxD;
            }
            return Math.Max(MaxOneWay(a, b), MaxOneWay(b, a));
        }

        static DMesh3 MakeIcosphere(int subdivisions, double radius = 0.6)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            Vector3d[] raw = {
                new Vector3d(-1,  phi, 0), new Vector3d( 1,  phi, 0), new Vector3d(-1, -phi, 0), new Vector3d( 1, -phi, 0),
                new Vector3d( 0, -1,  phi), new Vector3d( 0,  1,  phi), new Vector3d( 0, -1, -phi), new Vector3d( 0,  1, -phi),
                new Vector3d( phi, 0, -1), new Vector3d( phi, 0,  1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0,  1)
            };
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            var verts = new List<Vector3d>(raw.Length);
            for (int i = 0; i < raw.Length; ++i) verts.Add(raw[i].Normalized * radius);
            var tris = new List<Index3i>(20);
            for (int i = 0; i < 20; ++i) tris.Add(new Index3i(faces[i, 0], faces[i, 1], faces[i, 2]));
            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<(int, int), int>();
                int Mid(int a, int b)
                {
                    var k = a < b ? (a, b) : (b, a);
                    if (midCache.TryGetValue(k, out int id)) return id;
                    id = verts.Count;
                    verts.Add((verts[a] + verts[b]).Normalized * radius);
                    midCache[k] = id;
                    return id;
                }
                var next = new List<Index3i>(tris.Count * 4);
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i f = tris[i];
                    int ab = Mid(f.a, f.b), bc = Mid(f.b, f.c), ca = Mid(f.c, f.a);
                    next.Add(new Index3i(f.a, ab, ca)); next.Add(new Index3i(f.b, bc, ab));
                    next.Add(new Index3i(f.c, ca, bc)); next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }
            var mesh = new DMesh3();
            for (int i = 0; i < verts.Count; ++i) mesh.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Count; ++i) mesh.AppendTriangle(tris[i]);
            return mesh;
        }

        void CheckAB(string name, DMesh3 input, double d, bool expectTwoPatches, double maxHdFactor, double minPieceReduction = 2.0)
        {
            var on = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                BisectorCapsEnabled = true
            };
            var off = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                BisectorCapsEnabled = false
            };
            Assert.True(on.Compute(), $"{name} ON: {on.Status} {on.Error}");
            Assert.True(off.Compute(), $"{name} OFF: {off.Status} {off.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(off.Result, true));

            Assert.True(on.BisectorCapVertexCount > 0, $"{name}: expected bisector caps active");
            Assert.Equal(0, off.BisectorCapVertexCount);
            if (minPieceReduction > 0.0) {
                Assert.True(on.BooleanPieces * minPieceReduction < off.BooleanPieces,
                    $"{name}: expected >{minPieceReduction:F1}x fewer pieces (on={on.BooleanPieces}, off={off.BooleanPieces})");
                Assert.True(on.BooleanPatches * minPieceReduction < off.BooleanPatches,
                    $"{name}: expected >{minPieceReduction:F1}x fewer patches (on={on.BooleanPatches}, off={off.BooleanPatches})");
            }
            if (expectTwoPatches)
                Assert.Equal(2, on.BooleanPatches);

            double vOn = SignedVolume(on.Result);
            double vOff = SignedVolume(off.Result);
            double relDiff = Math.Abs(vOn - vOff) / Math.Abs(vOff);
            Assert.True(relDiff < 1e-5, $"{name}: volume relDiff={relDiff:E3} (on={vOn:F8}, off={vOff:F8})");

            double hd = HausdorffApprox(on.Result, off.Result);
            Assert.True(hd < maxHdFactor * d, $"{name}: Hausdorff={hd:E3} (limit={maxHdFactor * d:E3}, d={d})");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void BisectorCaps_MatchesLegacyPath_OnClosedSmoothManifolds()
        {
            // Purely convex icosphere: exact distributive cap matches legacy corner intersection within SafeRounding tolerance (~1.7e-4*d).
            CheckAB("Icosphere subdiv=1", MakeIcosphere(1), 0.02, expectTwoPatches: true, maxHdFactor: 5e-4, minPieceReduction: 5.0);
            // Mixed convex/shallow-saddle meshes: distributive law unions concave pairs instead of legacy's
            // all-planes corner intersection, differing locally at saddle apices within SafeRounding's 0.05*d bound.
            CheckAB("SingleSphere ev=4", MakeSingleSphere(4), 0.02, expectTwoPatches: true, maxHdFactor: 0.05, minPieceReduction: 5.0);
            CheckAB("Torus 8x6", MakeTorus(8, 6), 0.02, expectTwoPatches: true, maxHdFactor: 0.05, minPieceReduction: 5.0);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void BisectorCaps_MatchesLegacyPath_OnBorderedCurvedMeshes()
        {
            CheckAB("TwoSpheres ev=4", MakeTwoIntersectingSpheres(4), 0.02, expectTwoPatches: false, maxHdFactor: 0.05, minPieceReduction: 1.2);
            // OpenHemisphere(ev=4) has only 4 interior core vertices surrounded by 16 border-ring faces (which also
            // emit standard prisms for unconditional concave border coverage); verify exact A/B geometry equivalence.
            CheckAB("OpenHemisphere ev=4", MakeOpenHemisphere(4), 0.02, expectTwoPatches: false, maxHdFactor: 0.05, minPieceReduction: 0.0);
        }

        static DMesh3 MakeNarrowRimDome(bool closedWithVerticalWall)
        {
            // Smooth dome of radius 1: apex (0 deg), ring 1 (22 deg), ring 2 (46 deg), narrow ring 3 (46.85 deg,
            // altitude h_1 ~ 0.015 < d * sin(24 deg) ~ 0.041 at d = 0.1). Tests Needed #1 border-transition coverage.
            const int slices = 8;
            double[] thetas = { 22.0 * Math.PI / 180.0, 46.0 * Math.PI / 180.0, 46.85 * Math.PI / 180.0 };
            var mesh = new DMesh3();
            int apex = mesh.AppendVertex(new Vector3d(0, 0, 1.0));
            var rings = new int[thetas.Length][];
            for (int r = 0; r < thetas.Length; ++r) {
                rings[r] = new int[slices];
                double sr = Math.Sin(thetas[r]), cr = Math.Cos(thetas[r]);
                for (int i = 0; i < slices; ++i) {
                    double phi = 2.0 * Math.PI * i / slices;
                    rings[r][i] = mesh.AppendVertex(new Vector3d(sr * Math.Cos(phi), sr * Math.Sin(phi), cr));
                }
            }
            for (int i = 0; i < slices; ++i) {
                int i1 = (i + 1) % slices;
                mesh.AppendTriangle(apex, rings[0][i], rings[0][i1]);
                for (int r = 0; r < thetas.Length - 1; ++r) {
                    mesh.AppendTriangle(rings[r][i], rings[r + 1][i], rings[r + 1][i1]);
                    mesh.AppendTriangle(rings[r][i], rings[r + 1][i1], rings[r][i1]);
                }
            }
            if (closedWithVerticalWall) {
                var botRing = new int[slices];
                double sr = Math.Sin(thetas[thetas.Length - 1]);
                for (int i = 0; i < slices; ++i) {
                    double phi = 2.0 * Math.PI * i / slices;
                    botRing[i] = mesh.AppendVertex(new Vector3d(sr * Math.Cos(phi), sr * Math.Sin(phi), 0.0));
                }
                int botCenter = mesh.AppendVertex(new Vector3d(0, 0, 0.0));
                int[] lastRing = rings[thetas.Length - 1];
                for (int i = 0; i < slices; ++i) {
                    int i1 = (i + 1) % slices;
                    mesh.AppendTriangle(lastRing[i], botRing[i], botRing[i1]);
                    mesh.AppendTriangle(lastRing[i], botRing[i1], lastRing[i1]);
                    mesh.AppendTriangle(botCenter, botRing[i1], botRing[i]);
                }
            }
            return mesh;
        }

        [Fact]
        public void BisectorCaps_NarrowRimOpenAndClosedDomes_HaveZeroConcaveBorderNotch()
        {
            // Regression test for border-ring concave cutback when an adjacent non-core face has altitude
            // h_1 ~ 0.015 < d * sin(24 deg) ~ 0.041 at d = 0.1. Both open and closed variants must succeed
            // cleanly and match the legacy path without any concave V-notch.
            foreach (bool closed in new[] { false, true }) {
                DMesh3 dome = MakeNarrowRimDome(closed);
                double d = 0.1;
                var on = new MeshMiteredOffset {
                    Mesh = new DMesh3(dome),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d,
                    BisectorCapsEnabled = true
                };
                var off = new MeshMiteredOffset {
                    Mesh = new DMesh3(dome),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d,
                    BisectorCapsEnabled = false
                };
                Assert.True(on.Compute(), $"closed={closed} ON: {on.Status} {on.Error}");
                Assert.True(off.Compute(), $"closed={closed} OFF: {off.Status} {off.Error}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(off.Result, true));
                Assert.True(on.BisectorCapVertexCount > 0, $"closed={closed}: expected interior core apex");

                double vOn = SignedVolume(on.Result), vOff = SignedVolume(off.Result);
                double relDiff = Math.Abs(vOn - vOff) / Math.Abs(vOff);
                Assert.True(relDiff < 1e-4, $"closed={closed}: vol relDiff={relDiff:E3}");
                double hd = HausdorffApprox(on.Result, off.Result);
                Assert.True(hd < 1e-3 * d, $"closed={closed}: Hausdorff={hd:E3} (possible border V-notch)");
            }
        }

        static DMesh3 MakeSaddleStar(double[] zPattern)
        {
            // Smooth open hexagonal bowl around apex v0=(0,0,0) with ring-1 heights zPattern (length 6)
            // and a symmetric 12-vertex outer ring-2 (z = -0.25) so every ring-1 vertex is a smooth
            // interior cap vertex while apex v0 has the exact desired union-group product (8 vs 9).
            int n = zPattern.Length;
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            var r1 = new int[n];
            var r2 = new int[2 * n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                r1[i] = mesh.AppendVertex(new Vector3d(0.5 * Math.Cos(a), 0.5 * Math.Sin(a), zPattern[i]));
            }
            for (int i = 0; i < 2 * n; ++i) {
                double a = Math.PI * i / n;
                r2[i] = mesh.AppendVertex(new Vector3d(1.0 * Math.Cos(a), 1.0 * Math.Sin(a), -0.25));
            }
            for (int i = 0; i < n; ++i) {
                int i1 = (i + 1) % n;
                mesh.AppendTriangle(v0, r1[i], r1[i1]);
                mesh.AppendTriangle(r1[i], r2[2 * i], r2[2 * i + 1]);
                mesh.AppendTriangle(r1[i], r2[2 * i + 1], r1[i1]);
                mesh.AppendTriangle(r1[i1], r2[2 * i + 1], r2[(2 * i + 2) % (2 * n)]);
            }
            return mesh;
        }

        [Fact]
        public void BisectorCaps_UnionGroupProductCap_AcceptsProd8_AndFallsBackOnProd9()
        {
            // prod == 8 (3 groups of 2: +1,-1,+1,-1,+1,-1 monkey saddle): must activate bisector caps at apex v0.
            DMesh3 prod8 = MakeSaddleStar(new[] { -0.03, -0.07, -0.03, -0.07, -0.03, -0.07 });
            var op8 = new MeshMiteredOffset {
                Mesh = prod8,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(op8.Compute(), $"prod8: {op8.Status} {op8.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op8.Result, true));
            Assert.Equal(1, op8.BisectorCapVertexCount);

            // prod == 9 (2 groups of 3: +1,-1,-1,+1,-1,-1): exceeds cap (8) so apex falls back cleanly.
            DMesh3 prod9 = MakeSaddleStar(new[] { +0.02, -0.03, -0.03, +0.02, -0.03, -0.03 });
            var op9 = new MeshMiteredOffset {
                Mesh = prod9,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(op9.Compute(), $"prod9: {op9.Status} {op9.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op9.Result, true));
            Assert.Equal(0, op9.BisectorCapVertexCount);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void BisectorCaps_CoplanarSplitPropagation_AndFlatPatchCoupling_KillRegressions()
        {
            // SingleSphere(ev=6) has 54 coplanar edges and 48 shallow-saddle edges:
            // verifies Phase B/C/D symmetric edge-split propagation eliminates all T-junctions
            // so 100% of internal cap walls cancel (BooleanPatches == 2 even without flat simplification).
            DMesh3 single6 = MakeSingleSphere(6);
            var opSingle = new MeshMiteredOffset {
                Mesh = single6,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                SimplifyFlatRegions = false
            };
            Assert.True(opSingle.Compute(), opSingle.Error);
            Assert.Equal(single6.VertexCount, opSingle.BisectorCapVertexCount);
            Assert.Equal(2, opSingle.BooleanPatches);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opSingle.Result, true));

            // TwoSpheres(ev=4) has coplanar patches bordering the concave seam:
            // verifies Step 2b all-or-nothing coplanar patch coupling prevents wedge voids
            // that otherwise expose the +n corner back-stop plane at ~0.008*d..0.01*d.
            DMesh3 two4 = MakeTwoIntersectingSpheres(4);
            var opTwo4 = new MeshMiteredOffset {
                Mesh = two4,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(opTwo4.Compute(), opTwo4.Error);
            Assert.True(opTwo4.BisectorCapVertexCount > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opTwo4.Result, true));
        }

        [Fact]
        public void BisectorCaps_SharpBox_LowMiterLimit_AndReuseReset_FallBackCleanly()
        {
            // Sharp 90-degree box corners have n_i . nAvg = 1/sqrt(3) ~ 0.577 <= 0.70 -> standard path.
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var boxOp = new MeshMiteredOffset {
                Mesh = box,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.1
            };
            Assert.True(boxOp.Compute(), boxOp.Error);
            Assert.Equal(0, boxOp.BisectorCapVertexCount);
            Assert.Equal(44, boxOp.PolyhedraCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(boxOp.Result, true));

            // Very tight MiterLimit = 1.001 forces bevel clamping on every edge -> clean fallback.
            DMesh3 sphere = MakeSingleSphere(4);
            var clampOp = new MeshMiteredOffset {
                Mesh = sphere,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                MiterLimit = 1.001
            };
            Assert.True(clampOp.Compute(), clampOp.Error);
            Assert.Equal(0, clampOp.BisectorCapVertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clampOp.Result, true));

            // Instance reuse: switching from DoubleSided (bisector caps active) to Outward must reset BisectorCapVertexCount to 0.
            var reuseOp = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(reuseOp.Compute(), reuseOp.Error);
            Assert.Equal(sphere.VertexCount, reuseOp.BisectorCapVertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reuseOp.Result, true));

            reuseOp.Mesh = new DMesh3(box);
            reuseOp.Mode = MeshMiteredOffset.OffsetModes.Outward;
            reuseOp.Distance = 0.1;
            Assert.True(reuseOp.Compute(), reuseOp.Error);
            Assert.Equal(0, reuseOp.BisectorCapVertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reuseOp.Result, true));
        }

        [Fact]
        public void BisectorCaps_ExactPowerOfTwoScale_IsBitIdentical()
        {
            DMesh3 sphere4 = MakeSingleSphere(4);
            double d = 0.02;
            var baseOp = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere4),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(baseOp.Compute(), baseOp.Error);
            Assert.Equal(sphere4.VertexCount, baseOp.BisectorCapVertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseOp.Result, true));

            foreach (double scale in new[] { 1.0 / 32.0, 32.0 }) {
                var scaled = new DMesh3(sphere4);
                MeshTransforms.Scale(scaled, scale);
                var op = new MeshMiteredOffset {
                    Mesh = scaled,
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d * scale
                };
                Assert.True(op.Compute(), $"scale={scale}: {op.Status} {op.Error}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
                Assert.Equal(baseOp.BisectorCapVertexCount, op.BisectorCapVertexCount);
                Assert.Equal(baseOp.BooleanPieces, op.BooleanPieces);
                Assert.Equal(baseOp.BooleanPatches, op.BooleanPatches);
                Assert.Equal(baseOp.PolyhedraCount, op.PolyhedraCount);

                var unscaled = new DMesh3(op.Result);
                MeshTransforms.Scale(unscaled, 1.0 / scale);
                Assert.Equal("", Invariance.Difference(baseOp.Result, unscaled));
            }
        }
    }
}
