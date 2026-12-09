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

        static DMesh3 MakeOpenWaveSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * Math.Sin(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            }
            return m;
        }

        void CheckAB(string name, DMesh3 input, double d, bool expectTwoPatches, double maxHdFactor, double minPieceReduction = 2.0, bool skipYieldGate = false)
        {
            var on = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                BisectorCapsEnabled = true,
                BisectorCapsSkipYieldGate = skipYieldGate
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

            var oracleOn = MiteredOffsetOracle.CheckSampledContainment(input, on.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, on.MiterLimit);
            Assert.True(oracleOn.Passed, $"{name} ON oracle: {oracleOn.FailureSummary}");
            var oracleOff = MiteredOffsetOracle.CheckSampledContainment(input, off.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, off.MiterLimit);
            Assert.True(oracleOff.Passed, $"{name} OFF oracle: {oracleOff.FailureSummary}");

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
            // Purely convex icosphere: bisector-cap cells match legacy corner intersection within SafeRounding tolerance (~1.7e-4*d).
            CheckAB("Icosphere subdiv=1", MakeIcosphere(1), 0.02, expectTwoPatches: true, maxHdFactor: 5e-4, minPieceReduction: 5.0);
            // Mixed convex/shallow-saddle meshes: bisector-cap cells eliminate legacy off-plane notch facets while
            // matching legacy within 0.05*d Hausdorff and passing the containment oracle.
            CheckAB("SingleSphere ev=4", MakeSingleSphere(4), 0.02, expectTwoPatches: true, maxHdFactor: 0.05, minPieceReduction: 5.0);
            CheckAB("Torus 8x6", MakeTorus(8, 6), 0.02, expectTwoPatches: true, maxHdFactor: 0.05, minPieceReduction: 5.0);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void BisectorCaps_MatchesLegacyPath_OnBorderedCurvedMeshes()
        {
            // TwoSpheres ev=6 has high interior smooth yield: engages by default with >1.8x piece reduction.
            CheckAB("TwoSpheres ev=6", MakeTwoIntersectingSpheres(6), 0.02, expectTwoPatches: false, maxHdFactor: 0.05, minPieceReduction: 1.8);

            // TwoSpheres ev=4 is low-yield (gated out by Step 4 by default so it stays bit-identical to master),
            // and when forced via BisectorCapsSkipYieldGate still matches legacy geometry and passes oracle.
            DMesh3 two4 = MakeTwoIntersectingSpheres(4);
            var onDef = new MeshMiteredOffset { Mesh = new DMesh3(two4), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02 };
            var off = new MeshMiteredOffset { Mesh = new DMesh3(two4), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02, BisectorCapsEnabled = false };
            Assert.True(onDef.Compute(), onDef.Error);
            Assert.True(off.Compute(), off.Error);
            Assert.Equal(0, onDef.BisectorCapVertexCount);
            Assert.Equal("", Invariance.Difference(onDef.Result, off.Result));
            var oracleDef = MiteredOffsetOracle.CheckSampledContainment(two4, onDef.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, onDef.MiterLimit);
            Assert.True(oracleDef.Passed, oracleDef.FailureSummary);
        }

        static DMesh3 MakeNarrowRimDome(bool closedWithVerticalWall)
        {
            // Smooth dome of radius 1: apex (0 deg), ring 1 (22 deg), ring 2 (46 deg), narrow ring 3 (46.85 deg,
            // altitude h_1 ~ 0.015 < d * sin(24 deg) ~ 0.041 at d = 0.1). Tests border-transition coverage.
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
        [Trait("Category", "Slow")]
        public void BisectorCaps_OpenSheetsAndLowYieldClosedMeshes_SkipAndMatchMasterBitForBit()
        {
            // #2464 Option C: open sheets (WaveSheet, OpenHemisphere) and low-yield closed meshes
            // (closed NarrowRimDome) skip bisector caps at default settings and match master bit-for-bit
            // (kills M_open removing !hasOpenOrOddEdge and M_yield removing Step 4 yield gate).
            var cases = new (string name, DMesh3 mesh, double d)[] {
                ("WaveSheet 4x4", MakeOpenWaveSheet(4, 4), 0.05),
                ("OpenHemisphere ev=3", MakeOpenHemisphere(3), 0.02),
                ("ClosedNarrowRimDome", MakeNarrowRimDome(closedWithVerticalWall: true), 0.1),
            };
            foreach (var (name, mesh, d) in cases) {
                var on = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d,
                    BisectorCapsEnabled = true
                };
                var off = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d,
                    BisectorCapsEnabled = false
                };
                Assert.True(on.Compute(), $"{name} ON: {on.Status} {on.Error}");
                Assert.True(off.Compute(), $"{name} OFF: {off.Status} {off.Error}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true));
                Assert.Equal(0, on.BisectorCapVertexCount);
                Assert.Equal(off.BooleanPieces, on.BooleanPieces);
                Assert.Equal("", Invariance.Difference(on.Result, off.Result));
                var oracle = MiteredOffsetOracle.CheckSampledContainment(mesh, on.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, on.MiterLimit);
                Assert.True(oracle.Passed, $"{name}: {oracle.FailureSummary}");
            }

            // Open hemisphere with yield gate bypassed: !hasOpenOrOddEdge must still reject open meshes before
            // build_bisector_caps runs (kills M_open independently of Step 4 yield gate).
            DMesh3 hemi4 = MakeOpenHemisphere(4);
            var hemi4Op = new MeshMiteredOffset {
                Mesh = hemi4,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                BisectorCapsEnabled = true,
                BisectorCapsSkipYieldGate = true
            };
            Assert.True(hemi4Op.Compute(), $"OpenHemisphere ev=4 forced: {hemi4Op.Status} {hemi4Op.Error}");
            Assert.Equal(0, hemi4Op.BisectorCapVertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hemi4Op.Result, true));
        }

        [Fact]
        public void BisectorCaps_ClosedNarrowRimDome_ForcedSkipYieldGate_HasZeroConcaveBorderNotch()
        {
            // Closed NarrowRimDome with yield gate bypassed directly tests Step 3b single-side border-ring prism
            // coverage (zero concave V-notch on narrow adjacent non-core ring without emitting a redundant convex-side prism).
            DMesh3 closedDome = MakeNarrowRimDome(closedWithVerticalWall: true);
            var forcedOn = new MeshMiteredOffset {
                Mesh = new DMesh3(closedDome),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.1,
                BisectorCapsEnabled = true,
                BisectorCapsSkipYieldGate = true
            };
            var forcedOff = new MeshMiteredOffset {
                Mesh = new DMesh3(closedDome),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.1,
                BisectorCapsEnabled = false
            };
            Assert.True(forcedOn.Compute(), $"forced closed dome ON: {forcedOn.Status} {forcedOn.Error}");
            Assert.True(forcedOff.Compute(), $"forced closed dome OFF: {forcedOff.Status} {forcedOff.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(forcedOn.Result, true));
            Assert.True(forcedOn.BisectorCapVertexCount > 0);
            Assert.True(forcedOn.PolyhedraCount < forcedOff.PolyhedraCount,
                $"expected single-side border prisms to emit fewer polyhedra than legacy (on={forcedOn.PolyhedraCount}, off={forcedOff.PolyhedraCount})");
            double relDiff = Math.Abs(SignedVolume(forcedOn.Result) - SignedVolume(forcedOff.Result)) / Math.Abs(SignedVolume(forcedOff.Result));
            Assert.True(relDiff < 1e-4, $"forced closed dome vol relDiff={relDiff:E3}");
            double hd = HausdorffApprox(forcedOn.Result, forcedOff.Result);
            Assert.True(hd < 1e-3 * 0.1, $"forced closed dome Hausdorff={hd:E3} (possible border V-notch)");
            var oracleForced = MiteredOffsetOracle.CheckSampledContainment(closedDome, forcedOn.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.1, forcedOn.MiterLimit);
            Assert.True(oracleForced.Passed, $"forced closed dome oracle: {oracleForced.FailureSummary}");
        }

        static Dictionary<int, List<Vector3d>> InvokeDirectVertexCap(double[] zPattern, double rhs = +1.0)
        {
            int k = zPattern.Length;
            var verts = new Vector3d[k + 1];
            verts[0] = Vector3d.Zero;
            var cycF = new List<int>(k);
            var cycW = new List<int>(k);
            for (int i = 0; i < k; ++i) {
                double a = 2.0 * Math.PI * i / k;
                verts[i + 1] = new Vector3d(Math.Cos(a), Math.Sin(a), zPattern[i]);
                cycW.Add(i + 1);
                cycF.Add(i);
            }
            var fn = new Vector3d[k];
            var patchId = new int[k];
            for (int i = 0; i < k; ++i) {
                Vector3d e1 = verts[cycW[i]] - verts[0];
                Vector3d e2 = verts[cycW[(i + 1) % k]] - verts[0];
                fn[i] = e1.Cross(e2).Normalized;
                patchId[i] = i;
            }
            return MeshMiteredOffset.build_vertex_distributive_cap(
                0, cycF, cycW, verts, fn, patchId, d: 0.02, rhs: rhs, B: 64.0, maxNormR: 3.99);
        }

        static DMesh3 MakeClosedAlternatingSaddleBipyramid(int halfValence)
        {
            int n = 2 * halfValence;
            var mesh = new DMesh3();
            int top = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int bot = mesh.AppendVertex(new Vector3d(0, 0, -0.8));
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double z = (i & 1) == 0 ? -0.02 : -0.06;
                ring[i] = mesh.AppendVertex(new Vector3d(0.6 * Math.Cos(a), 0.6 * Math.Sin(a), z));
            }
            for (int i = 0; i < n; ++i) {
                int i1 = (i + 1) % n;
                mesh.AppendTriangle(top, ring[i], ring[i1]);
                mesh.AppendTriangle(bot, ring[i1], ring[i]);
            }
            return mesh;
        }

        [Fact]
        public void BisectorCaps_UnionGroupProductCap_DirectlyKillsProd9_AndHighValenceSaddleFast()
        {
            // Coordinator N2: directly invoke build_vertex_distributive_cap on gentle fans that pass every
            // geometric guard (normal cone, miter bound, finite intersections) so raising prod > 8 to prod > 1000
            // (mutant M7) returns non-null for prod=9 and fails this test.

            // prod == 8 (3 groups of 2: +1,-1,+1,-1,+1,-1): accepted -> non-null cap.
            var cap8 = InvokeDirectVertexCap(new[] { -0.02, -0.05, -0.02, -0.05, -0.02, -0.05 });
            Assert.NotNull(cap8);
            Assert.Equal(6, cap8.Count);

            // prod == 9 (2 groups of 3: +1,-1,-1,+1,-1,-1): rejected solely by prod > 8 -> null (kills M7).
            var cap9 = InvokeDirectVertexCap(new[] { +0.02, -0.02, -0.02, +0.02, -0.02, -0.02 });
            Assert.Null(cap9);

            // High-valence alternating saddle (2m = 20, 10 groups of 2 -> prod = 1024): rejected immediately.
            var z20 = new double[20];
            for (int i = 0; i < 20; ++i)
                z20[i] = (i & 1) == 0 ? -0.01 : -0.03;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var cap20 = InvokeDirectVertexCap(z20);
            sw.Stop();
            Assert.Null(cap20);
            Assert.True(sw.ElapsedMilliseconds < 100, $"20-valent saddle cap check took {sw.ElapsedMilliseconds} ms");

            // High-valence smooth convex pole boundary: k == MaxBisectorVertexValence (32) succeeds iteratively,
            // while k == MaxBisectorVertexValence + 1 (33) and k == 200 reject immediately without recursion/O(k^3) blowup.
            var z32 = new double[MeshMiteredOffset.MaxBisectorVertexValence];
            for (int i = 0; i < z32.Length; ++i) z32[i] = -0.1;
            var cap32 = InvokeDirectVertexCap(z32);
            Assert.NotNull(cap32);
            Assert.Equal(MeshMiteredOffset.MaxBisectorVertexValence, cap32.Count);

            var z33 = new double[MeshMiteredOffset.MaxBisectorVertexValence + 1];
            for (int i = 0; i < z33.Length; ++i) z33[i] = -0.1;
            Assert.Null(InvokeDirectVertexCap(z33));

            var z200 = new double[200];
            for (int i = 0; i < z200.Length; ++i) z200[i] = -0.1;
            sw.Restart();
            Assert.Null(InvokeDirectVertexCap(z200));
            sw.Stop();
            Assert.True(sw.ElapsedMilliseconds < 50, $"200-valent pole cap check took {sw.ElapsedMilliseconds} ms");

            // End-to-end closed 20-valent alternating-saddle bipyramid falls back cleanly and passes oracle.
            DMesh3 bipy = MakeClosedAlternatingSaddleBipyramid(halfValence: 10);
            var op = new MeshMiteredOffset {
                Mesh = bipy,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(op.Compute(), $"20-valent bipyramid: {op.Status} {op.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
            Assert.Equal(0, op.BisectorCapVertexCount);
            var oracle = MiteredOffsetOracle.CheckSampledContainment(bipy, op.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, op.MiterLimit);
            Assert.True(oracle.Passed, $"20-valent bipyramid oracle: {oracle.FailureSummary}");
        }

        [Fact]
        public void BisectorCaps_CollapsedInwardSphere_ValidationFailureFallsBackCleanly_KillsM12()
        {
            // Coordinator N3: regular icosahedron (20 faces, all 12 vertices pass Step 1 caps) with d > inradius
            // (r=0.4, inradius~0.318, d=0.33) fails Step 2 validate_core_bisector_face on every inward face so
            // BisectorCapVertexCount == 0 and the standard path produces a clean closed shell passing the oracle (kills M12).
            DMesh3 ico = MakeIcosphere(0, radius: 0.4);
            double d = 0.33;
            var op = new MeshMiteredOffset {
                Mesh = ico,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                BisectorCapsSkipYieldGate = true
            };
            Assert.True(op.Compute(), $"collapsed icosahedron: {op.Status} {op.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
            Assert.Equal(0, op.BisectorCapVertexCount);
            var oracle = MiteredOffsetOracle.CheckSampledContainment(ico, op.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, op.MiterLimit);
            Assert.True(oracle.Passed, $"collapsed icosahedron oracle: {oracle.FailureSummary}");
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
            var oracleSingle = MiteredOffsetOracle.CheckSampledContainment(single6, opSingle.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, opSingle.MiterLimit);
            Assert.True(oracleSingle.Passed, oracleSingle.FailureSummary);

            // TwoSpheres(ev=4) has coplanar patches bordering the concave seam: with yield gate bypassed,
            // verifies Step 2b all-or-nothing coplanar patch coupling prevents wedge voids
            // that otherwise expose the +n corner back-stop plane at ~0.008*d..0.01*d.
            DMesh3 two4 = MakeTwoIntersectingSpheres(4);
            var opTwo4 = new MeshMiteredOffset {
                Mesh = two4,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                BisectorCapsSkipYieldGate = true
            };
            Assert.True(opTwo4.Compute(), opTwo4.Error);
            Assert.True(opTwo4.BisectorCapVertexCount > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opTwo4.Result, true));
            var oracleTwo4 = MiteredOffsetOracle.CheckSampledContainment(two4, opTwo4.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, opTwo4.MiterLimit);
            Assert.True(oracleTwo4.Passed, oracleTwo4.FailureSummary);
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
