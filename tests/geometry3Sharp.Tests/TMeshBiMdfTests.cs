// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TMeshBiMdfTests
    {
        // Procedural genus-2 body: 5x3x2 voxel solid with 2 parallel Z-tunnels -> closed manifold, C=1, chi=-2.
        static DMesh3 MakeGenus2Block()
        {
            const int nx = 5, ny = 3, nz = 2;
            var solid = new bool[nx, ny, nz];
            for (int x = 0; x < nx; ++x)
                for (int y = 0; y < ny; ++y)
                    for (int z = 0; z < nz; ++z)
                        solid[x, y, z] = true;
            for (int z = 0; z < nz; ++z) { solid[1, 1, z] = false; solid[3, 1, z] = false; }

            var m = new DMesh3();
            var vid = new Dictionary<(int, int, int), int>();
            int V(int x, int y, int z)
            {
                if (!vid.TryGetValue((x, y, z), out int id)) {
                    id = m.AppendVertex(new Vector3d(x, y, z));
                    vid[(x, y, z)] = id;
                }
                return id;
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            bool S(int x, int y, int z) => x >= 0 && x < nx && y >= 0 && y < ny && z >= 0 && z < nz && solid[x, y, z];

            for (int x = 0; x < nx; ++x)
                for (int y = 0; y < ny; ++y)
                    for (int z = 0; z < nz; ++z) {
                        if (!solid[x, y, z]) continue;
                        if (!S(x - 1, y, z)) Quad(V(x, y, z), V(x, y, z + 1), V(x, y + 1, z + 1), V(x, y + 1, z));
                        if (!S(x + 1, y, z)) Quad(V(x + 1, y, z), V(x + 1, y + 1, z), V(x + 1, y + 1, z + 1), V(x + 1, y, z + 1));
                        if (!S(x, y - 1, z)) Quad(V(x, y, z), V(x + 1, y, z), V(x + 1, y, z + 1), V(x, y, z + 1));
                        if (!S(x, y + 1, z)) Quad(V(x, y + 1, z), V(x, y + 1, z + 1), V(x + 1, y + 1, z + 1), V(x + 1, y + 1, z));
                        if (!S(x, y, z - 1)) Quad(V(x, y, z), V(x, y + 1, z), V(x + 1, y + 1, z), V(x + 1, y, z));
                        if (!S(x, y, z + 1)) Quad(V(x, y, z + 1), V(x + 1, y, z + 1), V(x + 1, y + 1, z + 1), V(x, y + 1, z + 1));
                    }
            return m;
        }

        static DMesh3 MakeSphere(int subs = 16)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = subs };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 MakeTorus(int major = 24, int minor = 12)
        {
            var m = new DMesh3();
            double R = 2.0, r = 0.6;
            for (int i = 0; i < major; ++i) {
                double u = 2.0 * Math.PI * i / major;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minor; ++j) {
                    double v = 2.0 * Math.PI * j / minor;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    m.AppendVertex(new Vector3d((R + r * cv) * cu, (R + r * cv) * su, r * sv));
                }
            }
            for (int i = 0; i < major; ++i) {
                int i1 = (i + 1) % major;
                for (int j = 0; j < minor; ++j) {
                    int j1 = (j + 1) % minor;
                    int a = i * minor + j, b = i1 * minor + j, c = i1 * minor + j1, d = i * minor + j1;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        static DMesh3 MakeCube()
        {
            var gen = new GridBox3Generator { EdgeVertices = 3, Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            return gen.Generate().MakeDMesh();
        }

        static void AssertValidPureQuad(QuadRemesher qr, int expectedChi, int expectedComps)
        {
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.True(qr.TMeshUsed);
            Assert.NotNull(qr.Result);
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(pm.Faces > 0);
            Assert.Equal(1.0, pm.QuadFraction);
            Assert.True(pm.IsManifold, $"not manifold: e={pm.NonManifoldEdges} i={pm.InconsistentEdges} v={pm.NonManifoldVertices}");
            Assert.Equal(0, pm.BoundaryVertices);
            Assert.Equal(expectedChi, pm.EulerCharacteristic);
            Assert.Equal(0, qr.TMeshFlippedQuads);
            Assert.Equal(0, qr.TMeshDegenerateQuads);

            var skipped = new List<int>();
            DMesh3 rm = qr.Result.ToDMesh3(out int[] _, skipped);
            Assert.Empty(skipped);
            Assert.True(rm.IsClosed());
            TMeshTracer.ComputeTopologySummary(rm, out int comps, out int chi, out _);
            Assert.Equal(expectedComps, comps);
            Assert.Equal(expectedChi, chi);
            for (int v = 0; v < qr.Result.VertexCount; ++v)
                Assert.True(qr.Result.GetVertex(v).IsFinite);
        }

        [Fact]
        public void ExactRat_ArithmeticAndReduction()
        {
            var a = new ExactRat(2, 6);
            Assert.Equal(BigInteger.One, a.Num);
            Assert.Equal(new BigInteger(3), a.Den);
            var b = new ExactRat(1, 6);
            Assert.Equal(new ExactRat(1, 2), a + b);
            Assert.Equal(new ExactRat(1, 6), a - b);
            Assert.Equal(new ExactRat(1, 18), a * b);
            Assert.Equal(new ExactRat(2, 1), a / b);
            Assert.True(new ExactRat(1, 3).CompareTo(new ExactRat(1, 2)) < 0);
            Assert.Equal(new ExactRat(-1, 2), new ExactRat(1, -2));
        }

        static TMeshLayout MakeCubeLayout(double lengthScale = 1.0)
        {
            // Abstract cube: 8 verts, 12 arcs, 6 quad patches -> chi = 2
            var layout = new TMeshLayout { IsClosed = true };
            var pts = new[] {
                new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(0,1,0),
                new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1)
            };
            foreach (var p in pts) layout.AddVertex(p, TMeshVertexKind.Corner);
            // Slightly perturbed arc lengths forcing odd initial roundings that parity + double-cover must resolve
            (int, int, double)[] defs = {
                (0,1, 3.1), (1,2, 2.9), (2,3, 3.4), (3,0, 2.6),
                (4,5, 2.7), (5,6, 3.2), (6,7, 2.8), (7,4, 3.3),
                (0,4, 2.1), (1,5, 2.4), (2,6, 1.9), (3,7, 2.2)
            };
            foreach (var (u, v, l) in defs) layout.AddArc(u, v, l * lengthScale, 1, 1.0, true);
            // Cleanly specify faces by oriented vertex cycles
            var arcByDir = new Dictionary<(int, int), int>();
            for (int e = 0; e < layout.Arcs.Count; ++e) {
                var a = layout.Arcs[e];
                arcByDir[(a.V0, a.V1)] = e << 1;
                arcByDir[(a.V1, a.V0)] = (e << 1) | 1;
            }
            int[][] cycles = {
                new[] { 0, 3, 2, 1 },
                new[] { 4, 5, 6, 7 },
                new[] { 0, 1, 5, 4 },
                new[] { 1, 2, 6, 5 },
                new[] { 2, 3, 7, 6 },
                new[] { 3, 0, 4, 7 }
            };
            foreach (var cyc in cycles) {
                var has = new int[4];
                for (int i = 0; i < 4; ++i) has[i] = arcByDir[(cyc[i], cyc[(i + 1) % 4])];
                int pid = layout.AddPatch(has);
                var p = layout.Patches[pid];
                p.IsQuadConstrained = true;
                for (int s = 0; s < 4; ++s) p.LogicalSides.Add(new List<int> { s });
            }

            return layout;
        }

        [Fact]
        public void BiMdfQuantizer_CubeLayout_ExactEvenBalanced()
        {
            TMeshLayout layout = MakeCubeLayout();
            Assert.Null(layout.ValidateTopology());
            Assert.Equal(2, layout.EulerCharacteristic);

            var q = new BiMdfQuantizer();
            Assert.Equal(BiMdfStatus.Success, q.Solve(layout, 1.0));
            Assert.Null(layout.ValidateQuantization());
            Assert.Equal(0, q.OddPatchesAfterParity);
            Assert.True(q.BalancedQuadPatches >= 4); // cube opposite sides should balance
        }

        [Fact]
        public void BiMdfQuantizer_ParallelArcs_PreventDuplicateEdges()
        {
            // Digon sphere: 2 vertices, 2 parallel arcs, 2 digon patches (chi = 2 - 2 + 2 = 2)
            var layout = new TMeshLayout { IsClosed = true };
            layout.AddVertex(new Vector3d(0, 0, 0));
            layout.AddVertex(new Vector3d(1, 0, 0));
            layout.AddArc(0, 1, 0.5, 1, 1.0); // arc 0
            layout.AddArc(0, 1, 0.4, 1, 1.0); // arc 1 (parallel!)
            layout.AddPatch(new[] { 0, 3 }); // 0->1 (ha 0), 1->0 (ha 3)
            layout.AddPatch(new[] { 2, 1 }); // 0->1 (ha 2), 1->0 (ha 1)
            Assert.Null(layout.ValidateTopology());

            var q = new BiMdfQuantizer();
            Assert.Equal(BiMdfStatus.Success, q.Solve(layout, 1.0));
            Assert.Null(layout.ValidateQuantization());
            Assert.True(layout.Arcs[0].QuantizedCount >= 1);
            Assert.True(layout.Arcs[1].QuantizedCount >= 2); // parallel arc collision prevented!
            Assert.True(layout.PatchPerimeter(0) >= 4 && layout.PatchPerimeter(0).IsEven);
            Assert.True(layout.PatchPerimeter(1) >= 4 && layout.PatchPerimeter(1).IsEven);
        }

        [Fact]
        public void Genus2Canary_SucceedsPureQuadWithChiMinus2()
        {
            DMesh3 g2 = MakeGenus2Block();
            double edge = 0.08 * g2.GetBounds().DiagonalLength;
            var qr = new QuadRemesher(g2) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
            qr.Compute();
            AssertValidPureQuad(qr, expectedChi: -2, expectedComps: 1);
        }

        [Fact]
        public void PrimitiveShapes_SucceedPureQuadWithExactTopology()
        {
            foreach (var (name, mesh, chi, rel) in new[] {
                ("cube", MakeCube(), 2, 0.15),
                ("sphere", MakeSphere(10), 2, 0.12),
                ("torus", MakeTorus(20, 10), 0, 0.10)
            }) {
                double edge = rel * mesh.GetBounds().DiagonalLength;
                var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
                qr.Compute();
                AssertValidPureQuad(qr, chi, 1);
            }
        }

        [Fact]
        public void Scale2k_AndReuse_AndDefaultOffBitIdentical()
        {
            DMesh3 baseMesh = MakeGenus2Block();
            double baseEdge = 0.10 * baseMesh.GetBounds().DiagonalLength;

            // 1. Reuse: compute twice on same instance gives identical output
            var qr = new QuadRemesher(baseMesh) { TargetEdgeLength = baseEdge, TMeshBiMdf = TMeshBiMdfMode.Only };
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            var r1 = qr.Result;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            var r2 = qr.Result;
            Assert.Equal(r1.VertexCount, r2.VertexCount);
            Assert.Equal(r1.FaceCount, r2.FaceCount);
            for (int v = 0; v < r1.VertexCount; ++v) Assert.Equal(r1.GetVertex(v), r2.GetVertex(v));
            for (int f = 0; f < r1.FaceCount; ++f) Assert.Equal(r1.GetFace(f), r2.GetFace(f));

            // 2. 2^k scaling bit-identical (scale = 8 = 2^3 and 1/16 = 2^-4)
            foreach (double scale in new[] { 8.0, 0.0625 }) {
                var sm = new DMesh3(baseMesh);
                foreach (int vid in baseMesh.VertexIndices()) sm.SetVertex(vid, baseMesh.GetVertex(vid) * scale);
                var qrs = new QuadRemesher(sm) { TargetEdgeLength = baseEdge * scale, TMeshBiMdf = TMeshBiMdfMode.Only };
                Assert.Equal(QuadRemeshStatus.Success, qrs.Compute());
                Assert.Equal(r1.VertexCount, qrs.Result.VertexCount);
                Assert.Equal(r1.FaceCount, qrs.Result.FaceCount);
                for (int f = 0; f < r1.FaceCount; ++f) Assert.Equal(r1.GetFace(f), qrs.Result.GetFace(f));
                for (int v = 0; v < r1.VertexCount; ++v) Assert.Equal(r1.GetVertex(v) * scale, qrs.Result.GetVertex(v));
            }

            // 3. Default Off leaves TMeshUsed == false and matches untouched path
            var qd = new QuadRemesher(baseMesh) { TargetEdgeLength = baseEdge };
            Assert.Equal(TMeshBiMdfMode.Off, qd.TMeshBiMdf);
            qd.Compute();
            Assert.False(qd.TMeshUsed);
            Assert.Null(qd.TMeshLayoutPath);
        }

        // ---- strict quad checks (review of #3160: independent fold / convexity test, integer-safe quantizer, no stale Result)

        static Vector3d V3(double x, double y, double z) => new Vector3d(x, y, z);

        [Fact]
        public void QuadFoldState_ClassifiesConvexArrowheadFoldedAndDegenerate()
        {
            Assert.True(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(1, 0, 0), V3(1, 1, 0), V3(0, 1, 0), out Vector3d n, out bool diag, out bool nonConvex));
            Assert.False(diag); Assert.False(nonConvex); Assert.Equal(1.0, n.z, 12);

            // arrowhead: reflex corner at p2, both diagonal triangles still agree
            Assert.True(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(2, -2, 0), V3(1, 0, 0), V3(2, 2, 0), out _, out diag, out nonConvex));
            Assert.False(diag); Assert.True(nonConvex);

            // folded: p2 lies outside the wedge p1..p3 seen from p0, the diagonal triangles face opposite ways
            Assert.True(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(1, 0, 0), V3(-1, 0.5, 0), V3(0, 1, 0), out _, out diag, out nonConvex));
            Assert.True(diag);

            // collinear and repeated corners are degenerate, not classified
            Assert.False(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(1, 0, 0), V3(2, 0, 0), V3(3, 0, 0), out _, out _, out _));
            Assert.False(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(0, 0, 0), V3(0, 0, 0), V3(0, 0, 0), out _, out _, out _));
            Assert.False(TMeshQuadrangulator.QuadFoldState(V3(0, 0, 0), V3(1, 0, 0), V3(1, 1, double.NaN), V3(0, 1, 0), out _, out _, out _));
        }

        [Fact]
        public void QuadFoldState_VerdictIsFrameScaleFree()
        {
            var q = new[] { V3(0, 0, 0), V3(1, 0, 0), V3(-1, 0.5, 0), V3(0, 1, 0) };
            foreach (double k in new[] { 1e-9, 1.0, 1e9 }) {
                Assert.True(TMeshQuadrangulator.QuadFoldState(q[0] * k, q[1] * k, q[2] * k, q[3] * k, out _, out bool diag, out _));
                Assert.True(diag);
            }
        }

        /// <summary> Independent check of a result: every quad is non-degenerate, unfolded (both diagonal triangles agree) and faces the input. </summary>
        static void AssertNoFoldedQuads(DMesh3 input, DPolyMesh r)
        {
            var tree = new DMeshAABBTree3(input, true);
            for (int f = 0; f < r.FaceCount; ++f) {
                int[] fv = r.GetFace(f);
                Assert.Equal(4, fv.Length);
                Vector3d p0 = r.GetVertex(fv[0]), p1 = r.GetVertex(fv[1]), p2 = r.GetVertex(fv[2]), p3 = r.GetVertex(fv[3]);
                Vector3d a = (p1 - p0).Cross(p2 - p0), b = (p2 - p0).Cross(p3 - p0);
                Vector3d qn = a + b;
                Assert.True(qn.Length > 0, "quad " + f + " is degenerate");
                Assert.True(a.Dot(qn) >= 0 && b.Dot(qn) >= 0, "quad " + f + " is folded");
                Vector3d c = 0.25 * (p0 + p1 + p2 + p3);
                int tid = tree.FindNearestTriangle(c, out _);
                Assert.True(qn.Dot(input.GetTriNormal(tid)) > 0, "quad " + f + " faces away from the input");
            }
        }

        [Fact]
        public void Genus2Canary_HasNoFoldedQuads()
        {
            // v12 passed its own counter with 17 folded quads on this body (planar caps with two holes)
            DMesh3 g2 = MakeGenus2Block();
            var qr = new QuadRemesher(g2) { TargetEdgeLength = 0.08 * g2.GetBounds().DiagonalLength, TMeshBiMdf = TMeshBiMdfMode.Only };
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertNoFoldedQuads(g2, qr.Result);
            Assert.Equal(0, qr.TMeshFlippedQuads);
        }

        public static IEnumerable<object[]> FrameNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void Genus2Canary_ValidUnderEverySimilarity_Pow2FramesBitIdentical(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 g2 = MakeGenus2Block();
            double edge = 0.08 * g2.GetBounds().DiagonalLength;
            var q0 = new QuadRemesher(g2) { TargetEdgeLength = edge, TMeshBiMdf = TMeshBiMdfMode.Only };
            Assert.Equal(QuadRemeshStatus.Success, q0.Compute());

            DMesh3 tm = Invariance.Transformed(g2, sim);
            var q1 = new QuadRemesher(tm) { TargetEdgeLength = edge * sim.Scale, TMeshBiMdf = TMeshBiMdfMode.Only };
            Assert.Equal(QuadRemeshStatus.Success, q1.Compute());
            AssertNoFoldedQuads(tm, q1.Result);
            var pm = PolyMeshMetrics.Compute(q1.Result);
            Assert.Equal(1.0, pm.QuadFraction);
            Assert.Equal(-2, pm.EulerCharacteristic);
            if (sim.Name == Similarity.Pow2Small.Name || sim.Name == Similarity.Pow2Large.Name) {
                Assert.Equal(q0.Result.FaceCount, q1.Result.FaceCount);
                for (int f = 0; f < q0.Result.FaceCount; ++f) Assert.Equal(q0.Result.GetFace(f), q1.Result.GetFace(f));
                for (int v = 0; v < q0.Result.VertexCount; ++v) Assert.Equal(q0.Result.GetVertex(v) * sim.Scale, q1.Result.GetVertex(v));
            }
        }

        [Fact]
        public void BiMdfQuantizer_HugeArcTarget_FailsCleanlyInsteadOfOverflowing()
        {
            var layout = new TMeshLayout { IsClosed = true };
            layout.AddVertex(new Vector3d(0, 0, 0));
            layout.AddVertex(new Vector3d(1, 0, 0));
            layout.AddArc(0, 1, 1e15, 1, 1.0);
            layout.AddArc(0, 1, 0.4, 1, 1.0);
            layout.AddPatch(new[] { 0, 3 });
            layout.AddPatch(new[] { 2, 1 });
            var q = new BiMdfQuantizer();
            Assert.Equal(BiMdfStatus.Infeasible, q.Solve(layout, 1.0));
            // an enormous weight is clamped, not wrapped
            var l2 = new TMeshLayout { IsClosed = true };
            l2.AddVertex(new Vector3d(0, 0, 0)); l2.AddVertex(new Vector3d(1, 0, 0));
            l2.AddArc(0, 1, 5.0, 1, 1e300); l2.AddArc(0, 1, 4.0, 1, 1.0);
            l2.AddPatch(new[] { 0, 3 }); l2.AddPatch(new[] { 2, 1 });
            Assert.Equal(BiMdfStatus.Success, new BiMdfQuantizer().Solve(l2, 1.0));
        }

        [Fact]
        public void OnlyMode_FailureLeavesNoCandidateResult()
        {
            DMesh3 open = MakeCube();
            open.RemoveTriangle(0);
            var qr = new QuadRemesher(open) { TargetEdgeLength = 0.3, TMeshBiMdf = TMeshBiMdfMode.Only };
            Assert.NotEqual(QuadRemeshStatus.Success, qr.Compute());
            Assert.Null(qr.Result);
            Assert.False(qr.TMeshUsed);

            // a closed input whose candidate is built and then rejected (an impossible Hausdorff bound) must not leave the candidate behind
            DMesh3 g2 = MakeGenus2Block();
            var rej = new QuadRemesher(g2) { TargetEdgeLength = 0.08 * g2.GetBounds().DiagonalLength, TMeshBiMdf = TMeshBiMdfMode.Only, TMeshMaxHausdorffFactor = 1e-9 };
            Assert.NotEqual(QuadRemeshStatus.Success, rej.Compute());
            Assert.Null(rej.Result);
            Assert.False(rej.TMeshUsed);
        }

        [Fact]
        public void BiMdfQuantizer_SliverPatches_GetSmallerTargets_OnlyWithKnownArea()
        {
            // cube with sides of ~12 edges whose patches enclose only a tenth of the area a square of that size would
            long Total(bool aware, double area)
            {
                TMeshLayout l = MakeCubeLayout(4.0);
                foreach (var pt in l.Patches) pt.Area = area;
                var q = new BiMdfQuantizer { AreaAwareTargets = aware };
                Assert.Equal(BiMdfStatus.Success, q.Solve(l, 1.0));
                long sum = 0; foreach (var arc in l.Arcs) sum += arc.QuantizedCount;
                return sum;
            }
            long plain = Total(false, 1.0);
            long slivers = Total(true, 1.0);          // area 1 for sides of ~12: far below a rectangle's
            long unknown = Total(true, double.NaN);   // no area known: nothing changes
            long rectangle = Total(true, 12.0 * 12.0);  // sides ~12 and area ~144: a plain square, nothing changes
            Assert.Equal(plain, unknown);
            Assert.Equal(plain, rectangle);
            Assert.True(slivers < plain, "slivers " + slivers + " plain " + plain);
        }
    }
}
