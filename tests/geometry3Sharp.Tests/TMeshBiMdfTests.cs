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

        [Fact]
        public void BiMdfQuantizer_CubeLayout_ExactEvenBalanced()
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
            foreach (var (u, v, l) in defs) layout.AddArc(u, v, l, 1, 1.0, true);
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
    }
}
