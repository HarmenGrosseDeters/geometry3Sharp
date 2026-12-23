using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) The cells over a vertex with one convex edge (MeshMiteredOffset.append_flat_vertex_cells): they close the hole, they never leave the ball around the vertex, and where there is no
    // hole they change nothing.
    public class MeshMiteredOffsetFlatVertexCellTests
    {
        // the corners are at the distance itself, those of a shifted plane (PatchPlanes) off by the spread of its vertices, at most 1e-3 of the distance
        const double MaxReach = 1.001;

        static MeshMiteredOffset Run(DMesh3 m, double d, MeshMiteredOffset.OffsetModes mode, bool cells = true, bool simplify = true)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = 4, FlatVertexCellsEnabled = cells, SimplifyFlatRegions = simplify };
            op.Compute();
            return op;
        }

        static DMesh3 Box() => DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));

        // a prism with a fan of large slopes as its top, each of its faces split by a spoke that is off its plane by about 1e-6: the two halves share an averaged plane, the edges at the centre
        // are sharp convex or reflex ones
        static DMesh3 SharpFan(int seed, double spread = 0)
        {
            var r = new Random(seed * 7919 + 3);
            double noise = Math.Pow(10, -7 + 2 * r.NextDouble());
            if (spread > 0) noise = spread;
            int k = 3 + r.Next(4);
            var p = new List<Vector3d>();
            for (int i = 0; i < k; i++)
            {
                double x = 2 * Math.PI * (i + .5 * (r.NextDouble() - .5)) / k;
                p.Add(new Vector3d(Math.Cos(x), Math.Sin(x), .6 * (r.NextDouble() - .5)));
            }
            var top = new List<Vector3d>();
            for (int i = 0; i < k; i++)
            {
                top.Add(p[i]);
                double t = .2 + .6 * r.NextDouble();
                Vector3d q = (1 - t) * p[i] + t * p[(i + 1) % k];
                q.z += noise * (r.NextDouble() - .5);
                top.Add(q);
            }
            int n = top.Count;
            var m = new DMesh3();
            foreach (Vector3d x in top) m.AppendVertex(x + .7 * Vector3d.AxisZ);
            foreach (Vector3d x in top) m.AppendVertex(new Vector3d(x.x, x.y, -.7));
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; m.AppendTriangle(i, n + i, n + j); m.AppendTriangle(i, n + j, j); }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -.7));
            for (int i = 0; i < n; i++) m.AppendTriangle(bottom, n + (i + 1) % n, n + i);
            int c = m.AppendVertex(new Vector3d(0, 0, .7));
            for (int i = 0; i < n; i++) m.AppendTriangle(c, i, (i + 1) % n);
            return m;
        }

        // the known gain: without the cells the result has a vertex near the input
        [Theory]
        [InlineData(255, MeshMiteredOffset.OffsetModes.Outward, false)]
        [InlineData(324, MeshMiteredOffset.OffsetModes.Inward, true)]
        [InlineData(100154, MeshMiteredOffset.OffsetModes.DoubleSided, false)]
        [InlineData(100319, MeshMiteredOffset.OffsetModes.DoubleSided, true)]
        public void WithoutTheCells_TheHoleIsThere(int seed, MeshMiteredOffset.OffsetModes mode, bool mirrored)
        {
            DMesh3 m = MeshMiteredOffsetNarrowFanTests.NarrowFan(seed, mirrored);
            var off = Run(m, 0.1, mode, cells: false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, off.Status);
            Assert.StartsWith("result vertex distance (0", off.Error);
            Assert.Equal(0, off.FlatVertexCellCount);
            var on = Run(m, 0.1, mode);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, on.Status);
            Assert.InRange(on.FlatVertexCellCount, 1, 20);
            Assert.Equal(off.PolyhedraCount + on.FlatVertexCellCount, on.PolyhedraCount);
            Assert.InRange(on.FlatVertexCellReach, 1 - 1e-9, MaxReach);
        }

        // the same hole at a distance so small that no plane is shifted (the corners are v + d n, on the other side v - d n)
        [Theory]
        [InlineData(255)]
        [InlineData(324)]
        [InlineData(100219)]
        public void SmallDistance_TheHoleIsClosedOnBothSides(int seed)
        {
            const double d = 0.001;
            foreach (bool inward in new[] { false, true })
            {
                DMesh3 m = MeshMiteredOffsetNarrowFanTests.NarrowFan(seed, mirrored: inward);
                var mode = inward ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.Outward;
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, Run(m, d, mode, cells: false).Status);
                var on = Run(m, d, mode);
                Assert.True(on.Status == MeshMiteredOffset.OffsetStatus.Success, mode + ": " + on.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, checkSelfIntersections: true));
                MeshMiteredOffsetThinBladeTests.AssertNoNotch(on.Result, m, d, seed + " " + mode);
                Assert.InRange(on.FlatVertexCellReach, 1 - 1e-9, 1 + 1e-6);
            }
        }

        // the diagnostics count a cell as a corner polyhedron of four triangles, and the triangles after it keep their kinds: the overlap slabs of the other corners are the same ones
        [Fact]
        public void Provenance_KindsAndCountsStayRight()
        {
            // (vertices and triangles in reverse, so that the centre with the cells comes before the other corners)
            DMesh3 fan = MeshMiteredOffsetNarrowFanTests.NarrowFan(324), m = new DMesh3();
            int last = fan.VertexCount - 1;
            for (int v = last; v >= 0; --v) m.AppendVertex(fan.GetVertex(v));
            foreach (Index3i t in fan.Triangles().Reverse()) m.AppendTriangle(last - t.a, last - t.b, last - t.c);
            var slabs = new HashSet<(Vector3d, Vector3d, Vector3d)>[2];
            var corners = new int[2];
            int cells = 0;
            for (int k = 0; k < 2; ++k)
            {
                MeshMiteredOffset.ArrangementProvenanceSnapshot snap = null;
                var set = slabs[k] = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 4, FlatVertexCellsEnabled = k == 1 };
                op.ArrangementProvenanceHook = x =>
                {
                    snap = x;
                    set.Clear();
                    foreach ((DMesh3 mesh, byte[] kinds) in new[] { (x.Boolean.MeshA, x.Mesh0Kinds), (x.Boolean.MeshB, x.Mesh1Kinds) })
                        for (int t = 0; kinds != null && t < kinds.Length; ++t)
                            if (kinds[t] == (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab)
                            {
                                Index3i tri = mesh.GetTriangle(t);
                                set.Add((mesh.GetVertex(tri.a), mesh.GetVertex(tri.b), mesh.GetVertex(tri.c)));
                            }
                };
                op.Compute();
                corners[k] = snap.CornerPolyCount;
                Assert.Equal(snap.CornerPolyCount, snap.CornerTriCounts.Count);
                if (k == 1) cells = op.FlatVertexCellCount;
            }
            Assert.True(cells > 0);
            Assert.Equal(corners[0] + cells, corners[1]);
            Assert.NotEmpty(slabs[0]);
            Assert.True(slabs[0].SetEquals(slabs[1]), "slab triangles " + slabs[0].Count + " and " + slabs[1].Count);
        }

        [Fact]
        public void EveryFrame_Succeeds_PowersOfTwoAreBitIdentical()
        {
            DMesh3 m = MeshMiteredOffsetNarrowFanTests.NarrowFan(324);
            var reference = Run(m, 0.1, MeshMiteredOffset.OffsetModes.Outward);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, reference.Status);
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 framed = Invariance.Transformed(m, s);
                var op = Run(framed, s.ApplyLength(0.1), MeshMiteredOffset.OffsetModes.Outward);
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, s.Name + ": " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                double v = Invariance.Volume(op.Result) / (s.Scale * s.Scale * s.Scale), v0 = Invariance.Volume(reference.Result);
                Assert.True(Math.Abs(v - v0) < 1e-4 * v0, s.Name + ": volume " + v + " against " + v0);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
        }

        [Fact]
        public void SecondCompute_AndRepeatedRuns_GiveTheSameMesh()
        {
            DMesh3 m = MeshMiteredOffsetNarrowFanTests.NarrowFan(100219);
            var op = Run(m, 0.1, MeshMiteredOffset.OffsetModes.DoubleSided);
            var first = new DMesh3(op.Result);
            int cells = op.FlatVertexCellCount;
            Assert.True(cells > 0);
            op.Compute();
            Assert.Equal(cells, op.FlatVertexCellCount);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal("", Invariance.Difference(first, Run(m, 0.1, MeshMiteredOffset.OffsetModes.DoubleSided).Result));
            op.Mesh = Box();
            op.Compute();
            Assert.Equal(0, op.FlatVertexCellCount);
            Assert.Equal(0.0, op.FlatVertexCellReach);
        }

        // sharp edges at the vertex: the cells are there, stay inside the ball around the vertex and change no volume
        [Theory]
        [InlineData(1, 14)]
        [InlineData(15, 14)]
        [InlineData(29, 14)]
        public void SharpEdges_TheCellsAddNothing(int first, int count)
        {
            int withCells = 0;
            for (int seed = first; seed < first + count; ++seed)
            {
                DMesh3 m = SharpFan(seed);
                if (MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true) != "") continue;
                var mode = seed % 3 == 0 ? MeshMiteredOffset.OffsetModes.Outward : seed % 3 == 1 ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.DoubleSided;
                var on = Run(m, 0.1, mode, simplify: false);
                if (on.FlatVertexCellCount == 0) continue;
                ++withCells;
                Assert.InRange(on.FlatVertexCellReach, 1 - 1e-9, MaxReach);
                var off = Run(m, 0.1, mode, cells: false, simplify: false);
                Assert.Equal(off.Status, on.Status);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, on.Status);
                double v = Invariance.Volume(on.Result), v0 = Invariance.Volume(off.Result);
                Assert.True(Math.Abs(v - v0) < 1e-9 * v0, "seed " + seed + ": volume " + v + " against " + v0);
            }
            Assert.True(withCells >= 3, "shapes with cells " + withCells);
        }

        // a distance so small that the planes are not shifted (the vertices spread by more than 1e-3 of it): the cells use v + d n and, on the other side, v - d n
        [Fact]
        public void SmallDistance_PlanesNotShifted_BothSides()
        {
            const double d = 1e-4;
            int withCells = 0;
            for (int seed = 1; seed <= 12; ++seed)
            {
                DMesh3 m = SharpFan(seed);
                if (MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true) != "") continue;
                var on = Run(m, d, MeshMiteredOffset.OffsetModes.DoubleSided, simplify: false);
                if (on.FlatVertexCellCount == 0) continue;
                var off = Run(m, d, MeshMiteredOffset.OffsetModes.DoubleSided, cells: false, simplify: false);
                Assert.Equal(off.Status, on.Status);
                Assert.InRange(on.FlatVertexCellReach, 1 - 1e-9, MaxReach);
                if (on.Status != MeshMiteredOffset.OffsetStatus.Success) continue;
                if (on.FlatVertexCellReach < 1 + 1e-6) ++withCells;
                double v = Invariance.Volume(on.Result), v0 = Invariance.Volume(off.Result);
                Assert.True(Math.Abs(v - v0) < 1e-9 * v0, "seed " + seed + ": volume " + v + " against " + v0);
            }
            Assert.True(withCells >= 3, "shapes with cells of planes that are not shifted: " + withCells);
        }

        // an open sheet ends flat at its rim: at a vertex nearer to the rim than the distance a cell would reach beyond it (0.033 d^3 here). Vertex 5 lies 1e-7 off the middle of its edge, so
        // the two faces beside it share an averaged plane
        [Theory]
        [InlineData(0.1, false)]
        [InlineData(0.04, false)]
        [InlineData(0.02, true)]
        public void OpenSheet_NoCellsNearTheRim(double d, bool cells)
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(0.921, -0.389, 1), new Vector3d(-0.012, 0.028, 0), new Vector3d(-0.028, 0.012, 0.03), new Vector3d(-0.012, -0.028, 0.03), new Vector3d(0.4545, -0.1805, 0.5000001) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(0, 1, 5), new Index3i(0, 5, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 1) }) m.AppendTriangle(t);
            var on = Run(m, d, MeshMiteredOffset.OffsetModes.DoubleSided, simplify: false);
            var off = Run(m, d, MeshMiteredOffset.OffsetModes.DoubleSided, cells: false, simplify: false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, on.Status);
            Assert.Equal(cells, on.FlatVertexCellCount > 0);
            Assert.True(Math.Abs(Invariance.Volume(on.Result) - Invariance.Volume(off.Result)) < 1e-6 * d * d * d, "volume " + Invariance.Volume(on.Result) + " against " + Invariance.Volume(off.Result));
        }

        // an open part beside a closed one has polyhedra of its own (they thicken it outside the solid): its cells belong to them, not to those of the solid
        [Fact]
        public void OpenPartBesideASolid_ItsCellsCloseTheHole()
        {
            DMesh3 m = MeshMiteredOffsetNarrowFanTests.NarrowFan(100319, mirrored: true);
            m.RemoveTriangle(m.TriangleIndices().OrderByDescending(t => m.GetTriArea(t)).First(), true, false);
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(19, -1, -1), new Vector3d(21, 1, 1)));
            var op = Run(m, 0.1, MeshMiteredOffset.OffsetModes.DoubleSided);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.FlatVertexCellCount > 0);
            Assert.Equal(0, op.PlainUnionRuns);
        }

        // the faces of a rotated post on a plate are off their planes by rounding only (some 1e-16): the foot of the post gets no cell. A spread of 1e-8 is no rounding: it gets some
        [Fact]
        public void RoundingIsNoMismatch_ASmallSpreadIs()
        {
            var plate = DegenerateFamilies.Box(new Vector3d(-2, -2, -1), new Vector3d(2, 2, 0));
            var post = DegenerateFamilies.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 1));
            var union = new SolidBooleanPipeline(plate, post, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute());
            foreach (Similarity s in Similarity.All())
            {
                if (s.Translation != Vector3d.Zero) continue;      // (coordinates of 1e6 round the faces by 1e-10)
                var op = Run(Invariance.Transformed(union.Result, s), s.ApplyLength(0.1), MeshMiteredOffset.OffsetModes.Outward);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
                Assert.Equal(0, op.FlatVertexCellCount);
            }
            int withCells = 0;
            for (int seed = 1; seed <= 10; ++seed)
            {
                DMesh3 m = SharpFan(seed, spread: 1e-8);
                if (MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true) != "") continue;
                var op = Run(m, 0.1, MeshMiteredOffset.OffsetModes.Outward);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
                if (op.FlatVertexCellCount > 0) ++withCells;
            }
            Assert.True(withCells > 0, "no fan with a spread of 1e-8 got cells");
        }
    }
}
