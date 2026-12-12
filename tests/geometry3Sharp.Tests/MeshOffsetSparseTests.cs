using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The narrow-band (sparse) grid of MeshOffset (#2624, docs/design/MESH_OFFSET_NARROW_BAND.md): it must give the result of the dense grid bit
    /// for bit wherever both run (forced here with MeshOffset.ForceSparseForTests), in every similarity frame, serial and parallel, and it
    /// carries MaxGridNodes as a limit on the stored nodes.
    /// </summary>
    public class MeshOffsetSparseTests
    {
        static DMesh3 Box() => DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.7, 0.5));

        static DMesh3 Hollow()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 inner = DegenerateFamilies.Box(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            inner.ReverseOrientation();
            new MeshEditor(m).AppendMesh(inner);
            return m;
        }

        static DMesh3 Sphere() => CurvedSolids.Sphere(1.0, new Vector3d(0.3, -0.2, 0.1), 7);

        public static IEnumerable<object[]> Cases()
        {
            // shape, distance, relative cell: curved and sharp, outward and inward, coarse cells (nodes within 1.5 h of the input exist) and fine ones
            foreach (string shape in new[] { "box", "sphere", "cylinder", "hollow" })
                foreach (double d in new[] { 0.2, -0.2 })
                    foreach (double rc in new[] { 0.5, 0.25, 0.125 })
                        if (!(shape == "cylinder" && rc < 0.5) && !(shape == "hollow" && rc < 0.25))     // (cost: the 5 s rule; the cylinder's dense grid at 0.125 would not fit MaxGridNodes either)
                            yield return new object[] { shape, d, rc };
        }

        static DMesh3 Shape(string name)
        {
            switch (name) {
                case "box": return Box();
                case "sphere": return Sphere();
                case "cylinder": return MeshOffsetRecentreTests.Cylinder();
                default: return Hollow();
            }
        }

        static MeshOffset Run(DMesh3 m, double d, double rc, bool sparse, bool parallel = true, Action<MeshOffset> configure = null)
        {
            var o = new MeshOffset(m, d) { RelativeCellSize = rc, UseParallel = parallel };
            configure?.Invoke(o);
            try {
                MeshOffset.ForceSparseForTests = sparse;
                o.Compute();
            } finally { MeshOffset.ForceSparseForTests = false; }
            return o;
        }

        static MeshOffset RunKeeping(DMesh3 m, double d, double rc, bool sparse)
        {
            try { MeshOffset.KeepFieldForTests = true; return Run(m, d, rc, sparse); } finally { MeshOffset.KeepFieldForTests = false; }
        }

        // the candidate cells (as a list: the order too) and the value of every node of the grid, bit for bit: the nodes that are not stored are computed on demand
        static void AssertSameField(MeshOffset dense, MeshOffset sparse)
        {
            Assert.Equal(dense.FieldDimsForTests, sparse.FieldDimsForTests);
            Assert.Equal(dense.FieldCellsForTests.Count, sparse.FieldCellsForTests.Count);
            for (int i = 0; i < dense.FieldCellsForTests.Count; ++i)
                Assert.Equal(dense.FieldCellsForTests[i], sparse.FieldCellsForTests[i]);
            Vector3i n = dense.FieldDimsForTests;
            for (int l = -1; l <= n.z; ++l)
                for (int j = -1; j <= n.y; ++j)
                    for (int i = -1; i <= n.x; ++i) {
                        var node = new Vector3i(i, j, l);
                        Assert.True(BitConverter.DoubleToInt64Bits(dense.FieldValueForTests(node)) == BitConverter.DoubleToInt64Bits(sparse.FieldValueForTests(node)), "node " + node);
                    }
        }

        static void AssertSame(MeshOffset dense, MeshOffset sparse)
        {
            Assert.Equal(dense.ResultStatus, sparse.ResultStatus);
            Assert.Equal(dense.UsedCellSize, sparse.UsedCellSize);
            if (dense.Result == null) { Assert.Null(sparse.Result); return; }
            Assert.Equal("", Invariance.Difference(dense.Result, sparse.Result));
            Assert.Equal(dense.BandDeviation, sparse.BandDeviation);
            Assert.Equal(dense.UncertifiedTriangles, sparse.UncertifiedTriangles);
            Assert.Equal(dense.SelfIntersectionFree, sparse.SelfIntersectionFree);
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void SparseGrid_IsTheDenseResultBitForBit(string shape, double d, double rc)
        {
            DMesh3 m = Shape(shape);
            MeshOffset dense = Run(m, d, rc, false), sparse = Run(m, d, rc, true);
            Assert.False(dense.UsedSparseGrid);
            if (dense.ResultStatus == MeshOffset.Status.Success) {
                Assert.True(sparse.UsedSparseGrid);
                Assert.True(sparse.SparseStoredNodes > 0);
                AssertSame(dense, sparse);
                Assert.Empty(MeshRobustRepair.NotCleanReason(sparse.Result) ?? "");
            } else {
                // (an inset that leaves nothing: the dense grid refines or proves it Empty, the sparse one never claims Empty for an inset, below)
                Assert.NotEqual(MeshOffset.Status.Success, sparse.ResultStatus);
            }
        }

        // the field itself: the candidate cells and every node of the grid (stored or on demand), for coarse cells (nodes within 1.5 h of the input exist,
        // and inside a thin plate, nodes none of whose neighbours is farther than that) and finer ones
        [Theory]
        [InlineData("box", 0.2, 0.5)]
        [InlineData("box", -0.2, 0.5)]
        [InlineData("sphere", 0.3, 0.5)]
        [InlineData("sphere", -0.3, 0.25)]
        [InlineData("plate", 0.1, 0.5)]
        [InlineData("plate", -0.05, 0.5)]
        [InlineData("plate", -0.03, 0.25)]
        public void SparseGrid_CandidateCellsAndEveryNodeValue_AreTheDenseOnes(string shape, double d, double rc)
        {
            DMesh3 m = shape == "plate" ? DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.6, 0.12)) : Shape(shape);
            MeshOffset dense = RunKeeping(m, d, rc, false), sparse = RunKeeping(m, d, rc, true);
            Assert.True(sparse.UsedSparseGrid);
            Assert.NotEmpty(dense.FieldCellsForTests);
            AssertSameField(dense, sparse);
        }

        // the same on small spheres at many positions (other grid nodes): near nodes whose far neighbours are not stored (their side comes from the neighbour looked up
        // outside the stored set), near nodes inside the input, nodes the contouring asks for beyond the cells
        [Theory]
        [InlineData(0, 0.5, 0.2)]
        [InlineData(1, 0.5, 0.2)]
        [InlineData(2, 0.5, 0.2)]
        [InlineData(3, 0.5, 0.2)]
        [InlineData(4, 0.5, 0.2)]
        [InlineData(5, 0.5, -0.12)]
        [InlineData(6, 0.5, -0.12)]
        [InlineData(7, 0.5, -0.12)]
        [InlineData(8, 0.5, -0.12)]
        [InlineData(9, 0.5, -0.12)]
        public void SparseGrid_SmallSpheres_EveryNodeValueIsTheDenseOne(int seed, double rc, double d)
        {
            var rand = new Random(seed);
            DMesh3 m = CurvedSolids.Sphere(0.35 + 0.1 * rand.NextDouble(), new Vector3d(rand.NextDouble(), rand.NextDouble(), rand.NextDouble()), 4);
            MeshOffset dense = RunKeeping(m, d, rc, false), sparse = RunKeeping(m, d, rc, true);
            if (dense.FieldCellsForTests == null || dense.FieldCellsForTests.Count == 0) return;
            AssertSameField(dense, sparse);
        }

        // the 2^k frames and the others: the pow2 similarities give the same bits (mapped back); the sparse result is the dense one in every frame
        [Fact]
        public void SparseGrid_Similarities_Pow2BitIdentical_AndEqualToDense()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.7, 0.5));
            double d = 0.2;
            MeshOffset r0 = Run(new DMesh3(m), d, 0.25, true);
            Assert.Equal(MeshOffset.Status.Success, r0.ResultStatus);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset rs = Run(t, sim.ApplyLength(d), 0.25, true), rd = Run(t, sim.ApplyLength(d), 0.25, false);
                Assert.Equal(MeshOffset.Status.Success, rs.ResultStatus);
                AssertSame(rd, rs);
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(rs.Result, sim)));
                    Assert.Equal(r0.BandDeviation, rs.BandDeviation / sim.Scale);
                    Assert.Equal(r0.SparseStoredNodes, rs.SparseStoredNodes);
                }
            }
        }

        [Fact]
        public void SparseGrid_ScaleSweep_BitIdentical()
        {
            DMesh3 m = Sphere();
            MeshOffset r0 = Run(new DMesh3(m), 0.2, 0.25, true);
            foreach (int shift in new[] { -300, -1, 37, 300 }) {
                var c = new DMesh3(m);
                double s = Math.Pow(2, shift);
                foreach (int v in c.VertexIndices()) c.SetVertex(v, s * c.GetVertex(v));
                MeshOffset r = Run(c, 0.2 * s, 0.25, true);
                Assert.Equal(MeshOffset.Status.Success, r.ResultStatus);
                Assert.Equal(r0.SparseStoredNodes, r.SparseStoredNodes);
                var back = new DMesh3(r.Result);
                foreach (int v in back.VertexIndices()) back.SetVertex(v, back.GetVertex(v) / s);
                Assert.Equal("", Invariance.Difference(r0.Result, back));
            }
        }

        [Theory]
        [InlineData("sphere", 0.2)]
        [InlineData("hollow", -0.2)]
        public void SparseGrid_SerialEqualsParallel_AndRepeatedRuns(string shape, double d)
        {
            DMesh3 m = Shape(shape);
            MeshOffset ser = Run(m, d, 0.25, true, false), par = Run(m, d, 0.25, true, true), again = Run(m, d, 0.25, true, true);
            Assert.Equal(ser.SparseStoredNodes, par.SparseStoredNodes);
            AssertSame(ser, par);
            AssertSame(par, again);
        }

        [Fact]
        public void SparseGrid_Reuse_ComputeTwice_AndAfterChangingTheDistance()
        {
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.25 };
            try {
                MeshOffset.ForceSparseForTests = true;
                Assert.True(o.Compute());
                DMesh3 first = o.Result;
                Assert.True(o.Compute());
                Assert.Equal("", Invariance.Difference(first, o.Result));
                o.Distance = 0.3;
                Assert.True(o.Compute());
                Assert.Equal("", Invariance.Difference(Run(Sphere(), 0.3, 0.25, false).Result, o.Result));
            } finally { MeshOffset.ForceSparseForTests = false; }
        }

        // the dense grid does not fit MaxGridNodes, the stored nodes of the sparse one do (the point of #2624)
        [Fact]
        public void MaxGridNodes_CountsTheStoredNodes_NotTheDenseGrid()
        {
            DMesh3 m = Sphere();
            MeshOffset reference = Run(m, 0.2, 0.125, false);
            Assert.Equal(MeshOffset.Status.Success, reference.ResultStatus);
            MeshOffset sparse = Run(m, 0.2, 0.125, true);
            long stored = sparse.SparseStoredNodes;
            long dense = 80L * 80 * 80;
            // a limit far below the dense grid and above the stored nodes: the sparse grid runs, with the bits of the dense one
            MeshOffset small = Run(m, 0.2, 0.125, false, true, o => o.MaxGridNodes = Math.Max(stored * 4, 20000));
            Assert.True(small.MaxGridNodes < dense * 3);
            Assert.Equal(MeshOffset.Status.Success, small.ResultStatus);
            if (small.UsedSparseGrid) AssertSame(reference, small);
            // the stored nodes exactly are allowed, one less is not
            MeshOffset exact = Run(m, 0.2, 0.125, true, true, o => o.MaxGridNodes = stored);
            Assert.Equal(MeshOffset.Status.Success, exact.ResultStatus);
            Assert.Equal(stored, exact.SparseStoredNodes);
            MeshOffset one = Run(m, 0.2, 0.125, true, true, o => o.MaxGridNodes = stored - 1);
            Assert.Equal(MeshOffset.Status.GridTooLarge, one.ResultStatus);
            // below the stored nodes: GridTooLarge
            MeshOffset tight = Run(m, 0.2, 0.125, true, true, o => o.MaxGridNodes = stored / 2);
            Assert.Equal(MeshOffset.Status.GridTooLarge, tight.ResultStatus);
            Assert.Null(tight.Result);
        }

        [Fact]
        public void DenseGridOverTheLimit_RunsOnTheSparseGrid_AndIsTooLargeBeyondTheStoredNodes()
        {
            // the dense grid has about 3.4 million nodes (above the limit set here), the band about 4 times 6 / h^2 = 0.4 million
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            double r = 0.04;
            var o = new MeshOffset(m, r) { RelativeCellSize = 0.2, MaxGridNodes = 1000000 };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.True(o.UsedSparseGrid);
            Assert.InRange(o.SparseStoredNodes, 1, 1000000);
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result) ?? "");
            // the volume of the offset box (Steiner), within the band
            double steiner = 1 + 6 * r + Math.PI * 3 * r * r + 4.0 / 3.0 * Math.PI * r * r * r;
            double vol = MeshMeasurements.VolumeArea(o.Result, o.Result.TriangleIndices(), o.Result.GetVertex).x;
            Assert.True(Math.Abs(vol - steiner) < 7 * o.BandDeviation, $"{vol} vs {steiner}");
            var tight = new MeshOffset(m, r) { RelativeCellSize = 0.2, MaxGridNodes = 50000 };
            Assert.False(tight.Compute());
            Assert.Equal(MeshOffset.Status.GridTooLarge, tight.ResultStatus);
        }

        // an inset that leaves nothing: the dense grid proves Empty, the sparse one does not claim it (a kept cell without a sign change is no proof): NotResolved with a suggested cell
        [Fact]
        public void Inset_NothingLeft_SparseIsNotResolved_NeverEmpty()
        {
            DMesh3 m = Box();
            MeshOffset dense = Run(m, -0.6, 0.25, false), sparse = Run(m, -0.6, 0.25, true);
            Assert.Equal(MeshOffset.Status.Empty, dense.ResultStatus);
            Assert.Equal(MeshOffset.Status.NotResolved, sparse.ResultStatus);
            Assert.True(sparse.SuggestedCellSize > 0);
            // an outward offset is never empty: the sparse grid has a surface
            Assert.Equal(MeshOffset.Status.Success, Run(m, 0.6, 0.25, true).ResultStatus);
        }

        [Fact]
        public void SparseGrid_Cancelled_ReportsCancelled()
        {
            int calls = 0;
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.125, CancelF = () => ++calls > 4 };
            try { MeshOffset.ForceSparseForTests = true; Assert.False(o.Compute()); } finally { MeshOffset.ForceSparseForTests = false; }
            Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
        }
    }
}
