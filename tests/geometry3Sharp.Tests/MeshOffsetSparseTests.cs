using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The narrow-band (sparse) grid of MeshOffset (#2624, docs/internal/design/MESH_OFFSET_NARROW_BAND.md): it must give the result of the dense grid bit
    /// for bit wherever both run (forced here with MeshOffset.ForceSparseForTests), in every similarity frame, serial and parallel, and it
    /// is bounded by MaxStoredNodes (the dense limit MaxGridNodes only chooses the path).
    /// </summary>
    public class MeshOffsetSparseTests : IDisposable
    {
        // (tests of what the grids decide switch off the proof on cubes, which would give Empty before them: MeshOffsetEmptyProofTests)
        static void GridsAlone() { MeshOffset.SkipCubeProofForTests = true; }
        public void Dispose() { MeshOffset.SkipCubeProofForTests = false; MeshOffset.PreferSparseNodes = 0; }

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
            foreach (string shape in new[] { "box", "sphere", "hollow" })
                foreach (double d in new[] { 0.2, -0.2 })
                    foreach (double rc in new[] { 0.5, 0.25, 0.125 })
                        if (!(shape == "hollow" && rc < 0.5))     // (cost: the 5 s rule)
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
        [InlineData("rotbox", 0.1028227047153019, 0.4)]       // a stored node within 1.5 h whose far neighbours are all not stored (the side comes from the neighbour looked up outside the set)
        [InlineData("centrebox", 0.2, 0.5)]                   // the contouring asks for a far node that is not stored: its own inside test decides, not the neighbours
        public void SparseGrid_CandidateCellsAndEveryNodeValue_AreTheDenseOnes(string shape, double d, double rc)
        {
            DMesh3 m;
            if (shape == "plate") m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.6, 0.12));
            else if (shape == "rotbox") {
                m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.739359127329364, 0.14767715532690154));
                var q = new Quaterniond(new Vector3d(-0.34247529126819004, 0.45429075320916756, -0.3849329747655117).Normalized, 118.66629045394542);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v));
            } else if (shape == "centrebox")
                m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), 2 * new Vector3d(2 - 0.1371, 2 - 0.2713, 2 - 0.3891) * 0.1);
            else m = Shape(shape);
            MeshOffset dense = RunKeeping(m, d, rc, false), sparse = RunKeeping(m, d, rc, true);
            Assert.True(sparse.UsedSparseGrid);
            Assert.NotEmpty(dense.FieldCellsForTests);
            AssertSameField(dense, sparse);
            // the stored nodes are nodes of the grid (a cell beyond its edge would store nodes outside it)
            Vector3i n = dense.FieldDimsForTests;
            Assert.True(sparse.SparseStoredNodes <= (long)n.x * n.y * n.z, sparse.SparseStoredNodes + " vs " + n);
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

        // a level is tested in segments, and a level with more kept cells than the node limit is refused at the segment that passes
        // the limit: the same result for any segment size, and a band far too large is not tested to the end
        [Fact]
        public void SparseGrid_TestedInSegments_SameResult_AndRefusedBeforeTheLevelEnds()
        {
            DMesh3 m = Sphere();
            MeshOffset whole = Run(new DMesh3(m), 0.2, 0.25, true);
            Assert.Equal(MeshOffset.Status.Success, whole.ResultStatus);
            // (a quarter of the stored nodes: below the kept cells of the finest level, above those of the level before)
            long limit = whole.SparseStoredNodes / 4;
            try {
                MeshOffset.SparseTestSegmentForTests = 7;
                MeshOffset parts = Run(new DMesh3(m), 0.2, 0.25, true);
                AssertSame(whole, parts);
                Assert.Equal(whole.SparseStoredNodes, parts.SparseStoredNodes);
                Assert.Equal(whole.SparseCellsTested, parts.SparseCellsTested);
                MeshOffset refused = Run(new DMesh3(m), 0.2, 0.25, true, configure: o => o.MaxStoredNodes = limit);
                Assert.Equal(MeshOffset.Status.GridTooLarge, refused.ResultStatus);
                Assert.True(refused.SparseCellsTested < 3 * whole.SparseCellsTested / 4, refused.SparseCellsTested + " of " + whole.SparseCellsTested);
            } finally { MeshOffset.SparseTestSegmentForTests = 0; }
        }

        // a limit of no nodes, or a negative one, refuses the grid; it does not throw
        [Theory]
        [InlineData(0)]
        [InlineData(-1)]
        [InlineData(-2)]
        [InlineData(-1000)]
        public void SparseGrid_LimitOfNoNodes_IsGridTooLarge(long limit)
        {
            Assert.Equal(MeshOffset.Status.GridTooLarge, Run(Sphere(), 0.2, 0.25, true, configure: o => o.MaxStoredNodes = limit).ResultStatus);
        }

        // cells kept at the edge of the grid must not store nodes beyond it: the inset of 0.3 of a box of 0.5 leaves nothing, but the pruning keeps cells around the middle plane
        [Fact]
        public void SparseGrid_StoresOnlyNodesOfTheGrid()
        {
            MeshOffset sparse = RunKeeping(Box(), -0.3, 0.5, true);
            Vector3i n = sparse.FieldDimsForTests;
            Assert.InRange(sparse.SparseStoredNodes, 1, (long)n.x * n.y * n.z);
        }

        // a curved part with flat caps (5 s: Slow)
        [Theory]
        [Trait("Category", "Slow")]
        [InlineData(0.2)]
        [InlineData(-0.2)]
        public void SparseGrid_Cylinder_IsTheDenseResultBitForBit(double d)
        {
            DMesh3 m = MeshOffsetRecentreTests.Cylinder();
            MeshOffset dense = Run(m, d, 0.5, false), sparse = Run(m, d, 0.5, true);
            Assert.Equal(MeshOffset.Status.Success, dense.ResultStatus);
            AssertSame(dense, sparse);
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
            MeshOffset exact = Run(m, 0.2, 0.125, true, true, o => o.MaxStoredNodes = stored);
            Assert.Equal(MeshOffset.Status.Success, exact.ResultStatus);
            Assert.Equal(stored, exact.SparseStoredNodes);
            MeshOffset one = Run(m, 0.2, 0.125, true, true, o => o.MaxStoredNodes = stored - 1);
            Assert.Equal(MeshOffset.Status.GridTooLarge, one.ResultStatus);
            // below the stored nodes: GridTooLarge
            MeshOffset tight = Run(m, 0.2, 0.125, true, true, o => o.MaxStoredNodes = stored / 2);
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
            var tight = new MeshOffset(m, r) { RelativeCellSize = 0.2, MaxGridNodes = 1000000, MaxStoredNodes = 50000 };
            Assert.False(tight.Compute());
            Assert.Equal(MeshOffset.Status.GridTooLarge, tight.ResultStatus);
        }

        // an inset that leaves nothing: every cell is pruned (a proof), as the dense grid says Empty; an outward offset is never empty
        [Fact]
        public void Inset_NothingLeft_IsEmpty_AsTheDenseGrid()
        {
            DMesh3 m = Box();
            Assert.Equal(MeshOffset.Status.Empty, Run(m, -0.6, 0.25, false).ResultStatus);
            Assert.Equal(MeshOffset.Status.Empty, Run(m, -0.6, 0.25, true).ResultStatus);
            Assert.Equal(MeshOffset.Status.Success, Run(m, 0.6, 0.25, true).ResultStatus);
        }

        // the dense grid's Empty (no node deep enough) on rotated boxes and spheres, which the pruning alone keeps cells around: the sparse grid says the same
        [Theory]
        [InlineData(0, -0.36)]
        [InlineData(1, -0.33)]
        [InlineData(2, -0.31)]
        [InlineData(3, -0.4)]
        public void Inset_Rotated_EmptyAsTheDenseGrid(int seed, double d)
        {
            var rand = new Random(seed);
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.7, 0.5));
            var q = new Quaterniond(new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5).Normalized, 360 * rand.NextDouble());
            foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v));
            MeshOffset dense = Run(m, d, 0.25, false), sparse = Run(m, d, 0.25, true);
            Assert.Equal(dense.ResultStatus, sparse.ResultStatus);
            DMesh3 s = Sphere();
            Assert.Equal(Run(s, -1.2, 0.25, false).ResultStatus, Run(s, -1.2, 0.25, true).ResultStatus);
        }

        // a part thinner than the grid is left (a plate of 0.02 inset by 0.01: the zero set is its mid plane, between nodes): kept cells without a sign change are no proof of Empty;
        // the sparse grid halves the cell and retries at the suggested cell as the dense one (without room for a sparse refinement it is NotResolved with the cell before it)
        [Fact]
        public void Inset_ThinPartLeft_IsNotResolved_WithTheSuggestedCell_WhereTheSparseGridCannotRefine()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 0.6, 0.02));
            MeshOffset sparse = Run(m, -0.01, 0.25, true, true, o => { o.MaxRefinementNodes = 100; o.RetryAtSuggestedCell = false; });
            Assert.Equal(MeshOffset.Status.NotResolved, sparse.ResultStatus);
            Assert.Equal(0.25 * sparse.UsedCellSize, sparse.SuggestedCellSize, 15);
            Assert.Equal(0.0025, sparse.UsedCellSize, 12);
            Assert.True(sparse.RefinementLimited);
        }

        // (7^3 = 343 parts: the finest level keeps 51793 cells and stores 102214 nodes, the level of 2 cells keeps 13377; the ratios (kept at a coarse level to stored nodes, 0.13) are the same as at 12^3
        // (1728 parts, 11 s), so a per-level rule of one eighth of the limit refuses here too: mutant `keptCount > capFinest / 8` fails this test)
        // scattered small parts: the pruning keeps many cells at a coarse level, but the stored nodes stay few; MaxStoredNodes = the stored nodes is allowed, one less is not
        [Fact]
        public void ScatteredParts_MaxStoredNodesAtTheStoredNodes_Succeeds()
        {
            var m = new DMesh3();
            var ed = new MeshEditor(m);
            for (int i = 0; i < 7; ++i) for (int j = 0; j < 7; ++j) for (int k = 0; k < 7; ++k)
                        ed.AppendMesh(DegenerateFamilies.Box(new Vector3d(12 * i - 0.01, 12 * j - 0.01, 12 * k - 0.01), new Vector3d(12 * i + 0.01, 12 * j + 0.01, 12 * k + 0.01)));
            MeshOffset big = Run(m, 0.05, 0.5, false);
            Assert.Equal(MeshOffset.Status.Success, big.ResultStatus);
            Assert.True(big.UsedSparseGrid);
            long stored = big.SparseStoredNodes;
            MeshOffset exact = Run(m, 0.05, 0.5, false, true, o => o.MaxStoredNodes = stored);
            Assert.Equal(MeshOffset.Status.Success, exact.ResultStatus);
            Assert.Equal("", Invariance.Difference(big.Result, exact.Result));
            Assert.Equal(MeshOffset.Status.GridTooLarge, Run(m, 0.05, 0.5, false, true, o => o.MaxStoredNodes = stored - 1).ResultStatus);
        }

        [Fact]
        public void SparseGrid_Cancelled_ReportsCancelled()
        {
            int calls = 0;
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.125, CancelF = () => ++calls > 4 };
            try { MeshOffset.ForceSparseForTests = true; Assert.False(o.Compute()); } finally { MeshOffset.ForceSparseForTests = false; }
            Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
        }

        // the two memory caps are pinned: the stored-node limit is cut to 2^27 - 16 (the hash table stays below 2 GiB), the children array is refused above its entry limit
        [Fact]
        public void StoredNodeLimit_IsCutTo2Pow27Minus16_WhateverTheOption()
        {
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.25, MaxStoredNodes = long.MaxValue };
            MeshOffset.ForceSparseForTests = true;
            try { o.Compute(); } finally { MeshOffset.ForceSparseForTests = false; }
            Assert.Equal((1L << 27) - 16, o.SparseStoredLimitUsed);
            Assert.True(MeshOffset.ChildrenArrayTooLarge((1L << 24) + 1));
            Assert.False(MeshOffset.ChildrenArrayTooLarge(1L << 24));
        }

        [Fact]
        public void ChildrenArrayAboveItsLimit_IsGridTooLarge()
        {
            var ok = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.125 };
            MeshOffset.ForceSparseForTests = true;
            try { ok.Compute(); } finally { MeshOffset.ForceSparseForTests = false; }
            Assert.Equal(MeshOffset.Status.Success, ok.ResultStatus);
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.125 };
            MeshOffset.ForceSparseForTests = true; MeshOffset.ChildrenEntriesLimitForTests = 16;
            try { o.Compute(); } finally { MeshOffset.ForceSparseForTests = false; MeshOffset.ChildrenEntriesLimitForTests = 0; }
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
        }

        [Fact]
        public void DefaultMaxStoredNodes_IsTenMillion() { Assert.Equal(10000000L, new MeshOffset(Box(), 0.1).MaxStoredNodes); }

        // the rule of the Empty proof: strictly below |d| less 0.8661 cells (the half diagonal of a cell), the boundary pinned
        [Fact]
        public void NodesExcludeAPart_BoundaryIsHalfTheCellDiagonal()
        {
            double ad = 0.4, h = 0.1;
            Assert.True(MeshOffset.NodesExcludeAPart(ad - 0.8661 * h - 1e-9, ad, h));
            Assert.False(MeshOffset.NodesExcludeAPart(ad - 0.8661 * h, ad, h));
            Assert.False(MeshOffset.NodesExcludeAPart(ad - 0.866 * h, ad, h));
            Assert.False(MeshOffset.NodesExcludeAPart(ad - 0.8 * h, ad, h));
            Assert.True(MeshOffset.NodesExcludeAPart(ad - 0.9 * h, ad, h));
            Assert.True(MeshOffset.NodesExcludeAPart(0, ad, h));
        }

        // a polyhedral ball of inradius just above |d| left in an inset (a part exists), with a small far-away part that sets the box so that the ball's centre
        // is the exact centre of a grid cell (the farthest a node can be from it, 0.866 cells): never Empty, on the dense and the sparse grid.
        // Nodes whose side is not known count in the bound: with sideOf < 0 instead of <= 0 the nodes within 1.5 cells would be left out and Empty claimed
        [Theory]
        [InlineData(0.0005)]
        [InlineData(0.02)]
        public void BallAtACellCentre_IsNotEmpty_DenseAndSparse(double extraInradius)
        {
            double ad = 0.2, h = 0.5 * ad;
            DMesh3 ball = CurvedSolids.Sphere(1.0, Vector3d.Zero, 8);
            double inr = double.MaxValue;
            foreach (int t in ball.TriangleIndices()) {
                Index3i tv = ball.GetTriangle(t);
                Vector3d a = ball.GetVertex(tv.a), b = ball.GetVertex(tv.b), c = ball.GetVertex(tv.c);
                inr = Math.Min(inr, Math.Abs(Vector3d.Cross(b - a, c - a).Normalized.Dot(a)));
            }
            double scale = (ad + extraInradius) / inr;
            double[] shiftAxis = { 0.1371, 0.2713, 0.3891 };             // MeshOffset's first grid shift
            var centre = new Vector3d(0, 0, 0);
            for (int a = 0; a < 3; ++a) centre[a] = 0.0 + h * (10 + 0.5 - 2 - shiftAxis[a]);     // origin = box min - 2 h - shift h, the box min is 0 (the small part)
            var m = new DMesh3(ball);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, scale * m.GetVertex(v) + centre);
            new MeshEditor(m).AppendMesh(DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(0.05, 0.05, 0.05)));   // it is gone after the inset: its nodes are not deeper than 0.025
            double top = centre.x + scale;
            Assert.InRange(top, 1.0, 1.99);                               // the extent is in [1, 2): the computation runs in the frame of the input
            foreach (bool sparse in new[] { false, true }) {
                MeshOffset o = Run(m, -ad, 0.5, sparse, true, x => x.MaxCellRefinements = 0);
                Assert.NotEqual(MeshOffset.Status.Empty, o.ResultStatus);
            }
        }

        // the unknown-side nodes of the dense test BallBetweenTheNodes_UnknownSideNodes_AreNotEmpty, on the sparse grid
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.1)]
        [InlineData(0.2)]
        public void BallBetweenTheNodes_UnknownSideNodes_AreNotEmpty_Sparse(double shift)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 8 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(shift, 0.7 * shift, 0.4 * shift));
            MeshOffset o = Run(m, -0.48, 0.5, true, true, x => { x.RetryAtSuggestedCell = false; x.MaxCellRefinements = 0; });
            Assert.True(o.UsedSparseGrid);
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
        }

        // the caps as arithmetic: stored nodes at most 2^27 - 16 (the hash table stays at 2^28 ints), the children array of a level at most 2^27 entries
        [Fact]
        public void Caps_ArePinned()
        {
            Assert.Equal(10000000L, MeshOffset.EffectiveStoredLimit(10000000L));
            Assert.Equal((1L << 27) - 16, MeshOffset.EffectiveStoredLimit(long.MaxValue));
            Assert.Equal((1L << 27) - 16, MeshOffset.EffectiveStoredLimit(1L << 27));
            Assert.Equal(-5L, MeshOffset.EffectiveStoredLimit(-5L));
            Assert.True(((1L << 27) - 16 + 8 + 1) * 2 <= (1L << 28));               // the table never grows past 2^28 ints before the refusal
            Assert.False(MeshOffset.ChildrenArrayTooLarge(1L << 24));
            Assert.True(MeshOffset.ChildrenArrayTooLarge((1L << 24) + 1));
            Assert.False(MeshOffset.ChildrenArrayTooLarge(0));
        }

        // a dense grid of many nodes runs on the sparse grid (#3201): the result of the dense grid, twice on one instance, serial and parallel
        [Theory]
        [InlineData("box", 0.2, 0.25)]
        [InlineData("box", -0.2, 0.25)]
        [InlineData("sphere", -0.2, 0.25)]
        [InlineData("hollow", 0.2, 0.5)]
        [InlineData("hollow", -0.2, 0.5)]
        public void LargeDenseGrid_RunsOnTheSparseGrid_WithTheSameResult(string shape, double d, double rc)
        {
            DMesh3 m = Shape(shape);
            MeshOffset dense = Run(m, d, rc, false);
            Assert.False(dense.UsedSparseGrid);
            Assert.Equal(MeshOffset.Status.Success, dense.ResultStatus);
            MeshOffset.PreferSparseNodes = 1;
            foreach (bool parallel in new[] { false, true }) {
                MeshOffset o = Run(m, d, rc, false, parallel);
                for (int twice = 0; twice < 2; ++twice) {
                    Assert.True(o.UsedSparseGrid);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result) ?? "");
                    AssertSame(dense, o);
                    if (twice == 0) o.Compute();
                }
            }
        }

        // the limit is on the nodes of the dense grid, which fits: 4 million by default
        [Fact]
        public void LargeDenseGrid_TheLimitIsFourMillionNodes()
        {
            Assert.Equal(4000000, MeshOffset.PreferSparseNodes);
            DMesh3 m = Box();
            MeshOffset dense = RunKeeping(m, 0.2, 0.25, false);
            Vector3i n = dense.FieldDimsForTests;
            long nodes = (long)n.x * n.y * n.z;
            MeshOffset.PreferSparseNodes = nodes;
            Assert.False(Run(m, 0.2, 0.25, false).UsedSparseGrid);
            MeshOffset.PreferSparseNodes = nodes - 1;
            Assert.True(Run(m, 0.2, 0.25, false).UsedSparseGrid);
        }

        [Fact]
        public void LargeDenseGrid_OnTheSparseGrid_IsScaleInvariant()
        {
            MeshOffset.PreferSparseNodes = 1;
            MeshOffset at1 = Run(Box(), -0.2, 0.25, false);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Box(), sim);
                MeshOffset.PreferSparseNodes = long.MaxValue;
                MeshOffset dense = Run(m, sim.ApplyLength(-0.2), 0.25, false);
                MeshOffset.PreferSparseNodes = 1;
                MeshOffset sparse = Run(m, sim.ApplyLength(-0.2), 0.25, false);
                Assert.False(dense.UsedSparseGrid, sim.Name);
                Assert.True(sparse.UsedSparseGrid, sim.Name);
                Assert.True(sparse.ResultStatus == MeshOffset.Status.Success, sim.Name);
                AssertSame(dense, sparse);
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(at1.Result, Invariance.MappedBack(sparse.Result, sim)));
            }
        }

        // more stored nodes than MaxStoredNodes: the dense grid runs, as without the preference (not GridTooLarge)
        [Fact]
        public void LargeDenseGrid_WhoseBandIsTooLarge_RunsDense()
        {
            DMesh3 m = Box();
            MeshOffset dense = Run(m, 0.2, 0.25, false, true, o => o.MaxStoredNodes = 100);
            MeshOffset.PreferSparseNodes = 1;
            MeshOffset o1 = Run(m, 0.2, 0.25, false, true, o => o.MaxStoredNodes = 100);
            Assert.False(o1.UsedSparseGrid);
            Assert.Equal(MeshOffset.Status.Success, o1.ResultStatus);
            AssertSame(dense, o1);
        }

        // insets that leave little or nothing, with the grids alone and all their next steps (halving, retry, none): the verdict, the cell and the reports
        // of the dense grid. The box is 0.5 thin, so 0.25 is the depth where nothing is left
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void LargeDenseGrid_NothingFound_KeepsTheVerdictOfTheDenseGrid(bool retry)
        {
            GridsAlone();
            DMesh3 m = Box();
            var seen = new HashSet<MeshOffset.Status>();
            foreach (double d in new[] { -0.235, -0.248, -0.2525, -0.255, -0.26, -0.27, -0.28, -0.29, -0.3, -0.35 })
                foreach (int halvings in new[] { 0, 1, -1 }) {         // (-1: one halving, with less room than the grid that found nothing stores)
                    Action<MeshOffset> set = o => { o.MaxCellRefinements = Math.Abs(halvings); o.RetryAtSuggestedCell = retry; if (halvings < 0) o.MaxRefinementNodes = 300; };
                    MeshOffset.PreferSparseNodes = long.MaxValue;
                    MeshOffset dense = Run(m, d, 0.25, false, true, set);
                    MeshOffset.PreferSparseNodes = 1;
                    MeshOffset sparse = Run(m, d, 0.25, false, true, set);
                    string at = d + " " + halvings;
                    Assert.True(dense.ResultStatus == sparse.ResultStatus, at + ": " + dense.ResultStatus + ", " + sparse.ResultStatus);
                    AssertSame(dense, sparse);
                    Assert.True(dense.SuggestedCellSize == sparse.SuggestedCellSize && dense.RetriedAtSuggestedCell == sparse.RetriedAtSuggestedCell
                                && dense.RefinementLimited == sparse.RefinementLimited, at);
                    seen.Add(dense.ResultStatus);
                }
            Assert.Contains(MeshOffset.Status.Empty, seen);
            Assert.Contains(MeshOffset.Status.NotResolved, seen);
            Assert.Contains(MeshOffset.Status.Success, seen);
        }

        // a halving that does not fit: the report names the grid that ran before it
        [Fact]
        public void LargeDenseGrid_TheHalvingDoesNotFit_ReportsTheSparseGridThatRan()
        {
            GridsAlone();
            Action<MeshOffset> set = o => { o.MaxCellRefinements = 1; o.RetryAtSuggestedCell = false; o.MaxRefinementNodes = 1; };
            MeshOffset dense = Run(Box(), -0.2525, 0.25, false, true, set);
            MeshOffset.PreferSparseNodes = 1;
            MeshOffset sparse = Run(Box(), -0.2525, 0.25, false, true, set);
            Assert.Equal(MeshOffset.Status.NotResolved, dense.ResultStatus);
            AssertSame(dense, sparse);
            Assert.True(dense.RefinementLimited && sparse.RefinementLimited);
            Assert.False(dense.UsedSparseGrid);
            Assert.True(sparse.UsedSparseGrid);
            Assert.True(sparse.SparseStoredNodes > 0);
        }

        // the halving is chosen as for the dense grid, not by the nodes that the sparse one stored: with these limits it would be left out, and the cell stay twice as large
        [Fact]
        public void LargeDenseGrid_NothingFound_HalvesAsTheDenseGrid()
        {
            GridsAlone();
            Action<MeshOffset> set = o => { o.MaxCellRefinements = 1; o.RetryAtSuggestedCell = false; o.MaxRefinementNodes = 800; };
            MeshOffset dense = Run(Box(), -0.248, 0.5, false, true, set);
            MeshOffset.PreferSparseNodes = 1;
            MeshOffset sparse = Run(Box(), -0.248, 0.5, false, true, set);
            Assert.Equal(0.25 * 0.248, dense.UsedCellSize, 12);
            AssertSame(dense, sparse);
            Assert.Equal(dense.RefinementLimited, sparse.RefinementLimited);
        }

        // the reports of a run do not outlive it: a sparse run, then a dense one on the same instance
        [Fact]
        public void UsedSparseGrid_IsReset_OnReuse()
        {
            var o = new MeshOffset(Sphere(), 0.2) { RelativeCellSize = 0.25 };
            try {
                MeshOffset.ForceSparseForTests = true;
                Assert.True(o.Compute());
                Assert.True(o.UsedSparseGrid);
                Assert.True(o.SparseStoredNodes > 0);
            } finally { MeshOffset.ForceSparseForTests = false; }
            double d = o.Distance;
            o.Distance = 0;                                              // refused before the grid: nothing of the sparse run is reported
            Assert.False(o.Compute());
            Assert.False(o.UsedSparseGrid);
            Assert.Equal(0, o.SparseStoredNodes);
            o.Distance = d;
            Assert.True(o.Compute());
            Assert.False(o.UsedSparseGrid);
            Assert.Equal(0, o.SparseStoredNodes);
        }

        // an axis of more than 2^21 cells is refused as GridTooLarge, on the sparse path
        [Fact]
        public void AxisOver2Pow21Cells_IsGridTooLarge_OnTheSparseGrid()
        {
            var o = new MeshOffset(Box(), -1e-7) { CellSize = 5e-8 };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
            Assert.True(o.UsedSparseGrid);
        }

        // the halvings and the retry on the sparse grid: with the sparse grid forced on every grid, the verdict, the cell and the mesh are those of the dense refinement
        [Theory]
        [InlineData(-0.235)]
        [InlineData(-0.245)]
        [InlineData(-0.2525)]
        public void SparseRefinement_IsTheDenseRefinement(double d)
        {
            DMesh3 m = Box();
            MeshOffset dense = Run(m, d, 0.25, false), sparse = Run(m, d, 0.25, true);
            Assert.True(sparse.UsedSparseGrid);
            Assert.Equal(dense.RetriedAtSuggestedCell, sparse.RetriedAtSuggestedCell);
            Assert.Equal(dense.RefinementLimited, sparse.RefinementLimited);
            Assert.Equal(dense.SuggestedCellSize, sparse.SuggestedCellSize);
            AssertSame(dense, sparse);
        }

        // an inset beyond the part: the sparse grid proves Empty at the first grid (every cell pruned), the dense one after its halvings and its retry
        [Fact]
        public void InsetBeyondThePart_SparseIsEmptyAtOnce_DenseAfterTheRetry()
        {
            DMesh3 m = Box();
            MeshOffset dense = Run(m, -0.26, 0.25, false), sparse = Run(m, -0.26, 0.25, true);
            Assert.Equal(MeshOffset.Status.Empty, dense.ResultStatus);
            Assert.Equal(MeshOffset.Status.Empty, sparse.ResultStatus);
            Assert.False(sparse.RetriedAtSuggestedCell);
        }

        // master's order is kept bit for bit: the halving beyond MaxRefinementNodes is not run on the sparse grid where the dense retry at the suggested cell runs
        [Fact]
        public void DenseRetryWhereItFits_IsRunBeforeAnySparseHalving()
        {
            MeshOffset r = Run(Box(), -0.235, 0.25, false, true, o => o.MaxRefinementNodes = 20000);
            Assert.True(r.RetriedAtSuggestedCell);
            Assert.Equal(MeshOffset.Status.Success, r.ResultStatus);
            var byHand = new MeshOffset(Box(), -0.235) { CellSize = r.UsedCellSize, MaxCellRefinements = 0, RetryAtSuggestedCell = false };
            byHand.Compute();
            AssertSame(byHand, r);
        }

        [Fact]
        public void EmptyAtTheDenseRetry_IsNotNotResolvedBySparseHalving()
        {
            var o = new MeshOffset(Sphere(), -0.99) { RelativeCellSize = 0.25, MaxRefinementNodes = 41887 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.Empty, o.ResultStatus);
        }

        // a refused halving followed by a refused retry is still RefinementLimited; UsedSparseGrid names the grid of UsedCellSize
        [Fact]
        public void RefusedHalvingThenRefusedRetry_IsRefinementLimited()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 20000, MaxStoredNodes = 200 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.True(o.RefinementLimited);
        }

        [Fact]
        public void RefusedLaterSparseGrid_ReportsTheGridBefore()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, RetryAtSuggestedCell = false, MaxStoredNodes = 1 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.False(o.UsedSparseGrid);
            Assert.Equal(0, o.SparseStoredNodes);
        }

        // the dense retry is gated on the quarter cell (a quarter, not a half, of the cell: 64 times the nodes)
        [Fact]
        public void DenseRetryGate_IsTheQuarterCell()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, MaxGridNodes = 50000 };
            o.Compute();
            Assert.False(o.RetriedAtSuggestedCell);       // the dense retry does not fit MaxGridNodes: the halving runs on the sparse grid
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.True(o.UsedSparseGrid);
        }

        // a halving that is not run for the limits is reported, even where the retry is then refused too
        [Fact]
        public void HalvingNotRunForTheLimits_IsRefinementLimited()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 1000, MaxRefinementNodes = 186, MaxStoredNodes = 744 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.True(o.RefinementLimited);
        }

        // the halving's sparse grid is bounded by MaxRefinementNodes, the retry's by MaxStoredNodes alone
        [Fact]
        public void SparseHalving_IsBoundedByMaxRefinementNodes()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, RetryAtSuggestedCell = false };
            o.Compute();
            Assert.True(o.UsedSparseGrid);
            Assert.Equal(20000L, o.SparseStoredLimitUsed);
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
        }

        [Fact]
        public void SparseRetry_IsNotBoundedByMaxRefinementNodes()
        {
            var plain = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0 };
            plain.Compute();
            Assert.True(plain.RetriedAtSuggestedCell); Assert.True(plain.UsedSparseGrid);
            Assert.True(plain.SparseStoredNodes > 100);
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxRefinementNodes = 100 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            AssertSame(plain, o);
        }

        // the opt-in cap of the retry (#2625): a retry grid over MaxStoredNodes is refused by default and runs with MaxStoredNodesForRetry, with the result of the run with room everywhere
        [Fact]
        public void MaxStoredNodesForRetry_LetsTheRetryRun_AndDefaultChangesNothing()
        {
            var room = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0 };
            room.Compute();
            Assert.True(room.RetriedAtSuggestedCell); Assert.True(room.UsedSparseGrid);
            long n = room.SparseStoredNodes;
            Assert.True(n > 100);
            var tight = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxStoredNodes = n - 1 };
            tight.Compute();
            Assert.NotEqual(MeshOffset.Status.Success, tight.ResultStatus);            // the default of the retry is MaxStoredNodes
            var opt = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxStoredNodes = n - 1, MaxStoredNodesForRetry = n };
            opt.Compute();
            Assert.Equal(MeshOffset.Status.Success, opt.ResultStatus);
            AssertSame(room, opt);
            var same = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxStoredNodes = n - 1, MaxStoredNodesForRetry = n - 1 };
            same.Compute();
            Assert.Equal(tight.ResultStatus, same.ResultStatus);
        }

        // the gate of the retry (a first sparse grid of E nodes, a retry needs about 4E): it uses the retry cap, not MaxStoredNodes
        [Fact]
        public void MaxStoredNodesForRetry_IsTheGateOfTheRetryToo()
        {
            Func<Action<MeshOffset>, MeshOffset> run = cfg => {
                var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0 };
                cfg(o);
                try { MeshOffset.ForceSparseForTests = true; o.Compute(); } finally { MeshOffset.ForceSparseForTests = false; }
                return o;
            };
            MeshOffset first = run(o => o.RetryAtSuggestedCell = false);
            long e = first.SparseStoredNodes;
            Assert.True(e > 0);
            MeshOffset room = run(o => { });
            Assert.True(room.RetriedAtSuggestedCell);
            long cap = Math.Max(4 * e, room.SparseStoredNodes);
            MeshOffset plain = run(o => o.MaxStoredNodes = 2 * e);                       // E fits, 4E does not: the retry is not run
            Assert.False(plain.RetriedAtSuggestedCell);
            Assert.Equal(MeshOffset.Status.NotResolved, plain.ResultStatus);
            MeshOffset opt = run(o => { o.MaxStoredNodes = 2 * e; o.MaxStoredNodesForRetry = cap; });
            Assert.True(opt.RetriedAtSuggestedCell);
            Assert.Equal(MeshOffset.Status.Success, opt.ResultStatus);
            AssertSame(room, opt);
        }

        // the option does not widen the halvings (MaxStoredNodes = 1 refuses a later sparse grid whatever the retry cap is)
        [Fact]
        public void MaxStoredNodesForRetry_DoesNotWidenTheHalvings()
        {
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, RetryAtSuggestedCell = false, MaxStoredNodes = 1, MaxStoredNodesForRetry = 100000000 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.False(o.UsedSparseGrid);
            Assert.Equal(0, o.SparseStoredNodes);
        }

        // a second Compute() on one instance with the option set gives the same result, and a negative value acts as 0
        [Fact]
        public void MaxStoredNodesForRetry_Reuse_AndNegativeActsAsZero()
        {
            var room = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0 };
            room.Compute();
            long n = room.SparseStoredNodes;
            var o = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxStoredNodes = n - 1, MaxStoredNodesForRetry = n };
            Assert.True(o.Compute());
            DMesh3 a = new DMesh3(o.Result);
            Assert.True(o.Compute());
            AssertSame(room, o);
            Assert.Equal(a.TriangleCount, o.Result.TriangleCount);
            var neg = new MeshOffset(Box(), -0.245) { RelativeCellSize = 0.25, MaxGridNodes = 50000, MaxCellRefinements = 0, MaxStoredNodes = n - 1, MaxStoredNodesForRetry = -5 };
            neg.Compute();
            Assert.NotEqual(MeshOffset.Status.Success, neg.ResultStatus);
        }

        // a halving whose dense grid is over MaxRefinementNodes (the old verdict: NotResolved, limited) runs on the sparse grid and gives the result of the dense halving with room
        [Fact]
        public void HalvingOverTheDenseBudget_RunsOnTheSparseGrid()
        {
            DMesh3 m = Box();
            MeshOffset room = Run(m, -0.245, 0.25, false, true, o => o.RetryAtSuggestedCell = false);
            Assert.Equal(MeshOffset.Status.Success, room.ResultStatus);
            Assert.True(room.UsedCellSize < 0.25 * 0.245);                     // it was refined
            MeshOffset tight = Run(m, -0.245, 0.25, false, true, o => { o.RetryAtSuggestedCell = false; o.MaxRefinementNodes = 20000; });
            Assert.True(tight.UsedSparseGrid);
            Assert.Equal(MeshOffset.Status.Success, tight.ResultStatus);
            AssertSame(room, tight);
        }

        // the retry at the suggested cell where its dense grid is over MaxGridNodes: the sparse grid gives the run of CellSize = the cell of the retry (a quarter of the first)
        [Fact]
        public void RetryOverTheDenseLimit_RunsOnTheSparseGrid()
        {
            GridsAlone();
            DMesh3 m = Box();
            double d = -0.2525;
            MeshOffset retry = Run(m, d, 0.25, false, true, o => { o.MaxCellRefinements = 0; o.MaxGridNodes = 50000; });
            Assert.True(retry.RetriedAtSuggestedCell);
            Assert.True(retry.UsedSparseGrid);
            Assert.Equal(0.25 * 0.25 * 0.2525, retry.UsedCellSize, 12);
            var byHand = new MeshOffset(m, d) { CellSize = retry.UsedCellSize, MaxCellRefinements = 0, RetryAtSuggestedCell = false };
            byHand.Compute();
            Assert.False(byHand.UsedSparseGrid);
            Assert.Equal(byHand.ResultStatus, retry.ResultStatus);
            if (byHand.Result != null) Assert.Equal("", Invariance.Difference(byHand.Result, retry.Result));
        }

        // where the dense retry at the suggested cell runs instead of a sparse halving, that halving is tried for the emptiness proof
        // alone (#3147). The box is 0.5 thin: an inset of 0.28 is proven to remove it at half the cell, not at the first
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void EmptyProvenAtHalfTheCell_RunsNoRetry(bool parallel)
        {
            GridsAlone();
            var o = new MeshOffset(Box(), -0.28) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, UseParallel = parallel };
            for (int twice = 0; twice < 2; ++twice) {
                Assert.False(o.Compute());
                Assert.Equal(MeshOffset.Status.Empty, o.ResultStatus);
                Assert.False(o.RetriedAtSuggestedCell);
                Assert.True(o.UsedSparseGrid);
                Assert.Equal(0.5 * 0.25 * 0.28, o.UsedCellSize, 12);
            }
        }

        // not proven at half the cell (a part is left, or nothing is decided): the retry runs at a quarter, as without the try
        [Theory]
        [InlineData(-0.235, true)]
        [InlineData(-0.255, false)]
        public void NotProvenAtHalfTheCell_TheRetryRunsAsBefore(double d, bool found)
        {
            GridsAlone();
            var o = new MeshOffset(Box(), d) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000 };
            Assert.Equal(found, o.Compute());
            Assert.Equal(found ? MeshOffset.Status.Success : MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.True(o.RetriedAtSuggestedCell);
            Assert.Equal(0.25 * 0.25 * -d, o.UsedCellSize, 12);
        }

        // a proof grid over its limit, or no halving allowed: no proof, the retry decides (a grid that is too large has no
        // distances and must not count as empty)
        [Theory]
        [InlineData(-0.235, 200, 2, MeshOffset.Status.Success)]
        [InlineData(-0.28, 8, 2, MeshOffset.Status.Empty)]
        [InlineData(-0.28, 20000, 0, MeshOffset.Status.Empty)]
        public void NoProofWithinTheLimits_TheRetryRuns(double d, int maxRefinementNodes, int maxCellRefinements, MeshOffset.Status expected)
        {
            GridsAlone();
            var o = new MeshOffset(Box(), d) { RelativeCellSize = 0.25, MaxRefinementNodes = maxRefinementNodes, MaxCellRefinements = maxCellRefinements };
            o.Compute();
            Assert.Equal(expected, o.ResultStatus);
            Assert.True(o.RetriedAtSuggestedCell);
        }

        // a cancel request that is seen once only (also one seen by the proof grid alone) ends in Cancelled
        [Fact]
        public void EmptyProof_CancelledOnce_IsCancelled()
        {
            GridsAlone();
            int calls = 0;
            var o = new MeshOffset(Box(), -0.28) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, UseParallel = false };
            o.CancelF = () => { ++calls; return false; };
            o.Compute();
            int total = calls;
            Assert.True(total > 3);
            for (int at = 1; at <= total; ++at) {
                int n = 0;
                o.CancelF = () => ++n == at;
                Assert.False(o.Compute());
                Assert.True(o.ResultStatus == MeshOffset.Status.Cancelled, "cancel at call " + at + " of " + total + ": " + o.ResultStatus);
            }
        }

        [Fact]
        public void EmptyProof_Similarities_AndSerialEqualsParallel()
        {
            DMesh3 m = Box();
            const double d = -0.28;
            var r0 = new MeshOffset(m, d) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000 };
            r0.Compute();
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 t = Invariance.Transformed(m, sim);
                var par = new MeshOffset(t, sim.ApplyLength(d)) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000 };
                var ser = new MeshOffset(t, sim.ApplyLength(d)) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000, UseParallel = false };
                par.Compute(); ser.Compute();
                Assert.Equal(MeshOffset.Status.Empty, par.ResultStatus);
                Assert.Equal(par.ResultStatus, ser.ResultStatus);
                Assert.Equal(par.UsedCellSize, ser.UsedCellSize);
                Assert.Equal(par.SparseStoredNodes, ser.SparseStoredNodes);
                if (sim.IsExact) {
                    Assert.Equal(r0.RetriedAtSuggestedCell, par.RetriedAtSuggestedCell);
                    Assert.Equal(r0.UsedCellSize, par.UsedCellSize / sim.Scale);
                    Assert.Equal(r0.SparseStoredNodes, par.SparseStoredNodes);
                }
            }
        }

        // insets just inside the largest inscribed radius: a part is left, so the proof grid must not call them Empty (the margin of
        // the proof, and the recentred frame of an input far from the origin)
        [Fact]
        public void EmptyProof_JustInsideTheRadius_IsNotEmpty()
        {
            var o = new MeshOffset(CurvedSolids.Sphere(0.5, Vector3d.Zero, 7), -0.4879010187764191) { RelativeCellSize = 0.387, MaxRefinementNodes = 7841 };
            o.Compute();
            Assert.NotEqual(MeshOffset.Status.Empty, o.ResultStatus);
        }

        [Fact]
        public void EmptyProof_FarFromTheOrigin_KeepsAPartThatIsLeft()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(500000.25, 5700000.5, 100), new Vector3d(500001.25, 5700001.2, 100.5));
            var o = new MeshOffset(m, -0.235) { RelativeCellSize = 0.25, MaxRefinementNodes = 20000 };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.True(o.Result.IsClosed() && o.Result.TriangleCount > 0);
        }
    }
}
