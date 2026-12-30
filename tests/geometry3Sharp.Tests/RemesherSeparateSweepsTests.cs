using System;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.SeparateSweeps (#2229): all splits, then all collapses, then all flips; no collapse to an overlong edge </summary>
    public class RemesherSeparateSweepsTests
    {
        static Remesher Make(DMesh3 m, DMesh3 input, double edge, bool sweeps, bool parallel = false)
        {
            var r = new Remesher(m) { MinTriangleQuality = 0.2, SeparateSweeps = sweeps, KeepNarrowGaps = false };
            RemesherSafePresetTests.Setup(r, input, edge, false, parallel);
            return r;
        }

        static DMesh3 Run(DMesh3 input, double edge, bool sweeps, int passes = 10, bool parallel = false)
        {
            var m = new DMesh3(input);
            Remesher r = Make(m, input, edge, sweeps, parallel);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return m;
        }

        // split once, so that its valences leave flips to do
        static DMesh3 SplitTube()
        {
            DMesh3 m = Tube();
            var r = new Remesher(m) { EnableCollapses = false, EnableFlips = false, EnableSmoothing = false };
            r.SetTargetEdgeLength(0.12);
            r.BasicRemeshPass();
            return m;
        }

        static DMesh3 Tube() => RemesherSafePresetTests.Tube(48, 12, 1, 0.12, 3);

        static double LongestEdge(DMesh3 m) => m.EdgeIndices().Max(e => { Index2i v = m.GetEdgeV(e); return m.GetVertex(v.a).Distance(m.GetVertex(v.b)); });

        // a box of size 6 x 6 x 40 whose long walls are triangles of 0.25 x 40
        static DMesh3 LongWalls()
        {
            const int N = 24;
            var m = new DMesh3();
            int bottom = m.AppendVertex(new Vector3d(3, 3, 0)), top = m.AppendVertex(new Vector3d(3, 3, 40));
            Vector3d corner(int k) => k < N ? new Vector3d(6.0 * k / N, 0, 0) : k < 2 * N ? new Vector3d(6, 6.0 * (k - N) / N, 0)
                : k < 3 * N ? new Vector3d(6 - 6.0 * (k - 2 * N) / N, 6, 0) : new Vector3d(0, 6 - 6.0 * (k - 3 * N) / N, 0);
            int[] lo = Enumerable.Range(0, 4 * N).Select(k => m.AppendVertex(corner(k))).ToArray();
            int[] hi = Enumerable.Range(0, 4 * N).Select(k => m.AppendVertex(corner(k) + new Vector3d(0, 0, 40))).ToArray();
            for (int k = 0; k < 4 * N; ++k) {
                int l = (k + 1) % (4 * N);
                m.AppendTriangle(lo[k], lo[l], hi[l]); m.AppendTriangle(lo[k], hi[l], hi[k]);
                m.AppendTriangle(bottom, lo[l], lo[k]); m.AppendTriangle(top, hi[k], hi[l]);
            }
            return m;
        }

        [Fact]
        public void DefaultIsOn_ExceptInTheEdgeLoopRemesher()
        {
            Assert.True(new Remesher(new DMesh3()).SeparateSweeps && new Remesher(new DMesh3()).KeepNarrowGaps);
            DMesh3 tube = Tube();
            int[] region = tube.TriangleIndices().Take(20).ToArray();
            foreach (Remesher r in new Remesher[] { new RemesherPro(tube), new RegionRemesher(tube, region), new RegionRemesher(tube, (System.Collections.Generic.IEnumerable<int>)region) })
                Assert.True(r.SeparateSweeps && r.KeepNarrowGaps);
            tube.RemoveTriangle(0);
            AssertBothOff(new EdgeLoopRemesher(tube, new MeshBoundaryLoops(tube).Loops[0]));
        }

        static void AssertBothOff(Remesher r) => Assert.True(!r.SeparateSweeps && !r.KeepNarrowGaps);

        // the quad mesher's own copy and the terrain band were not measured with the new order either
        [Fact]
        public void QuadCopyAndTerrainBand_KeepTheOldOrder()
        {
            AssertBothOff(TerrainSafetyLines.BandRemesher(Tube()));
            DMesh3 input = Tube(), old = QuadStyleCopy(input, false);
            Assert.True(old.IsSameMesh(QuadRemesher.RemeshedCopy(input, 0.2), true, false, false, false, false, false, 0));
            Assert.False(old.IsSameMesh(QuadStyleCopy(input, true), true, false, false, false, false, false, 0));
        }

        // QuadRemesher.RemeshedCopy at an edge length of 0.2, with the order given
        static DMesh3 QuadStyleCopy(DMesh3 input, bool sweeps)
        {
            var work = new DMesh3(input);
            var r = new Remesher(work) { SeparateSweeps = sweeps, KeepNarrowGaps = false, SmoothSpeedT = 0.5, PreventNormalFlips = true, MinTriangleQuality = 0, EnableParallelSmooth = false, EnableParallelProjection = false };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(0.2);
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            return new DMesh3(work, true);
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(0.05, 0.3)]
        [InlineData(0.08, 0.4)]
        public void ThinCurvedWall_HasNoCrossings_WhereTheSingleWalkHas(double wall, double edge)
        {
            // (at larger edges the flat triangles alone leave a wall this thin, and both cross)
            DMesh3 input = RemesherSafePresetTests.Tube(48, 12, 1, wall, 3);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(Run(input, edge, false)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Run(input, edge, true), true));
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void LongThinTriangles_AreSettledAfterTenPasses()
        {
            DMesh3 input = LongWalls();
            DMesh3 ten = Run(input, 0.6, true), thirty = Run(input, 0.6, true, 30);
            Assert.True(ten.TriangleCount < 1.15 * thirty.TriangleCount, $"{ten.TriangleCount} at pass 10, {thirty.TriangleCount} at pass 30");
            DMesh3 walk = Run(input, 0.6, false);
            Assert.True(walk.TriangleCount > 1.5 * ten.TriangleCount, $"the known gain: {walk.TriangleCount} against {ten.TriangleCount}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ten, true));
        }

        [Fact]
        public void Collapses_LeaveNoEdgeLongerThanTheSplitLength()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 };
            gen.Generate();
            foreach (bool sweeps in new[] { true, false }) {
                DMesh3 m = gen.MakeDMesh();
                var r = new Remesher(m) { SeparateSweeps = sweeps, KeepNarrowGaps = false, EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
                r.SetTargetEdgeLength(0.3);
                for (int k = 0; k < 6; ++k) r.BasicRemeshPass();
                Assert.True(m.TriangleCount < gen.MakeDMesh().TriangleCount / 2);
                Assert.Equal(sweeps, LongestEdge(m) <= r.MaxEdgeLength);       // (the single walk is the known gain)
            }
        }

        // the local maximum counts where TargetEdgeLengthF asks for shorter edges than MaxEdgeLength
        [Fact]
        public void Collapses_LeaveNoEdgeLongerThanTheLocalSplitLength()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 };
            DMesh3 m = gen.Generate().MakeDMesh();
            var r = new Remesher(m) { EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
            r.SetTargetEdgeLength(0.6);
            r.TargetEdgeLengthF = v => v.z > 0 ? 0.15 : 0.6;
            double ratio = r.MaxEdgeLength / 0.6;
            for (int k = 0; k < 6; ++k) r.BasicRemeshPass();
            double fine = 0, coarse = 0;
            foreach (int e in m.EdgeIndices()) {
                Index2i v = m.GetEdgeV(e); Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b);
                if (Math.Min(a.z, b.z) > 0.2) fine = Math.Max(fine, a.Distance(b));
                if (Math.Max(a.z, b.z) < -0.2) coarse = Math.Max(coarse, a.Distance(b));
            }
            Assert.True(fine <= 0.15 * ratio * (1 + 1e-9), $"{fine}");
            Assert.True(coarse > 0.4, $"{coarse}");
        }

        // a flat unit square: a fan from its middle to a border of 2 uneven edges per side
        static DMesh3 CoarseSquare(int seed)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            foreach (var (x, y, dx, dy) in new[] { (0, 0, 1, 0), (1, 0, 0, 1), (1, 1, -1, 0), (0, 1, 0, -1) }) {
                double t = 0.5 + 0.25 * (rnd.NextDouble() - 0.5);
                m.AppendVertex(new Vector3d(x, y, 0)); m.AppendVertex(new Vector3d(x + t * dx, y + t * dy, 0));
            }
            int c = m.AppendVertex(new Vector3d(0.5, 0.5, 0));
            for (int k = 0; k < 8; ++k) m.AppendTriangle(c, k, (k + 1) % 8);
            return m;
        }

        static DMesh3 RemeshFixedBorder(DMesh3 input, double edge, bool sweeps, int passes, bool parallel = false)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m) { SeparateSweeps = sweeps, KeepNarrowGaps = false, SmoothSpeedT = 0.5, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            MeshConstraintUtil.FixAllBoundaryEdges(r);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(edge);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return m;
        }

        static double Quality(DMesh3 m, int t)
        {
            Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
            return MeshRefinerBase.TriangleQuality(ref a, ref b, ref c);
        }

        static int TurnedDown(DMesh3 m) => m.TriangleIndices().Count(t => !((m.GetTriVertex(t, 1) - m.GetTriVertex(t, 0)).Cross(m.GetTriVertex(t, 2) - m.GetTriVertex(t, 0)).z > 0));

        // Guide claim: remeshing-and-deformation#remesher
        // Edges beside a long fixed border edge were split again and again, each time at half the distance to it, down to flat triangles that turned over
        [Fact]
        public void CoarseFixedBorder_LeavesNoFlatTriangles()
        {
            int flatBefore = 0;
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 input = CoarseSquare(seed), m = RemeshFixedBorder(input, 0.05, true, 14);
                double q = m.TriangleIndices().Min(t => Quality(m, t));
                Assert.True(q > 1e-6 && TurnedDown(m) == 0, $"seed {seed}: quality {q:E1}, {TurnedDown(m)} turned over");
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                Assert.Equal(1, MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y, 9);
                Assert.True(m.TriangleCount > 500);
                if (seed >= 6) continue;
                DMesh3 old = RemeshFixedBorder(input, 0.035, false, 20);
                if (old.TriangleIndices().Min(t => Quality(old, t)) < 1e-6) flatBefore++;
            }
            Assert.True(flatBefore >= 4, $"{flatBefore}");       // (the known gain)
        }

        // Guide claim: remeshing-and-deformation#remesher
        // an input that has such flat triangles: they stay flat, but do not turn over
        [Fact]
        public void FlatTrianglesAtAFixedBorder_DoNotTurnOver()
        {
            int flat = 0, crossedBefore = 0;
            for (int seed = 76; seed < 100; ++seed) {       // (93 crosses with the old order)
                DMesh3 input = new DMesh3(RemeshFixedBorder(CoarseSquare(seed), 0.035, false, 20), true);
                if (TurnedDown(input) > 0) continue;
                if (input.TriangleIndices().Min(t => Quality(input, t)) < 1e-6) flat++;
                DMesh3 m = RemeshFixedBorder(input, 0.05, true, 7);
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m), $"seed {seed}");
                if (MeshRepairMetrics.HasSelfIntersections(RemeshFixedBorder(input, 0.05, false, 10))) crossedBefore++;
            }
            Assert.True(flat > 5 && crossedBefore > 0, $"{flat} flat, {crossedBefore} crossed with the old order");
        }

        [Fact]
        public void CoarseFixedBorder_ParallelEqualsSerial_RepeatedRuns_AndSimilarities()
        {
            DMesh3 input = CoarseSquare(3), a = RemeshFixedBorder(input, 0.05, true, 7);
            Assert.Equal("", Invariance.Difference(a, RemeshFixedBorder(input, 0.05, true, 7)));
            Assert.Equal("", Invariance.Difference(a, RemeshFixedBorder(input, 0.05, true, 7, parallel: true)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 b = Invariance.MappedBack(RemeshFixedBorder(Invariance.Transformed(input, s), s.ApplyLength(0.05), true, 7), s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a, b));
                else
                    Assert.True(b.TriangleIndices().Min(t => Quality(b, t)) > 1e-6 && !MeshRepairMetrics.HasSelfIntersections(b), s.Name);
            }
        }

        // triangle P Q V over the edge PQ of length 8, with V above its middle, and a second triangle on the edge PV
        static DMesh3 TwoTriangles(double height, bool secondFirst = false)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(8, 0, 0)); m.AppendVertex(new Vector3d(4, height, 0)); m.AppendVertex(new Vector3d(0, height + 3, 0));
            if (secondFirst) { m.AppendTriangle(0, 2, 3); m.AppendTriangle(0, 1, 2); } else { m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3); }
            return m;
        }

        [Theory]
        [InlineData(0.6, true, true)]           // PV is 4.0 long, its middle 0.3 above PQ
        [InlineData(0.6, false, false)]         // PQ may be split: its own split mends the triangle
        [InlineData(5, true, false)]            // PV is 6.4 long, the triangle over PQ stays good
        [InlineData(100, true, false)]          // PQ is the shorter edge: the triangle is poor because of the edge that is split
        public void SplitBesideALongFixedEdge_OnlyWhereItDoesNotFlatten(double height, bool isFixed, bool refused)
        {
            foreach (bool secondFirst in new[] { false, true }) {
                DMesh3 m = TwoTriangles(height, secondFirst);
                var r = new Remesher(m) { EnableCollapses = false, EnableFlips = false, EnableSmoothing = false };
                r.SetExternalConstraints(new MeshConstraints());
                if (isFixed) r.Constraints.SetOrUpdateEdgeConstraint(m.FindEdge(0, 1), EdgeConstraint.FullyConstrained);
                int over = secondFirst ? 1 : 0;
                Assert.Equal(refused, r.split_flattens_at_fixed_edge(0, 2, over));
                Assert.False(r.split_flattens_at_fixed_edge(0, 2, 1 - over));
                Assert.False(r.split_flattens_at_fixed_edge(1, 2, DMesh3.InvalidID));
                Assert.False(new Remesher(m).split_flattens_at_fixed_edge(0, 2, over));         // no constraints
                // the split sweep asks for both triangles of the edge
                if (!isFixed) continue;
                r.Constraints.SetOrUpdateEdgeConstraint(m.FindEdge(1, 2), EdgeConstraint.FullyConstrained);
                r.MinEdgeLength = 0.1; r.MaxEdgeLength = 0.9 * m.GetVertex(0).Distance(m.GetVertex(2));
                r.BasicRemeshPass();
                Assert.Equal(refused, m.FindEdge(0, 2) != DMesh3.InvalidID);
            }
        }

        // a narrow fan of n + 1 edges around P, the first one fixed, each one shorter than the one before by the factor
        static Remesher Fan(int n, double factor, bool grade)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            for (int k = 0; k <= n; ++k) m.AppendVertex(8 * Math.Pow(factor, k) * new Vector3d(Math.Cos(0.02 * k), Math.Sin(0.02 * k), 0));
            for (int k = 0; k < n; ++k) m.AppendTriangle(0, k + 1, k + 2);
            var r = new Remesher(m) { GradeFromFixedEdges = grade };
            r.SetExternalConstraints(new MeshConstraints());
            r.Constraints.SetOrUpdateEdgeConstraint(m.FindEdge(0, 1), EdgeConstraint.FullyConstrained);
            return r;
        }

        // the first edge beside the fixed one is not split; with GradeFromFixedEdges it counts as fixed for the next one, and so on (#4081)
        [Theory]
        [InlineData(0.98, false, 1)] [InlineData(0.98, true, 33)]       // (the number of steps is bounded)
        [InlineData(1, true, 0)] [InlineData(1.02, true, 0)]            // only towards longer edges
        public void AnEdgeThatStaysLong_CountsAsFixed(double factor, bool grade, int refused)
        {
            const int n = 45;
            Remesher r = Fan(n, factor, grade);
            for (int k = 1; k <= n; ++k)
                Assert.True((k <= refused) == r.split_flattens_at_fixed_edge(0, k + 1, k - 1), $"edge {k}");
            Assert.False(r.split_flattens_at_fixed_edge(0, 2, 1));      // away from the fixed edge
            r.Constraints.SetOrUpdateEdgeConstraint(r.Mesh.FindEdge(0, 1), EdgeConstraint.Unconstrained);
            for (int k = 1; k <= n; ++k) Assert.False(r.split_flattens_at_fixed_edge(0, k + 1, k - 1));
        }

        [Fact]
        public void GradingFromFixedEdges_IsOffByDefault()
        {
            Assert.False(new Remesher(TwoTriangles(1)).GradeFromFixedEdges);
            Assert.False(new RegionRemesher(TwoTriangles(1), new[] { 0, 1 }).GradeFromFixedEdges);
        }

        // V is 1e-8 above (side 1) or below (side -1) the edge PQ, a flat triangle; three good triangles around it face up
        class Mover : Remesher
        {
            public Mover(DMesh3 m) : base(m) { }
            public bool Refused(int v, Vector3d p) => move_degrades(v, p, true);
            public bool MovesTogether(params (int v, Vector3d p)[] moves)
            {
                InitializeVertexBufferForPass();
                foreach (var (v, p) in moves) { vBufferV[v] = p; vModifiedV[v] = true; }
                revert_flipping_moves();
                bool all = moves.All(q => vModifiedV[q.v]);
                foreach (var (v, _) in moves) vModifiedV[v] = false;
                return all;
            }
        }

        [Theory]
        [InlineData(1, true)]
        [InlineData(1, false)]
        [InlineData(-1, true)]
        public void FlatTriangle_MayNotTurnOver(int side, bool sweeps)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-1, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, side * 1e-8, 0));
            m.AppendVertex(new Vector3d(1, 1, 0)); m.AppendVertex(new Vector3d(-1, 1, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 3, 2); m.AppendTriangle(3, 4, 2); m.AppendTriangle(4, 0, 2);
            var r = new Mover(m) { SeparateSweeps = sweeps, KeepNarrowGaps = false, MinTriangleQuality = 0, PreventNormalFlips = true };
            Vector3d at(double y) => new Vector3d(0.01, y, 0);
            bool turnIsRefused = side > 0 && sweeps;           // (a triangle that faces the wrong way already may move on)
            Assert.Equal(turnIsRefused, r.Refused(2, at(-3e-8)));
            Assert.False(r.Refused(2, at(3e-8)));
            Assert.Equal(!turnIsRefused, r.MovesTogether((2, at(-3e-8))));
            Assert.True(r.MovesTogether((2, at(3e-8))));
        }

        // with one kind of operation there is one sweep that does something: the single walk, bit for bit
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void OneKindOfOperation_IsTheSingleWalk(bool splits)
        {
            DMesh3 input = splits ? Tube() : SplitTube();
            DMesh3 run(bool sweeps) {
                var m = new DMesh3(input);
                Remesher r = Make(m, input, 0.15, sweeps);
                r.EnableCollapses = false; r.EnableSplits = splits; r.EnableFlips = !splits;
                int modified = 0;
                for (int k = 0; k < 4; ++k) { r.BasicRemeshPass(); modified += r.ModifiedEdgesLastPass; }
                Assert.True(modified > 0);
                return m;
            }
            Assert.Equal("", Invariance.Difference(run(false), run(true)));
        }

        // the order: one pass equals three passes with one kind of operation each, in the order split, collapse, flip, smoothed at the end
        [Fact]
        public void OnePass_IsSplitThenCollapseThenFlip()
        {
            DMesh3 input = Tube();
            var a = new DMesh3(input);
            Remesher one = Make(a, input, 0.15, true);
            one.RejectInvertingPasses = false;
            one.BasicRemeshPass();
            var b = new DMesh3(input);
            Remesher three = Make(b, input, 0.15, true);
            three.RejectInvertingPasses = false;
            three.EnableSmoothing = false;
            three.ProjectionMode = Remesher.TargetProjectionMode.NoProjection;
            int modified = 0;
            for (int k = 0; k < 3; ++k) {
                three.EnableSplits = k == 0; three.EnableCollapses = k == 1; three.EnableFlips = k == 2;
                if (k == 2) { three.EnableSmoothing = true; three.ProjectionMode = one.ProjectionMode; }
                three.BasicRemeshPass();
                Assert.True(three.ModifiedEdgesLastPass > 0);
                modified += three.ModifiedEdgesLastPass;
            }
            Assert.Equal(modified, one.ModifiedEdgesLastPass);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Fact]
        public void SerialParallelReuseAndSimilarities()
        {
            DMesh3 input = Tube();
            DMesh3 m0 = Run(input, 0.3, true);
            Assert.Equal("", Invariance.Difference(m0, Run(input, 0.3, true)));
            Assert.Equal("", Invariance.Difference(m0, Run(input, 0.3, true, 10, true)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Run(Invariance.Transformed(input, s), s.ApplyLength(0.3), true);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                Assert.True(m.IsClosed() && Invariance.AllFinite(m), s.Name);
            }
        }

        // a pass cancelled within a sweep leaves the remesher able to do every operation again
        [Fact]
        public void CancelledSweep_ThenAPass_IsComplete()
        {
            DMesh3 input = SplitTube();
            var m = new DMesh3(input);
            Remesher r = Make(m, input, 0.15, true);
            int calls = 0;
            r.Progress = new ProgressCancel(() => ++calls > 50);
            r.BasicRemeshPass();
            Assert.Equal(51, calls);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            r.Progress = null;
            r.SeparateSweeps = r.KeepNarrowGaps = false;
            r.EnableCollapses = false;
            foreach (bool splits in new[] { true, false }) {
                r.EnableSplits = splits; r.EnableFlips = !splits;
                r.SetTargetEdgeLength(0.05);
                r.BasicRemeshPass();
                Assert.True(r.ModifiedEdgesLastPass > 0);
            }
        }

        class CountingRemesher : Remesher
        {
            public int Edges;
            public CountingRemesher(DMesh3 m) : base(m) { }
            protected override ProcessResult ProcessEdge(int edgeID) { Edges++; return base.ProcessEdge(edgeID); }
        }

        [Fact]
        public void CancelledSweep_IsTheLastOfItsPass()
        {
            DMesh3 m = SplitTube();
            var r = new CountingRemesher(m) { SeparateSweeps = true };
            r.SetTargetEdgeLength(0.15);
            r.Progress = new ProgressCancel(() => r.Edges >= 50);
            r.BasicRemeshPass();
            Assert.Equal(50, r.Edges);
        }

        [Fact]
        public void Guarded_IsClean()
        {
            DMesh3 input = Tube();
            var m = new DMesh3(input);
            GuardedRemesh.Run(m, x => Make(x, input, 0.3, true), r => { for (int k = 0; k < 10; ++k) r.BasicRemeshPass(); });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }
    }
}
