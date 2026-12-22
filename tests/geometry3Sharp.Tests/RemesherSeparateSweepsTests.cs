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
            var r = new Remesher(m) { MinTriangleQuality = 0.2, SeparateSweeps = sweeps };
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
        public void DefaultIsOn_ExceptInTheUnmeasuredSubclasses()
        {
            Assert.True(new Remesher(new DMesh3()).SeparateSweeps);
            DMesh3 tube = Tube();
            int[] region = tube.TriangleIndices().Take(20).ToArray();
            Assert.False(new RemesherPro(tube).SeparateSweeps);
            Assert.False(new RegionRemesher(tube, region).SeparateSweeps);
            Assert.False(new RegionRemesher(tube, (System.Collections.Generic.IEnumerable<int>)region).SeparateSweeps);
            tube.RemoveTriangle(0);
            Assert.False(new EdgeLoopRemesher(tube, new MeshBoundaryLoops(tube).Loops[0]).SeparateSweeps);
        }

        // the quad mesher's own copy and the terrain band were not measured with the new order either
        [Fact]
        public void QuadCopyAndTerrainBand_KeepTheOldOrder()
        {
            Assert.False(TerrainSafetyLines.BandRemesher(Tube()).SeparateSweeps);
            DMesh3 input = Tube(), old = QuadStyleCopy(input, false);
            Assert.True(old.IsSameMesh(QuadRemesher.RemeshedCopy(input, 0.2), true, false, false, false, false, false, 0));
            Assert.False(old.IsSameMesh(QuadStyleCopy(input, true), true, false, false, false, false, false, 0));
        }

        // QuadRemesher.RemeshedCopy at an edge length of 0.2, with the order given
        static DMesh3 QuadStyleCopy(DMesh3 input, bool sweeps)
        {
            var work = new DMesh3(input);
            var r = new Remesher(work) { SeparateSweeps = sweeps, SmoothSpeedT = 0.5, PreventNormalFlips = true, MinTriangleQuality = 0, EnableParallelSmooth = false, EnableParallelProjection = false };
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
                var r = new Remesher(m) { SeparateSweeps = sweeps, EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
                r.SetTargetEdgeLength(0.3);
                for (int k = 0; k < 6; ++k) r.BasicRemeshPass();
                Assert.True(m.TriangleCount < gen.MakeDMesh().TriangleCount / 2);
                Assert.Equal(sweeps, LongestEdge(m) <= r.MaxEdgeLength);       // (the single walk is the known gain)
            }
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
            r.SeparateSweeps = false;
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
