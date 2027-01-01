using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> QuadRemesher.RemeshedCopyKeepsWalls (#2229): the retry on a remeshed copy does not start from a copy whose thin walls are eaten </summary>
    public class QuadRemesherKeepWallsCopyTests
    {
        // an L or U of walls of thickness w, extruded by h: 20 or 28 long thin triangles, closed
        static DMesh3 Walls(char shape, double w, double h)
        {
            Vector2d[] p = shape == 'L'
                ? new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, w), new Vector2d(w, w), new Vector2d(w, 0.6), new Vector2d(0, 0.6) }
                : new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0.5), new Vector2d(1 - w, 0.5), new Vector2d(1 - w, w), new Vector2d(w, w), new Vector2d(w, 0.5), new Vector2d(0, 0.5) };
            int[] caps = shape == 'L' ? new[] { 0, 1, 2, 0, 2, 3, 0, 3, 5, 3, 4, 5 } : new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 5, 0, 5, 7, 5, 6, 7 };
            var m = new DMesh3();
            int n = p.Length;
            foreach (double z in new[] { 0, h })
                foreach (Vector2d v in p) m.AppendVertex(new Vector3d(v.x, v.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i);
            }
            for (int k = 0; k < caps.Length; k += 3) {
                m.AppendTriangle(caps[k + 2], caps[k + 1], caps[k]);
                m.AppendTriangle(n + caps[k], n + caps[k + 1], n + caps[k + 2]);
            }
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            return m;
        }

        static QuadRemesher Run(DMesh3 m, double edge, bool keepWalls, Action<QuadRemesher, bool> probe = null, bool parallel = true)
        {
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RemeshedCopyKeepsWalls = keepWalls, RemeshedRunProbe = probe, Parallel = parallel };
            q.Compute();
            return q;
        }

        public static IEnumerable<object[]> Shapes() => new[] {
            new object[] { 'L', 0.065, 0.3, 0.12 }, new object[] { 'L', 0.06, 0.2, 0.12 }, new object[] { 'L', 0.07, 0.2, 0.14 }, new object[] { 'U', 0.065, 0.4, 0.12 }
        };

        /// <summary> refused without the option, because the plain copy has walls eaten; with it closed, without a fold and within one edge of the input </summary>
        [Theory, MemberData(nameof(Shapes))]
        public void ThinWalls_GetAResult(char shape, double w, double h, double edge)
        {
            DMesh3 m = Walls(shape, w, h);
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(new DMesh3(m), edge, false).Status);
            QuadRemesher q = Run(new DMesh3(m), edge, true);
            QuadBooleanScenarioShapes.AssertClosed(q, 2, $"{shape} {w} {h}");
            Assert.True(q.RemeshedRun);
            var check = new PolyRemeshCheck(m, q.Result, edge);
            Assert.True(check.Compute());
            Assert.True(check.FoldedFaces == 0 && !check.InsideOut && check.Hausdorff <= 1, $"{check.FoldedFaces} {check.Hausdorff}");
        }

        /// <summary> the default is on; false means one run on the plain copy </summary>
        [Fact]
        public void On_ByDefault_FalseRunsThePlainCopyOnly()
        {
            Assert.True(new QuadRemesher(Walls('L', 0.065, 0.3)).RemeshedCopyKeepsWalls);
            var runs = new List<bool>();
            Run(Walls('L', 0.065, 0.3), 0.12, false, (q, walls) => runs.Add(walls));
            Assert.Equal(new[] { false }, runs);
        }

        // a decimated tee, whose run on the plain copy closes
        static DMesh3 Tee()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("tee");
            new Reducer(m).ReduceToTriangleCount(420);
            return m;
        }

        static DPolyMesh WithoutFirstFace(DPolyMesh m)
        {
            var r = new DPolyMesh();
            for (int v = 0; v < m.VertexCount; ++v) r.AppendVertex(m.GetVertex(v));
            for (int f = 1; f < m.FaceCount; ++f) r.AppendFace(Enumerable.Range(m.FaceOffsets[f], m.FaceOffsets[f + 1] - m.FaceOffsets[f]).Select(i => m.FaceIndices[i]).ToArray());
            return r;
        }

        /// <summary> if the run on the new copy is not taken, for whatever reason, the result is the one without the option, bit for bit </summary>
        [Theory]
        [InlineData("no success")]
        [InlineData("no result")]
        [InlineData("open")]
        public void NewCopyFails_ThePlainOneFollows(string failure)
        {
            DMesh3 m = Tee();
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, false);
            Assert.True(off.Status == QuadRemeshStatus.Success && off.RemeshedRun);
            var runs = new List<bool>();
            QuadRemesher on = Run(new DMesh3(m), edge, true, (q, walls) => {
                runs.Add(walls);
                if (!walls) return;
                Assert.Equal(QuadRemeshStatus.Success, q.Status);
                if (failure == "no success") q.Status = QuadRemeshStatus.NoFaces;
                else if (failure == "no result") q.Result = null;
                else q.Result = WithoutFirstFace(q.Result);
            });
            Assert.Equal(new[] { true, false }, runs);
            Assert.True(on.Status == QuadRemeshStatus.Success && on.RemeshedRun && on.RemeshedCopyKeepsWalls);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));

            // and a run that is taken is the only one
            runs.Clear();
            Run(new DMesh3(m), edge, true, (q, walls) => runs.Add(walls));
            Assert.Equal(new[] { true }, runs);
        }

        /// <summary> an input that both copies fail keeps its refusal; one that needs no copy keeps its result </summary>
        [Fact]
        public void OtherInputs_AreUnchanged()
        {
            DMesh3 thin = Walls('L', 0.02, 0.4);
            var runs = new List<bool>();
            QuadRemesher off = Run(new DMesh3(thin), 0.08, false), on = Run(new DMesh3(thin), 0.08, true, (q, walls) => runs.Add(walls));
            Assert.Equal(new[] { true, false }, runs);
            Assert.True(off.Status == QuadRemeshStatus.NoFaces && on.Status == off.Status && on.Error == off.Error && !on.RemeshedRun);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));

            DMesh3 tee = QuadBooleanScenarioShapes.Shape("tee");
            double edge = QuadBooleanScenarioShapes.TargetOf("tee");
            on = Run(new DMesh3(tee), edge, true, (q, walls) => Assert.Fail("no copy is needed"));
            Assert.Equal(QuadBooleanScenarioShapes.Hash(Run(new DMesh3(tee), edge, false).Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // the polygon extruded by h; ears holds its triangles
        static DMesh3 Extruded(double h, int[] ears, params double[] xy)
        {
            int n = xy.Length / 2;
            var m = new DMesh3();
            foreach (double z in new[] { 0, h })
                for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(xy[2 * i], xy[2 * i + 1], z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i);
            }
            for (int k = 0; k < ears.Length; k += 3) {
                m.AppendTriangle(ears[k + 2], ears[k + 1], ears[k]);
                m.AppendTriangle(n + ears[k], n + ears[k + 1], n + ears[k + 2]);
            }
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            return m;
        }

        static QuadRemesher RunChecked(DMesh3 m, double edge, bool keepWalls)
        {
            var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RemeshedCopyKeepsWalls = keepWalls };
            q.Compute();
            return q;
        }

        /// <summary> with the default check: a result that succeeds without the option is not refused with it (the run on the new copy closes, but has a folded face) </summary>
        [Fact]
        public void ASuccessWithoutTheOption_IsNotRefusedWithIt()
        {
            DMesh3 m = Extruded(0.6787982516357668, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, 0.4088013908401138, 0.23436789123079177, 0.036241981469207436);
            QuadRemesher off = RunChecked(m, 0.09158511896936225, false), on = RunChecked(m, 0.09158511896936225, true);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.True(on.Status == QuadRemeshStatus.Success, on.Status + " " + on.Error);
            Assert.True(on.FoldedFaces == 0 && on.ResultDistance <= off.ResultDistance);
        }

        /// <summary> an input that is refused without the option does not become a success that is too far from it </summary>
        [Fact]
        public void ARefusalWithoutTheOption_DoesNotBecomeAFarResult()
        {
            DMesh3 m = Extruded(0.27797563196065633, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, 0.49635993582027027, 0.6836416677029997, 0.0514312393737171);
            QuadRemesher off = RunChecked(m, 0.08077570064248997, false), on = RunChecked(m, 0.08077570064248997, true);
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            if (on.Status == QuadRemeshStatus.Success)
                AssertCleanNoCrossings(on);
            else
                AssertSameRun(off, on);
            Assert.False(on.Status == QuadRemeshStatus.Success && !(on.ResultDistance <= 1), "distance " + on.ResultDistance);
        }

        /// <summary> refused for a fold without the option: a far result of the run on the new copy does not replace the refusal, although it is nearer and has no fold </summary>
        [Fact]
        public void AFoldedRefusalWithoutTheOption_DoesNotBecomeAFarResult()
        {
            DMesh3 m = Extruded(0.4798050608391897, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, 0.26606781779139665, 0.22957572500667336, 0.050468762726741265);
            QuadRemesher off = RunChecked(m, 0.054008713436364514, false), on = RunChecked(m, 0.054008713436364514, true);
            Assert.Equal(QuadRemeshStatus.NotClean, off.Status);
            if (on.Status == QuadRemeshStatus.Success)
                AssertCleanNoCrossings(on);
            else
                AssertSameRun(off, on);
        }

        static void AssertCleanNoCrossings(QuadRemesher q)
        {
            Assert.Equal(QuadRemeshStatus.Success, q.Status);
            Assert.Null(q.NotCleanReason);
            Assert.Equal(0, q.FoldedFaces);
            Assert.True(q.ResultDistance <= 1, "distance " + q.ResultDistance);
            Assert.Equal(0, q.SelfIntersections);
        }

        /// <summary> both runs succeed and lie too far away: the nearer one is the result </summary>
        [Fact]
        public void OfTwoFarResults_TheNearerOneIsTaken()
        {
            DMesh3 m = Extruded(0.6764442593680902, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, 0.46895609897047097, 0.21151460903301586, 0.06578483346187734);
            QuadRemesher off = RunChecked(m, 0.08415437062966989, false), on = RunChecked(m, 0.08415437062966989, true);
            Assert.True(off.Status == QuadRemeshStatus.Success && on.Status == QuadRemeshStatus.Success && off.ResultDistance > 1);
            Assert.True(on.ResultDistance < off.ResultDistance - 0.5, on.ResultDistance + " and " + off.ResultDistance);
        }

        /// <summary> with PureQuads: a mesh of quads only is not given up for one that is not, even if that one is clean </summary>
        [Theory]
        [InlineData(0.7012077498720994, 0.10885111570088828, 0.27073702128638377, 0.11741536185956344, 0.05268312580542785)]
        [InlineData(0.5180264787366737, 0.10127911488785636, 0.3626409451070432, 0.4494848733532638, 0.07506030943014674)]
        public void AMeshOfQuadsOnly_IsNotGivenUp(double h, double edge, double y2, double x3, double y3)
        {
            DMesh3 m = Extruded(h, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, y2, x3, y3);
            var runs = new List<bool>();
            QuadRemesher run(bool keepWalls) {
                var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, PureQuads = true, RemeshedCopyKeepsWalls = keepWalls, RemeshedRunProbe = (r, walls) => runs.Add(walls) };
                q.Compute();
                return q;
            }
            QuadRemesher off = run(false), on = run(true);
            Assert.True(runs.Contains(true));
            Assert.True(off.Status == QuadRemeshStatus.Success && off.PureQuadStatus == PureQuadStatus.Success);
            AssertSameRun(off, on);
        }

        static void AssertSameRun(QuadRemesher off, QuadRemesher on)
        {
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
            Assert.True(on.RemeshedCopyKeepsWalls && !off.RemeshedCopyKeepsWalls);
            Assert.Equal((off.Status, off.Error, off.PureQuadStatus, off.FoldedFaces, off.ResultDistance, off.NotCleanReason), (on.Status, on.Error, on.PureQuadStatus, on.FoldedFaces, on.ResultDistance, on.NotCleanReason));
            Assert.Equal((off.RemeshedRun, off.RefinementSplits, off.FinerScale, off.TargetEdgeLength), (on.RemeshedRun, on.RefinementSplits, on.FinerScale, on.TargetEdgeLength));
        }

        /// <summary> the copy that keeps walls cannot be made (null): the plain one follows </summary>
        [Fact]
        public void NoCopyThatKeepsWalls_ThePlainOneFollows()
        {
            DMesh3 m = Tee();
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RemeshedCopyKeepsWalls = true, RemeshedCopyProbe = (copy, walls) => walls ? null : copy };
            Assert.Equal(QuadRemeshStatus.Success, q.Compute());
            AssertSameRun(RunChecked(m, edge, false), q);
        }

        /// <summary> the run without the option decides also in every similarity frame, bit for bit in the 2^k ones, and on a repeated run </summary>
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheRunWithoutTheOption_DecidesUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Extruded(0.27797563196065633, new[] { 3, 0, 1, 3, 1, 2 }, 0, 0, 1, 0, 1, 0.49635993582027027, 0.6836416677029997, 0.0514312393737171), t = Invariance.Transformed(m, s);
            double edge = s.ApplyLength(0.08077570064248997);
            QuadRemesher off = RunChecked(t, edge, false), on = RunChecked(t, edge, true);
            Assert.True(on.Status != QuadRemeshStatus.Success || on.NotCleanReason == null || on.ResultDistance <= off.ResultDistance, on.Status + " " + on.ResultDistance);
            if (s != Similarity.Pow2Small && s != Similarity.Pow2Large) return;
            QuadRemesher one = RunChecked(m, 0.08077570064248997, true);
            if (on.Status == QuadRemeshStatus.Success) {
                AssertCleanNoCrossings(on);
                AssertCleanNoCrossings(one);
            } else {
                AssertSameRun(off, on);
            }
            Assert.Equal((one.Status, one.Result == null ? 0 : QuadBooleanScenarioShapes.Hash(one.Result)), (on.Status, on.Result == null ? 0 : QuadBooleanScenarioShapes.Hash(on.Result, s.Scale)));
            on.Compute();
            if (on.Status == QuadRemeshStatus.Success)
                AssertCleanNoCrossings(on);
            else
                AssertSameRun(off, on);
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Walls('L', 0.065, 0.3);
            QuadRemesher q = Run(Invariance.Transformed(m, s), s.ApplyLength(0.12), true);
            QuadBooleanScenarioShapes.AssertClosed(q, 2, name);
            Assert.True(q.RemeshedRun);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal(QuadBooleanScenarioShapes.Hash(Run(m, 0.12, true).Result), QuadBooleanScenarioShapes.Hash(q.Result, s.Scale));
        }

        [Fact]
        public void RepeatedAndSerialRuns_AreTheSame()
        {
            QuadRemesher q = Run(Walls('L', 0.065, 0.3), 0.12, true);
            ulong first = QuadBooleanScenarioShapes.Hash(q.Result);
            q.Compute();
            Assert.Equal(first, QuadBooleanScenarioShapes.Hash(q.Result));
            Assert.Equal(first, QuadBooleanScenarioShapes.Hash(Run(Walls('L', 0.065, 0.3), 0.12, true, null, false).Result));
        }
    }
}
