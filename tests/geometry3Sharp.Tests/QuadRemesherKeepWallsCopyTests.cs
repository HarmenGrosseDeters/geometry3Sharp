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

        /// <summary> the default is off, and off means one run on the plain copy </summary>
        [Fact]
        public void Off_ByDefault()
        {
            Assert.False(new QuadRemesher(Walls('L', 0.065, 0.3)).RemeshedCopyKeepsWalls);
            var runs = new List<bool>();
            Run(Walls('L', 0.065, 0.3), 0.12, false, (q, walls) => runs.Add(walls));
            Assert.Equal(new[] { false }, runs);
        }

        // a decimated tee, whose run on the plain copy closes
        static DMesh3 Tee()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("tee");
            new Reducer(m).ReduceToTriangleCount(500);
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
