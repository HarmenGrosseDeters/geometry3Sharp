using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4171: a collapse that the mesh would refuse is dropped before the distance checks and the check for self-intersections.
    /// The reference is the same reduction with the checks first (MeshRefusalFirst = false): the same bits, whatever the input.
    /// </summary>
    public class ReducerRefusalFirstTests
    {
        // a torus with a thin tube, the vertices moved by a fixed pseudo-random amount: many collapses that would pinch the tube
        static DMesh3 Torus(int seed, double tube, double noise, int around = 40, int across = 8)
        {
            var random = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i < around; ++i) {
                double u = 2 * Math.PI * i / around;
                for (int j = 0; j < across; ++j) {
                    double v = 2 * Math.PI * j / across;
                    double r = 1 + tube * Math.Cos(v);
                    var p = new Vector3d(r * Math.Cos(u), tube * Math.Sin(v), r * Math.Sin(u));
                    m.AppendVertex(p + noise * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));
                }
            }
            for (int i = 0; i < around; ++i) {
                for (int j = 0; j < across; ++j) {
                    int a = i * across + j, b = (i + 1) % around * across + j;
                    int c = (i + 1) % around * across + (j + 1) % across, d = i * across + (j + 1) % across;
                    m.AppendTriangle(a, c, b);
                    m.AppendTriangle(a, d, c);
                }
            }
            return m;
        }

        // the torus with every seventh triangle removed: open borders
        static DMesh3 Holes(int seed)
        {
            DMesh3 m = Torus(seed, 0.2, 0.05);
            for (int t = 0; t < m.MaxTriangleID; t += 7)
                if (m.IsTriangle(t))
                    m.RemoveTriangle(t, true, false);
            return m;
        }

        static IEnumerable<DMesh3> Inputs()
        {
            for (int seed = 0; seed < 4; ++seed) {
                yield return Torus(seed, 0.04, 0.03);
                yield return Torus(seed, 0.25, 0.3, 24, 10);
                yield return Holes(seed);
            }
        }

        static string Bits(DMesh3 m, Reducer r)
        {
            var s = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                s.Append(v).Append(' ').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(' ').Append(BitConverter.DoubleToInt64Bits(p.y))
                    .Append(' ').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i x = m.GetTriangle(t);
                s.Append(t).Append(' ').Append(x.a).Append(' ').Append(x.b).Append(' ').Append(x.c).Append(';');
            }
            return s.Append(r.ShapeStatus).Append(r.CheckStatus).Append(r.TargetReached).Append(r.CrossingPairsLeft).ToString();
        }

        // the number of collapses dropped early, over all inputs
        static long SameAsReference(Action<Reducer, double> configure, double fraction, IEnumerable<DMesh3> inputs)
        {
            long early = 0;
            int number = 0;
            foreach (DMesh3 input in inputs) {
                double diagonal = input.CachedBounds.DiagonalLength;
                var results = new string[2];
                for (int k = 0; k < 2; ++k) {
                    var m = new DMesh3(input);
                    var r = new Reducer(m) { MeshRefusalFirst = k == 0 };
                    configure(r, diagonal);
                    r.ReduceToTriangleCount(Math.Max(4, (int)(input.TriangleCount * fraction)));
                    results[k] = Bits(m, r);
                    if (k == 0)
                        early += r.RefusedByMeshFirst;
                    else
                        Assert.Equal(0, r.RefusedByMeshFirst);
                }
                Assert.True(results[0] == results[1], "input " + number + " differs from the reference");
                ++number;
            }
            return early;
        }

        [Theory]
        [InlineData(0.02, false)]
        [InlineData(0.002, false)]
        [InlineData(0.0, true)]
        [InlineData(0.02, true)]
        public void DistanceAndCrossingChecks_SameBitsAsTheChecksFirst(double deviation, bool guard)
        {
            long early = SameAsReference((r, diagonal) => {
                r.KeepShape = false;
                r.MaxDeviation = deviation * diagonal;
                r.PreventSelfIntersections = guard;
            }, 0.05, Inputs());
            Assert.True(early > 0, "no collapse was dropped early: the case tests nothing");
        }

        // plain defaults: the repeat that keeps the shape runs under a distance limit of its own
        [Fact]
        public void PlainDefaults_RepeatForTheShape_SameBitsAsTheChecksFirst()
        {
            long early = SameAsReference((r, diagonal) => { }, 0.03, Inputs());
            Assert.True(early > 0);
        }

        // nothing dear to skip (no limit, and no repeat with the guard against crossings): nothing is dropped early
        [Fact]
        public void PlainReduction_DropsNothingEarly()
        {
            Assert.Equal(0, SameAsReference((r, diagonal) => { r.KeepShape = false; r.CheckSelfIntersections = false; }, 0.05, Inputs()));
        }

        // a subclass sees why each collapse was refused: its answers are those of the checks
        sealed class Recording : Reducer
        {
            public readonly List<int> Results = new List<int>();
            public Recording(DMesh3 m) : base(m) { }
            protected override ProcessResult CollapseEdge(int edgeID, Vector3d vNewPos, out int collapseToV)
            {
                ProcessResult result = base.CollapseEdge(edgeID, vNewPos, out collapseToV);
                Results.Add((int)result);
                return result;
            }
        }

        [Fact]
        public void Subclass_SeesTheSameRefusals()
        {
            foreach (DMesh3 input in Inputs()) {
                var runs = new Recording[2];
                for (int k = 0; k < 2; ++k) {
                    runs[k] = new Recording(new DMesh3(input)) { MeshRefusalFirst = k == 0, MaxDeviation = 0.02 * input.CachedBounds.DiagonalLength };
                    runs[k].ReduceToTriangleCount(input.TriangleCount / 20);
                }
                Assert.Equal(runs[1].Results, runs[0].Results);
                Assert.Equal(0, runs[0].RefusedByMeshFirst);
            }
        }

        static DMesh3 Spiky(int seed)
        {
            var random = new Random(seed);
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 + seed % 9 }.Generate().MakeDMesh();
            double noise = 0.05 + (seed % 7) * 0.12;
            double flat = seed % 3 == 0 ? 0.03 : seed % 3 == 1 ? 1 : 0.3;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                p *= 1 + noise * (random.NextDouble() - 0.5) * 2 + (random.Next(20) == 0 ? random.NextDouble() * 3 : 0);
                p.z *= flat;
                m.SetVertex(v, p);
            }
            if (seed % 4 == 1)
                for (int t = seed % 5; t < m.MaxTriangleID; t += 5 + seed % 4)
                    if (m.IsTriangle(t))
                        m.RemoveTriangle(t, true, false);
            return m;
        }

        // an edge whose point is too far outside is queued again with another point: it must not be dropped instead
        [Fact]
        public void TooFarOutside_IsStillQueuedAgain()
        {
            foreach (int seed in new[] { 7, 35, 52, 98 }) {
                long early = SameAsReference((r, diagonal) => {
                    r.KeepShape = false;
                    r.CheckSelfIntersections = false;
                    r.MaxDeviation = 0.5 * diagonal;
                    r.ReachNothing = true;
                }, 0.0, new[] { Spiky(seed) });
                Assert.True(early > 0, "seed " + seed);
            }
        }

        // moves every point it is asked for far above the mesh, too far outside
        sealed class Lift : IProjectionTarget
        {
            public Vector3d Project(Vector3d p, int identifier = -1) { return p + 100 * Vector3d.AxisY; }
        }

        // the question "too far outside" is about the point that the queue asked for, not the one that a constraint's target moves it
        // to. Lone triangles: the mesh refuses every collapse, and nothing else does
        [Fact]
        public void TooFarOutside_AsksAboutThePointOfTheQueue()
        {
            var input = new DMesh3();
            for (int i = 0; i < 8; ++i) {
                var at = new Vector3d(3 * i, 0, 0);
                input.AppendTriangle(input.AppendVertex(at), input.AppendVertex(at + Vector3d.AxisX), input.AppendVertex(at + Vector3d.AxisZ));
            }
            long early = SameAsReference((r, diagonal) => {
                var constraints = new MeshConstraints();
                var target = new Lift();
                for (int v = 0; v < input.MaxVertexID; ++v)
                    constraints.SetOrUpdateVertexConstraint(v, new VertexConstraint(true, 1) { Target = target });
                r.SetExternalConstraints(constraints);
                r.AllowCollapseFixedVertsWithSameSetID = true;     // (both ends held alike: neither is chosen)
                r.CostConstrainedPoint = false;       // (the queue's point is the free optimum, at the edge)
                r.PreserveBoundaryShape = false;
                r.PreventSelfIntersections = true;
            }, 0.0, new[] { input });
            Assert.True(early > 0);
        }

        // the copy to step back to can be taken just before a collapse that the mesh then refuses: nothing is dropped early while it
        // can still be taken (here no error is ever large enough to take it)
        [Fact]
        public void StepBackCopyStillOpen_DropsNothingEarly()
        {
            foreach (DMesh3 input in Inputs()) {
                var r = new Reducer(new DMesh3(input)) { PreventSelfIntersections = true, StepBackError = 1e6, KeepShape = false };
                r.ReduceToTriangleCount(input.TriangleCount / 20);
                Assert.Equal(0, r.RefusedByMeshFirst);
            }
        }

        [Fact]
        public void SimilarityInvariance_AllFrames()
        {
            DMesh3 input = Torus(1, 0.06, 0.03);
            DMesh3 reference = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, s);
                var r = new Reducer(m) { MaxDeviation = s.ApplyLength(0.05), PreventSelfIntersections = true };
                r.ReduceToTriangleCount(input.TriangleCount / 10);
                Assert.True(r.RefusedByMeshFirst > 0, s.Name);
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(m, s);
                    if (reference == null)
                        reference = back;
                    else
                        Assert.Equal("", Invariance.Difference(reference, back));
                }
            }
        }
    }
}
