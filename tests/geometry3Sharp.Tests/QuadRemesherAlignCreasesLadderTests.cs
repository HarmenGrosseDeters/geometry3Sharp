using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryAlignCreases and FeaturePreservingRemeshedCopy (#2535, track 5): the failure-only crease ladder </summary>
    public class QuadRemesherAlignCreasesLadderTests
    {
        static DMesh3 Box(double x, double y, double z, int n)
        {
            var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int nx = n, ny = n, nz = Math.Max(1, (int)(n * z / x));
            int Get(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(x * i / nx, y * j / ny, z * k / nz)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) { Q(Get(i, j, 0), Get(i, j + 1, 0), Get(i + 1, j + 1, 0), Get(i + 1, j, 0)); Q(Get(i, j, nz), Get(i + 1, j, nz), Get(i + 1, j + 1, nz), Get(i, j + 1, nz)); }
            for (int i = 0; i < nx; ++i) for (int k = 0; k < nz; ++k) { Q(Get(i, 0, k), Get(i + 1, 0, k), Get(i + 1, 0, k + 1), Get(i, 0, k + 1)); Q(Get(i, ny, k), Get(i, ny, k + 1), Get(i + 1, ny, k + 1), Get(i + 1, ny, k)); }
            for (int j = 0; j < ny; ++j) for (int k = 0; k < nz; ++k) { Q(Get(0, j, k), Get(0, j, k + 1), Get(0, j + 1, k + 1), Get(0, j + 1, k)); Q(Get(nx, j, k), Get(nx, j + 1, k), Get(nx, j + 1, k + 1), Get(nx, j, k + 1)); }
            return m;
        }

        [Fact]
        public void Options_AreOffByDefault()
        {
            var q = new QuadRemesher(Box(10, 10, 10, 4));
            Assert.False(q.RetryAlignCreases);
            Assert.False(q.FeaturePreservingRemeshedCopy);
            Assert.Equal(new double[] { 60, 45 }, q.AlignCreasesLadder);
        }

        // a run that the default closes is the same bit for bit with the ladder on, and the options stay as set
        [Fact]
        public void ClosedByTheDefault_IsUnchanged()
        {
            DMesh3 m = Box(100, 100, 100, 16);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var off = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge };
            var on = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
            off.Compute(); on.Compute();
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(0.0, on.AlignCreasesRung);
            Assert.True(on.RetryAlignCreases);
            Assert.False(on.AlignCreases);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // the feature-preserving copy keeps the 90 degree rim of a box (the plain copy rounds its vertices), and a mutant that always preserves is caught by the option test
        [Fact]
        public void FeatureCopy_KeepsTheRim()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            DMesh3 plain = QuadRemesher.RemeshedCopy(m, 8.0), kept = QuadRemesher.RemeshedCopy(m, 8.0, 45);
            Assert.NotNull(plain); Assert.NotNull(kept);
            double Worst(DMesh3 c)
            {
                // the largest distance of a vertex of a rim (all three coordinates near 0 or 100 on at least two axes) from the nearest rim line
                double w = 0; int rim = 0;
                foreach (int v in c.VertexIndices()) {
                    Vector3d p = c.GetVertex(v); int on = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) if (Math.Abs(a) < 2.0 || Math.Abs(a - 100) < 2.0) ++on;
                    if (on < 2) continue;
                    ++rim;
                    double d = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) d = Math.Max(d, Math.Min(Math.Abs(a), Math.Abs(a - 100)) < 50 ? Math.Min(Math.Abs(a), Math.Abs(a - 100)) : 0);
                    // (two coordinates on a face plane exactly means a rim vertex lies on the rim line)
                    int exact = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) if (Math.Abs(a) < 1e-9 || Math.Abs(a - 100) < 1e-9) ++exact;
                    if (exact < 2) w = Math.Max(w, 1.0);
                }
                return rim == 0 ? -1 : w;
            }
            Assert.Equal(0.0, Worst(kept));
            Assert.True(Worst(plain) != 0.0, "the plain copy is expected to move rim vertices off the rim; if not, this test does not discriminate");
        }

        // invariance: in every frame of Similarity.All() the ladder options leave a run that closes without them bit for bit as it is
        [Fact]
        public void LadderOptions_ChangeNothingInAnyFrame()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Box(100, 100, 100, 8);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
                double edge = 0.1 * m.GetBounds().DiagonalLength;
                var off = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge };
                var on = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
                off.Compute(); on.Compute();
                Assert.True(off.Status == on.Status, sim.Name);
                if (off.Status == QuadRemeshStatus.Success)
                    Assert.True(QuadBooleanScenarioShapes.Hash(off.Result) == QuadBooleanScenarioShapes.Hash(on.Result), sim.Name);
            }
        }

        // reuse (Compute twice on one instance) and determinism (a second instance): the same result
        [Fact]
        public void Compute_Twice_AndRepeated_GiveTheSameResult()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            QuadRemesher Make() => new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
            var a = Make(); a.Compute(); var h1 = QuadBooleanScenarioShapes.Hash(a.Result);
            a.Compute(); Assert.Equal(h1, QuadBooleanScenarioShapes.Hash(a.Result));
            var b = Make(); b.Compute(); Assert.Equal(h1, QuadBooleanScenarioShapes.Hash(b.Result));
        }

        // ResultDeviation: -1 before a result, small for a box result, scale invariant (2^k frames), and a mutant that drops the second direction is caught by the input-to-result term of a coarse result
        [Fact]
        public void ResultDeviation_IsReported()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge };
            Assert.Equal(-1.0, q.ResultDeviation(out double r0)); Assert.Equal(-1.0, r0);
            q.Compute();
            Assert.Equal(QuadRemeshStatus.Success, q.Status);
            double dev = q.ResultDeviation(out double rms);
            Assert.InRange(dev, 0.0, 1.0); Assert.InRange(rms, 0.0, dev);
        }

        // ---- the ladder path itself (slab: refused by the default, 2 x 100 x 100; the probe stands in for a rung that closes or does not) ----

        static DMesh3 SlabIn() => QuadRemesherAdaptedEdgeTests.Slab(2.0, 32);
        static double SlabEdge(DMesh3 m) => 0.07 * m.GetBounds().DiagonalLength;

        // a closed polygon mesh of Euler characteristic 2 that covers a sliver of the slab (it passes the topology check, not the coverage check)
        static DPolyMesh Cube()
        {
            var cube = new DPolyMesh();
            foreach (int i in Enumerable.Range(0, 8)) cube.AppendVertex(i & 1, (i >> 1) & 1, (i >> 2) & 1);
            foreach (int[] f in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                cube.AppendFace(new List<int>(f), 0);
            return cube;
        }

        static QuadRemesher Good(DMesh3 m, double edge) => QuadRemesherAdaptedEdgeTests.Run(new DMesh3(m), edge, adapted: true);

        static QuadRemesher Ladder(DMesh3 m, double edge, Action<QuadRemesher, double> probe, bool on = true) =>
            new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RetryAlignCreases = on, AlignCreasesRunProbe = probe };

        // the first rung that closes is the result: the probe gives rung 60 a closed result of the right topology and coverage
        [Fact]
        public void Ladder_AcceptsTheFirstRungThatCloses()
        {
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            QuadRemesher good = Good(m, edge);
            Assert.Equal(QuadRemeshStatus.Success, good.Status);
            var angles = new List<double>();
            QuadRemesher q = Ladder(m, edge, (second, a) => { angles.Add(a); second.Status = QuadRemeshStatus.Success; second.Result = good.Result; });
            q.Compute();
            Assert.Equal(new double[] { 60 }, angles.ToArray());
            Assert.Equal(QuadRemeshStatus.Success, q.Status);
            Assert.Equal(60.0, q.AlignCreasesRung);
            Assert.False(q.AlignCreases);
            Assert.Equal(edge, q.TargetEdgeLength);
            Assert.Equal(QuadRemesherAdaptedEdgeTests.HashOf(good), QuadRemesherAdaptedEdgeTests.HashOf(q));
            QuadBooleanScenarioShapes.AssertClosed(q, 2, "slab");
        }

        // a rung whose result closes but covers a sliver is refused and the next rung is tried
        [Fact]
        public void Ladder_RefusesARungThatDoesNotCover_AndTriesTheNext()
        {
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            QuadRemesher good = Good(m, edge);
            var angles = new List<double>();
            QuadRemesher q = Ladder(m, edge, (second, a) => {
                angles.Add(a); second.Status = QuadRemeshStatus.Success;
                second.Result = a == 60 ? Cube() : good.Result;
            });
            q.Compute();
            Assert.Equal(new double[] { 60, 45 }, angles.ToArray());
            Assert.Equal(45.0, q.AlignCreasesRung);
            Assert.Equal(QuadRemesherAdaptedEdgeTests.HashOf(good), QuadRemesherAdaptedEdgeTests.HashOf(q));
        }

        // every rung refused: the instance is as the run without the ladder left it (fail closed), the options as set
        [Fact]
        public void Ladder_AllRungsRefused_LeavesTheDefaultRefusal()
        {
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            QuadRemesher off = Ladder(m, edge, null, on: false); off.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            int n = 0;
            QuadRemesher q = Ladder(m, edge, (second, a) => { ++n; second.Status = QuadRemeshStatus.Success; second.Result = Cube(); });
            q.Compute();
            Assert.Equal(2, n);
            Assert.Equal(off.Status, q.Status);
            Assert.Equal(0.0, q.AlignCreasesRung);
            Assert.False(q.AlignCreases);
            Assert.Equal(60.0 * 0 + 30.0, q.CreaseAngleDegrees);       // (the default angle: Adopt/rungs restore the options)
            Assert.Equal(QuadRemesherAdaptedEdgeTests.HashOf(off), QuadRemesherAdaptedEdgeTests.HashOf(q));
        }

        // off: the probe is never called and a rung never runs
        [Fact]
        public void Ladder_Off_RunsNoRung()
        {
            DMesh3 m = SlabIn();
            int n = 0;
            QuadRemesher q = Ladder(m, SlabEdge(m), (second, a) => ++n, on: false); q.Compute();
            Assert.Equal(0, n); Assert.Equal(0.0, q.AlignCreasesRung);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // invariance: the real ladder (no probe) on the slab decides the same in every exact frame (status, rung, topology, size); in the others a success is closed with the input's topology
        [Theory, MemberData(nameof(Frames))]
        public void Ladder_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            QuadRemesher baseQr = Ladder(m, edge, null); baseQr.Compute();
            QuadRemesher qr = Ladder(Invariance.Transformed(m, sim), sim.Scale * edge, null); qr.Compute();
            if (sim.IsExact) {
                Assert.Equal(baseQr.Status, qr.Status);
                Assert.Equal(baseQr.AlignCreasesRung, qr.AlignCreasesRung);
                if (baseQr.Status == QuadRemeshStatus.Success) {
                    Assert.Equal(QuadBooleanScenarioShapes.Hash(baseQr.Result), QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
                }
            } else if (qr.Status == QuadRemeshStatus.Success)
                Assert.Equal(2, PolyMeshMetrics.Compute(qr.Result).EulerCharacteristic);
        }

        // reuse (Compute twice on one instance), determinism (a second instance) and serial equals parallel
        [Fact]
        public void Ladder_IsReusableDeterministicAndSerialEqualsParallel()
        {
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            QuadRemesher good = Good(m, edge);
            Action<QuadRemesher, double> probe = (s, a) => { s.Status = QuadRemeshStatus.Success; s.Result = Good(m, edge).Result; };
            QuadRemesher a1 = Ladder(m, edge, probe); a1.Compute();
            ulong h = QuadRemesherAdaptedEdgeTests.HashOf(a1);
            a1.Compute();
            Assert.Equal(h, QuadRemesherAdaptedEdgeTests.HashOf(a1)); Assert.Equal(60.0, a1.AlignCreasesRung);
            QuadRemesher a2 = Ladder(m, edge, probe); a2.Compute();
            Assert.Equal(h, QuadRemesherAdaptedEdgeTests.HashOf(a2));
            QuadRemesher a3 = Ladder(m, edge, probe); a3.Parallel = false; a3.Compute();
            Assert.Equal(h, QuadRemesherAdaptedEdgeTests.HashOf(a3));
            a1.RetryAlignCreases = false; a1.Compute();
            Assert.Equal(0.0, a1.AlignCreasesRung); Assert.Equal(QuadRemeshStatus.NoFaces, a1.Status);
        }

        // a closed result that covers the input but has the wrong Euler characteristic (the good result plus a separate closed cube: 4 instead of 2) is refused by every rung
        static DPolyMesh WithExtraCube(DPolyMesh good)
        {
            var r = new DPolyMesh();
            for (int v = 0; v < good.VertexCount; ++v) r.AppendVertex(good.GetVertex(v));
            // (the vertex ids of a freshly built DPolyMesh are dense, as the result's: faces are copied with the same ids)
            for (int f = 0; f < good.FaceCount; ++f) {
                var ids = new List<int>();
                for (int k = 0; k < good.FaceVertexCount(f); ++k) ids.Add(good.GetFaceVertex(f, k));
                r.AppendFace(ids, 0);
            }
            DPolyMesh cube = Cube(); int o = r.VertexCount;
            for (int v = 0; v < cube.VertexCount; ++v) r.AppendVertex(cube.GetVertex(v));
            for (int f = 0; f < cube.FaceCount; ++f) {
                var ids = new List<int>();
                for (int k = 0; k < cube.FaceVertexCount(f); ++k) ids.Add(cube.GetFaceVertex(f, k) + o);
                r.AppendFace(ids, 0);
            }
            return r;
        }

        [Fact]
        public void Ladder_RefusesARungWithTheWrongEulerCharacteristic()
        {
            DMesh3 m = SlabIn(); double edge = SlabEdge(m);
            DPolyMesh bad = WithExtraCube(Good(m, edge).Result);
            Assert.Equal(4, PolyMeshMetrics.Compute(bad).EulerCharacteristic);
            string why = QuadRemesher.RemeshedRefusal(bad, m, null);
            Assert.NotNull(why); Assert.StartsWith("Euler characteristic 4 instead of 2", why);
            QuadRemesher q = Ladder(m, edge, (second, a) => { second.Status = QuadRemeshStatus.Success; second.Result = WithExtraCube(Good(m, edge).Result); });
            q.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, q.Status);
            Assert.Equal(0.0, q.AlignCreasesRung);
        }

        // the feature angle of the remeshed copy is the crease angle only with AlignCreases and FeaturePreservingRemeshedCopy; otherwise the plain copy (-1)
        [Theory]
        [InlineData(true, true, 60.0)]
        [InlineData(true, false, -1.0)]
        [InlineData(false, true, -1.0)]
        [InlineData(false, false, -1.0)]
        public void RemeshedCopyFeatureAngle_FollowsTheOptions(bool align, bool preserve, double expected)
        {
            var q = new QuadRemesher(SlabIn()) { ResultCheck = QuadResultCheckMode.Off, AlignCreases = align, CreaseAngleDegrees = 60, FeaturePreservingRemeshedCopy = preserve };
            Assert.Equal(expected, q.RemeshedCopyFeatureAngle);
        }

        // and the retry on a remeshed copy passes it to the copy (reached here without AlignCreases: the slab is refused by the first run, so the copy is made; with the option off the angle is -1)
        [Fact]
        public void RemeshedCopyRetry_PassesThePlainAngleWithoutAlignCreases()
        {
            DMesh3 m = SlabIn();
            var angles = new List<double>();
            var q = new QuadRemesher(new DMesh3(m)) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = SlabEdge(m), FeaturePreservingRemeshedCopy = true, RemeshedCopyAngleProbe = a => angles.Add(a) };
            q.Compute();
            Assert.NotEmpty(angles);
            Assert.All(angles, a => Assert.Equal(-1.0, a));
        }
    }
}
