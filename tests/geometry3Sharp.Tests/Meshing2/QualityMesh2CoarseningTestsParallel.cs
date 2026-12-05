// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The speculative parallel passes of <see cref="QualityMesh2.CoarseningRounds"/> (the vertex removal, the (2,1) move and the
    /// smoothing): blocks of vertices are evaluated at once on an unchanged mesh and committed serially in the serial order, so the
    /// mesh must equal the serial pass bit for bit, for every team size and every subset of the passes, with the vertex threshold
    /// lowered for the tests. (The class name matches the mutation shard of the coarsening tests.)
    /// </summary>
    public class QualityMesh2CoarseningTestsParallel
    {
        /// <summary> the threshold of the parallel pass for the tests: every mesh here is "large" </summary>
        const int LowThreshold = 8;

        sealed class Case
        {
            public string Name;
            public Mesh2Input Input;
            public double MinAngle, MaxAngle;
            public double? MaxArea;
            public bool Constrained;

            public QualityMesh2 Mesher(int threads, bool local = false, int rounds = 100) => new QualityMesh2 {
                MinAngle = MinAngle, MaxAngle = MaxAngle > 0 ? MaxAngle : (double?)null, MaxArea = MaxArea, Conforming = !Constrained,
                CoarseningRounds = rounds, CoarseningLocalSmoothing = local, CoarseningMaxThreads = threads, SteinerLimit = 200000
            };
            public override string ToString() => Name;
        }

        static Case Make(string name, B b, double minAngle, bool constrained, double? area = null, double maxAngle = 0)
        {
            var input = b.Build();
            if (constrained) input.ConstrainedQuality = true; else input.Conforming = true;
            return new Case { Name = name, Input = input, MinAngle = minAngle, Constrained = constrained, MaxArea = area, MaxAngle = maxAngle };
        }

        static IEnumerable<Case> Cases()
        {
            foreach (bool constrained in new[] { false, true }) {
                string m = constrained ? "constrained" : "conforming";
                yield return Make("points " + m, new B().Square(32).RandomPoints(32, 40, 7).Min(25), 25, constrained, area: 2);
                yield return Make("segments+holes " + m, new B().Square(32).Hole(12, 12, 18, 12, 18, 15, 12, 15).RandomSegments(32, 4, 3).RandomPoints(32, 12, 103).Min(25), 25, constrained, area: 3);
                yield return Make("locked segments " + m, new B().Square(32).RandomSegments(32, 6, 5, locked: true).RandomSegments(32, 3, 6).RandomPoints(32, 10, 55).Min(30), 30, constrained, area: 4);
                yield return Make("regions+area " + m, new B().Square(10).Hole(3, 3, 5, 3, 5, 5, 3, 5).Seg(0, 6, 10, 6, marker: 2).RegionSeed(1, 1, 1, 0.1).RegionSeed(5, 8, 2, 0.3).Min(20), 20, constrained, area: 0.2);
                yield return Make("max angle " + m, new B().Square(16).RandomPoints(16, 20, 9).Min(20).Max(120), 20, constrained, area: 0.5, maxAngle: 120);
            }
            // the f-11 cluster: three points 2^-20 apart (grades over 20 octaves)
            double e = Math.Pow(2, -20);
            yield return Make("cluster conforming", new B().Square(1).Point(0.5, 0.5).Point(0.5 + e, 0.5).Point(0.5, 0.5 + e).Min(20), 20, false);
            yield return Make("cluster constrained", new B().Square(1).Point(0.5, 0.5).Point(0.5 + e, 0.5).Point(0.5, 0.5 + e).Min(30), 30, true);
        }

        public static IEnumerable<object[]> CaseNames() => Cases().Select(c => new object[] { c.Name });

        static Case Find(string name) => Cases().First(c => c.Name == name);

        static ConstrainedTriangulation2Result Run(Case c, QualityMesher mesher) => Run(c.Input, mesher);

        delegate ConstrainedTriangulation2Result QualityMesher(ConstrainedMesh2Input input);

        static ConstrainedTriangulation2Result Run(Mesh2Input input, QualityMesher mesher)
        {
            var res = mesher(ConstrainedDelaunayMesh2Candidate.Convert(input));
            Assert.True(res.Status == Triangulation2Status.Success, string.Join("; ", res.Diagnostics));
            return res;
        }

        const int Reduce = 1, Sift = 2, Odt = 4, AllPasses = 7;

        /// <summary> one run: the thread count, the threshold and the passes that may be speculative; the speculation counters of this run (used, invalidated, moves per pass) in <paramref name="counts"/> </summary>
        static ConstrainedMesh2 Mesh(Case c, int threads, bool local, out long[] counts, int passes = AllPasses, int threshold = LowThreshold, int rounds = 100)
        {
            QualityMesh2.Refiner.SpecMinVerticesForTests = threshold;
            QualityMesh2.Refiner.SpecPassesForTests = passes;
            Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            QualityMesh2.Refiner.SiftMismatchForTests = 0;
            try {
                var mesher = c.Mesher(threads, local, rounds);
                var res = Run(c, input => mesher.Compute(input));
                Assert.Equal(0, QualityMesh2.Refiner.SiftMismatchForTests);
                counts = (long[])QualityMesh2.Refiner.SpecCountsForTests.Clone();
                return res.Mesh;
            } finally { QualityMesh2.Refiner.SpecMinVerticesForTests = null; QualityMesh2.Refiner.SpecPassesForTests = null; }
        }

        static long Used(long[] counts, int pass) => counts[3 * pass];
        static long Invalidated(long[] counts, int pass) => counts[3 * pass + 1];
        static long Moves(long[] counts, int pass) => counts[3 * pass + 2];
        static int Index(int mask) => mask == Reduce ? 0 : mask == Sift ? 1 : 2;

        static ConstrainedMesh2 Mesh(Case c, int threads, bool local = false) => Mesh(c, threads, local, out _);

        static void AssertSame(ConstrainedMesh2 expected, ConstrainedMesh2 actual, string what)
        {
            Assert.True(expected.Vertices.Count == actual.Vertices.Count, what + ": vertices " + expected.Vertices.Count + " vs " + actual.Vertices.Count);
            Assert.True(expected.Triangles.Count == actual.Triangles.Count, what + ": triangles " + expected.Triangles.Count + " vs " + actual.Triangles.Count);
            for (int i = 0; i < expected.Vertices.Count; ++i)
                Assert.True(BitConverter.DoubleToInt64Bits(expected.Vertices[i].x) == BitConverter.DoubleToInt64Bits(actual.Vertices[i].x)
                    && BitConverter.DoubleToInt64Bits(expected.Vertices[i].y) == BitConverter.DoubleToInt64Bits(actual.Vertices[i].y), what + ": vertex " + i);
            for (int i = 0; i < expected.Triangles.Count; ++i) Assert.True(expected.Triangles[i] == actual.Triangles[i], what + ": triangle " + i);
        }

        /// <summary>
        /// Parallel = serial, bit for bit (vertices and triangles), with 2 and 8 workers, with each pass alone and all three, with the
        /// global and the local smoothing, on inputs with random points, free and locked segments, holes, regions with areas and a
        /// maximum angle, in both modes
        /// </summary>
        [Theory]
        [MemberData(nameof(CaseNames))]
        public void Parallel_EqualsSerial_BitForBit(string name)
        {
            var c = Find(name);
            foreach (bool local in new[] { false, true }) {
                var serial = Mesh(c, 1, local, out var counts1);
                Assert.Equal(0, counts1.Sum());
                foreach (int pass in new[] { Reduce, Sift, Odt, AllPasses }) {
                    foreach (int threads in pass == AllPasses ? new[] { 2, 8 } : new[] { 2 }) {
                        var par = Mesh(c, threads, local, out var counts, pass);
                        for (int p = 0; p < 3; ++p) {
                            if ((pass & (1 << p)) == 0) Assert.Equal(0, Used(counts, p) + Invalidated(counts, p));
                        }
                        Assert.True(counts.Sum() > 0, "no speculation used");
                        AssertSame(serial, par, name + " local=" + local + " passes=" + pass + " threads=" + threads);
                    }
                }
            }
        }

        /// <summary>
        /// The speculation is really used by each pass, and some results are invalidated by an earlier commit of the block and tried again
        /// (counted), on a dense input where many commits fall into each block; the mesh is still the serial one. A mesh below the
        /// threshold takes the serial path and counts nothing
        /// </summary>
        [Fact]
        public void Speculation_IsUsed_SomeInvalidated_AndTheMeshIsTheSerialOne()
        {
            var c = Find("cluster conforming");
            var serial = Mesh(c, 1);
            var par = Mesh(c, 2, false, out var counts);
            foreach (int pass in new[] { Reduce, Sift, Odt }) {
                int i = Index(pass);
                Assert.True(Used(counts, i) > 0, "pass " + pass + " used " + Used(counts, i));
                Assert.True(Moves(counts, i) > 0, "pass " + pass + " moves " + Moves(counts, i));
            }
            AssertSame(serial, par, "dense cluster");
            // (the same counts for every team size: the evaluations do not depend on who runs them)
            Mesh(c, 8, false, out var counts8);
            Assert.Equal(counts, counts8);

            Mesh(c, 8, false, out var below, threshold: 1000000);
            Assert.Equal(new long[9], below);
        }

        /// <summary>
        /// Invalidation is exercised in every pass: a dense mesh (global smoothing: every vertex is tried in the first rounds) where the
        /// commits of a block overlap the reads of the later tries; each pass alone invalidates some results and still gives the serial mesh
        /// </summary>
        [Theory]
        [InlineData(Reduce)]
        [InlineData(Sift)]
        [InlineData(Odt)]
        public void EachPass_InvalidatesSomeSpeculations_AndEqualsSerial(int pass)
        {
            var c = Make("conflicts", new B().Square(8).RandomPoints(8, 60, 21).Min(30), 30, false, area: 0.05);
            var serial = Mesh(c, 1);
            var par = Mesh(c, 2, false, out var counts, pass);
            Assert.True(Invalidated(counts, Index(pass)) > 0, "invalidated " + Invalidated(counts, Index(pass)));
            Assert.True(Used(counts, Index(pass)) > 0);
            AssertSame(serial, par, "conflicts pass " + pass);
        }

        /// <summary> a conflict-heavy input: a dense cluster whose commits touch each other's neighbourhoods; every team size equals serial </summary>
        [Theory]
        [InlineData(20.0, false)]
        [InlineData(33.0, false)]
        [InlineData(33.0, true)]
        public void DenseCluster_ManyInvalidations_StillEqualsSerial(double degrees, bool constrained)
        {
            double e = Math.Pow(2, -20);
            var c = Make("dense", new B().Square(1).Point(0.5, 0.5).Point(0.5 + e, 0.5).Point(0.5, 0.5 + e).Point(0.25, 0.75).Point(0.75, 0.25).Min(degrees), degrees, constrained);
            var serial = Mesh(c, 1);
            long inv = 0;
            foreach (int threads in new[] { 2, 8 }) {
                var par = Mesh(c, threads, false, out var counts);
                inv += counts[1] + counts[4] + counts[7];
                AssertSame(serial, par, "dense " + degrees + " threads=" + threads);
            }
            Assert.True(inv > 0);
        }

        /// <summary> the result does not depend on the team size, and not on the order the workers finish in: repeated runs identical </summary>
        [Fact]
        public void Determinism_RepeatedRuns_AndTeamSizes_Identical()
        {
            var c = Find("segments+holes conforming");
            var first = Mesh(c, 3);
            for (int i = 0; i < 4; ++i) AssertSame(first, Mesh(c, 2 + i), "run " + i + " with " + (2 + i) + " workers");
            AssertSame(first, Mesh(c, 1), "serial");
        }

        /// <summary> reuse: the same mesher computing twice gives the same mesh, parallel </summary>
        [Fact]
        public void Reuse_SameInstanceTwice_Identical()
        {
            var c = Find("points conforming");
            QualityMesh2.Refiner.SpecMinVerticesForTests = LowThreshold;
            try {
                var mesher = c.Mesher(4);
                var a = Run(c, i => mesher.Compute(i)).Mesh;
                var b = Run(c, i => mesher.Compute(i)).Mesh;
                AssertSame(a, b, "second Compute");
                AssertSame(Mesh(c, 1), a, "serial");
            } finally { QualityMesh2.Refiner.SpecMinVerticesForTests = null; }
        }

        /// <summary>
        /// Invariance: under every frame of Similarity.All2D() the parallel mesh equals the serial mesh of that frame bit for bit,
        /// and under the exact frames (2^k scales) it is the scaled baseline bit for bit
        /// </summary>
        [Fact]
        public void Invariance_AllSimilarities_ParallelEqualsSerial_ExactFramesScaled()
        {
            ConstrainedMesh2Input Unit(Similarity sim)
            {
                var input = new ConstrainedMesh2Input();
                foreach (var (x, y) in new[] { (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.3, 0.6) }) input.Points.Add(sim == null ? new Vector2d(x, y) : sim.Apply2d(new Vector2d(x, y)));
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false));
                return input;
            }
            ConstrainedMesh2 ComputeOk(QualityMesh2 m, ConstrainedMesh2Input input)
            {
                var res = m.Compute(input);
                Assert.True(res.Status == Triangulation2Status.Success, string.Join("; ", res.Diagnostics));
                return res.Mesh;
            }
            QualityMesh2 Mesher(double scale, int threads) => new QualityMesh2 { MinAngle = 20, MaxArea = scale * scale / 500, CoarseningRounds = 100, CoarseningMaxThreads = threads };
            QualityMesh2.Refiner.SpecMinVerticesForTests = LowThreshold;
            try {
                var baseline = ComputeOk(Mesher(1, 1), Unit(null));
                foreach (var sim in Similarity.All2D()) {
                    var serial = ComputeOk(Mesher(sim.Scale, 1), Unit(sim));
                    Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
                    var par = ComputeOk(Mesher(sim.Scale, 2), Unit(sim));
                    Assert.True(QualityMesh2.Refiner.SpecCountsForTests[0] > 0 && QualityMesh2.Refiner.SpecCountsForTests[3] > 0, sim.Name);
                    AssertSame(serial, par, sim.Name);
                    if (!sim.IsExact) continue;
                    Assert.Equal(baseline.Vertices.Count, par.Vertices.Count);
                    for (int i = 0; i < baseline.Vertices.Count; ++i) Assert.Equal(baseline.Vertices[i] * sim.Scale, par.Vertices[i]);
                    Assert.Equal(baseline.Triangles, par.Triangles);
                }
                foreach (int k in new[] { -500, -3, 7, 200 }) {
                    double s2 = Math.Pow(2, k);
                    var scaled = new ConstrainedMesh2Input();
                    foreach (var p in Unit(null).Points) scaled.Points.Add(p * s2);
                    scaled.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false));
                    var par = ComputeOk(Mesher(s2, 8), scaled);
                    Assert.Equal(baseline.Vertices.Count, par.Vertices.Count);
                    for (int i = 0; i < baseline.Vertices.Count; ++i) Assert.Equal(baseline.Vertices[i] * s2, par.Vertices[i]);
                    Assert.Equal(baseline.Triangles, par.Triangles);
                }
            } finally { QualityMesh2.Refiner.SpecMinVerticesForTests = null; }
        }

        /// <summary> default CoarseningMaxThreads (0) stays serial on thread-pool threads and under gParallel.SerialOnThisThread, and uses workers on a dedicated thread </summary>
        [Fact]
        public void DefaultMaxThreads_RespectsThreadPool_SerialGuard_AndDedicatedThread()
        {
            var c = Find("points conforming");
            var serial = Mesh(c, 1);

            // 1. Thread-pool thread: default stays serial (0 speculations)
            long poolSum = -1;
            ConstrainedMesh2 poolMesh = null;
            System.Threading.Tasks.Task.Run(() => {
                poolMesh = Mesh(c, 0, false, out var counts);
                poolSum = counts.Sum();
            }).GetAwaiter().GetResult();
            Assert.Equal(0, poolSum);
            AssertSame(serial, poolMesh, "thread-pool default");

            // 2. Dedicated thread under gParallel.SerialOnThisThread: stays serial
            long guardedSum = -1;
            ConstrainedMesh2 guardedMesh = null;
            Exception err = null;
            var t1 = new Thread(() => {
                bool prev = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    guardedMesh = Mesh(c, 0, false, out var counts);
                    guardedSum = counts.Sum();
                } catch (Exception ex) { err = ex; }
                finally { gParallel.SerialOnThisThread = prev; }
            });
            t1.Start(); t1.Join();
            Assert.Null(err);
            Assert.Equal(0, guardedSum);
            AssertSame(serial, guardedMesh, "SerialOnThisThread default");

            // 3. Dedicated thread without guard: uses min(8, ProcessorCount) workers and matches serial
            long dedSum = -1;
            ConstrainedMesh2 dedMesh = null;
            var t2 = new Thread(() => {
                try {
                    dedMesh = Mesh(c, 0, false, out var counts);
                    dedSum = counts.Sum();
                } catch (Exception ex) { err = ex; }
            });
            t2.Start(); t2.Join();
            Assert.Null(err);
            AssertSame(serial, dedMesh, "dedicated thread default");
            if (Environment.ProcessorCount > 1) Assert.True(dedSum > 0, "expected speculation on dedicated thread");
        }

        /// <summary> cancellation during the parallel pass reaches the caller (checked after the evaluation of every block) </summary>
        [Fact]
        public void Cancellation_DuringTheParallelPass_Throws()
        {
            var c = Find("points conforming");
            using (var cts = new CancellationTokenSource()) {
                int blocks = 0;
                QualityMesh2.Refiner.SpecMinVerticesForTests = LowThreshold;
                QualityMesh2.Refiner.SpecBlockForTests = () => { if (++blocks == 2) cts.Cancel(); };
                try {
                    var mesher = c.Mesher(2);
                    Assert.ThrowsAny<OperationCanceledException>(() => mesher.Compute(ConstrainedDelaunayMesh2Candidate.Convert(c.Input), cts.Token));
                    Assert.Equal(2, blocks);   // (checked after the evaluation of every block, before its commits)
                } finally { QualityMesh2.Refiner.SpecBlockForTests = null; QualityMesh2.Refiner.SpecMinVerticesForTests = null; }
            }
        }

        [Fact]
        public void NegativeMaxThreads_ThrowsArgumentOutOfRange()
            => Assert.Throws<ArgumentOutOfRangeException>(() => new QualityMesh2 { MinAngle = 20, CoarseningRounds = 1, CoarseningMaxThreads = -1 }.Compute(ConstrainedDelaunayMesh2Candidate.Convert(Find("points conforming").Input)));

        /// <summary> the snap grid stays serial: the parallel option changes nothing there (no speculation, same mesh) </summary>
        [Fact]
        public void SnapGrid_NoSpeculation()
        {
            var c = Find("cluster conforming");
            QualityMesh2.Refiner.SpecMinVerticesForTests = LowThreshold;
            Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            try {
                QualityMesh2 M(int t) => new QualityMesh2 { MinAngle = 20, Conforming = true, SnapTolerance = Math.Pow(2, -12), CoarseningRounds = 20, CoarseningMaxThreads = t };
                var input = c.Input; input.SnapTolerance = Math.Pow(2, -12);
                var a = Run(input, i => M(1).Compute(i)).Mesh; var b = Run(input, i => M(4).Compute(i)).Mesh;
                AssertSame(a, b, "snap grid");
                Assert.Equal(0, QualityMesh2.Refiner.SpecCountsForTests.Sum());
            } finally { QualityMesh2.Refiner.SpecMinVerticesForTests = null; }
        }
    }
}
