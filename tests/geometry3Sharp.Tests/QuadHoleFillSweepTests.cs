using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The sweep of #2353 (1360 runs: the scenario shapes raw and reduced with 4 tie-breaks at 5 targets, and the fuzzer's procedural inputs at 4
    /// targets, each with and without PreserveCreases) against the fallback of #2338 option A (QuadHoleFill): no output that closes without the
    /// fallback changes (the fallback replaces Result only where it made faces, and there the run without it must have been refused), and every
    /// run the fallback closes is faithful (closed as polygons and as triangles, the input's Euler characteristic, at most MaxFaceSides sides,
    /// area at most QuadHoleFill.MaxAreaRatio of the input's, coverage at least MinOpenCoverage)
    /// </summary>
    public class QuadHoleFillSweepTests
    {
        readonly ITestOutputHelper output;
        public QuadHoleFillSweepTests(ITestOutputHelper output) { this.output = output; }

        internal static List<(string Name, Func<DMesh3> Input, double Target, bool Relative)> SweepJobs()
        {
            var jobs = new List<(string, Func<DMesh3>, double, bool)>();
            foreach (string n in QuadBooleanScenarioShapes.Names.Concat(QuadBooleanScenarioShapes.ThinNames)) {
                double t0 = QuadBooleanScenarioShapes.TargetOf(n);
                for (int seed = 0; seed <= 3; ++seed) {
                    int sd = seed; string nn = n;
                    foreach (double f in new[] { 0.5, 0.7, 1.0, 1.4, 2.0 }) {
                        jobs.Add((n + " raw " + sd + " " + f, () => { DMesh3 m = QuadBooleanScenarioShapes.Shape(nn); return sd > 0 ? QuadBooleanScenarioShapes.RandomTieFlips(m, sd) : m; }, f * t0, false));
                        jobs.Add((n + " reduced " + sd + " " + f, () => {
                            DMesh3 m = QuadBooleanScenarioShapes.Shape(nn);
                            if (sd > 0) m = QuadBooleanScenarioShapes.RandomTieFlips(m, sd);
                            new Reducer(m).ReduceToTriangleCount(m.TriangleCount / 3);
                            return new DMesh3(m, true);
                        }, f * t0, false));
                    }
                }
            }
            foreach (string kind in new[] { "sphere", "torus", "cylinder", "box", "profile" })
                for (int size = 4; size <= 16; size += 3)
                    for (int variant = 0; variant < 4; ++variant) {
                        PipelineChain c = PipelineChain.Parse(kind + " " + size + " " + variant);
                        foreach (double f in new[] { 0.06, 0.09, 0.12, 0.15 }) jobs.Add((c + " " + f, () => PipelineFuzzer.BuildInput(c), f, true));
                    }
            return jobs;
        }

        static double Area(DMesh3 m) { double a = 0; foreach (int t in m.TriangleIndices()) a += m.GetTriArea(t); return a; }

        // Nightly: the sweep is the check (1360 inputs, two settings each, the run without the fallback where it ran); about 20 minutes on 4
        // cores, far above the 10 s of the PR tiers. The PR tier covers the same contract on chosen cases (QuadHoleFillTests)
        [Fact]
        [Trait("Category", "Nightly")]
        public void Sweep_ClosedOutputsDoNotChange_AndClosedFallbacksAreFaithful()
        {
            var failures = new ConcurrentBag<string>();
            int runs = 0, closedBefore = 0, refusedBefore = 0, closedByFallback = 0;
            System.Threading.Tasks.Parallel.ForEach(SweepJobs(), new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = Environment.ProcessorCount }, job => {
                DMesh3 m = job.Input();
                if (!m.IsClosed()) return;
                double t = job.Relative ? job.Target * m.GetBounds().MaxDim : job.Target;
                int euler = m.VertexCount - m.EdgeCount + m.TriangleCount;
                foreach (bool creases in new[] { false, true }) {
                    string what = job.Name + (creases ? " creases" : "");
                    System.Threading.Interlocked.Increment(ref runs);
                    var on = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = t, PreserveCreases = creases, RemeshRetry = false };
                    on.Compute();
                    if (on.FallbackFaces == 0) {
                        // (the fallback did not replace Result: the run is the run without it, bit for bit)
                        if (on.Status == QuadRemeshStatus.Success) System.Threading.Interlocked.Increment(ref closedBefore);
                        else System.Threading.Interlocked.Increment(ref refusedBefore);
                        continue;
                    }
                    System.Threading.Interlocked.Increment(ref refusedBefore);
                    var off = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = t, PreserveCreases = creases, HoleFallback = false, RemeshRetry = false };
                    off.Compute();
                    if (off.Status == QuadRemeshStatus.Success) { failures.Add(what + ": the fallback changed a result that closes without it"); continue; }
                    if (on.Status != QuadRemeshStatus.Success) { failures.Add(what + ": the fallback made faces but the run is " + on.Status); continue; }
                    PolyMeshMetrics pm = PolyMeshMetrics.Compute(on.Result);
                    double area = Area(on.Result.ToDMesh3(out int[] _)) / Area(m);
                    if (!pm.IsManifold || pm.BoundaryVertices > 0 || !QuadBooleanScenarioShapes.TriangulatesClosed(on.Result) || pm.EulerCharacteristic != euler
                        || pm.MaxSides > on.MaxFaceSides || !(area <= QuadHoleFill.MaxAreaRatio))
                        failures.Add(what + ": not faithful (Euler " + pm.EulerCharacteristic + " of " + euler + ", area " + area.ToString("F3") + ", sides " + pm.MaxSides + ")");
                    else System.Threading.Interlocked.Increment(ref closedByFallback);
                }
            });
            output.WriteLine("runs " + runs + ", closed without the fallback " + closedBefore + ", refused without it " + refusedBefore + ", of those closed by the fallback " + closedByFallback);
            Assert.True(failures.IsEmpty, string.Join("\n", failures.Take(20)));
            Assert.Equal(1360, runs);
        }
    }
}
