using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T3
{
    /// <summary>
    /// Hard seeded random bug-hunt campaign for Bug Hunt Wave T3 covering all 8 target classes:
    /// Reducer, PartitionedReducer, Remesher, RemesherPro, CertifiedRemesher, RemeshQualityPass,
    /// GuardedRemesh, and RegionRemesher.
    ///
    /// Rules enforced:
    /// - Per-case time limit (5000 ms): timed-out cases are explicitly recorded and printed with their exact seed.
    /// - Every refusal reason is counted and printed with representative seeds.
    /// - Where a method sets a distance limit, two-way/one-way brute-force distance is checked against it;
    ///   where no distance limit is promised, the largest measured value is tracked and reported.
    /// - Multi-step judging: second pass on the same object, reducing after remeshing, and Boolean consumability.
    /// - Side outputs checked BY CONTENT (groups, normals, colors, UVs, ID maps, counts, reported errors/angles).
    /// - Separate non-finite / extreme-number probe prints one line per method (not counted as findings).
    /// </summary>
    public class T3RandomCampaignTests
    {
        private readonly ITestOutputHelper output;
        public T3RandomCampaignTests(ITestOutputHelper o) { output = o; }

        private const int CaseTimeoutMs = 5000;

        sealed class CampaignLog
        {
            public string Name;
            public int TotalCases;
            public int Succeeded;
            public int Refused;
            public int TimedOut;
            public int Exceptions;
            public double LargestUnboundedR2I;
            public int LargestUnboundedR2ISeed;
            public double LargestUnboundedI2R;
            public int LargestUnboundedI2RSeed;

            public readonly List<string> Timeouts = new List<string>();
            public readonly Dictionary<string, List<string>> Refusals = new Dictionary<string, List<string>>();
            public readonly Dictionary<string, List<string>> Anomalies = new Dictionary<string, List<string>>();

            public CampaignLog(string name) { Name = name; }

            public void AddTimeout(int seed, string desc, long ms)
            {
                TimedOut++;
                Timeouts.Add($"seed={seed} ({ms}ms) {desc}");
            }

            public void AddRefusal(string reason, int seed, string detail)
            {
                Refused++;
                List<string> list;
                if (!Refusals.TryGetValue(reason, out list)) { list = new List<string>(); Refusals[reason] = list; }
                if (list.Count < 8) list.Add($"seed={seed}: {detail}");
                else list[list.Count - 1] = $"...(total>{list.Count}) last seed={seed}";
            }

            public void AddRefusalCounted(string reason, int seed, string detail, Dictionary<string, int> counts)
            {
                Refused++;
                int c;
                counts.TryGetValue(reason, out c);
                counts[reason] = c + 1;
                List<string> list;
                if (!Refusals.TryGetValue(reason, out list)) { list = new List<string>(); Refusals[reason] = list; }
                if (list.Count < 6) list.Add($"seed={seed}: {detail}");
            }

            public void AddAnomaly(string category, int seed, string detail)
            {
                List<string> list;
                if (!Anomalies.TryGetValue(category, out list)) { list = new List<string>(); Anomalies[category] = list; }
                list.Add($"seed={seed}: {detail}");
            }

            public void TrackUnboundedDist(int seed, double r2i, double i2r)
            {
                if (r2i > LargestUnboundedR2I && !double.IsInfinity(r2i) && !double.IsNaN(r2i)) {
                    LargestUnboundedR2I = r2i; LargestUnboundedR2ISeed = seed;
                }
                if (i2r > LargestUnboundedI2R && !double.IsInfinity(i2r) && !double.IsNaN(i2r)) {
                    LargestUnboundedI2R = i2r; LargestUnboundedI2RSeed = seed;
                }
            }

            public void Dump(ITestOutputHelper o, Dictionary<string, int> refusalCounts = null)
            {
                o.WriteLine($"================ {Name} ================");
                o.WriteLine($"Total={TotalCases} Succeeded={Succeeded} Refused={Refused} TimedOut={TimedOut} Exceptions={Exceptions}");
                o.WriteLine($"Largest unbounded dist: R2I={LargestUnboundedR2I:G5} (seed {LargestUnboundedR2ISeed}), I2R={LargestUnboundedI2R:G5} (seed {LargestUnboundedI2RSeed})");
                if (Timeouts.Count > 0) {
                    o.WriteLine($"--- TIMED OUT ({Timeouts.Count}) ---");
                    foreach (string t in Timeouts) o.WriteLine("  TIMEOUT: " + t);
                }
                if (Refusals.Count > 0) {
                    o.WriteLine($"--- REFUSALS ({Refused} total across {Refusals.Count} reasons) ---");
                    foreach (var kv in Refusals.OrderByDescending(k => refusalCounts != null && refusalCounts.ContainsKey(k.Key) ? refusalCounts[k.Key] : k.Value.Count)) {
                        int cnt = (refusalCounts != null && refusalCounts.ContainsKey(kv.Key)) ? refusalCounts[kv.Key] : kv.Value.Count;
                        o.WriteLine($"  REFUSAL [{kv.Key}] count={cnt}: {string.Join(" | ", kv.Value.Take(4))}");
                    }
                }
                if (Anomalies.Count > 0) {
                    o.WriteLine($"--- ANOMALIES ({Anomalies.Values.Sum(v => v.Count)} total across {Anomalies.Count} categories) ---");
                    foreach (var kv in Anomalies.OrderByDescending(k => k.Value.Count)) {
                        o.WriteLine($"  ANOMALY [{kv.Key}] count={kv.Value.Count}:");
                        foreach (string ex in kv.Value.Take(5))
                            o.WriteLine("    " + ex);
                    }
                } else {
                    o.WriteLine("--- ANOMALIES: NONE ---");
                }
            }
        }

        static string ClassifyFailure(string fail)
        {
            if (string.IsNullOrEmpty(fail)) return "none";
            if (fail.Contains("NaN") || fail.Contains("non-finite")) return "non-finite";
            if (fail.Contains("result->input distance")) return "dist-res-to-in";
            if (fail.Contains("input->result distance")) return "dist-in-to-res";
            if (fail.Contains("closedness")) return "closedness-lost";
            if (fail.Contains("component count")) return "component-count-changed";
            if (fail.Contains("boundary loop")) return "boundary-loop-changed";
            if (fail.Contains("Euler")) return "euler-genus-changed";
            if (fail.Contains("non-manifold")) return "non-manifold";
            if (fail.Contains("self-intersection")) return "new-self-intersections";
            if (fail.Contains("volume sign") || fail.Contains("inverted") || fail.Contains("flipped")) return "flipped-or-volume-sign";
            if (fail.Contains("pinned vertex")) return "pinned-vertex-moved";
            if (fail.Contains("fixed edge")) return "fixed-edge-broken";
            if (fail.Contains("group")) return "group-content-mismatch";
            if (fail.Contains("color")) return "color-content-mismatch";
            if (fail.Contains("normal")) return "normal-content-mismatch";
            if (fail.Contains("UV")) return "uv-content-mismatch";
            if (fail.Contains("empty")) return "empty-output";
            return "other:" + fail.Substring(0, Math.Min(40, fail.Length));
        }

        static double MeshMaxCoordinateDiff(DMesh3 a, DMesh3 b)
        {
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return double.PositiveInfinity;
            double m = 0;
            foreach (int v in a.VertexIndices()) {
                if (!b.IsVertex(v)) return double.PositiveInfinity;
                double d = a.GetVertex(v).Distance(b.GetVertex(v));
                if (d > m) m = d;
            }
            return m;
        }

        static int CountXings(T3IndependentOracle.TriMeshData data)
        {
            var r = T3IndependentOracle.CheckExactIntersections(data, stopAtFirst: true);
            return r.CrossingPairs + r.CoplanarOverlapPairs + r.SharedEdgeOverlapPairs;
        }

        // =========================================================================
        // 0. Sanity-check all 14 generator shapes are clean (0 self-intersections)
        // =========================================================================
        [Fact]
        public void Campaign_00_GeneratorShapesAreClean()
        {
            for (int k = 0; k < T3RandomGenerator.ShapeKindCount; ++k) {
                var kind = (T3RandomGenerator.ShapeKind)k;
                var gc = T3RandomGenerator.Generate(1000 + k, forceKind: kind);
                var data = new T3IndependentOracle.TriMeshData(gc.Mesh, false);
                var topo = T3IndependentOracle.AnalyzeTopology(gc.Mesh, data);
                int xings = CountXings(data);
                output.WriteLine($"[Gen {k:D2}] {gc.Desc} closed={topo.IsClosedManifold} comps={topo.ComponentCount} loops={topo.BoundaryLoopCount} nm={topo.NonManifoldEdges} xings={xings} vol={topo.TotalSignedVolume:G5}");
                Assert.Equal(gc.IsClosed, topo.IsClosedManifold);
                Assert.Equal(0, topo.NonManifoldEdges);
                Assert.Equal(0, xings);
                Assert.Equal(gc.ExpectedComponents, topo.ComponentCount);
                Assert.Equal(gc.ExpectedBoundaryLoops, topo.BoundaryLoopCount);
            }
        }

        // =========================================================================
        // 1. Reducer (80 seeds): count (incl. very strong), edge length, MaxDeviation,
        //    MaxDeviationTwoSided, quadric error, option pairs, constraints, side outputs,
        //    second pass on same Reducer, boolean consumability.
        // =========================================================================
        [Fact]
        public void Campaign_01_Reducer_HardRandom()
        {
            var log = new CampaignLog("Campaign_01_Reducer");
            var refCounts = new Dictionary<string, int>();
            int total = 80;

            for (int i = 0; i < total; ++i) {
                int seed = 31000 + i;
                var rng = new Random(seed ^ 0x51A3);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                int mode = rng.Next(5); // 0=count, 1=strong count, 2=edgeLen, 3=maxDev, 4=maxQuadric
                bool useMaxDev = (mode == 3) || (rng.NextDouble() < 0.45);
                bool twoSided = useMaxDev && (rng.NextDouble() < 0.50);
                bool prevSelfX = rng.NextDouble() < 0.65;
                bool prevFold = rng.NextDouble() < 0.85;
                bool presBdry = rng.NextDouble() < 0.65;
                bool fastPass = rng.NextDouble() < 0.35;
                bool fastFallback = fastPass && rng.NextDouble() < 0.5;
                bool pairCoinc = rng.NextDouble() < 0.25;
                double featAng = rng.NextDouble() < 0.5 ? 30.0 : 0.0;
                bool fixBdry = !gc.IsClosed && rng.NextDouble() < 0.4;
                bool fixGroupBorders = gc.HasGroups && rng.NextDouble() < 0.4;
                bool pinOneVertex = rng.NextDouble() < 0.35 && gc.PinnedCandidatePositions.Count > 0;
                bool secondPass = rng.NextDouble() < 0.35;
                double maxDev = useMaxDev ? gc.Diag * (0.005 + rng.NextDouble() * 0.03) : 0.0;

                string cfg = $"mode={mode} maxDev={maxDev:G3} 2s={twoSided} psi={prevSelfX} fold={prevFold} pb={presBdry} fast={fastPass}/{fastFallback} fa={featAng} fb={fixBdry} fgb={fixGroupBorders} pin={pinOneVertex} 2nd={secondPass}";

                try {
                    var r = new Reducer(work) {
                        MaxDeviation = maxDev,
                        MaxDeviationTwoSided = twoSided,
                        PreventSelfIntersections = prevSelfX,
                        PreventFoldOver = prevFold,
                        PreserveBoundaryShape = presBdry,
                        FastCollapseEndpointFallback = fastFallback,
                        PairCoincidentVertices = pairCoinc,
                        FeatureAngle = featAng,
                        Progress = new ProgressCancel(() => {
                            if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; }
                            return false;
                        })
                    };

                    var pinnedPos = new List<Vector3d>();
                    var fixedEdges = new List<Tuple<Vector3d, Vector3d>>();

                    if (fixBdry) {
                        var mc = new MeshConstraints();
                        MeshConstraintUtil.FixAllBoundaryEdges(mc, work);
                        r.SetExternalConstraints(mc);
                        foreach (int eid in input.EdgeIndices()) {
                            if (input.IsBoundaryEdge(eid)) {
                                Index2i ev = input.GetEdgeV(eid);
                                fixedEdges.Add(Tuple.Create(input.GetVertex(ev.a), input.GetVertex(ev.b)));
                            }
                        }
                    } else if (fixGroupBorders) {
                        var mc = new MeshConstraints();
                        MeshConstraintUtil.FixAllGroupBoundaryEdges(mc, work, false);
                        r.SetExternalConstraints(mc);
                    }

                    if (pinOneVertex) {
                        Vector3d targetP = gc.PinnedCandidatePositions[0];
                        int pinVid = -1;
                        foreach (int v in work.VertexIndices())
                            if (work.GetVertex(v).DistanceSquared(targetP) < 1e-18) { pinVid = v; break; }
                        if (pinVid >= 0) {
                            var mc = r.Constraints ?? new MeshConstraints();
                            mc.SetOrUpdateVertexConstraint(pinVid, VertexConstraint.Pinned);
                            r.SetExternalConstraints(mc);
                            pinnedPos.Add(targetP);
                        }
                    }

                    if (fastPass) {
                        r.FastCollapsePass(gc.ApproxEdgeLen * 0.75, 1, gc.IsClosed);
                    }

                    if (mode == 0) {
                        int targetTris = Math.Max(4, (int)(input.TriangleCount * (0.20 + rng.NextDouble() * 0.45)));
                        r.ReduceToTriangleCount(targetTris);
                    } else if (mode == 1) {
                        // Very strong reduction!
                        int targetTris = Math.Max(4, (int)(input.TriangleCount * (0.02 + rng.NextDouble() * 0.08)));
                        r.ReduceToTriangleCount(targetTris);
                    } else if (mode == 2) {
                        r.ReduceToEdgeLength(gc.ApproxEdgeLen * (1.3 + rng.NextDouble() * 1.5));
                    } else if (mode == 3) {
                        r.ReduceToTriangleCount(Math.Max(4, input.TriangleCount / 4));
                    } else {
                        double qErr = gc.Diag * gc.Diag * (1e-5 + rng.NextDouble() * 1e-2);
                        r.ReduceToMaxQuadricError(qErr);
                    }

                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    // Judge step 1
                    CheckReducerOutput(log, seed, "Step1", input, work, gc, cfg, useMaxDev, maxDev, twoSided, prevSelfX, fixGroupBorders, pinnedPos, fixedEdges);

                    // Optional second pass on the SAME Reducer object!
                    if (secondPass && !timedOut) {
                        int t2 = Math.Max(4, work.TriangleCount / 2);
                        r.ReduceToTriangleCount(t2);
                        if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                            log.AddTimeout(seed, $"{gc.Desc} {cfg} (2nd pass)", sw.ElapsedMilliseconds);
                            continue;
                        }
                        CheckReducerOutput(log, seed, "Step2SameObj", input, work, gc, cfg, useMaxDev, maxDev, twoSided, prevSelfX, fixGroupBorders, pinnedPos, fixedEdges);
                    }

                    // Boolean consumability on closed output when PreventSelfIntersections=true
                    if (gc.IsClosed && prevSelfX && work.TriangleCount >= 4 && work.TriangleCount <= 2000 && i % 3 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"Reducer_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        static void CheckReducerOutput(CampaignLog log, int seed, string stage, DMesh3 input, DMesh3 work,
            T3RandomGenerator.GeneratedCase gc, string cfg, bool useMaxDev, double maxDev, bool twoSided,
            bool prevSelfX, bool fixGroupBorders, List<Vector3d> pinnedPos, List<Tuple<Vector3d, Vector3d>> fixedEdges)
        {
            var exp = new T3IndependentOracle.MethodExpectation {
                MethodName = $"Reducer_{stage}_s{seed}",
                MaxResToIn = useMaxDev ? maxDev : double.PositiveInfinity,
                MaxInToRes = (useMaxDev && twoSided) ? maxDev : double.PositiveInfinity,
                RequireClosedStaysClosed = true,
                RequireSameComponentCount = true,
                RequireSameBoundaryLoops = true,
                RequireSameEuler = true,
                RequireNoNewCrossings = prevSelfX,
                RequirePositiveComponentVolumes = true,
                PinnedVertexPositions = pinnedPos,
                ExactUnsplitEdges = fixedEdges,
                CheckGroupsByContent = fixGroupBorders && gc.HasGroups,
                GroupBorderMargin = Math.Max(0.02 * gc.Scale, gc.ApproxEdgeLen * 0.3),
                CheckVertexColorsByContent = false
            };
            var cr = T3IndependentOracle.Verify(input, work, exp);
            if (!useMaxDev) log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
            if (!cr.Passed) {
                log.AddAnomaly(stage + ":" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
            }

            // Also specifically check side-output attribute drift (colors, UVs, normals, groups) when attributes exist!
            if (gc.HasColors) {
                var attrExp = new T3IndependentOracle.MethodExpectation {
                    MethodName = $"ReducerAttr_{stage}_s{seed}",
                    RequireNoNewCrossings = false,
                    RequireSameEuler = false,
                    RequireSameComponentCount = false,
                    RequireSameBoundaryLoops = false,
                    RequireClosedStaysClosed = false,
                    RequirePositiveComponentVolumes = false,
                    CheckNormalAgreement = false,
                    CheckVertexColorsByContent = true,
                    ColorTol = 0.15,
                    CheckVertexUVsByContent = !gc.HasUVSeam,
                    UVTol = 0.15
                };
                var acr = T3IndependentOracle.Verify(input, work, attrExp);
                if (!acr.Passed)
                    log.AddAnomaly(stage + ":side-attr:" + ClassifyFailure(acr.Failure), seed, $"{gc.Desc} {cfg} -> {acr.Failure}");
            }
        }

        // =========================================================================
        // 2. PartitionedReducer (60 seeds): slab partitioning active, thread counts,
        //    option pairs in Configure, reuse same object, closedness & crossings,
        //    input untouched, attributes absent, MaxDeviation refusal check.
        // =========================================================================
        [Fact]
        public void Campaign_02_PartitionedReducer_HardRandom()
        {
            var log = new CampaignLog("Campaign_02_PartitionedReducer");
            var refCounts = new Dictionary<string, int>();
            int total = 60;

            for (int i = 0; i < total; ++i) {
                int seed = 32000 + i;
                var rng = new Random(seed ^ 0x62B4);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 inputBackup = new DMesh3(input);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                int minTris = rng.NextDouble() < 0.75 ? (80 + rng.Next(200)) : 20000; // trigger partitioning often!
                int threads = 1 + rng.Next(4); // max 4 cores!
                bool strong = rng.NextDouble() < 0.35;
                double qErr = strong
                    ? gc.Diag * gc.Diag * (1e-2 + rng.NextDouble() * 0.25)
                    : gc.Diag * gc.Diag * (1e-5 + rng.NextDouble() * 5e-3);
                double featAng = rng.NextDouble() < 0.5 ? 30.0 : 0.0;
                bool pairCoinc = rng.NextDouble() < 0.25;
                bool reuseSecond = rng.NextDouble() < 0.35;
                bool testMaxDevRefusal = (i % 15 == 0);

                string cfg = $"minT={minTris} thr={threads} qErr={qErr:G3} strong={strong} fa={featAng} pc={pairCoinc} reuse={reuseSecond} testRefuse={testMaxDevRefusal}";

                try {
                    var pr = new PartitionedReducer {
                        MinTriangles = minTris,
                        MaxThreads = threads,
                        CancelF = () => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; },
                        Configure = r => {
                            r.FeatureAngle = featAng;
                            r.PairCoincidentVertices = pairCoinc;
                            if (testMaxDevRefusal) r.MaxDeviation = 0.01;
                        }
                    };

                    DMesh3 res = pr.Reduce(input, qErr);
                    if (testMaxDevRefusal) {
                        log.AddAnomaly("missing-refusal:MaxDeviation-allowed", seed, $"{gc.Desc} {cfg}");
                        continue;
                    }
                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg} usedPart={pr.UsedPartition}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    // Input must remain completely untouched
                    if (MeshMaxCoordinateDiff(input, inputBackup) > 0)
                        log.AddAnomaly("input-mutated", seed, $"{gc.Desc} {cfg}");

                    // Output must have NO attributes per PartitionedReducer contract
                    if (res.HasVertexNormals || res.HasVertexColors || res.HasVertexUVs || res.HasTriangleGroups)
                        log.AddAnomaly("unexpected-attributes", seed, $"{gc.Desc} {cfg}");

                    var exp = new T3IndependentOracle.MethodExpectation {
                        MethodName = $"PartRed_s{seed}",
                        RequireClosedStaysClosed = gc.IsClosed,
                        RequireSameComponentCount = gc.IsClosed,
                        RequireSameBoundaryLoops = false, // guide/tests: open mesh boundary not preserved
                        RequireSameEuler = gc.IsClosed,
                        RequireNoNewCrossings = gc.IsClosed,
                        RequirePositiveComponentVolumes = gc.IsClosed
                    };
                    var cr = T3IndependentOracle.Verify(input, res, exp);
                    log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
                    if (!cr.Passed)
                        log.AddAnomaly($"usedPart={pr.UsedPartition}:" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");

                    // Reuse SAME PartitionedReducer object on a second call -> must be deterministic!
                    if (reuseSecond && !timedOut) {
                        DMesh3 res2 = pr.Reduce(input, qErr);
                        if (res2.TriangleCount != res.TriangleCount || res2.VertexCount != res.VertexCount)
                            log.AddAnomaly("reuse-nondeterministic", seed, $"{gc.Desc} {cfg} t1={res.TriangleCount} t2={res2.TriangleCount}");
                    }

                    // Boolean consumability on closed output
                    if (gc.IsClosed && res.TriangleCount >= 4 && res.TriangleCount <= 2000 && i % 4 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(res, $"PartRed_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} usedPart={pr.UsedPartition} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (ArgumentException aex) {
                    if (testMaxDevRefusal) {
                        log.AddRefusalCounted("ArgumentException(expected MaxDeviation)", seed, aex.Message, refCounts);
                    } else {
                        log.AddRefusalCounted("ArgumentException(unexpected)", seed, $"{gc.Desc} {cfg} -> {aex.Message}", refCounts);
                    }
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        // =========================================================================
        // 3. Remesher (80 seeds): target edge length, RemeshSizing (FromCurvature,
        //    FromWallThickness), option pairs, constraints, attributes BY CONTENT,
        //    second pass on same Remesher, Reduce-after-Remesh, Boolean consumability.
        // =========================================================================
        [Fact]
        public void Campaign_03_Remesher_HardRandom()
        {
            var log = new CampaignLog("Campaign_03_Remesher");
            var refCounts = new Dictionary<string, int>();
            int total = 80;

            for (int i = 0; i < total; ++i) {
                int seed = 33000 + i;
                var rng = new Random(seed ^ 0x73C5);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                int sizingMode = rng.Next(4); // 0=uniform, 1=coarse, 2=FromCurvature, 3=FromWallThickness
                bool safePreset = rng.NextDouble() < 0.55;
                bool sepSweeps = rng.NextDouble() < 0.70;
                bool keepNarrow = rng.NextDouble() < 0.70;
                bool prevSelfX = safePreset || rng.NextDouble() < 0.50;
                bool prevFlip = rng.NextDouble() < 0.70;
                bool rejInv = rng.NextDouble() < 0.80;
                bool useProj = rng.NextDouble() < 0.80;
                bool presFeat = rng.NextDouble() < 0.55;
                bool fixBdry = !gc.IsClosed && rng.NextDouble() < 0.50;
                bool fixGrp = gc.HasGroups && !presFeat && rng.NextDouble() < 0.45;
                bool secondPass = rng.NextDouble() < 0.35;
                bool chainReduce = rng.NextDouble() < 0.30;
                int passes = 3 + rng.Next(4);
                double edgeMult = sizingMode == 1 ? (1.4 + rng.NextDouble() * 1.2) : (0.75 + rng.NextDouble() * 0.65);
                double targetLen = Math.Max(gc.Diag * 0.04, gc.ApproxEdgeLen * edgeMult);

                string cfg = $"sz={sizingMode} len={targetLen:G3} safe={safePreset} sep={sepSweeps} kn={keepNarrow} psi={prevSelfX} pf={prevFlip} ri={rejInv} proj={useProj} feat={presFeat} fb={fixBdry} fg={fixGrp} p={passes} 2nd={secondPass} red={chainReduce}";

                try {
                    var rem = new Remesher(work) {
                        SeparateSweeps = sepSweeps,
                        KeepNarrowGaps = keepNarrow,
                        PreventSelfIntersections = prevSelfX,
                        PreventNormalFlips = prevFlip,
                        RejectInvertingPasses = rejInv,
                        Progress = new ProgressCancel(() => {
                            if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; }
                            return false;
                        })
                    };
                    if (safePreset) rem.ApplySafePreset();
                    rem.SetTargetEdgeLength(targetLen);
                    if (sizingMode == 2) {
                        double maxD = gc.Diag * (0.005 + rng.NextDouble() * 0.02);
                        rem.TargetEdgeLengthF = RemeshSizing.FromCurvature(input, maxD, gc.Diag * 0.03);
                    } else if (sizingMode == 3 && gc.IsClosed) {
                        rem.TargetEdgeLengthF = RemeshSizing.FromWallThickness(input, 0.8, gc.Diag * 0.035);
                    }
                    if (useProj) rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));

                    var fixedEdges = new List<Tuple<Vector3d, Vector3d>>();
                    if (fixBdry) {
                        MeshConstraintUtil.FixAllBoundaryEdges(rem);
                        foreach (int eid in input.EdgeIndices()) {
                            if (input.IsBoundaryEdge(eid)) {
                                Index2i ev = input.GetEdgeV(eid);
                                fixedEdges.Add(Tuple.Create(input.GetVertex(ev.a), input.GetVertex(ev.b)));
                            }
                        }
                        fixGrp = false;
                    } else if (presFeat) {
                        MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);
                        fixGrp = false;
                    } else if (fixGrp) {
                        MeshConstraintUtil.FixAllGroupBoundaryEdges(rem, false);
                    }

                    for (int p = 0; p < passes; ++p) {
                        rem.BasicRemeshPass();
                        if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; break; }
                    }
                    if (timedOut) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    if (rem.InvertingPassesRejected > 0)
                        log.AddRefusalCounted("InvertingPassesRejected", seed, $"{gc.Desc} rej={rem.InvertingPassesRejected}", refCounts);

                    CheckRemesherOutput(log, seed, "Step1", input, work, gc, cfg, prevSelfX, fixGrp, fixedEdges);

                    // Second pass on SAME Remesher object with modified target edge length
                    if (secondPass) {
                        rem.SetTargetEdgeLength(targetLen * 0.85);
                        rem.BasicRemeshPass();
                        rem.BasicRemeshPass();
                        if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                            log.AddTimeout(seed, $"{gc.Desc} {cfg} (2nd pass)", sw.ElapsedMilliseconds);
                            continue;
                        }
                        CheckRemesherOutput(log, seed, "Step2SameObj", input, work, gc, cfg, prevSelfX, fixGrp, fixedEdges);
                    }

                    // Reduce after Remesh chain
                    if (chainReduce && work.TriangleCount > 20) {
                        DMesh3 afterRemesh = new DMesh3(work);
                        var red = new Reducer(work) {
                            PreventSelfIntersections = prevSelfX,
                            MaxDeviation = gc.Diag * 0.02,
                            Progress = new ProgressCancel(() => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; })
                        };
                        red.ReduceToTriangleCount(Math.Max(12, work.TriangleCount / 2));
                        if (!timedOut) {
                            var crRed = T3IndependentOracle.Verify(afterRemesh, work, new T3IndependentOracle.MethodExpectation {
                                MethodName = $"RemeshThenReduce_s{seed}",
                                MaxResToIn = gc.Diag * 0.02,
                                RequireClosedStaysClosed = true,
                                RequireSameComponentCount = true,
                                RequireSameBoundaryLoops = true,
                                RequireSameEuler = true,
                                RequireNoNewCrossings = prevSelfX,
                                RequirePositiveComponentVolumes = true
                            });
                            if (!crRed.Passed)
                                log.AddAnomaly("ChainReduce:" + ClassifyFailure(crRed.Failure), seed, $"{gc.Desc} {cfg} -> {crRed.Failure}");
                        }
                    }

                    if (gc.IsClosed && prevSelfX && work.TriangleCount >= 4 && work.TriangleCount <= 2000 && i % 3 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"Remesher_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        static void CheckRemesherOutput(CampaignLog log, int seed, string stage, DMesh3 input, DMesh3 work,
            T3RandomGenerator.GeneratedCase gc, string cfg, bool prevSelfX, bool fixGrp, List<Tuple<Vector3d, Vector3d>> fixedEdges)
        {
            var exp = new T3IndependentOracle.MethodExpectation {
                MethodName = $"Remesher_{stage}_s{seed}",
                RequireClosedStaysClosed = true,
                RequireSameComponentCount = true,
                RequireSameBoundaryLoops = true,
                RequireSameEuler = true,
                RequireNoNewCrossings = prevSelfX,
                RequirePositiveComponentVolumes = true,
                ExactUnsplitEdges = fixedEdges ?? new List<Tuple<Vector3d, Vector3d>>(),
                CheckGroupsByContent = fixGrp && gc.HasGroups,
                GroupBorderMargin = Math.Max(0.02 * gc.Scale, gc.ApproxEdgeLen * 0.5),
                CheckVertexColorsByContent = gc.HasColors,
                ColorTol = 0.22,
                CheckVertexUVsByContent = gc.HasUVs && !gc.HasUVSeam,
                UVTol = 0.22
            };
            var cr = T3IndependentOracle.Verify(input, work, exp);
            log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
            if (!cr.Passed)
                log.AddAnomaly(stage + ":" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
        }

        // =========================================================================
        // 4. RemesherPro (60 seeds): FastestRemesh, SharpEdgeReprojectionRemesh,
        //    UseFaceAlignedProjection, constraints, side outputs, second pass, chain.
        // =========================================================================
        [Fact]
        public void Campaign_04_RemesherPro_HardRandom()
        {
            var log = new CampaignLog("Campaign_04_RemesherPro");
            var refCounts = new Dictionary<string, int>();
            int total = 60;

            for (int i = 0; i < total; ++i) {
                int seed = 34000 + i;
                var rng = new Random(seed ^ 0x84D6);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                int mode = rng.Next(2); // 0=FastestRemesh, 1=SharpEdgeReprojectionRemesh
                bool safePreset = rng.NextDouble() < 0.60;
                bool prevSelfX = safePreset || rng.NextDouble() < 0.50;
                bool prevFlip = rng.NextDouble() < 0.70;
                bool faceAligned = rng.NextDouble() < 0.35;
                bool fastSplits = rng.NextDouble() < 0.70;
                bool presFeat = rng.NextDouble() < 0.50;
                bool secondPass = rng.NextDouble() < 0.35;
                double targetLen = Math.Max(gc.Diag * 0.05, gc.ApproxEdgeLen * (0.75 + rng.NextDouble() * 0.8));

                string cfg = $"mode={mode} len={targetLen:G3} safe={safePreset} psi={prevSelfX} pf={prevFlip} fap={faceAligned} fs={fastSplits} feat={presFeat} 2nd={secondPass}";

                try {
                    var rem = new RemesherPro(work) {
                        PreventSelfIntersections = prevSelfX,
                        PreventNormalFlips = prevFlip,
                        UseFaceAlignedProjection = faceAligned,
                        Progress = new ProgressCancel(() => {
                            if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; }
                            return false;
                        })
                    };
                    if (safePreset) rem.ApplySafePreset();
                    rem.SetTargetEdgeLength(targetLen);
                    rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    if (presFeat) MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);

                    if (mode == 0) rem.FastestRemesh(6, fastSplits);
                    else rem.SharpEdgeReprojectionRemesh(4, 2, fastSplits);

                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    CheckRemesherOutput(log, seed, "ProStep1", input, work, gc, cfg, prevSelfX, false, null);

                    if (secondPass) {
                        if (mode == 0) rem.FastestRemesh(3, false);
                        else rem.SharpEdgeReprojectionRemesh(2, 1, false);
                        if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                            log.AddTimeout(seed, $"{gc.Desc} {cfg} (2nd pass)", sw.ElapsedMilliseconds);
                            continue;
                        }
                        CheckRemesherOutput(log, seed, "ProStep2SameObj", input, work, gc, cfg, prevSelfX, false, null);
                    }

                    if (gc.IsClosed && prevSelfX && work.TriangleCount >= 4 && work.TriangleCount <= 2000 && i % 4 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"RemPro_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        // =========================================================================
        // 5. CertifiedRemesher (60 seeds): closed + open, multi-part, thin wall,
        //    sharp edges, needles, rotated, UTM, reuse same instance twice,
        //    full refusal reason tracking!
        // =========================================================================
        [Fact]
        public void Campaign_05_CertifiedRemesher_HardRandom()
        {
            var log = new CampaignLog("Campaign_05_CertifiedRemesher");
            var refCounts = new Dictionary<string, int>();
            int total = 60;

            for (int i = 0; i < total; ++i) {
                int seed = 35000 + i;
                var rng = new Random(seed ^ 0x95E7);
                // 85% closed (valid candidates), 15% open (must refuse InvalidInput cleanly with Error!)
                bool wantClosed = rng.NextDouble() < 0.85;
                var gc = T3RandomGenerator.Generate(seed, forceClosed: wantClosed, forceAttributes: false);
                log.TotalCases++;

                // Keep CertifiedRemesher inputs <= 1000 tris to avoid huge Delaunay stalls
                DMesh3 input = gc.Mesh;
                var sw = Stopwatch.StartNew();

                double rFrac = 0.08 + rng.NextDouble() * 0.22; // 8%..30% of diag
                double rMax = gc.Diag * rFrac;
                double rho = 0.9 + rng.NextDouble() * 0.5;
                double hMin = rng.NextDouble() < 0.35 ? rMax * 0.02 : 0.0;
                int maxSamples = 1800 + rng.Next(1500);
                bool reuseSameObj = rng.NextDouble() < 0.25;

                string cfg = $"rMax={rMax:G3}({rFrac:F2}d) rho={rho:F2} hMin={hMin:G3} maxS={maxSamples} reuse={reuseSameObj}";

                try {
                    var op = new CertifiedRemesher {
                        MaxBallRadius = rMax,
                        RadiusEdgeBound = rho,
                        MinSeparation = hMin,
                        MaxSamples = maxSamples
                    };
                    op.Compute(input);

                    if (sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg} status={op.Status}", sw.ElapsedMilliseconds);
                    }

                    if (op.Status == CertifiedRemesher.ResultStatus.Certified) {
                        if (!gc.IsClosed) {
                            log.AddAnomaly("certified-open-mesh", seed, $"{gc.Desc} {cfg}");
                        }
                        if (op.Violations.Total != 0) {
                            log.AddAnomaly("certified-with-nonzero-violations", seed, $"{gc.Desc} {cfg} viol={op.Violations.Total}");
                        }
                        if (op.Result == null) {
                            log.AddAnomaly("certified-null-result", seed, $"{gc.Desc} {cfg}");
                        } else {
                            var exp = new T3IndependentOracle.MethodExpectation {
                                MethodName = $"Cert_s{seed}",
                                MaxResToIn = rMax,
                                MaxInToRes = rMax,
                                RequireClosedStaysClosed = true,
                                RequireSameComponentCount = true,
                                RequireSameBoundaryLoops = true,
                                RequireSameEuler = true,
                                RequireNoNewCrossings = true,
                                RequirePositiveComponentVolumes = true
                            };
                            var cr = T3IndependentOracle.Verify(input, op.Result, exp);
                            if (!cr.Passed)
                                log.AddAnomaly("Certified:" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");

                            if (op.Result.TriangleCount <= 2000 && i % 3 == 0) {
                                string bErr = T3IndependentOracle.VerifyBooleanConsumable(op.Result, $"Cert_s{seed}");
                                if (!string.IsNullOrEmpty(bErr))
                                    log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                            }
                        }

                        // Reuse same CertifiedRemesher instance on a smaller box
                        if (reuseSameObj) {
                            DMesh3 box2 = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), 2);
                            op.MaxBallRadius = 0.5;
                            op.MinSeparation = 0.0;
                            op.Compute(box2);
                            if (op.Status == CertifiedRemesher.ResultStatus.Certified && op.Result != null) {
                                var cr2 = T3IndependentOracle.Verify(box2, op.Result, new T3IndependentOracle.MethodExpectation {
                                    MethodName = $"CertReuse_s{seed}", MaxResToIn = 0.5, MaxInToRes = 0.5
                                });
                                if (!cr2.Passed)
                                    log.AddAnomaly("Reuse:" + ClassifyFailure(cr2.Failure), seed, $"{gc.Desc} {cfg} -> {cr2.Failure}");
                            } else if (op.Status == CertifiedRemesher.ResultStatus.InvalidInput) {
                                log.AddAnomaly("reuse-spurious-invalid-input", seed, $"{gc.Desc} {cfg} err='{op.Error}'");
                            }
                        }

                        log.Succeeded++;
                    } else {
                        string reason = op.Status.ToString();
                        if (op.Status == CertifiedRemesher.ResultStatus.InvalidInput) {
                            if (string.IsNullOrWhiteSpace(op.Error))
                                log.AddAnomaly("invalid-input-empty-error", seed, $"{gc.Desc} {cfg}");
                            if (gc.IsClosed)
                                reason = $"InvalidInput(on-clean-closed:{op.Error})";
                            else
                                reason = $"InvalidInput(open-mesh:{op.Error})";
                        } else {
                            reason = $"{op.Status}(E={op.Violations.EdgeClause},A={op.Violations.ArcClause},C={op.Violations.CellClause},K={op.Violations.CornerClause},F={op.Violations.FarClause})";
                        }
                        log.AddRefusalCounted(reason, seed, $"{gc.Desc} {cfg}", refCounts);
                    }
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        // =========================================================================
        // 6. RemeshQualityPass (70 seeds): direct AND after Remesher, TwoSided,
        //    PreventSelfIntersections, PinCreaseCorners, MergeCreases, side outputs
        //    (reported angles, counts, band certification, attributes), 2nd pass!
        // =========================================================================
        [Fact]
        public void Campaign_06_RemeshQualityPass_HardRandom()
        {
            var log = new CampaignLog("Campaign_06_RemeshQualityPass");
            var refCounts = new Dictionary<string, int>();
            int total = 70;

            for (int i = 0; i < total; ++i) {
                int seed = 36000 + i;
                var rng = new Random(seed ^ 0xA6F8);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 reference = gc.Mesh;
                DMesh3 work = new DMesh3(reference);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                bool preRemesh = rng.NextDouble() < 0.40;
                bool twoSided = rng.NextDouble() < 0.55;
                bool prevSelfX = rng.NextDouble() < 0.80;
                bool pinCorners = rng.NextDouble() < 0.70;
                bool mergeCreases = rng.NextDouble() < 0.40;
                bool enableCreases = rng.NextDouble() < 0.80;
                bool secondPass = rng.NextDouble() < 0.35;
                double maxDev = gc.Diag * (0.005 + rng.NextDouble() * 0.035);
                double creaseAng = 20.0 + rng.NextDouble() * 35.0;

                string cfg = $"preRem={preRemesh} maxD={maxDev:G3} 2s={twoSided} psi={prevSelfX} pin={pinCorners} mrg={mergeCreases} ec={enableCreases} ca={creaseAng:F0} 2nd={secondPass}";

                try {
                    if (preRemesh) {
                        var r = new Remesher(work);
                        r.SetTargetEdgeLength(Math.Max(gc.Diag * 0.06, gc.ApproxEdgeLen * 0.9));
                        r.SetProjectionTarget(MeshProjectionTarget.Auto(reference));
                        r.ApplySafePreset();
                        r.PreventNormalFlips = true;
                        for (int p = 0; p < 3; ++p) r.BasicRemeshPass();
                    }

                    // Measure BEFORE independently!
                    var preData = new T3IndependentOracle.TriMeshData(work, false);
                    var preTopo = T3IndependentOracle.AnalyzeTopology(work, preData);
                    int preXings = CountXings(preData);
                    int preTris = work.TriangleCount;

                    var qp = new RemeshQualityPass(work, reference) {
                        MaxDeviation = maxDev,
                        TwoSided = twoSided,
                        PreventSelfIntersections = prevSelfX,
                        PinCreaseCorners = pinCorners,
                        MergeCreases = mergeCreases,
                        EnableCreaseOperations = enableCreases,
                        CreaseAngleDegrees = creaseAng,
                        MaxPasses = 6,
                        CancelF = () => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; }
                    };

                    RemeshQualityResult res = qp.Compute();
                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg} st={res.Status}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    CheckQualityPassResult(log, refCounts, seed, "Step1", reference, work, preTopo.MinAngleDeg, preTris, preXings, gc, cfg, qp, res);

                    if (secondPass && res.Status != RemeshQualityStatus.InvalidInput) {
                        var pre2Data = new T3IndependentOracle.TriMeshData(work, false);
                        var pre2Topo = T3IndependentOracle.AnalyzeTopology(work, pre2Data);
                        int pre2Xings = CountXings(pre2Data);
                        int pre2Tris = work.TriangleCount;
                        RemeshQualityResult res2 = qp.Compute();
                        if (!timedOut && sw.ElapsedMilliseconds <= CaseTimeoutMs) {
                            CheckQualityPassResult(log, refCounts, seed, "Step2SameObj", reference, work, pre2Topo.MinAngleDeg, pre2Tris, pre2Xings, gc, cfg, qp, res2);
                        }
                    }

                    if (gc.IsClosed && prevSelfX && preXings == 0 && res.Status != RemeshQualityStatus.InvalidInput && work.TriangleCount <= 2000 && i % 4 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"RQP_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        static void CheckQualityPassResult(CampaignLog log, Dictionary<string, int> refCounts, int seed, string stage,
            DMesh3 reference, DMesh3 work, double indepBeforeMinAng, int preTris, int preXings,
            T3RandomGenerator.GeneratedCase gc, string cfg, RemeshQualityPass qp, RemeshQualityResult res)
        {
            if (res.Status == RemeshQualityStatus.InvalidInput) {
                if (string.IsNullOrWhiteSpace(res.Error))
                    log.AddAnomaly($"{stage}:invalid-input-empty-error", seed, $"{gc.Desc} {cfg}");
                log.AddRefusalCounted($"InvalidInput:{res.Error}", seed, $"{gc.Desc} {cfg}", refCounts);
                return;
            }
            if (res.Status == RemeshQualityStatus.Cancelled) {
                log.AddRefusalCounted("Cancelled", seed, $"{gc.Desc} {cfg}", refCounts);
                return;
            }
            if (res.Status == RemeshQualityStatus.Unchanged) {
                log.AddRefusalCounted("Unchanged", seed, $"{gc.Desc} {cfg}", refCounts);
            }

            var postData = new T3IndependentOracle.TriMeshData(work, false);
            var postTopo = T3IndependentOracle.AnalyzeTopology(work, postData);

            // Reported side-output accuracy: MinAngleBefore, MinAngleAfter, monotonic non-decrease, TrianglesBefore/After, op counts
            if (Math.Abs(res.MinAngleBefore - indepBeforeMinAng) > 1e-4)
                log.AddAnomaly($"{stage}:reported-MinAngleBefore-mismatch", seed, $"{gc.Desc} {cfg} rep={res.MinAngleBefore:F5} indep={indepBeforeMinAng:F5}");
            if (Math.Abs(res.MinAngleAfter - postTopo.MinAngleDeg) > 1e-4)
                log.AddAnomaly($"{stage}:reported-MinAngleAfter-mismatch", seed, $"{gc.Desc} {cfg} rep={res.MinAngleAfter:F5} indep={postTopo.MinAngleDeg:F5}");
            if (res.MinAngleAfter < res.MinAngleBefore)
                log.AddAnomaly($"{stage}:min-angle-regressed", seed, $"{gc.Desc} {cfg} before={res.MinAngleBefore:F6} after={res.MinAngleAfter:F6}");
            if (postTopo.MinAngleDeg < indepBeforeMinAng - 1e-9)
                log.AddAnomaly($"{stage}:indep-min-angle-regressed", seed, $"{gc.Desc} {cfg} before={indepBeforeMinAng:F6} after={postTopo.MinAngleDeg:F6}");

            int ops = res.Flips + res.Collapses + res.Splits + res.Relocations + res.CreaseInsertions + res.CreaseRemovals;
            if ((res.Status == RemeshQualityStatus.Improved) != (ops > 0))
                log.AddAnomaly($"{stage}:status-vs-ops-mismatch", seed, $"{gc.Desc} {cfg} st={res.Status} ops={ops}");

            // Check distance against MaxDeviation when ResultWithinBand == true!
            var exp = new T3IndependentOracle.MethodExpectation {
                MethodName = $"RQP_{stage}_s{seed}",
                MaxResToIn = res.ResultWithinBand ? qp.MaxDeviation : double.PositiveInfinity,
                MaxInToRes = (res.ResultWithinBand && qp.TwoSided) ? qp.MaxDeviation : double.PositiveInfinity,
                RequireClosedStaysClosed = true,
                RequireSameComponentCount = true,
                RequireSameBoundaryLoops = true,
                RequireSameEuler = true,
                RequireNoNewCrossings = qp.PreventSelfIntersections && preXings == 0,
                RequirePositiveComponentVolumes = true,
                CheckVertexColorsByContent = gc.HasColors,
                ColorTol = 0.22,
                CheckVertexUVsByContent = gc.HasUVs && !gc.HasUVSeam,
                UVTol = 0.22
            };
            var cr = T3IndependentOracle.Verify(reference, work, exp);
            if (!res.ResultWithinBand) log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
            if (!cr.Passed)
                log.AddAnomaly($"{stage}:" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} withinBand={res.ResultWithinBand} startBand={res.StartWithinBand} -> {cr.Failure}");
        }

        // =========================================================================
        // 7. GuardedRemesh (70 seeds): Remesh() and Run() with redoCollapsedParts,
        //    multi-part, thin-wall, sharp, needle, open, UTM; verify zero crossings
        //    on guarded statuses, report.Loss & CollapsedParts accuracy, refusals!
        // =========================================================================
        [Fact]
        public void Campaign_07_GuardedRemesh_HardRandom()
        {
            var log = new CampaignLog("Campaign_07_GuardedRemesh");
            var refCounts = new Dictionary<string, int>();
            int total = 70;

            for (int i = 0; i < total; ++i) {
                int seed = 37000 + i;
                var rng = new Random(seed ^ 0xB709);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                var sw = Stopwatch.StartNew();

                int mode = rng.Next(3); // 0=Remesh(), 1=Run(redo=false), 2=Run(redo=true)
                bool aggressiveTarget = rng.NextDouble() < 0.35;
                double targetLen = aggressiveTarget
                    ? gc.Diag * (0.14 + rng.NextDouble() * 0.16)
                    : Math.Max(gc.Diag * 0.05, gc.ApproxEdgeLen * (0.8 + rng.NextDouble() * 0.9));
                int passes = 4 + rng.Next(4);
                double creaseAng = rng.NextDouble() < 0.65 ? 30.0 : 0.0;

                string cfg = $"mode={mode} len={targetLen:G3} aggr={aggressiveTarget} p={passes} ca={creaseAng:F0}";

                try {
                    GuardedRemeshStatus st;
                    GuardedRemeshReport rep;
                    if (mode == 0) {
                        st = GuardedRemesh.Remesh(work, targetLen, out rep, passes, creaseAng);
                    } else {
                        bool redo = (mode == 2);
                        st = GuardedRemesh.Run(work,
                            m => {
                                var r = new Remesher(m);
                                r.SetTargetEdgeLength(targetLen);
                                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                                if (creaseAng > 0) MeshConstraintUtil.PreserveBoundaryAndFeatures(r, creaseAng);
                                return r;
                            },
                            r => { for (int p = 0; p < passes; ++p) r.BasicRemeshPass(); },
                            0, GuardedRemesh.DefaultMaxRerunWork, redo, out _, out rep);
                    }

                    if (sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg} st={st}", sw.ElapsedMilliseconds);
                    }

                    bool promisesClean = (st == GuardedRemeshStatus.Unguarded || st == GuardedRemeshStatus.GuardedRerun || st == GuardedRemeshStatus.GuardedRegionRerun);
                    if (!promisesClean) {
                        log.AddRefusalCounted($"Status:{st}", seed, $"{gc.Desc} {cfg} loss={rep.Loss.SurfaceLost} collapsed={rep.CollapsedParts}", refCounts);
                    } else if (rep.Unchanged || rep.InvertingPassesRejected > 0 || rep.CollapsedParts > 0 || rep.Loss.SurfaceLost) {
                        log.AddRefusalCounted($"CleanWithNote:unch={rep.Unchanged},invRej={rep.InvertingPassesRejected},col={rep.CollapsedParts},loss={rep.Loss.SurfaceLost}", seed, $"{gc.Desc} {cfg}", refCounts);
                    }

                    var postData = new T3IndependentOracle.TriMeshData(work, false);
                    var postTopo = T3IndependentOracle.AnalyzeTopology(work, postData);
                    var preData = new T3IndependentOracle.TriMeshData(input, false);
                    var preTopo = T3IndependentOracle.AnalyzeTopology(input, preData);

                    // Independent check: when promisesClean == true, MUST have 0 self-intersections!
                    if (promisesClean) {
                        int xings = CountXings(postData);
                        if (xings > 0)
                            log.AddAnomaly($"GuardedCleanHasCrossings:{st}", seed, $"{gc.Desc} {cfg} xings={xings}");
                    }

                    // Check closedness & non-manifold & volume sign & parts consistency with report!
                    if (gc.IsClosed && !postTopo.IsClosedManifold)
                        log.AddAnomaly("closedness-lost", seed, $"{gc.Desc} {cfg} st={st}");
                    if (postTopo.NonManifoldEdges > 0)
                        log.AddAnomaly("non-manifold", seed, $"{gc.Desc} {cfg} st={st} nm={postTopo.NonManifoldEdges}");

                    // Check report.CollapsedParts & report.Loss.SurfaceLost honesty!
                    if (gc.IsClosed && preTopo.TotalSignedVolume > 1e-9) {
                        double volRatio = postTopo.TotalSignedVolume / preTopo.TotalSignedVolume;
                        if (postTopo.TotalSignedVolume < 0)
                            log.AddAnomaly("total-volume-inverted", seed, $"{gc.Desc} {cfg} st={st} preVol={preTopo.TotalSignedVolume:G4} postVol={postTopo.TotalSignedVolume:G4} loss={rep.Loss.SurfaceLost}");
                        // If a huge fraction of volume vanished (> 25%) or part count dropped, report.Loss.SurfaceLost or CollapsedParts should warn!
                        if (volRatio < 0.70 && !rep.Loss.SurfaceLost && rep.CollapsedParts == 0 && promisesClean)
                            log.AddAnomaly("silent-large-volume-loss", seed, $"{gc.Desc} {cfg} st={st} volRatio={volRatio:F3} rep.Loss.SurfaceLost={rep.Loss.SurfaceLost} collapsed={rep.CollapsedParts}");
                        if (postTopo.ComponentCount < preTopo.ComponentCount && rep.CollapsedParts == 0 && !rep.Loss.SurfaceLost && promisesClean)
                            log.AddAnomaly("silent-part-disappeared", seed, $"{gc.Desc} {cfg} st={st} comps={preTopo.ComponentCount}->{postTopo.ComponentCount} collapsed={rep.CollapsedParts}");
                    }

                    var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                        MethodName = $"Guarded_s{seed}",
                        RequireClosedStaysClosed = true,
                        RequireSameComponentCount = false, // already checked against CollapsedParts/Loss above
                        RequireSameBoundaryLoops = !gc.IsClosed,
                        RequireSameEuler = false,
                        RequireNoNewCrossings = promisesClean,
                        RequirePositiveComponentVolumes = true,
                        CheckVertexColorsByContent = gc.HasColors,
                        ColorTol = 0.25
                    });
                    log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
                    if (!cr.Passed)
                        log.AddAnomaly($"{st}:" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");

                    if (gc.IsClosed && promisesClean && work.TriangleCount >= 4 && work.TriangleCount <= 2000 && i % 4 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"Guarded_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} st={st} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        // =========================================================================
        // 8. RegionRemesher (60 seeds): group region, spatial subset, UV-seam region,
        //    QuickRemesh, BackPropropagate, ReinsertSubToBaseMapV & CurrentBaseTriangles
        //    BY CONTENT, second pass + second BackPropropagate on same object!
        // =========================================================================
        [Fact]
        public void Campaign_08_RegionRemesher_HardRandom()
        {
            var log = new CampaignLog("Campaign_08_RegionRemesher");
            var refCounts = new Dictionary<string, int>();
            int total = 60;

            for (int i = 0; i < total; ++i) {
                int seed = 38000 + i;
                var rng = new Random(seed ^ 0xC81A);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                // Pick a non-trivial contiguous region: either a single triangle group (if groups exist) or one half-space
                var regionTris = new List<int>();
                int chosenGroup = -1;
                if (gc.HasGroups && rng.NextDouble() < 0.65) {
                    var gCounts = new Dictionary<int, int>();
                    foreach (int tid in work.TriangleIndices()) {
                        int g = work.GetTriangleGroup(tid);
                        int c; gCounts.TryGetValue(g, out c); gCounts[g] = c + 1;
                    }
                    var candidates = gCounts.Where(kv => kv.Value >= 4 && kv.Value < work.TriangleCount - 2).ToList();
                    if (candidates.Count > 0) {
                        chosenGroup = candidates[rng.Next(candidates.Count)].Key;
                        foreach (int tid in work.TriangleIndices())
                            if (work.GetTriangleGroup(tid) == chosenGroup) regionTris.Add(tid);
                    }
                }
                if (regionTris.Count < 4) {
                    chosenGroup = -1;
                    double splitX = 0.5 * (gc.BoundsMin.x + gc.BoundsMax.x);
                    foreach (int tid in work.TriangleIndices())
                        if (work.GetTriCentroid(tid).x <= splitX) regionTris.Add(tid);
                }
                if (regionTris.Count < 4 || regionTris.Count >= work.TriangleCount - 1) {
                    // Take first half of triangles by BFS from triangle 0 so region is connected
                    regionTris.Clear();
                    var seen = new HashSet<int>();
                    var q = new Queue<int>();
                    int firstT = work.TriangleIndices().First();
                    seen.Add(firstT); q.Enqueue(firstT);
                    int want = Math.Max(4, work.TriangleCount / 3);
                    while (q.Count > 0 && regionTris.Count < want) {
                        int t = q.Dequeue();
                        regionTris.Add(t);
                        Index3i nt = work.GetTriNeighbourTris(t);
                        for (int k = 0; k < 3; ++k) {
                            int nb = nt[k];
                            if (nb != DMesh3.InvalidID && seen.Add(nb)) q.Enqueue(nb);
                        }
                    }
                }

                // Collect region-boundary edges (between inside region and outside region) which MUST stay fixed!
                var regionSet = new HashSet<int>(regionTris);
                var borderEdges = new List<Tuple<Vector3d, Vector3d>>();
                foreach (int eid in input.EdgeIndices()) {
                    Index2i et = input.GetEdgeT(eid);
                    bool inA = et.a != DMesh3.InvalidID && regionSet.Contains(et.a);
                    bool inB = et.b != DMesh3.InvalidID && regionSet.Contains(et.b);
                    if (inA != inB && et.b != DMesh3.InvalidID) {
                        Index2i ev = input.GetEdgeV(eid);
                        borderEdges.Add(Tuple.Create(input.GetVertex(ev.a), input.GetVertex(ev.b)));
                    }
                }

                bool useQuick = rng.NextDouble() < 0.35;
                bool safePreset = !useQuick && rng.NextDouble() < 0.55;
                bool prevSelfX = safePreset || rng.NextDouble() < 0.40;
                bool prevFlip = rng.NextDouble() < 0.70;
                bool secondPass = !useQuick && rng.NextDouble() < 0.35;
                double targetLen = Math.Max(gc.Diag * 0.05, gc.ApproxEdgeLen * (0.7 + rng.NextDouble() * 0.8));

                string cfg = $"regT={regionTris.Count}/{work.TriangleCount} grp={chosenGroup} quick={useQuick} safe={safePreset} psi={prevSelfX} pf={prevFlip} len={targetLen:G3} 2nd={secondPass}";

                try {
                    RegionRemesher rr;
                    if (useQuick) {
                        var flags = prevFlip ? RegionRemesher.QuickRemeshFlags.PreventNormalFlips : RegionRemesher.QuickRemeshFlags.NoFlags;
                        rr = RegionRemesher.QuickRemesh(work, regionTris.ToArray(), targetLen, 0.5, 4, MeshProjectionTarget.Auto(input), flags);
                    } else {
                        rr = new RegionRemesher(work, regionTris.ToArray()) {
                            PreventSelfIntersections = prevSelfX,
                            PreventNormalFlips = prevFlip,
                            Progress = new ProgressCancel(() => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; })
                        };
                        if (safePreset) rr.ApplySafePreset();
                        rr.SetTargetEdgeLength(targetLen);
                        rr.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                        if (chosenGroup >= 0) rr.SetSubmeshGroupID(chosenGroup);
                        for (int p = 0; p < 4; ++p) {
                            rr.BasicRemeshPass();
                            if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; break; }
                        }
                        if (timedOut) {
                            log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                            continue;
                        }
                        bool ok = rr.BackPropropagate();
                        if (!ok) {
                            log.AddRefusalCounted("BackPropropagate=false", seed, $"{gc.Desc} {cfg}", refCounts);
                            continue;
                        }
                    }

                    if (sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    // Check side outputs: ReinsertSubToBaseMapV & CurrentBaseTriangles BY CONTENT!
                    string idErr = T3IndependentOracle.VerifyRegionIdMaps(rr);
                    if (!string.IsNullOrEmpty(idErr))
                        log.AddAnomaly("Step1:id-map:" + idErr.Substring(0, Math.Min(45, idErr.Length)), seed, $"{gc.Desc} {cfg} -> {idErr}");

                    CheckRegionOutput(log, seed, "Step1", input, work, gc, cfg, prevSelfX, chosenGroup >= 0, borderEdges);

                    // Second pass + second BackPropropagate on the SAME RegionRemesher!
                    if (secondPass) {
                        rr.SetTargetEdgeLength(targetLen * 0.85);
                        rr.BasicRemeshPass();
                        rr.BasicRemeshPass();
                        bool ok2 = rr.BackPropropagate();
                        if (!ok2) {
                            log.AddRefusalCounted("Step2:BackPropropagate=false", seed, $"{gc.Desc} {cfg}", refCounts);
                        } else {
                            string idErr2 = T3IndependentOracle.VerifyRegionIdMaps(rr);
                            if (!string.IsNullOrEmpty(idErr2))
                                log.AddAnomaly("Step2:id-map:" + idErr2.Substring(0, Math.Min(45, idErr2.Length)), seed, $"{gc.Desc} {cfg} -> {idErr2}");
                            CheckRegionOutput(log, seed, "Step2SameObj", input, work, gc, cfg, prevSelfX, chosenGroup >= 0, borderEdges);
                        }
                    }

                    if (gc.IsClosed && prevSelfX && work.TriangleCount >= 4 && work.TriangleCount <= 2000 && i % 4 == 0) {
                        string bErr = T3IndependentOracle.VerifyBooleanConsumable(work, $"RegRem_s{seed}");
                        if (!string.IsNullOrEmpty(bErr))
                            log.AddAnomaly("boolean-consumability", seed, $"{gc.Desc} {cfg} -> {bErr}");
                    }

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }

        static void CheckRegionOutput(CampaignLog log, int seed, string stage, DMesh3 input, DMesh3 work,
            T3RandomGenerator.GeneratedCase gc, string cfg, bool prevSelfX, bool checkGroups, List<Tuple<Vector3d, Vector3d>> borderEdges)
        {
            var exp = new T3IndependentOracle.MethodExpectation {
                MethodName = $"Region_{stage}_s{seed}",
                RequireClosedStaysClosed = true,
                RequireSameComponentCount = true,
                RequireSameBoundaryLoops = true,
                RequireSameEuler = true,
                RequireNoNewCrossings = prevSelfX,
                RequirePositiveComponentVolumes = true,
                ExactUnsplitEdges = borderEdges ?? new List<Tuple<Vector3d, Vector3d>>(),
                CheckGroupsByContent = checkGroups && gc.HasGroups,
                GroupBorderMargin = Math.Max(0.02 * gc.Scale, gc.ApproxEdgeLen * 0.5),
                CheckVertexColorsByContent = gc.HasColors,
                ColorTol = 0.25,
                CheckVertexUVsByContent = gc.HasUVs && !gc.HasUVSeam,
                UVTol = 0.25
            };
            var cr = T3IndependentOracle.Verify(input, work, exp);
            log.TrackUnboundedDist(seed, cr.ResToInMax, cr.InToResMax);
            if (!cr.Passed)
                log.AddAnomaly(stage + ":" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
        }

        // =========================================================================
        // 9. NaN / Inf / Extreme-number probe (ONE LINE PER METHOD — NOT findings!)
        // =========================================================================
        [Fact]
        public void Campaign_09_NonFiniteAndExtremeProbe_OneLinePerMethod()
        {
            Func<string, DMesh3> makeVariant = tag => {
                DMesh3 m = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 2);
                if (tag == "NaN") m.SetVertex(0, new Vector3d(double.NaN, 0, 0));
                else if (tag == "Inf") m.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0));
                else if (tag == "Huge1e150") MeshTransforms.Scale(m, 1e150);
                else if (tag == "Tiny1e-150") MeshTransforms.Scale(m, 1e-150);
                return m;
            };
            string[] tags = { "NaN", "Inf", "Huge1e150", "Tiny1e-150" };

            Func<DMesh3, string> summarizeMesh = m => {
                if (m == null) return "null";
                int nonFin = 0;
                foreach (int v in m.VertexIndices()) if (!m.GetVertex(v).IsFinite) nonFin++;
                return $"ok(tris={m.TriangleCount},nonFin={nonFin})";
            };

            Action<string, Func<DMesh3, string, string>> probe = (name, runner) => {
                var parts = new List<string>();
                foreach (string tag in tags) {
                    DMesh3 m = makeVariant(tag);
                    try {
                        parts.Add($"{tag}={runner(m, tag)}");
                    } catch (Exception ex) {
                        parts.Add($"{tag}=throws {ex.GetType().Name}({ex.Message.Split('\n')[0]})");
                    }
                }
                output.WriteLine($"[NONFINITE-PROBE] {name}: {string.Join(" | ", parts)}");
            };

            probe("Reducer", (m, tag) => {
                var r = new Reducer(m);
                r.ReduceToTriangleCount(12);
                return summarizeMesh(m);
            });
            probe("PartitionedReducer", (m, tag) => {
                var pr = new PartitionedReducer { MinTriangles = 10, MaxThreads = 2 };
                DMesh3 res = pr.Reduce(m, tag == "Huge1e150" ? 1e295 : (tag == "Tiny1e-150" ? 1e-305 : 1e-2));
                return summarizeMesh(res);
            });
            probe("Remesher", (m, tag) => {
                var r = new Remesher(m);
                r.SetTargetEdgeLength(tag == "Huge1e150" ? 0.5e150 : (tag == "Tiny1e-150" ? 0.5e-150 : 0.5));
                r.BasicRemeshPass();
                return summarizeMesh(m);
            });
            probe("RemesherPro", (m, tag) => {
                var r = new RemesherPro(m);
                r.SetTargetEdgeLength(tag == "Huge1e150" ? 0.5e150 : (tag == "Tiny1e-150" ? 0.5e-150 : 0.5));
                r.FastestRemesh(2);
                return summarizeMesh(m);
            });
            probe("CertifiedRemesher", (m, tag) => {
                var c = new CertifiedRemesher {
                    MaxBallRadius = tag == "Huge1e150" ? 0.5e150 : (tag == "Tiny1e-150" ? 0.5e-150 : 0.5),
                    MaxSamples = 500
                };
                c.Compute(m);
                return $"{c.Status}(err='{c.Error}',{summarizeMesh(c.Result)})";
            });
            probe("RemeshQualityPass", (m, tag) => {
                DMesh3 rref = new DMesh3(m);
                var qp = new RemeshQualityPass(m, rref) {
                    MaxDeviation = tag == "Huge1e150" ? 0.05e150 : (tag == "Tiny1e-150" ? 0.05e-150 : 0.05),
                    MaxPasses = 2
                };
                var qr = qp.Compute();
                return $"{qr.Status}(err='{qr.Error}',{summarizeMesh(m)})";
            });
            probe("GuardedRemesh", (m, tag) => {
                double el = tag == "Huge1e150" ? 0.5e150 : (tag == "Tiny1e-150" ? 0.5e-150 : 0.5);
                var st = GuardedRemesh.Remesh(m, el, out GuardedRemeshReport rep, 2, 30);
                return $"{st}(unch={rep.Unchanged},{summarizeMesh(m)})";
            });
            probe("RegionRemesher", (m, tag) => {
                int[] tris = m.TriangleIndices().Take(16).ToArray();
                var rr = new RegionRemesher(m, tris);
                rr.SetTargetEdgeLength(tag == "Huge1e150" ? 0.5e150 : (tag == "Tiny1e-150" ? 0.5e-150 : 0.5));
                rr.BasicRemeshPass();
                bool ok = rr.BackPropropagate();
                return $"bp={ok}({summarizeMesh(m)})";
            });
        }

        // =========================================================================
        // 10. Targeted Hard Stress Sweep (~240 extra cases):
        //     - RemeshQualityPass on guaranteed sliver/needle meshes (TargetMinAngle=40)
        //     - GuardedRemesh forcing GuardedRerun / GuardedRegionRerun / CollapsedParts redo
        //     - PartitionedReducer 100% partitioned + thread-count determinism (1 vs 4)
        //     - Reducer extreme option pairs (SetDeviationReference, Inline proj, FastCollapse+MaxDev,
        //       ReduceToVertexCount, strong reduction on multi-part/hollow/annulus/torus)
        //     - RegionRemesher edge cases (all-tris, boundary-touching, disconnected 2-patch, groups)
        //     - Remesher / RemesherPro sizing + constraint + attribute preservation
        // =========================================================================
        [Fact]
        public void Campaign_10_TargetedHardStress()
        {
            var log = new CampaignLog("Campaign_10_TargetedHardStress");
            var refCounts = new Dictionary<string, int>();

            // 10A. RemeshQualityPass on guaranteed sliver/needle shapes (40 seeds)
            for (int i = 0; i < 40; ++i) {
                int seed = 40100 + i;
                var rng = new Random(seed ^ 0x1122);
                var kind = (i % 4 == 0) ? T3RandomGenerator.ShapeKind.NeedleTriangleBox
                         : (i % 4 == 1) ? T3RandomGenerator.ShapeKind.ThinPlate
                         : (i % 4 == 2) ? T3RandomGenerator.ShapeKind.SharpWedgeBlade
                         : T3RandomGenerator.ShapeKind.OpenSheetGrid;
                var gc = T3RandomGenerator.Generate(seed, forceKind: kind);
                DMesh3 reference = gc.Mesh;
                DMesh3 work = new DMesh3(reference);
                log.TotalCases++;
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                bool twoSided = rng.NextDouble() < 0.6;
                bool prevSelfX = rng.NextDouble() < 0.85;
                bool mergeCreases = rng.NextDouble() < 0.5;
                bool pinCorners = rng.NextDouble() < 0.5;
                bool withCons = rng.NextDouble() < 0.35;
                double maxDev = gc.Diag * (0.004 + rng.NextDouble() * 0.04);
                double targetAng = 35.0 + rng.NextDouble() * 15.0; // force active improvement!
                string cfg = $"RQP maxD={maxDev:G3} 2s={twoSided} psi={prevSelfX} mrg={mergeCreases} pin={pinCorners} cons={withCons} targ={targetAng:F0}";

                try {
                    var preData = new T3IndependentOracle.TriMeshData(work, false);
                    var preTopo = T3IndependentOracle.AnalyzeTopology(work, preData);
                    int preXings = CountXings(preData);
                    var qp = new RemeshQualityPass(work, reference) {
                        MaxDeviation = maxDev,
                        TwoSided = twoSided,
                        PreventSelfIntersections = prevSelfX,
                        MergeCreases = mergeCreases,
                        PinCreaseCorners = pinCorners,
                        TargetMinAngleDegrees = targetAng,
                        MaxPasses = 8,
                        CancelF = () => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; }
                    };
                    var pinnedPos = new List<Vector3d>();
                    if (withCons && gc.PinnedCandidatePositions.Count > 0) {
                        var mc = new MeshConstraints();
                        if (!gc.IsClosed) MeshConstraintUtil.FixAllBoundaryEdges(mc, work);
                        else {
                            Vector3d tp = gc.PinnedCandidatePositions[0];
                            foreach (int v in work.VertexIndices())
                                if (work.GetVertex(v).DistanceSquared(tp) < 1e-18) {
                                    mc.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                                    pinnedPos.Add(tp);
                                    break;
                                }
                        }
                        qp.Constraints = mc;
                    }

                    var res = qp.Compute();
                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    CheckQualityPassResult(log, refCounts, seed, "10A_RQP", reference, work, preTopo.MinAngleDeg, reference.TriangleCount, preXings, gc, cfg, qp, res);
                    if (pinnedPos.Count > 0 && res.Status != RemeshQualityStatus.InvalidInput) {
                        var crPin = T3IndependentOracle.Verify(reference, work, new T3IndependentOracle.MethodExpectation {
                            MethodName = $"10A_RQP_Pin_s{seed}",
                            RequireNoNewCrossings = false, CheckNormalAgreement = false,
                            PinnedVertexPositions = pinnedPos
                        });
                        if (!crPin.Passed)
                            log.AddAnomaly("10A_RQP:pinned-moved", seed, $"{gc.Desc} {cfg} -> {crPin.Failure}");
                    }
                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("10A_RQP:exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            // 10B. GuardedRemesh hard triggers: thin walls, 2 close boxes, tiny secondary part with redoCollapsedParts (40 seeds)
            for (int i = 0; i < 40; ++i) {
                int seed = 40200 + i;
                var rng = new Random(seed ^ 0x2233);
                log.TotalCases++;
                var sw = Stopwatch.StartNew();

                DMesh3 input;
                string desc;
                int expectedComps;
                if (i % 3 == 0) {
                    // Big box + tiny box nearby (tests CollapsedParts & redoCollapsedParts!)
                    input = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), 3);
                    double smallSz = 0.15 + rng.NextDouble() * 0.35;
                    double gap = 0.04 + rng.NextDouble() * 0.25;
                    MeshEditor.Append(input, T3CheckerCalibrationTests.MakeSubdividedBox(
                        new Vector3d(4.0 + gap, 1.5, 1.5), new Vector3d(4.0 + gap + smallSz, 1.5 + smallSz, 1.5 + smallSz), 2));
                    expectedComps = 2;
                    desc = $"BigPlusTiny(small={smallSz:F2},gap={gap:F2})";
                } else if (i % 3 == 1) {
                    // Very thin hollow shell (wall = 3%..6%) -> forces GuardedRerun / GuardedRegionRerun!
                    var gc = T3RandomGenerator.Generate(seed, forceKind: T3RandomGenerator.ShapeKind.HollowThinShell, forceAttributes: false);
                    input = gc.Mesh;
                    expectedComps = 2;
                    desc = gc.Desc;
                } else {
                    // Very thin plate (aspect 25..40) with coarse target -> forces crossings on unguarded pass!
                    var gc = T3RandomGenerator.Generate(seed, forceKind: T3RandomGenerator.ShapeKind.ThinPlate, forceAttributes: (i % 2 == 0));
                    input = gc.Mesh;
                    expectedComps = 1;
                    desc = gc.Desc;
                }

                DMesh3 work = new DMesh3(input);
                double diag = input.CachedBounds.DiagonalLength;
                double targetLen = diag * (0.08 + rng.NextDouble() * 0.16);
                bool redo = (i % 2 == 0);
                bool useRemeshShortcut = (i % 4 == 0);
                string cfg = $"GR len={targetLen:G3} redo={redo} shortcut={useRemeshShortcut}";

                try {
                    GuardedRemeshStatus st;
                    GuardedRemeshReport rep;
                    if (useRemeshShortcut) {
                        st = GuardedRemesh.Remesh(work, targetLen, out rep, 6, 30.0);
                    } else {
                        st = GuardedRemesh.Run(work,
                            m => {
                                var r = new Remesher(m);
                                r.SetTargetEdgeLength(targetLen);
                                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                                r.SeparateSweeps = (i % 3 != 0);
                                r.KeepNarrowGaps = (i % 5 != 0);
                                return r;
                            },
                            r => { for (int p = 0; p < 6; ++p) r.BasicRemeshPass(); },
                            0, GuardedRemesh.DefaultMaxRerunWork, redo, out _, out rep);
                    }

                    if (sw.ElapsedMilliseconds > CaseTimeoutMs)
                        log.AddTimeout(seed, $"{desc} {cfg} st={st}", sw.ElapsedMilliseconds);

                    bool promisesClean = (st == GuardedRemeshStatus.Unguarded || st == GuardedRemeshStatus.GuardedRerun || st == GuardedRemeshStatus.GuardedRegionRerun);
                    log.AddRefusalCounted($"10B_GR:{st}(col={rep.CollapsedParts},redoR={rep.PartRedoRounds},loss={rep.Loss.SurfaceLost},inv={rep.InvertingPassesRejected})", seed, $"{desc} {cfg}", refCounts);

                    var postData = new T3IndependentOracle.TriMeshData(work, false);
                    var postTopo = T3IndependentOracle.AnalyzeTopology(work, postData);
                    if (promisesClean) {
                        int xings = CountXings(postData);
                        if (xings > 0)
                            log.AddAnomaly($"10B_GR:clean-has-crossings:{st}", seed, $"{desc} {cfg} xings={xings}");
                    }
                    if (!postTopo.IsClosedManifold)
                        log.AddAnomaly("10B_GR:closedness-lost", seed, $"{desc} {cfg} st={st} open={postTopo.OpenBoundaryEdges} nm={postTopo.NonManifoldEdges}");
                    if (postTopo.TotalSignedVolume <= 0)
                        log.AddAnomaly("10B_GR:total-vol-nonpositive", seed, $"{desc} {cfg} st={st} vol={postTopo.TotalSignedVolume:G5} loss={rep.Loss.SurfaceLost}");
                    if (postTopo.ComponentCount < expectedComps && rep.CollapsedParts == 0 && !rep.Loss.SurfaceLost)
                        log.AddAnomaly("10B_GR:silent-part-loss", seed, $"{desc} {cfg} st={st} comps={expectedComps}->{postTopo.ComponentCount}");
                    // Check if any individual part inverted volume sign
                    var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                        MethodName = $"10B_GR_s{seed}",
                        RequireClosedStaysClosed = true,
                        RequireSameComponentCount = false,
                        RequireSameBoundaryLoops = true,
                        RequireSameEuler = false,
                        RequireNoNewCrossings = promisesClean,
                        RequirePositiveComponentVolumes = true,
                        CheckNormalAgreement = false
                    });
                    if (!cr.Passed)
                        log.AddAnomaly($"10B_GR:{st}:" + ClassifyFailure(cr.Failure), seed, $"{desc} {cfg} -> {cr.Failure}");

                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("10B_GR:exception:" + ex.GetType().Name, seed, $"{desc} {cfg} -> {ex.Message}");
                }
            }

            // 10C. PartitionedReducer 100% forced partitioned + 1 vs 4 thread determinism (30 seeds)
            for (int i = 0; i < 30; ++i) {
                int seed = 40300 + i;
                var rng = new Random(seed ^ 0x3344);
                var gc = T3RandomGenerator.Generate(seed, forceAttributes: false);
                log.TotalCases++;
                var sw = Stopwatch.StartNew();
                double qErr = gc.Diag * gc.Diag * (1e-4 + rng.NextDouble() * 5e-2);
                double fa = rng.NextDouble() < 0.5 ? 30.0 : 0.0;
                string cfg = $"PR qErr={qErr:G3} fa={fa}";
                try {
                    var pr1 = new PartitionedReducer { MinTriangles = 24, MaxThreads = 1, Configure = r => { r.FeatureAngle = fa; } };
                    var pr4 = new PartitionedReducer { MinTriangles = 24, MaxThreads = 4, Configure = r => { r.FeatureAngle = fa; } };
                    DMesh3 r1 = pr1.Reduce(gc.Mesh, qErr);
                    DMesh3 r4 = pr4.Reduce(gc.Mesh, qErr);
                    if (sw.ElapsedMilliseconds > CaseTimeoutMs)
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);

                    if (pr1.UsedPartition != pr4.UsedPartition || r1.TriangleCount != r4.TriangleCount || r1.VertexCount != r4.VertexCount || MeshMaxCoordinateDiff(r1, r4) > 0)
                        log.AddAnomaly("10C_PR:thread-nondeterminism", seed, $"{gc.Desc} {cfg} up={pr1.UsedPartition}/{pr4.UsedPartition} t={r1.TriangleCount}/{r4.TriangleCount} diff={MeshMaxCoordinateDiff(r1, r4):G4}");

                    if (gc.IsClosed) {
                        var cr = T3IndependentOracle.Verify(gc.Mesh, r4, new T3IndependentOracle.MethodExpectation {
                            MethodName = $"10C_PR_s{seed}",
                            RequireClosedStaysClosed = true,
                            RequireSameComponentCount = true,
                            RequireSameBoundaryLoops = true,
                            RequireSameEuler = true,
                            RequireNoNewCrossings = true,
                            RequirePositiveComponentVolumes = true,
                            CheckNormalAgreement = false
                        });
                        if (!cr.Passed)
                            log.AddAnomaly($"10C_PR(up={pr4.UsedPartition}):" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
                    }
                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("10C_PR:exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            // 10D. Reducer hard option pairs: FastCollapsePass + MaxDeviation + MaxDeviationTwoSided + SetDeviationReference + Inline projection + ReduceToVertexCount (40 seeds)
            for (int i = 0; i < 40; ++i) {
                int seed = 40400 + i;
                var rng = new Random(seed ^ 0x4455);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;
                var sw = Stopwatch.StartNew();
                bool timedOut = false;

                bool twoSided = rng.NextDouble() < 0.6;
                bool fastPass = rng.NextDouble() < 0.6;
                bool fastFallback = fastPass && rng.NextDouble() < 0.5;
                bool inlineProj = rng.NextDouble() < 0.5;
                bool useDevRef = rng.NextDouble() < 0.4;
                bool minQuadric = rng.NextDouble() < 0.7;
                bool vtxTarget = rng.NextDouble() < 0.4;
                double maxDev = gc.Diag * (0.005 + rng.NextDouble() * 0.025);
                string cfg = $"Red maxD={maxDev:G3} 2s={twoSided} fast={fastPass}/{fastFallback} inline={inlineProj} devRef={useDevRef} minQ={minQuadric} vtxT={vtxTarget}";

                try {
                    DMesh3 input = gc.Mesh;
                    DMesh3 work = new DMesh3(input);
                    var r = new Reducer(work) {
                        MaxDeviation = maxDev,
                        MaxDeviationTwoSided = twoSided,
                        FastCollapseEndpointFallback = fastFallback,
                        PreventSelfIntersections = true,
                        PreventFoldOver = true,
                        MinimizeQuadricPositionError = minQuadric,
                        ProjectionMode = inlineProj ? Reducer.TargetProjectionMode.Inline : Reducer.TargetProjectionMode.AfterRefinement,
                        Progress = new ProgressCancel(() => { if (sw.ElapsedMilliseconds > CaseTimeoutMs) { timedOut = true; return true; } return false; })
                    };
                    if (inlineProj) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    if (useDevRef) r.SetDeviationReference(new DMesh3(input));
                    if (fastPass) r.FastCollapsePass(gc.ApproxEdgeLen * 0.9, 2, gc.IsClosed);
                    if (vtxTarget) r.ReduceToVertexCount(Math.Max(4, input.VertexCount / 5));
                    else r.ReduceToTriangleCount(Math.Max(4, input.TriangleCount / 6));

                    if (timedOut || sw.ElapsedMilliseconds > CaseTimeoutMs) {
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);
                        continue;
                    }

                    var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                        MethodName = $"10D_Red_s{seed}",
                        MaxResToIn = maxDev,
                        MaxInToRes = twoSided ? maxDev : double.PositiveInfinity,
                        RequireClosedStaysClosed = true,
                        RequireSameComponentCount = true,
                        RequireSameBoundaryLoops = true,
                        RequireSameEuler = true,
                        RequireNoNewCrossings = true,
                        RequirePositiveComponentVolumes = true,
                        CheckNormalAgreement = false
                    });
                    if (!cr.Passed)
                        log.AddAnomaly("10D_Red:" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly("10D_Red:exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            // 10E. RegionRemesher edge cases: all-tris, open-boundary-touching, disconnected 2-patch, group borders (30 seeds)
            for (int i = 0; i < 30; ++i) {
                int seed = 40500 + i;
                var rng = new Random(seed ^ 0x5566);
                var gc = T3RandomGenerator.Generate(seed);
                log.TotalCases++;
                var sw = Stopwatch.StartNew();

                DMesh3 input = gc.Mesh;
                DMesh3 work = new DMesh3(input);
                int subMode = i % 3; // 0=all tris, 1=disconnected 2 small patches, 2=boundary-touching half
                var reg = new List<int>();
                var allTris = work.TriangleIndices().ToList();
                if (subMode == 0) {
                    reg.AddRange(allTris);
                } else if (subMode == 1) {
                    // 2 disjoint 1-ring patches around opposite extremal vertices
                    int vMin = -1, vMax = -1; double mn = double.PositiveInfinity, mx = double.NegativeInfinity;
                    foreach (int v in work.VertexIndices()) {
                        double x = work.GetVertex(v).x;
                        if (x < mn) { mn = x; vMin = v; }
                        if (x > mx) { mx = x; vMax = v; }
                    }
                    var rset = new HashSet<int>();
                    if (vMin >= 0) foreach (int t in work.VtxTrianglesItr(vMin)) rset.Add(t);
                    if (vMax >= 0) foreach (int t in work.VtxTrianglesItr(vMax)) rset.Add(t);
                    if (rset.Count < work.TriangleCount - 2) reg.AddRange(rset);
                    else reg.AddRange(allTris.Take(Math.Max(4, allTris.Count / 3)));
                } else {
                    foreach (int t in allTris)
                        if (work.GetTriCentroid(t).y <= 0.5 * (gc.BoundsMin.y + gc.BoundsMax.y)) reg.Add(t);
                    if (reg.Count < 4) reg.AddRange(allTris.Take(Math.Max(4, allTris.Count / 2)));
                }

                string cfg = $"Reg subMode={subMode} regT={reg.Count}/{work.TriangleCount}";
                try {
                    var rr = new RegionRemesher(work, reg.ToArray());
                    rr.SetTargetEdgeLength(Math.Max(gc.Diag * 0.06, gc.ApproxEdgeLen * 0.85));
                    rr.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    rr.ApplySafePreset();
                    rr.PreventNormalFlips = true;
                    for (int p = 0; p < 4; ++p) rr.BasicRemeshPass();
                    bool ok = rr.BackPropropagate();
                    if (sw.ElapsedMilliseconds > CaseTimeoutMs)
                        log.AddTimeout(seed, $"{gc.Desc} {cfg}", sw.ElapsedMilliseconds);

                    if (!ok) {
                        log.AddRefusalCounted($"10E_Reg:BackPropropagate=false(subMode={subMode})", seed, $"{gc.Desc} {cfg}", refCounts);
                    } else {
                        string idErr = T3IndependentOracle.VerifyRegionIdMaps(rr);
                        if (!string.IsNullOrEmpty(idErr))
                            log.AddAnomaly($"10E_Reg(sm={subMode}):id-map", seed, $"{gc.Desc} {cfg} -> {idErr}");
                        var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                            MethodName = $"10E_Reg_s{seed}",
                            RequireClosedStaysClosed = true,
                            RequireSameComponentCount = true,
                            RequireSameBoundaryLoops = true,
                            RequireSameEuler = true,
                            RequireNoNewCrossings = true,
                            RequirePositiveComponentVolumes = true,
                            CheckNormalAgreement = false
                        });
                        if (!cr.Passed)
                            log.AddAnomaly($"10E_Reg(sm={subMode}):" + ClassifyFailure(cr.Failure), seed, $"{gc.Desc} {cfg} -> {cr.Failure}");
                    }
                    log.Succeeded++;
                } catch (Exception ex) {
                    log.Exceptions++;
                    log.AddAnomaly($"10E_Reg(sm={subMode}):exception:" + ex.GetType().Name, seed, $"{gc.Desc} {cfg} -> {ex.Message}");
                }
            }

            log.Dump(output, refCounts);
        }
    }
}
