using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Size control of the tet meshing (docs/design/TET_MESHING.md 17.12, stage P3, target T7): a uniform target edge length, a user size
    /// function and an automatic one graded with the distance to the boundary, as an extra bad-tet criterion of the refinement. Interior only:
    /// the boundary keeps the wrap's spacing. Every run has its own call budget as CancelF.
    /// </summary>
    public class TetMeshSizeControlTests : IClassFixture<TetMeshSizeControlTests.CustomFloorFixture>
    {
        // Shared immutable reference runs (default-floor, plain baselines, and Similarity.All() identity baselines) computed once per class (#1928).
        public sealed class CustomFloorFixture
        {
            public readonly DMesh3 Box;
            public readonly double H;
            public readonly MeshTetrahedralization DefFloor;
            readonly ConcurrentDictionary<string, Lazy<MeshTetrahedralization>> cached = new ConcurrentDictionary<string, Lazy<MeshTetrahedralization>>();

            public CustomFloorFixture()
            {
                Box = TetMeshingStage2Tests.Input("box");
                H = Diagonal(Box) / 40.0;
                DefFloor = new MeshTetrahedralization(Box) { MaxVolumeError = 0, RequireSameTopology = false,
                    RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                    BoundaryFollowsSize = true, TargetEdgeLength = H, MinSizeFactor = 0.25
                };
                Assert.True(Go(DefFloor)); AssertGood(DefFloor);
            }

            MeshTetrahedralization Get(string key, Func<MeshTetrahedralization> build) =>
                cached.GetOrAdd(key, _ => new Lazy<MeshTetrahedralization>(() => {
                    MeshTetrahedralization tm = build();
                    Assert.True(Go(tm)); AssertGood(tm);
                    return tm;
                })).Value;

            public MeshTetrahedralization Plain(string shape) => Get("plain:" + shape, () => Make(shape));

            public MeshTetrahedralization SphereAt(double hFactor) => Get("sphere_h:" + BitConverter.DoubleToInt64Bits(hFactor), () => {
                double h = hFactor * Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
                MeshTetrahedralization tm = Make("sphere");
                tm.TargetEdgeLength = h;
                return tm;
            });

            public MeshTetrahedralization Box4Clamped(double hmin) => Get("box4_clamp:" + BitConverter.DoubleToInt64Bits(hmin), () => {
                MeshTetrahedralization u = Make("box", 4);
                u.TargetEdgeLength = hmin;
                return u;
            });

            public MeshTetrahedralization SimSizes => Get("sim:sizes", () => {
                DMesh3 input = TetMeshingStage2Tests.Input("sphere");
                double h = Diagonal(input) / 12;
                Func<Vector3d, double> f = p => h * (1 + 0.5 * p.Length);
                return new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, TargetEdgeLength = 1.5 * h, GradingFactor = 0.5, SizeFunction = f };
            });

            public MeshTetrahedralization SimCurvSphere => Get("sim:curv_sphere", () =>
                new MeshTetrahedralization(TetMeshingStage2Tests.Input("sphere")) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.25 });

            public MeshTetrahedralization SimCurvTorus => Get("sim:curv_torus", () =>
                new MeshTetrahedralization(TetMeshingStage2Tests.Input("torus thin")) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.4 });

            public MeshTetrahedralization SimTargetSphere => Get("sim:target_sphere", () =>
                new MeshTetrahedralization(TetMeshingStage2Tests.Input("sphere")) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 3000 });

            public MeshTetrahedralization SimTargetTorus => Get("sim:target_torus", () =>
                new MeshTetrahedralization(StandardTorus()) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 });

            public MeshTetrahedralization SimTargetRetrySoup => Get("sim:target_retry_soup", () =>
                new MeshTetrahedralization(SparseSoup()) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 });

            public MeshTetrahedralization SimBoundaryCurv => Get("sim:boundary_curv", () =>
                new MeshTetrahedralization(TetMeshingStage2Tests.Input("sphere")) { MaxVolumeError = 0, RequireSameTopology = false,
                    RelativeAlpha = 10, RescuePasses = 0, Improve = false, CurvatureSizingFactor = 0.25, MinSizeFactor = 0.15, BoundaryFollowsSize = true
                });
        }

        readonly CustomFloorFixture customFloor;
        public TetMeshSizeControlTests(CustomFloorFixture customFloor) { this.customFloor = customFloor; }
        static double Diagonal(DMesh3 m) => m.GetBounds().DiagonalLength;

        static MeshTetrahedralization Make(string shape, double alpha = 12)
            => new MeshTetrahedralization(TetMeshingStage2Tests.Input(shape)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = alpha, RescuePasses = 0 };

        static bool Go(MeshTetrahedralization tm) => Go(tm, out _);

        // a call budget as CancelF, not a stopwatch (CallBudget: the verdict does not depend on the load of the runner)
        static bool Go(MeshTetrahedralization tm, out long calls)
        {
            var budget = new CallBudget(CallBudget.Standard);
            tm.CancelF = budget.Exceeded;
            bool ok = tm.Compute();
            calls = budget.Calls;
            return ok;
        }

        static void AssertGood(MeshTetrahedralization tm)
        {
            Assert.NotNull(tm.Result);
            Assert.Null(TetMeshQuality.NotValidReason(tm.Result));
            Assert.Null(TetOracle.Check(tm.Result, null));
        }

        static double MeanEdge(TetMesh3 t, Func<Vector3d, bool> where)
        {
            double sum = 0; int n = 0;
            foreach (Index4i q in t.Tets) {
                Vector3d a = t.Vertices[q.a], b = t.Vertices[q.b], c = t.Vertices[q.c], d = t.Vertices[q.d];
                if (!where((a + b + c + d) * 0.25)) continue;
                sum += a.Distance(b) + a.Distance(c) + a.Distance(d) + b.Distance(c) + b.Distance(d) + c.Distance(d); n += 6;
            }
            return n == 0 ? 0 : sum / n;
        }

        // ---- no size set: nothing changes (the fingerprints are pinned in TetRefinementWorkBoundTests; here the "off" values of every option)
        [Theory]
        [InlineData("box"), InlineData("sphere")]
        public void OffValuesOfEveryOption_GiveTheDefaultResultBitForBit(string shape)
        {
            MeshTetrahedralization a = customFloor.Plain(shape);
            MeshTetrahedralization b = Make(shape);
            b.TargetEdgeLength = double.NaN; b.GradingFactor = -1; b.SizeFunction = null; b.MinSizeFactor = 5;
            Assert.True(Go(b));
            MeshTetrahedralization c = Make(shape);
            c.TargetEdgeLength = double.PositiveInfinity; c.GradingFactor = double.NaN;
            Assert.True(Go(c));
            ulong f = TetRefinementWorkBoundTests.Fingerprint(a);
            Assert.Equal(f, TetRefinementWorkBoundTests.Fingerprint(b));
            Assert.Equal(f, TetRefinementWorkBoundTests.Fingerprint(c));
            Assert.DoesNotContain(a.Counts.Keys, k => k.StartsWith("size_", StringComparison.Ordinal));
        }

        // ---- T7: tet count within a factor 2 of volume / (0.12 h^3), uniform h; the dihedral floor and the targets report hold
        [Theory]
        [InlineData("box", 0.5), InlineData("box", 0.35), InlineData("sphere", 0.5), InlineData("sphere", 0.35)]
        // h below the boundary spacing (alpha): coarser sizes are met by the wrap's own tets, which a size cannot coarsen (17.12)
        public void UniformSize_TetCountIsWithinAFactorTwoOfTheVolumeEstimate(string shape, double hOverAlpha)
        {
            DMesh3 input = TetMeshingStage2Tests.Input(shape);
            double h = hOverAlpha * Diagonal(input) / 12, volume = Invariance.Volume(input);
            MeshTetrahedralization tm;
            if (shape == "sphere" && hOverAlpha == 0.5) {
                tm = customFloor.SphereAt(0.5);
            } else {
                tm = Make(shape);
                tm.TargetEdgeLength = h;
                Assert.True(Go(tm));
                AssertGood(tm);
            }
            double expected = volume / (0.12 * h * h * h);
            double count = tm.Result.Tets.Count;
            Assert.InRange(count, expected / 2, expected * 2);
            Assert.True(tm.Targets.MinDihedralMet, "worst dihedral " + tm.Targets.WorstMinDihedral);
            Assert.Equal(0, Clamped(tm));
            // a finer h gives more tets than the run without a size
            MeshTetrahedralization plain = customFloor.Plain(shape);
            Assert.True(count > plain.Result.Tets.Count);
        }

        [Fact]
        public void UniformSize_FinerSizeGivesMoreTets_AndTheMeanEdgeFollowsH()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            double alpha = Diagonal(input) / 12;
            int last = 0; double lastEdge = double.MaxValue;
            foreach (double f in new[] { 2.0, 1.0, 0.5 }) {
                MeshTetrahedralization tm;
                if (f == 1.0 || f == 0.5) {
                    tm = customFloor.SphereAt(f);
                } else {
                    tm = Make("sphere"); tm.TargetEdgeLength = f * alpha;
                    Assert.True(Go(tm)); AssertGood(tm);
                }
                Assert.True(tm.Result.Tets.Count > last); last = tm.Result.Tets.Count;
                double e = MeanEdge(tm.Result, p => p.Length < 0.6);          // the core, away from the surface's own spacing
                Assert.True(e < lastEdge); lastEdge = e;
                Assert.InRange(e, 0.6 * f * alpha, 1.3 * f * alpha);
            }
        }

        // ---- automatic grading
        [Fact]
        public void Grading_CountsAreMonotoneInTheFactor_AndTheSizeGrowsWithTheDistance()
        {
            var counts = new List<int>();
            MeshTetrahedralization fine = null;
            foreach (double g in new[] { 0.25, 0.5, 1.0, 2.0 }) {
                MeshTetrahedralization tm = Make("sphere");
                tm.GradingFactor = g;
                Assert.True(Go(tm)); AssertGood(tm);
                Assert.True(tm.Targets.MinDihedralMet);
                counts.Add(tm.Result.Tets.Count);
                if (g == 0.25) fine = tm;
            }
            for (int i = 1; i < counts.Count; ++i) Assert.True(counts[i] <= counts[i - 1], string.Join(", ", counts));
            Assert.True(counts[0] > counts[counts.Count - 1], string.Join(", ", counts));
            // the tets grow towards the core
            double core = MeanEdge(fine.Result, p => p.Length < 0.35), shell = MeanEdge(fine.Result, p => p.Length > 0.8);
            Assert.True(core > 1.4 * shell, core + " vs " + shell);
        }

        // ---- user function
        [Fact]
        public void UserFunction_ConstantEqualsTheUniformSize_BitForBit_AndAGradientIsFollowed()
        {
            double h = Diagonal(TetMeshingStage2Tests.Input("box")) / 12;
            MeshTetrahedralization uni = Make("box"); uni.TargetEdgeLength = h; Assert.True(Go(uni));
            MeshTetrahedralization fn = Make("box"); fn.SizeFunction = p => h; Assert.True(Go(fn));
            Assert.Equal(uni.Result.Vertices, fn.Result.Vertices); Assert.Equal(uni.Result.Tets, fn.Result.Tets);
            Assert.Equal(uni.Counts, fn.Counts);

            // fine for x < 0, coarse for x > 0 (box [-0.5, 0.5]^3 or alike)
            MeshTetrahedralization g = Make("box"); g.SizeFunction = p => p.x < 0 ? 0.5 * h : 2 * h;
            Assert.True(Go(g)); AssertGood(g);
            double left = MeanEdge(g.Result, p => p.x < -0.15), right = MeanEdge(g.Result, p => p.x > 0.15);
            Assert.True(left < 0.7 * right, left + " vs " + right);
        }

        [Fact]
        public void SeveralSizes_TheSmallestWins()
        {
            double h = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization a = customFloor.SphereAt(1.0);
            MeshTetrahedralization b = Make("sphere"); b.TargetEdgeLength = h; b.SizeFunction = p => 3 * h; Assert.True(Go(b));
            Assert.Equal(a.Result.Tets, b.Result.Tets);
            MeshTetrahedralization c = Make("sphere"); c.TargetEdgeLength = 3 * h; c.SizeFunction = p => h; Assert.True(Go(c));
            Assert.Equal(a.Result.Tets, c.Result.Tets);
        }

        // ---- clamp and termination with any size function
        public static IEnumerable<object[]> Adversarial() => new[] {
            new object[] { "zero" }, new object[] { "negative" }, new object[] { "nan" }, new object[] { "minus infinity" }, new object[] { "plus infinity" },
            new object[] { "denormal" }, new object[] { "tiny" }, new object[] { "mixed" } };

        static Func<Vector3d, double> Function(string kind)
        {
            switch (kind) {
                case "zero": return p => 0;
                case "negative": return p => -1;
                case "nan": return p => double.NaN;
                case "minus infinity": return p => double.NegativeInfinity;
                case "plus infinity": return p => double.PositiveInfinity;
                case "denormal": return p => double.Epsilon;
                case "tiny": return p => 1e-9;
                default: return p => Math.Sin(40 * p.x) > 0.3 ? double.NaN : Math.Sin(40 * p.y) > 0 ? 1e-12 : 0.2;     // oscillating, partly invalid
            }
        }

        static long Clamped(MeshTetrahedralization tm) => tm.Counts.TryGetValue("size_clamped_tets", out long n) ? n : 0;

        [Theory]
        [InlineData("zero"), InlineData("negative"), InlineData("nan"), InlineData("minus infinity"), InlineData("plus infinity")]
        public void InvalidSizeFunction_MeansNoSizeHere_DefaultOutputBitForBit_AndIsCounted(string kind)
        {
            MeshTetrahedralization plain = customFloor.Plain("box");
            MeshTetrahedralization tm = Make("box");                    // the default alpha of these tests, not a coarse one: no run of minutes
            tm.SizeFunction = Function(kind);
            Assert.True(Go(tm, out long calls), tm.Status.ToString());
            Assert.True(calls < 100000, calls + " calls of CancelF");               // the work of the default run (about 20k), not of a size run
            Assert.Equal(TetRefinementWorkBoundTests.Fingerprint(plain), TetRefinementWorkBoundTests.Fingerprint(tm));    // vertices, tets, boundary, counts
            Assert.Equal(plain.Result.Tets, tm.Result.Tets);
            Assert.True(tm.InvalidSizeSamples > 0);
            Assert.True(tm.InvalidSizeSamples >= 0.9 * plain.Counts["tet_splits"]);
            Assert.Equal(0, plain.InvalidSizeSamples);
            Assert.Equal(0, Clamped(tm));
            if (kind == "nan" || kind == "neg") {
                // the counter is reset by the next Compute
                tm.SizeFunction = null; Assert.True(Go(tm));
                Assert.Equal(0, tm.InvalidSizeSamples);
            }
        }

        [Fact]
        public void InvalidSizeFunction_NextToAValidSource_LeavesThatSourceInForce()
        {
            double h = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization a = customFloor.SphereAt(1.0);
            MeshTetrahedralization b = Make("sphere"); b.TargetEdgeLength = h; b.SizeFunction = p => double.NaN; Assert.True(Go(b));
            Assert.Equal(a.Result.Tets, b.Result.Tets);
            Assert.True(b.InvalidSizeSamples > 0); Assert.Equal(0, a.InvalidSizeSamples);
        }

        [Theory]
        [InlineData("denormal"), InlineData("tiny"), InlineData("mixed")]
        public void TinyValidSizes_AreClamped_Terminate_AndAreCounted(string kind)
        {
            MeshTetrahedralization tm = Make("box", 4);
            tm.SizeFunction = Function(kind);
            Assert.True(Go(tm, out long calls), tm.Status.ToString());
            Assert.True(calls < 150000, calls + " calls of CancelF");                 // the clamp bounds the work (about 12k here), not a run of minutes
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.True(Clamped(tm) > 0);
            double hmin = tm.MinSizeFactor * tm.UsedAlpha;
            Assert.True(tm.Result.Tets.Count < 3 * Invariance.Volume(tm.Mesh) / (0.12 * hmin * hmin * hmin), tm.Result.Tets.Count + " tets");
            if (kind != "mixed") {
                MeshTetrahedralization u = customFloor.Box4Clamped(hmin);
                Assert.Equal(u.Result.Tets, tm.Result.Tets);                   // the same as asking for the clamp itself
                Assert.True(Clamped(tm) > 0.9 * tm.Counts["tet_splits"]);
                Assert.Equal(0, tm.InvalidSizeSamples);
            } else Assert.True(tm.InvalidSizeSamples > 0);                      // the NaN part
        }

        // Guide claim: meshing-2d-and-tet#tet
        [Fact]
        public void SizeBelowTheClamp_IsClampedAndReported_NotAnError_AndTheWorkBoundDoesNotCutIt()
        {
            double alpha = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization tm = Make("sphere");
            tm.Improve = false;                                                    // the count is of the refinement's tets, before stage 2
            tm.TargetEdgeLength = 0.05 * alpha;                                    // far below the boundary spacing
            Assert.True(Go(tm)); AssertGood(tm);
            Assert.Equal(tm.Result.Tets.Count, tm.Counts["size_clamped_tets"]);   // every tet had its size clamped
            // the size makes the trials follow the volume: far more than the bound for the wrap's own vertices, and not cut
            Assert.False(tm.Counts.ContainsKey("work_limit_reached"));
            Assert.True(tm.Counts["trial_insertions"] > 48 * tm.Wrap.Triangulation.VertexCount + 2000, tm.Counts["trial_insertions"] + " trials");
        }

        [Fact]
        public void MinSizeFactor_IsTheClamp()
        {
            MeshTetrahedralization tm = Make("sphere", 6);
            tm.TargetEdgeLength = 1e-3; tm.MinSizeFactor = 0.5;
            Assert.True(Go(tm));
            MeshTetrahedralization u = Make("sphere", 6); u.TargetEdgeLength = 0.5 * tm.UsedAlpha; Assert.True(Go(u));
            Assert.Equal(u.Result.Tets, tm.Result.Tets);
            Assert.Equal(0, Clamped(u)); Assert.True(Clamped(tm) > 0);
        }

        [Fact]
        public void TooManyPoints_StopsAtMaxSteinerPoints_Valid()
        {
            MeshTetrahedralization tm = Make("box", 4);
            tm.SizeFunction = p => 1e-9; tm.MinSizeFactor = 1e-3; tm.MaxSteinerPoints = 3000;
            Assert.True(!Go(tm) && tm.Status == MeshTetrahedralization.TetStatus.PointLimitReached);
            AssertGood(tm);
            Assert.Equal(3000, tm.Counts["tet_splits"]);
        }

        [Fact]
        public void MaxCircumradiusWithASize_BothApply()
        {
            double h = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization a = customFloor.SphereAt(1.0);
            MeshTetrahedralization b = Make("sphere"); b.TargetEdgeLength = h; b.MaxCircumradius = 0.3 * h; Assert.True(Go(b)); AssertGood(b);
            Assert.True(b.Result.Tets.Count > a.Result.Tets.Count);
            Assert.False(b.Counts.ContainsKey("work_limit_reached"));
        }

        // a tet that is only too large is never peeled away (peeling is for slivers): with no shape criterion left, nothing is even tried
        [Theory]
        [InlineData("box", 16, 0.5), InlineData("torus thin", 16, 0.5)]
        public void TetsThatAreOnlyTooLarge_AreNotPeeled(string shape, double alpha, double hOverAlpha)
        {
            MeshTetrahedralization tm = Make(shape, alpha);
            tm.MaxRadiusEdgeRatio = 1e9; tm.SliverDihedralDegrees = 0; tm.Improve = false;
            tm.TargetEdgeLength = hOverAlpha * Diagonal(tm.Mesh) / alpha;
            Assert.True(Go(tm)); AssertGood(tm);
            Assert.True(tm.Counts["unrefined_bad_tets"] > 0);                       // the large tets at the surface stay
            Assert.Equal(0, tm.Counts["peeled"] + tm.Counts["peeled_in_sweep"] + tm.Counts["peel_refused_input"] + tm.Counts["peel_refused_edge"]);
        }

        [Fact]
        public void SizeAndAShapeRunaway_TheWorkBoundStillStopsIt()
        {
            // radius-edge 1.0 does not end on the sphere (17.10); a size on top must not hide the shape trials from the bound
            double alpha = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization tm = Make("sphere"); tm.MaxRadiusEdgeRatio = 1.0; tm.TargetEdgeLength = alpha;
            Go(tm);
            Assert.Equal(MeshTetrahedralization.TetStatus.PointLimitReached, tm.Status);
            Assert.Equal(1, tm.Counts["work_limit_reached"]);
            AssertGood(tm);
        }

        // ---- reuse, determinism, similarity
        [Fact]
        public void Reuse_ComputingTwiceOnOneInstance_GivesTheSameResult()
        {
            MeshTetrahedralization tm = Make("sphere"); tm.GradingFactor = 0.5; tm.SizeFunction = p => 0.5 + p.Length;
            Assert.True(Go(tm));
            List<Vector3d> v = tm.Result.Vertices.ToList(); List<Index4i> t = tm.Result.Tets.ToList();
            var counts = new Dictionary<string, long>(tm.Counts);
            Assert.True(Go(tm));
            Assert.Equal(v, tm.Result.Vertices); Assert.Equal(t, tm.Result.Tets); Assert.Equal(counts, tm.Counts);
            // switching the size off on the same instance leaves nothing behind
            tm.GradingFactor = 0; tm.SizeFunction = null; Assert.True(Go(tm));
            Assert.DoesNotContain(tm.Counts.Keys, k => k.StartsWith("size_", StringComparison.Ordinal));
        }

        [Fact]
        public void EveryMaxThreads_GivesTheSameSizedResult()
        {
            MeshTetrahedralization serial = Make("box"); serial.MaxThreads = 1; serial.GradingFactor = 0.5; Assert.True(Go(serial));
            foreach (int threads in new[] { 0, 2, 4 }) {
                MeshTetrahedralization tm = Make("box"); tm.MaxThreads = threads; tm.GradingFactor = 0.5; Assert.True(Go(tm));
                Assert.Equal(serial.Result.Vertices, tm.Result.Vertices); Assert.Equal(serial.Result.Tets, tm.Result.Tets); Assert.Equal(serial.Counts, tm.Counts);
            }
            // repeated runs
            MeshTetrahedralization again = Make("box"); again.MaxThreads = 1; again.GradingFactor = 0.5; Assert.True(Go(again));
            Assert.Equal(serial.Result.Tets, again.Result.Tets);
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Similarity_SizesScaleWithTheInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimSizes;
            if (s == Similarity.Identity) {
                Assert.True(a.Targets.MinDihedralMet);
                return;
            }
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            double h = Diagonal(input) / 12;
            Func<Vector3d, double> f = p => h * (1 + 0.5 * p.Length);
            // the same options in the transformed frame: the length scales, the function is the same function of the pulled-back point
            MeshTetrahedralization b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0,
                TargetEdgeLength = s.Scale * 1.5 * h, GradingFactor = 0.5, SizeFunction = p => s.Scale * f(s.Inverse(p)) };
            Assert.True(Go(b));
            AssertGood(b);
            Assert.True(b.Targets.MinDihedralMet);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }

        // ---- P3-B: CurvatureSizingFactor
        static DMesh3 FilletedBox(double r = 0.08, int arcSegs = 8)
        {
            var pts = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1 - r) };
            for (int k = 1; k < arcSegs; ++k) {
                double a = (Math.PI * 0.5) * k / arcSegs;
                pts.Add(new Vector2d(1 - r + r * Math.Cos(a), 1 - r + r * Math.Sin(a)));
            }
            pts.Add(new Vector2d(1 - r, 1));
            pts.Add(new Vector2d(0, 1));
            int n = pts.Count;
            var m = new DMesh3();
            int cBot = m.AppendVertex(new Vector3d(0.5, 0.5, 0));
            int cTop = m.AppendVertex(new Vector3d(0.5, 0.5, 1));
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 0));
                top[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static DMesh3 NoisySphere(double amplitude = 0.015)
        {
            DMesh3 m = new DMesh3(TetMeshingStage2Tests.Input("sphere"));
            foreach (int v in m.VertexIndices()) {
                uint h = (uint)v * 2654435761u;
                h ^= h >> 16; h *= 2246822519u; h ^= h >> 13;
                double s = ((h & 0xFFFF) / 32767.5) - 1.0;
                m.SetVertex(v, m.GetVertex(v) * (1.0 + amplitude * s));
            }
            return m;
        }

        [Fact]
        public void CurvatureSizingFactor_OffValues_GiveDefaultResultBitForBit()
        {
            MeshTetrahedralization a = customFloor.Plain("sphere");
            ulong f = TetRefinementWorkBoundTests.Fingerprint(a);
            foreach (double off in new[] { 0.0, -1.0, double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                MeshTetrahedralization b = Make("sphere");
                b.CurvatureSizingFactor = off;
                Assert.True(Go(b));
                Assert.Equal(f, TetRefinementWorkBoundTests.Fingerprint(b));
            }
            // off value combined with an active TargetEdgeLength leaves TargetEdgeLength untouched bit for bit
            double h = 0.5 * Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization refTarget = customFloor.SphereAt(0.5);
            MeshTetrahedralization withOff = Make("sphere"); withOff.TargetEdgeLength = h; withOff.CurvatureSizingFactor = double.NaN; Assert.True(Go(withOff));
            Assert.Equal(TetRefinementWorkBoundTests.Fingerprint(refTarget), TetRefinementWorkBoundTests.Fingerprint(withOff));
        }

        [Fact]
        public void CurvatureSizingFactor_SmoothSphere_IsAboutUniform_AndFinerGivesMoreTets()
        {
            MeshTetrahedralization coarse = Make("sphere");
            coarse.CurvatureSizingFactor = 0.3;
            Assert.True(Go(coarse)); AssertGood(coarse);
            Assert.True(coarse.Targets.MinDihedralMet);

            MeshTetrahedralization fine = Make("sphere");
            fine.CurvatureSizingFactor = 0.15;
            Assert.True(Go(fine)); AssertGood(fine);
            Assert.True(fine.Targets.MinDihedralMet);
            Assert.True(fine.Result.Tets.Count > 1.5 * coarse.Result.Tets.Count,
                fine.Result.Tets.Count + " vs " + coarse.Result.Tets.Count);

            // on a smooth sphere with constant curvature, the shell around r = 0.7..1.0 has uniform edge length
            double ePos = MeanEdge(fine.Result, p => p.Length > 0.7 && p.x > 0.3);
            double eNeg = MeanEdge(fine.Result, p => p.Length > 0.7 && p.x < -0.3);
            Assert.InRange(ePos / eNeg, 0.85, 1.15);
        }

        [Fact]
        public void CurvatureSizingFactor_FilletedBox_RefinesAtFillet_NotOnFlatFaces()
        {
            double r = 0.08;
            DMesh3 input = FilletedBox(r);
            Assert.True(input.IsClosed());
            MeshTetrahedralization plain = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0 };
            Assert.True(Go(plain)); AssertGood(plain);

            MeshTetrahedralization curv = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.4 };
            Assert.True(Go(curv)); AssertGood(curv);
            Assert.True(curv.Targets.MinDihedralMet);

            int CountInBand(TetMesh3 t, Func<Vector3d, bool> pred)
            {
                int n = 0;
                foreach (Index4i q in t.Tets) {
                    Vector3d c = (t.Vertices[q.a] + t.Vertices[q.b] + t.Vertices[q.c] + t.Vertices[q.d]) * 0.25;
                    if (pred(c)) n++;
                }
                return n;
            }
            bool NearFillet(Vector3d p) => Math.Sqrt((p.x - 1) * (p.x - 1) + (p.y - 1) * (p.y - 1)) < 3 * r;
            bool FarFlat(Vector3d p) => p.x < 0.4 && p.y < 0.4;

            int plainFillet = CountInBand(plain.Result, NearFillet), curvFillet = CountInBand(curv.Result, NearFillet);
            int plainFlat = CountInBand(plain.Result, FarFlat), curvFlat = CountInBand(curv.Result, FarFlat);
            Assert.True(curvFillet > 2 * plainFillet, curvFillet + " vs " + plainFillet);
            Assert.InRange(curvFlat, plainFlat, (int)(1.25 * plainFlat) + 5);
        }

        [Fact]
        public void CurvatureSizingFactor_NoisySphere_SmoothingKeepsCountBounded()
        {
            MeshTetrahedralization clean = Make("sphere"); clean.CurvatureSizingFactor = 0.2;
            Assert.True(Go(clean)); AssertGood(clean);

            MeshTetrahedralization noisy = new MeshTetrahedralization(NoisySphere()) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.2 };
            Assert.True(Go(noisy)); AssertGood(noisy);
            Assert.True(noisy.Targets.MinDihedralMet);
            // 1-round tensor smoothing keeps noisy count close to the clean sphere (measured 0.91x: 3385 vs 3724)
            double ratio = (double)noisy.Result.Tets.Count / clean.Result.Tets.Count;
            Assert.InRange(ratio, 0.75, 1.25);
        }

        [Fact]
        public void CurvatureSizingFactor_CombinesWithOtherSizeOptions_SmallestWins()
        {
            double h = Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization curvOnly = Make("sphere"); curvOnly.CurvatureSizingFactor = 0.4; Assert.True(Go(curvOnly));

            // a coarser TargetEdgeLength does not coarsen the curvature field
            MeshTetrahedralization withCoarse = Make("sphere");
            withCoarse.CurvatureSizingFactor = 0.4; withCoarse.TargetEdgeLength = 10 * h;
            Assert.True(Go(withCoarse));
            Assert.Equal(curvOnly.Result.Tets, withCoarse.Result.Tets);

            // a finer TargetEdgeLength refines beyond the curvature field
            MeshTetrahedralization withFine = Make("sphere");
            withFine.CurvatureSizingFactor = 0.4; withFine.TargetEdgeLength = 0.4 * h;
            Assert.True(Go(withFine)); AssertGood(withFine);
            Assert.True(withFine.Result.Tets.Count > curvOnly.Result.Tets.Count);

            // GradingFactor controls the interior slope of the curvature field on a filleted box
            DMesh3 fbox = FilletedBox(0.08);
            MeshTetrahedralization slowGrade = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.4, GradingFactor = 0.25 };
            MeshTetrahedralization fastGrade = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.4, GradingFactor = 2.0 };
            Assert.True(Go(slowGrade)); Assert.True(Go(fastGrade));
            AssertGood(slowGrade); AssertGood(fastGrade);
            Assert.True(slowGrade.Result.Tets.Count > fastGrade.Result.Tets.Count);
        }

        [Fact]
        public void CurvatureSizingFactor_TinyFactor_IsClampedByMinSizeFactor_AndWorkBoundDoesNotCutIt()
        {
            MeshTetrahedralization tm = Make("sphere", 6);
            tm.CurvatureSizingFactor = 1e-4;
            Assert.True(Go(tm, out long calls), tm.Status.ToString());
            Assert.True(calls < 250000, calls + " calls");
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.False(tm.Counts.ContainsKey("work_limit_reached"));

            // denormal factor whose cf / kmax underflows to 0 still clamps to MinSize (maximal refinement, not skipped)
            MeshTetrahedralization denormal = Make("sphere", 6);
            denormal.CurvatureSizingFactor = 1e-320;
            Assert.True(Go(denormal)); AssertGood(denormal);
            Assert.Equal(tm.Result.Tets, denormal.Result.Tets);

            MeshTetrahedralization coarserClamp = Make("sphere", 6);
            coarserClamp.CurvatureSizingFactor = 1e-4; coarserClamp.MinSizeFactor = 0.5;
            Assert.True(Go(coarserClamp)); AssertGood(coarserClamp);
            Assert.True(tm.Result.Tets.Count > coarserClamp.Result.Tets.Count);
        }

        [Fact]
        public void CurvatureSizingFactor_Reuse_OnOffOn_GivesSameResult()
        {
            MeshTetrahedralization plain = Make("sphere"); Assert.True(Go(plain));
            ulong plainFp = TetRefinementWorkBoundTests.Fingerprint(plain);

            MeshTetrahedralization tm = Make("sphere"); tm.CurvatureSizingFactor = 0.4;
            Assert.True(Go(tm)); AssertGood(tm);
            ulong onFp = TetRefinementWorkBoundTests.Fingerprint(tm);

            tm.CurvatureSizingFactor = 0;
            Assert.True(Go(tm));
            Assert.Equal(plainFp, TetRefinementWorkBoundTests.Fingerprint(tm));

            tm.CurvatureSizingFactor = 0.4;
            Assert.True(Go(tm));
            Assert.Equal(onFp, TetRefinementWorkBoundTests.Fingerprint(tm));
        }

        [Fact]
        public void CurvatureSizingFactor_Determinism_SerialEqualsParallel_AndRepeatedRuns()
        {
            DMesh3 fbox = FilletedBox(0.08);
            MeshTetrahedralization serial = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = 1, CurvatureSizingFactor = 0.4 };
            Assert.True(Go(serial)); AssertGood(serial);
            foreach (int threads in new[] { 0, 2, 4 }) {
                MeshTetrahedralization par = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = threads, CurvatureSizingFactor = 0.4 };
                Assert.True(Go(par));
                Assert.Equal(serial.Result.Vertices, par.Result.Vertices);
                Assert.Equal(serial.Result.Tets, par.Result.Tets);
                Assert.Equal(serial.Counts, par.Counts);
            }
            MeshTetrahedralization again = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = 1, CurvatureSizingFactor = 0.4 };
            Assert.True(Go(again));
            Assert.Equal(serial.Result.Tets, again.Result.Tets);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void CurvatureSizingFactor_Similarity_DimensionlessScalesWithInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimCurvSphere;
            if (s == Similarity.Identity) {
                Assert.True(a.Targets.MinDihedralMet);
                return;
            }
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            MeshTetrahedralization b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.25 };
            Assert.True(Go(b)); AssertGood(b);
            Assert.True(b.Targets.MinDihedralMet);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void CurvatureSizingFactor_Similarity_Torus_DimensionlessScalesWithInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimCurvTorus;
            if (s == Similarity.Identity)
                return;
            DMesh3 input = TetMeshingStage2Tests.Input("torus thin");
            MeshTetrahedralization b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.4 };
            Assert.True(Go(b)); AssertGood(b);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }

        // ---- P3-C: TargetTetCount
        static DMesh3 StandardTorus(int major = 32, int minor = 16, double R = 1.0, double r = 0.35)
        {
            var m = new DMesh3();
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                    m.AppendVertex(new Vector3d((R + r * Math.Cos(v)) * Math.Cos(u), (R + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int a = i * minor + j, b = ((i + 1) % major) * minor + j, c = ((i + 1) % major) * minor + (j + 1) % minor, d = i * minor + (j + 1) % minor;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                }
            return m;
        }

        [Fact]
        public void TargetTetCount_OffValues_GiveDefaultResultBitForBit()
        {
            MeshTetrahedralization a = customFloor.Plain("sphere");
            ulong f = TetRefinementWorkBoundTests.Fingerprint(a);
            foreach (int off in new[] { 0, -1, int.MinValue }) {
                MeshTetrahedralization b = Make("sphere");
                b.TargetTetCount = off;
                Assert.True(Go(b));
                Assert.Equal(f, TetRefinementWorkBoundTests.Fingerprint(b));
                Assert.DoesNotContain(b.Counts.Keys, k => k.StartsWith("target_tet_count_", StringComparison.Ordinal));
            }
            double h = 0.5 * Diagonal(TetMeshingStage2Tests.Input("sphere")) / 12;
            MeshTetrahedralization refTarget = customFloor.SphereAt(0.5);
            MeshTetrahedralization withOff = Make("sphere"); withOff.TargetEdgeLength = h; withOff.TargetTetCount = -5; Assert.True(Go(withOff));
            Assert.Equal(TetRefinementWorkBoundTests.Fingerprint(refTarget), TetRefinementWorkBoundTests.Fingerprint(withOff));
        }

        [Theory]
        [InlineData("box", 2000), InlineData("box", 8000)]
        [InlineData("sphere", 2000), InlineData("sphere", 8000)]
        [InlineData("cylinder", 2000), InlineData("cylinder", 8000)]
        [InlineData("torus", 3000), InlineData("torus", 10000)]
        public void TargetTetCount_ProceduralShapes_LandWithinFactorTwo(string shape, int target)
        {
            DMesh3 input = shape == "torus" ? StandardTorus() : TetMeshingStage2Tests.Input(shape);
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = target };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet, "worst dihedral " + tm.Targets.WorstMinDihedral);
            int n = tm.Result.Tets.Count;
            Assert.InRange((double)n, 0.5 * target, 2.0 * target);
        }

        [Fact]
        public void TargetTetCount_MonotoneInTarget_AndDoesNotMutateCallerOptions()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            int prev = 0;
            foreach (int target in new[] { 2000, 6000, 18000 }) {
                var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, TargetTetCount = target };
                Assert.True(Go(tm)); AssertGood(tm);
                Assert.True(tm.Targets.MinDihedralMet);
                Assert.Equal(12, tm.RelativeAlpha);
                Assert.Equal(0, tm.TargetEdgeLength);
                Assert.InRange((double)tm.Result.Tets.Count, 0.5 * target, 2.0 * target);
                Assert.True(tm.Result.Tets.Count > prev, tm.Result.Tets.Count + " vs " + prev);
                prev = tm.Result.Tets.Count;
            }
        }

        [Fact]
        public void TargetTetCount_OpenInputWithSparseVolume_TriggersSingleRetryAndImproves()
        {
            // Two small separated spheres (r=0.15 at opposite corners of unit cube) plus a tiny internal stray triangle:
            // IsClosed() is false so attempt 1 uses 0.5 * bbox (~18x true volume), undershoots 0.5 * target, and
            // triggers the single retry refined against the wrapped solid's volume, landing within factor 2.
            MeshTetrahedralization tm = customFloor.SimTargetRetrySoup;
            Assert.False(tm.Mesh.IsClosed());
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.Equal(1, tm.Counts["target_tet_count_retry"]);
            Assert.Equal(1, tm.Counts["target_tet_count_retry_kept"]);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
        }

        [Fact]
        public void TargetTetCount_NeverExceedsMaxSteinerPoints()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("box");
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 50000, MaxSteinerPoints = 1500 };
            Assert.False(Go(tm));
            Assert.Equal(MeshTetrahedralization.TetStatus.PointLimitReached, tm.Status);
            AssertGood(tm);
            Assert.True(tm.Counts["tet_splits"] <= 1500, tm.Counts["tet_splits"] + " splits");
            Assert.Equal(1500, tm.Counts["tet_splits"]);
            Assert.False(tm.Counts.ContainsKey("target_tet_count_retry"));
        }

        [Fact]
        public void TargetTetCount_WithCurvatureSizingFactor_ScalesWholeFieldAndLandsNearTarget()
        {
            // Unit sphere (k_max = 1) with CurvatureSizingFactor = 0.08 and MinSizeFactor = 0.05 (unclamped curvature size) overshoots
            // TargetTetCount = 4000 on attempt 1, triggering the single global-scale retry that scales CurvatureSizingFactor and alpha into [0.5x, 2x].
            DMesh3 sphere = TetMeshingStage2Tests.Input("sphere");
            var tmSphere = new MeshTetrahedralization(sphere) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, CurvatureSizingFactor = 0.08, MinSizeFactor = 0.05, TargetTetCount = 4000 };
            Assert.True(Go(tmSphere), tmSphere.Status.ToString());
            AssertGood(tmSphere);
            Assert.True(tmSphere.Targets.MinDihedralMet);
            Assert.Equal(0.08, tmSphere.CurvatureSizingFactor);
            Assert.Equal(1, tmSphere.Counts["target_tet_count_retry"]);
            Assert.Equal(1, tmSphere.Counts["target_tet_count_retry_kept"]);
            Assert.True(tmSphere.TargetTetCountFirstRun > 2 * 4000, "first run " + tmSphere.TargetTetCountFirstRun);
            Assert.InRange((double)tmSphere.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);

            // Mixed-curvature FilletedBox with CurvatureSizingFactor preserves relative refinement at the fillet while staying within [0.5x, 2x].
            double r = 0.08;
            DMesh3 fbox = FilletedBox(r);
            var tmBox = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, CurvatureSizingFactor = 0.05, MinSizeFactor = 0.1, TargetTetCount = 4000 };
            Assert.True(Go(tmBox), tmBox.Status.ToString());
            AssertGood(tmBox);
            Assert.True(tmBox.Targets.MinDihedralMet);
            Assert.InRange((double)tmBox.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
            double filletEdge = MeanEdge(tmBox.Result, p => Math.Sqrt((p.x - 1) * (p.x - 1) + (p.y - 1) * (p.y - 1)) < 3 * r);
            double flatEdge = MeanEdge(tmBox.Result, p => p.x < 0.4 && p.y < 0.4);
            Assert.True(filletEdge < 0.8 * flatEdge, filletEdge + " vs " + flatEdge);
        }

        [Fact]
        public void TargetTetCount_WithNonUniformSizeFunction_ScalesWholeFieldAndPreservesGradient()
        {
            // Unit sphere centered at origin: fine on x < 0, coarser on x >= 0.
            // Attempt 1 overshoots 4000; retry scales the whole SizeFunction by s and preserves the left/right contrast.
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            double diag = Diagonal(input);
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RescuePasses = 0,
                MinSizeFactor = 0.1,
                SizeFunction = p => p.x < 0 ? 0.04 * diag : 0.25 * diag,
                TargetTetCount = 4000
            };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.Equal(1, tm.Counts["target_tet_count_retry"]);
            Assert.Equal(1, tm.Counts["target_tet_count_retry_kept"]);
            Assert.True(tm.TargetTetCountFirstRun > 2 * 4000, "first run " + tm.TargetTetCountFirstRun);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
            double left = MeanEdge(tm.Result, p => p.Length < 0.75 && p.x < -0.15);
            double right = MeanEdge(tm.Result, p => p.Length < 0.75 && p.x > 0.15);
            Assert.True(left > 0 && right > 0 && left < 0.75 * right, left + " vs " + right);
            int leftTets = 0, rightTets = 0;
            foreach (Index4i q in tm.Result.Tets) {
                Vector3d c = (tm.Result.Vertices[q.a] + tm.Result.Vertices[q.b] + tm.Result.Vertices[q.c] + tm.Result.Vertices[q.d]) * 0.25;
                if (c.x < -0.15) leftTets++;
                else if (c.x > 0.15) rightTets++;
            }
            Assert.True(leftTets > 2 * rightTets, leftTets + " vs " + rightTets);
        }

        [Theory]
        [InlineData("thin_plate", 5000), InlineData("thin_torus", 5000)]
        public void TargetTetCount_OutOfSampleShapes_LandWithinFactorTwo(string kind, int target)
        {
            DMesh3 input = kind == "thin_plate"
                ? new TrivialBox3Generator() { Box = new Box3d(new Vector3d(5, 5, 0.05), new Vector3d(5, 5, 0.05)) }.Generate().MakeDMesh()
                : TetMeshingStage2Tests.Input("torus thin");
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = target };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * target, 2.0 * target);
        }

        [Fact]
        public void TargetTetCount_SmallRelativeOffset_KeepsAlphaAboveOffsetAndPositiveFloor()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 0.5, RelativeOffset = 2.0, RescuePasses = 0, TargetTetCount = 1000 };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.UsedAlpha > tm.UsedOffset, tm.UsedAlpha + " vs " + tm.UsedOffset);
            Assert.True(tm.UsedFloor > 0, "UsedFloor " + tm.UsedFloor);
        }

        [Fact]
        public void TargetTetCount_OpposingClosedComponents_DoNotCancelVolume()
        {
            DMesh3 a = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(2.5, 0.5, 0.5), new Vector3d(0.499, 0.499, 0.499)) }.Generate().MakeDMesh();
            b.ReverseOrientation();
            new MeshEditor(a).AppendMesh(b);
            Assert.True(a.IsClosed());

            var tm = new MeshTetrahedralization(a) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
        }

        [Fact]
        public void TargetTetCount_HollowShellWithFillEnclosedCavities_UsesFilledOuterVolume()
        {
            DMesh3 solid = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            DMesh3 hollow = new DMesh3(solid);
            DMesh3 inner = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.45, 0.45, 0.45)) }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            new MeshEditor(hollow).AppendMesh(inner);
            Assert.True(hollow.IsClosed());

            var tmSolid = new MeshTetrahedralization(solid) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 };
            Assert.True(Go(tmSolid), tmSolid.Status.ToString());
            var tmHollow = new MeshTetrahedralization(hollow) { MaxVolumeError = 0, RequireSameTopology = false, FillEnclosedCavities = true, RescuePasses = 0, TargetTetCount = 4000 };
            Assert.True(Go(tmHollow), tmHollow.Status.ToString());
            AssertGood(tmHollow);
            Assert.True(tmHollow.Targets.MinDihedralMet);
            Assert.Equal(tmSolid.UsedAlpha, tmHollow.UsedAlpha);
            Assert.InRange((double)tmHollow.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
            Assert.False(tmHollow.Counts.ContainsKey("target_tet_count_retry"));
        }

        [Fact]
        public void TargetTetCount_CancelMidRetry_PreservesFirstResultAndReusesCleanly()
        {
            // Two separated spheres + stray interior triangle trigger a retry; cancel inside attempt 2 once Wrap changes.
            DMesh3 MakeSmallSphere(Vector3d center)
            {
                DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = 0.15, EdgeVertices = 10 }.Generate().MakeDMesh();
                foreach (int v in s.VertexIndices()) s.SetVertex(v, s.GetVertex(v) + center);
                return s;
            }
            DMesh3 a = MakeSmallSphere(new Vector3d(0.15, 0.15, 0.15));
            new MeshEditor(a).AppendMesh(MakeSmallSphere(new Vector3d(0.85, 0.85, 0.85)));
            int iv0 = a.AppendVertex(new Vector3d(0.14, 0.14, 0.15));
            int iv1 = a.AppendVertex(new Vector3d(0.16, 0.14, 0.15));
            int iv2 = a.AppendVertex(new Vector3d(0.15, 0.16, 0.15));
            a.AppendTriangle(iv0, iv1, iv2);

            var tm = new MeshTetrahedralization(a) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 };
            MeshAlphaWrap firstWrap = null;
            int retryChecks = 0;
            tm.CancelF = () => {
                if (tm.Wrap != null && firstWrap == null) firstWrap = tm.Wrap;
                if (firstWrap != null && tm.Wrap != firstWrap && ++retryChecks > 20) return true;
                return false;
            };
            Assert.False(tm.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status);
            // Valid first result is preserved on mid-retry cancellation
            AssertGood(tm);
            Assert.Equal(tm.TargetTetCountFirstRun, tm.Result.Tets.Count);
            Assert.Equal(1, tm.Counts["target_tet_count_retry"]);
            Assert.False(tm.Counts.ContainsKey("target_tet_count_retry_kept"));

            // Instance remains usable after mid-retry cancellation
            Assert.True(Go(tm));
            AssertGood(tm);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
        }

        [Fact]
        public void TargetTetCount_SaturationAndDegenerateInputs_StayValid()
        {
            // Coarse saturation (TargetTetCount = 1): clamps to MinTargetRelativeAlpha = 2, valid mesh, no retry
            DMesh3 box = TetMeshingStage2Tests.Input("box");
            var coarse = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 1 };
            Assert.True(Go(coarse)); AssertGood(coarse);
            Assert.False(coarse.Counts.ContainsKey("target_tet_count_retry"));

            // Fine cap at RelativeOffset / 4 (RelativeOffset = 20 -> maxRA = 5)
            var fineCap = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false, RelativeOffset = 20, Improve = false, TargetTetCount = 5000 };
            Assert.True(Go(fineCap)); AssertGood(fineCap);
            Assert.True(fineCap.UsedAlpha >= Diagonal(box) / 5.0 - 1e-12);

            // Flat single triangle (zero 3D volume -> 0.01 * d^3 fallback)
            var flat = new DMesh3();
            int v0 = flat.AppendVertex(new Vector3d(0, 0, 0)), v1 = flat.AppendVertex(new Vector3d(1, 0, 0)), v2 = flat.AppendVertex(new Vector3d(0, 1, 0));
            flat.AppendTriangle(v0, v1, v2);
            var flatTm = new MeshTetrahedralization(flat) { MaxVolumeError = 0, RequireSameTopology = false, RelativeOffset = 40, Improve = false, TargetTetCount = 500 };
            Assert.True(Go(flatTm), flatTm.Status.ToString());
            AssertGood(flatTm);

            // Non-finite vertex: EstimateDimensionlessVolume returns false and wrap refuses cleanly
            var bad = new DMesh3(box);
            bad.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            var badTm = new MeshTetrahedralization(bad) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 2000 };
            Assert.False(Go(badTm));
            Assert.Equal(MeshTetrahedralization.TetStatus.WrapFailed, badTm.Status);
            Assert.Null(badTm.Result);
        }

        [Fact]
        public void TargetTetCount_DeletedFarVertex_DoesNotCorruptBounds()
        {
            DMesh3 clean = TetMeshingStage2Tests.Input("box");
            DMesh3 withDeleted = new DMesh3(clean);
            int far = withDeleted.AppendVertex(new Vector3d(1e6, 1e6, 1e6));
            _ = withDeleted.CachedBounds;
            withDeleted.RemoveVertex(far, false, false);
            var a = new MeshTetrahedralization(clean) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 3000 };
            var b = new MeshTetrahedralization(withDeleted) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 3000 };
            Assert.True(Go(a)); Assert.True(Go(b));
            Assert.Equal(TetRefinementWorkBoundTests.Fingerprint(a), TetRefinementWorkBoundTests.Fingerprint(b));
        }

        [Fact]
        public void TargetTetCount_Reuse_OnOffOn_GivesSameResult()
        {
            MeshTetrahedralization plain = Make("sphere"); Assert.True(Go(plain));
            ulong plainFp = TetRefinementWorkBoundTests.Fingerprint(plain);

            MeshTetrahedralization tm = Make("sphere"); tm.TargetTetCount = 3000;
            Assert.True(Go(tm)); AssertGood(tm);
            ulong onFp = TetRefinementWorkBoundTests.Fingerprint(tm);

            tm.TargetTetCount = 0;
            Assert.True(Go(tm));
            Assert.Equal(plainFp, TetRefinementWorkBoundTests.Fingerprint(tm));

            tm.TargetTetCount = 3000;
            Assert.True(Go(tm));
            Assert.Equal(onFp, TetRefinementWorkBoundTests.Fingerprint(tm));
        }

        [Fact]
        public void TargetTetCount_Determinism_SerialEqualsParallel_AndRepeatedRuns()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("box");
            var serial = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, MaxThreads = 1, TargetTetCount = 3000 };
            Assert.True(Go(serial)); AssertGood(serial);
            foreach (int threads in new[] { 0, 2, 4 }) {
                var par = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, MaxThreads = threads, TargetTetCount = 3000 };
                Assert.True(Go(par));
                Assert.Equal(serial.Result.Vertices, par.Result.Vertices);
                Assert.Equal(serial.Result.Tets, par.Result.Tets);
                Assert.Equal(serial.Counts, par.Counts);
            }
            var again = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, MaxThreads = 1, TargetTetCount = 3000 };
            Assert.True(Go(again));
            Assert.Equal(serial.Result.Tets, again.Result.Tets);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void TargetTetCount_Similarity_Sphere_ScalesWithInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimTargetSphere;
            if (s == Similarity.Identity) {
                Assert.True(a.Targets.MinDihedralMet);
                return;
            }
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            var b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 3000 };
            Assert.True(Go(b)); AssertGood(b);
            Assert.True(b.Targets.MinDihedralMet);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void TargetTetCount_Similarity_Torus_ScalesWithInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimTargetTorus;
            if (s == Similarity.Identity)
                return;
            DMesh3 input = StandardTorus();
            var b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 };
            Assert.True(Go(b)); AssertGood(b);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }
        // ---- P3-C follow-up nits (PR #2321 re-review): retry scaling of TargetEdgeLength/GradingFactor/MaxCircumradius & retry Similarity.All
        static DMesh3 SparseSoup()
        {
            DMesh3 MakeSmallSphere(Vector3d center)
            {
                DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = 0.15, EdgeVertices = 10 }.Generate().MakeDMesh();
                foreach (int v in s.VertexIndices()) s.SetVertex(v, s.GetVertex(v) + center);
                return s;
            }
            DMesh3 a = MakeSmallSphere(new Vector3d(0.15, 0.15, 0.15));
            new MeshEditor(a).AppendMesh(MakeSmallSphere(new Vector3d(0.85, 0.85, 0.85)));
            int iv0 = a.AppendVertex(new Vector3d(0.14, 0.14, 0.15));
            int iv1 = a.AppendVertex(new Vector3d(0.16, 0.14, 0.15));
            int iv2 = a.AppendVertex(new Vector3d(0.15, 0.16, 0.15));
            a.AppendTriangle(iv0, iv1, iv2);
            return a;
        }

        [Theory]
        [InlineData("TargetEdgeLength"), InlineData("MaxCircumradius"), InlineData("GradingFactor")]
        public void TargetTetCount_Retry_ScalesTargetEdgeLength_GradingFactor_AndMaxCircumradius(string mode)
        {
            DMesh3 sphere = TetMeshingStage2Tests.Input("sphere");
            double diag = Diagonal(sphere);
            var tm = new MeshTetrahedralization(sphere) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, MinSizeFactor = 0.05, TargetTetCount = 3000 };
            if (mode == "TargetEdgeLength") tm.TargetEdgeLength = diag / 36.0;
            else if (mode == "MaxCircumradius") tm.MaxCircumradius = diag / 48.0;
            else { tm.GradingFactor = 0.8; tm.TargetTetCount = 12000; }
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.Equal(1, tm.Counts["target_tet_count_retry"]);
            Assert.Equal(1, tm.Counts["target_tet_count_retry_kept"]);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * tm.TargetTetCount, 2.0 * tm.TargetTetCount);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void TargetTetCount_Retry_Similarity_SparseSoup_ScalesBitForBit(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimTargetRetrySoup;
            Assert.Equal(1, a.Counts["target_tet_count_retry"]);
            Assert.Equal(1, a.Counts["target_tet_count_retry_kept"]);
            if (s == Similarity.Identity) {
                Assert.InRange((double)a.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
                return;
            }
            DMesh3 input = SparseSoup();
            var b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RescuePasses = 0, TargetTetCount = 4000 };
            Assert.True(Go(b)); AssertGood(b);
            Assert.Equal(1, b.Counts["target_tet_count_retry"]);
            Assert.Equal(1, b.Counts["target_tet_count_retry_kept"]);
            Assert.InRange((double)b.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }

        // ---- P3-A: BoundaryFollowsSize extended to CurvatureSizingFactor and custom MinSizeFactor
        static double MeanBoundaryEdge(TetMesh3 t, Func<Vector3d, bool> where = null)
        {
            double sum = 0; int n = 0;
            foreach (Index3i f in t.BoundaryTriangles) {
                Vector3d a = t.Vertices[f.a], b = t.Vertices[f.b], c = t.Vertices[f.c];
                if (where != null && !where((a + b + c) / 3.0)) continue;
                sum += a.Distance(b) + b.Distance(c) + c.Distance(a);
                n += 3;
            }
            return n == 0 ? 0 : sum / n;
        }

        static bool IsLinuxX64NetCore()
        {
            return System.Runtime.InteropServices.RuntimeInformation.IsOSPlatform(System.Runtime.InteropServices.OSPlatform.Linux)
                && System.Runtime.InteropServices.RuntimeInformation.ProcessArchitecture == System.Runtime.InteropServices.Architecture.X64
                && System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription.StartsWith(".NET ", StringComparison.Ordinal)
                && !System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription.StartsWith(".NET Framework", StringComparison.Ordinal);
        }

        [Fact]
        public void BoundaryFollowsSize_UnchangedPaths_AreBitForBitPinned()
        {
            // Path 1: BoundaryFollowsSize = false with CurvatureSizingFactor > 0
            DMesh3 fbox = FilletedBox(0.08);
            var curvOff = new MeshTetrahedralization(fbox) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.25, BoundaryFollowsSize = false };
            Assert.True(Go(curvOff)); AssertGood(curvOff);
            Assert.DoesNotContain(curvOff.Counts.Keys, k => k.StartsWith("boundary_size_", StringComparison.Ordinal));

            // Path 2: BoundaryFollowsSize = true without CurvatureSizingFactor at default MinSizeFactor = 0.25
            DMesh3 box = TetMeshingStage2Tests.Input("box");
            var followUniform = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = Diagonal(box) / 24.0
            };
            Assert.True(Go(followUniform)); AssertGood(followUniform);
            Assert.True(followUniform.Counts["boundary_size_fine_samples"] > 0);

            // Pinned bit-for-bit fingerprints are guarded by IsLinuxX64NetCore() (Linux x64 .NET only, matching TetRefinementWorkBoundTests.PinnedPlatform),
            // since cross-OS/runtime math libraries can differ in the last bit.
            if (IsLinuxX64NetCore()) {
                Assert.Equal((2694, 10217977117199352684UL), (curvOff.Result.Tets.Count, TetRefinementWorkBoundTests.Fingerprint(curvOff)));
                Assert.Equal((16672, 4700235104980680600UL), (followUniform.Result.Tets.Count, TetRefinementWorkBoundTests.Fingerprint(followUniform)));
            }
        }

        [Theory]
        [InlineData("filleted_box", 0.15, 0.25)]
        [InlineData("filleted_box", 0.08, 0.12)]
        [InlineData("cylinder", 0.15, 0.25)]
        public void BoundaryFollowsSize_WithCurvatureSizingFactor_ReducesBadTetsAndRefinesCurvedBoundary(string shape, double curvFactor, double minFactor)
        {
            DMesh3 input = shape == "filleted_box" ? FilletedBox(0.08) : TetMeshingStage2Tests.Input("cylinder");
            Func<Vector3d, bool> isCurved = shape == "filleted_box"
                ? (Func<Vector3d, bool>)(p => Math.Sqrt((p.x - 1) * (p.x - 1) + (p.y - 1) * (p.y - 1)) < 0.24)
                : (p => Math.Sqrt(p.x * p.x + p.z * p.z) > 0.35 && Math.Abs(p.y - 0.75) < 0.5);
            Func<Vector3d, bool> isFlat = shape == "filleted_box"
                ? (Func<Vector3d, bool>)(p => p.x < 0.4 && p.y < 0.4)
                : (p => Math.Sqrt(p.x * p.x + p.z * p.z) < 0.35);

            var off = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0,
                CurvatureSizingFactor = curvFactor, MinSizeFactor = minFactor, BoundaryFollowsSize = false
            };
            var on = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0,
                CurvatureSizingFactor = curvFactor, MinSizeFactor = minFactor, BoundaryFollowsSize = true
            };
            Assert.True(Go(off)); AssertGood(off);
            Assert.True(Go(on)); AssertGood(on);
            Assert.All(on.Result.Vertices, v => Assert.True(v.IsFinite));
            Assert.True(on.Targets.MinDihedralMet, "worst dihedral " + on.Targets.WorstMinDihedral);
            Assert.True(on.Counts["boundary_size_fine_samples"] > 0);
            Assert.Equal(off.UsedAlpha, on.UsedAlpha);

            // Drastically fewer tets above MaxRadiusEdgeRatio and lower worst radius-edge
            double badBound = minFactor < 0.2 ? 0.15 : 0.45;
            Assert.True(on.Targets.TetsAboveRadiusEdge <= badBound * off.Targets.TetsAboveRadiusEdge,
                $"{on.Targets.TetsAboveRadiusEdge} vs {off.Targets.TetsAboveRadiusEdge}");
            Assert.True(on.Targets.WorstRadiusEdge < off.Targets.WorstRadiusEdge,
                $"{on.Targets.WorstRadiusEdge:F2} vs {off.Targets.WorstRadiusEdge:F2}");
            // Reusing sizeCurvField avoids sharp-edge feedback explosion (no > 2x tet blowup)
            Assert.True(on.Result.Tets.Count < 2.0 * off.Result.Tets.Count,
                $"{on.Result.Tets.Count} vs {off.Result.Tets.Count}");

            // Boundary triangles refine around curved parts and stay finer there than on flat parts
            double offCurved = MeanBoundaryEdge(off.Result, isCurved);
            double onCurved = MeanBoundaryEdge(on.Result, isCurved);
            double onFlat = MeanBoundaryEdge(on.Result, isFlat);
            Assert.True(onCurved > 0 && onCurved < 0.85 * offCurved, $"{onCurved:F4} vs {offCurved:F4}");
            Assert.True(onCurved < 0.85 * onFlat, $"{onCurved:F4} vs flat {onFlat:F4}");
        }

        [Fact]
        public void BoundaryFollowsSize_WithCoarseCurvature_ChangesNothing()
        {
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            var off = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, Improve = false, CurvatureSizingFactor = 100, BoundaryFollowsSize = false };
            var on = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, Improve = false, CurvatureSizingFactor = 100, BoundaryFollowsSize = true };
            Assert.True(Go(off)); AssertGood(off);
            Assert.True(Go(on)); AssertGood(on);
            Assert.Equal(off.Result.Vertices, on.Result.Vertices);
            Assert.Equal(off.Result.Tets, on.Result.Tets);
            Assert.Equal(0, on.Counts["boundary_size_fine_samples"]);
        }

        [Fact]
        public void BoundaryFollowsSize_WithCurvature_CancelAndFailedWrapFallback()
        {
            DMesh3 input = FilletedBox(0.08);

            // Failed follow wrap falls back cleanly to the uniform wrap (same result as BoundaryFollowsSize = false)
            var off = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, Improve = false, CurvatureSizingFactor = 0.15, BoundaryFollowsSize = false };
            Assert.True(Go(off)); AssertGood(off);
            var failedWrap = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                CurvatureSizingFactor = 0.15, BoundaryFollowsSize = true, SizeWrapMaxSteinerPoints = 5
            };
            Assert.True(Go(failedWrap)); AssertGood(failedWrap);
            Assert.Equal(1, failedWrap.Counts["boundary_size_wrap_failed"]);
            Assert.Equal(off.Result.Vertices, failedWrap.Result.Vertices);
            Assert.Equal(off.Result.Tets, failedWrap.Result.Tets);

            // With MaxSurfaceDeviation: a failed follow wrap must not leave stale sizeCurvField; result matches BoundaryFollowsSize = false bit-for-bit
            DMesh3 lA = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.125, 0.125), new Vector3d(0.5, 0.125, 0.125)) }.Generate().MakeDMesh();
            DMesh3 lB = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.125, 0.5, 0.125), new Vector3d(0.125, 0.5, 0.125)) }.Generate().MakeDMesh();
            new MeshEditor(lA).AppendMesh(lB);
            var devOff = new MeshTetrahedralization(lA) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                CurvatureSizingFactor = 0.15, MaxSurfaceDeviation = 1e-9, BoundaryFollowsSize = false
            };
            var devFailedFollow = new MeshTetrahedralization(lA) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                CurvatureSizingFactor = 0.15, MaxSurfaceDeviation = 1e-9, BoundaryFollowsSize = true, SizeWrapMaxSteinerPoints = 5
            };
            Assert.True(Go(devOff)); AssertGood(devOff);
            Assert.True(Go(devFailedFollow)); AssertGood(devFailedFollow);
            Assert.Equal(1, devFailedFollow.Counts["boundary_size_wrap_failed"]);
            Assert.True(devFailedFollow.Counts["local_alpha_passes"] >= 1);
            Assert.Equal(devOff.Result.Vertices, devFailedFollow.Result.Vertices);
            Assert.Equal(devOff.Result.Tets, devFailedFollow.Result.Tets);

            // Cancel inside FollowSize after the uniform wrap finishes reports Cancelled with null Result, and instance recovers cleanly
            var cancelTm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                CurvatureSizingFactor = 0.15, BoundaryFollowsSize = true, MaxThreads = 1
            };
            cancelTm.CancelF = () => cancelTm.Wrap != null;
            Assert.False(cancelTm.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, cancelTm.Status);
            Assert.Null(cancelTm.Result);

            Assert.True(Go(cancelTm)); AssertGood(cancelTm);
            Assert.True(cancelTm.Counts["boundary_size_fine_samples"] > 0);
            cancelTm.BoundaryFollowsSize = false;
            Assert.True(Go(cancelTm)); AssertGood(cancelTm);
            Assert.Equal(off.Result.Tets, cancelTm.Result.Tets);
        }

        [Fact]
        public void BoundaryFollowsSize_CustomMinSizeFactor_FollowsFinerFloorAndReducesBadTets()
        {
            // At RelativeAlpha = 12, h = diag / 40 asks for local alpha 0.6 * diag / 40 = diag / 66.7, which is below
            // the default a0 / 4 = diag / 48 floor. Lowering MinSizeFactor to 0.12 allows the boundary to follow h.
            var defFloor = customFloor.DefFloor;
            var fineFloor = new MeshTetrahedralization(customFloor.Box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = customFloor.H, MinSizeFactor = 0.12
            };
            Assert.True(Go(fineFloor)); AssertGood(fineFloor);
            Assert.True(MeanBoundaryEdge(fineFloor.Result) < 0.85 * MeanBoundaryEdge(defFloor.Result),
                $"{MeanBoundaryEdge(fineFloor.Result):F4} vs {MeanBoundaryEdge(defFloor.Result):F4}");
            Assert.True(fineFloor.Targets.TetsAboveRadiusEdge < 0.5 * defFloor.Targets.TetsAboveRadiusEdge,
                $"{fineFloor.Targets.TetsAboveRadiusEdge} vs {defFloor.Targets.TetsAboveRadiusEdge}");
        }

        // split from BoundaryFollowsSize_CustomMinSizeFactor_FollowsFinerFloorAndReducesBadTets (#1928)
        [Fact]
        public void BoundaryFollowsSize_CustomMinSizeFactor_ClampsAtCustomFloor()
        {
            // Clamping at the custom floor 0.6 * MinSizeFactor * a0 is bit-for-bit identical for sizes below it,
            // and strictly finer than a size above that floor (two-sided floor verification)
            DMesh3 box = customFloor.Box;
            double a0 = customFloor.DefFloor.UsedAlpha;
            double floor = Math.Max(MeshTetrahedralization.BoundaryAlphaPerSize * 0.12 * a0, MeshAlphaWrap.AlphaFieldFloorOffsets * customFloor.DefFloor.UsedOffset);
            Func<double, MeshTetrahedralization> runFace = hFace => {
                var tm = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                    RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                    BoundaryFollowsSize = true, MinSizeFactor = 0.12,
                    SizeFunction = p => Math.Abs(p.x) < 1e-12 ? hFace : double.NaN
                };
                Assert.True(Go(tm)); AssertGood(tm);
                return tm;
            };
            MeshTetrahedralization atFloor = runFace(floor * (1 - 1e-12) / MeshTetrahedralization.BoundaryAlphaPerSize);
            MeshTetrahedralization tiny = runFace(1e-6 * floor);
            MeshTetrahedralization aboveFloor = runFace(2.0 * floor / MeshTetrahedralization.BoundaryAlphaPerSize);
            Assert.True(atFloor.Counts["boundary_size_fine_samples"] > 0);
            Assert.Equal(atFloor.Result.Vertices, tiny.Result.Vertices);
            Assert.Equal(atFloor.Result.Tets, tiny.Result.Tets);
            Assert.True(MeanBoundaryEdge(atFloor.Result, p => p.x < 0.05) < MeanBoundaryEdge(aboveFloor.Result, p => p.x < 0.05));
        }

        // split from BoundaryFollowsSize_CustomMinSizeFactor_FollowsFinerFloorAndReducesBadTets (#1928)
        [Theory]
        [InlineData(2.0)]
        [InlineData(double.PositiveInfinity)]
        public void BoundaryFollowsSize_LargeMinSizeFactor_SkipsFollowWrap(double large)
        {
            // Large MinSizeFactor (>= 1 / BoundaryAlphaPerSize) and +Infinity: SizeAlphaFloor >= a0, cleanly skip follow wrap
            DMesh3 box = TetMeshingStage2Tests.Input("box");
            double h = Diagonal(box) / 40.0;
            var coarseFloor = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = h, MinSizeFactor = large
            };
            Assert.True(Go(coarseFloor)); AssertGood(coarseFloor);
            Assert.Equal(0, coarseFloor.Counts["boundary_size_fine_samples"]);
        }

        [Fact]
        public void BoundaryFollowsSize_EdgeAndOffValues_AreSafeAndMonotonic()
        {
            DMesh3 box = TetMeshingStage2Tests.Input("box");
            var baseline = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, Improve = false };
            Assert.True(Go(baseline)); AssertGood(baseline);
            ulong baseFp = TetRefinementWorkBoundTests.Fingerprint(baseline);

            // Off CurvatureSizingFactor values with BoundaryFollowsSize = true leave output unchanged bit-for-bit
            foreach (double offCurv in new[] { 0.0, -1.0, double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                var tm = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                    RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                    CurvatureSizingFactor = offCurv, BoundaryFollowsSize = true
                };
                Assert.True(Go(tm)); AssertGood(tm);
                Assert.Equal(baseFp, TetRefinementWorkBoundTests.Fingerprint(tm));
            }

            // Default-equivalent MinSizeFactor values (0, -1, NaN) match MinSizeFactor = 0.25 bit-for-bit
            double h = Diagonal(box) / 24.0;
            var defTm = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = h, MinSizeFactor = 0.25
            };
            Assert.True(Go(defTm)); AssertGood(defTm);
            ulong defFp = TetRefinementWorkBoundTests.Fingerprint(defTm);
            foreach (double defLike in new[] { 0.0, -1.0, double.NaN }) {
                var tm = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                    RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                    BoundaryFollowsSize = true, TargetEdgeLength = h, MinSizeFactor = defLike
                };
                Assert.True(Go(tm)); AssertGood(tm);
                Assert.Equal(defFp, TetRefinementWorkBoundTests.Fingerprint(tm));
            }

            // Monotonicity above 0.25: MinSizeFactor = 0.35 must not produce a finer boundary floor than MinSizeFactor = 0.25
            // (RelativeAlpha = 8 => a0 = diag/8, 0.6 * (diag/24) = 0.20 * a0 < 0.21 * a0 < 0.25 * a0)
            var f35 = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 8, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = Diagonal(box) / 24.0, MinSizeFactor = 0.35
            };
            var f25 = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 8, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = Diagonal(box) / 24.0, MinSizeFactor = 0.25
            };
            Assert.True(Go(f35)); AssertGood(f35);
            Assert.True(Go(f25)); AssertGood(f25);
            Assert.Equal(f25.Wrap.Result.TriangleCount, f35.Wrap.Result.TriangleCount);
            Assert.Equal(f25.Wrap.Result.VertexCount, f35.Wrap.Result.VertexCount);
            Assert.Equal(f25.Result.BoundaryTriangles.Count, f35.Result.BoundaryTriangles.Count);

            // Extreme tiny MinSizeFactor hits 3 * UsedOffset floor cleanly and produces a valid mesh
            // (RelativeAlpha = 12, RelativeOffset = 60 => 3 * UsedOffset = diag/20 = 0.60 * a0 > 0.6 * (diag/18) = diag/30)
            var tinyFloor = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 60, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, TargetEdgeLength = Diagonal(box) / 18.0, MinSizeFactor = 1e-9
            };
            Assert.True(Go(tinyFloor)); AssertGood(tinyFloor);
            Assert.True(tinyFloor.Counts["boundary_size_fine_samples"] > 0);
        }

        [Fact]
        public void BoundaryFollowsSize_CustomMinSizeFactor_WithMaxSurfaceDeviation_PreservesFinerSeededFloor()
        {
            // Combine custom MinSizeFactor = 0.12, BoundaryFollowsSize = true, and MaxSurfaceDeviation on an L-shape:
            // RefineAlpha must preserve seeded sizeAlphas below a0 / 4 rather than clamping them back up to a0 / 4.
            DMesh3 a = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.125, 0.125), new Vector3d(0.5, 0.125, 0.125)) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.125, 0.5, 0.125), new Vector3d(0.125, 0.5, 0.125)) }.Generate().MakeDMesh();
            new MeshEditor(a).AppendMesh(b);
            double h = Diagonal(a) / 40.0;
            Func<Vector3d, double> f = p => p.x > 0.5 ? h : double.NaN;

            var sizeOnly = new MeshTetrahedralization(a) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, MinSizeFactor = 0.12, SizeFunction = f
            };
            var withDev = new MeshTetrahedralization(a) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, MinSizeFactor = 0.12, SizeFunction = f, MaxSurfaceDeviation = 1e-9
            };
            var withDevDefaultFloor = new MeshTetrahedralization(a) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RescuePasses = 0, Improve = false,
                BoundaryFollowsSize = true, MinSizeFactor = 0.25, SizeFunction = f, MaxSurfaceDeviation = 1e-9
            };
            Assert.True(Go(sizeOnly)); AssertGood(sizeOnly);
            Assert.True(Go(withDev)); AssertGood(withDev);
            Assert.True(Go(withDevDefaultFloor)); AssertGood(withDevDefaultFloor);
            Assert.True(withDev.Counts["local_alpha_passes"] >= 1);
            Assert.True(withDev.Counts["local_alpha_fine_samples"] > 0);

            double fineArmSizeOnly = MeanBoundaryEdge(sizeOnly.Result, p => p.x > 0.75);
            double fineArmWithDev = MeanBoundaryEdge(withDev.Result, p => p.x > 0.75);
            double fineArmDefaultFloor = MeanBoundaryEdge(withDevDefaultFloor.Result, p => p.x > 0.75);
            Assert.InRange(fineArmWithDev, 0.85 * fineArmSizeOnly, 1.15 * fineArmSizeOnly);
            Assert.True(fineArmWithDev < 0.85 * fineArmDefaultFloor, $"{fineArmWithDev:F4} vs default floor {fineArmDefaultFloor:F4}");
        }

        [Fact]
        public void BoundaryFollowsSize_WithTargetTetCountAndCurvature_ScalesOnRetry()
        {
            DMesh3 sphere = TetMeshingStage2Tests.Input("sphere");
            var tm = new MeshTetrahedralization(sphere) { MaxVolumeError = 0, RequireSameTopology = false,
                RescuePasses = 0,
                BoundaryFollowsSize = true,
                CurvatureSizingFactor = 0.08,
                MinSizeFactor = 0.05,
                TargetTetCount = 4000
            };
            Assert.True(Go(tm), tm.Status.ToString());
            AssertGood(tm);
            Assert.True(tm.Targets.MinDihedralMet);
            Assert.Equal(1, tm.Counts["target_tet_count_retry"]);
            Assert.Equal(1, tm.Counts["target_tet_count_retry_kept"]);
            Assert.True(tm.Counts["boundary_size_fine_samples"] > 0);
            Assert.InRange((double)tm.Result.Tets.Count, 0.5 * 4000, 2.0 * 4000);
        }

        [Fact]
        public void BoundaryFollowsSize_Curvature_Reuse_OnOffOn_GivesSameResult()
        {
            DMesh3 input = FilletedBox(0.08);
            var plain = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.2, BoundaryFollowsSize = false };
            Assert.True(Go(plain)); AssertGood(plain);
            ulong plainFp = TetRefinementWorkBoundTests.Fingerprint(plain);

            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, CurvatureSizingFactor = 0.2, BoundaryFollowsSize = true };
            Assert.True(Go(tm)); AssertGood(tm);
            Assert.True(tm.Counts["boundary_size_fine_samples"] > 0);
            ulong onFp = TetRefinementWorkBoundTests.Fingerprint(tm);

            tm.BoundaryFollowsSize = false;
            Assert.True(Go(tm)); AssertGood(tm);
            Assert.Equal(plainFp, TetRefinementWorkBoundTests.Fingerprint(tm));

            tm.BoundaryFollowsSize = true;
            Assert.True(Go(tm)); AssertGood(tm);
            Assert.Equal(onFp, TetRefinementWorkBoundTests.Fingerprint(tm));
        }

        [Fact]
        public void BoundaryFollowsSize_Curvature_Determinism_SerialEqualsParallel_AndRepeatedRuns()
        {
            DMesh3 input = FilletedBox(0.08);
            var serial = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = 1, CurvatureSizingFactor = 0.2, MinSizeFactor = 0.15, BoundaryFollowsSize = true };
            Assert.True(Go(serial)); AssertGood(serial);
            Assert.True(serial.Counts["boundary_size_fine_samples"] > 0);
            foreach (int threads in new[] { 0, 2, 4 }) {
                var par = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = threads, CurvatureSizingFactor = 0.2, MinSizeFactor = 0.15, BoundaryFollowsSize = true };
                Assert.True(Go(par));
                Assert.Equal(serial.Result.Vertices, par.Result.Vertices);
                Assert.Equal(serial.Result.Tets, par.Result.Tets);
                Assert.Equal(serial.Counts, par.Counts);
            }
            var again = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 12, RescuePasses = 0, MaxThreads = 1, CurvatureSizingFactor = 0.2, MinSizeFactor = 0.15, BoundaryFollowsSize = true };
            Assert.True(Go(again));
            Assert.Equal(serial.Result.Tets, again.Result.Tets);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void BoundaryFollowsSize_Curvature_Similarity_ScalesWithInput(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            MeshTetrahedralization a = customFloor.SimBoundaryCurv;
            if (s == Similarity.Identity) {
                Assert.True(a.Counts["boundary_size_fine_samples"] > 0);
                return;
            }
            DMesh3 input = TetMeshingStage2Tests.Input("sphere");
            var b = new MeshTetrahedralization(Invariance.Transformed(input, s)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 10, RescuePasses = 0, Improve = false, CurvatureSizingFactor = 0.25, MinSizeFactor = 0.15, BoundaryFollowsSize = true };
            Assert.True(Go(b)); AssertGood(b);
            Assert.True(b.Counts["boundary_size_fine_samples"] > 0);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                Assert.InRange((double)b.Result.Tets.Count, 0.8 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
            }
        }
    }
}
