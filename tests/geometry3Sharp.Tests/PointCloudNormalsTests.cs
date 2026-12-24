using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PointCloudNormalsTests
    {
        /// <summary> fraction of points with the sign of the true normal, and fraction with |cos| of the axis above the limit </summary>
        static void Accuracy(PointCloudNormals pn, List<Vector3d> truth, out double right, out double axisOk, double axisLimit = 0.9)
        {
            int r = 0, a = 0, n = truth.Count;
            for (int i = 0; i < n; ++i) {
                double c = pn.Normals[i].Dot(truth[i]);
                if (c > 0) r++;
                if (Math.Abs(c) >= axisLimit) a++;
            }
            right = (double)r / n; axisOk = (double)a / n;
        }

        public static IEnumerable<object[]> Samplings() => new[] {
            new object[] { "clean", 0.0, false, false, 0.99, 0.99 },
            new object[] { "noise", 0.08, false, false, 0.99, 0.85 },
            new object[] { "hole", 0.0, true, false, 0.99, 0.99 },
            new object[] { "non-uniform", 0.0, false, true, 0.99, 0.99 },
            new object[] { "noise+hole+non-uniform", 0.08, true, true, 0.97, 0.80 },
        };

        [Theory]
        [MemberData(nameof(Samplings))]
        public void Torus_AxesAndSigns(string name, double sigma, bool hole, bool nonUniform, double minRight, double minAxis)
        {
            var pts = PointClouds.Torus(4000, 7, out var truth, sigma, hole, nonUniform);
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), $"{name}: {pn.Status} confident {pn.ConfidentFraction:P1} alpha {pn.UsedAlpha} {pn.Error}");
            Assert.Equal(PointCloudNormals.NormalsStatus.Success, pn.Status);
            Accuracy(pn, truth, out double right, out double axisOk);
            Assert.True(right >= minRight, $"{name}: {right:P1} of the signs right");
            Assert.True(axisOk >= minAxis, $"{name}: {axisOk:P1} of the axes within 26 degrees");
            Assert.True(pn.AlphaConditionMet);
            foreach (Vector3d n in pn.Normals)
                if (n != Vector3d.Zero) Assert.Equal(1.0, n.Length, 9);
            // the wrap that oriented the points is kept, closed, and encloses them
            ResultChecks.AssertClosed(pn.Wrap);
            // a hole or a density gap lets the first wrap into the solid: Alpha was enlarged (and the sign still found)
            if (hole || nonUniform) Assert.True(pn.Escalations > 0, name + ": no escalation");
            else Assert.Equal(0, pn.Escalations);
        }

        [Fact]
        public void PointArea_SumsToTheAreaOfTheSurface()
        {
            // the area each point stands for (the weight of the winding number of the cloud): about the area of the torus in total
            var pts = PointClouds.Torus(4000, 7, out _);
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute());
            Assert.Equal(pts.Count, pn.PointArea.Length);
            double torus = 4 * Math.PI * Math.PI * PointClouds.TorusR * PointClouds.Torusr;
            Assert.InRange(pn.PointArea.Sum(), 0.85 * torus, 1.15 * torus);
            // scale: areas scale with the square of the length
            var big = new PointCloudNormals(pts.Select(p => 1024 * p).ToList());
            Assert.True(big.Compute());
            Assert.Equal(1024.0 * 1024.0 * pn.PointArea[17], big.PointArea[17]);
        }

        [Fact]
        public void Sphere_AxesAreExactEnough()
        {
            var pts = PointClouds.Sphere(2000, 3, 2.0, out var truth);
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status + pn.Error);
            Accuracy(pn, truth, out double right, out double axisOk, 0.98);
            Assert.Equal(1.0, right);
            Assert.True(axisOk > 0.99, $"{axisOk:P1}");
            Assert.Equal(pts.Count, pn.ConfidentCount);
        }

        // two slabs with a narrow gap: a point on a face at the gap passes the two probes with the wrong sign (the outer one ends in
        // the other slab, the inner one behind its own wall). The run must not be a Success (#3428: Success with 40 % wrong)
        [Theory]
        [InlineData(0.045, 0.012)]
        [InlineData(0.06, 0.03)]
        public void SlabsWithNarrowGap_AreNotASuccess(double thickness, double gap)
        {
            var rnd = new Random(1);
            var pts = new List<Vector3d>();
            var truth = new List<Vector3d>();
            Slab(rnd, 0, thickness, 10000, pts, truth);
            Slab(rnd, thickness + gap, thickness, 10000, pts, truth);
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            int wrong = Enumerable.Range(0, pts.Count).Count(i => pn.Normals[i].Dot(truth[i]) < 0);
            Assert.True(pn.Status == PointCloudNormals.NormalsStatus.AmbiguousOrientation, $"{pn.Status} with {wrong} of {pts.Count} signs wrong");
        }

        // a closed hollow sphere: the wrap does not reach into the cavity, and an inner point passes the probes with the wrong sign (its
        // outer probe ends outside, beyond the wall). The exit of its outward ray from the wrap lies next to the outer samples (#3428)
        static List<Vector3d> HollowSphere(double wall, int count, out List<Vector3d> normals)
        {
            var rnd = new Random(2);
            var pts = new List<Vector3d>(); normals = new List<Vector3d>();
            double r = 1 - wall;
            for (int i = 0; i < count; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), s = Math.Sqrt(1 - z * z);
                var d = new Vector3d(s * Math.Cos(a), s * Math.Sin(a), z);
                bool outer = rnd.NextDouble() < 1 / (1 + r * r);
                pts.Add(outer ? d : r * d); normals.Add(outer ? d : -d);
            }
            return pts;
        }

        [Theory]
        [InlineData(0.2)]
        [InlineData(0.3)]
        public void ThinHollowSphere_IsNotASuccess(double wall)
        {
            var pts = HollowSphere(wall, 5000, out _);
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            var surface = new PointCloudSurface(pts);
            surface.Compute();
            Assert.NotEqual(PointCloudSurface.SurfaceStatus.Success, surface.Status);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void ThinHollowSphere_Invariant_AndParallelEqualsSerial(string name)
        {
            Similarity s = Similarity.ByName(name);
            var pts = HollowSphere(0.2, 5000, out _);
            var reference = new PointCloudNormals(pts) { Parallel = false };
            reference.Compute();
            var moved = new PointCloudNormals(pts.Select(s.Apply).ToList());
            moved.Compute();
            Assert.Equal(reference.Status, moved.Status);
            if (s.IsExact) {
                Assert.Equal(reference.Confident, moved.Confident);
                for (int i = 0; i < pts.Count; ++i) Assert.Equal(s.ApplyDirection(reference.Normals[i]), moved.Normals[i]);
            } else
                Assert.InRange(moved.ConfidentCount, 0.95 * reference.ConfidentCount, 1.05 * reference.ConfidentCount);
        }

        // a hollow sphere whose outer side has few points: the wrap ends far from most of the inner ones, and their outward ray meets no sample
        [Fact]
        public void HollowSphere_WithFewPointsOutside_IsNotConfidentWhereTheWrapIsFar()
        {
            var rnd = new Random(7);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 8000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), s = Math.Sqrt(1 - z * z);
                pts.Add((rnd.NextDouble() < 0.15 ? 1 : 0.7) * new Vector3d(s * Math.Cos(a), s * Math.Sin(a), z));
            }
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            Assert.InRange(pn.ConfidentFraction, 0, 0.5);
        }

        // the wrap lies Offset away from the points: a large Offset is not a reason to doubt them
        [Theory]
        [InlineData(0.95)]
        [InlineData(1.5)]
        public void LargeOffset_IsStillASuccess(double offsetInAlpha)
        {
            var rnd = new Random(3);
            var pts = new List<Vector3d>(); var truth = new List<Vector3d>();
            Slab(rnd, 0, 0.6, 6000, pts, truth);
            var first = new PointCloudNormals(pts);
            Assert.True(first.Compute());
            var pn = new PointCloudNormals(pts) { Alpha = first.UsedAlpha, Offset = offsetInAlpha * first.UsedAlpha };
            Assert.True(pn.Compute(), pn.Status + " " + pn.ConfidentFraction);
            Assert.True(Enumerable.Range(0, pts.Count).Count(i => pn.Normals[i].Dot(truth[i]) < 0) <= pts.Count / 100);
        }

        [Fact]
        public void PointTree_AnyInCylinderMatchesBruteForce()
        {
            var rnd = new Random(12);
            Func<Vector3d> next = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble() < 0.5 ? 0.5 : rnd.NextDouble());
            var pts = Enumerable.Range(0, 800).Select(i => next()).ToArray();
            var tree = new PointCloudNormals.PointTree(pts);
            int hits = 0;
            for (int q = 0; q < 3000; ++q) {
                Vector3d a = next(), b = q % 7 == 0 ? new Vector3d(a.x + 0.3, a.y, a.z) : next();
                double r = 0.002 + 0.05 * rnd.NextDouble();
                Vector3d d = b - a;
                bool expected = pts.Any(p => {
                    double t = (p - a).Dot(d) / d.LengthSquared;
                    return t >= 0 && t <= 1 && (p - a - t * d).LengthSquared <= r * r;
                });
                Assert.Equal(expected, tree.AnyInCylinder(a, b, r));
                if (expected) ++hits;
            }
            Assert.InRange(hits, 300, 2700);
        }

        // points uniform by area on the box [0,1] x [0,1] x [z, z + thickness], with the outward face normals
        static void Slab(Random rnd, double z, double thickness, int count, List<Vector3d> pts, List<Vector3d> normals)
        {
            var min = new Vector3d(0, 0, z);
            var size = new Vector3d(1, 1, thickness);
            double[] area = { size.y * size.z, size.x * size.z, size.x * size.y };
            for (int i = 0; i < count; ++i) {
                double pick = rnd.NextDouble() * (area[0] + area[1] + area[2]);
                int axis = pick < area[0] ? 0 : pick < area[0] + area[1] ? 1 : 2;
                bool high = rnd.Next(2) == 1;
                var p = min + new Vector3d(rnd.NextDouble() * size.x, rnd.NextDouble() * size.y, rnd.NextDouble() * size.z);
                p[axis] = min[axis] + (high ? size[axis] : 0);
                var n = Vector3d.Zero;
                n[axis] = high ? 1 : -1;
                pts.Add(p); normals.Add(n);
            }
        }

        // Guide claim: terrain-and-pointclouds#point-clouds
        [Fact]
        public void OpenSheet_IsReportedNotGuessed()
        {
            // a flat sampling has no outside: both probes are outside the thin shell of the wrap
            var rnd = new Random(2);
            var pts = Enumerable.Range(0, 1500).Select(i => new Vector3d(4 * rnd.NextDouble(), 4 * rnd.NextDouble(), 0)).ToList();
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            Assert.True(pn.ConfidentFraction < 0.05, $"{pn.ConfidentFraction:P1} confident");
            Assert.True(pn.Escalations == pn.MaxEscalations);
            // the axes are still right
            foreach (Vector3d n in pn.Normals)
                Assert.True(Math.Abs(n.z) > 0.99);
        }

        [Fact]
        public void GivenSmallAlpha_IsReportedAsBelowTheCondition()
        {
            var pts = PointClouds.Sphere(1500, 5, 1.0, out var truth);
            var probe = new PointCloudNormals(pts) { Orient = false };
            Assert.True(probe.Compute());
            var pn = new PointCloudNormals(pts) { Alpha = 0.7 * probe.Spacing };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AlphaBelowCondition, pn.Status);
            Assert.False(pn.AlphaConditionMet);
            Assert.Equal(0, pn.Escalations);                 // a given Alpha is never changed
            Assert.Equal(0.7 * probe.Spacing, pn.UsedAlpha);
            Assert.NotNull(pn.Normals);
        }

        [Fact]
        public void OrientFalse_AxesOnly()
        {
            var pts = PointClouds.Torus(3000, 9, out var truth, 0.02);
            var pn = new PointCloudNormals(pts) { Orient = false };
            Assert.True(pn.Compute());
            Assert.Null(pn.Wrap);
            Accuracy(pn, truth, out double right, out double axisOk);
            Assert.True(axisOk > 0.95, $"{axisOk:P1}");
            foreach (Vector3d n in pn.Normals) {
                double m = new[] { n.x, n.y, n.z }.OrderByDescending(Math.Abs).First();
                Assert.True(m > 0, "the largest component is positive");
            }
        }

        [Fact]
        public void InvalidAndTooFewInput()
        {
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, Run(new PointCloudNormals(null)));
            var pts = PointClouds.Sphere(100, 1, 1, out _);
            pts[17] = new Vector3d(1, double.NaN, 0);
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, Run(new PointCloudNormals(pts)));
            pts[17] = new Vector3d(1, double.PositiveInfinity, 0);
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, Run(new PointCloudNormals(pts)));
            Assert.Equal(PointCloudNormals.NormalsStatus.TooFewPoints, Run(new PointCloudNormals(pts.Take(10).ToList()) { Neighbors = 16 }));
            // coincident points have no scale
            Assert.Equal(PointCloudNormals.NormalsStatus.TooFewPoints, Run(new PointCloudNormals(Enumerable.Repeat(new Vector3d(1, 2, 3), 50).ToList())));
        }

        static PointCloudNormals.NormalsStatus Run(PointCloudNormals pn) { Assert.False(pn.Compute()); return pn.Status; }

        [Fact]
        public void ExtentThatOverflows_IsInvalidInput_NotAHang()
        {
            var pts = PointClouds.Sphere(100, 1, 1.0, out _);
            pts[0] = new Vector3d(-1.5e308, 0, 0);
            pts[1] = new Vector3d(1.5e308, 0, 0);
            var pn = new PointCloudNormals(pts) { Orient = false };
            Assert.True(Timed.Finishes(() => pn.Compute(), TimeSpan.FromSeconds(10)));
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, pn.Status);
            Assert.Null(pn.Normals);
        }

        [Theory]
        [InlineData(1e-170)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void AxesAtAnyScale(double radius)
        {
            // the squares of such coordinates overflow or underflow: the neighbourhoods are found in a unit frame
            var pts = PointClouds.Sphere(800, 3, radius, out var truth);
            var pn = new PointCloudNormals(pts) { Orient = false };
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            Accuracy(pn, truth, out _, out double axisOk, 0.98);
            Assert.True(axisOk > 0.98, $"{axisOk:P1}");
            Assert.InRange(pn.Spacing / radius, 0.01, 0.5);
        }

        [Fact]
        public void LargeScaleOrientsToo()
        {
            var pts = PointClouds.Sphere(1500, 3, 1e30, out var truth);
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            Accuracy(pn, truth, out double right, out _);
            Assert.Equal(1.0, right);
        }

        static double SecondsOfNormals(bool outlier)
        {
            var rnd = new Random(6);
            var pts = Enumerable.Range(0, 30000).Select(i => new Vector3d(1e-3 * rnd.NextDouble(), 1e-3 * rnd.NextDouble(), 1e-3 * rnd.NextDouble())).ToList();
            if (outlier) pts.Add(new Vector3d(1e3, 1e3, 1e3));
            var pn = new PointCloudNormals(pts) { Orient = false };
            var sw = System.Diagnostics.Stopwatch.StartNew();
            pn.Compute();
            return sw.Elapsed.TotalSeconds;
        }

        [Fact]
        public void ClusteredCloudWithAnOutlier_IsFast()
        {
            // one cell of a bounding-box grid would hold every point: the k-d tree does not care. The bound is a ratio to the
            // same cloud without the outlier (where a bounding-box grid would be fine), as the fastest of three runs of each
            // kind, run alternately: a wall-clock budget (4 s) failed on net48 under load, and a load spike now has to hit all
            // three runs of one kind to move the minimum. With the outlier, a grid that all points share would take minutes.
            double clustered = double.MaxValue, reference = double.MaxValue;
            for (int run = 0; run < 3; ++run) {
                clustered = Math.Min(clustered, SecondsOfNormals(true));
                reference = Math.Min(reference, SecondsOfNormals(false));
            }
            Assert.True(clustered < 8 * reference + 0.5, $"{clustered} s with the outlier, {reference} s without (fastest of 3 each)");
        }

        [Fact]
        public void DuplicatedPoints_AreMergedAndShareTheNormal()
        {
            var pts = PointClouds.Sphere(500, 4, 1.0, out var truth);
            var repeated = new List<Vector3d>();
            for (int rep = 0; rep < 8; ++rep) repeated.AddRange(pts);
            var pn = new PointCloudNormals(repeated);
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            var single = new PointCloudNormals(pts);
            Assert.True(single.Compute());
            for (int i = 0; i < pts.Count; ++i)
                for (int rep = 0; rep < 8; ++rep)
                    Assert.Equal(single.Normals[i], pn.Normals[rep * pts.Count + i]);
            Assert.Equal(single.UsedAlpha, pn.UsedAlpha);
            Assert.Equal(repeated.Count, pn.ConfidentCount);
        }

        [Fact]
        public void HugeNeighbourCount_IsClamped()
        {
            var pts = PointClouds.Sphere(100, 1, 1.0, out _);
            var pn = new PointCloudNormals(pts) { Neighbors = int.MaxValue };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.TooFewPoints, pn.Status);
            Assert.Null(pn.Normals);
            var big = PointClouds.Sphere(600, 1, 1.0, out _);
            Assert.True(new PointCloudNormals(big) { Neighbors = 100000, Orient = false }.Compute());
        }

        [Fact]
        public void FewDegenerateNeighbourhoods_StillSuccess_ButCounted()
        {
            // 1000 sphere points and a short line far away: Success, and DegenerateCount tells about the line
            var pts = PointClouds.Sphere(1000, 8, 1.0, out var truth);
            for (int i = 0; i < 30; ++i) pts.Add(new Vector3d(10 + i * 0.01, 0, 0));
            var pn = new PointCloudNormals(pts) { Orient = false };
            Assert.True(pn.Compute(), pn.Status + pn.Error);
            Assert.InRange(pn.DegenerateCount, 25, 30);
            Assert.Equal(pts.Count, pn.AxisCount + pn.DegenerateCount);
        }

        [Fact]
        public void PointLimitReached_CleanWrapIsUsed_AndReported()
        {
            var pts = PointClouds.Sphere(600, 2, 1.0, out var truth);
            var pn = new PointCloudNormals(pts) { MaxSteinerPoints = 30, MaxEscalations = 0 };
            pn.Compute();
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, pn.WrapStatus);
            Assert.NotEqual(PointCloudNormals.NormalsStatus.WrapFailed, pn.Status);
            Assert.Equal("", PointCloudNormals.WrapProblem(pn.Wrap));
            Accuracy(pn, truth, out double right, out _);
            Assert.True(right > 0.9, $"{right:P1} right");
        }

        [Fact]
        public void WrapProblem_NamesWhatTheProbesCannotUse()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            Assert.Equal("", PointCloudNormals.WrapProblem(sphere));
            DMesh3 open = new DMesh3(sphere);
            open.RemoveTriangle(open.TriangleIndices().First(), true);
            Assert.Equal("not closed", PointCloudNormals.WrapProblem(open));
            // a closed mesh that passes through itself: a second sphere's shell merged into the first, shifted
            DMesh3 crossing = new DMesh3(sphere);
            DMesh3 other = new DMesh3(sphere);
            MeshTransforms.Translate(other, new Vector3d(0.5, 0, 0));
            new MeshEditor(crossing).AppendMesh(other);
            Assert.Equal("self-intersections", PointCloudNormals.WrapProblem(crossing));
        }

        [Fact]
        public void PointLimitReached_UncleanWrap_TriesACoarserAlpha_ThenFails()
        {
            var pts = PointClouds.Sphere(600, 2, 1.0, out _);
            // every limited wrap is reported unclean: with the class's own Alpha it is enlarged, MaxEscalations times, then WrapFailed
            var pn = new PointCloudNormals(pts) { MaxSteinerPoints = 30, MaxEscalations = 2 };
            int checks = 0;
            pn.WrapProblemF = (w) => { checks++; return "simulated defect"; };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.WrapFailed, pn.Status);
            Assert.Contains("(not clean: simulated defect)", pn.Error);
            Assert.Equal(3, checks);
            Assert.Equal(2, pn.Escalations);
            Assert.Null(pn.Wrap);
            Assert.Equal(0, pn.ConfidentCount);
            Assert.Equal(pts.Count, pn.Normals.Length);
            // a first wrap that is used (clean, but too few confident points) and a later one that fails: no stale wrap of the first attempt
            var late = new PointCloudNormals(pts) { MaxSteinerPoints = 30, MaxEscalations = 2 };
            int lateCalls = 0;
            late.WrapProblemF = (w) => ++lateCalls == 1 ? "" : "simulated defect";
            Assert.False(late.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.WrapFailed, late.Status);
            Assert.True(lateCalls >= 2, "the first wrap was not enough: " + lateCalls);
            Assert.Null(late.Wrap);
            Assert.Equal(0, late.ConfidentCount);
            // a given Alpha is never changed: fails at once
            var given = new PointCloudNormals(pts) { MaxSteinerPoints = 30, Alpha = 0.3 };
            given.WrapProblemF = (w) => "simulated defect";
            Assert.False(given.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.WrapFailed, given.Status);
            Assert.Equal(0, given.Escalations);
            // the first limited wrap unclean, the coarser one clean: used
            var recovered = new PointCloudNormals(pts) { MaxSteinerPoints = 30, MaxEscalations = 2 };
            int calls = 0;
            recovered.WrapProblemF = (w) => ++calls == 1 ? "simulated defect" : "";
            recovered.Compute();
            Assert.True(recovered.Escalations >= 1);
            Assert.NotNull(recovered.Wrap);
            Assert.NotEqual(PointCloudNormals.NormalsStatus.WrapFailed, recovered.Status);
        }

        [Fact]
        public void NonFiniteAlpha_IsInvalidInput()
        {
            var pts = PointClouds.Sphere(100, 1, 1.0, out _);
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, Run(new PointCloudNormals(pts) { Alpha = double.PositiveInfinity }));
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, Run(new PointCloudNormals(pts) { Offset = double.NaN }));
        }

        [Fact]
        public void CollinearCloud_IsDegenerateInput_AlsoWithoutOrient()
        {
            var line = Enumerable.Range(0, 100).Select(i => new Vector3d(i * 0.1, 0, 0)).ToList();
            foreach (bool orient in new[] { false, true }) {
                var pn = new PointCloudNormals(line) { Orient = orient };
                Assert.False(pn.Compute());
                Assert.Equal(PointCloudNormals.NormalsStatus.DegenerateInput, pn.Status);
                Assert.Equal(0, pn.AxisCount);
                Assert.All(pn.Normals, n => Assert.Equal(Vector3d.Zero, n));
            }
        }

        [Fact]
        public void CollinearNeighbourhoods_HaveNoNormal()
        {
            // points on a line, and a plane of points away from it: the line points get a zero normal and are never confident
            var pts = new List<Vector3d>();
            for (int i = 0; i < 40; ++i) pts.Add(new Vector3d(i * 0.1, 0, 0));
            var rnd = new Random(4);
            for (int i = 0; i < 600; ++i) pts.Add(new Vector3d(10 + 3 * rnd.NextDouble(), 3 * rnd.NextDouble(), 0));
            var pn = new PointCloudNormals(pts) { Orient = false };
            Assert.True(pn.Compute());
            for (int i = 0; i < 25; ++i)        // (the end of the line has plane points among its neighbours)
                Assert.Equal(Vector3d.Zero, pn.Normals[i]);
            for (int i = 100; i < pts.Count; ++i)
                Assert.True(Math.Abs(pn.Normals[i].z) > 0.99, "plane point " + i);
            Assert.Equal(pts.Count - pn.Normals.Count(v => v == Vector3d.Zero), pn.AxisCount);
            Assert.Equal(pts.Count - pn.AxisCount, pn.DegenerateCount);
            Assert.True(pn.DegenerateCount > 0);
        }

        [Fact]
        public void GivenAlpha_NoiseConditionIsChecked()
        {
            // a dense, noisy sphere: the noise term of the condition is larger than the spacing term, and Alpha is just below it
            var pts = PointClouds.Sphere(20000, 5, 1.0, out _);
            var rnd = new Random(3);
            Func<double> g = () => { double a = 1 - rnd.NextDouble(), b = rnd.NextDouble(); return Math.Sqrt(-2 * Math.Log(a)) * Math.Cos(2 * Math.PI * b); };
            pts = pts.Select(p => p + 0.05 * new Vector3d(g(), g(), g())).ToList();
            var probe = new PointCloudNormals(pts) { Orient = false };
            Assert.True(probe.Compute());
            Assert.True(2.5 * probe.Spacing < 6.0 * probe.NoiseSigma, $"spacing {probe.Spacing} noise {probe.NoiseSigma}");
            var pn = new PointCloudNormals(pts) { Alpha = 6.0 * probe.NoiseSigma };
            pn.Compute();
            Assert.Equal(PointCloudNormals.NormalsStatus.AlphaBelowCondition, pn.Status);
            // the class's own choice meets both
            var auto = new PointCloudNormals(pts);
            Assert.True(auto.Compute(), auto.Status + auto.Error);
            Assert.True(auto.UsedAlpha >= 6.5 * auto.NoiseSigma && auto.UsedAlpha >= 2.5 * auto.Spacing);
        }

        [Fact]
        public void AmbiguousProbes_FallBackToTheNearestWrapPoint()
        {
            // a removed patch lets the wrap into the torus; without the escalation the probes are ambiguous and the direction
            // to the nearest wrap point decides: not confident, but mostly right
            var pts = PointClouds.Torus(3000, 7, out var truth, 0, true);
            var pn = new PointCloudNormals(pts) { MaxEscalations = 0 };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            Assert.True(pn.ConfidentFraction < 0.05);
            Accuracy(pn, truth, out double right, out _);
            Assert.True(right > 0.85, $"{right:P1} right");
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        // Guide claim: terrain-and-pointclouds#point-clouds
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Invariant_OverSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            var pts = PointClouds.Torus(1500, 11, out var truth, 0.03);
            var reference = new PointCloudNormals(pts);
            Assert.True(reference.Compute(), reference.Status + reference.Error);
            var moved = new PointCloudNormals(pts.Select(s.Apply).ToList());
            Assert.True(moved.Compute(), name + ": " + moved.Status + " " + moved.Error);
            for (int i = 0; i < pts.Count; ++i) {
                Vector3d expected = s.ApplyDirection(reference.Normals[i]);
                if (s.IsExact)
                    Assert.Equal(expected, moved.Normals[i]);            // bit for bit
                else
                    Assert.True(expected.Dot(moved.Normals[i]) > 0.999, $"{name}: normal {i} differs ({expected} vs {moved.Normals[i]})");
            }
            if (s.IsExact) {
                Assert.Equal(s.Scale * reference.Spacing, moved.Spacing);
                Assert.Equal(s.Scale * reference.UsedAlpha, moved.UsedAlpha);
            }
            Assert.Equal(reference.ConfidentCount, moved.ConfidentCount);
        }

        [Fact]
        public void Reuse_ComputeTwice()
        {
            var pts = PointClouds.Torus(2000, 3, out _, 0.05, true);
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute());
            Vector3d[] first = (Vector3d[])pn.Normals.Clone();
            int confident = pn.ConfidentCount;
            Assert.True(pn.Compute());
            Assert.Equal(first, pn.Normals);
            Assert.Equal(confident, pn.ConfidentCount);
        }

        [Fact]
        public void Determinism_ParallelEqualsSerial()
        {
            var pts = PointClouds.Torus(2500, 5, out _, 0.04, false, true);
            var parallel = new PointCloudNormals(pts) { Parallel = true };
            Assert.True(parallel.Compute());
            var serial = new PointCloudNormals(pts) { Parallel = false };
            Assert.True(serial.Compute());
            Assert.Equal(parallel.Normals, serial.Normals);
            Assert.Equal(parallel.Confident, serial.Confident);
            gParallel.SerialOnThisThread = true;
            try {
                var forced = new PointCloudNormals(pts) { Parallel = true };
                Assert.True(forced.Compute());
                Assert.Equal(parallel.Normals, forced.Normals);
            } finally { gParallel.SerialOnThisThread = false; }
            // repeated runs
            var again = new PointCloudNormals(pts);
            Assert.True(again.Compute());
            Assert.Equal(parallel.Normals, again.Normals);
        }

        // a hollow ball, wall 0.3, with 8 % of the points on the outer side: the wrap is chosen for the dense inner side, and the inner
        // points pass their probes as if they bounded a solid ball (#3465: Success with all signs wrong)
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SparseOuterSide_IsNotASuccess(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(1);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 8000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                pts.Add(s.Apply(rnd.NextDouble() < 0.08 ? d : 0.7 * d));
            }
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            Assert.True(pn.ConfidentFraction >= pn.MinConfidentFraction, "refused by the count of the points alone: the test does not reach the area check");
        }

        // a hollow ball, wall 0.3, with 3 % of the points on the outer side: the wrap only puts a bubble around each of them, they are too
        // few for the count and lie too far apart to count as area one by one, but together they are a surface (#3529)
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void VeryFewOuterPoints_OfAThickWall_IsNotASuccess(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(1);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 6000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                pts.Add(s.Apply(rnd.NextDouble() < 0.03 ? d : 0.7 * d));
            }
            var pn = new PointCloudNormals(pts);
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            Assert.True(pn.ConfidentFraction >= pn.MinConfidentFraction, "refused by the count of the points alone");
        }

        // a hollow ball: n points, the share on the outer side, the rest on a sphere smaller by wall
        static List<Vector3d> TwoSheets(int seed, int n, double outer, double wall, Similarity s)
        {
            var rnd = new Random(seed);
            var pts = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                pts.Add(s.Apply(rnd.NextDouble() < outer ? d : (1 - wall) * d));
            }
            return pts;
        }

        // wrong Success results get the warning: a sparse inner side and a thin wall (points deep inside the wrap), and a sparse
        // outer side within its own point spacing of the dense one (points off the plane of their neighbours)
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SecondSheet_IsSuspected(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (var (n, outer, wall) in new[] { (6000, 0.95, 0.15), (6000, 0.5, 0.05), (6000, 0.15, 0.05) }) {
                var pn = new PointCloudNormals(TwoSheets(1, n, outer, wall, s));
                Assert.True(pn.Compute(), pn.Status.ToString());
                Assert.True(pn.SecondSheetSuspected, "wall " + wall + ", outer share " + outer);
            }
        }

        // a wall a little thicker than the spacing, in noise, is a Success with about half the signs wrong; the noise blurs the two sheets
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SecondSheet_IsSuspected_OnANoisyThinWall(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(1);
            const int n = 6000;
            const double wall = 0.08;
            var pts = new List<Vector3d>();
            var outward = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                bool inner = rnd.NextDouble() < 0.47;
                var p = (inner ? 1 - wall : 1) * d + 0.015 * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1);
                pts.Add(s.Apply(p));
                outward.Add(s.Apply(inner ? -d : d) - s.Apply(Vector3d.Zero));
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            int wrong = 0;
            for (int i = 0; i < n; ++i) if (pn.Normals[i].Dot(outward[i]) < 0) ++wrong;
            Assert.True(wrong > n / 4, wrong + " wrong");
            Assert.True(pn.SecondSheetSuspected);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.002)]
        [InlineData(0.02)]     // about a third of the spacing
        public void SecondSheet_IsNotSuspected_OnASolid(double noise)
        {
            var rnd = new Random(3);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 6000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                pts.Add((1 + noise * (2 * rnd.NextDouble() - 1)) * new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            Assert.False(pn.SecondSheetSuspected);
        }

        // a ball with a few other points: none of them makes a second sheet
        [Theory]
        [InlineData("scattered inside", 100, 0)]     // deep, but at all distances
        [InlineData("a knot at the centre", 39, 0)]  // deep, at one distance, but fewer than 40
        [InlineData("a few inside", 20, 0)]          // off their neighbours' plane, at all distances
        [InlineData("five outside", 5, 0)]           // off the plane, but fewer than 8
        [InlineData("seven outside", 7, 1)]          // too little off the plane for their neighbourhood
        public void SecondSheet_IsNotSuspected_BesideAFewPoints(string kind, int extra, int seed)
        {
            var rnd = new Random(seed);
            Vector3d Direction()
            {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                return new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
            }
            var pts = new List<Vector3d>();
            for (int i = 0; i < 2000; ++i) pts.Add(Direction());
            for (int i = 0; i < extra; ++i) {
                if (kind == "a knot at the centre") pts.Add(0.05 * Direction());
                else if (kind.EndsWith("outside")) pts.Add(1.05 * Direction());
                else {
                    double radius = 0.85 * Math.Pow(rnd.NextDouble(), 1.0 / 3);
                    pts.Add(radius * Direction());
                }
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            Assert.False(pn.SecondSheetSuspected);
        }

        // the scanner orients both sheets of a hollow ball, so there is nothing to warn about
        [Theory]
        [InlineData(0.5, 0.15)]     // points deep inside the wrap without the scanner
        [InlineData(0.15, 0.05)]    // points off the plane of their neighbours without the scanner
        public void SecondSheet_IsNotSuspected_WithScannerPositions(double outer, double wall)
        {
            var pts = TwoSheets(1, 6000, outer, wall, Similarity.ByName("identity"));
            var pn = new PointCloudNormals(pts) {
                ScannerPositions = pts.ConvertAll(q => q.Length > 1 - wall / 2 ? q + 5 * q.Normalized : 0.5 * q),
                CheckScannerAgainstProbes = false
            };
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < pts.Count; ++i) Assert.True(pn.Normals[i].Dot(pts[i]) * (pts[i].Length > 1 - wall / 2 ? 1 : -1) > 0);
            Assert.False(pn.SecondSheetSuspected);
        }

        // right results with a few such pairs stay unmarked: neighbours round a sharp edge are at a right angle, not opposite, and
        // noise turns a few normals of a thick solid
        [Theory]
        [InlineData(0.0, 4000, 1.0)]
        [InlineData(0.0, 12000, 0.2)]     // a thick plate
        [InlineData(0.012, 12000, 0.2)]
        [InlineData(0.02, 12000, 0.3)]
        public void SecondSheet_IsNotSuspected_OnABox(double noise, int n, double height)
        {
            var rnd = new Random(2);
            var pts = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double side = rnd.NextDouble() * (2 + 4 * height), u = rnd.NextDouble(), v = rnd.NextDouble();
                Vector3d p = side < 2 ? new Vector3d(u, v, side < 1 ? 0 : height)
                    : (int)((side - 2) / height) switch {
                        0 => new Vector3d(0, u, v * height), 1 => new Vector3d(1, u, v * height),
                        2 => new Vector3d(u, 0, v * height), _ => new Vector3d(u, 1, v * height) };
                pts.Add(p + noise * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1));
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            Assert.False(pn.SecondSheetSuspected);
        }

        // opposite normals across a narrow gap between two solids are right: the neighbour lies across, not beside
        [Fact]
        public void SecondSheet_IsNotSuspected_AcrossANarrowGap()
        {
            var rnd = new Random(1);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 12000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                pts.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z) + (i % 2 == 0 ? -1.02 : 1.02) * Vector3d.AxisX);
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            Assert.False(pn.SecondSheetSuspected);
        }

        // only a Success with Orient true carries the warning, and a second run on the same instance forgets the first
        [Fact]
        public void SecondSheet_IsSetOnlyForAnOrientedSuccess()
        {
            var pn = new PointCloudNormals(TwoSheets(1, 6000, 0.95, 0.15, Similarity.ByName("identity")));
            Assert.True(pn.Compute() && pn.SecondSheetSuspected);
            pn.Orient = false;
            Assert.True(pn.Compute());
            Assert.False(pn.SecondSheetSuspected);
            pn.Orient = true;
            Assert.True(pn.Compute() && pn.SecondSheetSuspected);
            pn.MinConfidentFraction = 1.1;
            Assert.False(pn.Compute());
            Assert.False(pn.SecondSheetSuspected);
        }

        // a hollow ball with very few points on the inner side keeps its Success: the dense outer side is right
        [Theory]
        [InlineData(0.3)]
        [InlineData(0.5)]
        public void VeryFewInnerPoints_DoNotRefuseIt(double wall)
        {
            var rnd = new Random(2);
            var pts = new List<Vector3d>();
            var truth = new List<Vector3d>();
            for (int i = 0; i < 6000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                bool inner = rnd.NextDouble() < 0.02;
                pts.Add(inner ? (1 - wall) * d : d);
                truth.Add(inner ? -d : d);
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < pts.Count; ++i)
                if (truth[i].Dot(pts[i]) > 0) Assert.True(pn.Normals[i].Dot(truth[i]) > 0);
        }

        // a box with a few points beside it keeps its Success: a floor at its bottom, or a sparse halo off its faces
        [Theory]
        [InlineData(1.0, 1500, 30, false)]
        [InlineData(0.4, 1500, 75, true)]
        [InlineData(1.0, 4000, 200, true)]
        public void FewPointsBesideABox_DoNotRefuseIt(double height, int n, int extra, bool halo)
        {
            var rnd = new Random(0);
            var size = new Vector3d(2, height == 1 ? 1.4 : 2, height);
            var pts = new List<Vector3d>();
            var truth = new List<Vector3d>();
            Vector3d OnBox(out Vector3d m)
            {
                double xy = size.x * size.y, yz = size.y * size.z, xz = size.x * size.z, u = rnd.NextDouble() * (xy + yz + xz);
                int axis = u < xy ? 2 : u < xy + yz ? 0 : 1;
                double side = rnd.Next(2) * 2 - 1;
                var p = new Vector3d((rnd.NextDouble() - 0.5) * size.x, (rnd.NextDouble() - 0.5) * size.y, (rnd.NextDouble() - 0.5) * size.z);
                p[axis] = side * size[axis] / 2;
                m = Vector3d.Zero;
                m[axis] = side;
                return p;
            }
            for (int i = 0; i < n; ++i) {
                pts.Add(OnBox(out var m));
                truth.Add(m);
            }
            for (int i = 0; i < extra; ++i) {
                if (halo) {
                    var p = OnBox(out var m);
                    pts.Add(p + (0.4 + 0.3 * rnd.NextDouble()) * m);
                } else {
                    pts.Add(new Vector3d(5 * rnd.NextDouble() - 2.5, 5 * rnd.NextDouble() - 2.5, -height / 2));
                }
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < n; ++i) Assert.True(pn.Normals[i].Dot(truth[i]) >= 0);
        }

        // two balls in a corner of sparsely sampled walls: more than half of their area can face the walls (refused with
        // a facing limit of one half), and looking inward instead of outward from the points finds far more of it
        [Fact]
        public void ObjectInACornerOfSparseWalls_DoesNotRefuseIt()
        {
            var rnd = new Random(0);
            var pts = new List<Vector3d>();
            var truth = new List<Vector3d>();
            for (int i = 0; i < 4000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                pts.Add(new Vector3d(i % 2 == 0 ? -0.75 : 0.75, 0, 0) + 0.6 * d);
                truth.Add(d);
            }
            for (int i = 0; i < 60; ++i) {
                double u = 4 * rnd.NextDouble() - 1.6, w = 4 * rnd.NextDouble() - 1.6;
                int wall = rnd.Next(3);
                pts.Add(wall == 0 ? new Vector3d(-1.6, u, w) : wall == 1 ? new Vector3d(u, -1.6, w) : new Vector3d(u, w, -1.6));
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < truth.Count; ++i) Assert.True(pn.Normals[i].Dot(truth[i]) > 0);
        }

        // 36 points around a ball lie outward of all of it, but fewer than 40 loose points are no evidence of a wall
        [Fact]
        public void FewerThanFortyPointsAroundABall_DoNotRefuseIt()
        {
            var rnd = new Random(4);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 1536; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                var d = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                pts.Add(i < 1500 ? d : 1.5 * d);
            }
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < 1500; ++i) Assert.True(pn.Normals[i].Dot(pts[i]) > 0);
        }

        // a solid ball over a sparsely sampled floor: the floor points are a surface of their own, but it lies on one side only
        [Theory]
        [InlineData(4000)]
        [InlineData(10000)]
        public void SparseFloorNearAnObject_DoesNotRefuseIt(int n)
        {
            var rnd = new Random(3);
            var pts = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                pts.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
            }
            for (int i = 0; i < n / 50; ++i)
                pts.Add(new Vector3d(5 * rnd.NextDouble() - 2.5, 5 * rnd.NextDouble() - 2.5, -1.6));
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < n; ++i)
                Assert.True(pn.Normals[i].Dot(pts[i]) > 0);
        }

        // stray points all around a solid: they are never confident and far from everything, but they stand for no area
        [Theory]
        [InlineData(0.03)]
        [InlineData(0.05)]
        [InlineData(0.1)]
        public void StrayPoints_DoNotCountAsArea(double strays)
        {
            var rnd = new Random(1);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 6000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                pts.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
            }
            for (int i = 0; i < 6000 * strays; ++i)
                pts.Add(new Vector3d(3 * rnd.NextDouble() - 1.5, 3 * rnd.NextDouble() - 1.5, 3 * rnd.NextDouble() - 1.5));
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < 6000; ++i)
                Assert.True(pn.Normals[i].Dot(pts[i]) > 0);
        }

        // few points and stray points beside them: the neighbours of a stray point lie on a small patch of the body and look flat,
        // the point is still far from them on their own spacing
        [Theory]
        [InlineData(0.04)]
        [InlineData(0.08)]
        public void StrayPoints_BesideFewPoints_DoNotCountAsArea(double strays)
        {
            var rnd = new Random(100);
            var pts = new List<Vector3d>();
            for (int i = 0; i < 500; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 6.283185307 * rnd.NextDouble(), h = Math.Sqrt(1 - z * z);
                pts.Add(new Vector3d(h * Math.Cos(a), h * Math.Sin(a), z));
            }
            for (int i = 0; i < 500 * strays; ++i)
                pts.Add(2 * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1));
            var pn = new PointCloudNormals(pts);
            Assert.True(pn.Compute(), pn.Status.ToString());
            for (int i = 0; i < 500; ++i)
                Assert.True(pn.Normals[i].Dot(pts[i]) > 0);
        }

        [Fact]
        public void PointTree_NearestMatchesBruteForce()
        {
            // clustered points with duplicates and ties (a lattice), an outlier far away, and a flat sampling
            var rnd = new Random(8);
            var pts = new List<Vector3d>();
            for (int x = 0; x < 6; ++x) for (int y = 0; y < 6; ++y) for (int z = 0; z < 3; ++z) pts.Add(new Vector3d(x, y, z));
            for (int i = 0; i < 150; ++i) pts.Add(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), 0));
            pts.Add(pts[5]); pts.Add(pts[5]);
            AssertNearest(pts.ToArray(), 12);
            // a volume sampling, and a sampling with a far outlier (one huge cell)
            var volume = Enumerable.Range(0, 700).Select(i => new Vector3d(5 * rnd.NextDouble(), 2 * rnd.NextDouble(), 9 * rnd.NextDouble())).ToList();
            AssertNearest(volume.ToArray(), 16);
            volume.Add(new Vector3d(1e4, -5e3, 300));
            AssertNearest(volume.ToArray(), 16);
            // a dense cluster and a sparse background: the k-th distance of the sparse points is several cells
            for (int seed = 0; seed < 4; ++seed) {
                var mixed = Enumerable.Range(0, 500).Select(i => new Vector3d(0.5 * rnd.NextDouble(), 0.5 * rnd.NextDouble(), 0.5 * rnd.NextDouble())).ToList();
                mixed.AddRange(Enumerable.Range(0, 60 + 20 * seed).Select(i => new Vector3d(30 * rnd.NextDouble(), 30 * rnd.NextDouble(), 30 * rnd.NextDouble())));
                AssertNearest(mixed.ToArray(), 8 + 4 * seed);
            }
        }

        static void AssertNearest(Vector3d[] p, int k)
        {
            var grid = new PointCloudNormals.PointTree(p);
            var index = new int[k]; var dist2 = new double[k];
            for (int i = 0; i < p.Length; ++i) {
                grid.Nearest(i, k, index, dist2);
                var expected = Enumerable.Range(0, p.Length).OrderBy(j => (p[j] - p[i]).LengthSquared).ThenBy(j => j).Take(k).ToArray();
                Assert.Equal(expected, index);
                for (int j = 0; j < k; ++j) Assert.Equal((p[expected[j]] - p[i]).LengthSquared, dist2[j]);
            }
        }
    }
}
