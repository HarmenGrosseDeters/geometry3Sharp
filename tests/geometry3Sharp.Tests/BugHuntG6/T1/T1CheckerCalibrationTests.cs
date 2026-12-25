using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Step 1 calibration and proof suite for the upgraded T1IndependentOracle
    /// (issue #3930 comment 8068949601 Step 1a-1f):
    /// 1. Exact agreement between sorted-axis SurfaceDistanceBothWays and naive all-pairs PointTriangleDistSq.
    /// 2. 10/10 planted faults on a right result (ball r=2 + ball r=0.3, plus two-box gap and thin plate),
    ///    verifying Step 1e (every fault genuinely alters the mesh) and catching all 10.
    /// 3. 0/20 false alarms on 20 known-answer cases across T1 methods using each method's own MethodLimit.
    /// 4. CheckExactIntersections on >4,000 triangles (4,344 triangles): checks cleanly, catches a planted crossing,
    ///    and throws if an explicit cap is exceeded (never skips silently).
    /// </summary>
    public class T1CheckerCalibrationTests
    {
        readonly ITestOutputHelper output;
        public T1CheckerCalibrationTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 MakeTwoBalls(int nBig = 8, int nSmall = 6)
        {
            DMesh3 big = T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, nBig);
            DMesh3 small = T1TestGeometry.MakeSphere(new Vector3d(3.2, 0, 0), 0.3, nSmall);
            DMesh3 m = new DMesh3(big);
            MeshEditor.Append(m, small);
            return m;
        }

        [Fact]
        public void Step1a_SurfaceDistance_MatchesNaiveAllPairsExact()
        {
            DMesh3 a = MakeTwoBalls(4, 3);
            DMesh3 b = new DMesh3(a);
            MeshTransforms.Translate(b, new Vector3d(0.03, -0.02, 0.015));

            var rep = T1IndependentOracle.SurfaceDistanceBothWays(a, b);

            // Compute exact naive O(P*T) reference with raw PointTriangleDistSq
            double naiveLost = 0.0, naiveAdded = 0.0;
            (double u, double v, double w)[] pts = {
                (1,0,0), (0,1,0), (0,0,1), (0.5,0.5,0), (0,0.5,0.5), (0.5,0,0.5),
                (1.0/3,1.0/3,1.0/3), (2.0/3,1.0/6,1.0/6), (1.0/6,2.0/3,1.0/6), (1.0/6,1.0/6,2.0/3)
            };
            foreach (int t in a.TriangleIndices()) {
                Index3i tv = a.GetTriangle(t);
                Vector3d va = a.GetVertex(tv.a), vb = a.GetVertex(tv.b), vc = a.GetVertex(tv.c);
                foreach (var (u, v, w) in pts) {
                    double d = T1IndependentOracle.BruteForceDistance(b, u * va + v * vb + w * vc);
                    if (d > naiveLost) naiveLost = d;
                }
            }
            foreach (int t in b.TriangleIndices()) {
                Index3i tv = b.GetTriangle(t);
                Vector3d va = b.GetVertex(tv.a), vb = b.GetVertex(tv.b), vc = b.GetVertex(tv.c);
                foreach (var (u, v, w) in pts) {
                    double d = T1IndependentOracle.BruteForceDistance(a, u * va + v * vb + w * vc);
                    if (d > naiveAdded) naiveAdded = d;
                }
            }

            output.WriteLine($"Fast vs Naive: lost={rep.LostMax:R} vs {naiveLost:R}; added={rep.AddedMax:R} vs {naiveAdded:R}");
            Assert.Equal(naiveLost, rep.LostMax);
            Assert.Equal(naiveAdded, rep.AddedMax);
            Assert.Equal(a.TriangleCount * 10, rep.ExpectedSamplesEvaluated);
            Assert.Equal(b.TriangleCount * 10, rep.ActualSamplesEvaluated);
        }

        [Fact]
        public void Step1c_CheckExactIntersections_Over4000Triangles_NeverSkips()
        {
            // Build a 4,344-triangle closed manifold mesh:
            // Sphere(n=19): 6 * 18 * 18 * 2 = 3,888 tris + Sphere(n=7): 6 * 6 * 6 * 2 = 432 tris + Box(2): 12 + Box(2): 12 = 4,344 tris!
            DMesh3 m = T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, 19); // 3,888 tris
            MeshEditor.Append(m, T1TestGeometry.MakeSphere(new Vector3d(3.2, 0, 0), 0.3, 7)); // +432 = 4,320 tris
            MeshEditor.Append(m, T1TestGeometry.MakeGridBox(new Vector3d(-4, 0, 0), new Vector3d(-3, 1, 1), 2)); // +12 = 4,332
            MeshEditor.Append(m, T1TestGeometry.MakeGridBox(new Vector3d(-4, 2, 0), new Vector3d(-3, 3, 1), 2)); // +12 = 4,344
            Assert.Equal(4344, m.TriangleCount);

            var sw = Stopwatch.StartNew();
            var cleanRep = T1IndependentOracle.CheckExactIntersections(m);
            sw.Stop();
            output.WriteLine($"Clean 4,344-tri CheckExactIntersections: {sw.Elapsed.TotalSeconds:F3} s, checked={cleanRep.TrianglesChecked}, SI={cleanRep.TotalIntersections}");
            Assert.Equal(4344, cleanRep.TrianglesChecked);
            Assert.Equal(0, cleanRep.TotalIntersections);

            // Also verify explicit cap throws rather than silently returning 0
            Assert.Throws<InvalidOperationException>(() => T1IndependentOracle.CheckExactIntersections(m, null, maxTriangles: 4000));

            // Plant an exact crossing inside the 4,344-triangle mesh (move one vertex of box 2 into box 1)
            DMesh3 crossing = new DMesh3(m);
            int targetV = -1;
            foreach (int v in crossing.VertexIndices()) {
                Vector3d p = crossing.GetVertex(v);
                if (p.x < -3.5 && p.y > 1.9 && p.y < 2.1 && p.z < 0.1) { targetV = v; break; }
            }
            Assert.True(targetV >= 0);
            crossing.SetVertex(targetV, new Vector3d(-3.5, 0.5, 0.5)); // pierces box 1 cleanly

            var sw2 = Stopwatch.StartNew();
            var faultRep = T1IndependentOracle.CheckExactIntersections(crossing);
            sw2.Stop();
            output.WriteLine($"Faulty 4,344-tri CheckExactIntersections: {sw2.Elapsed.TotalSeconds:F3} s, checked={faultRep.TrianglesChecked}, cross={faultRep.CrossingPairs} ({faultRep.FirstDetail})");
            Assert.Equal(4344, faultRep.TrianglesChecked);
            Assert.True(faultRep.CrossingPairs > 0, "Failed to detect crossing in 4,344-triangle mesh");

            // Also time SurfaceDistanceBothWays on 4,344 triangles
            var sw3 = Stopwatch.StartNew();
            var sd = T1IndependentOracle.SurfaceDistanceBothWays(m, crossing);
            sw3.Stop();
            output.WriteLine($"4,344-tri SurfaceDistanceBothWays: {sw3.Elapsed.TotalSeconds:F3} s, {sd}");
            Assert.True(sd.AddedMax >= 0.499, $"Expected added distance ~0.5 for vertex pulled to box center, got {sd.AddedMax:R}");
        }

        [Fact]
        public void Step1f_TenPlantedFaults_AllTenDetected()
        {
            DMesh3 twoBalls = MakeTwoBalls(8, 6);
            double diagBalls = T1IndependentOracle.Bounds(twoBalls).diag;
            // Documented tolerance of topology-preserving repair (AutoRepair with PostRepairCleanup: 1e-4 * diag ≈ 7.8e-4)
            var ballsLimit = T1IndependentOracle.MethodLimits.AutoRepair(diagBalls, postRepairCleanup: true);

            var cases = new List<(string name, DMesh3 expected, DMesh3 faulty, T1IndependentOracle.MethodLimit limit)>();

            // 1. Moved by 0.02
            {
                DMesh3 f = new DMesh3(twoBalls);
                MeshTransforms.Translate(f, new Vector3d(0.02, 0, 0));
                cases.Add(("01_Moved_0.02", twoBalls, f, ballsLimit));
            }

            // 2. Scaled by 1.002 (radius 2 -> 2.004, surface shift 0.004, volume +0.601%)
            {
                DMesh3 f = new DMesh3(twoBalls);
                MeshTransforms.Scale(f, 1.002);
                cases.Add(("02_Scaled_1.002", twoBalls, f, ballsLimit));
            }

            // 3. One corner dented by 0.8
            {
                DMesh3 f = new DMesh3(twoBalls);
                int bestV = -1; double bestDot = double.MinValue;
                foreach (int v in f.VertexIndices()) {
                    Vector3d p = f.GetVertex(v);
                    if (p.x > 2.2) continue; // big ball only
                    double dot = p.x + p.y + p.z;
                    if (dot > bestDot) { bestDot = dot; bestV = v; }
                }
                Vector3d p0 = f.GetVertex(bestV);
                f.SetVertex(bestV, p0 - 0.8 * p0.Normalized);
                cases.Add(("03_CornerDented_0.8", twoBalls, f, ballsLimit));
            }

            // 4. One corner pulled out by 1.6
            {
                DMesh3 f = new DMesh3(twoBalls);
                int bestV = -1; double bestDot = double.MinValue;
                foreach (int v in f.VertexIndices()) {
                    Vector3d p = f.GetVertex(v);
                    if (p.x > 2.2) continue;
                    double dot = p.x + p.y + p.z;
                    if (dot > bestDot) { bestDot = dot; bestV = v; }
                }
                Vector3d p0 = f.GetVertex(bestV);
                f.SetVertex(bestV, p0 + 1.6 * p0.Normalized);
                cases.Add(("04_CornerPulledOut_1.6", twoBalls, f, ballsLimit));
            }

            // 5. Extra ball of radius 0.15
            {
                DMesh3 f = new DMesh3(twoBalls);
                MeshEditor.Append(f, T1TestGeometry.MakeSphere(new Vector3d(0, 2.5, 0), 0.15, 5));
                cases.Add(("05_ExtraBall_0.15", twoBalls, f, ballsLimit));
            }

            // 6. Hollow of radius 0.15 inside the big ball
            {
                DMesh3 f = new DMesh3(twoBalls);
                DMesh3 hollow = T1TestGeometry.MakeSphere(Vector3d.Zero, 0.15, 5);
                hollow.ReverseOrientation();
                MeshEditor.Append(f, hollow);
                cases.Add(("06_Hollow_0.15", twoBalls, f, ballsLimit));
            }

            // 7. Wall of 0.005 inside the solid (closed thin internal void/wall of thickness 0.005)
            {
                DMesh3 f = new DMesh3(twoBalls);
                DMesh3 wall = T1TestGeometry.MakeGridBox(new Vector3d(-1.0, -1.0, -0.0025), new Vector3d(1.0, 1.0, 0.0025), 2);
                wall.ReverseOrientation();
                MeshEditor.Append(f, wall);
                cases.Add(("07_InternalWall_0.005", twoBalls, f, ballsLimit));
            }

            // 8. Gap of 0.02 between two boxes filled
            {
                DMesh3 twoBoxes = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 3);
                MeshEditor.Append(twoBoxes, T1TestGeometry.MakeGridBox(new Vector3d(2.02, 0, 0), new Vector3d(4.02, 2, 2), 3));
                DMesh3 merged = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(4.02, 2, 2), 3);
                double diagBoxes = T1IndependentOracle.Bounds(twoBoxes).diag;
                cases.Add(("08_GapFilled_0.02", twoBoxes, merged, T1IndependentOracle.MethodLimits.AutoRepair(diagBoxes, postRepairCleanup: true)));
            }

            // 9. Plate of 0.01 lost
            {
                DMesh3 withPlate = new DMesh3(twoBalls);
                MeshEditor.Append(withPlate, T1TestGeometry.MakeGridBox(new Vector3d(-0.5, 2.3, -0.005), new Vector3d(0.5, 3.3, 0.005), 2));
                double diagPlate = T1IndependentOracle.Bounds(withPlate).diag;
                cases.Add(("09_PlateLost_0.01", withPlate, new DMesh3(twoBalls), T1IndependentOracle.MethodLimits.AutoRepair(diagPlate, postRepairCleanup: true)));
            }

            // 10. Small ball there twice
            {
                DMesh3 f = new DMesh3(twoBalls);
                MeshEditor.Append(f, T1TestGeometry.MakeSphere(new Vector3d(3.2, 0, 0), 0.3, 6));
                cases.Add(("10_SmallBallTwice", twoBalls, f, ballsLimit));
            }

            int caught = 0;
            foreach (var (name, expected, faulty, limit) in cases) {
                // Step 1e: verify fault actually changes the mesh
                Assert.False(T1IndependentOracle.SameTriangleSet(expected, faulty),
                    $"Planted fault {name} did not change the mesh!");

                string verdict = T1IndependentOracle.VerifyResult(expected, faulty, limit, sampleCount: 100, seed: 700 + caught);
                var sd = T1IndependentOracle.SurfaceDistanceBothWays(expected, faulty);
                output.WriteLine($"Fault {name}: CAUGHT={!string.IsNullOrEmpty(verdict)} | lost={sd.LostMax:G5}, added={sd.AddedMax:G5} | {verdict}");
                if (!string.IsNullOrEmpty(verdict))
                    caught++;
            }

            output.WriteLine($"Planted faults caught: {caught} / {cases.Count}");
            Assert.Equal(10, caught);

            // Also verify Fault 10 (small ball twice) is caught even without CheckIntersections
            // (independently by BOTH ComparePartVolumes and CompareWindingProbes w=2 vs w=1).
            var f10 = cases[9];
            string pv10 = T1IndependentOracle.ComparePartVolumes(f10.expected, f10.faulty, f10.limit);
            string w10 = T1IndependentOracle.CompareWindingProbes(f10.expected, f10.faulty, 100, 799, f10.limit.WindingMargin, true);
            output.WriteLine($"Fault 10 independent checks: partVol='{pv10}' | winding='{w10}'");
            Assert.NotEqual("", pv10);
            Assert.NotEqual("", w10);
        }

        [Fact]
        public void Step1f_TwentyKnownCases_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            int total = 0;

            void CheckCase(string label, DMesh3 expected, DMesh3 actual, T1IndependentOracle.MethodLimit limit, int seed)
            {
                total++;
                var sd = T1IndependentOracle.SurfaceDistanceBothWays(expected, actual);
                string err = T1IndependentOracle.VerifyResult(expected, actual, limit, sampleCount: 100, seed: seed);
                output.WriteLine($"KA {total:D2} [{label}]: {(err == "" ? "PASS" : "FAIL")} | lost={sd.LostMax:G4}/{limit.LostDistLimit:G4}, added={sd.AddedMax:G4}/{limit.AddedDistLimit:G4}{(err == "" ? "" : " | " + err)}");
                if (err != "")
                    failures.Add($"KA {total:D2} [{label}]: {err}");
            }

            // --- 1..5: MeshWindingNumberSolidify (GridSolidify limit = 1 cell) ---
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 2, 2), 3);
                var s = new MeshWindingNumberSolidify(box) { Method = MeshWindingNumberSolidify.Methods.DualContouring, GridResolution = 48, Adaptive = true };
                Assert.True(s.Compute());
                CheckCase("Solidify_DC_Adaptive_Box", box, s.Result,
                    T1IndependentOracle.MethodLimits.GridSolidify("Solidify.DC.Adaptive", s.UsedCellSize, T1IndependentOracle.Bounds(box).diag), 101);
            }
            {
                DMesh3 sphere = T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, 8);
                var s = new MeshWindingNumberSolidify(sphere) { Method = MeshWindingNumberSolidify.Methods.DualContouring, GridResolution = 48, Adaptive = true };
                Assert.True(s.Compute());
                CheckCase("Solidify_DC_Adaptive_Sphere", sphere, s.Result,
                    T1IndependentOracle.MethodLimits.GridSolidify("Solidify.DC.Adaptive", s.UsedCellSize, T1IndependentOracle.Bounds(sphere).diag), 102);
            }
            {
                DMesh3 twoBalls = MakeTwoBalls(8, 6);
                var s = new MeshWindingNumberSolidify(twoBalls) { Method = MeshWindingNumberSolidify.Methods.DualContouring, GridResolution = 64, Adaptive = true };
                Assert.True(s.Compute());
                CheckCase("Solidify_DC_TwoBalls", twoBalls, s.Result,
                    T1IndependentOracle.MethodLimits.GridSolidify("Solidify.DC.Adaptive", s.UsedCellSize, T1IndependentOracle.Bounds(twoBalls).diag), 103);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(new Vector3d(-1, -1, -1), new Vector3d(1, 2, 3), 3);
                var s = new MeshWindingNumberSolidify(box) { Method = MeshWindingNumberSolidify.Methods.MarchingCubes, GridResolution = 48, UseExactWinding = true };
                Assert.True(s.Compute());
                CheckCase("Solidify_MC_ExactWinding_Box", box, s.Result,
                    T1IndependentOracle.MethodLimits.GridSolidify("Solidify.MC", s.UsedCellSize, T1IndependentOracle.Bounds(box).diag, isMarchingCubes: true), 104);
            }
            {
                DMesh3 outer = T1TestGeometry.MakeGridBox(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 2), 3);
                DMesh3 inner = T1TestGeometry.MakeGridBox(new Vector3d(-0.8, -0.8, -0.8), new Vector3d(0.8, 0.8, 0.8), 3);
                inner.ReverseOrientation();
                DMesh3 hollow = new DMesh3(outer);
                MeshEditor.Append(hollow, inner);
                var s = new MeshWindingNumberSolidify(hollow) { Method = MeshWindingNumberSolidify.Methods.DualContouring, GridResolution = 48, Adaptive = true };
                Assert.True(s.Compute());
                CheckCase("Solidify_DC_HollowBox", hollow, s.Result,
                    T1IndependentOracle.MethodLimits.GridSolidify("Solidify.DC.Hollow", s.UsedCellSize, T1IndependentOracle.Bounds(hollow).diag), 105);
            }

            // --- 6..10: MeshRobustRepair (stage-specific limits) ---
            {
                DMesh3 clean = MakeTwoBalls(6, 5);
                var r = new MeshRobustRepair(new DMesh3(clean));
                Assert.True(r.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.PassThrough, r.ResultPath);
                CheckCase("RobustRepair_PassThrough_TwoBalls", clean, r.Mesh,
                    T1IndependentOracle.MethodLimits.ExactInputOrCut("MeshRobustRepair.PassThrough", T1IndependentOracle.Bounds(clean).diag), 106);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 4);
                DMesh3 holed = T1TestGeometry.CarvePatchHole(box, Vector3d.AxisZ, 2);
                var r = new MeshRobustRepair(new DMesh3(holed));
                Assert.True(r.Apply());
                CheckCase("RobustRepair_HoledBox", box, r.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(box).diag, postRepairCleanup: true), 107);
            }
            {
                DMesh3 boxA = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                DMesh3 boxB = T1TestGeometry.MakeGridBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2), 2);
                DMesh3 unionExp = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(3, 2, 2), 2);
                DMesh3 input = new DMesh3(boxA);
                MeshEditor.Append(input, boxB);
                var r = new MeshRobustRepair(input);
                Assert.True(r.Apply());
                double diag = T1IndependentOracle.Bounds(unionExp).diag;
                CheckCase("RobustRepair_ExactResolve_OverlappingBoxes", unionExp, r.Mesh,
                    T1IndependentOracle.MethodLimits.ExactResolve(diag, diag), 108);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(new Vector3d(10000, 20000, 0), new Vector3d(10004, 20004, 4), 3);
                DMesh3 inv = new DMesh3(box);
                inv.ReverseOrientation();
                var r = new MeshRobustRepair(inv);
                Assert.True(r.Apply());
                CheckCase("RobustRepair_InvertedBox_LargeCoords", box, r.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(box).diag, postRepairCleanup: true), 109);
            }
            {
                DMesh3 outer = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 3);
                DMesh3 inner = T1TestGeometry.MakeGridBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3), 3);
                inner.ReverseOrientation();
                DMesh3 hollow = new DMesh3(outer);
                MeshEditor.Append(hollow, inner);
                DMesh3 holed = T1TestGeometry.CarvePatchHole(hollow, Vector3d.AxisZ, 1);
                var r = new MeshRobustRepair(holed);
                Assert.True(r.Apply());
                CheckCase("RobustRepair_HoledHollowBox", hollow, r.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(hollow).diag, postRepairCleanup: true), 110);
            }

            // --- 11..13: MeshAutoRepair ---
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(3, 4, 5), 4);
                DMesh3 holed = T1TestGeometry.CarvePatchHole(box, Vector3d.AxisY, 2);
                var ar = new MeshAutoRepair(new DMesh3(holed)) { PostRepairCleanup = true };
                Assert.True(ar.Apply());
                CheckCase("AutoRepair_HoledBox", box, ar.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(box).diag, ar.EffectiveRepairTolerance, ar.EffectiveMinEdgeLength, true), 111);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 2, 2), 3);
                DMesh3 inv = new DMesh3(box, false, false, false, false);
                inv.ReverseOrientation();
                var ar = new MeshAutoRepair(inv) { PostRepairCleanup = true };
                Assert.True(ar.Apply());
                CheckCase("AutoRepair_InvertedBox", box, ar.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(box).diag, ar.EffectiveRepairTolerance, ar.EffectiveMinEdgeLength, true), 112);
            }
            {
                // Unwelded triangle soup of a clean box
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 3, 4), 2);
                var soup = new DMesh3(false, false, false, false);
                foreach (int t in box.TriangleIndices()) {
                    Index3i tv = box.GetTriangle(t);
                    int a = soup.AppendVertex(box.GetVertex(tv.a));
                    int b = soup.AppendVertex(box.GetVertex(tv.b));
                    int c = soup.AppendVertex(box.GetVertex(tv.c));
                    soup.AppendTriangle(a, b, c);
                }
                var ar = new MeshAutoRepair(soup) { PostRepairCleanup = true };
                Assert.True(ar.Apply());
                CheckCase("AutoRepair_UnweldedBoxSoup", box, ar.Mesh,
                    T1IndependentOracle.MethodLimits.AutoRepair(T1IndependentOracle.Bounds(box).diag, ar.EffectiveRepairTolerance, ar.EffectiveMinEdgeLength, true), 113);
            }

            // --- 14..15: MeshPostRepairCleanup ---
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 2, 2), 3);
                DMesh3 inv = new DMesh3(box);
                inv.ReverseOrientation();
                var cl = new MeshPostRepairCleanup(inv);
                cl.Apply();
                CheckCase("PostRepairCleanup_InvertedBox", box, cl.Mesh,
                    T1IndependentOracle.MethodLimits.PostRepairCleanup(T1IndependentOracle.Bounds(box).diag), 114);
            }
            {
                DMesh3 twoBalls = MakeTwoBalls(6, 5);
                DMesh3 work = new DMesh3(twoBalls);
                var cl = new MeshPostRepairCleanup(work);
                cl.Apply();
                CheckCase("PostRepairCleanup_CleanTwoBalls", twoBalls, cl.Mesh,
                    T1IndependentOracle.MethodLimits.PostRepairCleanup(T1IndependentOracle.Bounds(twoBalls).diag), 115);
            }

            // --- 16..20: Hole Fillers (Minimal, Liepa, Smoothed, Biharmonic, Planar) ---
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5);
                DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99 && p.x > 1.2 && p.x < 2.8 && p.y > 1.2 && p.y < 2.8);
                var loops = new MeshBoundaryLoops(holed);
                Assert.Single(loops.Loops);
                var fill = new MinimalHoleFill(holed, loops[0]);
                Assert.True(fill.Apply());
                CheckCase("MinimalHoleFill_PlanarBoxHole", box, holed,
                    T1IndependentOracle.MethodLimits.HoleFiller("MinimalHoleFill", T1IndependentOracle.Bounds(box).diag), 116);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5);
                DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99 && p.x > 1.2 && p.x < 2.8 && p.y > 1.2 && p.y < 2.8);
                var loops = new MeshBoundaryLoops(holed);
                Assert.Single(loops.Loops);
                var fill = new LiepaHoleFill(holed, loops[0]);
                Assert.True(fill.Apply());
                CheckCase("LiepaHoleFill_PlanarBoxHole", box, holed,
                    T1IndependentOracle.MethodLimits.HoleFiller("LiepaHoleFill", T1IndependentOracle.Bounds(box).diag), 117);
            }
            {
                // 2 full planar rings surround the hole so SmoothedHoleFill's 2-ring stencil lies purely on z=4
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 7);
                DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99 && p.x > 1.35 && p.x < 2.65 && p.y > 1.35 && p.y < 2.65);
                var loops = new MeshBoundaryLoops(holed);
                Assert.Single(loops.Loops);
                var fill = new SmoothedHoleFill(holed, loops[0]) { ConstrainToHoleInterior = true, TargetEdgeLength = 0.7 };
                Assert.True(fill.Apply());
                CheckCase("SmoothedHoleFill_PlanarBoxHole", box, holed,
                    T1IndependentOracle.MethodLimits.HoleFiller("SmoothedHoleFill", T1IndependentOracle.Bounds(box).diag, holeSagittaBound: 1e-3), 118);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5);
                DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99 && p.x > 1.2 && p.x < 2.8 && p.y > 1.2 && p.y < 2.8);
                var loop = new MeshBoundaryLoops(holed)[0];
                var fill = new BiharmonicHoleFill(holed, loop);
                Assert.True(fill.Apply());
                CheckCase("BiharmonicHoleFill_PlanarBoxHole", box, holed,
                    T1IndependentOracle.MethodLimits.HoleFiller("BiharmonicHoleFill", T1IndependentOracle.Bounds(box).diag, holeSagittaBound: 1e-3), 119);
            }
            {
                DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 4);
                DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99 && p.x > 1 && p.x < 3 && p.y > 1 && p.y < 3);
                var loop = new MeshBoundaryLoops(holed)[0];
                var fill = new PlanarHoleFiller(holed);
                fill.SetPlane(new Vector3d(2, 2, 4), Vector3d.AxisZ);
                fill.AddFillLoop(loop);
                Assert.True(fill.Fill());
                CheckCase("PlanarHoleFiller_PlanarBoxHole", box, holed,
                    T1IndependentOracle.MethodLimits.PlanarHoleFiller(T1IndependentOracle.Bounds(box).diag, 4.0), 120);
            }

            Assert.Equal(20, total);
            Assert.True(failures.Count == 0, $"{failures.Count}/20 false alarms:\n" + string.Join("\n", failures));
        }
    }
}
