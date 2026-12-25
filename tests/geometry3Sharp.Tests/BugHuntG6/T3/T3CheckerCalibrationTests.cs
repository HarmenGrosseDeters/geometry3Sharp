using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T3
{
    /// <summary>
    /// Calibration suite for Bug Hunt Wave T3:
    /// 1. 20 known-answer cases covering all 8 target classes, side outputs by content, fixed
    ///    constraints, multi-step chains (second pass on same object, reduce-after-remesh, boolean
    ///    consumability), and UTM x = 500000 -> MUST produce 0 / 20 false alarms.
    /// 2. 5 clean baseline targets corresponding to 5 planted faults in 5 different library files
    ///    (including a small single-vertex/patch fault and side-output faults).
    /// </summary>
    public class T3CheckerCalibrationTests
    {
        readonly ITestOutputHelper output;
        public T3CheckerCalibrationTests(ITestOutputHelper o) { output = o; }

        internal static DMesh3 MakeSubdividedBox(Vector3d lo, Vector3d hi, int div = 4, bool withAttributes = false)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(0.5 * (lo + hi), 0.5 * (hi - lo)),
                EdgeVertices = div + 1,
                NoSharedVertices = false
            };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            if (withAttributes) AttachSmoothAttributesAndFaceGroups(m, lo, hi);
            return m;
        }

        internal static DMesh3 MakeSphere(double radius, int edgeVerts = 8, bool withAttributes = false)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            if (withAttributes) {
                var lo = new Vector3d(-radius, -radius, -radius);
                var hi = new Vector3d(+radius, +radius, +radius);
                AttachSmoothAttributesAndFaceGroups(m, lo, hi, hemisphereGroups: true);
            }
            return m;
        }

        internal static DMesh3 MakeTorus(double majorR, double minorR, int nMaj = 18, int nMin = 12)
        {
            var m = new DMesh3(false, false, false, false);
            var vid = new int[nMaj, nMin];
            for (int i = 0; i < nMaj; ++i) {
                double u = 2.0 * Math.PI * i / nMaj;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nMin; ++j) {
                    double v = 2.0 * Math.PI * j / nMin;
                    double r = majorR + minorR * Math.Cos(v);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < nMaj; ++i) {
                int in1 = (i + 1) % nMaj;
                for (int j = 0; j < nMin; ++j) {
                    int jn1 = (j + 1) % nMin;
                    m.AppendTriangle(vid[i, j], vid[in1, j], vid[in1, jn1]);
                    m.AppendTriangle(vid[i, j], vid[in1, jn1], vid[i, jn1]);
                }
            }
            return m;
        }

        internal static DMesh3 MakeOpenGrid(double sx, double sy, int nx, int ny, bool withAttributes = false)
        {
            var m = new DMesh3(false, false, false, false);
            var vid = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix)
                for (int iy = 0; iy <= ny; ++iy)
                    vid[ix, iy] = m.AppendVertex(new Vector3d(sx * ix / nx, sy * iy / ny, 0.0));
            for (int ix = 0; ix < nx; ++ix)
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            if (withAttributes) {
                m.EnableVertexNormals(Vector3f.AxisZ);
                m.EnableVertexColors(Vector3f.Zero);
                m.EnableVertexUVs(Vector2f.Zero);
                m.EnableTriangleGroups(0);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    float u = (float)(p.x / sx), vv = (float)(p.y / sy);
                    m.SetVertexNormal(v, Vector3f.AxisZ);
                    m.SetVertexColor(v, new Vector3f(u, vv, 0.5f));
                    m.SetVertexUV(v, new Vector2f(u, vv));
                }
                foreach (int tid in m.TriangleIndices()) {
                    Vector3d c = m.GetTriCentroid(tid);
                    m.SetTriangleGroup(tid, c.x < 0.5 * sx ? 1 : 2);
                }
            }
            return m;
        }

        internal static DMesh3 MakeOpenSquareWithHole(double outerSize, double holeSize, int ringDiv = 4)
        {
            // Planar annulus with 2 boundary loops (outer square + inner square hole)
            var m = new DMesh3(false, false, false, false);
            double ho = 0.5 * outerSize, hi = 0.5 * holeSize;
            int n = ringDiv * 4;
            int[] outer = new int[n], inner = new int[n];
            for (int i = 0; i < n; ++i) {
                Vector2d dir = SquarePerimeter(i, ringDiv);
                outer[i] = m.AppendVertex(new Vector3d(ho * dir.x, ho * dir.y, 0.0));
                inner[i] = m.AppendVertex(new Vector3d(hi * dir.x, hi * dir.y, 0.0));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(inner[i], outer[i], outer[j]);
                m.AppendTriangle(inner[i], outer[j], inner[j]);
            }
            return m;
        }

        static Vector2d SquarePerimeter(int idx, int perSide)
        {
            int side = idx / perSide;
            double t = -1.0 + 2.0 * (idx % perSide) / perSide;
            if (side == 0) return new Vector2d(t, -1.0);
            if (side == 1) return new Vector2d(1.0, t);
            if (side == 2) return new Vector2d(-t, 1.0);
            return new Vector2d(-1.0, -t);
        }

        internal static void AttachSmoothAttributesAndFaceGroups(DMesh3 m, Vector3d lo, Vector3d hi, bool hemisphereGroups = false)
        {
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexColors(Vector3f.Zero);
            m.EnableVertexUVs(Vector2f.Zero);
            m.EnableTriangleGroups(0);
            MeshNormals.QuickCompute(m);
            Vector3d ext = hi - lo;
            if (ext.x <= 0) ext.x = 1; if (ext.y <= 0) ext.y = 1; if (ext.z <= 0) ext.z = 1;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                float rx = (float)((p.x - lo.x) / ext.x);
                float ry = (float)((p.y - lo.y) / ext.y);
                float rz = (float)((p.z - lo.z) / ext.z);
                m.SetVertexColor(v, new Vector3f(rx, ry, rz));
                m.SetVertexUV(v, new Vector2f(rx, ry));
            }
            foreach (int tid in m.TriangleIndices()) {
                if (hemisphereGroups) {
                    Vector3d c = m.GetTriCentroid(tid);
                    m.SetTriangleGroup(tid, c.z >= 0.5 * (lo.z + hi.z) ? 10 : 20);
                } else {
                    Vector3d n = m.GetTriNormal(tid);
                    int g = Math.Abs(n.x) >= Math.Abs(n.y) && Math.Abs(n.x) >= Math.Abs(n.z) ? (n.x > 0 ? 1 : 2)
                          : (Math.Abs(n.y) >= Math.Abs(n.z) ? (n.y > 0 ? 3 : 4) : (n.z > 0 ? 5 : 6));
                    m.SetTriangleGroup(tid, g);
                }
            }
        }

        [Fact]
        public void Calibration_01_TwentyKnownT3Cases_ZeroFalseAlarms()
        {
            int passed = 0;
            var failures = new List<string>();
            Action<string, T3IndependentOracle.CheckResult> expectPass = (name, cr) => {
                output.WriteLine($"[KA {name}] ok={cr.Passed} r2i={cr.ResToInMax:G4} i2r={cr.InToResMax:G4} tris={cr.InputTopo.Components.Count}c/{cr.ResultTopo.Components.Count}c fail='{cr.Failure}'");
                if (cr.Passed) passed++;
                else failures.Add($"{name}: {cr.Failure}");
            };

            // 1. Reducer: ReduceToTriangleCount + MaxDeviation + PreventSelfIntersections on smooth sphere + Boolean consumable
            {
                DMesh3 input = MakeSphere(1.0, 9);
                DMesh3 work = new DMesh3(input);
                var r = new Reducer(work) { MaxDeviation = 0.02, PreventSelfIntersections = true };
                r.ReduceToTriangleCount(input.TriangleCount / 3);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA01_Reducer_Sphere", MaxResToIn = 0.02 };
                expectPass("01_Reducer_Sphere", T3IndependentOracle.Verify(input, work, exp));
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(work, "KA01"));
            }

            // 2. Reducer: MaxDeviationTwoSided + groups, normals, colors, UVs BY CONTENT on subdivided box
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 5, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var cons = new MeshConstraints();
                MeshConstraintUtil.FixAllGroupBoundaryEdges(cons, work, true);
                var r = new Reducer(work) { MaxDeviation = 0.01, MaxDeviationTwoSided = true, PreventSelfIntersections = true };
                r.SetExternalConstraints(cons);
                r.ReduceToTriangleCount(60);
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA02_Reducer_AttrsTwoSided", MaxResToIn = 0.01, MaxInToRes = 0.01,
                    CheckGroupsByContent = true, CheckVertexNormalsByContent = true,
                    CheckVertexColorsByContent = true, CheckVertexUVsByContent = true
                };
                expectPass("02_Reducer_AttrsTwoSided", T3IndependentOracle.Verify(input, work, exp));
            }

            // 3. Reducer: ReduceToMaxQuadricError on 2-part spheres
            {
                DMesh3 input = MakeSphere(1.0, 7);
                DMesh3 s2 = MakeSphere(0.7, 7);
                MeshTransforms.Translate(s2, new Vector3d(3.0, 0, 0));
                MeshEditor.Append(input, s2);
                DMesh3 work = new DMesh3(input);
                var r = new Reducer(work) { PreventSelfIntersections = true };
                r.ReduceToMaxQuadricError(1e-4);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA03_Reducer_TwoParts" };
                expectPass("03_Reducer_TwoParts", T3IndependentOracle.Verify(input, work, exp));
            }

            // 4. Reducer: Open grid with pinned corners & preserved boundary + UVs/colors/normals BY CONTENT
            {
                DMesh3 input = MakeOpenGrid(2.0, 2.0, 6, 6, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var cons = new MeshConstraints();
                MeshConstraintUtil.FixAllBoundaryEdges(cons, work);
                var r = new Reducer(work) { MaxDeviation = 0.005, PreventSelfIntersections = true };
                r.SetExternalConstraints(cons);
                r.ReduceToEdgeLength(0.6);
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA04_Reducer_OpenPinned", MaxResToIn = 0.005,
                    PinnedVertexPositions = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 2, 0), new Vector3d(0, 2, 0) },
                    CheckVertexNormalsByContent = true, CheckGroupsByContent = true, GroupBorderMargin = 0.15
                };
                expectPass("04_Reducer_OpenPinned", T3IndependentOracle.Verify(input, work, exp));
            }

            // 5. Reducer: Second pass on the SAME Reducer object (judge after EVERY step!)
            {
                DMesh3 input = MakeSphere(1.0, 8);
                DMesh3 work = new DMesh3(input);
                var r = new Reducer(work) { MaxDeviation = 0.025, PreventSelfIntersections = true };
                r.ReduceToTriangleCount(input.TriangleCount / 2);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA05_Reducer_Step1", MaxResToIn = 0.025 };
                var c1 = T3IndependentOracle.Verify(input, work, exp);
                Assert.True(c1.Passed, c1.Failure);
                r.ReduceToTriangleCount(input.TriangleCount / 4);
                exp.MethodName = "KA05_Reducer_Step2";
                expectPass("05_Reducer_TwoPasses", T3IndependentOracle.Verify(input, work, exp));
            }

            // 6. PartitionedReducer: dense sphere forcing UsedPartition == true + Boolean consumable
            {
                DMesh3 input = MakeSphere(1.0, 12);
                var pr = new PartitionedReducer { MinTriangles = 200, MaxThreads = 4, Configure = r => { r.PreventSelfIntersections = true; } };
                DMesh3 res = pr.Reduce(input, 1e-4);
                Assert.True(pr.UsedPartition);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA06_PartitionedReducer_Sphere" };
                expectPass("06_PartitionedReducer_Sphere", T3IndependentOracle.Verify(input, res, exp));
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(res, "KA06"));
            }

            // 7. PartitionedReducer: with FeatureAngle + PreventSelfIntersections configured via Configure callback
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), div: 8);
                var pr = new PartitionedReducer { MinTriangles = 200, MaxThreads = 4, Configure = r => { r.FeatureAngle = 30.0; r.PreventSelfIntersections = true; } };
                DMesh3 res = pr.Reduce(input, 1e-2);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA07_PartitionedReducer_Box" };
                expectPass("07_PartitionedReducer_Box", T3IndependentOracle.Verify(input, res, exp));
            }

            // 8. Remesher: ApplySafePreset + PreserveBoundaryAndFeatures + MaxDeviation on box + ClosedVolumeRatio + Boolean
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 3);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.45);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                rem.MaxDeviation = 0.01;
                for (int p = 0; p < 6; ++p) rem.BasicRemeshPass();
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA08_Remesher_BoxSafe", MaxResToIn = 0.01,
                    PinnedVertexPositions = new List<Vector3d> { Vector3d.Zero, new Vector3d(2, 2, 2) },
                    PreservedEdgeSegments = new List<Tuple<Vector3d, Vector3d>> { Tuple.Create(Vector3d.Zero, new Vector3d(2, 0, 0)) }
                };
                var cr = T3IndependentOracle.Verify(input, work, exp);
                expectPass("08_Remesher_BoxSafe", cr);
                double indepRatio = cr.ResultTopo.TotalSignedVolume / cr.InputTopo.TotalSignedVolume;
                Assert.True(Math.Abs(rem.ClosedVolumeRatio - indepRatio) < 1e-3, $"ClosedVolumeRatio={rem.ClosedVolumeRatio} vs indep={indepRatio}");
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(work, "KA08"));
            }

            // 9. Remesher: Attributes BY CONTENT (groups, vertex normals, vertex colors, vertex UVs) on smooth sphere
            {
                DMesh3 input = MakeSphere(1.5, 7, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.35);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.FixAllGroupBoundaryEdges(rem, false);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 5; ++p) rem.BasicRemeshPass();
                MeshNormals.QuickCompute(work);
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA09_Remesher_Attrs",
                    CheckGroupsByContent = true, GroupBorderMargin = 0.08,
                    CheckVertexNormalsByContent = true, CheckVertexColorsByContent = true, ColorTol = 0.12,
                    CheckVertexUVsByContent = true, UVTol = 0.12
                };
                expectPass("09_Remesher_Attrs", T3IndependentOracle.Verify(input, work, exp));
            }

            // 10. Multi-step chain: Remesher pass 1..4 -> check -> pass 5..7 -> check -> Reducer -> check -> Boolean!
            {
                DMesh3 input = MakeSphere(1.0, 6);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.25);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 4; ++p) rem.BasicRemeshPass();
                var c1 = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation { MethodName = "KA10_Step1_Remesh" });
                Assert.True(c1.Passed, c1.Failure);

                for (int p = 0; p < 3; ++p) rem.BasicRemeshPass();
                var c2 = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation { MethodName = "KA10_Step2_Remesh" });
                Assert.True(c2.Passed, c2.Failure);

                DMesh3 afterRemesh = new DMesh3(work);
                var red = new Reducer(work) { MaxDeviation = 0.02, PreventSelfIntersections = true };
                red.ReduceToTriangleCount(work.TriangleCount / 2);
                var c3 = T3IndependentOracle.Verify(afterRemesh, work, new T3IndependentOracle.MethodExpectation { MethodName = "KA10_Step3_Reduce", MaxResToIn = 0.02 });
                expectPass("10_Chain_RemeshReduceBool", c3);
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(work, "KA10"));
            }

            // 11. Remesher: genus-1 torus keeps genus = 1 (Euler = 0)
            {
                DMesh3 input = MakeTorus(2.0, 0.6, 16, 10);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.35);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 5; ++p) rem.BasicRemeshPass();
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA11_Remesher_Torus" };
                expectPass("11_Remesher_Torus", T3IndependentOracle.Verify(input, work, exp));
            }

            // 12. Remesher: open annulus (2 boundary loops) with FixAllBoundaryEdges keeps both loops & exact boundary edges
            {
                DMesh3 input = MakeOpenSquareWithHole(4.0, 1.5, ringDiv: 4);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.45);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.FixAllBoundaryEdges(rem);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 5; ++p) rem.BasicRemeshPass();
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA12_Remesher_Annulus",
                    PinnedVertexPositions = new List<Vector3d> { new Vector3d(-2, -2, 0), new Vector3d(0.75, 0.75, 0) }
                };
                expectPass("12_Remesher_Annulus", T3IndependentOracle.Verify(input, work, exp));
            }

            // 13. Remesher: UTM x = 500000 shifted box
            {
                DMesh3 input = MakeSubdividedBox(new Vector3d(500000, -40, 10), new Vector3d(500002, -38, 12), div: 3);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.5);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 5; ++p) rem.BasicRemeshPass();
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA13_Remesher_UTM",
                    PinnedVertexPositions = new List<Vector3d> { new Vector3d(500000, -40, 10), new Vector3d(500002, -38, 12) }
                };
                expectPass("13_Remesher_UTM", T3IndependentOracle.Verify(input, work, exp));
            }

            // 14. RemesherPro: FastestRemesh on sphere
            {
                DMesh3 input = MakeSphere(1.0, 6);
                DMesh3 work = new DMesh3(input);
                var rem = new RemesherPro(work);
                rem.SetTargetEdgeLength(0.3);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                rem.FastestRemesh(8);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA14_RemesherPro_Fastest" };
                expectPass("14_RemesherPro_Fastest", T3IndependentOracle.Verify(input, work, exp));
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(work, "KA14"));
            }

            // 15. RemesherPro: SharpEdgeReprojectionRemesh on box
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 3);
                DMesh3 work = new DMesh3(input);
                var rem = new RemesherPro(work);
                rem.SetTargetEdgeLength(0.45);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                rem.SharpEdgeReprojectionRemesh(5, 2);
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA15_RemesherPro_Sharp",
                    PinnedVertexPositions = new List<Vector3d> { Vector3d.Zero, new Vector3d(2, 2, 2) }
                };
                expectPass("15_RemesherPro_Sharp", T3IndependentOracle.Verify(input, work, exp));
            }

            // 16. GuardedRemesh.Remesh on thin box plate
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 0.3), div: 3);
                DMesh3 work = new DMesh3(input);
                var st = GuardedRemesh.Remesh(work, 0.4, out GuardedRemeshReport rep);
                Assert.True(st == GuardedRemeshStatus.Unguarded || st == GuardedRemeshStatus.GuardedRerun || st == GuardedRemeshStatus.GuardedRegionRerun);
                Assert.False(rep.Loss.SurfaceLost);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA16_GuardedRemesh_ThinPlate" };
                var cr = T3IndependentOracle.Verify(input, work, exp);
                expectPass("16_GuardedRemesh_ThinPlate", cr);
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(work, "KA16"));
            }

            // 17. GuardedRemesh.Run with redoCollapsedParts on 2-part big + small box
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), div: 2);
                MeshEditor.Append(input, MakeSubdividedBox(new Vector3d(5.0, 0, 0), new Vector3d(5.6, 0.6, 0.6), div: 2));
                DMesh3 work = new DMesh3(input);
                var st = GuardedRemesh.Run(work,
                    m => { var r = new Remesher(m); r.SetTargetEdgeLength(0.8); r.SetProjectionTarget(MeshProjectionTarget.Auto(input)); MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30); return r; },
                    r => { for (int i = 0; i < 6; ++i) r.BasicRemeshPass(); },
                    0, GuardedRemesh.DefaultMaxRerunWork, true, out _, out GuardedRemeshReport rep);
                Assert.Equal(0, rep.CollapsedParts);
                var exp = new T3IndependentOracle.MethodExpectation { MethodName = "KA17_GuardedRemesh_TwoParts" };
                expectPass("17_GuardedRemesh_TwoParts", T3IndependentOracle.Verify(input, work, exp));
            }

            // 18. CertifiedRemesher on smooth sphere (both-way <= MaxBallRadius, Violations.Total == 0, Boolean consumable)
            {
                DMesh3 input = MakeSphere(1.0, 8);
                var crOp = new CertifiedRemesher { MaxBallRadius = 0.25 };
                crOp.Compute(input);
                Assert.Equal(CertifiedRemesher.ResultStatus.Certified, crOp.Status);
                Assert.Equal(0, crOp.Violations.Total);
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA18_CertifiedRemesher_Sphere", MaxResToIn = 0.25, MaxInToRes = 0.25
                };
                expectPass("18_CertifiedRemesher_Sphere", T3IndependentOracle.Verify(input, crOp.Result, exp));
                Assert.Equal("", T3IndependentOracle.VerifyBooleanConsumable(crOp.Result, "KA18"));
            }

            // 19. RemeshQualityPass (TwoSided = true) on remeshed sphere -> MinAngleAfter >= MinAngleBefore, reported angles exact!
            {
                DMesh3 input = MakeSphere(1.0, 8);
                DMesh3 remeshed = new DMesh3(input);
                var rem = new Remesher(remeshed);
                rem.SetTargetEdgeLength(0.32);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 4; ++p) rem.BasicRemeshPass();

                double beforeMinAngle = T3IndependentOracle.AnalyzeTopology(remeshed, new T3IndependentOracle.TriMeshData(remeshed, false)).MinAngleDeg;
                var qpass = new RemeshQualityPass(remeshed, input) { MaxDeviation = 0.04, TwoSided = true, PreventSelfIntersections = true };
                RemeshQualityResult qr = qpass.Compute();
                Assert.True(qr.Status == RemeshQualityStatus.Improved || qr.Status == RemeshQualityStatus.Unchanged);
                Assert.True(qr.MinAngleAfter >= qr.MinAngleBefore - 1e-12);
                double afterMinAngle = T3IndependentOracle.AnalyzeTopology(remeshed, new T3IndependentOracle.TriMeshData(remeshed, false)).MinAngleDeg;
                Assert.True(Math.Abs(qr.MinAngleBefore - beforeMinAngle) < 1e-5, $"MinAngleBefore={qr.MinAngleBefore} vs indep={beforeMinAngle}");
                Assert.True(Math.Abs(qr.MinAngleAfter - afterMinAngle) < 1e-5, $"MinAngleAfter={qr.MinAngleAfter} vs indep={afterMinAngle}");
                int totalOps = qr.Flips + qr.Collapses + qr.Splits + qr.Relocations + qr.CreaseInsertions + qr.CreaseRemovals;
                Assert.Equal(qr.Status == RemeshQualityStatus.Improved, totalOps > 0);

                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA19_RemeshQualityPass_TwoSided",
                    MaxResToIn = qr.ResultWithinBand ? 0.04 : double.PositiveInfinity,
                    MaxInToRes = (qr.ResultWithinBand && qpass.TwoSided) ? 0.04 : double.PositiveInfinity
                };
                expectPass("19_RemeshQualityPass_TwoSided", T3IndependentOracle.Verify(input, remeshed, exp));
            }

            // 20. RegionRemesher on one face group of subdivided box -> VerifyRegionIdMaps + groups BY CONTENT!
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 4, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var face1Tris = new List<int>();
                foreach (int tid in work.TriangleIndices())
                    if (work.GetTriangleGroup(tid) == 1) face1Tris.Add(tid);
                var rr = new RegionRemesher(work, face1Tris.ToArray());
                rr.SetTargetEdgeLength(0.35);
                rr.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rr.SetSubmeshGroupID(1);
                for (int p = 0; p < 5; ++p) rr.BasicRemeshPass();
                Assert.True(rr.BackPropropagate());
                Assert.Equal("", T3IndependentOracle.VerifyRegionIdMaps(rr));
                var exp = new T3IndependentOracle.MethodExpectation {
                    MethodName = "KA20_RegionRemesher_BoxFace", MaxResToIn = 0.005, MaxInToRes = 0.005,
                    CheckGroupsByContent = true, GroupBorderMargin = 0.02
                };
                expectPass("20_RegionRemesher_BoxFace", T3IndependentOracle.Verify(input, work, exp));
            }

            Assert.True(failures.Count == 0, string.Join("\n", failures));
            Assert.Equal(20, passed);
        }

        [Fact]
        public void Calibration_02_PlantedFaultTargets_CleanBaseline()
        {
            // PF1 target (mesh/Reducer.Collapse.cs): Reducer MaxDeviation = 0.01 on subdivided box
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 5);
                DMesh3 work = new DMesh3(input);
                var r = new Reducer(work) { MaxDeviation = 0.01, PreventSelfIntersections = true };
                r.ReduceToTriangleCount(60);
                var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                    MethodName = "PF1_Reducer", MaxResToIn = 0.01
                });
                output.WriteLine($"[PF1 clean] ok={cr.Passed} r2i={cr.ResToInMax:G5} tris={work.TriangleCount} fail='{cr.Failure}'");
                Assert.True(cr.Passed, cr.Failure);
            }

            // PF2 target (mesh/Remesher.Moves.cs): side-output vertex color content check on Remesher
            {
                DMesh3 input = MakeSphere(1.5, 7, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var rem = new Remesher(work);
                rem.SetTargetEdgeLength(0.35);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.FixAllGroupBoundaryEdges(rem, false);
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 4; ++p) rem.BasicRemeshPass();
                var cr = T3IndependentOracle.Verify(input, work, new T3IndependentOracle.MethodExpectation {
                    MethodName = "PF2_Remesher_Color", CheckVertexColorsByContent = true, ColorTol = 0.12
                });
                output.WriteLine($"[PF2 clean] ok={cr.Passed} tris={work.TriangleCount} fail='{cr.Failure}'");
                Assert.True(cr.Passed, cr.Failure);
            }

            // PF3 target (mesh/RegionRemesher.cs): side-output ID map content check
            {
                DMesh3 input = MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 2), div: 4, withAttributes: true);
                DMesh3 work = new DMesh3(input);
                var face1 = new List<int>();
                foreach (int tid in work.TriangleIndices()) if (work.GetTriangleGroup(tid) == 1) face1.Add(tid);
                var rr = new RegionRemesher(work, face1.ToArray());
                rr.SetTargetEdgeLength(0.35);
                rr.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rr.SetSubmeshGroupID(1);
                for (int p = 0; p < 4; ++p) rr.BasicRemeshPass();
                Assert.True(rr.BackPropropagate());
                string idErr = T3IndependentOracle.VerifyRegionIdMaps(rr);
                output.WriteLine($"[PF3 clean] idErr='{idErr}' subVerts={rr.Region.SubMesh.VertexCount}");
                Assert.Equal("", idErr);
            }

            // PF4 target (mesh_ops/CertifiedRemesher.cs): small single-vertex spike on Certified sphere
            {
                DMesh3 input = MakeSphere(1.0, 8);
                var op = new CertifiedRemesher { MaxBallRadius = 0.25 };
                op.Compute(input);
                Assert.Equal(CertifiedRemesher.ResultStatus.Certified, op.Status);
                var cr = T3IndependentOracle.Verify(input, op.Result, new T3IndependentOracle.MethodExpectation {
                    MethodName = "PF4_CertifiedRemesher", MaxResToIn = 0.25, MaxInToRes = 0.25
                });
                output.WriteLine($"[PF4 clean] ok={cr.Passed} r2i={cr.ResToInMax:G5} i2r={cr.InToResMax:G5} tris={op.Result.TriangleCount} fail='{cr.Failure}'");
                Assert.True(cr.Passed, cr.Failure);
            }

            // PF5 target (mesh_ops/RemeshQualityPass.cs): side-output reported MinAngleAfter accuracy
            {
                DMesh3 input = MakeSphere(1.0, 8);
                DMesh3 remeshed = new DMesh3(input);
                var rem = new Remesher(remeshed);
                rem.SetTargetEdgeLength(0.32);
                rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                rem.ApplySafePreset();
                rem.PreventNormalFlips = true;
                for (int p = 0; p < 4; ++p) rem.BasicRemeshPass();
                var qp = new RemeshQualityPass(remeshed, input) { MaxDeviation = 0.04, TwoSided = true, PreventSelfIntersections = true };
                var qr = qp.Compute();
                double actualAfter = T3IndependentOracle.AnalyzeTopology(remeshed, new T3IndependentOracle.TriMeshData(remeshed, false)).MinAngleDeg;
                output.WriteLine($"[PF5 clean] st={qr.Status} reportedAfter={qr.MinAngleAfter:F4} actualAfter={actualAfter:F4}");
                Assert.True(Math.Abs(qr.MinAngleAfter - actualAfter) < 1e-5);
            }
        }
    }
}
