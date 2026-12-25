using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T2
{
    /// <summary>
    /// Step 3 (Wave T2) calibration tests for T2IndependentOracle (issue #3930 comment 8068949601):
    /// 1. Exact-fraction BigInteger winding self-verification (convex, hollow, UTM, rotated).
    /// 2. 20 known-answer cases across all Wave T2 algorithms: MUST give 0/20 false alarms.
    /// 3. 5 planted-fault test harnesses (matching 5 faults planted in 5 different library files
    ///    in a private unpushed build, including a <0.5% volume loss and a 1% position shift):
    ///    all 5 pass cleanly on unmodified master and are caught when the corresponding fault is planted.
    /// </summary>
    public class T2CheckerCalibrationTests
    {
        readonly ITestOutputHelper output;
        public T2CheckerCalibrationTests(ITestOutputHelper output) { this.output = output; }

        public static DMesh3 MakeBox(Vector3d min, Vector3d max, int subdiv = 2)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            var gen = new GridBox3Generator { Box = new Box3d(center, ext), EdgeVertices = subdiv };
            DMesh3 src = gen.Generate().MakeDMesh();
            var m = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int v in src.VertexIndices()) map[v] = m.AppendVertex(src.GetVertex(v));
            foreach (int t in src.TriangleIndices()) { Index3i tv = src.GetTriangle(t); m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]); }
            return m;
        }

        public static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVerts = 5)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts };
            DMesh3 src = gen.Generate().MakeDMesh();
            var m = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int v in src.VertexIndices()) map[v] = m.AppendVertex(src.GetVertex(v) + center);
            foreach (int t in src.TriangleIndices()) { Index3i tv = src.GetTriangle(t); m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]); }
            return m;
        }

        public static DMesh3 MakeHollowBox(Vector3d min, Vector3d max, double wall, int subdiv = 2)
        {
            DMesh3 outer = MakeBox(min, max, subdiv);
            DMesh3 inner = MakeBox(min + new Vector3d(wall, wall, wall), max - new Vector3d(wall, wall, wall), subdiv);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        public static DMesh3 Transform(DMesh3 src, Matrix3d rot, Vector3d shift)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, rot * m.GetVertex(v) + shift);
            return m;
        }

        [Fact]
        public void Calibration_01_ExactFractionWinding_SelfCheck()
        {
            // Hollow box at UTM coordinates (500000, 500000, 100), rotated 37 deg
            var rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
            var shift = new Vector3d(500000, 500000, 100);
            DMesh3 hb = Transform(MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 1.0, 2), rot, shift);
            var ex = new T2IndependentOracle.ExactSolid(hb);

            // Center of cavity (2,2,2) -> winding must be 0
            Vector3d pCav = rot * new Vector3d(2, 2, 2) + shift;
            Assert.Equal(0, ex.ExactWinding(pCav, out bool onCav));
            Assert.False(onCav);

            // Inside wall (0.5, 2, 2) -> winding must be 1
            Vector3d pWall = rot * new Vector3d(0.5, 2, 2) + shift;
            Assert.Equal(1, ex.ExactWinding(pWall, out bool onWall));
            Assert.False(onWall);

            // Outside (5, 2, 2) -> winding must be 0
            Vector3d pOut = rot * new Vector3d(5, 2, 2) + shift;
            Assert.Equal(0, ex.ExactWinding(pOut, out bool onOut));
            Assert.False(onOut);

            // Exact vertex on surface -> onSurface == true
            Vector3d pVert = hb.GetVertex(hb.VertexIndices().First());
            ex.ExactWinding(pVert, out bool onV);
            Assert.True(onV);
        }

        [Fact]
        public void Calibration_02_TwentyKnownT2Cases_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            void Check(string name, Func<string> body)
            {
                string err = body();
                output.WriteLine($"  KA {name}: {(err == "" ? "OK" : "FAIL -> " + err)}");
                if (err != "") failures.Add($"{name}: {err}");
            }

            DMesh3 boxA = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            DMesh3 boxB = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
            DMesh3 boxTouchFace = MakeBox(new Vector3d(2, 0, 0), new Vector3d(4, 2, 2));
            DMesh3 boxSmall = MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
            DMesh3 hollow = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 0.8);
            DMesh3 sphere = MakeSphere(new Vector3d(1.5, 1.0, 1.0), 1.0, 5);
            var rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 41.0);
            var utm = new Vector3d(500000, 500000, 100);

            // Helper to validate a binary SolidBooleanPipeline case
            string CheckBool(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, double expectedVol, Func<int[], bool> pred, int seed)
            {
                var p = new SolidBooleanPipeline(new[] { a, b }, op);
                if (!p.Compute()) return $"Compute false: {p.Status} {p.Error}";
                if (p.Result == null) return "Result null";
                string cm = T2IndependentOracle.ClosedManifold(p.Result);
                if (cm != "") return cm;
                var si = T2IndependentOracle.CheckExactIntersections(p.Result);
                if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) return $"SI: zero={si.ZeroAreaTriangles} tot={si.TotalIntersections} ({si.FirstDetail})";
                double diag = Math.Max(T2IndependentOracle.Bounds(a).diag, T2IndependentOracle.Bounds(b).diag);
                var lim = T2IndependentOracle.MethodLimits.SolidBooleanPipeline(diag);
                double vol = T2IndependentOracle.SignedVolume(p.Result);
                if (Math.Abs(vol - expectedVol) > lim.TotalVolumeRelTol * Math.Max(expectedVol, 1.0))
                    return $"vol {vol:G10} != {expectedVol:G10}";
                var sc = T2IndependentOracle.EveryPointOnSurfacesOrPlane(p.Result, new[] { a, b });
                if (sc.MaxDist > lim.AddedDistLimit) return $"off-surface {sc.MaxDist:G4} > {lim.AddedDistLimit:G4}";
                return T2IndependentOracle.VerifyBooleanMembershipExact(new[] { a, b }, p.Result, pred, 60, seed, lim.WindingMargin);
            }

            // KA 01: SolidBooleanPipeline Union of overlapping boxes (vol = 12) + additivity check
            Check("01_Pipeline_Union_Additivity", () => {
                string e1 = CheckBool(boxA, boxB, ExactMeshBoolean.Operations.Union, 12.0, w => w[0] > 0 || w[1] > 0, 101);
                if (e1 != "") return e1;
                var pI = new SolidBooleanPipeline(new[] { boxA, boxB }, ExactMeshBoolean.Operations.Intersection);
                if (!pI.Compute()) return "inter failed";
                double vU = 12.0, vI = T2IndependentOracle.SignedVolume(pI.Result);
                double vA = T2IndependentOracle.SignedVolume(boxA), vB = T2IndependentOracle.SignedVolume(boxB);
                if (Math.Abs(vU - (vA + vB - vI)) > 1e-6) return $"additivity failed: {vU} vs {vA}+{vB}-{vI}";
                return "";
            });

            // KA 02: SolidBooleanPipeline Intersection of overlapping boxes (vol = 4)
            Check("02_Pipeline_Intersection", () =>
                CheckBool(boxA, boxB, ExactMeshBoolean.Operations.Intersection, 4.0, w => w[0] > 0 && w[1] > 0, 102));

            // KA 03: SolidBooleanPipeline Difference of overlapping boxes (vol = 4)
            Check("03_Pipeline_Difference", () =>
                CheckBool(boxA, boxB, ExactMeshBoolean.Operations.Difference, 4.0, w => w[0] > 0 && w[1] <= 0, 103));

            // KA 04: SolidBooleanPipeline Difference creating cavity (vol = 7)
            Check("04_Pipeline_CavityDiff", () =>
                CheckBool(boxA, boxSmall, ExactMeshBoolean.Operations.Difference, 7.0, w => w[0] > 0 && w[1] <= 0, 104));

            // KA 05: SolidBooleanPipeline Union of touching-face boxes (vol = 16)
            Check("05_Pipeline_TouchingFaceUnion", () =>
                CheckBool(boxA, boxTouchFace, ExactMeshBoolean.Operations.Union, 16.0, w => w[0] > 0 || w[1] > 0, 105));

            // KA 06: SolidBooleanPipeline Rotated + UTM (x = 500000) Difference (vol = 4)
            Check("06_Pipeline_RotatedUTM_Diff", () => {
                DMesh3 a = Transform(boxA, rot, utm), b = Transform(boxB, rot, utm);
                return CheckBool(a, b, ExactMeshBoolean.Operations.Difference, 4.0, w => w[0] > 0 && w[1] <= 0, 106);
            });

            // KA 07: SolidBooleanPipeline Hollow box minus piercing bar
            Check("07_Pipeline_HollowMinusBar", () => {
                DMesh3 bar = MakeBox(new Vector3d(1.5, 1.5, -0.5), new Vector3d(2.5, 2.5, 4.5));
                // hollow vol = 4^3 - 2.4^3 = 64 - 13.824 = 50.176; bar cuts 2 walls of 1x1x0.8 = 1.6 -> 48.576
                return CheckBool(hollow, bar, ExactMeshBoolean.Operations.Difference, 48.576, w => w[0] > 0 && w[1] <= 0, 107);
            });

            // KA 08: SolidBooleanPipeline with InputRepair (boxA with 1 missing tri)
            Check("08_Pipeline_InputRepair_OpenBox", () => {
                DMesh3 openA = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4);
                int top = openA.TriangleIndices().OrderByDescending(t => openA.GetTriCentroid(t).z).First();
                openA.RemoveTriangle(top, true, false);
                openA = new DMesh3(openA, true);
                var p = new SolidBooleanPipeline(new[] { openA, boxB }, ExactMeshBoolean.Operations.Union) {
                    InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair
                };
                if (!p.Compute()) return $"Compute false: {p.Status} {p.Error}";
                string cm = T2IndependentOracle.ClosedManifold(p.Result);
                if (cm != "") return cm;
                double vol = T2IndependentOracle.SignedVolume(p.Result);
                if (Math.Abs(vol - 12.0) > 1e-4) return $"vol {vol} != 12";
                return T2IndependentOracle.VerifyBooleanMembershipExact(new[] { boxA, boxB }, p.Result, w => w[0] > 0 || w[1] > 0, 60, 108, 1e-4);
            });

            // KA 09: ExactMeshPartition LowestIndexWins (2 overlapping boxes -> mat1=8, mat2=4)
            Check("09_Partition_LowestIndexWins", () => {
                var part = new ExactMeshPartition(new[] { boxA, boxB }) { Rule = PartitionMaterialRule.LowestIndexWins };
                if (!part.Compute()) return $"Compute false: {part.Status} {part.Error}";
                DMesh3 m1 = part.ExtractMaterial(1), m2 = part.ExtractMaterial(2);
                double v1 = T2IndependentOracle.SignedVolume(m1), v2 = T2IndependentOracle.SignedVolume(m2);
                if (Math.Abs(v1 - 8.0) > 1e-6 || Math.Abs(v2 - 4.0) > 1e-6) return $"vols ({v1:G8},{v2:G8}) != (8,4)";
                string e1 = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { boxA, boxB }, m1, w => w[0] > 0, 50, 109, 1e-4);
                if (e1 != "") return "m1: " + e1;
                return T2IndependentOracle.VerifyBooleanMembershipExact(new[] { boxA, boxB }, m2, w => w[0] <= 0 && w[1] > 0, 50, 110, 1e-4);
            });

            // KA 10: ExactMeshPartition HighestIndexWins (mat1=4, mat2=8)
            Check("10_Partition_HighestIndexWins", () => {
                var part = new ExactMeshPartition(new[] { boxA, boxB }) { Rule = PartitionMaterialRule.HighestIndexWins };
                if (!part.Compute()) return $"Compute false: {part.Status}";
                DMesh3 m1 = part.ExtractMaterial(1), m2 = part.ExtractMaterial(2);
                double v1 = T2IndependentOracle.SignedVolume(m1), v2 = T2IndependentOracle.SignedVolume(m2);
                if (Math.Abs(v1 - 4.0) > 1e-6 || Math.Abs(v2 - 8.0) > 1e-6) return $"vols ({v1:G8},{v2:G8}) != (4,8)";
                return T2IndependentOracle.VerifyBooleanMembershipExact(new[] { boxA, boxB }, m1, w => w[0] > 0 && w[1] <= 0, 50, 111, 1e-4);
            });

            // KA 11: ExactMeshPartition ExactOccupancyMask (3 non-empty cells: 4, 4, 4 = 12)
            Check("11_Partition_ExactOccupancyMask", () => {
                var part = new ExactMeshPartition(new[] { boxA, boxB }) { Rule = PartitionMaterialRule.ExactOccupancyMask };
                if (!part.Compute()) return $"Compute false: {part.Status}";
                double sum = 0;
                foreach (int mid in part.MaterialIds) {
                    DMesh3 mm = part.ExtractMaterial(mid);
                    string cm = T2IndependentOracle.ClosedManifold(mm);
                    if (cm != "") return $"mat {mid}: {cm}";
                    sum += T2IndependentOracle.SignedVolume(mm);
                }
                if (Math.Abs(sum - 12.0) > 1e-5) return $"sum vols {sum} != 12";
                return "";
            });

            // KA 12: ToleranceBandBoolean ExplicitEnvelopes Union (Supervaluation)
            Check("12_TolBand_ExplicitUnion_Superval", () => {
                DMesh3 aIn = MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(1.9, 1.9, 1.9));
                DMesh3 aOut = MakeBox(new Vector3d(-0.1, -0.1, -0.1), new Vector3d(2.1, 2.1, 2.1));
                DMesh3 bIn = MakeBox(new Vector3d(1.1, 0.1, 0.1), new Vector3d(2.9, 1.9, 1.9));
                DMesh3 bOut = MakeBox(new Vector3d(0.9, -0.1, -0.1), new Vector3d(3.1, 2.1, 2.1));
                var sa = new ToleranceSolid(aIn, aOut);
                var sb = new ToleranceSolid(bIn, bOut);
                var tb = new ToleranceBandBoolean(new[] { sa, sb }, ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1)));
                if (!tb.Compute()) return $"Compute false: {tb.Status} {tb.Error}";
                // Certain = aIn | bIn, Possible = aOut | bOut
                string eC = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { aIn, bIn }, tb.CertainMesh, w => w[0] > 0 || w[1] > 0, 50, 112, 1e-4);
                if (eC != "") return "Certain: " + eC;
                return T2IndependentOracle.VerifyBooleanMembershipExact(new[] { aOut, bOut }, tb.PossibleMesh, w => w[0] > 0 || w[1] > 0, 50, 113, 1e-4);
            });

            // KA 13: ToleranceBandBoolean Supervaluation A XOR A == empty (eliminates interval dependency!)
            Check("13_TolBand_Superval_AXorA_Empty", () => {
                DMesh3 aIn = MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(1.9, 1.9, 1.9));
                DMesh3 aOut = MakeBox(new Vector3d(-0.1, -0.1, -0.1), new Vector3d(2.1, 2.1, 2.1));
                var sa = new ToleranceSolid(aIn, aOut);
                var expr = ToleranceBooleanExpr.SymmetricDifference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(0));
                var tb = new ToleranceBandBoolean(new[] { sa }, expr) { EvaluationMode = ToleranceEvaluationMode.Supervaluation };
                if (!tb.Compute()) return $"Compute false: {tb.Status}";
                if (tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0) return "Certain should be empty";
                if (tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0) return "Possible should be empty";
                return "";
            });

            // KA 14: ToleranceBandBoolean NominalMiteredOffset Difference
            Check("14_TolBand_NominalOffset_Diff", () => {
                var sa = ToleranceSolid.FromNominal(boxA, 0.05);
                var sb = ToleranceSolid.ExactDatum(boxSmall);
                var expr = ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                var tb = new ToleranceBandBoolean(new[] { sa, sb }, expr);
                if (!tb.Compute()) return $"Compute false: {tb.Status} {tb.Error}";
                // Documented dyadic pad factor 9/8 = 1.125 -> d_pad = 0.05625
                // Certain = (2 - 2*0.05625)^3 - 1 = 5.724486; Possible = (2 + 2*0.05625)^3 - 1 = 8.427361
                double vC = T2IndependentOracle.SignedVolume(tb.CertainMesh);
                double vP = T2IndependentOracle.SignedVolume(tb.PossibleMesh);
                if (Math.Abs(vC - 5.724486) > 5e-3 || Math.Abs(vP - 8.427361) > 5e-3) return $"vols C={vC:F4}/5.7245 P={vP:F4}/8.4274";
                return "";
            });

            // KA 15: ExactMeshImprint box by sphere + LabelCurves
            Check("15_ExactMeshImprint_BoxBySphere", () => {
                var imp = new ExactMeshImprint { Target = boxA, Cutter = sphere, LabelCurves = true };
                if (!imp.Compute()) return $"Compute false: {imp.Status} {imp.Error}";
                if (imp.CurveEdges.Count == 0) return "no CurveEdges";
                var lim = T2IndependentOracle.MethodLimits.ExactSurfaceOrCut("ExactMeshImprint", T2IndependentOracle.Bounds(boxA).diag, 1e-5);
                return T2IndependentOracle.VerifyImprint(boxA, new[] { sphere }, imp.Result, imp.SourceTriangle, imp.CurveEdges, lim.AddedDistLimit);
            });

            // KA 16: ExactMeshImprint rotated UTM box by box
            Check("16_ExactMeshImprint_RotatedUTM", () => {
                DMesh3 a = Transform(boxA, rot, utm), b = Transform(boxB, rot, utm);
                var imp = new ExactMeshImprint { Target = a, Cutter = b };
                if (!imp.Compute()) return $"Compute false: {imp.Status} {imp.Error}";
                var lim = T2IndependentOracle.MethodLimits.ExactSurfaceOrCut("ExactMeshImprint", T2IndependentOracle.Bounds(a).diag, 1e-5);
                return T2IndependentOracle.VerifyImprint(a, new[] { b }, imp.Result, imp.SourceTriangle, imp.CurveEdges, lim.AddedDistLimit);
            });

            // KA 17: SolidPlaneCut direct (box cut at x = 0.7)
            Check("17_SolidPlaneCut_DirectBox", () => {
                var cut = new SolidPlaneCut(boxA, new Vector3d(0.7, 0, 0), Vector3d.AxisX);
                if (!cut.Compute()) return $"Compute false: {cut.Status} {cut.Error}";
                var lim = T2IndependentOracle.MethodLimits.SolidPlaneCut(T2IndependentOracle.Bounds(boxA).diag, cut.IsExact);
                return T2IndependentOracle.VerifyPlaneCutHalves(boxA, cut.Kept, cut.Removed, new Vector3d(0.7, 0, 0), Vector3d.AxisX, lim, 117);
            });

            // KA 18: SolidPlaneCut hollow box at UTM rotated
            Check("18_SolidPlaneCut_HollowRotatedUTM", () => {
                DMesh3 h = Transform(hollow, rot, utm);
                Vector3d o = rot * new Vector3d(2, 2, 2) + utm;
                Vector3d n = (rot * new Vector3d(1, 0.5, 0.25)).Normalized;
                var cut = new SolidPlaneCut(h, o, n);
                if (!cut.Compute()) return $"Compute false: {cut.Status} {cut.Error}";
                var lim = T2IndependentOracle.MethodLimits.SolidPlaneCut(T2IndependentOracle.Bounds(h).diag, cut.IsExact);
                return T2IndependentOracle.VerifyPlaneCutHalves(h, cut.Kept, cut.Removed, o, n, lim, 118);
            });

            // KA 19: MeshPlaneCut Cut + FillHoles on box
            Check("19_MeshPlaneCut_CutAndFill", () => {
                DMesh3 mK = new DMesh3(boxA), mR = new DMesh3(boxA);
                var cK = new MeshPlaneCut(mK, new Vector3d(0.8, 0, 0), Vector3d.AxisX);
                var cR = new MeshPlaneCut(mR, new Vector3d(0.8, 0, 0), -Vector3d.AxisX);
                if (!cK.Cut() || !cK.FillHoles() || !cR.Cut() || !cR.FillHoles()) return "Cut/FillHoles failed";
                var lim = T2IndependentOracle.MethodLimits.MeshPlaneCut(T2IndependentOracle.Bounds(boxA).diag, cK.EffectiveDegenerateEdgeTol, 2.0);
                return T2IndependentOracle.VerifyPlaneCutHalves(boxA, mK, mR, new Vector3d(0.8, 0, 0), Vector3d.AxisX, lim, 119);
            });

            // KA 20: MeshMeshCut non-touching transversal cut (sphere cuts box)
            Check("20_MeshMeshCut_Transversal", () => {
                DMesh3 work = new DMesh3(boxA);
                DMesh3 transSphere = MakeSphere(new Vector3d(1.65, 1.07, 1.03), 0.75, 5);
#pragma warning disable 618
                var cut = new MeshMeshCut { Target = work, CutMesh = transSphere, RefuseContact = true };
                cut.Compute();
                if (cut.Status != MeshMeshCut.CutStatus.Ok) return $"Status={cut.Status}";
                if (cut.FailedSegmentInsertions > 0) return $"FailedSegs={cut.FailedSegmentInsertions}";
                var lim = T2IndependentOracle.MethodLimits.MeshMeshCut(T2IndependentOracle.Bounds(boxA).diag, cut.VertexSnapTol);
                var sd = T2IndependentOracle.SurfaceDistanceBothWays(boxA, work);
                if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit)
                    return $"surface drift lost={sd.LostMax:G4} added={sd.AddedMax:G4}";
                cut.RemoveContained();
#pragma warning restore 618
                // Remaining triangles must have centroids outside transSphere (within snap tol)
                var exSph = new T2IndependentOracle.ExactSolid(transSphere);
                int bad = 0;
                foreach (int t in work.TriangleIndices()) {
                    Index3i tv = work.GetTriangle(t);
                    Vector3d cen = (work.GetVertex(tv.a) + work.GetVertex(tv.b) + work.GetVertex(tv.c)) / 3.0;
                    if (T2IndependentOracle.BruteForceDistance(transSphere, cen) > 1e-3 && exSph.ExactWinding(cen, out _) > 0)
                        bad++;
                }
                return bad == 0 ? "" : $"{bad} triangles inside sphere remained after RemoveContained";
            });

            Assert.True(failures.Count == 0, $"Expected 0/20 false alarms, got {failures.Count}/20:\n" + string.Join("\n", failures));
        }

        /// <summary>
        /// Runs the 5 planted-fault calibration inputs through T2IndependentOracle and logs exact metrics.
        /// Against clean origin/master, all 5 MUST pass (0/5 errors).
        /// Against the private planted-fault build (5 faults in 5 different files: SolidPlaneCut.cs 1% position shift,
        /// SolidBooleanPipeline.cs <0.5% small-component loss, ExactMeshPartition.cs wrong overlap material,
        /// ToleranceBandBoolean.cs broken Kleene Or, ExactMeshImprint.cs shifted curve vertex),
        /// all 5 MUST change the result AND be caught by T2IndependentOracle!
        /// </summary>
        [Fact]
        public void Calibration_03_FivePlantedFaultHarnesses()
        {
            var results = new List<(string name, string err, string sig)>();

            // Fault 1 (SolidPlaneCut.cs): 1% of size position shift on cut plane!
            {
                DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                var cut = new SolidPlaneCut(box, new Vector3d(1.0, 0, 0), Vector3d.AxisX);
                bool ok = cut.Compute();
                string err = "";
                if (!ok) err = $"Compute false: {cut.Status}";
                else {
                    var lim = T2IndependentOracle.MethodLimits.SolidPlaneCut(T2IndependentOracle.Bounds(box).diag, cut.IsExact);
                    err = T2IndependentOracle.VerifyPlaneCutHalves(box, cut.Kept, cut.Removed, new Vector3d(1.0, 0, 0), Vector3d.AxisX, lim, 201);
                }
                double vk = cut.Kept != null ? T2IndependentOracle.SignedVolume(cut.Kept) : -1;
                double maxX = cut.Kept != null ? T2IndependentOracle.Bounds(cut.Kept).max.x : -1;
                results.Add(("PF1_SolidPlaneCut_PosShift1Pct", err, $"volKept={vk:F6}, maxX={maxX:F6}"));
            }

            // Fault 2 (SolidBooleanPipeline.cs): <0.5% volume loss (small 0.25^3 = 0.015625 box = 0.195% of 8.015625 lost!)
            {
                DMesh3 big = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                DMesh3 tiny = MakeBox(new Vector3d(3, 0, 0), new Vector3d(3.25, 0.25, 0.25));
                var p = new SolidBooleanPipeline(new[] { big, tiny }, ExactMeshBoolean.Operations.Union);
                bool ok = p.Compute();
                string err = "";
                if (!ok) err = $"Compute false: {p.Status}";
                else {
                    DMesh3 expected = new DMesh3(big); MeshEditor.Append(expected, tiny);
                    var lim = T2IndependentOracle.MethodLimits.ExactBoolean("SolidBooleanPipeline", T2IndependentOracle.Bounds(expected).diag);
                    var sd = T2IndependentOracle.SurfaceDistanceBothWays(expected, p.Result);
                    string pv = T2IndependentOracle.ComparePartVolumes(expected, p.Result, lim);
                    string ex = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { big, tiny }, p.Result, w => w[0] > 0 || w[1] > 0, 60, 202, lim.WindingMargin);
                    if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit) err = $"dist lost={sd.LostMax:G4} added={sd.AddedMax:G4}";
                    else if (pv != "") err = pv;
                    else if (ex != "") err = ex;
                }
                double vr = p.Result != null ? T2IndependentOracle.SignedVolume(p.Result) : -1;
                int cr = p.Result != null ? T2IndependentOracle.Components(p.Result).Count : -1;
                results.Add(("PF2_SolidBooleanPipeline_SmallLoss0.195Pct", err, $"comps={cr}, vol={vr:F6}"));
            }

            // Fault 3 (ExactMeshPartition.cs): wrong material assignment on overlap cell!
            {
                DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                DMesh3 b = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
                var part = new ExactMeshPartition(new[] { a, b }) { Rule = PartitionMaterialRule.LowestIndexWins };
                bool ok = part.Compute();
                string err = "";
                if (!ok) err = $"Compute false: {part.Status}";
                else {
                    DMesh3 m1 = part.ExtractMaterial(1), m2 = part.ExtractMaterial(2);
                    double v1 = T2IndependentOracle.SignedVolume(m1), v2 = T2IndependentOracle.SignedVolume(m2);
                    if (Math.Abs(v1 - 8.0) > 1e-4 || Math.Abs(v2 - 4.0) > 1e-4)
                        err = $"material vols ({v1:F4},{v2:F4}) != (8,4)";
                    else
                        err = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { a, b }, m1, w => w[0] > 0, 50, 203, 1e-4);
                }
                double v1s = part.Status == PartitionStatus.Success ? T2IndependentOracle.SignedVolume(part.ExtractMaterial(1)) : -1;
                double v2s = part.Status == PartitionStatus.Success ? T2IndependentOracle.SignedVolume(part.ExtractMaterial(2)) : -1;
                results.Add(("PF3_ExactMeshPartition_WrongOverlapMat", err, $"v1={v1s:F4}, v2={v2s:F4}"));
            }

            // Fault 4 (ToleranceBandBoolean.cs): broken Kleene Or drops Uncertain band!
            {
                DMesh3 aIn = MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(1.9, 1.9, 1.9));
                DMesh3 aOut = MakeBox(new Vector3d(-0.1, -0.1, -0.1), new Vector3d(2.1, 2.1, 2.1));
                DMesh3 bIn = MakeBox(new Vector3d(3.1, 0.1, 0.1), new Vector3d(4.9, 1.9, 1.9));
                DMesh3 bOut = MakeBox(new Vector3d(2.9, -0.1, -0.1), new Vector3d(5.1, 2.1, 2.1));
                var sa = new ToleranceSolid(aIn, aOut);
                var sb = new ToleranceSolid(bIn, bOut);
                var expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                var tb = new ToleranceBandBoolean(new[] { sa, sb }, expr) { EvaluationMode = ToleranceEvaluationMode.Kleene3 };
                bool ok = tb.Compute();
                string err = "";
                if (!ok) err = $"Compute false: {tb.Status}";
                else {
                    string eC = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { aIn, bIn }, tb.CertainMesh, w => w[0] > 0 || w[1] > 0, 50, 204, 1e-4);
                    string eP = T2IndependentOracle.VerifyBooleanMembershipExact(new[] { aOut, bOut }, tb.PossibleMesh, w => w[0] > 0 || w[1] > 0, 50, 205, 1e-4);
                    err = eC != "" ? "Certain: " + eC : (eP != "" ? "Possible: " + eP : "");
                }
                double vp = tb.PossibleMesh != null ? T2IndependentOracle.SignedVolume(tb.PossibleMesh) : -1;
                results.Add(("PF4_ToleranceBandBoolean_BrokenKleeneOr", err, $"volPossible={vp:F4}"));
            }

            // Fault 5 (ExactMeshImprint.cs): curve vertex shifted off target/cutter surface by 0.02!
            {
                DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                DMesh3 b = MakeBox(new Vector3d(1, 0.5, -0.5), new Vector3d(3, 1.5, 2.5));
                var imp = new ExactMeshImprint { Target = a, Cutter = b };
                bool ok = imp.Compute();
                string err = "";
                if (!ok) err = $"Compute false: {imp.Status}";
                else {
                    var lim = T2IndependentOracle.MethodLimits.ExactSurfaceOrCut("ExactMeshImprint", T2IndependentOracle.Bounds(a).diag, 1e-5);
                    err = T2IndependentOracle.VerifyImprint(a, new[] { b }, imp.Result, imp.SourceTriangle, imp.CurveEdges, lim.AddedDistLimit);
                }
                double added = imp.Result != null ? T2IndependentOracle.SurfaceDistanceBothWays(a, imp.Result).AddedMax : -1;
                results.Add(("PF5_ExactMeshImprint_CurveVertexShift", err, $"addedMax={added:G4}"));
            }

            int caught = 0;
            foreach (var r in results) {
                if (r.err != "") caught++;
                output.WriteLine($"  {r.name}: {(r.err == "" ? "CLEAN" : "CAUGHT -> " + r.err)} | sig: {r.sig}");
            }
            output.WriteLine($"SUMMARY: caught={caught}/5");

            bool expectPlanted = Environment.GetEnvironmentVariable("G6_T2_EXPECT_PLANTED") == "1";
            if (expectPlanted)
                Assert.True(caught == 5, $"Expected 5/5 planted faults caught, got {caught}/5");
            else
                Assert.True(caught == 0, $"Expected 0/5 failures on clean master, got {caught}/5");
        }
    }
}
