using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T2.Confirmed
{
    /// <summary>
    /// Minimal standalone red tests for the 13 confirmed findings of Bug Hunt Wave T2,
    /// ordered by harm after independent adversarial doubter audit.
    /// Procedural inputs only; net48-compatible; zero external files.
    /// </summary>
    public class T2ConfirmedFindingsTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return T2RandomGenerator.MakeBox(min, max, 2);
        }

        static DMesh3 MakePrism(Vector2d[] poly, double z0, double z1, int[,] capTris)
        {
            var m = new DMesh3(false, false, false, false);
            int n = poly.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            for (int i = 0; i < capTris.GetLength(0); ++i) {
                m.AppendTriangle(top[capTris[i, 0]], top[capTris[i, 1]], top[capTris[i, 2]]);
                m.AppendTriangle(bot[capTris[i, 0]], bot[capTris[i, 2]], bot[capTris[i, 1]]);
            }
            return m;
        }

        [Fact]
        public void F01_SolidBooleanPipeline_ThickenOpenSheet_AreaMajority_HollowsClosedFlippedSolid()
        {
            // Closed cube [0,2]^3 (volume 8.0) with 1 flipped triangle + flat open sheet [1,3]x[0.5,1.5] at z=1.
            // Siblings: Orientation=ByNesting; InputRepair=AutoRepair/AutoRepairThenRobust (wipes input 0 provenance).
            DMesh3 box0 = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            box0.ReverseTriOrientation(0);
            DMesh3 sheet1 = T2RandomGenerator.MakeRectSheet(
                new Vector3d(2.0, 1.0, 1.0), Vector3d.AxisX, Vector3d.AxisY, 1.0, 0.5, 2);

            var pipe = new SolidBooleanPipeline(new[] { box0, sheet1 }, ExactMeshBoolean.Operations.Union) {
                Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                InputRepair = SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet
            };
            Assert.True(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            Assert.Equal(SolidBooleanResultKind.Solid, pipe.Report.ResultKind);
            Assert.True(pipe.Report.Clean);
            Assert.False(pipe.Report.RepairVolumeNotConfirmed);

            // Solid cube [0,2]^3 has volume 8.0; union with thickened sheet must contain (1, 1, 0.5) as solid (winding == 1)
            // and have volume >= 8.0 (actual: winding == 0, volume == 1.74978, hollowed into a shell).
            var exactRes = new T2IndependentOracle.ExactSolid(pipe.Result);
            int wInside = exactRes.ExactWinding(new Vector3d(1, 1, 0.5), out bool onS);
            Assert.False(onS);
            Assert.Equal(1, wInside);
            double vol = T2IndependentOracle.SignedVolume(pipe.Result);
            Assert.True(vol >= 8.0, $"Expected volume >= 8.0 (solid cube union thickened sheet), got {vol:G8}");
            Assert.DoesNotContain(pipe.Report.RepairedInputs, r => r.Index == 0);
        }

        [Fact]
        public void F02_MeshPlaneCut_CollapseDegenerateEdges_CollapsesInteriorEdge_LeavesUnfilledHole()
        {
            // Clean closed manifold 5-sided box prism [0,1]^3 with a 1e-6 bevel edge along x in [0, 1e-6], y=0.
            // Tested with 100% default settings (RelativeDegenerateEdgeTol = 1e-6).
            // Sibling: d=0.01, h=0.01 with DegenerateEdgeTol=0.05 leaves 5 open boundary edges with CutDefects == None.
            var poly = new[] {
                new Vector2d(0, 0), new Vector2d(1e-6, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1)
            };
            int[,] caps = { { 0, 1, 3 }, { 1, 2, 3 }, { 0, 3, 4 } };
            DMesh3 m = MakePrism(poly, 0.0, 1.0, caps);
            Assert.Equal("", T2IndependentOracle.ClosedManifold(m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));

            var mpc = new MeshPlaneCut(m, new Vector3d(0, 0, 1e-6), Vector3d.AxisZ);
            Assert.True(mpc.Cut());
            bool filled = mpc.FillHoles();

            // Caller sees Cut()==true, FillHoles()==true, CapNotClean==false, yet the closed mesh
            // was left with an unfilled hole (6 open boundary edges) and bogus FoundOpenSpans==true.
            Assert.True(filled);
            Assert.False(mpc.CapNotClean);
            Assert.False(mpc.FoundOpenSpans);
            Assert.Empty(m.BoundaryEdgeIndices());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void F03_SolidPlaneCut_IsolatedNaNVertex_SilentlySucceedsAndLeaksNaNIntoHalves()
        {
            // Clean closed unit cube [0,1]^3 + one isolated NaN vertex.
            // Fast path silently returns Compute()==true, Status==Success, KeptKind==Solid, RemovedKind==Solid
            // and leaks the NaN vertex into both Kept and Removed.
            // Siblings: exact path returns CutStatus.Failed instead of InvalidInput; finite isolated vertex leaks into HalfKind.Empty.
            DMesh3 cube = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            cube.AppendVertex(new Vector3d(double.NaN, 0, 0));

            var cut = new SolidPlaneCut(cube, new Vector3d(0.5, 0.5, 0.5), Vector3d.AxisZ);
            bool ok = cut.Compute();
            Assert.False(ok);
            Assert.Equal(SolidPlaneCut.CutStatus.InvalidInput, cut.Status);
        }

        [Fact]
        public void F04_SolidBooleanPipeline_TrackFaceProvenance_SheetExtension_EmitsInvalidSourceTriangleIds()
        {
            DMesh3 work = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 sheet = T2RandomGenerator.MakeRectSheet(
                new Vector3d(2, 2, 2), Vector3d.AxisX, Vector3d.AxisY, 1.9, 1.9, 3);

            var pipe = new SolidBooleanPipeline(new[] { work, sheet }, ExactMeshBoolean.Operations.Difference) {
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets,
                TrackFaceProvenance = true
            };
            Assert.True(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            Assert.True(pipe.Report.Clean);
            Assert.NotNull(pipe.ResultProvenance);

            int invalidCount = 0;
            foreach (int t in pipe.Result.TriangleIndices()) {
                TriangleProvenance pr = pipe.ResultProvenance[t];
                if (pr.MeshIndex >= 0) {
                    if (pr.MeshIndex >= pipe.Inputs.Count || !pipe.Inputs[pr.MeshIndex].IsTriangle(pr.SourceTriangle))
                        invalidCount++;
                }
            }
            Assert.Equal(0, invalidCount);
        }

        [Fact]
        public void F05_SolidBooleanPipeline_TrackFaceProvenance_RepairOnRefusalTurnedParts_InvertsReversedFlag()
        {
            DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 sat = MakeBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2));
            sat.ReverseOrientation();
            MeshEditor.Append(a, sat);
            DMesh3 b = MakeBox(new Vector3d(2, 0, 0), new Vector3d(6, 4, 4));

            var pipe = new SolidBooleanPipeline(new[] { a, b }, ExactMeshBoolean.Operations.Union) {
                RepairOnRefusal = true,
                TrackFaceProvenance = true
            };
            Assert.True(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            Assert.True(pipe.Report.Clean);
            Assert.NotNull(pipe.ResultProvenance);

            int wrongReversed = 0;
            foreach (int t in pipe.Result.TriangleIndices()) {
                TriangleProvenance pr = pipe.ResultProvenance[t];
                if (pr.MeshIndex == 0 && a.IsTriangle(pr.SourceTriangle)) {
                    double dot = pipe.Result.GetTriNormal(t).Dot(a.GetTriNormal(pr.SourceTriangle));
                    bool actuallyReversed = dot < -0.5;
                    if (actuallyReversed != pr.Reversed)
                        wrongReversed++;
                }
            }
            Assert.Equal(0, wrongReversed);
        }

        [Fact]
        public void F06_ExactMeshPartition_ExactEdgePinchWithSeparateCavity_FalselyRefusedAsRoundingNotClean()
        {
            // Clean dyadic integer-coordinate solid with an exact edge pinch at (2,2,0..4) and a completely separate
            // cubic cavity [1,3]x[1,3]x[-1.5,-0.5] (0.5 clearance on all 6 sides; exact volume 16+16+32-4 = 60).
            DMesh3 arm1 = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 4));
            DMesh3 arm2 = MakeBox(new Vector3d(2, 2, 0), new Vector3d(4, 4, 4));
            DMesh3 baseBox = MakeBox(new Vector3d(0, 0, -2), new Vector3d(4, 4, 0));
            DMesh3 cavity = MakeBox(new Vector3d(1, 1, -1.5), new Vector3d(3, 3, -0.5));

            var part = new ExactMeshPartition(new[] { arm1, arm2, baseBox, cavity }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => ((w[0] > 0 || w[1] > 0 || w[2] > 0) && w[3] <= 0) ? 1 : 0,
                StrictRounding = true
            };
            bool ok = part.Compute();
            Assert.True(ok, $"Expected clean exact partition (Status={part.Status}, Error={part.Error})");
            Assert.Equal(PartitionStatus.Success, part.Status);
            Assert.True(part.RoundingClean);
            Assert.True(Math.Abs(T2IndependentOracle.SignedVolume(part.ExtractMaterial(1)) - 60.0) < 1e-12);
        }

        [Fact]
        public void F07_MeshPlaneCut_SymmetricLPrism_AcceptsZeroAreaCentroidFan_FailsFillHoles()
        {
            // Plain integer symmetric L-prism whose loop centroid (1,1,1) lands exactly on reflex vertex (1,1,1).
            // Sibling: SolidPlaneCut on the same L-prism unnecessarily falls back to IsExact=true and drops VertexUVs.
            DMesh3 lprism = T2RandomGenerator.MakeLPrism(2, 2, 1, 1, 2);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(lprism));

            var mpc = new MeshPlaneCut(lprism, new Vector3d(0, 0, 1), Vector3d.AxisZ);
            Assert.True(mpc.Cut());
            bool filled = mpc.FillHoles();
            Assert.True(filled);
            Assert.False(mpc.CapNotClean);
            Assert.Equal(MeshRobustRepair.Defects.None, mpc.CutDefects);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(lprism));
            Assert.True(Math.Abs(T2IndependentOracle.SignedVolume(lprism) - 3.0) < 1e-9);
        }

        [Fact]
        public void F08_MeshPlaneCut_CutDefects_OmitsSelfIntersectionsWhenCapAlsoHasDegenerateTriangle()
        {
            // Two overlapping convex solids (completely independent of F07's L-prism fan bug):
            // 1) Clean box [0,10]^3 (D^2 = 300),
            // 2) Clean inverted square pyramid with base [4,6]x[4,6] at z=10 and apex (5,5,5-5e-5)
            //    (every input triangle has area >= 2.0, so input has zero degenerate triangles).
            // Cutting at z=5 yields a ~2e-5 x 2e-5 pyramid cap (fan triangles below SliverArea -> DegenerateTriangles)
            // lying strictly inside the [0,10]^2 box cap (coplanar SelfIntersections), yet CutDefects omits SelfIntersections.
            DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10));
            var pyr = new DMesh3(false, false, false, false);
            int apex = pyr.AppendVertex(new Vector3d(5, 5, 5.0 - 5e-5));
            int b0 = pyr.AppendVertex(new Vector3d(4, 4, 10));
            int b1 = pyr.AppendVertex(new Vector3d(6, 4, 10));
            int b2 = pyr.AppendVertex(new Vector3d(6, 6, 10));
            int b3 = pyr.AppendVertex(new Vector3d(4, 6, 10));
            // Outward orientation: base at z=10 faces +Z, side faces point outward/downward
            pyr.AppendTriangle(b0, b1, b2);
            pyr.AppendTriangle(b0, b2, b3);
            pyr.AppendTriangle(apex, b1, b0);
            pyr.AppendTriangle(apex, b2, b1);
            pyr.AppendTriangle(apex, b3, b2);
            pyr.AppendTriangle(apex, b0, b3);
            MeshEditor.Append(m, pyr);
            Assert.Equal(MeshRobustRepair.Defects.None, MeshRobustRepair.FindDefects(m, checkSelfIntersections: false));

            var mpc = new MeshPlaneCut(m, new Vector3d(0, 0, 5), Vector3d.AxisZ);
            Assert.True(mpc.Cut());
            bool filled = mpc.FillHoles();
            Assert.False(filled);
            Assert.True(mpc.CapNotClean);
            Assert.True((mpc.CutDefects & MeshRobustRepair.Defects.DegenerateTriangles) != 0,
                $"Expected DegenerateTriangles in CutDefects, got {mpc.CutDefects}");
            Assert.True((mpc.CutDefects & MeshRobustRepair.Defects.SelfIntersections) != 0,
                $"Expected SelfIntersections flag in CutDefects alongside DegenerateTriangles, got {mpc.CutDefects}");
        }

        [Fact]
        public void F09_ExactMeshImprint_UntouchedFarDegenerateTargetTriangle_BreaksStrictRoundingClean()
        {
            DMesh3 target = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            int p0 = target.AppendVertex(new Vector3d(10, 0, 0));
            int p1 = target.AppendVertex(new Vector3d(11, 0, 0));
            int p2 = target.AppendVertex(new Vector3d(12, 0, 0));
            int degenTid = target.AppendTriangle(p0, p1, p2);
            DMesh3 cutter = MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));

            var imp = new ExactMeshImprint { Target = target, Cutter = cutter, StrictRounding = true };
            bool ok = imp.Compute();
            Assert.True(ok, $"Untouched far-away degenerate target triangle caused Status={imp.Status}: {imp.Error}");
            Assert.True(imp.RoundingClean);
            Assert.True(imp.Result.IsTriangle(degenTid));
        }

        [Fact]
        public void F10_ExactMeshImprint_EmptyCuttersEarlyOut_SkipsExactVerticesRoundingCleanAndTargetSICount()
        {
            DMesh3 target = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            var imp = new ExactMeshImprint {
                Target = target,
                Cutters = new List<DMesh3>(),
                ComputeExactVertices = true,
                CheckTargetSelfIntersections = true,
                StrictRounding = true
            };
            Assert.True(imp.Compute());
            Assert.NotNull(imp.ResultExactVertices);
            Assert.True(imp.RoundingClean);
            Assert.True(imp.Counts.ContainsKey("target_self_intersections"));
            Assert.Equal(0, imp.Counts["target_self_intersections"]);
        }

        [Fact]
        public void F11_SolidPlaneCut_ProtrudingInsideOutComponentNegativeNetVol_ReturnsFailedInsteadOfInconsistentOrientation()
        {
            DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            DMesh3 inv = MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(2.6, 1.9, 1.9));
            inv.ReverseOrientation();
            MeshEditor.Append(m, inv);

            var cut = new SolidPlaneCut(m, new Vector3d(1, 1, 1), Vector3d.AxisZ);
            bool ok = cut.Compute();
            Assert.False(ok);
            Assert.Equal(SolidPlaneCut.CutStatus.InconsistentOrientation, cut.Status);
        }

        [Fact]
        public void F12_SolidBooleanPipeline_DoubledPartsModeRefuse_BlamesInputWithZeroParts()
        {
            DMesh3 outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 cav = MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            DMesh3 cavRev = new DMesh3(cav); cavRev.ReverseOrientation();
            DMesh3 inp0 = new DMesh3(outer);
            MeshEditor.Append(inp0, cavRev);
            MeshEditor.Append(inp0, T2RandomGenerator.MakeDoubledSides(cav));
            DMesh3 inp1 = T2RandomGenerator.MakeDoubledSides(MakeBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2)));

            var pipe = new SolidBooleanPipeline(new[] { inp0, inp1 }, ExactMeshBoolean.Operations.Union) {
                DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse
            };
            Assert.False(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.DoubledInput, pipe.Status);
            Assert.DoesNotContain("has 0 part(s)", pipe.Error);
            Assert.True(pipe.Report.Remediations.Count > 0 && pipe.Report.Remediations[0].TargetInput == 1,
                $"Expected remediation TargetInput=1, got {(pipe.Report.Remediations.Count > 0 ? pipe.Report.Remediations[0].TargetInput : -99)}");
        }

        [Fact]
        public void F13_SolidBooleanPipeline_DoubledPartsModeRefuse_SkipsOptionValidation()
        {
            DMesh3 normal = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
            DMesh3 doubled = T2RandomGenerator.MakeDoubledSides(MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)));
            var pipeDiag = new SolidBooleanPipeline(new[] { new DMesh3(normal), new DMesh3(doubled) }, ExactMeshBoolean.Operations.Union) {
                DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse,
                MinThickness = -1.0
            };
            Assert.False(pipeDiag.Diagnose());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InvalidInput, pipeDiag.Status);

            var pipe = new SolidBooleanPipeline(new[] { normal, doubled }, ExactMeshBoolean.Operations.Union) {
                DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Refuse,
                MinThickness = -1.0
            };
            Assert.False(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InvalidInput, pipe.Status);
        }
    }
}
