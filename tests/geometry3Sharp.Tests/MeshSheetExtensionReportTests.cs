using System;
using System.Globalization;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests.SheetExt;
using Xunit;
using Status = gs.MeshSheetExtension.ExtensionStatus;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What MeshSheetExtension reports, and what it measures (bug hunt wave R3): the depth and the run of a refusal,
    /// the first exit and the volume in a workpiece with overlapping or nested shells, and a rim deeper than the limit between the points of the strip.
    /// </summary>
    public class MeshSheetExtensionReportTests
    {
        static void Prism(DMesh3 m, double y0, double y1, params double[] xz)
        {
            int n = xz.Length / 2, o = m.VertexCount;
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < n; i++)
                    m.AppendVertex(new Vector3d(xz[2 * i], k == 0 ? y0 : y1, xz[2 * i + 1]));
            for (int i = 1; i + 1 < n; i++) {
                m.AppendTriangle(o, o + i, o + i + 1);
                m.AppendTriangle(o + n, o + n + i + 1, o + n + i);
            }
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(o + j, o + i, o + i + n);
                m.AppendTriangle(o + j, o + i + n, o + j + n);
            }
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            Prism(m, y0, y1, x0, z0, x1, z0, x1, z1, x0, z1);
            return m;
        }

        static DMesh3 Boxes(params double[][] b)
        {
            var m = new DMesh3();
            foreach (double[] c in b)
                Prism(m, c[1], c[4], c[0], c[2], c[3], c[2], c[3], c[5], c[0], c[5]);
            return m;
        }

        static DMesh3 Cube() => Box(0, 0, 0, 10, 10, 10);

        static DMesh3 Sheet(double x0, double x1, double z) => Grid(new[] { x0, x1 }, new double[] { -2, 12 }, (x, y) => new Vector3d(x, y, z));

        static DMesh3 Grid(double[] us, double[] vs, Func<double, double, Vector3d> f, bool otherDiagonal = false)
        {
            var m = new DMesh3();
            foreach (double u in us)
                foreach (double v in vs)
                    m.AppendVertex(f(u, v));
            int n = vs.Length;
            for (int i = 0; i + 1 < us.Length; ++i)
                for (int j = 0; j + 1 < n; ++j) {
                    int a = i * n + j, b = a + n;
                    if (otherDiagonal) {
                        m.AppendTriangle(a, b, a + 1);
                        m.AppendTriangle(b, b + 1, a + 1);
                    } else {
                        m.AppendTriangle(a, b, b + 1);
                        m.AppendTriangle(a, b + 1, a + 1);
                    }
                }
            return m;
        }

        static DMesh3 Moved(DMesh3 m, Similarity s)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, s.Apply(r.GetVertex(v)));
            return r;
        }

        static MeshSheetExtension Op(DMesh3 sheet, DMesh3 work, Similarity s = null) =>
            new MeshSheetExtension { Sheet = Moved(sheet, s ?? Similarity.Identity), Workpiece = Moved(work, s ?? Similarity.Identity) };

        // ---------------------------------------------------------------- the report of a refusal

        [Fact]
        public void DepthAboveLimit_OfARimEdgeWithBothEndsOutside_ReportsTheDepth_InTheReportAndTheRun()
        {
            // the rim x = 8 has its ends at y = -2 and 12, outside: the depth 2 is only found by a ray from inside the edge
            foreach (Similarity s in Similarity.All()) {
                MeshSheetExtension op = Op(Sheet(-2, 8, 5), Cube(), s);
                Assert.False(op.Compute());
                Assert.Equal(Status.DepthAboveLimit, op.Status);
                // (a rotated box has a smaller or larger diagonal, the depth itself is the same)
                Assert.InRange(op.Report.MaxDepth / s.Scale, 2 - 1e-6, 2.3);
                Assert.Equal(op.Report.MaxDepth / op.Report.Diagonal, op.Report.MaxDepthRelative, 12);
                SheetExtensionRun run = Assert.Single(op.Report.Runs);
                Assert.Equal(Status.DepthAboveLimit, run.Refusal);
                Assert.True(run.DepthAboveLimit);
                Assert.Equal(op.Report.MaxDepth, run.MaxDepth);
                Assert.Equal(op.Report.MaxDepthRelative, run.MaxDepthRelative);
                Assert.Equal(op.Report.Witness, run.Witness);
            }
        }

        [Fact]
        public void ThePipelineReport_OfARefusedSheet_HasTheDepthOfTheRim()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Cube(), Sheet(-2, 8, 5) }, ExactMeshBoolean.Operations.Difference) {
                SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets,
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }
            };
            Assert.False(p.Compute());
            SolidBooleanSheetExtension e = Assert.Single(p.Report.SheetExtensions);
            Assert.Equal(Status.DepthAboveLimit, e.Status);
            Assert.Equal(2.0, e.Depth, 1);
            Assert.True(e.DepthRelative > 0.05, "relative " + e.DepthRelative);
        }

        [Fact]
        public void ARefusalAtARimVertex_HasItsRun()
        {
            // the rim vertices are inside: the refusal comes before any strip
            MeshSheetExtension op = Op(Grid(new double[] { -2, 8 }, new double[] { -2, 3, 7, 12 }, (x, y) => new Vector3d(x, y, 5)), Cube());
            Assert.False(op.Compute());
            Assert.Equal(Status.DepthAboveLimit, op.Status);
            SheetExtensionRun run = Assert.Single(op.Report.Runs);
            Assert.Equal(Status.DepthAboveLimit, run.Refusal);
            Assert.Equal(2.0, run.MaxDepth, 9);
            Assert.True(run.InsideLength > 9);
        }

        [Fact]
        public void TwoRuns_OnlyTheRefusedOneCarriesTheRefusal()
        {
            // two separate strips in one sheet: z = 3 ends 0.2 short, z = 7 ends 2 short
            DMesh3 sheet = Sheet(-2, 9.8, 3);
            MeshEditor.Append(sheet, Sheet(-2, 8, 7));
            MeshSheetExtension op = Op(sheet, Cube());
            Assert.False(op.Compute());
            Assert.Equal(2, op.Report.Runs.Count);
            SheetExtensionRun refused = Assert.Single(op.Report.Runs, r => r.Refusal != Status.Success);
            Assert.Equal(op.Status, refused.Refusal);
            Assert.Equal(7.0, op.Sheet.GetEdgePoint(refused.EdgeIds[0], 0.5).z, 9);
        }

        [Theory]
        [InlineData(Status.MeetsOtherTool)]
        [InlineData(Status.MeetsSheet)]
        [InlineData(Status.CurveRule)]
        public void TwoRuns_ARefusalOfOneStrip_IsOnlyInItsRun(Status expected)
        {
            // two sheets, one below the other: only the strip of the one at z = 7 (slot: z = 5) is refused
            DMesh3 work = Cube(), sheet;
            var tools = new List<DMesh3>();
            double z = 7;
            if (expected == Status.MeetsOtherTool) {
                sheet = Sheet(-2, 9.8, 3);
                MeshEditor.Append(sheet, Sheet(-2, 9.8, 7));
                tools.Add(Box(9.85, 4, 6.9, 9.95, 6, 7.1));
            } else if (expected == Status.MeetsSheet) {
                // a wall x = 9.95 of the same sheet mesh, its rim outside the cube: the strip that starts at 9.9 runs into it, the one that starts at 9.99 does not
                sheet = Sheet(-2, 9.99, 3);
                MeshEditor.Append(sheet, Sheet(-2, 9.9, 7));
                DMesh3 wall = Grid(new[] { -2.3, 5.0, 12.1 }, new[] { -2.0, 5.0, 12.0 }, (y, h) => new Vector3d(9.95, y, h));
                MeshEditor.Append(sheet, wall);
            } else {
                // a slot with a thin pin between two rim vertices, up to z = 8: the sheet at z = 5 pierces it, the one at z = 9 passes above
                z = 5;
                DMesh3 slotAndFin = SheetGeometry.PrismXZ(new[] {
                    new Vector2d(0, 0), new Vector2d(9.85, 0), new Vector2d(9.85, 10), new Vector2d(9.55, 10),
                    new Vector2d(9.55, 2), new Vector2d(9.5, 2), new Vector2d(9.5, 10), new Vector2d(0, 10) }, 0, 10);
                work = SheetGeometry.Union(slotAndFin, Box(9.51, 4.5, 1.0, 9.515, 5.5, 8.0));
                double[] xs = { -2.3, 1.1, 5.0, 9.4 }, ys = { 0.3, 2.0, 4.0, 6.0, 8.0, 9.7 };
                sheet = Grid(xs, ys, (x, y) => new Vector3d(x, y, 9));
                sheet.ReverseOrientation();
                DMesh3 lower = Grid(xs, ys, (x, y) => new Vector3d(x, y, 5));
                lower.ReverseOrientation();
                MeshEditor.Append(sheet, lower);
            }
            MeshSheetExtension op = Op(sheet, work);
            op.OtherTools = tools;
            Assert.False(op.Compute());
            Assert.Equal(expected, op.Status);
            Assert.True(op.Report.Runs.Count >= 2);
            SheetExtensionRun refused = Assert.Single(op.Report.Runs, r => r.Refusal != Status.Success);
            Assert.Equal(expected, refused.Refusal);
            Assert.Equal(z, op.Sheet.GetEdgePoint(refused.EdgeIds[0], 0.5).z, 9);
        }

        [Theory]
        [InlineData(Status.UncertaintyAboveLimit)]
        [InlineData(Status.MeetsOtherTool)]
        public void ARefusalAfterTheStripIsBuilt_IsInTheRun(Status expected)
        {
            MeshSheetExtension op = Op(Sheet(-2, 9.8, 5), Cube());
            if (expected == Status.UncertaintyAboveLimit)
                op.MaxUOverSmallerPart = 0;
            else
                op.OtherTools = new List<DMesh3> { Box(9.85, 4, 4, 9.95, 6, 6) };
            Assert.False(op.Compute());
            Assert.Equal(expected, op.Status);
            SheetExtensionRun run = Assert.Single(op.Report.Runs);
            Assert.Equal(expected, run.Refusal);
            Assert.Equal(op.Report.Witness, run.Witness);
        }

        [Fact]
        public void ComputeAgain_AfterARefusal_AndAfterSuccess_GivesTheSameReport()
        {
            MeshSheetExtension op = Op(Sheet(-2, 8, 5), Cube());
            Assert.False(op.Compute());
            double depth = op.Report.MaxDepth;
            Assert.False(op.Compute());
            Assert.Equal(depth, op.Report.MaxDepth);
            op.MaxExtension = 0.2;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(Status.Success, Assert.Single(op.Report.Runs).Refusal);
            Assert.Equal("", op.Report.Runs[0].Witness);
        }

        // ---------------------------------------------------------------- the warning of a sheet curved towards its rim (#4136)

        static double[] Steps(double from, double to, int n) => Enumerable.Range(0, n + 1).Select(i => from + (to - from) * i / n).ToArray();

        // a cylinder patch of radius 5 around the y axis, rows of 0.1 rad, its top rim (phi = 0) running in +x there
        static DMesh3 Cylinder(int rows, bool otherDiagonal = false, int along = 28) => Grid(Steps(-1, 0, rows), Steps(-2.25, 11.75, along),
            (phi, y) => new Vector3d(5 * Math.Sin(phi), y, 5 * Math.Cos(phi)), otherDiagonal);

        [Theory]
        [InlineData(10, false, 28)]
        [InlineData(10, true, 28)]
        [InlineData(200, false, 28)]        // fine rows: the triangles next to the rim hardly turn
        [InlineData(200, false, 4)]         // triangles long along the rim
        public void CurvedDelta_OfASheetCurvedTowardsItsRim_IsTheDepthOverTheRadius(int rows, bool otherDiagonal, int along)
        {
            double expected = 0.6 / Math.Cos(0.05) / 5;
            double exact = double.NaN;
            foreach (Similarity s in Similarity.All()) {
                MeshSheetExtension op = Op(Cylinder(rows, otherDiagonal, along), Box(-3, 0, 0, 0.6, 10, 10), s);
                Assert.True(op.Diagnose(), op.Error);
                double curved = op.Report.Runs[0].CurvedDelta;
                Assert.InRange(curved, 0.85 * expected, 1.2 * expected);
                if (s == Similarity.Identity) exact = curved;
                else if (s.IsExact) Assert.Equal(exact, curved);
                Assert.True(op.Diagnose(), op.Error);
                Assert.Equal(curved, op.Report.Runs[0].CurvedDelta);
            }
        }

        // the ray rises by 0.05 rad and the exit face by 0.19: the exit angle 0.14 is above delta_min + margin = 0.1, below the turning 0.12 + margin of the cylinder
        [Fact]
        public void AGrazingExit_OfACurvedSheet_IsWarnedAbout_NotRefused()
        {
            double k = 1 / Math.Tan(0.19);
            var wedge = new DMesh3();
            Prism(wedge, 0, 10, -6, 4.8, 0.45 - 0.2 * k, 4.8, 0.45 + 0.2 * k, 5.2, -6, 5.2);
            MeshSheetExtension curved = Op(Cylinder(10), wedge);
            Assert.True(curved.Compute(), curved.Error);
            SheetExtensionRun run = Assert.Single(curved.Report.Runs);
            Assert.True(run.CurvedExitMayGraze);
            Assert.False(run.GrazingExit);

            // no warning where the check already tilts further than the curvature does
            curved.DeltaMin = 0.3;
            Assert.True(curved.Diagnose(), curved.Error);
            run = Assert.Single(curved.Report.Runs);
            Assert.True(run.GrazingExit);
            Assert.False(run.CurvedExitMayGraze);

            DMesh3 flat = Grid(new double[] { -5, -2.5, 0 }, Steps(-2.25, 11.75, 28), (x, y) => new Vector3d(x, y, 5 + Math.Tan(0.05) * x));
            MeshSheetExtension op = Op(flat, wedge);
            Assert.True(op.Compute(), op.Error);
            run = Assert.Single(op.Report.Runs);
            Assert.False(run.CurvedExitMayGraze);
            Assert.InRange(run.CurvedDelta, 0, 1e-9);
        }

        // vertices moved by a tenth of the edge length off a flat sheet: noise, not curvature
        [Theory]
        [InlineData(12)]
        [InlineData(48)]
        public void TheNoiseOfAFlatSheet_IsNotReadAsCurvature(int n)
        {
            var random = new Random(3);
            double h = 12.0 / n;
            DMesh3 sheet = Grid(Steps(-2, 10, n), Steps(-2, 12, n), (x, y) => new Vector3d(x, y, 5 + 0.1 * h * (2 * random.NextDouble() - 1)));
            MeshSheetExtension op = Op(sheet, Box(0, 0, 0, 10.3, 10, 10));
            Assert.True(op.Diagnose(), op.Error);
            Assert.All(op.Report.Runs, r => Assert.InRange(r.CurvedDelta, 0, op.DeltaMin));
            Assert.All(op.Report.Runs, r => Assert.False(r.CurvedExitMayGraze));
        }

        // one bend of 40 degrees behind the rim and nothing else: the warning takes no more than the sheet turns
        [Theory]
        [InlineData(0.1)]
        [InlineData(0.3)]
        [InlineData(0.6)]
        public void ASingleBend_CountsNoMoreThanItsAngle(double behind)
        {
            double bend = 40 * Math.PI / 180;
            double[] x = Steps(-4, 9.4 - behind, 16).Concat(Steps(9.4 - behind, 9.4, 8).Skip(1)).ToArray();
            DMesh3 sheet = Grid(x, Steps(-2, 12, 28), (u, y) => new Vector3d(u, y, 5 + Math.Max(0, u - (9.4 - behind)) * Math.Tan(bend)));
            MeshSheetExtension op = Op(sheet, Box(0, 0, -20, 10, 10, 20));
            op.MaxExtension = 0.61 / sheet.GetBounds().DiagonalLength;          // the rim is about as deep as the limit: the fit over two limits overshoots
            Assert.True(op.Diagnose(), op.Error);
            Assert.All(op.Report.Runs, r => Assert.InRange(r.CurvedDelta, 0, bend + 1e-9));
        }

        // a wall and then a short flange that ends inside: the 90 degree fold is no turning of the flange
        [Fact]
        public void AFold_IsNotCurvature()
        {
            var profile = new[] { new Vector3d(-0.2, 0, 4.4), new Vector3d(0, 0, 4.7), new Vector3d(0.2, 0, 5), new Vector3d(0.5, 0, 5) };
            DMesh3 sheet = Grid(new double[] { 0, 1, 2, 3 }, Steps(-2, 12, 28), (i, y) => new Vector3d(profile[(int)i].x, y, profile[(int)i].z));
            MeshSheetExtension op = Op(sheet, Box(-3, 0, 4.5, 0.6, 10, 5.5));
            Assert.True(op.Diagnose(), op.Error);
            Assert.All(op.Report.Runs, r => Assert.InRange(r.CurvedDelta, 0, 1e-9));
        }

        // a rim that ends inside the cube and reaches past it on both sides: between the two corners the interpolated directions lean along the rim, the sheet itself
        // has 0.97 to go, 4.6 % of its diagonal
        [Fact]
        public void ARimWithinTheLimit_IsNotRefusedForTheSlantOfItsInterpolatedDirections()
        {
            DMesh3 sheet = Grid(new double[] { -2, 9.03 }, new double[] { -4, 14 }, (x, y) => new Vector3d(x, y, 5));
            MeshSheetExtension op = Op(sheet, Box(0, 0, 0, 10, 10, 10));
            Assert.True(op.Compute(), op.Error);
            Assert.False(Assert.Single(op.Report.Runs).DepthAboveLimit);
            MeshSheetExtension diagnosed = Op(sheet, Box(0, 0, 0, 10, 10, 10));
            Assert.True(diagnosed.Diagnose(), diagnosed.Error);
            Assert.False(Assert.Single(diagnosed.Report.Runs).DepthAboveLimit);
        }

        // ---------------------------------------------------------------- shells that overlap or nest

        [Fact]
        public void TheDiagnosedDepth_InOverlappingAndNestedShells_GoesToTheExitOfTheSolid()
        {
            // the ray from the rim x = 3.9 meets the second box at x = 4, inside the first one, and leaves the solid at x = 10
            DMesh3 overlapping = Boxes(new double[] { 0, 0, 0, 6, 10, 10 }, new double[] { 4, 1, 1, 10, 9, 9 });
            // the ray meets a shell inside the box at x = 5 and x = 7 before it leaves at x = 10
            DMesh3 nested = Boxes(new double[] { 0, 0, 0, 10, 10, 10 }, new double[] { 5, 1, 1, 7, 9, 9 });
            foreach (Similarity s in Similarity.All()) {
                foreach ((DMesh3 work, double depth) in new[] { (overlapping, 6.1), (nested, 6.1) }) {
                    MeshSheetExtension op = Op(Sheet(-2, 3.9, 5), work, s);
                    op.DiagnosisSamples = 1;
                    Assert.True(op.Diagnose(), op.Error);
                    SheetExtensionRun run = Assert.Single(op.Report.Runs);
                    Assert.InRange(run.MeanDepth / s.Scale, depth - 1e-6, depth + 1e-6);
                    Assert.True(run.DepthAboveLimit);
                }
            }
        }

        [Theory]
        [InlineData(false, 82.0)]       // two overlapping boxes: the second stands 0.5 above the first
        [InlineData(true, 50.0)]        // a box inside the box, both outward
        public void TheSmallerPart_OfAWorkpieceWithTwoShells_CountsTheSharedSpaceOnce(bool nested, double cutOff)
        {
            DMesh3 work = Boxes(new double[] { 0, 0, 0, 10, 10, 10 }, nested ? new double[] { 1, 1, 1, 9, 9, 9.8 } : new double[] { 1, 1, 1, 9, 9, 10.5 });
            DMesh3 sheet = Grid(new double[] { -2, 5, 9.75 }, new double[] { -2, 3, 7, 12 }, (x, y) => new Vector3d(x, y, 9.5));
            sheet.ReverseOrientation();
            foreach (Similarity s in Similarity.All()) {
                MeshSheetExtension op = Op(sheet, work, s);
                op.MaxExtension = 0.06;
                Assert.True(op.Compute(), s.Name + ": " + op.Error);
                double cube = s.Scale * s.Scale * s.Scale;
                Assert.InRange(op.Report.SmallerPart / cube, cutOff - 1e-3, cutOff + 1e-3);
                Assert.InRange(op.Report.URelativeToWorkpiece * (nested ? 1000 : 1032) * cube / op.Report.U, 1 - 1e-6, 1 + 1e-6);
                Assert.Equal(op.Report.URelativeToWorkpiece, op.Report.Runs.Sum(r => r.URelativeToWorkpiece), 12);
                double smaller = op.Report.SmallerPart;
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(smaller, op.Report.SmallerPart);
            }
        }

        [Fact]
        public void TheSmallerPart_OfAShellThatCrossesItself_CountsTheDoubledSpaceOnce()
        {
            // the cross-section winds twice round [2, 6] x [2, 6]: area 60 as a solid, 76 as a signed sum over the triangles
            var work = new DMesh3();
            Prism(work, 0, 10, 0, 0, 6, 0, 6, 6, 2, 6, 2, 2, 8, 2, 8, 8, 0, 8);
            MeshSheetExtension op = Op(Sheet(-2, 7.9, 5), work);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(240.0, op.Report.SmallerPart, 6);
            Assert.Equal(op.Report.U / 600, op.Report.URelativeToWorkpiece, 12);
        }

        // ---------------------------------------------------------------- the limit between the points of the strip

        [Fact]
        public void TheDepthBetweenThePointsOfTheStrip_IsTheShorterOfTheTwoRays()
        {
            // a ridge over a rim whose corners lean outwards: between them the interpolated ray meets the falling side of the ridge before the ray at a right angle
            // does, and both are above the limit. The witness is never deeper than the deepest interpolated ray
            var ridge = new DMesh3();
            Prism(ridge, 0, 10, 0, 0, 10, 0, 10, 9.6, 7, 10.05, 5, 10.2, 3, 10.05, 0, 9.6);
            double[] x = { -3, -1, 3, 7, 11, 13 }, top = { 9.16, 8.96, 9.36, 9.36, 8.96, 9.16 };
            DMesh3 sheet = Grid(new double[] { 0, 1, 2, 3, 4, 5 }, new double[] { 0, 1 }, (i, t) => new Vector3d(x[(int)i], 5, t == 0 ? -1 : top[(int)i]));
            MeshSheetExtension op = Op(sheet, ridge);
            op.MaxExtension = 0.042;                                         // 0.8: above the rim vertices (0.69), below the middle (0.84)
            Assert.False(op.Compute());
            Assert.Equal(Status.DepthAboveLimit, op.Status);
            Assert.True(op.Report.Witness.Contains("between the points"), op.Report.Witness + " " + op.Report.SubdivisionPoints);
            string depth = op.Report.Witness.Split(' ')[1];
            Assert.True(double.Parse(depth, CultureInfo.InvariantCulture) <= op.Report.MaxDepth, op.Report.Witness + ", max depth " + op.Report.MaxDepth);
        }

        [Fact]
        public void ARimDeeperThanTheLimitBetweenItsVertices_IsRefused()
        {
            // the block has a low ridge; the rim z = 9.275 runs under it, deepest (0.85) between its two vertices, where the outer edge needs no subdivision
            var ridge = new DMesh3();
            Prism(ridge, 0, 10, 0, 0, 10, 0, 10, 10, 5, 10.125, 0, 10);
            DMesh3 sheet = Grid(new double[] { -1, 1, 9, 11 }, new double[] { -1, 5, 9.275 }, (x, z) => new Vector3d(x, 5, z));
            foreach (Similarity s in Similarity.All().Where(f => f.IsExact)) {
                MeshSheetExtension op = Op(sheet, ridge, s);
                Assert.False(op.Compute());
                Assert.Equal(Status.DepthAboveLimit, op.Status);
                Assert.True(op.Report.MaxDepthRelative > op.MaxExtension);
                Assert.Contains("between the points", op.Report.Witness);
                Assert.True(op.Report.HasWitnessPoint);
                Assert.Equal(Status.DepthAboveLimit, Assert.Single(op.Report.Runs).Refusal);
                op.MaxExtension = 0.06;
                Assert.True(op.Compute(), op.Error);
            }
        }
    }
}
