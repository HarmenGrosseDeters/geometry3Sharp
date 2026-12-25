using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshSheetExtension_A_Tests
    {
        static void AddPrism(DMesh3 m, double[] xz, double y0, double y1, int[] caps)
        {
            int n = xz.Length / 2, o = m.VertexCount;
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < n; i++)
                    m.AppendVertex(new Vector3d(xz[2 * i], k == 0 ? y0 : y1, xz[2 * i + 1]));
            for (int i = 0; i < caps.Length; i += 3) {
                m.AppendTriangle(o + caps[i], o + caps[i + 1], o + caps[i + 2]);
                m.AppendTriangle(o + n + caps[i], o + n + caps[i + 2], o + n + caps[i + 1]);
            }
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(o + j, o + i, o + i + n);
                m.AppendTriangle(o + j, o + i + n, o + j + n);
            }
        }

        static void AddBox(DMesh3 m, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            AddPrism(m, new[] { x0, z0, x1, z0, x1, z1, x0, z1 }, y0, y1, new[] { 0, 1, 2, 0, 2, 3 });
        }

        static DMesh3 Cube()
        {
            var m = new DMesh3();
            AddBox(m, 0, 0, 0, 10, 10, 10);
            return m;
        }

        static DMesh3 OverlappingBoxes()
        {
            var m = new DMesh3();
            AddBox(m, 0, 0, 0, 6, 10, 10);
            AddBox(m, 4, 1, 1, 10, 9, 9);
            return m;
        }

        static DMesh3 Sheet(double x0, double x1, double y0, double y1, double z)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x0, y0, z)), b = m.AppendVertex(new Vector3d(x1, y0, z));
            int c = m.AppendVertex(new Vector3d(x1, y1, z)), d = m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        [Fact]
        public void DepthAboveLimit_ReportsTheDepth_WhenBothEndsOfTheRimEdgeAreOutside()
        {
            var op = new MeshSheetExtension { Sheet = Sheet(-2, 8, -2, 12, 5), Workpiece = Cube() };
            Assert.False(op.Compute());
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, op.Status);
            Assert.True(op.Report.MaxDepth >= 2 - 1e-9, "MaxDepth " + op.Report.MaxDepth);
        }

        [Fact]
        public void ARefusedRun_CarriesTheRefusingStatus()
        {
            var op = new MeshSheetExtension { Sheet = Sheet(-2, 8, -2, 12, 5), Workpiece = Cube() };
            Assert.False(op.Compute());
            Assert.Single(op.Report.Runs);
            Assert.Equal(op.Status, op.Report.Runs[0].Refusal);
        }

        [Fact]
        public void Diagnose_DepthIsTheDistanceToTheFirstExit_NotToTheFirstTouchedTriangle()
        {
            var groove = new DMesh3();
            AddPrism(groove, new double[] { 0, 0, 10, 0, 10, 10, 9.5, 10, 9, 5, 8.5, 10, 0, 10 }, 0, 10, new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 5, 0, 5, 6 });
            var a = new MeshSheetExtension { Sheet = Sheet(-2, 8.9, -2, 12, 5), Workpiece = groove, DiagnosisSamples = 1 };
            var b = new MeshSheetExtension { Sheet = Sheet(-2, 3.9, -2, 12, 5), Workpiece = OverlappingBoxes(), DiagnosisSamples = 1 };
            Assert.True(a.Diagnose());
            Assert.True(b.Diagnose());
            SheetExtensionRun ra = a.Report.Runs.Single(), rb = b.Report.Runs.Single();
            Assert.True(Math.Abs(ra.MeanDepth - 1.1) < 1e-9 && ra.NoExitWithinLimit && Math.Abs(rb.MeanDepth - 6.1) < 1e-9 && rb.NoExitWithinLimit,
                "groove: " + ra.MeanDepth + " " + ra.NoExitWithinLimit + ", overlapping boxes: " + rb.MeanDepth + " " + rb.NoExitWithinLimit);
        }

        [Fact]
        public void U_IsNotZero_WhereTheExitAngleIsBelowTheTilt()
        {
            var w = new DMesh3();
            AddPrism(w, new[] { 0, 0, 20, 0, 20, 5 - 10.0 / 32, 0, 5 + 10.0 / 32 }, 0, 10, new[] { 0, 1, 2, 0, 2, 3 });
            var op = new MeshSheetExtension { Sheet = Sheet(-2, 9.9, -20, 30, 5), Workpiece = w, DiagnosisSamples = 1 };
            Assert.True(op.Diagnose());
            double wedgeOfHalfTheExitAngle = 0.5 * 0.1 * 0.1 * Math.Sin(Math.Atan(1.0 / 32)) * 10;
            Assert.True(op.Report.U >= wedgeOfHalfTheExitAngle * (1 - 1e-9), "U " + op.Report.U + ", at least " + wedgeOfHalfTheExitAngle);
        }

        [Fact]
        public void SmallerPart_IsTheSmallerPartOfTheSolid_WhenTheWorkpieceHasOverlappingShells()
        {
            var op = new MeshSheetExtension { Sheet = Sheet(-2, 9.9, -20, 30, 3), Workpiece = OverlappingBoxes() };
            Assert.True(op.Compute(), op.Error);
            double below = 6 * 10 * 3 + 4 * 8 * 2;
            Assert.Equal(below, op.Report.SmallerPart, 6);
        }

        [Fact]
        public void Delta_OfASheetCurvedTowardsItsRim_IsItsTurningTimesTheDepth()
        {
            const double R = 5, step = 0.1;
            const int rows = 10, cols = 28;
            var s = new DMesh3();
            for (int i = 0; i <= rows; i++)
                for (int j = 0; j <= cols; j++) {
                    double phi = (i - rows) * step;
                    s.AppendVertex(new Vector3d(R * Math.Sin(phi), -2.25 + 0.5 * j, R * Math.Cos(phi)));
                }
            for (int i = 0; i < rows; i++)
                for (int j = 0; j < cols; j++) {
                    int a = i * (cols + 1) + j, b = a + cols + 1;
                    s.AppendTriangle(a, b, b + 1);
                    s.AppendTriangle(a, b + 1, a + 1);
                }
            var w = new DMesh3();
            AddBox(w, -3, 0, 0, 0.6, 10, 10);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };
            Assert.True(op.Compute(), op.Error);
            double expected = 0.6 / Math.Cos(step / 2) / R;
            Assert.True(op.Report.Runs[0].MaxDelta > 0.8 * expected, "MaxDelta " + op.Report.Runs[0].MaxDelta + ", expected " + expected + ", U " + op.Report.U);
        }
    }
}
