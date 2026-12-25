using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshSheetExtension_B_Tests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            AddBox(m, x0, y0, z0, x1, y1, z1);
            return m;
        }

        static void AddBox(DMesh3 m, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var id = new int[8];
            for (int i = 0; i < 8; ++i)
                id[i] = m.AppendVertex(new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1));
            int[] t = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 7, 3, 2, 6, 7, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < 36; i += 3)
                m.AppendTriangle(id[t[i]], id[t[i + 1]], id[t[i + 2]]);
        }

        static DMesh3 FanPrismAlongY(params double[] xz)
        {
            int n = xz.Length / 2;
            var m = new DMesh3();
            for (int s = 0; s < 2; ++s)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(xz[2 * i], 10 * s, xz[2 * i + 1]));
            for (int i = 1; i + 1 < n; ++i) {
                m.AppendTriangle(0, i, i + 1);
                m.AppendTriangle(n, n + i + 1, n + i);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + j, j);
                m.AppendTriangle(i, n + i, n + j);
            }
            return m;
        }

        static DMesh3 Grid(double[] us, double[] vs, Func<double, double, Vector3d> f, Func<double, double, bool> keep = null)
        {
            var m = new DMesh3();
            foreach (double u in us)
                foreach (double v in vs)
                    m.AppendVertex(f(u, v));
            int n = vs.Length;
            for (int i = 0; i + 1 < us.Length; ++i)
                for (int j = 0; j + 1 < n; ++j) {
                    if (keep != null && !keep((us[i] + us[i + 1]) / 2, (vs[j] + vs[j + 1]) / 2))
                        continue;
                    int a = i * n + j, b = a + n;
                    m.AppendTriangle(a, b, b + 1);
                    m.AppendTriangle(a, b + 1, a + 1);
                }
            return m;
        }

        [Fact]
        public void DepthAboveLimitOfARimEdgeWithBothEndsOutside_ReportsTheDepth()
        {
            DMesh3 bar = Box(0, 0, 0, 1, 10, 1);
            DMesh3 sheet = Grid(new double[] { -8, -4, 4, 8 }, new double[] { -8, 0, 3.5 }, (x, y) => new Vector3d(x, y, 0.5));
            var op = new MeshSheetExtension { Sheet = sheet, Workpiece = bar };
            Assert.False(op.Compute());
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, op.Status);
            Assert.Equal(6.5, op.Report.MaxDepth, 9);
            Assert.Equal(6.5 / Math.Sqrt(16 * 16 + 11.5 * 11.5), op.Report.MaxDepthRelative, 9);
        }

        [Fact]
        public void ARefusedRun_CarriesItsRefusalAndItsWitness()
        {
            DMesh3 cube = Box(0, 0, 0, 10, 10, 10);
            DMesh3 sheet = Grid(new double[] { -2, 5, 9.5, 9.9 }, new double[] { -2, 3, 4.9, 5.1, 7, 12 }, (x, y) => new Vector3d(x, y, 5),
                (x, y) => !(x > 9.5 && y > 4.9 && y < 5.1));
            var op = new MeshSheetExtension { Sheet = sheet, Workpiece = cube };
            Assert.False(op.Compute());
            Assert.Equal(MeshSheetExtension.ExtensionStatus.InvertedQuad, op.Status);
            SheetExtensionRun run = Assert.Single(op.Report.Runs);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.InvertedQuad, run.Refusal);
            Assert.NotEqual("", run.Witness);
        }

        [Fact]
        public void ARimDeeperThanTheLimitBetweenItsVertices_IsRefused()
        {
            DMesh3 ridge = FanPrismAlongY(0, 0, 10, 0, 10, 10, 5, 10.125, 0, 10);
            DMesh3 sheet = Grid(new double[] { -1, 1, 9, 11 }, new double[] { -1, 5, 9.275 }, (x, z) => new Vector3d(x, 5, z));
            double limit = 0.05 * Math.Sqrt(12 * 12 + 10.275 * 10.275);
            double depthUnderTheRidge = 10.125 - 9.275;
            Assert.True(depthUnderTheRidge > 1.07 * limit);
            var op = new MeshSheetExtension { Sheet = sheet, Workpiece = ridge };
            bool ok = op.Compute();
            Assert.True(!ok && op.Status == MeshSheetExtension.ExtensionStatus.DepthAboveLimit,
                "status " + op.Status + ", depth " + op.Report.MaxDepthRelative.ToString("R") + " of the diagonal, limit " + op.MaxExtension.ToString("R"));
        }

        [Fact]
        public void TheDiagnosedDepth_GoesToWhereTheRayLeavesTheWorkpiece()
        {
            var overlapping = new DMesh3();
            AddBox(overlapping, 0, 0, 0, 10, 10, 10);
            AddBox(overlapping, 9, -3, -3, 14, 13, 13);
            DMesh3 level = Grid(new double[] { -2, 5, 8.75 }, new double[] { -5, 3, 7, 15 }, (x, y) => new Vector3d(x, y, 5));
            var a = new MeshSheetExtension { Sheet = level, Workpiece = overlapping };
            Assert.True(a.Diagnose());

            DMesh3 notched = FanPrismAlongY(5, 5, 5, 10, 0, 10, 0, -2, 10, -2, 10, 5);
            DMesh3 diagonal = Grid(new double[] { -2, 2, 4.875 }, new double[] { -1, 5, 11 }, (x, y) => new Vector3d(x, y, 10 - x));
            var b = new MeshSheetExtension { Sheet = diagonal, Workpiece = notched };
            Assert.True(b.Diagnose());

            double exitA = 14 - 8.75, exitB = (10 - 4.875) * Math.Sqrt(2);
            Assert.True(a.Report.MaxDepth > 0.999 * exitA && a.Report.Runs[0].NoExitWithinLimit
                && b.Report.MaxDepth > 0.999 * exitB && b.Report.Runs[0].NoExitWithinLimit,
                "overlapping shells: depth " + a.Report.MaxDepth.ToString("R") + " expected at least " + exitA.ToString("R") + ", too deep " + a.Report.Runs[0].NoExitWithinLimit
                + "; ray through a reflex edge: depth " + b.Report.MaxDepth.ToString("R") + " expected at least " + exitB.ToString("R") + ", too deep " + b.Report.Runs[0].NoExitWithinLimit);
        }

        [Fact]
        public void TheSmallerPart_OfAWorkpieceWithOverlappingShells_IsTheVolumeCutOff()
        {
            var work = new DMesh3();
            AddBox(work, 0, 0, 0, 10, 10, 10);
            AddBox(work, 1, 1, 1, 9, 9, 10.5);
            DMesh3 sheet = Grid(new double[] { -2, 5, 9.75 }, new double[] { -2, 3, 7, 12 }, (x, y) => new Vector3d(x, y, 9.5));
            sheet.ReverseOrientation();
            var op = new MeshSheetExtension { Sheet = sheet, Workpiece = work };
            Assert.True(op.Compute());
            Assert.True(op.Report.Extended);
            Assert.Equal(950.0, MeshSheetExtension.Volume(op.Report.Cut), 6);
            double cutOff = 10 * 10 * 0.5 + 8 * 8 * 0.5;
            Assert.Equal(cutOff, op.Report.SmallerPart, 6);
        }
    }
}
