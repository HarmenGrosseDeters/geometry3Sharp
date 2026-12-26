using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshSheetExtension_B_Tests
    {
        private static void AppendBox(DMesh3 mesh, double x0, double y0, double z0, double x1, double y1, double z1, bool inward)
        {
            int v0 = mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = mesh.AppendVertex(new Vector3d(x0, y1, z1));

            int[,] tris = new int[,]
            {
                { v0, v3, v2 }, { v0, v2, v1 },
                { v4, v5, v6 }, { v4, v6, v7 },
                { v0, v4, v7 }, { v0, v7, v3 },
                { v1, v2, v6 }, { v1, v6, v5 },
                { v0, v1, v5 }, { v0, v5, v4 },
                { v3, v7, v6 }, { v3, v6, v2 }
            };

            for (int i = 0; i < tris.GetLength(0); ++i)
            {
                if (inward)
                {
                    mesh.AppendTriangle(tris[i, 0], tris[i, 2], tris[i, 1]);
                }
                else
                {
                    mesh.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
                }
            }
        }

        private static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 mesh = new DMesh3();
            AppendBox(mesh, x0, y0, z0, x1, y1, z1, false);
            return mesh;
        }

        private static DMesh3 MakeBoxWithCollinearStitchOnMaxX(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = mesh.AppendVertex(new Vector3d(x0, y1, z1));
            int v8 = mesh.AppendVertex(new Vector3d(x1, 0.5 * (y0 + y1), 0.5 * (z0 + z1)));

            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v4, v7);
            mesh.AppendTriangle(v0, v7, v3);
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v3, v7, v6);
            mesh.AppendTriangle(v3, v6, v2);

            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v8, v5);
            mesh.AppendTriangle(v8, v6, v5);
            mesh.AppendTriangle(v1, v6, v8);
            return mesh;
        }

        private static DMesh3 MakeHorizontalRect(double x0, double x1, double y0, double y1, double z)
        {
            DMesh3 sheet = new DMesh3();
            int v0 = sheet.AppendVertex(new Vector3d(x0, y0, z));
            int v1 = sheet.AppendVertex(new Vector3d(x1, y0, z));
            int v2 = sheet.AppendVertex(new Vector3d(x1, y1, z));
            int v3 = sheet.AppendVertex(new Vector3d(x0, y1, z));
            sheet.AppendTriangle(v0, v1, v2);
            sheet.AppendTriangle(v0, v2, v3);
            return sheet;
        }

        private static double SignedVolume(DMesh3 mesh)
        {
            double total = 0.0;
            Vector3d a = Vector3d.Zero;
            Vector3d b = Vector3d.Zero;
            Vector3d c = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices())
            {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                total += a.Dot(b.Cross(c));
            }
            return total / 6.0;
        }

        [Fact]
        public void OuterTouches_BothEndpointsOnNonCoplanarFaces_ExtendsChordAndCutsHalfVolume()
        {
            DMesh3 workpiece = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 sheet = new DMesh3();
            int v0 = sheet.AppendVertex(new Vector3d(-1.0, -1.0, 5.0));
            int v1 = sheet.AppendVertex(new Vector3d(9.625, 0.0, 5.0));
            int v2 = sheet.AppendVertex(new Vector3d(10.0, 0.25, 5.0));
            int v3 = sheet.AppendVertex(new Vector3d(11.0, 11.0, 5.0));
            int v4 = sheet.AppendVertex(new Vector3d(-1.0, 11.0, 5.0));
            sheet.AppendTriangle(v0, v1, v4);
            sheet.AppendTriangle(v1, v2, v4);
            sheet.AppendTriangle(v2, v3, v4);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.True(op.Report.Extended);
            Assert.True(op.Report.NewTriangles > 0);
            Assert.NotNull(op.Report.Cut);
            Assert.InRange(SignedVolume(op.Report.Cut), 499.9, 500.1);
        }

        [Fact]
        public void DepthAboveLimit_DeepChordInRefine_ReportsNonZeroMaxDepth()
        {
            DMesh3 workpiece = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 sheet = MakeHorizontalRect(-1.0, 8.0, -1.0, 11.0, 5.0);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            Assert.False(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, op.Status);
            Assert.InRange(op.Report.MaxDepth, 1.99, 2.01);
            Assert.InRange(op.Report.MaxDepthRelative, (2.0 / 15.0) - 1e-4, (2.0 / 15.0) + 1e-4);
        }

        [Fact]
        public void Coplanar_CollinearStitchTriangleOnExitFace_DoesNotRefusePerpendicularStrip()
        {
            DMesh3 workpiece = MakeBoxWithCollinearStitchOnMaxX(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 sheet = MakeHorizontalRect(-1.0, 9.875, -1.0, 11.0, 5.0);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.True(op.Report.Extended);
            Assert.NotNull(op.Report.Cut);
            Assert.InRange(SignedVolume(op.Report.Cut), 499.9, 500.1);
        }

        [Fact]
        public void KappaAt_CollinearInteriorNeighborOnFlatSheet_DoesNotCauseGrazingExit()
        {
            DMesh3 workpiece = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 sheet = new DMesh3();
            int v0 = sheet.AppendVertex(new Vector3d(-1.0, -1.0, 5.0));
            int v1 = sheet.AppendVertex(new Vector3d(9.875, -1.0, 5.0));
            int v2 = sheet.AppendVertex(new Vector3d(9.875, 11.0, 5.0));
            int v3 = sheet.AppendVertex(new Vector3d(-1.0, 11.0, 5.0));
            int v4 = sheet.AppendVertex(new Vector3d(9.875, 4.875, 5.0));
            int v5 = sheet.AppendVertex(new Vector3d(9.875, 5.125, 5.0));
            int v6 = sheet.AppendVertex(new Vector3d(9.75, 5.0, 5.0));
            int v7 = sheet.AppendVertex(new Vector3d(9.8125, 4.9375, 5.0));

            sheet.AppendTriangle(v6, v4, v5);
            sheet.AppendTriangle(v4, v6, v7);
            sheet.AppendTriangle(v1, v4, v7);
            sheet.AppendTriangle(v1, v7, v6);
            sheet.AppendTriangle(v0, v1, v6);
            sheet.AppendTriangle(v6, v5, v2);
            sheet.AppendTriangle(v6, v2, v3);
            sheet.AppendTriangle(v6, v3, v0);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.True(op.Report.Extended);
            Assert.Single(op.Report.Runs);
            Assert.InRange(op.Report.Runs[0].MaxDelta, op.DeltaMin - 1e-9, op.DeltaMin + 1e-9);
            Assert.NotNull(op.Report.Cut);
            Assert.InRange(SignedVolume(op.Report.Cut), 499.9, 500.1);
        }

        [Fact]
        public void Compute_NoChosenEdges_SetsURelativeToWorkpieceToZero()
        {
            DMesh3 workpiece = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 sheet = MakeHorizontalRect(-1.0, 11.0, -1.0, 11.0, 5.0);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.False(op.Report.Extended);
            Assert.Equal(0, op.Report.ChosenEdges);
            Assert.False(double.IsNaN(op.Report.URelativeToWorkpiece));
            Assert.Equal(0.0, op.Report.URelativeToWorkpiece, 12);
        }

        [Fact]
        public void Cut_WorkpieceWithDisjointInwardShell_SmallerPartIsNotNegative()
        {
            DMesh3 workpiece = new DMesh3();
            AppendBox(workpiece, 0.0, 0.0, 0.0, 10.0, 10.0, 10.0, false);
            AppendBox(workpiece, 20.0, 20.0, 20.0, 40.0, 40.0, 40.0, true);
            DMesh3 sheet = MakeHorizontalRect(-1.0, 9.875, -1.0, 11.0, 5.0);

            MeshSheetExtension op = new MeshSheetExtension
            {
                Sheet = sheet,
                Workpiece = workpiece
            };

            bool ok = op.Compute();
            if (ok)
            {
                Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
                Assert.InRange(op.Report.SmallerPart, 499.9, 500.1);
                Assert.False(double.IsNaN(op.Report.URelative));
            }
        }
    }
}
