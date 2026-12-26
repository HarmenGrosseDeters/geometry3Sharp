using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshSheetExtension_A_Tests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            int[,] tris = new int[,] {
                { v0, v3, v2 }, { v0, v2, v1 },
                { v4, v5, v6 }, { v4, v6, v7 },
                { v0, v4, v7 }, { v0, v7, v3 },
                { v1, v2, v6 }, { v1, v6, v5 },
                { v0, v1, v5 }, { v0, v5, v4 },
                { v3, v7, v6 }, { v3, v6, v2 }
            };
            for (int i = 0; i < tris.GetLength(0); ++i) {
                if (inward)
                    m.AppendTriangle(tris[i, 0], tris[i, 2], tris[i, 1]);
                else
                    m.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            }
            return m;
        }

        static DMesh3 MakeRectSheet(double x0, double y0, double x1, double y1, double z)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        static double SignedVolume(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return 0.0;
            double v = 0.0;
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                v += a.Dot(b.Cross(c));
            }
            return v / 6.0;
        }

        [Fact]
        public void Compute_FlushSidesShortFront_ExtendsAndCutsCleanly()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 s = MakeRectSheet(0.0, -1.0, 10.0, 9.9, 5.0);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.True(op.Report.Extended);
            Assert.True(op.Report.NewTriangles > 0);
            Assert.NotNull(op.Report.Cut);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Report.Cut));
            Assert.InRange(SignedVolume(op.Report.Cut), 500.0 - 1e-4, 500.0 + 1e-4);
        }

        [Fact]
        public void Compute_DeepChordRefusedInRefine_PopulatesReportMaxDepth()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 s = MakeRectSheet(-1.0, -1.0, 11.0, 8.0, 5.0);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.False(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, op.Status);
            Assert.True(op.Report.MaxDepth >= 2.0 - 1e-6);
            Assert.True(op.Report.MaxDepthRelative >= (2.0 / 15.0) - 1e-6);
        }

        [Fact]
        public void FlatSheetWithCollinearInteriorBridge_DoesNotTriggerGrazingExit()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            var s = new DMesh3();
            int v0 = s.AppendVertex(new Vector3d(-1.0, -1.0, 5.0));
            int v1 = s.AppendVertex(new Vector3d(11.0, -1.0, 5.0));
            int v2 = s.AppendVertex(new Vector3d(11.0, 9.9, 5.0));
            int v3 = s.AppendVertex(new Vector3d(-1.0, 9.9, 5.0));
            int v4 = s.AppendVertex(new Vector3d(5.0, 9.9, 5.0));
            int v5 = s.AppendVertex(new Vector3d(5.0, 9.8, 5.0));
            int v6 = s.AppendVertex(new Vector3d(5.0, 9.7, 5.0));
            int v7 = s.AppendVertex(new Vector3d(5.0, -1.0, 5.0));
            int v8 = s.AppendVertex(new Vector3d(5.1, 9.9, 5.0));
            s.AppendTriangle(v0, v7, v6);
            s.AppendTriangle(v0, v6, v4);
            s.AppendTriangle(v0, v4, v3);
            s.AppendTriangle(v4, v6, v5);
            s.AppendTriangle(v7, v1, v6);
            s.AppendTriangle(v6, v1, v5);
            s.AppendTriangle(v5, v1, v2);
            s.AppendTriangle(v5, v2, v8);
            s.AppendTriangle(v5, v8, v4);

            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            Assert.True(op.Diagnose());
            Assert.Single(op.Report.Runs);
            Assert.False(op.Report.Runs[0].GrazingExit);
            Assert.InRange(op.Report.Runs[0].MaxDelta, op.DeltaMin - 1e-9, op.DeltaMin + 1e-9);

            bool ok = op.Compute();

            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.NotNull(op.Report.Cut);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Report.Cut));
            Assert.InRange(SignedVolume(op.Report.Cut), 500.0 - 1e-4, 500.0 + 1e-4);
        }

        [Fact]
        public void Compute_WorkpieceWithCollinearBridgeOnExitFace_IsNotCoplanarContact()
        {
            var w = new DMesh3();
            int v0 = w.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = w.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
            int v2 = w.AppendVertex(new Vector3d(10.0, 10.0, 0.0));
            int v3 = w.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            int v4 = w.AppendVertex(new Vector3d(0.0, 0.0, 10.0));
            int v5 = w.AppendVertex(new Vector3d(10.0, 0.0, 10.0));
            int v6 = w.AppendVertex(new Vector3d(10.0, 10.0, 10.0));
            int v7 = w.AppendVertex(new Vector3d(0.0, 10.0, 10.0));
            int v8 = w.AppendVertex(new Vector3d(3.0, 10.0, 0.0));
            int v9 = w.AppendVertex(new Vector3d(3.0, 10.0, 10.0));
            int v10 = w.AppendVertex(new Vector3d(3.0, 10.0, 5.0));
            w.AppendTriangle(v0, v3, v8);
            w.AppendTriangle(v0, v8, v2);
            w.AppendTriangle(v0, v2, v1);
            w.AppendTriangle(v4, v5, v6);
            w.AppendTriangle(v4, v6, v9);
            w.AppendTriangle(v4, v9, v7);
            w.AppendTriangle(v0, v4, v7);
            w.AppendTriangle(v0, v7, v3);
            w.AppendTriangle(v1, v2, v6);
            w.AppendTriangle(v1, v6, v5);
            w.AppendTriangle(v0, v1, v5);
            w.AppendTriangle(v0, v5, v4);
            w.AppendTriangle(v3, v7, v9);
            w.AppendTriangle(v3, v9, v8);
            w.AppendTriangle(v8, v9, v10);
            w.AppendTriangle(v8, v10, v2);
            w.AppendTriangle(v10, v6, v2);
            w.AppendTriangle(v10, v9, v6);
            Assert.True(ExactMeshBoolean.IsWindingClosed(w));

            DMesh3 s = MakeRectSheet(-1.0, -1.0, 11.0, 9.9, 5.0);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.True(op.Report.Extended);
            Assert.NotNull(op.Report.Cut);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Report.Cut));
            Assert.InRange(SignedVolume(op.Report.Cut), 500.0 - 1e-4, 500.0 + 1e-4);
        }

        [Fact]
        public void Compute_ExitProtrusionDeeperThanMaxExtensionInsideOvershoot_RefusesDepthAboveLimit()
        {
            double[,] poly = new double[,] {
                { 0.0, 0.0 }, { 10.0, 0.0 }, { 10.0, 10.0 }, { 7.0, 10.0 },
                { 7.0, 10.14 }, { 3.0, 10.14 }, { 3.0, 10.0 }, { 0.0, 10.0 }
            };
            var w = new DMesh3();
            for (int i = 0; i < 8; ++i)
                w.AppendVertex(new Vector3d(poly[i, 0], poly[i, 1], 0.0));
            for (int i = 0; i < 8; ++i)
                w.AppendVertex(new Vector3d(poly[i, 0], poly[i, 1], 10.0));
            int[,] cap = new int[,] {
                { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 6 }, { 0, 6, 7 }, { 3, 4, 5 }, { 3, 5, 6 }
            };
            for (int i = 0; i < cap.GetLength(0); ++i) {
                w.AppendTriangle(cap[i, 0] + 8, cap[i, 1] + 8, cap[i, 2] + 8);
                w.AppendTriangle(cap[i, 0], cap[i, 2], cap[i, 1]);
            }
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                w.AppendTriangle(i, j, j + 8);
                w.AppendTriangle(i, j + 8, i + 8);
            }
            Assert.True(ExactMeshBoolean.IsWindingClosed(w));

            var s = new DMesh3();
            int s0 = s.AppendVertex(new Vector3d(-1.0, -1.0, 5.0));
            int s1 = s.AppendVertex(new Vector3d(11.0, -1.0, 5.0));
            int s2 = s.AppendVertex(new Vector3d(11.0, 9.3, 5.0));
            int s3 = s.AppendVertex(new Vector3d(8.0, 9.3, 5.0));
            int s4 = s.AppendVertex(new Vector3d(2.0, 9.3, 5.0));
            int s5 = s.AppendVertex(new Vector3d(-1.0, 9.3, 5.0));
            s.AppendTriangle(s0, s1, s2);
            s.AppendTriangle(s0, s2, s3);
            s.AppendTriangle(s0, s3, s4);
            s.AppendTriangle(s0, s4, s5);

            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            Assert.True(op.Diagnose());
            Assert.Single(op.Report.Runs);
            Assert.True(op.Report.Runs[0].DepthAboveLimit);

            bool ok = op.Compute();

            Assert.False(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, op.Status);
        }

        [Fact]
        public void Compute_InvertedQuadRefusal_PopulatesRunRefusalAndWitness()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            var s = new DMesh3();
            int v0 = s.AppendVertex(new Vector3d(-1.0, -1.0, 5.0));
            int v1 = s.AppendVertex(new Vector3d(11.0, -1.0, 5.0));
            int v2 = s.AppendVertex(new Vector3d(11.0, 9.9, 5.0));
            int v3 = s.AppendVertex(new Vector3d(5.05, 9.9, 5.0));
            int v4 = s.AppendVertex(new Vector3d(5.0, 9.75, 5.0));
            int v5 = s.AppendVertex(new Vector3d(4.95, 9.9, 5.0));
            int v6 = s.AppendVertex(new Vector3d(-1.0, 9.9, 5.0));
            s.AppendTriangle(v0, v1, v4);
            s.AppendTriangle(v1, v2, v4);
            s.AppendTriangle(v2, v3, v4);
            s.AppendTriangle(v4, v5, v6);
            s.AppendTriangle(v4, v6, v0);

            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.False(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.InvertedQuad, op.Status);
            Assert.Single(op.Report.Runs);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.InvertedQuad, op.Report.Runs[0].Refusal);
            Assert.False(string.IsNullOrEmpty(op.Report.Runs[0].Witness));
        }

        [Fact]
        public void Compute_SheetAlreadyThroughWorkpiece_SetsURelativeToWorkpieceToZero()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMesh3 s = MakeRectSheet(-1.0, -1.0, 11.0, 11.0, 5.0);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.False(op.Report.Extended);
            Assert.Equal(0.0, op.Report.U);
            Assert.Equal(0.0, op.Report.URelativeToWorkpiece);
        }

        [Fact]
        public void Compute_WorkpieceWithDisjointInwardShell_DoesNotProduceNegativeSmallerPart()
        {
            DMesh3 w = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0, false);
            DMesh3 inward = MakeBox(20.0, 20.0, 20.0, 35.0, 35.0, 35.0, true);
            var map = new Dictionary<int, int>();
            foreach (int v in inward.VertexIndices())
                map[v] = w.AppendVertex(inward.GetVertex(v));
            foreach (int t in inward.TriangleIndices()) {
                Index3i tv = inward.GetTriangle(t);
                w.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
            }
            Assert.True(ExactMeshBoolean.IsWindingClosed(w));

            DMesh3 s = MakeRectSheet(-1.0, -1.0, 11.0, 9.9, 5.0);
            var op = new MeshSheetExtension { Sheet = s, Workpiece = w };

            bool ok = op.Compute();

            Assert.True(ok);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, op.Status);
            Assert.NotNull(op.Report.Cut);
            Assert.InRange(SignedVolume(op.Report.Cut), 500.0 - 1e-4, 500.0 + 1e-4);
            Assert.InRange(op.Report.SmallerPart, 500.0 - 1e-4, 500.0 + 1e-4);
            Assert.False(double.IsNaN(op.Report.URelative));
        }
    }
}
