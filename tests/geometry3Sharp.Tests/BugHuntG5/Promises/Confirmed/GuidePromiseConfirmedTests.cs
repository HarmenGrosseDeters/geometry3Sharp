using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG5.Promises.Confirmed
{
    public class GuidePromiseConfirmedTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator
            {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeCenteredBox(double sx, double sy, double sz)
        {
            return new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeGridBox(int edgeVertices, double sx, double sy, double sz)
        {
            return new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5)),
                EdgeVertices = edgeVertices,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeSheetQuad(double x0, double y0, double x1, double y1, double z)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x0, y0, z));
            int b = m.AppendVertex(new Vector3d(x1, y0, z));
            int c = m.AppendVertex(new Vector3d(x1, y1, z));
            int d = m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        static DMesh3 MakeGridMesh(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> zf)
        {
            double[] z = new double[nx * ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    z[i + nx * j] = zf(x0 + i * cell, y0 + j * cell);
            return new HeightGrid(z, nx, ny, x0, y0, cell).BuildMesh();
        }

        static double SignedVolume(DMesh3 mesh)
        {
            return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }

        static IOReadResult ReadWithWarnings(string fileName, string content, out List<string> warnings)
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3_promises_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try
            {
                string path = Path.Combine(dir, fileName);
                File.WriteAllText(path, content);
                var w = new List<string>();
                var reader = new StandardMeshReader { MeshBuilder = new DMesh3Builder() };
                reader.warningEvent += (msg, extra) => w.Add(msg);
                IOReadResult res = reader.Read(path, ReadOptions.Defaults);
                warnings = w;
                return res;
            }
            finally
            {
                if (Directory.Exists(dir))
                    Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void F01_DualContouring_SparseNodeValueFOnly_DoesNotThrowNullReferenceException()
        {
            var cells = new List<Vector3i>();
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    for (int k = 0; k < 6; ++k)
                        cells.Add(new Vector3i(i, j, k));

            var dc = new DualContouring
            {
                Bounds = new AxisAlignedBox3d(-1.5, -1.5, -1.5, 1.5, 1.5, 1.5),
                CellSize = 0.5,
                InsideIsLess = true,
                CandidateCells = cells,
                NodeValueF = (v) => new Vector3d(-1.5 + 0.5 * v.x, -1.5 + 0.5 * v.y, -1.5 + 0.5 * v.z).Length - 0.8,
                ParallelCompute = false
            };

            Exception ex = Record.Exception(() => dc.Generate());
            Assert.Null(ex);
            Assert.NotNull(dc.Mesh);
            Assert.True(dc.Mesh.TriangleCount > 0);
        }

        [Fact]
        public void F02_StandardMeshWriter_NullInputs_ReturnsErrorWithoutThrowing()
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3_promises_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try
            {
                string path = Path.Combine(dir, "null.obj");
                IOWriteResult resNullMesh = StandardMeshWriter.WriteMesh(path, (IMesh)null, WriteOptions.Defaults);
                Assert.NotEqual(IOCode.Ok, resNullMesh.code);

                DMesh3 box = MakeCenteredBox(1.0, 1.0, 1.0);
                IOWriteResult resNullPath = StandardMeshWriter.WriteMesh(null, box, WriteOptions.Defaults);
                Assert.NotEqual(IOCode.Ok, resNullPath.code);

                IOWriteResult resNullList = StandardMeshWriter.WriteFile(path, null, WriteOptions.Defaults);
                Assert.NotEqual(IOCode.Ok, resNullList.code);
            }
            finally
            {
                if (Directory.Exists(dir))
                    Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void F03_ExactMeshBoolean_CancelledExample_CountsContainsPredictedPieces()
        {
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(1, 0, 0, 3, 2, 2);
            using (CancellationTokenSource cts = new CancellationTokenSource())
            {
                cts.Cancel();
                ExactMeshBoolean op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference)
                {
                    AllowOpenMeshes = true,
                    MaxPieces = 5000000,
                    Cancellation = cts.Token
                };
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
                long predicted = op.Counts["predicted_pieces"];
                Assert.True(predicted >= 0);
            }
        }

        [Fact]
        public void F04_MeshPostRepairCleanup_NonFiniteReferenceDiagonal_DisablesVolumeGuard()
        {
            DMesh3 thinBox = MakeCenteredBox(1.0, 1.0, 5e-5);
            var baseline = new MeshPostRepairCleanup(new DMesh3(thinBox)) { ReferenceDiagonal = Math.Sqrt(2.0) };
            baseline.Apply();
            Assert.True(baseline.RefusedVolumeCollapses > 0);

            var withInf = new MeshPostRepairCleanup(new DMesh3(thinBox)) { ReferenceDiagonal = double.PositiveInfinity };
            withInf.Apply();
            Assert.Equal(0, withInf.RefusedVolumeCollapses);
        }

        [Fact]
        public void F05_MeshRobustRepair_NestingAmbiguous_LeavesSingleShellUnionInMesh()
        {
            DMesh3 nested = MakeGridBox(4, 2.0, 2.0, 2.0);
            MeshEditor.Append(nested, MakeGridBox(4, 1.7, 1.7, 1.7));

            var repair = new MeshRobustRepair(nested);
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.NestingAmbiguous, repair.ResultReason);

            var comps = new MeshConnectedComponents(repair.Mesh);
            comps.FindConnectedT();
            double vol = SignedVolume(repair.Mesh);
            Assert.Equal(1, comps.Count);
            Assert.InRange(vol, 7.99, 8.01);
        }

        [Fact]
        public void F06_PolygonMeshReaders_SelfCrossingPolygons_EmitWarning()
        {
            string offBowtie = "OFF\n4 1 0\n0 0 0\n1 1 0\n1 0 0\n0 1 0\n4 0 1 2 3\n";
            IOReadResult r1 = ReadWithWarnings("bowtie.off", offBowtie, out List<string> w1);
            Assert.Equal(IOCode.Ok, r1.code);
            Assert.NotEmpty(w1);

            string objPosFan = "v 0 0 0\nv 1 0 0\nv 0 2 0\nv -2 0 0\nv 0 -2 0\nv 2 1 0\nf 1 2 3 4 5 6\n";
            IOReadResult r2 = ReadWithWarnings("posfan.obj", objPosFan, out List<string> w2);
            Assert.Equal(IOCode.Ok, r2.code);
            Assert.NotEmpty(w2);
        }

        [Fact]
        public void F07_TerrainSlopeDesign_ClosedToeVertexCycle_IndependentOfToePieceOrdering()
        {
            DMesh3 tin = MakeGridMesh(15, 15, 0, 0, 2.0, (x, y) => 10.0 + 0.1 * x);
            var toeA = new List<Vector3d>
            {
                new Vector3d(6, 6, 8.0),
                new Vector3d(10, 6, 8.0),
                new Vector3d(10, 10, 8.0),
                new Vector3d(6, 10, 8.0)
            };
            var toeCycled = new List<Vector3d> { toeA[1], toeA[2], toeA[3], toeA[0] };

            var d1 = new TerrainSlopeDesign
            {
                Toes = { SlopeToe.Constant(toeA, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                Terrain = tin,
                Tolerance = 0.05,
                BuildComposite = true
            };
            var d2 = new TerrainSlopeDesign
            {
                Toes = { SlopeToe.Constant(toeCycled, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                Terrain = tin,
                Tolerance = 0.05,
                BuildComposite = true
            };

            Assert.True(d1.Compute());
            Assert.True(d2.Compute());
            Assert.Equal(d1.SlopeSurface.TriangleCount, d2.SlopeSurface.TriangleCount);
            Assert.Equal(d1.Composite.TriangleCount, d2.Composite.TriangleCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(d1.Volume), BitConverter.DoubleToInt64Bits(d2.Volume));
        }

        [Fact]
        public void F08_ExactMeshBoolean_SheetRole_FloatingClosedOtherTool_RefusedAsFloatingOrInconsistent()
        {
            DMesh3 cube = MakeBox(0, 0, 0, 4, 4, 4);
            DMesh3 fullSheet = MakeSheetQuad(-1, -1, 5, 5, 2);
            DMesh3 floatingTool = MakeBox(1, 1, 2.5, 3, 3, 3.5);
            var op = new ExactMeshBoolean(new[] { cube, fullSheet, floatingTool }, ExactMeshBoolean.Operations.Difference)
            {
                Roles = new List<ExactMeshBoolean.InputRole>
                {
                    ExactMeshBoolean.InputRole.Solid,
                    ExactMeshBoolean.InputRole.Sheet,
                    ExactMeshBoolean.InputRole.Solid
                },
                SheetUncutSide = ExactMeshBoolean.SheetUncutSides.Outside
            };
            bool ok = op.Compute();
            Assert.False(ok);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.SheetRefused, op.Status);
            Assert.True(
                op.SheetReason == ExactMeshBoolean.SheetRefusal.SidesInconsistent ||
                op.SheetReason == ExactMeshBoolean.SheetRefusal.FloatingComponent,
                "Expected SidesInconsistent or FloatingComponent, got " + op.SheetReason);
        }

        [Fact]
        public void F09_ClothSimulationFilter_PointSpacing_MatchesGuideMedian6thNearestFormula()
        {
            var pts = new List<Vector3d>();
            for (int j = 0; j < 6; ++j)
                for (int i = 0; i < 6; ++i)
                    pts.Add(new Vector3d(i, j, 0.1 * i));

            var csf = new ClothSimulationFilter(pts) { LengthsInPointSpacings = true };
            Assert.True(csf.Compute());

            var d6 = new List<double>(pts.Count);
            for (int i = 0; i < pts.Count; ++i)
            {
                var dists = new List<double>(pts.Count - 1);
                for (int j = 0; j < pts.Count; ++j)
                    if (j != i) dists.Add(pts[i].Distance(pts[j]));
                dists.Sort();
                d6.Add(dists[5]);
            }
            d6.Sort();
            double median6th = 0.5 * (d6[d6.Count / 2 - 1] + d6[d6.Count / 2]);
            Assert.True(Math.Abs(csf.PointSpacing - median6th) < 1e-3);
        }

        [Fact]
        public void F10_BooleansGuide_DocumentedPublicApiNamesExist()
        {
            var missing = new List<string>();
            if (typeof(ExactMeshBoolean).GetMember("UncutSide", BindingFlags.Public | BindingFlags.Instance).Length == 0)
                missing.Add("ExactMeshBoolean.UncutSide");
            if (typeof(ExactMeshSweptVolume).GetMethod("BuildExactSweepCycle", Type.EmptyTypes) == null)
                missing.Add("ExactMeshSweptVolume.BuildExactSweepCycle()");
            if (typeof(ExactMeshSweptVolume).GetMethod("ToExactMesh", Type.EmptyTypes) == null)
                missing.Add("ExactMeshSweptVolume.ToExactMesh()");
            if (typeof(SolidBooleanPipeline).GetNestedType("PairContactsMode", BindingFlags.Public) == null)
                missing.Add("SolidBooleanPipeline.PairContactsMode");
            Assert.Empty(missing);
        }
    }
}
