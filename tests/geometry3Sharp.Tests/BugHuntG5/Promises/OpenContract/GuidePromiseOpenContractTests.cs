using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG5.Promises.OpenContract
{
    public class GuidePromiseOpenContractTests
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

        static DMesh3 CombineMeshes(params DMesh3[] meshes)
        {
            DMesh3 res = new DMesh3();
            foreach (DMesh3 m in meshes)
            {
                Dictionary<int, int> map = new Dictionary<int, int>();
                foreach (int vid in m.VertexIndices())
                    map[vid] = res.AppendVertex(m.GetVertex(vid));
                foreach (int tid in m.TriangleIndices())
                {
                    Index3i t = m.GetTriangle(tid);
                    res.AppendTriangle(map[t.a], map[t.b], map[t.c]);
                }
            }
            return res;
        }

        static List<Vector3d> SampleEllipsoid(int count, double a, double b, double c)
        {
            var pts = new List<Vector3d>(count);
            double golden = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < count; ++i)
            {
                double y = 1.0 - (2.0 * i + 1.0) / count;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = golden * i;
                pts.Add(new Vector3d(a * Math.Cos(theta) * r, b * y, c * Math.Sin(theta) * r));
            }
            return pts;
        }

        static double SignedVolume(DMesh3 mesh)
        {
            return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }

        [Fact]
        public void OC01_ExactMeshBoolean_AcceptThinRemovedThickness_AppliesUnderDefaultStrictRoundingFalse()
        {
            DMesh3 huge = MakeBox(0, 0, 0, 1024, 1024, 1024);
            double s = 1e-4;
            DMesh3 tiny1 = MakeBox(2000, 0, 0, 2000 + s, s, s);
            DMesh3 tiny2 = MakeBox(2000, 0, 0, 2000 + s, s, s);
            MeshTransforms.Rotate(tiny2, new Vector3d(2000, 0, 0), Quaterniond.AxisAngleD(new Vector3d(1, 1, 1).Normalized, 1e-3));
            DMesh3 combined = CombineMeshes(huge, tiny1);

            ExactMeshBoolean strictOp = new ExactMeshBoolean(combined, tiny2, ExactMeshBoolean.Operations.Union)
            {
                StrictRounding = true,
                AcceptThinRemovedThickness = 1e-3
            };
            Assert.True(strictOp.Compute());
            Assert.True(strictOp.RoundingClean);
            Assert.True(strictOp.AcceptedRemovedVolume > 0);

            ExactMeshBoolean defaultOp = new ExactMeshBoolean(combined, tiny2, ExactMeshBoolean.Operations.Union)
            {
                StrictRounding = false,
                AcceptThinRemovedThickness = 1e-3
            };
            Assert.True(defaultOp.Compute());
            Assert.True(defaultOp.RoundingClean);
            Assert.True(defaultOp.AcceptedRemovedVolume > 0);
        }

        [Fact]
        public void OC02_MeshRobustRepair_CheckInsideOut_RefusedPassThrough_LeavesInputUnchanged()
        {
            DMesh3 outer = MakeGridBox(2, 2.0, 2.0, 2.0);
            DMesh3 inner = MakeGridBox(2, 1.8, 1.8, 1.8);
            MeshEditor.Append(outer, inner);
            outer.ReverseOrientation(false);
            double originalVolume = SignedVolume(outer);

            var repair = new MeshRobustRepair(outer) { CheckInsideOut = true };
            bool ok = repair.Apply();

            Assert.False(ok);
            Assert.Equal(MeshRobustRepair.ResultPaths.PassThrough, repair.ResultPath);
            Assert.Equal(MeshRobustRepair.NestingAmbiguous, repair.ResultReason);
            Assert.True(SignedVolume(repair.Mesh) < 0.0);
            Assert.Equal(originalVolume, SignedVolume(repair.Mesh), 6);
            Assert.False(repair.InputReversedAsAWhole);
        }

        [Fact]
        public void OC03_MeshRobustRepair_RefuseOpenSurfaces_LidlessCubeRefusedAt075()
        {
            DMesh3 openBox = MakeCenteredBox(2.0, 2.0, 2.0);
            foreach (int tid in openBox.TriangleIndices().ToList())
            {
                if (openBox.GetTriCentroid(tid).z > 0.9)
                    openBox.RemoveTriangle(tid);
            }
            openBox.CompactInPlace();

            var atHalf = new MeshRobustRepair(new DMesh3(openBox)) { RefuseOpenSurfaces = true, MinSolidShare = 0.5 };
            Assert.True(atHalf.Apply());

            var aboveHalf = new MeshRobustRepair(new DMesh3(openBox)) { RefuseOpenSurfaces = true, MinSolidShare = 0.75 };
            Assert.False(aboveHalf.Apply());
            Assert.Equal(MeshRobustRepair.OpenSurfaceInput, aboveHalf.ResultReason);
        }

        [Fact]
        public void OC04_PointCloudNormals_AutoAlphaEscalation_AtMost3x()
        {
            List<Vector3d> sphere = SampleEllipsoid(600, 1.0, 1.0, 1.0);
            var pts = sphere.Where(p => p.y <= 0.35).ToList();
            var pcn = new PointCloudNormals(pts);
            pcn.Compute();
            double initialAlpha = Math.Max(pcn.SpacingFactor * pcn.Spacing, pcn.NoiseFactor * pcn.NoiseSigma);
            Assert.True(pcn.UsedAlpha <= 3.0 * initialAlpha + 1e-9);
        }
    }
}
