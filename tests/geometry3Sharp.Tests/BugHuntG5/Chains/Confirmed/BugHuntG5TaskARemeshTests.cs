using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Chains
{
    public class BugHuntG5TaskARemeshTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int sub)
        {
            GridBox3Generator g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = sub + 1
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeCylinder(double r, double h, int slices, double cx, double cy, double z0)
        {
            CappedCylinderGenerator g = new CappedCylinderGenerator {
                BaseRadius = (float)r,
                TopRadius = (float)r,
                Height = (float)h,
                Slices = slices,
                NoSharedVertices = false
            };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisX, 90));
            MeshTransforms.Translate(m, new Vector3d(cx, cy, z0));
            return m;
        }

        static DMesh3 MakeSphere(double r, int edgeVerts)
        {
            Sphere3Generator_NormalizedCube g = new Sphere3Generator_NormalizedCube {
                Radius = r,
                EdgeVertices = edgeVerts
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 BoolOp(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            ExactMeshBoolean eb = new ExactMeshBoolean(a, b, op);
            eb.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb.Status);
            return eb.Result;
        }

        [Fact]
        public void GuardedRemesh_UnguardedFastPath_PreservesCavityNesting()
        {
            DMesh3 outer = MakeSphere(10.0, 24);
            DMesh3 cavity = MakeBox(9.85, -0.05, -0.05, 9.95, 0.05, 0.05, 1);
            DMesh3 hollow = BoolOp(outer, cavity, ExactMeshBoolean.Operations.Difference);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hollow));

            DMesh3 mesh = new DMesh3(hollow);
            GuardedRemeshReport report;
            GuardedRemesh.Remesh(mesh, 5.0, out report);

            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            RemeshCertificate cert = RemeshCertificate.Compute(hollow, mesh);
            Assert.True(cert.NestingPreserved);

            SolidPlaneCut cut = new SolidPlaneCut(mesh, mesh.CachedBounds.Center, Vector3d.AxisZ);
            Assert.True(cut.Compute());
            Assert.Equal(SolidPlaneCut.CutStatus.Success, cut.Status);
        }

        [Fact]
        public void GuardedRemesh_UnguardedFastPath_DoesNotSwallowSeparateSolidIntoWall()
        {
            DMesh3 block = MakeBox(-15.0, -15.0, -15.0, 15.0, 15.0, 15.0, 2);
            DMesh3 hollow = BoolOp(block, MakeSphere(10.0, 24), ExactMeshBoolean.Operations.Difference);
            DMesh3 smallSolid = MakeBox(9.92, -0.025, -0.025, 9.97, 0.025, 0.025, 1);
            DMesh3 scene = BoolOp(hollow, smallSolid, ExactMeshBoolean.Operations.Union);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(scene));

            DMesh3 mesh = new DMesh3(scene);
            GuardedRemeshReport report;
            GuardedRemesh.Remesh(mesh, 4.0, out report);

            RemeshCertificate cert = RemeshCertificate.Compute(scene, mesh);
            Assert.True(cert.NestingPreserved);

            MeshOffset offset = new MeshOffset(mesh, 0.5);
            offset.Compute();
            Assert.Equal(MeshOffset.Status.Success, offset.ResultStatus);
        }

        [Fact]
        public void PlanarHoleFiller_PinchedContactLoop_DoesNotReportSuccessWithOpenCracks()
        {
            DMesh3 outer = MakeBox(0.0, 0.0, 0.0, 20.0, 20.0, 10.0, 4);
            DMesh3 inner = MakeBox(0.0, 0.0, -2.0, 6.0, 6.0, 12.0, 1);
            MeshTransforms.Rotate(inner, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 45.0));
            MeshTransforms.Translate(inner, new Vector3d(10.0, 0.0, 0.0));
            DMesh3 part = BoolOp(outer, inner, ExactMeshBoolean.Operations.Difference);

            DMesh3 mesh = new DMesh3(part);
            MeshPlaneCut cut = new MeshPlaneCut(mesh, new Vector3d(10.0, 10.0, 5.0), Vector3d.AxisZ);
            Assert.True(cut.Cut());

            PlanarHoleFiller filler = new PlanarHoleFiller(cut);
            bool filled = filler.Fill();

            if (filled)
            {
                Assert.False(filler.OutputHasCracks);
                Assert.True(mesh.IsClosed());
            }
            else
            {
                Assert.True(filler.OutputHasCracks || filler.FailedInsertions > 0 || filler.FailedMerges > 0);
            }
        }

        [Fact]
        public void Reducer_PreventSelfIntersections_WithAfterRefinementProjection_StaysIntersectionFree()
        {
            DMesh3 outer = MakeCylinder(10.0, 15.0, 48, 0.0, 0.0, 0.0);
            DMesh3 inner = MakeCylinder(9.7, 19.0, 48, 0.0, 0.0, -2.0);
            DMesh3 cyl = BoolOp(outer, inner, ExactMeshBoolean.Operations.Difference);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cyl));

            DMesh3 mesh = new DMesh3(cyl);
            Reducer reducer = new Reducer(mesh);
            reducer.PreventSelfIntersections = true;
            reducer.SetProjectionTarget(MeshProjectionTarget.Auto(cyl));
            reducer.ReduceToTriangleCount(52);

            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));

            MeshOffset offset = new MeshOffset(mesh, 0.5);
            offset.Compute();
            Assert.Equal(MeshOffset.Status.Success, offset.ResultStatus);
        }

        [Fact]
        public void Reducer_PreserveBoundaryShape_WithAfterRefinementProjection_DoesNotMoveBoundaryVertices()
        {
            DMesh3 openDome = MakeSphere(10.0, 8);
            List<int> toRemove = new List<int>();
            foreach (int tid in openDome.TriangleIndices())
            {
                if (openDome.GetTriCentroid(tid).z < 0.0)
                    toRemove.Add(tid);
            }
            for (int i = 0; i < toRemove.Count; ++i)
                openDome.RemoveTriangle(toRemove[i], true, false);

            Dictionary<int, Vector3d> boundaryBefore = new Dictionary<int, Vector3d>();
            foreach (int vid in openDome.VertexIndices())
            {
                if (openDome.IsBoundaryVertex(vid))
                    boundaryBefore[vid] = openDome.GetVertex(vid);
            }

            DMesh3 targetSphere = MakeSphere(11.0, 8);
            DMesh3 mesh = new DMesh3(openDome);
            Reducer reducer = new Reducer(mesh);
            reducer.PreserveBoundaryShape = true;
            reducer.SetProjectionTarget(MeshProjectionTarget.Auto(targetSphere));
            reducer.ReduceToTriangleCount(mesh.TriangleCount / 2);

            foreach (KeyValuePair<int, Vector3d> kv in boundaryBefore)
            {
                if (mesh.IsVertex(kv.Key))
                {
                    double moved = mesh.GetVertex(kv.Key).Distance(kv.Value);
                    Assert.True(moved <= 1e-12);
                }
            }
        }
    }
}
