using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core
{
    public class BugHuntG5Topic2ConfirmedTests
    {
        static DMesh3 MakeBox(double cx, double cy, double cz, double sx, double sy, double sz)
        {
            double hx = 0.5 * sx;
            double hy = 0.5 * sy;
            double hz = 0.5 * sz;
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(cx - hx, cy - hy, cz - hz));
            int v1 = m.AppendVertex(new Vector3d(cx + hx, cy - hy, cz - hz));
            int v2 = m.AppendVertex(new Vector3d(cx + hx, cy + hy, cz - hz));
            int v3 = m.AppendVertex(new Vector3d(cx - hx, cy + hy, cz - hz));
            int v4 = m.AppendVertex(new Vector3d(cx - hx, cy - hy, cz + hz));
            int v5 = m.AppendVertex(new Vector3d(cx + hx, cy - hy, cz + hz));
            int v6 = m.AppendVertex(new Vector3d(cx + hx, cy + hy, cz + hz));
            int v7 = m.AppendVertex(new Vector3d(cx - hx, cy + hy, cz + hz));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7);
            m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeSubdividedBox(double cx, double cy, double cz, double sx, double sy, double sz, int divs)
        {
            GridBox3Generator gen = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(cx, cy, cz), new Vector3d(0.5 * sx, 0.5 * sy, 0.5 * sz)),
                EdgeVertices = Math.Max(2, divs + 1),
                NoSharedVertices = false
            };
            gen.Generate();
            return gen.MakeDMesh();
        }

        static DMesh3 MakeOctahedron(double cx, double cy, double cz, double rx, double ry, double rz)
        {
            DMesh3 m = new DMesh3();
            int px = m.AppendVertex(new Vector3d(cx + rx, cy, cz));
            int nx = m.AppendVertex(new Vector3d(cx - rx, cy, cz));
            int py = m.AppendVertex(new Vector3d(cx, cy + ry, cz));
            int ny = m.AppendVertex(new Vector3d(cx, cy - ry, cz));
            int pz = m.AppendVertex(new Vector3d(cx, cy, cz + rz));
            int nz = m.AppendVertex(new Vector3d(cx, cy, cz - rz));
            m.AppendTriangle(px, py, pz);
            m.AppendTriangle(py, nx, pz);
            m.AppendTriangle(nx, ny, pz);
            m.AppendTriangle(ny, px, pz);
            m.AppendTriangle(py, px, nz);
            m.AppendTriangle(nx, py, nz);
            m.AppendTriangle(ny, nx, nz);
            m.AppendTriangle(px, ny, nz);
            return m;
        }

        static bool IsUnmarkedSuccess(MeshRobustRepair rep, bool applied)
        {
            return applied
                && rep.ResultLosses == MeshRobustRepair.Losses.None
                && rep.BodiesLost == 0
                && rep.HollowSpacesFilled == 0
                && rep.UnclearShellsFilled == 0
                && !rep.ExactKeptOnLoss;
        }

        static double SignedVolume(DMesh3 m)
        {
            Vector3d o = m.CachedBounds.Center;
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), v => m.GetVertex(v) - o).x;
        }

        [Fact]
        public void MeshRobustRepair_HollowSpanningTwoTouchingOuterSolids_DoesNotSilentlyFillCavity()
        {
            DMesh3 left = MakeBox(-0.5, 0.0, 0.0, 1.0, 2.0, 2.0);
            DMesh3 right = MakeBox(0.5, 0.0, 0.0, 1.0, 2.0, 2.0);
            DMesh3 cavity = MakeBox(0.0, 0.0, 0.0, 1.4, 1.2, 1.2);
            cavity.ReverseOrientation();
            DMesh3 mesh = new DMesh3(left);
            MeshEditor.Append(mesh, right);
            MeshEditor.Append(mesh, cavity);

            DMeshAABBTree3 inTree = new DMeshAABBTree3(mesh, true);
            Assert.True(Math.Abs(inTree.WindingNumber(new Vector3d(-0.4, 0.0, 0.0))) < 0.1);
            Assert.True(Math.Abs(inTree.WindingNumber(new Vector3d(0.4, 0.0, 0.0))) < 0.1);
            Assert.True(inTree.WindingNumber(new Vector3d(-0.85, 0.0, 0.0)) > 0.9);

            MeshRobustRepair rep = new MeshRobustRepair(new DMesh3(mesh));
            bool ok = rep.Apply();
            if (IsUnmarkedSuccess(rep, ok))
            {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rep.Mesh, true));
                DMeshAABBTree3 outTree = new DMeshAABBTree3(rep.Mesh, true);
                Assert.True(outTree.WindingNumber(new Vector3d(-0.4, 0.0, 0.0)) < 0.5);
                Assert.True(outTree.WindingNumber(new Vector3d(0.4, 0.0, 0.0)) < 0.5);
                Assert.True(outTree.WindingNumber(new Vector3d(-0.85, 0.0, 0.0)) > 0.5);
                Assert.True(Math.Abs(SignedVolume(rep.Mesh) - 5.984) < 0.1);
            }
        }

        [Fact]
        public void MeshRobustRepair_HollowUnderPlanarHoleInOuterShell_DoesNotSilentlyFlipAndFillCavity()
        {
            DMesh3 outer = MakeSubdividedBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 4);
            List<int> toRemove = new List<int>();
            foreach (int tid in outer.TriangleIndices())
            {
                Vector3d c = outer.GetTriCentroid(tid);
                if (c.z > 0.99 && Math.Abs(c.x) < 0.75 && Math.Abs(c.y) < 0.75)
                    toRemove.Add(tid);
            }
            for (int i = 0; i < toRemove.Count; ++i)
                outer.RemoveTriangle(toRemove[i], false);

            DMesh3 cavity = MakeBox(0.0, 0.0, 0.74, 1.0, 1.0, 0.4);
            cavity.ReverseOrientation();
            DMesh3 mesh = new DMesh3(outer);
            MeshEditor.Append(mesh, cavity);

            MeshRobustRepair rep = new MeshRobustRepair(new DMesh3(mesh));
            bool ok = rep.Apply();
            if (IsUnmarkedSuccess(rep, ok))
            {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rep.Mesh, true));
                DMeshAABBTree3 outTree = new DMeshAABBTree3(rep.Mesh, true);
                Assert.True(outTree.WindingNumber(new Vector3d(0.0, 0.0, 0.74)) < 0.5);
                Assert.True(outTree.WindingNumber(new Vector3d(0.0, 0.0, -0.5)) > 0.5);
                Assert.True(Math.Abs(SignedVolume(rep.Mesh) - 7.6) < 0.1);
            }
        }

        [Fact]
        public void MeshRobustRepair_HollowSharingXExtentBeforeOuterShell_DoesNotSilentlyFillCavity()
        {
            DMesh3 outer = MakeSubdividedBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 4);
            List<int> toRemove = new List<int>();
            foreach (int tid in outer.TriangleIndices())
            {
                Vector3d c = outer.GetTriCentroid(tid);
                if ((c.z > 0.99 && c.y > 0.0) || (c.y > 0.99 && c.z > 0.0))
                    toRemove.Add(tid);
            }
            for (int i = 0; i < toRemove.Count; ++i)
                outer.RemoveTriangle(toRemove[i], false);

            DMesh3 cavity = MakeOctahedron(0.0, -0.5, -0.5, 1.0, 0.008, 0.008);
            cavity.ReverseOrientation();
            DMesh3 mesh = new DMesh3(cavity);
            MeshEditor.Append(mesh, outer);

            MeshRobustRepair rep = new MeshRobustRepair(new DMesh3(mesh));
            bool ok = rep.Apply();
            if (IsUnmarkedSuccess(rep, ok))
            {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rep.Mesh, true));
                DMeshAABBTree3 outTree = new DMeshAABBTree3(rep.Mesh, true);
                Assert.True(outTree.WindingNumber(new Vector3d(0.0, -0.5, -0.5)) < 0.5);
            }
        }
    }
}
