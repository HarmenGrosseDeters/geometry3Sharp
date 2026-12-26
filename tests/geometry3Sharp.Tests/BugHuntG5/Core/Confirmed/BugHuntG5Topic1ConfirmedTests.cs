using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core
{
    public class BugHuntG5Topic1ConfirmedTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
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
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6); m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeOctahedron(Vector3d c, double rx, double ry, double rz)
        {
            var m = new DMesh3();
            int px = m.AppendVertex(c + new Vector3d(rx, 0, 0));
            int nx = m.AppendVertex(c + new Vector3d(-rx, 0, 0));
            int py = m.AppendVertex(c + new Vector3d(0, ry, 0));
            int ny = m.AppendVertex(c + new Vector3d(0, -ry, 0));
            int pz = m.AppendVertex(c + new Vector3d(0, 0, rz));
            int nz = m.AppendVertex(c + new Vector3d(0, 0, -rz));
            m.AppendTriangle(px, py, pz); m.AppendTriangle(py, nx, pz);
            m.AppendTriangle(nx, ny, pz); m.AppendTriangle(ny, px, pz);
            m.AppendTriangle(py, px, nz); m.AppendTriangle(nx, py, nz);
            m.AppendTriangle(ny, nx, nz); m.AppendTriangle(px, ny, nz);
            return m;
        }

        static DMesh3 DoubleSides(DMesh3 m)
        {
            var c = new DMesh3(m);
            var map = new int[m.MaxVertexID];
            foreach (int vid in m.VertexIndices())
                map[vid] = c.AppendVertex(m.GetVertex(vid));
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                c.AppendTriangle(map[t.a], map[t.c], map[t.b]);
            }
            return c;
        }

        static DMesh3 Combine(params DMesh3[] parts)
        {
            var m = new DMesh3();
            for (int pi = 0; pi < parts.Length; ++pi) {
                DMesh3 p = parts[pi];
                var map = new int[p.MaxVertexID];
                foreach (int vid in p.VertexIndices())
                    map[vid] = m.AppendVertex(p.GetVertex(vid));
                foreach (int tid in p.TriangleIndices()) {
                    Index3i t = p.GetTriangle(tid);
                    m.AppendTriangle(map[t.a], map[t.b], map[t.c]);
                }
            }
            return m;
        }

        static double SignedVolume(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0)
                return 0;
            Vector3d o = Vector3d.Zero;
            foreach (int tid in m.TriangleIndices()) {
                o = m.GetVertex(m.GetTriangle(tid).a);
                break;
            }
            double v6 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a) - o;
                Vector3d b = m.GetVertex(t.b) - o;
                Vector3d c = m.GetVertex(t.c) - o;
                v6 += a.Dot(b.Cross(c));
            }
            return v6 / 6.0;
        }

        [Fact]
        public void ExactMeshBoolean_ThinDoubledSolidBetweenPlates_IsNotSilentlyDroppedByReadOneSide()
        {
            DMesh3 lowerPlate = MakeBox(-15, -15, -10, 15, 15, 0);
            DMesh3 upperPlate = MakeBox(-15, -15, 8e-4, 15, 15, 10);
            DMesh3 octahedron = MakeOctahedron(new Vector3d(0, 0, 4e-4), 10.0, 10.0, 2e-4);
            double expectedVolume = 4.0 / 3.0 * 10.0 * 10.0 * 2e-4;

            DMesh3 meshA = Combine(lowerPlate, upperPlate, DoubleSides(octahedron));
            DMesh3 probe = MakeBox(-12, -12, 1e-4, 12, 12, 7e-4);

            var control = new ExactMeshBoolean(Combine(lowerPlate, upperPlate, octahedron), probe, ExactMeshBoolean.Operations.Intersection);
            Assert.True(control.Compute());
            Assert.True(control.RoundingClean);
            Assert.Equal(expectedVolume, SignedVolume(control.Result), 6);

            var op = new ExactMeshBoolean(meshA, probe, ExactMeshBoolean.Operations.Intersection);
            Assert.True(op.Compute());
            Assert.True(op.RoundingClean);
            Assert.NotNull(op.DoubledInputs);
            Assert.Equal(1, op.DoubledInputs.Count);
            Assert.Equal(8, op.Result.TriangleCount);
            Assert.Equal(expectedVolume, SignedVolume(op.Result), 6);

            var pipe = new SolidBooleanPipeline(new List<DMesh3> { meshA, probe }, ExactMeshBoolean.Operations.Intersection);
            Assert.True(pipe.Compute());
            Assert.Equal(SolidBooleanResultKind.Solid, pipe.Report.ResultKind);
            Assert.Equal(1, pipe.Report.DoubledInputs.Count);
            Assert.Equal(expectedVolume, SignedVolume(pipe.Result), 6);
        }
    }
}
