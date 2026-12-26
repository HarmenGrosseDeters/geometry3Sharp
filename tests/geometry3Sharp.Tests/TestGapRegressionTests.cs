using System;
using System.Collections.Generic;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#3849) Each test fails with one fault planted in the library that no other test noticed. The methods are private,
    /// so they are called by reflection: the effect of each fault is hidden by later checks in the public operations.
    /// </summary>
    public class TestGapRegressionTests
    {
        static object Call(Type type, object instance, string name, object[] args)
        {
            MethodInfo method = type.GetMethod(name, BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance);
            Assert.NotNull(method);
            return method.Invoke(instance, args);
        }

        // the error bound of a corner's distance to a plane must cover every point within e of the corner
        [Theory]
        [InlineData(1.0, 2.0, 3.0)]
        [InlineData(3.0, 2.0, 1.0)]
        [InlineData(2.0, -3.0, 1.0)]
        public void PlaneDistanceBound_CoversEveryPointWithinTheCornerError(double A, double B, double C)
        {
            double[] plane = { A, B, C, 0.5 };
            var corner = new Vector3d(1, 1, 1);
            const double e = 1e-3;
            var args = new object[] { plane, corner, e, 0.0 };
            double g = (double)Call(typeof(ExactMeshBoolean.CrossingGrid), null, "plane_dist", args);
            double eps = (double)args[3];
            // the point of the error box that is furthest along the plane normal
            var far = corner + e * new Vector3d(Math.Sign(A), Math.Sign(B), Math.Sign(C));
            double exact = A * far.x + B * far.y + C * far.z - plane[3];
            Assert.True(Math.Abs(exact - g) <= eps, $"error {Math.Abs(exact - g)} above the bound {eps}");
        }

        // an inverted edge of the bisector polygon is rejected, on each of the three edges
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void CoreBisectorPolygon_RejectsAnInvertedEdge(int shift)
        {
            Vector3d[] verts = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0) };
            // edge 1-2 is inverted, the two others keep their direction
            Vector3d[] caps = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1.5, 0.2, 0) };
            var face = new Index3i(shift, (shift + 1) % 3, (shift + 2) % 3);

            Assert.True(core_polygon(face, verts, verts));
            Assert.False(core_polygon(face, verts, caps));
        }

        static bool core_polygon(Index3i face, Vector3d[] verts, Vector3d[] caps)
        {
            var capArr = new Dictionary<int, List<Vector3d>>[3];
            for (int i = 0; i < 3; ++i)
                capArr[i] = new Dictionary<int, List<Vector3d>> { { 0, new List<Vector3d> { caps[i] } } };
            var args = new object[] { 0, face, verts, capArr, null, null, null, null };
            return (bool)Call(typeof(MeshMiteredOffset), null, "build_core_bisector_polygon", args);
        }

        // only the triangle's own plane separates these boxes, so the other axes and the bounding boxes cannot
        [Theory]
        [InlineData(0.1, 0.2)]
        [InlineData(0.6, 0.7)]
        public void CertifiedDrop_SeparatesABoxByTheTrianglePlaneAlone(double lo, double hi)
        {
            Assert.True(MeshMiteredOffset.ExactSurfaceBvh.triangle_strictly_separated_from_box(
                new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1),
                new Vector3d(lo, lo, lo), new Vector3d(hi, hi, hi)));
        }

        // the self-check of a mitered offset refuses a mesh it cannot classify, here an open one
        [Fact]
        public void MiteredOffsetSelfCheck_RefusesAnOpenMesh()
        {
            var box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) };
            DMesh3 mesh = box.Generate().MakeDMesh();
            var offset = new MeshMiteredOffset { Mesh = mesh, Distance = 0.1 };

            Assert.True((bool)Call(typeof(MeshMiteredOffset), offset, "is_clean_solid", new object[] { mesh }));
            mesh.RemoveTriangle(0);
            Assert.False((bool)Call(typeof(MeshMiteredOffset), offset, "is_clean_solid", new object[] { mesh }));
        }

        // triangle 0 of the input counts as a surface like any other when the deviation of an output triangle is measured
        [Fact]
        public void RepairDeviation_AcceptsATriangleNextToInputTriangleZero()
        {
            var raw = new DMesh3();
            // two coplanar triangles with a narrow gap, so that the output triangle across it has to be subdivided
            AppendTriangle(raw, new Vector3d(-1, -1, 0), new Vector3d(0.4056, -1, 0), new Vector3d(0.4056, 2, 0));
            AppendTriangle(raw, new Vector3d(0.477, -1, 0), new Vector3d(2.5, -1, 0), new Vector3d(0.477, 2, 0));
            var output = new DMesh3();
            AppendTriangle(output, new Vector3d(0, 0.5, 0), new Vector3d(0.25, 0.5, 0), new Vector3d(1, 1, 0));

            var args = new object[] { output, raw, new DMeshAABBTree3(raw, true), 0.1, 1, (Func<bool>)(() => false) };
            bool[] bad = (bool[])Call(typeof(MeshRobustRepair), null, "find_violating_triangles", args);

            Assert.NotNull(bad);
            Assert.False(bad[0]);
        }

        static void AppendTriangle(DMesh3 mesh, Vector3d a, Vector3d b, Vector3d c)
        {
            mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));
        }
    }
}
