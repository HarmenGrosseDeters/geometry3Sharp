using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Normals under a TransformSequence with a scale that differs by axis (#3898, package 8) </summary>
    public class TransformNormalScaleTests
    {
        static TransformSequence Sequence(Vector3d scale)
        {
            var x = new TransformSequence();
            x.AppendRotation(Quaternionf.AxisAngleD(Vector3f.AxisX, 20));
            x.AppendScale(scale);
            x.AppendTranslation(new Vector3d(3, -2, 1));
            x.AppendRotation(Quaternionf.AxisAngleD(Vector3f.AxisZ, 33));
            x.AppendScale(scale, new Vector3d(1, 2, 3));
            x.AppendToFrame(new Frame3f(new Vector3f(1, 2, 3), new Vector3f(1, 1, 2)));
            x.AppendFromFrame(new Frame3f(new Vector3f(-1, 0, 2), new Vector3f(0, 1, 1)));
            return x;
        }

        [Fact]
        public void PerVertexTransform_KeepsNormalsPerpendicular_AndTheirLength()
        {
            foreach (var scale in new[] { new Vector3d(2, 1, 1), new Vector3d(0.1, 3, 40), new Vector3d(1, 1, 1), new Vector3d(-2, 1, 3), new Vector3d(2, 1, -3), new Vector3d(1, -0.5, -2) }) {
                var mesh = new DMesh3(true);
                Vector3d[] v = { new Vector3d(0, 0, 0), new Vector3d(1, 0.2, -0.3), new Vector3d(0.1, 1, 0.7) };
                Vector3d n = 2 * (v[1] - v[0]).Cross(v[2] - v[0]).Normalized;
                foreach (Vector3d p in v)
                    mesh.AppendVertex(new NewVertexInfo(p, (Vector3f)n));
                mesh.AppendTriangle(0, 1, 2);
                TransformSequence x = Sequence(scale);
                MeshTransforms.PerVertexTransform(mesh, x);
                Vector3d e0 = (mesh.GetVertex(1) - mesh.GetVertex(0)).Normalized, e1 = (mesh.GetVertex(2) - mesh.GetVertex(0)).Normalized;
                for (int i = 0; i < 3; ++i) {
                    Vector3d got = mesh.GetVertexNormal(i);
                    Assert.Equal(2, got.Length, 5);
                    Assert.True(Math.Abs(got.Dot(e0)) < 1e-5 && Math.Abs(got.Dot(e1)) < 1e-5, "scale " + scale + ": " + got);
                    // on the side of the surface it was on
                    Vector3d side = x.TransformP(v[0] + n) - x.TransformP(v[0]);
                    Assert.True(got.Dot(side) > 0, "scale " + scale + ": other side");
                }
            }
        }

        // one scale alone (in Sequence the signs of two z scales cancel: the rotation between them is about z)
        [Theory]
        [InlineData(-2, 1, 1)]
        [InlineData(1, -2, 1)]
        [InlineData(1, 1, -2)]
        [InlineData(1, 1, -1)]
        public void Mirror_InOneAxis(double sx, double sy, double sz)
        {
            var mesh = new DMesh3(true);
            Vector3d a = new Vector3d(1, 0, 0), b = new Vector3d(0, 1, 0), c = new Vector3d(0, 0, 1);
            foreach (var p in new[] { a, b, c })
                mesh.AppendVertex(new NewVertexInfo(p, (Vector3f)Vector3d.One.Normalized));
            mesh.AppendTriangle(0, 1, 2);
            var x = new TransformSequence();
            x.AppendScale(new Vector3d(sx, sy, sz));
            MeshTransforms.PerVertexTransform(mesh, x);
            Vector3d expected = new Vector3d(1 / sx, 1 / sy, 1 / sz).Normalized;       // (the plane x / sx + y / sy + z / sz = 1)
            Assert.True(mesh.GetVertexNormal(0).Distance((Vector3f)expected) < 1e-5f, mesh.GetVertexNormal(0).ToString());
        }

        [Fact]
        public void ScaleAroundAPointAlone_KeepsTheNormalPerpendicular()
        {
            var mesh = new DMesh3(true);
            foreach (var p in new[] { Vector3d.Zero, Vector3d.AxisZ, new Vector3d(1, -1, 0) })
                mesh.AppendVertex(new NewVertexInfo(p, (Vector3f)new Vector3d(1, 1, 0).Normalized));
            mesh.AppendTriangle(0, 1, 2);
            var x = new TransformSequence();
            x.AppendScale(new Vector3d(1, 3, 1), new Vector3d(1, 2, 3));
            MeshTransforms.PerVertexTransform(mesh, x);
            // the plane x + y = 0 becomes x + (y + 4) / 3 = 0
            Assert.True(mesh.GetVertexNormal(0).Distance((Vector3f)new Vector3d(3, 1, 0).Normalized) < 1e-5f, mesh.GetVertexNormal(0).ToString());
        }

        [Fact]
        public void ScaleOfZero_GivesTheNormalOfThePlaneThatIsLeft()
        {
            var mesh = new DMesh3(true);
            foreach (var p in new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY })
                mesh.AppendVertex(new NewVertexInfo(p, (Vector3f)new Vector3d(0.6, 0, 0.8)));
            mesh.AppendTriangle(0, 1, 2);
            var x = new TransformSequence();
            x.AppendScale(new Vector3d(1, 1, 0));
            MeshTransforms.PerVertexTransform(mesh, x);
            Assert.True(mesh.GetVertexNormal(0).Dot(Vector3f.AxisZ) > 0.99999f);
        }

        [Fact]
        public void WithoutAScale_NormalsAreAsBefore()
        {
            var mesh = new DMesh3(true);
            mesh.AppendVertex(new NewVertexInfo(Vector3d.Zero, new Vector3f(0.5f, 0.25f, 0)));
            var x = new TransformSequence();
            x.AppendRotation(Quaternionf.AxisAngleD(Vector3f.AxisX, 20));
            MeshTransforms.PerVertexTransform(mesh, x);
            Assert.Equal((Vector3f)x.TransformV(new Vector3d(0.5, 0.25, 0)), mesh.GetVertexNormal(0));
        }
    }
}
