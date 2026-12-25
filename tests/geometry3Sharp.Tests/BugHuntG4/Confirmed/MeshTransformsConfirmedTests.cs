using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class MeshTransformsConfirmedTests
    {
        static bool IsFinite(Vector3f v)
        {
            return !float.IsNaN(v.x) && !float.IsInfinity(v.x)
                && !float.IsNaN(v.y) && !float.IsInfinity(v.y)
                && !float.IsNaN(v.z) && !float.IsInfinity(v.z);
        }

        static double SignedVolume(IMesh mesh)
        {
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a);
                Vector3d b = mesh.GetVertex(t.b);
                Vector3d c = mesh.GetVertex(t.c);
                sum += a.Dot(b.Cross(c));
            }
            return sum / 6.0;
        }

        static Vector3d ReferenceNormalize(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0.0) || double.IsInfinity(m))
                return Vector3d.Zero;
            double x = v.x / m;
            double y = v.y / m;
            double z = v.z / m;
            double len = Math.Sqrt(x * x + y * y + z * z);
            return new Vector3d(x / len, y / len, z / len);
        }

        // mesh/MeshTransforms.cs: Scale(IDeformableMesh, Vector3d, Vector3d, bool) divides n.z by 0.0 -> +Inf,
        // then Vector3d.Normalized multiplies +Inf by 1/+Inf (0.0) -> NaN, overwriting vertex normals with (0, -0, NaN).
        [Fact]
        public void ScaleFixOrientation_ZeroAxisScale_ProducesNaNNormals()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals);
            Vector3d a = new Vector3d(0, 0, 0);
            Vector3d b = new Vector3d(1, 0, 0);
            Vector3d c = new Vector3d(0, 1, 1);
            Vector3f n0 = (Vector3f)ReferenceNormalize((b - a).Cross(c - a));
            int v0 = mesh.AppendVertex(new NewVertexInfo(a, n0));
            int v1 = mesh.AppendVertex(new NewVertexInfo(b, n0));
            int v2 = mesh.AppendVertex(new NewVertexInfo(c, n0));
            mesh.AppendTriangle(v0, v1, v2);

            MeshTransforms.Scale(mesh, new Vector3d(1, 1, 0), Vector3d.Zero, true);

            // Flattened triangle lies in XY plane: (0,0,0), (1,0,0), (0,1,0) with geometric normal (0,0,1).
            foreach (int vid in mesh.VertexIndices()) {
                Vector3f n = mesh.GetVertexNormal(vid);
                Assert.True(IsFinite(n), string.Format("Vertex {0} normal is not finite: {1}", vid, n));
                Assert.True(n.Distance(Vector3f.AxisZ) < 1e-5f, string.Format("Expected (0,0,1), got {0}", n));
            }
        }

        // mesh/MeshTransforms.cs: Scale(IDeformableMesh, Vector3d, Vector3d, bool) with scale = (0,0,0) divides all
        // non-zero normal components by 0.0 -> (+-Inf, +-Inf, +-Inf), which Normalized turns into (NaN, NaN, NaN).
        [Fact]
        public void ScaleFixOrientation_AllZeroScale_ProducesNaNNormals()
        {
            DMesh3 mesh = new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeDMesh();

            MeshTransforms.Scale(mesh, Vector3d.Zero, Vector3d.Zero, true);

            foreach (int vid in mesh.VertexIndices()) {
                Vector3f n = mesh.GetVertexNormal(vid);
                Assert.True(IsFinite(n), string.Format("Vertex {0} normal is not finite: {1}", vid, n));
            }
        }

        // mesh/MeshTransforms.cs: Scale(..., bFixOrientation: true) computes nd = n / scale before normalizing.
        // For uniform positive scale 1e16, |nd| = 1e-16 < MathUtil.Epsilon (2.22e-16), so nd.Normalized silently wipes all normals to (0,0,0).
        [Fact]
        public void ScaleFixOrientation_LargeUniformPositiveScale_WipesNormalsToZero()
        {
            Box3d tinyBox = new Box3d(Vector3d.Zero, new Vector3d(0.5e-16, 0.5e-16, 0.5e-16));
            DMesh3 mesh = new TrivialBox3Generator { Box = tinyBox, NoSharedVertices = true }.Generate().MakeDMesh();

            Dictionary<int, Vector3f> origNormals = new Dictionary<int, Vector3f>();
            foreach (int vid in mesh.VertexIndices())
                origNormals[vid] = mesh.GetVertexNormal(vid);

            MeshTransforms.Scale(mesh, new Vector3d(1e16, 1e16, 1e16), Vector3d.Zero, true);

            foreach (int vid in mesh.VertexIndices()) {
                Vector3f n = mesh.GetVertexNormal(vid);
                Assert.True(IsFinite(n));
                Assert.True(n.Distance(origNormals[vid]) < 1e-5f,
                    string.Format("Uniform positive scale 1e16 changed normal {0} to {1}", origNormals[vid], n));
            }
        }

        // mesh/MeshTransforms.cs: Scale(..., bFixOrientation: true) computes nd = n / scale before normalizing.
        // For uniform positive scale 1e-160, |nd|^2 overflows double to +Inf, so invLength = 0 and all normals are wiped to (0,0,0).
        [Fact]
        public void ScaleFixOrientation_SmallUniformPositiveScale_WipesNormalsToZero()
        {
            Box3d hugeBox = new Box3d(Vector3d.Zero, new Vector3d(0.5e160, 0.5e160, 0.5e160));
            DMesh3 mesh = new TrivialBox3Generator { Box = hugeBox, NoSharedVertices = true }.Generate().MakeDMesh();

            Dictionary<int, Vector3f> origNormals = new Dictionary<int, Vector3f>();
            foreach (int vid in mesh.VertexIndices())
                origNormals[vid] = mesh.GetVertexNormal(vid);

            MeshTransforms.Scale(mesh, new Vector3d(1e-160, 1e-160, 1e-160), Vector3d.Zero, true);

            foreach (int vid in mesh.VertexIndices()) {
                Vector3f n = mesh.GetVertexNormal(vid);
                Assert.True(IsFinite(n));
                Assert.True(n.Distance(origNormals[vid]) < 1e-5f,
                    string.Format("Uniform positive scale 1e-160 changed normal {0} to {1}", origNormals[vid], n));
            }
        }

        // mesh/MeshTransforms.cs: Scale(..., bFixOrientation: true) checks (scale.x * scale.y * scale.z < 0).
        // For (-1e-120, 1e-120, 1e-120), the product underflows double to -0.0, skipping ReverseOrientation and leaving a unit cube inside-out.
        [Fact]
        public void ScaleFixOrientation_SmallMirroredScale_ProductUnderflowsSkipsReverseOrientation()
        {
            Box3d hugeBox = new Box3d(Vector3d.Zero, new Vector3d(0.5e120, 0.5e120, 0.5e120));
            DMesh3 mesh = new TrivialBox3Generator { Box = hugeBox, NoSharedVertices = false }.Generate().MakeDMesh();

            MeshTransforms.Scale(mesh, new Vector3d(-1e-120, 1e-120, 1e-120), Vector3d.Zero, true);

            double vol = SignedVolume(mesh);
            Assert.True(Math.Abs(vol - 1.0) < 1e-6,
                string.Format("Expected positive unit volume +1.0 after mirrored scale with bFixOrientation, got {0}", vol));
        }
    }
}
