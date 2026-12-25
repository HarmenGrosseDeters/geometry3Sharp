using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class MeshTransformsOpenContractTests
    {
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

        // mesh/MeshTransforms.cs: Scale(..., bFixOrientation: true) with a mirroring scale mutates all vertices
        // and normals of a non-DMesh3 (SimpleMesh) before checking (mesh is DMesh3) and throwing ArgumentException.
        [Fact]
        public void ScaleFixOrientation_MirroredNonDMesh3_MutatesMeshBeforeThrowing()
        {
            SimpleMesh mesh = new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeSimpleMesh();
            Vector3d[] origVerts = new Vector3d[mesh.VertexCount];
            Vector3f[] origNormals = new Vector3f[mesh.VertexCount];
            for (int i = 0; i < mesh.VertexCount; ++i) {
                origVerts[i] = mesh.GetVertex(i);
                origNormals[i] = mesh.GetVertexNormal(i);
            }

            Exception ex = Record.Exception(() =>
                MeshTransforms.Scale(mesh, new Vector3d(-1, 1, 1), Vector3d.Zero, true));
            Assert.NotNull(ex);

            for (int i = 0; i < mesh.VertexCount; ++i) {
                Assert.Equal(origVerts[i], mesh.GetVertex(i));
                Assert.Equal(origNormals[i], mesh.GetVertexNormal(i));
            }
        }

        // mesh/MeshTransforms.cs: FlipLeftRightCoordSystems(IDeformableMesh) negates z of all vertices and normals
        // of a non-DMesh3 (SimpleMesh) before checking (mesh is DMesh3) and throwing.
        [Fact]
        public void FlipLeftRightCoordSystems_NonDMesh3_MutatesMeshBeforeThrowing()
        {
            SimpleMesh mesh = new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeSimpleMesh();
            Vector3d[] origVerts = new Vector3d[mesh.VertexCount];
            Vector3f[] origNormals = new Vector3f[mesh.VertexCount];
            for (int i = 0; i < mesh.VertexCount; ++i) {
                origVerts[i] = mesh.GetVertex(i);
                origNormals[i] = mesh.GetVertexNormal(i);
            }

            Exception ex = Record.Exception(() =>
                MeshTransforms.FlipLeftRightCoordSystems(mesh));
            Assert.NotNull(ex);

            for (int i = 0; i < mesh.VertexCount; ++i) {
                Assert.Equal(origVerts[i], mesh.GetVertex(i));
                Assert.Equal(origNormals[i], mesh.GetVertexNormal(i));
            }
        }

        // mesh/MeshTransforms.cs: VertexNormalOffset does not check mesh.HasVertexNormals; on a DMesh3 without normals,
        // DMesh3.GetVertexNormal returns Vector3f.AxisY and VertexNormalOffset silently translates the mesh along +Y.
        [Fact]
        public void VertexNormalOffset_DMesh3WithoutNormals_SilentlyTranslatesAlongY()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.None);
            int v0 = mesh.AppendVertex(new Vector3d(1, 2, 3));
            int v1 = mesh.AppendVertex(new Vector3d(2, 2, 3));
            int v2 = mesh.AppendVertex(new Vector3d(1, 2, 4));
            mesh.AppendTriangle(v0, v1, v2);
            Assert.False(mesh.HasVertexNormals);

            Vector3d orig0 = mesh.GetVertex(v0);
            Exception ex = Record.Exception(() => MeshTransforms.VertexNormalOffset(mesh, 2.5));
            if (ex == null) {
                Assert.Equal(orig0, mesh.GetVertex(v0));
            }
        }

        // mesh/MeshTransforms.cs: PerVertexTransform(IDeformableMesh, Func<Vector3d, Vector3f, Vector3dTuple2>)
        // does not check mesh.HasVertexNormals; on a DMesh3 without normals it silently passes fabricated AxisY
        // to TransformF and silently discards the returned normal V1.
        [Fact]
        public void PerVertexTransformTuple2_DMesh3WithoutNormals_SilentlyFabricatesInputAndDropsOutputNormals()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.None);
            int v0 = mesh.AppendVertex(new Vector3d(1, 2, 3));
            Assert.False(mesh.HasVertexNormals);

            Exception ex = Record.Exception(() =>
                MeshTransforms.PerVertexTransform(mesh, (v, n) =>
                    new Vector3dTuple2(v + new Vector3d(1, 0, 0), new Vector3d(0, 0, 1))));
            if (ex == null) {
                Assert.True(mesh.HasVertexNormals);
                Assert.True(mesh.GetVertexNormal(v0).Distance(Vector3f.AxisZ) < 1e-5f);
            }
        }

        // mesh/MeshTransforms.cs: PerVertexTransform(IDeformableMesh, TransformSequence) applies TransformV
        // (direct scale multiplication) to vertex normals instead of inverse-transpose; for non-uniform scale,
        // even after renormalizing, vertex normals are not orthogonal to the transformed triangle plane.
        [Fact]
        public void PerVertexTransformSequence_NonUniformScale_NormalsNotOrthogonalToSurface()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals);
            Vector3d a = new Vector3d(1, 0, 0);
            Vector3d b = new Vector3d(0, 1, 0);
            Vector3d c = new Vector3d(0, 0, 1);
            Vector3f n0 = (Vector3f)ReferenceNormalize((b - a).Cross(c - a));
            int v0 = mesh.AppendVertex(new NewVertexInfo(a, n0));
            int v1 = mesh.AppendVertex(new NewVertexInfo(b, n0));
            int v2 = mesh.AppendVertex(new NewVertexInfo(c, n0));
            mesh.AppendTriangle(v0, v1, v2);

            TransformSequence xform = new TransformSequence();
            xform.AppendScale(new Vector3d(4, 1, 1));
            MeshTransforms.PerVertexTransform(mesh, xform);

            Vector3d e1 = ReferenceNormalize(mesh.GetVertex(v1) - mesh.GetVertex(v0));
            Vector3d e2 = ReferenceNormalize(mesh.GetVertex(v2) - mesh.GetVertex(v0));
            Vector3d nHat = ReferenceNormalize((Vector3d)mesh.GetVertexNormal(v0));
            Assert.True(Math.Abs(nHat.Dot(e1)) < 1e-4,
                string.Format("Transformed normal {0} is not orthogonal to edge {1} (dot={2})", nHat, e1, nHat.Dot(e1)));
            Assert.True(Math.Abs(nHat.Dot(e2)) < 1e-4,
                string.Format("Transformed normal {0} is not orthogonal to edge {1} (dot={2})", nHat, e2, nHat.Dot(e2)));
        }

        // mesh/MeshTransforms.cs: PerVertexTransform(IDeformableMesh, TransformSequence) with planar flattening
        // scale (1, 1, 0) multiplies normal (0, 0, 1) by (1, 1, 0) via TransformV, silently erasing a valid face normal to (0, 0, 0).
        [Fact]
        public void PerVertexTransformSequence_ZeroScale_ErasesValidFaceNormal()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals);
            int v0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 1), Vector3f.AxisZ));
            int v1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 1), Vector3f.AxisZ));
            int v2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 1), Vector3f.AxisZ));
            mesh.AppendTriangle(v0, v1, v2);

            TransformSequence xform = new TransformSequence();
            xform.AppendScale(new Vector3d(1, 1, 0));
            MeshTransforms.PerVertexTransform(mesh, xform);

            Vector3f n = mesh.GetVertexNormal(v0);
            Assert.True(n.Length > 0.5f, string.Format("Horizontal face normal erased to {0}", n));
            Assert.True(ReferenceNormalize((Vector3d)n).Distance(Vector3d.AxisZ) < 1e-4);
        }

        // mesh/MeshTransforms.cs: PerVertexTransform(targetMesh, sourceMesh, mapV, TransformF) mutates earlier
        // targetMesh vertices before throwing IndexOutOfRangeException when mapV.Length < sourceMesh.MaxVertexID.
        [Fact]
        public void PerVertexTransformMappedArray_ShortMapV_MutatesTargetBeforeThrowing()
        {
            DMesh3 source = new DMesh3(MeshComponents.None);
            source.AppendVertex(new Vector3d(0, 0, 0));
            int removed = source.AppendVertex(new Vector3d(1, 0, 0));
            source.AppendVertex(new Vector3d(2, 0, 0));
            source.AppendVertex(new Vector3d(3, 0, 0));
            source.RemoveVertex(removed, false, false);
            Assert.Equal(3, source.VertexCount);
            Assert.Equal(4, source.MaxVertexID);

            DMesh3 target = new DMesh3(MeshComponents.None);
            Vector3d[] origTarget = new Vector3d[4];
            for (int i = 0; i < 4; ++i) {
                origTarget[i] = new Vector3d(i, i * 2, i * 3);
                target.AppendVertex(origTarget[i]);
            }

            int[] shortMap = new int[] { 0, 1, 2 };
            Exception ex = Record.Exception(() =>
                MeshTransforms.PerVertexTransform(target, source, shortMap, (v, svid, tvid) => v + new Vector3d(10, 0, 0)));
            Assert.NotNull(ex);

            for (int i = 0; i < 4; ++i) {
                Assert.Equal(origTarget[i], target.GetVertex(i));
            }
        }
    }
}
