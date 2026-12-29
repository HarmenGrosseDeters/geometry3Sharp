using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4438: where meshes with and without normals are joined, the missing ones are computed from the triangles, not the
    // (0,1,0) of a new vertex. Both parts are tetrahedra with the same corners, shifted apart
    public class MissingNormalsTests
    {
        static readonly Vector3d[] Corners = { new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1) };
        static readonly int[] Faces = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };
        static readonly Vector3d Shift = new(3, 0, 0);

        static DMesh3 Tet(Vector3d shift, Similarity s = null)
        {
            var m = new DMesh3(false);    // no normals
            foreach (Vector3d v in Corners) m.AppendVertex((s ?? Similarity.Identity).Apply(v + shift));
            for (int f = 0; f < Faces.Length; f += 3) m.AppendTriangle(Faces[f], Faces[f + 1], Faces[f + 2]);
            return m;
        }

        // the given normal of the first part is +z everywhere; vertices 4..7 must have the area-weighted normals of the tetrahedron
        static void Check(DMesh3 read, DMesh3 second)
        {
            Assert.Equal(8, read.VertexCount);
            Assert.True(read.HasVertexNormals);
            var expected = new DMesh3(second);
            MeshNormals.QuickCompute(expected);
            for (int i = 0; i < 4; ++i) {
                Assert.Equal(Vector3f.AxisZ, read.GetVertexNormal(i));
                Vector3f got = read.GetVertexNormal(4 + i), want = expected.GetVertexNormal(i);
                Assert.Equal(want, got);
            }
        }

        static byte[] TwoMeshes(Similarity s = null)
        {
            DMesh3 first = Tet(Vector3d.Zero, s);
            first.EnableVertexNormals(Vector3f.AxisZ);
            var ms = new MemoryStream();
            Assert.Equal(IOCode.Ok, new BinaryG3Writer().Write(new BinaryWriter(ms),
                new List<WriteMesh> { new WriteMesh(first), new WriteMesh(Tet(Shift, s)) }, WriteOptions.Defaults).code);
            return ms.ToArray();
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void MergedMesh(string frame)
        {
            Similarity s = Similarity.All().Single(f => f.Name == frame);
            byte[] data = TwoMeshes(s);
            DMesh3 read = StandardMeshReader.ReadMergedMesh(new MemoryStream(data), "g3mesh");
            Check(read, Tet(Shift, s));
            Assert.Equal("", Invariance.Difference(read, StandardMeshReader.ReadMergedMesh(new MemoryStream(data), "g3mesh")));
            var bounded = BoundedMeshIO.ReadMergedMeshWithDiagnostics(new MemoryStream(data), ".g3mesh");
            Check(bounded.Meshes[0], Tet(Shift, s));
            Assert.Equal("", Invariance.Difference(read, bounded.Meshes[0]));
            if (s.IsExact) {
                DMesh3 plain = StandardMeshReader.ReadMergedMesh(new MemoryStream(TwoMeshes()), "g3mesh");
                foreach (int vid in read.VertexIndices())
                    Assert.Equal(plain.GetVertexNormal(vid), read.GetVertexNormal(vid));
            }
        }

        [Fact]
        public void NoPartWithNormals_MergedHasNone()
        {
            var ms = new MemoryStream();
            new BinaryG3Writer().Write(new BinaryWriter(ms),
                new List<WriteMesh> { new WriteMesh(Tet(Vector3d.Zero)), new WriteMesh(Tet(Shift)) }, WriteOptions.Defaults);
            ms.Position = 0;
            Assert.False(StandardMeshReader.ReadMergedMesh(ms, "g3mesh").HasVertexNormals);
        }
    }
}
