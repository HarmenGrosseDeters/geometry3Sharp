// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> SimpleMesh, SimpleQuadMesh and the edge midpoints as point sets answer like DMesh3 (#3930, wave R9) </summary>
    public class SimpleMeshAndPointSetTests
    {
        static DMesh3 Tetrahedron(bool groups)
        {
            var m = new DMesh3(false, false, false, groups);
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(0, 2, 0)); m.AppendVertex(new Vector3d(0, 0, 3));
            m.AppendTriangle(0, 2, 1, 5); m.AppendTriangle(0, 1, 3, 6); m.AppendTriangle(0, 3, 2, 7); m.AppendTriangle(1, 2, 3, 8);
            return m;
        }

        // ---- ids ----

        [Fact]
        public void IdsOutsideTheMesh_AreNoVertexTriangleOrQuad()
        {
            DMesh3 mesh = Tetrahedron(false);
            var simple = new SimpleMesh(mesh);
            var quads = new SimpleQuadMesh();
            for (int k = 0; k < 4; ++k) quads.AppendVertex(k & 1, k >> 1, 0);
            for (int k = 0; k < 3; ++k) quads.AppendQuad(0, 1, 3, 2);
            // (the last two: 3 or 4 times the id does not fit into an int)
            foreach (int id in new[] { -1, -2, int.MinValue, 0, 1, 3, 4, 5, int.MaxValue, 0x60000000, 0x40000000 }) {
                Assert.Equal(id >= 0 && id < 4, simple.IsVertex(id));
                Assert.Equal(mesh.IsVertex(id), simple.IsVertex(id));
                Assert.Equal(mesh.IsTriangle(id), simple.IsTriangle(id));
                Assert.Equal(id >= 0 && id < 4, quads.IsVertex(id));
                Assert.Equal(id >= 0 && id < 3, quads.IsQuad(id));
            }
        }

        // ---- Timestamp ----

        [Fact]
        public void Initialize_ChangesTheTimestamp_SoATreeOfTheOldPointsIsRefused()
        {
            var xyz = new double[300];
            for (int k = 0; k < 300; ++k) xyz[k] = (k * 37 % 101) + 0.01 * k;
            var points = new SimpleMesh();
            points.Initialize(new VectorArray3d(xyz), new VectorArray3i(new int[0]));
            var tree = new PointAABBTree3(points);
            Assert.Equal(7, tree.FindNearestPoint(points.GetVertex(7)));

            var other = Enumerable.Range(0, 100).Reverse().SelectMany(i => new[] { xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2] }).ToArray();
            points.Initialize(new VectorArray3d(other), new VectorArray3i(new int[0]));
            Assert.ThrowsAny<Exception>(() => tree.FindNearestPoint(points.GetVertex(7)));
            tree.Build();
            Assert.Equal(7, tree.FindNearestPoint(points.GetVertex(7)));

            int before = points.Timestamp;
            points.Initialize(false, false, false, false);
            Assert.Equal(0, points.VertexCount);
            Assert.NotEqual(before, points.Timestamp);
        }

        // ---- groups ----

        [Fact]
        public void MeshWithoutGroups_AnswersMinusOne_AsDMesh3()
        {
            DMesh3 mesh = Tetrahedron(false);
            var simple = new SimpleMesh(mesh);
            Assert.False(simple.HasTriangleGroups);
            Assert.Equal(mesh.TriangleIndices().Select(mesh.GetTriangleGroup), simple.TriangleIndices().Select(simple.GetTriangleGroup));
            Assert.Equal(new[] { -1, -1, -1, -1 }, simple.TriangleGroupsItr());

            // groups that do not match the triangles are no groups
            var partial = new SimpleMesh();
            partial.Initialize(new VectorArray3d(new double[9]), new VectorArray3i(new[] { 0, 1, 2, 0, 2, 1 }), g: new[] { 3 });
            Assert.False(partial.HasTriangleGroups);
            Assert.Equal(new[] { -1, -1 }, partial.TriangleGroupsItr());

            var quads = new SimpleQuadMesh();
            quads.Initialize(false, false, false, false);
            for (int k = 0; k < 4; ++k) quads.AppendVertex(k & 1, k >> 1, 0);
            quads.AppendQuad(0, 1, 3, 2, 9);
            Assert.Equal(-1, quads.GetFaceGroup(0));
            Assert.Equal(new[] { -1 }, quads.FaceGroupsItr());
        }

        [Fact]
        public void MeshWithGroups_KeepsThem()
        {
            var simple = new SimpleMesh(Tetrahedron(true));
            Assert.Equal(new[] { 5, 6, 7, 8 }, simple.TriangleGroupsItr());
            Assert.Equal(7, simple.GetTriangleGroup(2));
            var quads = new SimpleQuadMesh();
            for (int k = 0; k < 4; ++k) quads.AppendVertex(k & 1, k >> 1, 0);
            quads.AppendQuad(0, 1, 3, 2, 9);
            Assert.Equal(9, quads.GetFaceGroup(0));
            Assert.Equal(new[] { 9 }, quads.FaceGroupsItr());
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MeshEditor_AppendsASimpleMesh_AsItAppendsADMesh3(bool groups)
        {
            DMesh3 mesh = Tetrahedron(groups);
            var simple = new SimpleMesh(mesh);
            DMesh3 expected = MeshEditor.Combine(mesh, mesh), both = MeshEditor.Combine(simple, simple);
            Assert.Equal((8, 8), (both.VertexCount, both.TriangleCount));
            AssertSame(expected, both);
            Assert.Equal(new[] { 1, 1, 1, 1, 2, 2, 2, 2 }, both.TriangleIndices().Select(both.GetTriangleGroup).Select(g => g - both.GetTriangleGroup(0) + 1));

            foreach (bool targetGroups in new[] { false, true }) {
                DMesh3 a = Tetrahedron(targetGroups), b = Tetrahedron(targetGroups);
                Assert.True(new MeshEditor(a).AppendMesh(mesh));
                Assert.True(new MeshEditor(b).AppendMesh(simple));
                AssertSame(a, b);
                Assert.True(new MeshEditor(a).AppendMesh(mesh, new IndexMap(true), out _));
                Assert.True(new MeshEditor(b).AppendMesh(simple, new IndexMap(true), out _));
                AssertSame(a, b);
            }
        }

        static void AssertSame(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.Vertices(), b.Vertices());
            Assert.Equal(a.Triangles(), b.Triangles());
            Assert.Equal(a.HasTriangleGroups, b.HasTriangleGroups);
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangleGroup), b.TriangleIndices().Select(b.GetTriangleGroup));
        }

        // ---- boundary edge midpoints ----

        [Fact]
        public void BoundaryEdgeMidpoints_FollowTheMesh()
        {
            DMesh3 mesh = Tetrahedron(false);
            int far = mesh.AppendVertex(new Vector3d(10, 0, 0));
            mesh.AppendTriangle(far, mesh.AppendVertex(new Vector3d(11, 0, 0)), mesh.AppendVertex(new Vector3d(10, 2, 0)));
            var points = new MeshBoundaryEdgeMidpoints(mesh);
            var tree = new PointAABBTree3(points);
            Check(mesh, points, tree, 3);
            mesh.RemoveTriangle(0, false);                              // more boundary edges than at construction
            tree.Build();
            Check(mesh, points, tree, 6);
            Assert.True(mesh.AppendTriangle(0, 2, 1) >= 0);             // fewer than before
            tree.Build();
            Check(mesh, points, tree, 3);
            points.Mesh = Tetrahedron(false);
            Assert.Equal(0, points.VertexCount);
        }

        static void Check(DMesh3 mesh, MeshBoundaryEdgeMidpoints points, PointAABBTree3 tree, int count)
        {
            var edges = mesh.EdgeIndices().Where(mesh.IsBoundaryEdge).ToList();
            Assert.Equal(count, edges.Count);
            Assert.Equal(count, points.VertexCount);
            Assert.Equal(edges, points.VertexIndices());
            foreach (Vector3d p in new[] { new Vector3d(0, 0.5, 0), new Vector3d(0.3, 0.2, 1), new Vector3d(12, 1, 0) }) {
                double best = edges.Min(e => mesh.GetEdgePoint(e, 0.5).DistanceSquared(p));
                int found = tree.FindNearestPoint(p);
                Assert.Contains(found, edges);
                Assert.Equal(best, mesh.GetEdgePoint(found, 0.5).DistanceSquared(p));
            }
        }
    }
}
