using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using geometry3Sharp.Tests.BugHunt3898;

namespace geometry3Sharp.Tests
{
    public class MeshChangeAndLoopTests
    {
        [Fact]
        public void SetVertices_EveryBufferCountsAsAChange_OnlyPositionsAsAShapeChange()
        {
            var m = new DMesh3(MeshComponents.VertexColors);
            int v = m.AppendVertex(new NewVertexInfo(Vector3d.Zero, Vector3f.AxisY, new Vector3f(1, 0, 0)));
            var change = new SetVerticesMeshChange {
                OldColors = new DVector<float>(m.ColorsBuffer), NewColors = new DVector<float>(new float[] { 0, 1, 0 })
            };
            foreach (Action<DMesh3> step in new Action<DMesh3>[] { change.Apply, change.Revert }) {
                int stamp = m.Timestamp, shape = m.ShapeTimestamp;
                step(m);
                Assert.True(m.Timestamp > stamp);
                Assert.Equal(shape, m.ShapeTimestamp);
            }
            var positions = new SetVerticesMeshChange { OldPositions = new DVector<double>(m.VerticesBuffer) };
            int before = m.ShapeTimestamp;
            positions.Revert(m);
            Assert.True(m.ShapeTimestamp > before);
        }

        [Fact]
        public void SetVertices_WithoutBuffers_IsNoChange()
        {
            DMesh3 m = BugHuntMeshes.Grid(2);
            int stamp = m.Timestamp;
            // normals the mesh does not have are not written
            new SetVerticesMeshChange { NewNormals = new DVector<float>(new float[] { 0, 1, 0 }) }.Apply(m);
            Assert.Equal(stamp, m.Timestamp);
        }

        [Fact]
        public void AddTriangles_RevertThenApply_GivesTheSameMeshBack()
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.AxisX), m.AppendVertex(Vector3d.AxisY));
            int apex = m.AppendVertex(new Vector3d(1, 1, 0)), loose = m.AppendVertex(new Vector3d(5, 5, 5));
            int t = m.AppendTriangle(2, 1, apex);
            var after = new DMesh3(m);
            var change = new AddTrianglesMeshChange();
            // vertex 1 is listed although the first triangle uses it too: it stays
            change.InitializeFromExisting(m, new[] { apex, loose, 1 }, new[] { t });

            change.Revert(m);
            Assert.Equal(3, m.VertexCount);
            Assert.True(m.IsVertex(1));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));

            change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(after, new[] { apex, loose }, new[] { t });
            change.Apply(m);
            Assert.Equal(after.VertexCount, m.VertexCount);
            Assert.Equal(after.GetTriangle(t), m.GetTriangle(t));
            Assert.Equal(after.GetVertex(loose), m.GetVertex(loose));
        }

        // the documented behaviour for a list that repeats an id
        [Fact]
        public void ModifyVertices_AppendedTwice_RevertsToTheFirstSave()
        {
            var m = new DMesh3();
            int v = m.AppendVertex(Vector3d.Zero);
            var change = new ModifyVerticesMeshChange(m);
            foreach (double x in new[] { 1.0, 2.0 }) {
                change.NewPositions[change.AppendNewVertex(m, v)] = new Vector3d(x, 0, 0);
                m.SetVertex(v, new Vector3d(x, 0, 0));
            }
            change.Revert(m);
            Assert.Equal(Vector3d.Zero, m.GetVertex(v));
        }

        [Fact]
        public void RemoveTriangles_ListedTwiceFromExisting_CountOnce()
        {
            DMesh3 m = BugHuntMeshes.Grid(2);
            var change = new RemoveTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { 0, 0, 5 });
            int n = m.TriangleCount;
            change.Apply(m);
            Assert.Equal(n - 2, m.TriangleCount);
            change.Revert(m);
            Assert.Equal(n, m.TriangleCount);
            Assert.True(m.IsTriangle(0) && m.IsTriangle(5) && m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Extrude_APointContactInsideTheRegion_GetsOneCopy()
        {
            // two triangles of the region and one outside, all through vertex 0, none sharing an edge
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            foreach (double a in new[] { 0.0, 0.5, 2.0, 2.5, 4.0, 4.5 })
                m.AppendVertex(new Vector3d(Math.Cos(a), 0, Math.Sin(a)));
            int[] region = { m.AppendTriangle(0, 1, 2), m.AppendTriangle(0, 3, 4) };
            int outside = m.AppendTriangle(0, 5, 6);

            var extrude = new MeshExtrudeFaces(m, region);
            Assert.True(extrude.Extrude());

            Assert.Equal(Vector3d.Zero, m.GetVertex(m.GetTriangle(outside).a));
            Index3i s = m.GetTriangle(region[0]), t = m.GetTriangle(region[1]);
            Assert.Equal(s.a, t.a);
            Assert.NotEqual(0, s.a);
            Assert.Equal(1.0, m.GetVertex(s.a).y);
        }

        // random regions of a grid: every loop is a simple cycle, and together they have every border edge once
        [Theory]
        [InlineData(0.35)]
        [InlineData(0.5)]
        [InlineData(0.65)]
        public void RegionLoops_AreSimpleAndCoverTheBorder(double share)
        {
            DMesh3 m = BugHuntMeshes.Grid(6);
            var random = new Random(3898);
            for (int round = 0; round < 1500; ++round) {
                var region = new HashSet<int>(m.TriangleIndices().Where(t => random.NextDouble() < share));
                var border = m.EdgeIndices().Where(e => {
                    Index2i et = m.GetEdgeT(e);
                    return region.Contains(et.a) != region.Contains(et.b);
                }).ToList();

                var loops = new MeshRegionBoundaryLoops(m, region.ToArray());

                foreach (EdgeLoop loop in loops) {
                    Assert.Equal(loop.Vertices.Length, loop.Vertices.Distinct().Count());
                    for (int i = 0; i < loop.Vertices.Length; ++i)
                        Assert.Equal(m.FindEdge(loop.Vertices[i], loop.Vertices[(i + 1) % loop.Vertices.Length]), loop.Edges[i]);
                }
                Assert.Equal(border, loops.SelectMany(l => l.Edges).OrderBy(e => e).ToList());
            }
        }

        // the sister class for holes: the same regions, the other triangles taken out
        [Fact]
        public void HoleLoops_AreSimple()
        {
            DMesh3 grid = BugHuntMeshes.Grid(6);
            var random = new Random(3898);
            for (int round = 0; round < 1500; ++round) {
                var m = new DMesh3(grid);
                foreach (int t in grid.TriangleIndices()) {
                    if (random.NextDouble() < 0.4)
                        m.RemoveTriangle(t, true, false);
                }
                foreach (EdgeLoop loop in new MeshBoundaryLoops(m))
                    Assert.Equal(loop.Vertices.Length, loop.Vertices.Distinct().Count());
            }
        }
    }
}
