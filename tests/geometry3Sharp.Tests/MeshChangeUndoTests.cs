using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Undo records of DMesh3Changes.cs and MeshEditor.RemoveTriangles with iterators of the mesh (#3898, package 10) </summary>
    public class MeshChangeUndoTests
    {
        static DMesh3 Triangle(bool colors = false)
        {
            var m = new DMesh3(true, colors);
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY);
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        // n x n vertices, counter-clockwise from +z, vertex and triangle attributes that differ from each other
        static DMesh3 Grid(int n)
        {
            var m = new DMesh3(true, true, true, true);
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x)
                    m.AppendVertex(new NewVertexInfo(new Vector3d(x, y, 0), new Vector3f(x, y, 1), new Vector3f(y, x, 2), new Vector2f(x + 1, y)));
            for (int y = 0; y + 1 < n; ++y)
                for (int x = 0; x + 1 < n; ++x) {
                    int a = y * n + x;
                    m.AppendTriangle(a, a + 1, a + n + 1, m.TriangleCount);
                    m.AppendTriangle(a, a + n + 1, a + n, m.TriangleCount);
                }
            return m;
        }

        // everything but the edge ids, which an undo does not restore
        static string Contents(DMesh3 m)
        {
            var s = new List<string>();
            foreach (int v in m.VertexIndices())
                s.Add("v" + v + " " + m.GetVertex(v) + " " + m.GetVertexNormal(v) + " " + m.GetVertexColor(v) + " " + m.GetVertexUV(v));
            foreach (int t in m.TriangleIndices())
                s.Add("t" + t + " " + m.GetTriangle(t) + " " + m.GetTriangleGroup(t));
            return string.Join("\n", s);
        }

        static SetVerticesMeshChange MoveByTen(DMesh3 m)
        {
            var change = new SetVerticesMeshChange() { OldPositions = new DVector<double>(m.VerticesBuffer), NewPositions = new DVector<double>(m.VerticesBuffer) };
            for (int i = 0; i < change.NewPositions.Length; i += 3)
                change.NewPositions[i] += 10;
            return change;
        }

        [Fact]
        public void SetVertices_ApplyAndRevert_CachesAndTreesSeeTheChange()
        {
            DMesh3 m = Triangle();
            SetVerticesMeshChange change = MoveByTen(m);
            var tree = new DMeshAABBTree3(m, true);
            Assert.Equal(1.0, m.CachedBounds.Max.x);

            change.Apply(m);
            Assert.Equal(11.0, m.CachedBounds.Max.x);
            Assert.False(tree.IsValid);

            tree.Build();
            change.Revert(m);
            Assert.Equal(1.0, m.CachedBounds.Max.x);
            Assert.False(tree.IsValid);
        }

        [Fact]
        public void SetVertices_OnlyColors_ChangesTheTimestampButNotTheShape()
        {
            DMesh3 m = Triangle(true);
            var change = new SetVerticesMeshChange() { OldColors = new DVector<float>(m.ColorsBuffer), NewColors = new DVector<float>(m.ColorsBuffer) };
            change.NewColors[0] = 0.5f;
            int all = m.Timestamp, shape = m.ShapeTimestamp;
            change.Apply(m);
            Assert.Equal(0.5f, m.GetVertexColor(0).x);
            Assert.NotEqual(all, m.Timestamp);
            all = m.Timestamp;
            change.Revert(m);
            Assert.Equal(1f, m.GetVertexColor(0).x);
            Assert.NotEqual(all, m.Timestamp);
            Assert.Equal(shape, m.ShapeTimestamp);
        }

        [Fact]
        public void ModifyVertices_VertexAppendedAgainAfterApply_RevertsToTheInitialState()
        {
            DMesh3 m = Grid(3);
            string before = Contents(m);
            var change = new ModifyVerticesMeshChange(m);
            for (int round = 1; round <= 3; ++round) {
                foreach (int v in new[] { 4, 0 }) {
                    int i = change.AppendNewVertex(m, v);
                    change.NewPositions[i] = new Vector3d(-round, v, 1);
                    change.NewNormals[i] = new Vector3f(round, 0, 0);
                    change.NewColors[i] = new Vector3f(0, round, 0);
                    change.NewUVs[i] = new Vector2f(round, round);
                }
                change.Apply(m);
            }
            Assert.Equal(new Vector3d(-3, 4, 1), m.GetVertex(4));
            string after = Contents(m);
            change.Revert(m);
            Assert.Equal(before, Contents(m));
            change.Apply(m);
            Assert.Equal(after, Contents(m));
        }

        [Fact]
        public void AddTriangles_Revert_KeepsVerticesThatWereNotAdded()
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY);
            string before = Contents(m);
            int t = m.AppendTriangle(0, 1, 2);
            string after = Contents(m);
            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, null, new[] { t });
            for (int round = 0; round < 2; ++round) {
                change.Revert(m);
                Assert.Equal(before, Contents(m));
                change.Apply(m);
                Assert.Equal(after, Contents(m));
            }
        }

        [Fact]
        public void AddTriangles_RevertAndApply_RestoreBothStates()
        {
            DMesh3 m = Grid(3);
            string before = Contents(m);
            int d = m.AppendVertex(new NewVertexInfo(new Vector3d(3, 0, 0), Vector3f.AxisX, Vector3f.AxisY, Vector2f.One));
            int unused = m.AppendVertex(new Vector3d(5, 5, 0));
            int t = m.AppendTriangle(2, d, 5, 77);
            string after = Contents(m);
            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { d, unused, d }, new[] { t, t });
            IEnumerable<int> reported = null;
            change.OnRevertF = (v, tris) => reported = v.ToArray();
            for (int round = 0; round < 2; ++round) {
                change.Revert(m);
                Assert.Equal(before, Contents(m));
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                change.Apply(m);
                Assert.Equal(after, Contents(m));
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            }
            Assert.Equal(new[] { d, unused }, reported);
        }

        [Fact]
        public void AddTriangles_Revert_KeepsAnAddedVertexThatALaterTriangleUses()
        {
            DMesh3 m = Triangle();
            int d = m.AppendVertex(new Vector3d(1, 1, 0));
            int t = m.AppendTriangle(1, d, 2);
            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { d }, new[] { t });
            int e = m.AppendVertex(new Vector3d(2, 1, 0));
            int later = m.AppendTriangle(1, e, d);
            change.Revert(m);
            Assert.True(m.IsVertex(d));
            Assert.True(m.IsTriangle(later));
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AddTriangles_Revert_AnAddedVertexThatIsAlreadyGone(bool withALaterTriangle)
        {
            DMesh3 m = Triangle();
            int d = m.AppendVertex(new Vector3d(1, 1, 0)), e = m.AppendVertex(new Vector3d(2, 1, 0));
            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { 0, 1, 2, d, e }, new[] { 0 });
            if (withALaterTriangle)
                m.RemoveTriangle(m.AppendTriangle(1, 0, d));        // (removes d, too)
            else
                m.RemoveVertex(d);
            Assert.False(m.IsVertex(d));
            bool reported = false;
            change.OnRevertF = (v, t) => reported = true;
            change.Revert(m);
            Assert.True(reported);
            Assert.Equal((0, 0), (m.VertexCount, m.TriangleCount));
        }

        // new vertices get the ids they got when the triangles were removed one by one with their vertices
        [Fact]
        public void AddTriangles_Revert_FreesTheIdsInTheOrderOfTheTriangles()
        {
            var rand = new Random(3898);
            for (int k = 0; k < 60; ++k) {
                DMesh3 a = Grid(4);
                int[] added = Enumerable.Range(0, a.MaxTriangleID).Where(_ => rand.Next(3) > 0).OrderBy(_ => rand.Next()).ToArray();
                int[] vertices = a.VertexIndices().Where(v => a.VtxTrianglesItr(v).All(t => added.Contains(t))).OrderBy(_ => rand.Next()).ToArray();
                var b = new DMesh3(a);
                var change = new AddTrianglesMeshChange();
                change.InitializeFromExisting(a, vertices, added);
                change.Revert(a);
                foreach (int t in added)
                    Assert.Equal(MeshResult.Ok, b.RemoveTriangle(t, true));
                Assert.Equal(Contents(b), Contents(a));
                for (int i = 0; i <= vertices.Length; ++i)
                    Assert.Equal(b.AppendVertex(Vector3d.Zero), a.AppendVertex(Vector3d.Zero));
            }
        }

        [Fact]
        public void RemoveTriangles_RandomSets_WithRepeatedIds_RestoreBothStates()
        {
            var rand = new Random(3898);
            for (int k = 0; k < 40; ++k) {
                DMesh3 a = Grid(5), b = Grid(5);
                string before = Contents(a);
                int[] ids = Enumerable.Range(0, 1 + rand.Next(25)).Select(_ => rand.Next(a.MaxTriangleID)).ToArray();
                var fromExisting = new RemoveTrianglesMeshChange();
                fromExisting.InitializeFromExisting(a, ids.Select(x => x));
                Assert.Equal(before, Contents(a));
                fromExisting.Apply(a);
                var fromApply = new RemoveTrianglesMeshChange();
                fromApply.InitializeFromApply(b, ids);
                string after = Contents(a);
                Assert.Equal(32 - ids.Distinct().Count(), a.TriangleCount);
                Assert.Equal(after, Contents(b));
                fromExisting.Revert(a);
                fromApply.Revert(b);
                Assert.Equal(before, Contents(a));
                Assert.Equal(before, Contents(b));
                Assert.True(a.CheckValidity(true, FailMode.ReturnOnly));
                fromExisting.Apply(a);
                fromApply.Apply(b);
                Assert.Equal(after, Contents(a));
                Assert.Equal(after, Contents(b));
            }
        }

        [Fact]
        public void IteratorOfTheMesh_RemovesEveryTriangleAtTheVertex()
        {
            for (int v = 0; v < 16; ++v) {
                DMesh3 a = Grid(4), b = Grid(4), c = Grid(4);
                int[] at = a.VtxTrianglesItr(v).ToArray();
                new RemoveTrianglesMeshChange().InitializeFromApply(a, a.VtxTrianglesItr(v));
                Assert.True(new MeshEditor(b).RemoveTriangles(b.VtxTrianglesItr(v), true));
                Assert.True(new MeshEditor(c).RemoveTriangles(at.ToList() as IEnumerable<int>, true));
                Assert.Equal(18 - at.Length, a.TriangleCount);
                Assert.Equal(Contents(c), Contents(a));
                Assert.Equal(Contents(c), Contents(b));
            }
        }

        [Fact]
        public void ReusedRecord_KeepsNothingOfTheEarlierMesh()
        {
            var remove = new RemoveTrianglesMeshChange();
            remove.InitializeFromApply(Grid(3), new[] { 0, 1 });
            var add = new AddTrianglesMeshChange();
            add.InitializeFromExisting(Grid(3), new[] { 4, 1, 0 }, new[] { 0 });

            var plain = new DMesh3(false);
            plain.AppendVertex(Vector3d.Zero); plain.AppendVertex(Vector3d.AxisX); plain.AppendVertex(Vector3d.AxisY);
            plain.AppendTriangle(0, 1, 2);
            var other = new DMesh3(plain);
            remove.InitializeFromApply(plain, new[] { 0 });
            add.InitializeFromExisting(other, new[] { 0, 1, 2 }, new[] { 0 });
            add.Revert(other);
            foreach (DMesh3 m in new[] { plain, other }) {
                Assert.Equal(0, m.VertexCount);
                m.EnableVertexNormals(Vector3f.AxisZ); m.EnableVertexColors(Vector3f.One); m.EnableVertexUVs(Vector2f.Zero);
            }
            remove.Revert(plain);
            add.Apply(other);
            foreach (DMesh3 m in new[] { plain, other }) {
                Assert.Equal(1, m.TriangleCount);
                // the defaults of AppendVertex for a vertex without attributes
                for (int v = 0; v < 3; ++v) {
                    Assert.Equal(Vector3f.AxisY, m.GetVertexNormal(v));
                    Assert.Equal(Vector3f.One, m.GetVertexColor(v));
                    Assert.Equal(Vector2f.Zero, m.GetVertexUV(v));
                }
            }
        }
    }
}
