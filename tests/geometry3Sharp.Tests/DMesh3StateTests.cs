using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> DMesh3: copies, time stamps, vertex frames and groups, compactness, CheckValidity on broken data (#3898, package 11) </summary>
    public class DMesh3StateTests
    {
        // n x n vertices with attributes that differ from each other, every triangle its own group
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

        static DMesh3 GridWithGaps(int n, int seed)
        {
            DMesh3 m = Grid(n);
            var rand = new Random(seed);
            for (int k = 0; k < n; ++k) {
                int v = rand.Next(m.MaxVertexID - 1);       // (the last vertex stays: MaxVertexID > VertexCount)
                if (m.IsVertex(v)) m.RemoveVertex(v);
            }
            return m;
        }

        // closed fan: vertex 0 in the middle, one triangle per group
        static DMesh3 Fan(params int[] groups)
        {
            var m = new DMesh3(false, false, false, true);
            m.AppendVertex(Vector3d.Zero);
            int n = groups.Length;
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), 0));
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(0, 1 + i, 1 + (i + 1) % n, groups[i]);
            return m;
        }

        // vertices and triangles by position in the id order, with attributes and groups
        static string Contents(DMesh3 m)
        {
            int[] place = new int[m.MaxVertexID];
            var s = new List<string>();
            foreach (int v in m.VertexIndices()) {
                place[v] = s.Count;
                s.Add(m.GetVertex(v) + " " + m.GetVertexNormal(v) + " " + m.GetVertexColor(v) + " " + m.GetVertexUV(v));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                s.Add(new Index3i(place[tv.a], place[tv.b], place[tv.c]) + " " + m.GetTriangleGroup(t));
            }
            return string.Join("\n", s);
        }

        // the three ways that replace the contents and append one by one
        static readonly Func<DMesh3, DMesh3, DMesh3.CompactInfo>[] Copies = {
            (to, from) => to.CompactCopy(from),
            (to, from) => to.Copy(from as IMesh, MeshHints.None),
        };

        [Fact]
        public void Copies_MapV_IsRightForEveryIdOfTheSource()
        {
            for (int seed = 0; seed < 5; ++seed) {
                foreach (var copy in Copies) {
                    DMesh3 from = GridWithGaps(6, seed), to = Grid(3);
                    Assert.False(from.IsCompact);
                    var map = (IndexMap)copy(to, from).MapV;
                    Assert.Equal(Contents(from), Contents(to));
                    Assert.True(to.IsCompact);
                    for (int v = 0; v < from.MaxVertexID; ++v) {
                        Assert.Equal(from.IsVertex(v), map.Contains(v));
                        if (from.IsVertex(v))
                            Assert.Equal(from.GetVertex(v), to.GetVertex(map[v]));
                        else
                            Assert.Equal(map.InvalidIndex, map[v]);
                    }
                    Assert.False(map.Contains(from.MaxVertexID));
                }
            }
        }

        [Fact]
        public void Copies_OfTheMeshItself_KeepTheContents()
        {
            foreach (var copy in Copies) {
                foreach (DMesh3 m in new[] { GridWithGaps(5, 1), Grid(3) }) {
                    string before = Contents(m);
                    copy(m, m);
                    Assert.Equal(before, Contents(m));
                    Assert.True(m.IsCompact);
                    Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                }
            }
        }

        [Fact]
        public void Copies_OfAMeshWithoutVertices_CachesFollow()
        {
            DMesh3 emptied = Grid(2);
            foreach (int t in emptied.TriangleIndices().ToArray())
                emptied.RemoveTriangle(t);
            Assert.False(emptied.IsCompact);
            foreach (DMesh3 empty in new[] { emptied, new DMesh3() }) {
                foreach (var copy in Copies) {
                    DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = 4 }.Generate().MakeDMesh();
                    var tree = new DMeshAABBTree3(m, true);
                    Assert.True(m.CachedIsClosed);
                    Assert.NotEqual(AxisAlignedBox3d.Empty, m.CachedBounds);
                    copy(m, empty);
                    Assert.Equal(0, m.VertexCount);
                    Assert.False(m.CachedIsClosed);
                    Assert.Equal(AxisAlignedBox3d.Empty, m.CachedBounds);
                    Assert.False(tree.IsValid);
                }
            }
        }

        [Fact]
        public void EnableAndDiscard_ChangeTheTimestampOnlyWhenTheyChangeTheMesh()
        {
            var m = new DMesh3(Grid(3), false, MeshComponents.None);
            m.DiscardTriangleGroups();
            var edits = new Action[] {
                () => m.EnableVertexNormals(Vector3f.AxisZ), () => m.EnableVertexColors(Vector3f.One), () => m.EnableVertexUVs(Vector2f.One), () => m.EnableTriangleGroups(3),
                () => m.DiscardVertexNormals(), () => m.DiscardVertexColors(), () => m.DiscardVertexUVs(), () => m.DiscardTriangleGroups() };
            int shape = m.ShapeTimestamp;
            for (int i = 0; i < edits.Length; ++i) {
                int before = m.Timestamp;
                edits[i]();
                Assert.NotEqual(before, m.Timestamp);
                before = m.Timestamp;
                edits[i]();         // already there, or already gone
                Assert.Equal(before, m.Timestamp);
            }
            Assert.Equal(shape, m.ShapeTimestamp);
        }

        [Fact]
        public void SharedRepairCache_SeesGroupsEnabledBetweenTwoRuns()
        {
            DMesh3 open = MeshOf(new Vector3d(0, 0, 0)), other = MeshOf(new Vector3d(0.5, 0.25, 0.25));
            open.RemoveTriangle(0);
            var cache = new SolidBooleanRepairCache();
            Run(open, other, cache);
            open.EnableTriangleGroups(5);
            string withCache = string.Join(" ", Run(open, other, cache)), fresh = string.Join(" ", Run(open, other, new SolidBooleanRepairCache()));
            Assert.Contains("5", fresh);
            Assert.Equal(fresh, withCache);
        }

        static DMesh3 MeshOf(Vector3d center)
        {
            return new TrivialBox3Generator() { Box = new Box3d(center, new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static int[] Run(DMesh3 a, DMesh3 b, SolidBooleanRepairCache cache)
        {
            var op = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = true, PreserveTriangleGroups = true, RepairOnRefusalCache = cache };
            Assert.True(op.Compute(), op.Status.ToString());
            return op.Result.TriangleIndices().Select(op.Result.GetTriangleGroup).Distinct().OrderBy(x => x).ToArray();
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GetVertexFrame_HasTheProjectedEdgeAsX(bool normalY)
        {
            var rand = new Random(3898);
            foreach (double scale in new[] { 1.0, Math.Pow(2, -20), Math.Pow(2, 20) }) {
                for (int k = 0; k < 50; ++k) {
                    DMesh3 m = Fan(0, 0, 0, 0, 0);
                    m.EnableVertexNormals(Vector3f.AxisZ);
                    foreach (int v in m.VertexIndices())
                        m.SetVertex(v, scale * (m.GetVertex(v) + 0.4 * new Vector3d(rand.NextDouble(), rand.NextDouble(), 5 * rand.NextDouble())));
                    Vector3d n = new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, 1).Normalized;
                    m.SetVertexNormal(0, (Vector3f)(3 * n));        // (the length of the normal does not matter)
                    Vector3d e = m.GetVertex(1) - m.GetVertex(0);
                    Vector3d x = (e - e.Dot(n) * n).Normalized, other = n.Cross(x);
                    Frame3f f = m.GetVertexFrame(0, normalY);
                    Assert.True((f.X - (Vector3f)x).Length < 1e-5f, f.X + " " + x);
                    Assert.True(((normalY ? f.Y : f.Z) - (Vector3f)n).Length < 1e-5f);
                    Assert.True(((normalY ? f.Z : f.Y) - (Vector3f)(normalY ? -other : other)).Length < 1e-5f);
                    Assert.Equal((Vector3f)m.GetVertex(0), f.Origin);
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void GetVertexFrame_Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = new Sphere3Generator_NormalizedCube() { EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshNormals.QuickCompute(a);
            DMesh3 b = Invariance.Transformed(a, s);
            foreach (int v in a.VertexIndices())
                b.SetVertexNormal(v, (Vector3f)s.ApplyDirection((Vector3d)a.GetVertexNormal(v)));
            double tolerance = 1e-5 + 32 * s.Resolution(1);
            foreach (int v in a.VertexIndices()) {
                Frame3f f = a.GetVertexFrame(v), g = b.GetVertexFrame(v);
                Assert.True((s.ApplyDirection((Vector3d)f.X) - (Vector3d)g.X).Length < tolerance);
                Assert.True((s.ApplyDirection((Vector3d)f.Y) - (Vector3d)g.Y).Length < tolerance);
                Assert.True((s.ApplyDirection((Vector3d)f.Z) - (Vector3d)g.Z).Length < tolerance);
                if (s.IsExact)
                    Assert.Equal((f.X, f.Y, f.Z), (g.X, g.Y, g.Z));
            }
        }

        [Theory]
        [InlineData(true, 7, 7, 7)]
        [InlineData(true, 1, 2, 1, 2)]
        [InlineData(true, 10, 11, 12)]
        [InlineData(true, 10, 11, 12, 13)]
        [InlineData(true, 10, 11, 12, 13, 13, 10, 12)]
        [InlineData(false, 10, 11, 12, 13, 14)]
        [InlineData(false, 0, 1, 2, 3, 4, 5, 6)]
        public void VertexGroups_InAFan(bool atMostFour, params int[] groups)
        {
            DMesh3 m = Fan(groups);
            int[] different = groups.Distinct().OrderBy(x => x).ToArray();
            Assert.Equal(atMostFour, m.GetVertexGroups(0, out Index4i found));
            int[] ids = Enumerable.Range(0, 4).Select(i => found[i]).Where(x => x != int.MaxValue).OrderBy(x => x).ToArray();
            Assert.Equal(Math.Min(4, different.Length), ids.Length);
            Assert.All(ids, x => Assert.Contains(x, different));
            Assert.Equal(different, m.GetAllVertexGroups(0).OrderBy(x => x));
            Assert.Equal(different.Length >= 3, m.IsGroupJunctionVertex(0));
            // a rim vertex has the groups of its two triangles
            Assert.True(m.GetVertexGroups(1, out found));
            Assert.False(m.IsGroupJunctionVertex(1));
        }

        // triangles that share only the vertex: every edge there has one triangle
        [Theory]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        public void VertexGroups_OfSeparateTriangles(int n)
        {
            var m = new DMesh3(false, false, false, true);
            m.AppendVertex(Vector3d.Zero);
            for (int i = 0; i < n; ++i) {
                int a = m.AppendVertex(new Vector3d(1, i, 0)), b = m.AppendVertex(new Vector3d(1, i + 0.5, 1));
                m.AppendTriangle(0, a, b, 20 + i);
            }
            Assert.Equal(n <= 4, m.GetVertexGroups(0, out Index4i found));
            Assert.Equal(Enumerable.Range(20, Math.Min(n, 4)), Enumerable.Range(0, 4).Select(i => found[i]).Where(x => x != int.MaxValue).OrderBy(x => x));
        }

        [Fact]
        public void GetEdge_OfAnInvalidId_IsMax()
        {
            DMesh3 m = Grid(3);
            int freed = m.FindEdge(0, 1);
            Assert.Equal(new Index4i(0, 1, 0, DMesh3.InvalidID), m.GetEdge(freed));
            m.RemoveTriangle(0);
            foreach (int e in new[] { freed, -1, m.MaxEdgeID, int.MaxValue })
                Assert.Equal(Index4i.Max, m.GetEdge(e));
        }

        [Fact]
        public void FindTriangle_FindsEveryPermutation_AndNothingWithARepeatedVertex()
        {
            DMesh3 m = Grid(3);
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                foreach (var p in new[] { v, new Index3i(v.b, v.c, v.a), new Index3i(v.c, v.a, v.b), new Index3i(v.b, v.a, v.c), new Index3i(v.a, v.c, v.b), new Index3i(v.c, v.b, v.a) })
                    Assert.Equal(t, m.FindTriangle(p.a, p.b, p.c));
                foreach (var p in new[] { new Index3i(v.a, v.b, v.a), new Index3i(v.a, v.b, v.b), new Index3i(v.a, v.a, v.b), new Index3i(v.a, v.a, v.a) })
                    Assert.Equal(DMesh3.InvalidID, m.FindTriangle(p.a, p.b, p.c));
            }
            Assert.Equal(DMesh3.InvalidID, m.FindTriangle(0, 1, 8));
        }

        [Theory]
        [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DiscardTriangle)]
        [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DuplicateAllVertices)]
        public void Builder_RefusesATriangleWithARepeatedVertex_InEveryOrderOfTheInput(DMesh3Builder.AddTriangleFailBehaviors duplicates)
        {
            foreach (bool first in new[] { true, false }) {
                var b = new DMesh3Builder() { DuplicateTriBehavior = duplicates };
                b.AppendNewMesh(false, false, false, false);
                b.AppendVertex(0, 0, 0); b.AppendVertex(1, 0, 0); b.AppendVertex(0, 1, 0);
                if (first) Assert.Equal(DMesh3.InvalidID, b.AppendTriangle(0, 1, 0));
                Assert.Equal(0, b.AppendTriangle(0, 1, 2));
                if (!first) Assert.Equal(DMesh3.InvalidID, b.AppendTriangle(0, 1, 0));
                Assert.Equal(1, b.Meshes[0].TriangleCount);
                Assert.Equal(3, b.Meshes[0].VertexCount);
                Assert.Equal(0, b.RefusedTriangles);
            }
        }

        [Fact]
        public void GetVtxNbrhood_AtABoundaryEdge_HasNoSecondSide()
        {
            DMesh3 m = Grid(2);
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e), et = m.GetEdgeT(e);
                foreach (int v in new[] { ev.a, ev.b }) {
                    int other = 77, opp1 = 77, opp2 = 77, t1 = 77, t2 = 77;
                    m.GetVtxNbrhood(e, v, ref other, ref opp1, ref opp2, ref t1, ref t2);
                    Assert.Equal(v == ev.a ? ev.b : ev.a, other);
                    Assert.Equal(et, new Index2i(t1, t2));
                    Assert.Equal(m.GetEdgeOpposingV(e), new Index2i(opp1, opp2));
                }
            }
        }

        [Fact]
        public void IsCompact_AfterAnInsertIntoAFreedId()
        {
            DMesh3 m = Grid(3);
            Index3i t = m.GetTriangle(1);
            m.RemoveTriangle(1, false);
            Assert.False(m.IsCompactT);
            Assert.Equal(MeshResult.Ok, m.InsertTriangle(1, t));
            Assert.True(m.IsCompactT);
            int v = m.AppendVertex(Vector3d.Zero), last = m.AppendVertex(Vector3d.One);
            m.RemoveVertex(v);
            Assert.False(m.IsCompactV);
            var info = new NewVertexInfo(Vector3d.AxisX);
            Assert.Equal(MeshResult.Ok, m.InsertVertex(v, ref info));
            Assert.True(m.IsCompactV);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            // the next id is a new one, and a freed id is used again
            Assert.Equal(last + 1, m.AppendVertex(Vector3d.One));
            m.RemoveVertex(v);
            Assert.False(m.IsCompactV);
            Assert.Equal(v, m.AppendVertex(Vector3d.One));
            Assert.True(m.IsCompactV);
        }

        [Fact]
        public void CompactMetric_IsBetweenZeroAndOne()
        {
            var m = new DMesh3();
            Assert.Equal(1.0, m.CompactMetric);
            int v = m.AppendVertex(Vector3d.Zero);
            m.AppendVertex(Vector3d.One);
            Assert.Equal(1.0, m.CompactMetric);
            m.RemoveVertex(v);
            Assert.Equal(0.75, m.CompactMetric);            // half of the vertex ids, no triangle ids
            DMesh3 g = Grid(3);
            Assert.Equal(1.0, g.CompactMetric);
            g.RemoveTriangle(0, false); g.RemoveTriangle(3, false);
            Assert.Equal(0.875, g.CompactMetric);           // 9 of 9 and 6 of 8
        }

        [Theory]
        [InlineData(false, 0, 0)]
        [InlineData(true, -1, 0)]
        [InlineData(true, 0, 1)]
        [InlineData(true, 6, 7)]
        public void Restore_KeepsTheNextFreeGroup(bool groups, int group, int next)
        {
            var m = new DMesh3(false, false, false, groups);
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY);
            m.AppendTriangle(0, 1, 2, group);
            Assert.Equal(next, m.MaxGroupID);
            using (var stream = new System.IO.MemoryStream()) {
                var writer = new System.IO.BinaryWriter(stream);
                gSerialization.Store(m, writer);
                writer.Flush();
                stream.Position = 0;
                var restored = new DMesh3();
                gSerialization.Restore(restored, new System.IO.BinaryReader(stream));
                Assert.Equal(1, restored.TriangleCount);
                Assert.Equal(next, restored.MaxGroupID);
            }
        }

        // every entry of the buffers replaced by every other small id, and by ids far outside
        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        public void CheckValidity_ReturnOnly_ReportsBrokenBuffersWithoutAnException(int n)
        {
            DMesh3 m = Grid(n);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            int[] ids = Enumerable.Range(-3, m.MaxEdgeID + 6).Concat(new[] { int.MinValue, int.MaxValue }).ToArray();
            foreach (DVector<int> buffer in new[] { m.TrianglesBuffer, m.EdgesBuffer, TriangleEdges(m) }) {
                for (int i = 0; i < buffer.Length; ++i) {
                    int old = buffer[i];
                    foreach (int id in ids) {
                        buffer[i] = id;
                        foreach (bool bowties in new[] { false, true })
                            Assert.True(m.CheckValidity(bowties, FailMode.ReturnOnly) == (id == old), i + ": " + old + " to " + id);
                    }
                    buffer[i] = old;
                }
            }
            for (int v = 0; v < m.MaxVertexID; ++v) {
                foreach (int id in ids) {
                    DMesh3 broken = Grid(n);
                    broken.VertexEdges.Insert(v, id);
                    Assert.False(broken.CheckValidity(true, FailMode.ReturnOnly), "vertex " + v + ", edge " + id);
                }
            }
        }

        [Fact]
        public void CheckValidity_ReturnOnly_SeveralBrokenIds()
        {
            var rand = new Random(3898);
            for (int k = 0; k < 3000; ++k) {
                DMesh3 m = Grid(2 + k % 2);
                var buffers = new[] { m.TrianglesBuffer, m.EdgesBuffer, TriangleEdges(m) };
                var before = buffers.Select(b => Enumerable.Range(0, b.Length).Select(i => b[i]).ToArray()).ToArray();
                bool listed = false;
                for (int j = 0; j < 4; ++j) {
                    int id = rand.Next(4) == 0 ? (rand.Next(2) == 0 ? 1000 : -5) : rand.Next(-2, m.MaxEdgeID + 2), k0 = rand.Next(4);
                    if (k0 == 3) {
                        m.VertexEdges.Insert(rand.Next(m.MaxVertexID), id);
                        listed = true;
                    } else {
                        buffers[k0][rand.Next(buffers[k0].Length)] = id;
                    }
                }
                bool changed = listed || Enumerable.Range(0, 3).Any(b => before[b].Where((x, i) => buffers[b][i] != x).Any());
                Assert.Equal(changed == false, m.CheckValidity(true, FailMode.ReturnOnly));
            }
        }

        [Fact]
        public void CheckValidity_ReturnOnly_ReportsBuffersThatAreTooShort()
        {
            var shorten = new Action<DMesh3, int>[] {
                (m, n) => m.VerticesBuffer.resize(m.VerticesBuffer.Length - 3 * n), (m, n) => m.TrianglesBuffer.resize(m.TrianglesBuffer.Length - 3 * n),
                (m, n) => m.EdgesBuffer.resize(m.EdgesBuffer.Length - 4 * n), (m, n) => TriangleEdges(m).resize(TriangleEdges(m).Length - 3 * n) };
            var counts = new Func<DMesh3, int>[] { m => m.MaxVertexID, m => m.MaxTriangleID, m => m.MaxEdgeID, m => m.MaxTriangleID };
            for (int i = 0; i < shorten.Length; ++i) {
                foreach (int size in new[] { 3, 60 }) {     // (60: more than one block)
                    foreach (bool all in new[] { false, true }) {
                        var m = new DMesh3(false);
                        for (int k = 0; k < size * size; ++k)
                            m.AppendVertex(new Vector3d(k % size, k / size, 0));
                        for (int k = 0; k < size * (size - 1); ++k) {
                            if (k % size == size - 1) continue;
                            m.AppendTriangle(k, k + 1, k + size);
                            m.AppendTriangle(k + 1, k + size + 1, k + size);
                        }
                        Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                        shorten[i](m, all ? counts[i](m) : 1);
                        Assert.False(m.CheckValidity(true, FailMode.ReturnOnly), i + " " + size + " " + all);
                    }
                }
            }
        }

        static DVector<int> TriangleEdges(DMesh3 m)
        {
            return (DVector<int>)typeof(DMesh3).GetField("triangle_edges", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).GetValue(m);
        }

        [Fact]
        public void CheckValidity_Throw_AtAnEdgeThatDoesNotExist()
        {
            DMesh3 m = Grid(3);
            m.VertexEdges.Insert(4, 1000);
            Assert.Throws<Exception>(() => m.CheckValidity(true, FailMode.Throw));
        }
    }
}
