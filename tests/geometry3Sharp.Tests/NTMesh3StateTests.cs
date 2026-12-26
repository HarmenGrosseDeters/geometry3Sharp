using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> NTMesh3: copies, attributes, groups, bowtie vertices, edge split with coincident triangles (#3898, package 10) </summary>
    public class NTMesh3StateTests
    {
        static NTMesh3 Triangle(bool normals = true, bool colors = false)
        {
            var m = new NTMesh3(normals, colors);
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY);
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        static NTMesh3 Tetrahedron()
        {
            var m = new NTMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY); m.AppendVertex(Vector3d.AxisZ);
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(0, 3, 2); m.AppendTriangle(1, 2, 3);
            return m;
        }

        // random triangles on few vertices: many edges with three and more triangles, some triangles twice
        static NTMesh3 RandomSoup(Random rand, int vertices, int triangles)
        {
            var m = new NTMesh3(true, true, true);
            for (int i = 0; i < vertices; ++i)
                m.AppendVertex(new Vector3d(rand.NextDouble(), rand.NextDouble(), rand.NextDouble()));
            while (m.TriangleCount < triangles) {
                int a = rand.Next(vertices), b = rand.Next(vertices), c = rand.Next(vertices);
                if (a != b && b != c && a != c)
                    m.AppendTriangle(a, b, c, m.TriangleCount);
            }
            return m;
        }

        // triangle sets at v that hang together over shared edges at v, from the triangles alone
        static int SetsAt(NTMesh3 m, int v)
        {
            List<int[]> left = m.TriangleIndices().Select(t => m.GetTriangle(t).array).Where(t => t.Contains(v)).Select(t => t.Where(x => x != v).ToArray()).ToList();
            int sets = 0;
            while (left.Count > 0) {
                ++sets;
                var reached = new HashSet<int>(left[0]);
                for (bool grown = true; grown;) {
                    List<int[]> next = left.Where(t => reached.Contains(t[0]) || reached.Contains(t[1])).ToList();
                    grown = next.Count > 0;
                    foreach (int[] t in next) { reached.Add(t[0]); reached.Add(t[1]); left.Remove(t); }
                }
            }
            return sets;
        }

        [Fact]
        public void Copy_IntoAUsedMesh_CachesFollow()
        {
            NTMesh3 m = Triangle();
            Assert.Equal(1.0, m.CachedBounds.Max.x);
            Assert.False(m.CachedIsClosed);
            NTMesh3 other = Tetrahedron();
            other.SetVertex(1, new Vector3d(7, 0, 0));
            int shape = m.ShapeTimestamp;
            m.Copy(other);
            Assert.Equal(7.0, m.CachedBounds.Max.x);
            Assert.True(m.CachedIsClosed);
            Assert.NotEqual(shape, m.ShapeTimestamp);
        }

        [Theory]
        [InlineData(0, 1)]
        [InlineData(7, 8)]
        [InlineData(-1, 0)]
        [InlineData(-5, 0)]
        public void EnableTriangleGroups_TheNextGroupIsUnused(int group, int next)
        {
            NTMesh3 m = Triangle();
            m.EnableTriangleGroups(group);
            Assert.Equal(group, m.GetTriangleGroup(0));
            Assert.Equal(next, m.MaxGroupID);
            Assert.Equal(next, m.AllocateTriangleGroup());

            var empty = new NTMesh3();
            empty.EnableTriangleGroups(group);
            Assert.Equal(0, empty.MaxGroupID);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void GetVertex_GivesTheAttributesTheMeshHas(bool normals, bool colors)
        {
            NTMesh3 m = Triangle(normals, colors);
            m.SetVertexNormal(1, Vector3f.AxisZ);
            m.SetVertexColor(1, Vector3f.AxisX);
            foreach (bool wantNormals in new[] { false, true }) {
                foreach (bool wantColors in new[] { false, true }) {
                    var info = new NewVertexInfo();
                    Assert.True(m.GetVertex(1, ref info, wantNormals, wantColors, true));
                    Assert.Equal(Vector3d.AxisX, info.v);
                    Assert.Equal(normals && wantNormals, info.bHaveN);
                    Assert.Equal(colors && wantColors, info.bHaveC);
                    Assert.False(info.bHaveUV);
                    if (info.bHaveN) Assert.Equal(Vector3f.AxisZ, info.n);
                    if (info.bHaveC) Assert.Equal(Vector3f.AxisX, info.c);
                }
            }
        }

        [Fact]
        public void EnableAndDiscard_ChangeTheTimestampButNotTheShape()
        {
            NTMesh3 m = Triangle(false, false);
            int shape = m.ShapeTimestamp;
            foreach (Action edit in new Action[] {
                () => m.EnableVertexNormals(Vector3f.AxisZ), () => m.EnableVertexColors(Vector3f.One), () => m.EnableTriangleGroups(3),
                () => m.DiscardVertexNormals(), () => m.DiscardVertexColors(), () => m.DiscardTriangleGroups() }) {
                int before = m.Timestamp;
                edit();
                Assert.NotEqual(before, m.Timestamp);
                before = m.Timestamp;
                edit();             // already there, or already gone
                Assert.Equal(before, m.Timestamp);
            }
            Assert.Equal(shape, m.ShapeTimestamp);
        }

        [Fact]
        public void GetBounds_WithoutVertices_IsEmpty()
        {
            Assert.Equal(AxisAlignedBox3d.Empty, new NTMesh3().GetBounds());
            Assert.Equal(AxisAlignedBox3d.Empty, new NTMesh3().CachedBounds);
            NTMesh3 m = Triangle();
            m.RemoveTriangle(0);
            Assert.Equal(0, m.VertexCount);
            Assert.Equal(AxisAlignedBox3d.Empty, m.CachedBounds);
        }

        [Fact]
        public void RemoveTriangle_TheFlagDecidesOnIsolatedVertices()
        {
            foreach (bool remove in new[] { false, true }) {
                NTMesh3 nt = Triangle();
                var m = new DMesh3();
                m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.AxisX); m.AppendVertex(Vector3d.AxisY);
                m.AppendTriangle(0, 1, 2);
                Assert.Equal(MeshResult.Ok, nt.RemoveTriangle(0, remove));
                Assert.Equal(MeshResult.Ok, m.RemoveTriangle(0, remove));
                Assert.Equal(remove ? 0 : 3, nt.VertexCount);
                Assert.Equal(remove ? 0 : 3, m.VertexCount);
            }
        }

        [Fact]
        public void IsBowtieVertex_TwoTetrahedraAtAVertexOrAFace()
        {
            NTMesh3 atVertex = Tetrahedron();
            atVertex.AppendVertex(-Vector3d.AxisX); atVertex.AppendVertex(-Vector3d.AxisY); atVertex.AppendVertex(-Vector3d.AxisZ);
            atVertex.AppendTriangle(0, 4, 5); atVertex.AppendTriangle(0, 6, 4); atVertex.AppendTriangle(0, 5, 6); atVertex.AppendTriangle(4, 6, 5);
            foreach (int v in atVertex.VertexIndices())
                Assert.Equal(v == 0, atVertex.IsBowtieVertex(v));

            NTMesh3 atFace = Tetrahedron();
            atFace.AppendVertex(-Vector3d.AxisZ);
            atFace.AppendTriangle(0, 4, 1); atFace.AppendTriangle(0, 2, 4); atFace.AppendTriangle(1, 4, 2);
            foreach (int v in atFace.VertexIndices())
                Assert.False(atFace.IsBowtieVertex(v));

            var single = new NTMesh3();
            Assert.False(single.IsBowtieVertex(single.AppendVertex(Vector3d.Zero)));
            Assert.ThrowsAny<Exception>(() => single.IsBowtieVertex(1));
        }

        [Fact]
        public void IsBowtieVertex_RandomSoups_MatchesTheTriangleSets()
        {
            var rand = new Random(3898);
            int bowties = 0, others = 0;
            for (int k = 0; k < 60; ++k) {
                NTMesh3 m = RandomSoup(rand, 9, 3 + k % 15);
                foreach (int v in m.VertexIndices()) {
                    bool expected = SetsAt(m, v) > 1;
                    if (expected) ++bowties; else ++others;
                    Assert.Equal(expected, m.IsBowtieVertex(v));
                }
            }
            Assert.True(bowties > 100 && others > 100, bowties + " " + others);
        }

        [Fact]
        public void SplitEdge_CoincidentTriangles_ShareTheNewEdge()
        {
            foreach (var second in new[] { new Index3i(1, 0, 2), new Index3i(0, 1, 2) }) {
                NTMesh3 m = Triangle();
                m.AppendTriangle(second);
                Assert.Equal(MeshResult.Ok, m.SplitEdge(0, 1, out NTMesh3.EdgeSplitInfo split));
                Assert.True(m.CheckValidity(FailMode.ReturnOnly));
                Assert.Equal(4, m.TriangleCount);
                Assert.Equal(5, m.EdgeCount);
                int inner = Assert.Single(split.NewEdges);
                Assert.Equal(4, m.EdgeTrianglesCount(inner));
                Index2i ev = m.GetEdgeV(inner);
                Assert.Equal(new Index2i(2, split.vNew), ev);
            }
        }

        [Fact]
        public void SplitEdge_RandomSoups_StayValidAndKeepAreaAndOrientation()
        {
            var rand = new Random(1);
            int coincident = 0;
            for (int k = 0; k < 40; ++k) {
                NTMesh3 m = RandomSoup(rand, 6, 5 + k % 20);
                for (int step = 0; step < 4; ++step) {
                    List<int> edges = m.EdgeIndices().ToList();
                    int e = edges[rand.Next(edges.Count)];
                    Index2i ev = m.GetEdgeV(e);
                    List<int> tris = m.EdgeTrianglesItr(e).ToList();
                    int[] opposite = tris.Select(t => IndexUtil.find_tri_other_vtx(ev.a, ev.b, m.GetTriangle(t))).ToArray();
                    if (opposite.Distinct().Count() < opposite.Length) ++coincident;
                    Dictionary<int, Vector3d> byGroup = AreaVectors(m);
                    Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out NTMesh3.EdgeSplitInfo split));
                    Assert.True(m.CheckValidity(FailMode.ReturnOnly));
                    Assert.Equal(opposite.Distinct().OrderBy(x => x), split.NewEdges.Select(x => { Index2i nv = m.GetEdgeV(x); return nv.a == split.vNew ? nv.b : nv.a; }).OrderBy(x => x));
                    Assert.Equal(tris.Count == 1, split.bIsBoundary);
                    // every triangle has its own group, and its two halves keep it
                    foreach (var pair in AreaVectors(m))
                        Assert.True((pair.Value - byGroup[pair.Key]).Length < 1e-12);
                }
            }
            Assert.True(coincident > 20, coincident.ToString());
        }

        static Dictionary<int, Vector3d> AreaVectors(NTMesh3 m)
        {
            var sum = new Dictionary<int, Vector3d>();
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                sum.TryGetValue(m.GetTriangleGroup(t), out Vector3d s);
                sum[m.GetTriangleGroup(t)] = s + (b - a).Cross(c - a);
            }
            return sum;
        }
    }

    /// <summary> DMesh3Builder: input that the documentation refuses (#3898, package 10) </summary>
    public class DMesh3BuilderInputTests
    {
        static DMesh3Builder WithTriangle()
        {
            var b = new DMesh3Builder();
            b.AppendNewMesh(true, false, false, false);
            for (int n = 0; n < 4; ++n)
                b.AppendVertex(n, n * n, 0);
            Assert.Equal(0, b.AppendTriangle(0, 1, 2));
            return b;
        }

        [Fact]
        public void AppendTriangle_MissingVertex_IsCountedAtEveryPlace()
        {
            foreach (int bad in new[] { -1, int.MinValue, 4, 100000, int.MaxValue }) {
                DMesh3Builder b = WithTriangle();
                int counted = 0;
                foreach (var t in new[] { new Index3i(bad, 0, 1), new Index3i(0, bad, 1), new Index3i(0, 1, bad) }) {
                    Assert.Equal(DMesh3.InvalidID, b.AppendTriangle(t.a, t.b, t.c));
                    Assert.Equal(++counted, b.RefusedTriangles);
                }
                Assert.Equal(DMesh3.InvalidID, b.AppendTriangle(bad, bad, 1));      // names a vertex twice: not counted
                Assert.Equal(counted, b.RefusedTriangles);
                Assert.Equal(1, b.Meshes[0].TriangleCount);
                Assert.Equal(1, b.AppendTriangle(1, 3, 2));
            }
        }

        [Fact]
        public void AssignMaterial_IndexOutOfRange_Throws()
        {
            var simple = new SimpleMeshBuilder();
            simple.AppendNewMesh(false, false, false, false);
            foreach (IMeshBuilder b in new IMeshBuilder[] { WithTriangle(), simple }) {
                int material = b.BuildMaterial(null);
                foreach (var pair in new[] { new Index2i(-2, 0), new Index2i(material + 1, 0), new Index2i(material, 1), new Index2i(material, -1) })
                    Assert.Throws<ArgumentOutOfRangeException>(() => b.AssignMaterial(pair.a, pair.b));
                b.AssignMaterial(material, 0);
                b.AssignMaterial(-1, 0);
            }
        }

        [Fact]
        public void Build_WrongCounts_ThrowTheDocumentedException()
        {
            Assert.Throws<NotSupportedException>(() => DMesh3Builder.Build<double, int, double>(new double[9], new[] { 0, 1, 2 }, new double[6]));
            Assert.Throws<NotSupportedException>(() => DMesh3Builder.Build<double, int, double>(new double[9], new[] { 0, 1, 2 }, null, new int[2]));
        }
    }
}
