using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshInsertPolygon retriangulates the triangles near the rings: what it keeps, where it refuses, and what it
    // leaves unchanged
    public class MeshInsertPolygonCdtTests
    {
        static Vector2d[] Ring(params double[] xy) =>
            Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();

        static DMesh3 Grid(double side, int verticesPerSide) =>
            new GriddedRectGenerator { Width = (float)side, Height = (float)side, EdgeVertices = verticesPerSide,
                IndicesMap = new Index2i(1, 2) }.Generate().MakeDMesh();

        static MeshInsertPolygon Insertion(DMesh3 mesh, Vector2d[] outer, params Vector2d[][] holes)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            foreach (var hole in holes)
                polygon.AddHole(new Polygon2d(hole), false, false);
            return new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
        }

        static double Area(DMesh3 mesh, IEnumerable<int> triangles) => triangles.Sum(t => mesh.GetTriArea(t));

        static string State(DMesh3 mesh) => string.Join(";",
            mesh.VertexIndices().Select(v => v + ":" + mesh.GetVertex(v).ToString("R"))
            .Concat(mesh.TriangleIndices().Select(t => t + ":" + mesh.GetTriangle(t))));

        static void AssertLoopsAreEdges(MeshInsertPolygon insert)
        {
            foreach (var ring in new[] { insert.OuterInsert }.Concat(insert.HoleInserts)) {
                foreach (EdgeLoop loop in ring.Loops) {
                    for (int i = 0; i < loop.VertexCount; ++i)
                        Assert.Equal(loop.Edges[i], insert.Mesh.FindEdge(loop.Vertices[i], loop.Vertices[(i + 1) % loop.VertexCount]));
                }
            }
        }

        // a corner on a mesh edge close to a mesh vertex was poked into the triangle, and Insert() returned false
        [Fact]
        public void CornerOnAnEdgeCloseToAVertex_IsCut()
        {
            DMesh3 mesh = Grid(10, 2);
            var insert = Insertion(mesh, Ring(-4.95, -4.95, 3, -2, 1, 3));
            Assert.True(insert.Insert());
            Assert.Equal(22.825, Area(mesh, insert.InteriorTriangles), 9);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertLoopsAreEdges(insert);
        }

        // heights, normals, colours, UVs and groups of the new vertices and triangles come from the mesh
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void NewVerticesAndTriangles_TakeWhatTheMeshHasThere(bool simplify)
        {
            DMesh3 mesh = Grid(10, 5);
            mesh.EnableVertexNormals(Vector3f.AxisZ);
            mesh.EnableVertexColors(Vector3f.Zero);
            mesh.EnableVertexUVs(Vector2f.Zero);
            mesh.EnableTriangleGroups();
            double Height(Vector2d p) => 0.3 * p.x - 0.2 * p.y + 1;
            foreach (int v in mesh.VertexIndices().ToList()) {
                Vector2d p = mesh.GetVertex(v).xy;
                mesh.SetVertex(v, new Vector3d(p.x, p.y, Height(p)));
                mesh.SetVertexUV(v, new Vector2f((float)p.x / 10, (float)p.y / 10));
                mesh.SetVertexColor(v, new Vector3f((float)(p.x + 5) / 10, (float)(p.y + 5) / 10, 0));
                mesh.SetVertexNormal(v, Vector3f.AxisZ);
            }
            int Side(int t) => mesh.GetTriCentroid(t).x < 0 ? 1 : 2;
            foreach (int t in mesh.TriangleIndices().ToList())
                mesh.SetTriangleGroup(t, Side(t));
            int before = mesh.VertexCount;

            var insert = Insertion(mesh, Ring(-3.3, -3.1, 3.2, -2.9, 0.1, 3.7), Ring(-0.9, -0.8, 1.1, -0.7, 0.2, 0.9));
            insert.SimplifyInsertion = simplify;
            Assert.True(insert.Insert());

            Assert.True(mesh.VertexCount > before);
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                Assert.Equal(Height(p.xy), p.z, 9);
                Assert.Equal(p.x / 10, mesh.GetVertexUV(v).x, 1e-6);
                Assert.Equal((p.y + 5) / 10, mesh.GetVertexColor(v).y, 1e-6);
                Assert.Equal(1, mesh.GetVertexNormal(v).z, 5);
            }
            // no triangle crosses x = 0, where the grid has edges; the tidy-up can collapse one of them
            if (simplify)
                return;
            foreach (int t in mesh.TriangleIndices())
                Assert.Equal(Side(t), mesh.GetTriangleGroup(t));
        }

        // a whole side of the ring on the border of the mesh: Simplify() asked for the second triangle of a border edge
        [Theory]
        [InlineData(true, -5, 5)]
        [InlineData(false, -5, 5)]
        [InlineData(true, -2.3, 1.7)]
        public void RingSideOnTheMeshBorder_IsCut(bool simplify, double x0, double x1)
        {
            DMesh3 mesh = Grid(10, 6);
            var insert = Insertion(mesh, Ring(x0, -5, x1, -5, x1, 1.3, x0, 1.3));
            insert.SimplifyInsertion = simplify;
            Assert.True(insert.Insert());
            Assert.Equal((x1 - x0) * 6.3, Area(mesh, insert.InteriorTriangles), 5);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertLoopsAreEdges(insert);
        }

        [Fact]
        public void TrianglesAwayFromTheRings_KeepTheirIds()
        {
            DMesh3 mesh = Grid(10, 21);
            var before = mesh.TriangleIndices().ToDictionary(t => t, t => mesh.GetTriangle(t));
            var insert = Insertion(mesh, Ring(1.1, 1.2, 2.3, 1.4, 1.7, 2.6));
            Assert.True(insert.Insert());
            foreach (var pair in before.Where(p => mesh.GetVertex(p.Value.a).x < 0))
                Assert.Equal(pair.Value, mesh.GetTriangle(pair.Key));
        }

        public static IEnumerable<object[]> RefusedWithoutAChange()
        {
            yield return new object[] { "off the mesh", new double[] { 0, 0, 8, 0, 0, 3 } };
            yield return new object[] { "through an opening", new double[] { -3, -1, 3, -0.8, 0.5, 3 } };
            yield return new object[] { "inside an opening", new double[] { -0.3, -0.2, 0.3, -0.1, 0, 0.3 } };
            yield return new object[] { "not a number", new double[] { 0, 0, double.NaN, 0, 0, 3 } };
        }

        [Theory]
        [MemberData(nameof(RefusedWithoutAChange))]
        public void RingThatLeavesTheMesh_ReturnsFalse_AndTheMeshIsUnchanged(string name, double[] ring)
        {
            DMesh3 mesh = Grid(10, 11);
            foreach (int t in mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).xy.Length < 1.5).ToList())
                mesh.RemoveTriangle(t);
            string before = State(mesh);
            Assert.False(Insertion(mesh, Ring(ring)).Insert(), name);
            Assert.Equal(before, State(mesh));
        }

        // a triangle folded back over its neighbor
        [Fact]
        public void FoldedMesh_ReturnsFalse_AndTheMeshIsUnchanged()
        {
            DMesh3 mesh = Grid(10, 3);
            int middle = mesh.VertexIndices().Single(v => mesh.GetVertex(v).xy.Length < 1e-9);
            mesh.SetVertex(middle, new Vector3d(7, 1, 0));
            string before = State(mesh);
            Assert.False(Insertion(mesh, Ring(-3, -3, 3, -2, 0, 3)).Insert());
            Assert.Equal(before, State(mesh));
        }

        // a triangle without area in the mesh, with a ring beside it
        [Fact]
        public void TriangleWithoutArea_NearTheRing_LeavesNoCrack()
        {
            var mesh = new DMesh3();
            foreach (Vector2d p in Ring(0, 0, 4, 0, 2, 0, 2, 3, 2, -3))
                mesh.AppendVertex(new Vector3d(p.x, p.y, 0));
            mesh.AppendTriangle(0, 1, 3);
            mesh.AppendTriangle(1, 0, 2);
            mesh.AppendTriangle(0, 4, 2);
            mesh.AppendTriangle(2, 4, 1);
            double area = Area(mesh, mesh.TriangleIndices());
            var insert = Insertion(mesh, Ring(1.5, 0.5, 2.5, 0.5, 2, 1.5));
            Assert.True(insert.Insert());
            Assert.Equal(0.5, Area(mesh, insert.InteriorTriangles), 9);
            Assert.Equal(area, Area(mesh, mesh.TriangleIndices()), 9);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void OutlineWithoutArea_Succeeds_WithNothingSelected()
        {
            DMesh3 mesh = Grid(10, 3);
            var insert = Insertion(mesh, Ring(-3, -3, 1, 1, 3, 3, 0, 0));
            Assert.True(insert.Insert());
            Assert.Equal(0, Area(mesh, insert.InteriorTriangles), 9);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        // triangles can run across a hole in a line: that is no wrong result
        [Fact]
        public void HoleInALine_AcrossTriangles_LeavesTheWholePolygon()
        {
            var outer = Ring(2.7284653864597286, 1.0391367855881355, -2.4270222851072147, 1.8854236381078928,
                -1.0694519713191524, -3.6763221166544797);
            DMesh3 mesh = Grid(10, 7);
            var insert = Insertion(mesh, outer, Ring(-0.7949172816215629, -0.9948656968748503, -1.1930607532898, -0.9563718536273427,
                -2.2091491891233255, -0.8581330232612556));
            Assert.True(insert.Insert());
            Assert.Equal(Math.Abs(new Polygon2d(outer).SignedArea), Area(mesh, insert.InteriorTriangles), 9);
        }

        // two spikes from one point in different directions: not in a line, and no area
        [Fact]
        public void HoleOfSpikes_LeavesTheWholePolygon()
        {
            DMesh3 mesh = Grid(10, 3);
            var insert = Insertion(mesh, Ring(-4, -4, 4, -4, 4, 4, -4, 4), Ring(0.3, 0.2, 2.1, 0.7, 0.3, 0.2, 0.9, 2.3));
            Assert.True(insert.Insert());
            Assert.Equal(64, Area(mesh, insert.InteriorTriangles), 9);
            Assert.Empty(insert.HoleInserts[0].Loops);
        }

        // a ring of one point has no segment to cut: its corner still has to lie on the mesh
        [Fact]
        public void HoleOfOnePointOffTheMesh_ReturnsFalse()
        {
            Assert.False(Insertion(Grid(10, 3), Ring(-4, -4, 4, -4, 4, 4, -4, 4), Ring(20, 20, 20, 20, 20, 20)).Insert());
        }

        // another sheet ends on an edge between a triangle near the ring and one away from it: splitting that edge for
        // the one side would leave a crack
        [Fact]
        public void VertexOnAnEdgeToAnUntouchedTriangle_ReturnsFalse_AndTheMeshIsUnchanged()
        {
            var mesh = new DMesh3();
            foreach (Vector2d p in Ring(0, 0, 4, 0, 12, -4, 2, 10, 2, 0, 12, 0.5, 12, 1.5))
                mesh.AppendVertex(new Vector3d(p.x, p.y, 0));
            mesh.AppendTriangle(0, 2, 1);
            mesh.AppendTriangle(1, 3, 0);
            mesh.AppendTriangle(4, 5, 6);
            string before = State(mesh);
            // (one ring in the triangle below the edge, one in the other sheet, so that both are retriangulated)
            Assert.False(Insertion(mesh, Ring(9, -2.7, 9.5, -2.9, 9.2, -2.6), Ring(10, 0.6, 10.5, 0.65, 10.2, 0.8)).Insert());
            Assert.Equal(before, State(mesh));
        }

        // slivers along a ring go with their side of it: the selected triangles end only at inserted edges
        [Fact]
        public void SelectionEndsAtTheInsertedEdges()
        {
            DMesh3 mesh = Grid(10, 3);
            var insert = Insertion(mesh, Ring(0.001, 0, -1.5486491497366917, 1.0332343899799667, -1.3930550201298675, 1.3155057263478651,
                0, 3.8427187129122755));
            Assert.True(insert.Insert());
            var selected = new HashSet<int>(insert.InteriorTriangles);
            foreach (int e in mesh.EdgeIndices()) {
                Index2i t = mesh.GetEdgeT(e);
                if (t.b != DMesh3.InvalidID && selected.Contains(t.a) != selected.Contains(t.b))
                    Assert.Contains(e, insert.InsertedPolygonEdges);
            }
        }

        // another part of the mesh in the box of a slanted segment, but away from the ring, is not looked at
        [Fact]
        public void TriangleInTheBoxOfASegment_ButAwayFromIt_DoesNotMatter()
        {
            DMesh3 mesh = Grid(10, 3);
            int a = mesh.AppendVertex(new Vector3d(2.5, 1.4, 0)), b = mesh.AppendVertex(new Vector3d(2.7, 1.4, 0)),
                c = mesh.AppendVertex(new Vector3d(2.6, 1.6, 0));
            int apart = mesh.AppendTriangle(a, b, c);
            var insert = Insertion(mesh, Ring(-3, -3, 3, -2, 0, 3));
            Assert.True(insert.Insert());
            Assert.Equal(new Index3i(a, b, c), mesh.GetTriangle(apart));
        }

        // a new vertex in a triangle with almost no area got the height NaN
        [Fact]
        public void TriangleWithAlmostNoArea_GivesNoNaN()
        {
            var mesh = new DMesh3();
            foreach (Vector2d p in Ring(0.6, -2.9, -2.5, 2.5, -2.19, 1.9600000000000004, -3.6500000000000004, -1.75,
                    1.7500000000000002, 1.35))
                mesh.AppendVertex(new Vector3d(p.x, p.y, 0));
            mesh.AppendTriangle(0, 1, 3);
            mesh.AppendTriangle(1, 0, 2);
            mesh.AppendTriangle(0, 4, 2);
            mesh.AppendTriangle(2, 4, 1);
            var insert = Insertion(mesh, Ring(-1.725, 1.1500000000000008, -2.96, 0.8000000000000007, -2.6500000000000004,
                0.2600000000000007));
            Assert.True(insert.Insert());
            Assert.All(mesh.VertexIndices(), v => Assert.Equal(0, mesh.GetVertex(v).z));
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        // a part that turns the other way, in an opening of the mesh: its new triangles turn its way too
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void PartThatTurnsTheOtherWay_StaysValid(bool simplify)
        {
            DMesh3 mesh = Grid(10, 21);
            foreach (int t in mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).xy.Length < 2.5).ToList())
                mesh.RemoveTriangle(t);
            DMesh3 island = Grid(2, 5);
            island.ReverseOrientation();
            MeshEditor.Append(mesh, island);
            mesh = new DMesh3(mesh, true);
            var insert = Insertion(mesh, Ring(-4, -4.1, 4.1, -4, 4, 4.1, -4.1, 4), Ring(0.1, 0.1, 0.35, 0.12, 0.2, 0.4));
            insert.SimplifyInsertion = simplify;
            Assert.True(insert.Insert());
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
        }

        // on a curved surface the tidy-up turned triangles over in x,y, so that they covered too much
        [Fact]
        public void CurvedSurface_IsNotTurnedOverByTheTidyUp()
        {
            DMesh3 mesh = Grid(10, 8);
            foreach (int v in mesh.VertexIndices().ToList()) {
                Vector3d p = mesh.GetVertex(v);
                mesh.SetVertex(v, new Vector3d(p.x, p.y, 0.5 * Math.Sin(p.x)));
            }
            var insert = Insertion(mesh, Ring(1.8, 2.5, 2.1, 0.5, -2.4, 0.5));
            Assert.True(insert.Insert());
            double covered = insert.InteriorTriangles.Sum(t => {
                Index3i q = mesh.GetTriangle(t);
                Vector2d a = mesh.GetVertex(q.a).xy;
                return Math.Abs((mesh.GetVertex(q.b).xy - a).Cross(mesh.GetVertex(q.c).xy - a)) / 2;
            });
            Assert.Equal(4.5, covered, 9);
        }

        [Fact]
        public void HoleWoundTwice_ReturnsFalse()
        {
            var hole = Ring(-1, -1, 1, -1, 0, 1);
            Assert.False(Insertion(Grid(10, 3), Ring(-4, -4, 4, -4, 4, 4, -4, 4), hole.Concat(hole).ToArray()).Insert());
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Insert_AllSimilarities2D(string name)
        {
            Similarity s = Similarity.ByName(name);
            (DMesh3 mesh, MeshInsertPolygon insert, bool ok) Run(Func<Vector2d, Vector2d> move)
            {
                DMesh3 mesh = Grid(10, 6);
                foreach (int v in mesh.VertexIndices().ToList()) {
                    Vector2d p = move(mesh.GetVertex(v).xy);
                    mesh.SetVertex(v, new Vector3d(p.x, p.y, 0));
                }
                var insert = Insertion(mesh, Ring(-3.3, -3.1, 3.2, -2.9, 0.1, 3.7).Select(move).ToArray(),
                    Ring(-0.9, -0.8, 1.1, -0.7, 0.2, 0.9).Select(move).ToArray());
                return (mesh, insert, insert.Insert());
            }
            var plain = Run(p => p);
            var moved = Run(s.Apply2d);
            Assert.True(plain.ok && moved.ok, name);
            double area = Area(plain.mesh, plain.insert.InteriorTriangles);
            Assert.True(Math.Abs(Area(moved.mesh, moved.insert.InteriorTriangles) / (s.Scale * s.Scale) - area) <= 1e-7 + 100 * s.Resolution(8), name);
            Assert.True(moved.mesh.CheckValidity(false, FailMode.ReturnOnly), name);
            // a power of two gives the same mesh, bit for bit
            if (Math.Abs(Math.Log(s.Scale, 2) % 1) == 0 && s.Apply2d(Vector2d.Zero) == Vector2d.Zero && s.Apply2d(Vector2d.AxisX) == s.Scale * Vector2d.AxisX
                    && s.Apply2d(Vector2d.AxisY) == s.Scale * Vector2d.AxisY) {
                Assert.Equal(plain.mesh.VertexIndices().Select(v => plain.mesh.GetVertex(v).xy * s.Scale), moved.mesh.VertexIndices().Select(v => moved.mesh.GetVertex(v).xy));
                Assert.Equal(plain.mesh.TriangleIndices().Select(t => plain.mesh.GetTriangle(t)), moved.mesh.TriangleIndices().Select(t => moved.mesh.GetTriangle(t)));
            }
        }
    }
}
