using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Mesh edits that returned Ok and left a broken mesh (MergeEdges at a flipped neighbour, SplitEdge and FlipEdge on a
    /// closed two-triangle piece, which MeshPlaneCut clips as a whole), and ConvexHull2 / ContMinBox2 with epsilon 0.
    /// </summary>
    public class MeshEditRefusalTests
    {
        static bool Valid(DMesh3 m) => m.CheckValidity(true, FailMode.ReturnOnly);

        static string Triangles(DMesh3 m) => string.Join(" ", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()));

        /// <summary>
        /// Two cracked sheets: the edge (p,q) of the first triangle coincides with the edge of the third, and the second
        /// triangle runs the same way as the third through the side edge that the merge would join at one end.
        /// swapEnds puts that side edge at the other end of the merged edge.
        /// </summary>
        static DMesh3 CrackWithFlippedNeighbour(Similarity sim, bool swapEnds, out int eKeep, out int eDiscard)
        {
            var m = new DMesh3();
            int V(double x, double y) => m.AppendVertex(sim.Apply(new Vector3d(x, y, 0)));
            int o = V(0, 1), p = V(0, 0), q = V(1, 0), p2 = V(0, 0), q2 = V(1, 0), left = V(-1, 0), right = V(1, -1);
            if (swapEnds) {
                // the mirrored strip: the side edges meet at the other end
                m.AppendTriangle(o, q, p);
                m.AppendTriangle(left, q2, o);
                m.AppendTriangle(right, q2, p2);
            } else {
                m.AppendTriangle(o, p, q);
                m.AppendTriangle(left, o, p2);
                m.AppendTriangle(right, q2, p2);
            }
            eKeep = m.FindEdge(p, q);
            eDiscard = m.FindEdge(p2, q2);
            return m;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MergeEdges_FlippedNeighbourAtAnEnd_IsRefused(bool swapEnds)
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = CrackWithFlippedNeighbour(sim, swapEnds, out int eKeep, out int eDiscard);
                Assert.True(Valid(m));
                string before = Triangles(m);
                Assert.Equal(MeshResult.Failed_SameOrientation, m.MergeEdges(eKeep, eDiscard, out _));
                Assert.Equal(before, Triangles(m));
                Assert.True(Valid(m), sim.Name);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MergeCoincidentEdges_FlippedNeighbour_KeepsTheMeshOriented(bool swapEnds)
        {
            DMesh3 m = CrackWithFlippedNeighbour(Similarity.Identity, swapEnds, out _, out _);
            new MergeCoincidentEdges(m).Apply();
            Assert.True(Valid(m));
        }

        [Fact]
        public void MeshAutoRepair_StillWeldsFlippedNeighbours()
        {
            // MeshAutoRepair re-orients after welding; without that weld it removes all of this input
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0.2), new Vector3d(1, 1, 0.2),
                                      new Vector3d(1, 1, 0.2), new Vector3d(0, 1, 0), new Vector3d(1, 2, 0.2) })
                m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 3, 4);
            m.AppendTriangle(4, 5, 2);

            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.Equal(8, repair.Mesh.TriangleCount);
            Assert.True(repair.Mesh.IsClosed());
            Assert.True(Valid(repair.Mesh));
        }

        static DMesh3 TwoTrianglePiece(Similarity sim, int[] order)
        {
            var corners = new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0) };
            var m = new DMesh3();
            for (int i = 0; i < 3; ++i)
                m.AppendVertex(sim.Apply(corners[i]));
            m.AppendTriangle(order[0], order[1], order[2]);
            m.AppendTriangle(order[0], order[2], order[1]);
            return m;
        }

        [Theory]
        [InlineData(0, 1, 2)]
        [InlineData(0, 2, 1)]
        [InlineData(1, 2, 0)]
        [InlineData(2, 1, 0)]
        public void TwoTrianglePiece_SplitAndFlipAreRefused(int a, int b, int c)
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = TwoTrianglePiece(sim, new[] { a, b, c });
                string before = Triangles(m);
                foreach (int eid in m.EdgeIndices().ToArray()) {
                    Assert.Equal(MeshResult.Failed_InvalidNeighbourhood, m.SplitEdge(eid, out _));
                    Assert.Equal(MeshResult.Failed_FlippedEdgeExists, m.FlipEdge(eid, out _));
                }
                Assert.Equal(3, m.VertexCount);
                Assert.Equal(before, Triangles(m));
                Assert.True(Valid(m), sim.Name);
            }
        }

        [Fact]
        public void Remesher_TwoTrianglePiece_StaysValid()
        {
            DMesh3 m = TwoTrianglePiece(Similarity.Identity, new[] { 0, 1, 2 });
            var r = new Remesher(m);
            r.SetTargetEdgeLength(1);
            for (int i = 0; i < 5; ++i)
                r.BasicRemeshPass();
            Assert.True(Valid(m));
        }

        /// <summary>
        /// A closed sphere (3458 vertices) and, beside it, a two-triangle piece with corners at (x0,3,0), (x1,3,0), (x2,4,0):
        /// area 1 per side, in group 100 and 101.
        /// </summary>
        static DMesh3 SphereAndPiece(Similarity sim, double x0, double x1, double x2, bool piece = true)
        {
            DMesh3 m = DegenerateFamilies.Sphere(25);
            m.EnableTriangleGroups();
            if (piece) {
                int a = m.AppendVertex(new Vector3d(x0, 3, 0)), b = m.AppendVertex(new Vector3d(x1, 3, 0)), c = m.AppendVertex(new Vector3d(x2, 4, 0));
                m.AppendTriangle(a, b, c, 100);
                m.AppendTriangle(a, c, b, 101);
            }
            foreach (int vid in m.VertexIndices().ToArray())
                m.SetVertex(vid, sim.Apply(m.GetVertex(vid)));
            return m;
        }

        static MeshPlaneCut CutAtX0(DMesh3 m, Similarity sim) =>
            new MeshPlaneCut(m, sim.Apply(Vector3d.Zero), sim.ApplyDirection(Vector3d.AxisX));

        static double Area(DMesh3 m, int group) => m.TriangleIndices().Where(t => m.GetTriangleGroup(t) == group).Sum(t => m.GetTriArea(t));

        [Theory]
        [InlineData(-1, 1, -0.5, 4, 2.0 / 3)]  // one corner beyond the plane: four corners stay
        [InlineData(-1, 1, 0.5, 2, 1.0 / 3)]   // two corners beyond: three stay
        [InlineData(1, -1, 0.5, 2, 1.0 / 3)]
        [InlineData(-1, 1, 0, 2, 0.5)]         // one corner on the plane
        public void PlaneCut_TwoTrianglePieceAcrossThePlane_IsClipped(double x0, double x1, double x2, int triangles, double kept)
        {
            DMesh3 identity = SphereAndPiece(Similarity.Identity, x0, x1, x2);
            Assert.True(CutAtX0(identity, Similarity.Identity).Cut());
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 alone = SphereAndPiece(sim, x0, x1, x2, false);
                MeshPlaneCut reference = CutAtX0(alone, sim);
                Assert.True(reference.Cut());

                DMesh3 m = SphereAndPiece(sim, x0, x1, x2);
                MeshPlaneCut cut = CutAtX0(m, sim);
                Assert.True(cut.Cut());
                Assert.True(Valid(m), sim.Name);
                if (sim.IsExact) {
                    // a power of two scales bit for bit
                    Assert.Equal(Triangles(identity), Triangles(m));
                    Assert.Equal(identity.VertexIndices().Select(i => sim.Apply(identity.GetVertex(i))), m.VertexIndices().Select(i => m.GetVertex(i)));
                }
                Assert.Equal(reference.CutLoops.Count, cut.CutLoops.Count);
                Assert.Equal(reference.CutLoops[0].VertexCount, cut.CutLoops[0].VertexCount);
                Assert.Empty(cut.CutSpans);
                Assert.Equal(alone.TriangleCount + triangles, m.TriangleCount);
                double scale = sim.Scale * sim.Scale;
                Assert.Equal(kept, Area(m, 100) / scale, 6);
                Assert.Equal(kept, Area(m, 101) / scale, 6);
                double slack = 64 * sim.Resolution(4);
                foreach (int vid in m.VertexIndices())
                    Assert.True(sim.Inverse(m.GetVertex(vid)).x <= slack, sim.Name);

                // the piece is closed as before, and only the sphere is left open along the cut
                Assert.All(m.EdgeIndices().Where(m.IsBoundaryEdge), e => Assert.True(sim.Inverse(m.GetVertex(m.GetEdgeV(e).a)).y < 2));
                Assert.True(cut.FillHoles());
                Assert.True(m.IsClosed());
                Assert.True(Valid(m), sim.Name);
            }
        }

        [Fact]
        public void PlaneCut_TwoTrianglePiece_AttributesAreInterpolated()
        {
            DMesh3 m = TwoTrianglePiece(Similarity.Identity, new[] { 0, 1, 2 });
            m.EnableVertexUVs(Vector2f.Zero);
            m.EnableVertexColors(Vector3f.Zero);
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.SetVertexUV(1, new Vector2f(8, 0));
            m.SetVertexColor(1, new Vector3f(1, 0, 0));
            m.SetVertexNormal(0, Vector3f.AxisZ);
            m.SetVertexNormal(1, Vector3f.AxisX);
            Assert.True(new MeshPlaneCut(m, new Vector3d(1, 0, 0), Vector3d.AxisX).Cut());
            Assert.True(Valid(m));
            int v = m.VertexIndices().Single(i => m.GetVertex(i).Distance(new Vector3d(1, 0, 0)) < 1e-9);
            Assert.Equal(new Vector2f(2, 0), m.GetVertexUV(v));
            Assert.Equal(new Vector3f(0.25f, 0, 0), m.GetVertexColor(v));
            Assert.True(m.GetVertexNormal(v).Distance(new Vector3f(1, 0, 3).Normalized) < 1e-6f);
        }

        [Fact]
        public void PlaneCut_TwoTrianglePiece_OutsideTheCutFaceSetIsKept()
        {
            foreach (bool selected in new[] { false, true }) {
                DMesh3 m = SphereAndPiece(Similarity.Identity, -1, 1, 0.5);
                var faces = new MeshFaceSelection(m);
                foreach (int tid in m.TriangleIndices())
                    if (m.GetTriangleGroup(tid) != 100 && m.GetTriangleGroup(tid) != 101)
                        faces.Select(tid);
                    else if (selected && m.GetTriangleGroup(tid) == 101)
                        faces.Select(tid);
                var cut = CutAtX0(m, Similarity.Identity);
                cut.CutFaceSet = faces;
                Assert.True(cut.Cut());
                Assert.True(Valid(m));
                Assert.Equal(selected ? 1.0 / 3 : 1.0, Area(m, 100), 6);
            }
        }

        [Fact]
        public void PlaneCut_TwoTrianglePieceOnOneSide_IsNotTouched()
        {
            DMesh3 kept = TwoTrianglePiece(Similarity.Identity, new[] { 0, 1, 2 });
            string before = Triangles(kept);
            Assert.True(new MeshPlaneCut(kept, new Vector3d(4, 0, 0), Vector3d.AxisX).Cut());
            Assert.Equal(before, Triangles(kept));
            Assert.Equal(3, kept.VertexCount);
            DMesh3 removed = TwoTrianglePiece(Similarity.Identity, new[] { 0, 1, 2 });
            Assert.True(new MeshPlaneCut(removed, new Vector3d(0, 0, 0), Vector3d.AxisX).Cut());
            Assert.Equal(0, removed.TriangleCount);
        }

        static readonly Vector2d[] Rectangle = {
            new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 2), new Vector2d(2, 1), new Vector2d(0, 2)
        };

        [Fact]
        public void EpsilonZero_HullAndMinimalBox_AreNotEmpty()
        {
            Box2d reference = new ContMinBox2(Rectangle, 0, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.Equal(8.0, reference.Area, 12);
            Assert.Equal(8.0, new Polygon2d(Rectangle).MinimalBoundingBox(0).Area, 12);
            Assert.Equal(2, new ConvexHull2(Rectangle, 0, QueryNumberType.QT_DOUBLE).Dimension);
            foreach (double s in new[] { Math.Pow(2, -200), Math.Pow(2, -10), Math.Pow(2, 10), Math.Pow(2, 200) }) {
                Box2d box = new ContMinBox2(Rectangle.Select(p => s * p).ToArray(), 0, QueryNumberType.QT_DOUBLE, false).MinBox;
                Assert.Equal(s * reference.Center, box.Center);
                Assert.Equal(s * reference.Extent, box.Extent);
                Assert.Equal(reference.AxisX, box.AxisX);
            }
        }

        [Theory]
        [InlineData(0.1, 0.7, 0.3, -0.11)]
        [InlineData(632000.1, 5712000.7, 0.3, -0.11)]
        [InlineData(-632000.1, -5712000.7, 0.3, -0.11)]
        [InlineData(5712000.7, 0.1, -0.11, 0.3)]
        [InlineData(-5712000.7, -0.1, -0.11, 0.3)]
        [InlineData(0, 0, 0, 1)]
        [InlineData(0, 3, 0, 1)]
        [InlineData(3, 0, 1, 0)]
        public void EpsilonZero_PointsOnALine_AreOneDimensional(double x, double y, double dx, double dy)
        {
            // points on a line, each rounded: the distance to the line through the extreme two is a few ulps, not zero
            var origin = new Vector2d(x, y);
            var direction = new Vector2d(dx, dy);
            var points = Enumerable.Range(0, 9).Select(i => origin + (i * 0.1) * direction).ToArray();
            Assert.Equal(1, new ConvexHull2(points, 0, QueryNumberType.QT_DOUBLE).Dimension);
            Box2d box = new ContMinBox2(points, 0, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.Equal(0.0, box.Extent.y);
            Assert.True(box.Extent.x > 0);
            double rounding = 4 * MathUtil.Epsilon * Math.Max(1, Math.Max(Math.Abs(x), Math.Abs(y)));
            foreach (Vector2d p in points) {
                Assert.True(Math.Abs((p - box.Center).Dot(box.AxisX)) <= box.Extent.x + rounding);
                Assert.True(Math.Abs((p - box.Center).Dot(box.AxisY)) <= rounding);
            }
        }

        [Fact]
        public void EpsilonZero_SmallTriangleFarFromTheOrigin_StaysTwoDimensional()
        {
            var points = new[] { new Vector2d(632000, 5712000), new Vector2d(632000.001, 5712000), new Vector2d(632000, 5712000.001) };
            Assert.Equal(2, new ConvexHull2(points, 0, QueryNumberType.QT_DOUBLE).Dimension);
        }

        [Fact]
        public void EpsilonZero_ThinTriangleAlongAFarAxis_StaysTwoDimensional()
        {
            // the large x coordinates say nothing about the rounding across the line, which runs along x
            var points = new[] { new Vector2d(1e9, 0), new Vector2d(1e9 + 100, 0), new Vector2d(1e9 + 50, 1e-6) };
            Assert.Equal(2, new ConvexHull2(points, 0, QueryNumberType.QT_DOUBLE).Dimension);
            var swapped = points.Select(p => new Vector2d(p.y, p.x)).ToArray();
            Assert.Equal(2, new ConvexHull2(swapped, 0, QueryNumberType.QT_DOUBLE).Dimension);
        }

        [Fact]
        public void EpsilonZero_OnePointManyTimes_IsZeroDimensional()
        {
            var points = Enumerable.Repeat(new Vector2d(3, 5), 4).ToArray();
            Assert.Equal(0, new ConvexHull2(points, 0, QueryNumberType.QT_DOUBLE).Dimension);
            Assert.Equal(points[0], new ContMinBox2(points, 0, QueryNumberType.QT_DOUBLE, false).MinBox.Center);
        }
    }
}
