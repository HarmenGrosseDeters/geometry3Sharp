using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A hole that FindSolidRegions cannot add to its outer loop is reported in SolidRegionInfo.DroppedHoles (and by
    /// PlanarHoleFiller.DroppedHoleLoops); before, it vanished without a trace.
    /// </summary>
    public class PlanarComplexDroppedHolesTests
    {
        static Vector2d[] Square(double x, double y, double size) =>
            new[] { new Vector2d(x, y), new Vector2d(x + size, y), new Vector2d(x + size, y + size), new Vector2d(x, y + size) };

        public static IEnumerable<object[]> Frames() => Similarity.All2D().Select(s => new object[] { s.Name });

        // second hole at (at, at): 3 crosses the first hole (1..5), 6 is apart from it
        static PlanarComplex.SolidRegionInfo Solve(double at, bool allowOverlap, Similarity s, out PlanarComplex.Element first, out PlanarComplex.Element second)
        {
            var complex = new PlanarComplex();
            PlanarComplex.Element Add(Vector2d[] loop) =>
                complex.Add(new Polygon2d(loop.Select(p => { Vector3d q = s.Apply(new Vector3d(p.x, p.y, 0)); return new Vector2d(q.x, q.y); })));
            Add(Square(0, 0, 10));
            first = Add(Square(1, 1, 4));
            second = Add(Square(at, at, at == 3 ? 4 : 3));
            var options = PlanarComplex.FindSolidsOptions.SortPolygons;
            options.TrustOrientations = false;
            options.AllowOverlappingHoles = allowOverlap;
            return complex.FindSolidRegions(options);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void CrossingHole_IsReported(string frame)
        {
            var r = Solve(3, false, Similarity.All2D().Single(s => s.Name == frame), out var first, out var second);
            var polygon = Assert.Single(r.Polygons);
            Assert.Single(polygon.Holes);
            var dropped = Assert.Single(r.DroppedHoles);
            var kept = Assert.Single(r.PolygonsSources[0].Holes);
            Assert.NotSame(dropped, kept);
            Assert.Contains(dropped, new[] { first, second });
            Assert.Contains(kept, new[] { first, second });
        }

        [Theory]
        [InlineData(6, false)]
        [InlineData(3, true)]
        public void AddedHoles_AreNotReported(double at, bool allowOverlap)
        {
            var r = Solve(at, allowOverlap, Similarity.Identity, out _, out _);
            Assert.Equal(2, Assert.Single(r.Polygons).Holes.Count);
            Assert.Empty(r.DroppedHoles);
        }

        // loops that run the other way round than the 10 x 10 outer square but cannot be its holes
        static Vector2d[][] MisplacedHole(string kind)
        {
            var outer = Square(0, 0, 10);
            Vector2d[] Back(Vector2d[] loop) => loop.Reverse().ToArray();
            switch (kind) {
                case "edge": return new[] { outer, Back(Square(0, 3, 4)) };
                case "vertex": return new[] { outer, Back(new[] { new Vector2d(0, 5), new Vector2d(4, 3), new Vector2d(4, 7) }) };
                case "vertex, missed by Intersects": return new[] { outer, new[] { new Vector2d(1, 10), new Vector2d(7, 3), new Vector2d(2, 4) } };   // (clockwise as written)
                case "half outside": return new[] { outer, Back(Square(8, 3, 4)) };
                case "the ring itself": return new[] { outer, Back(outer) };
                case "two nested outers": return new[] { outer, Square(1, 1, 8), Back(Square(3, 3, 2)) };
                case "two crossing outers": return new[] { outer, Square(5, 0, 10), Back(Square(7, 3, 2)) };
                default: throw new System.ArgumentException(kind);
            }
        }

        public static IEnumerable<object[]> Misplaced() =>
            from kind in new[] { "edge", "vertex", "vertex, missed by Intersects", "half outside", "the ring itself", "two nested outers", "two crossing outers" }
            from s in Similarity.All2D()
            select new object[] { kind, s.Name };

        [Theory]
        [MemberData(nameof(Misplaced))]
        public void HoleThatBecomesASolid_IsReported(string kind, string frame)
        {
            Similarity s = Similarity.All2D().Single(x => x.Name == frame);
            var complex = new PlanarComplex();
            var elements = new List<PlanarComplex.Element>();
            foreach (Vector2d[] loop in MisplacedHole(kind))
                elements.Add(complex.Add(new Polygon2d(loop.Select(p => { Vector3d q = s.Apply(new Vector3d(p.x, p.y, 0)); return new Vector2d(q.x, q.y); }))));
            var r = complex.FindSolidRegions(PlanarComplex.FindSolidsOptions.SortPolygons);
            Assert.Empty(r.DroppedHoles);
            // (in a turned frame the rounding can put the touching vertex inside the ring: then the loop is a real hole, cut out)
            if (kind == "vertex, missed by Intersects" && r.HolesAsSolids.Count == 0) {
                Assert.False(s.IsExact);
                Assert.Same(elements[1], Assert.Single(Assert.Single(r.PolygonsSources).Holes));
                return;
            }
            Assert.Same(elements[elements.Count - 1], Assert.Single(r.HolesAsSolids));
        }

        [Fact]
        public void IslandsAndSeparateSolids_AreNotReported()
        {
            var complex = new PlanarComplex();
            complex.Add(new Polygon2d(Square(0, 0, 10)));
            complex.Add(new Polygon2d(Square(1, 1, 8).Reverse()));
            complex.Add(new Polygon2d(Square(2, 2, 3)));                  // an island in the hole
            complex.Add(new Polygon2d(Square(20, 0, 3).Reverse()));       // clear of all others
            var r = complex.FindSolidRegions(PlanarComplex.FindSolidsOptions.SortPolygons);
            Assert.Equal(3, r.Polygons.Count);
            Assert.Empty(r.HolesAsSolids);
            Assert.Empty(r.DroppedHoles);
        }

        // loops turned as holes beside the outer loop: filled as pieces of their own, which is right unless area is covered twice
        [Theory]
        [InlineData(11, 2, 0)]        // apart
        [InlineData(10, 2, 0)]        // shares part of a side, from outside
        [InlineData(10, 10, 0)]       // touches a corner, from outside
        [InlineData(7, 2, 1)]         // shares part of a side, from inside
        [InlineData(7, 7, 1)]         // shares two sides, from inside
        [InlineData(8, 2, 1)]         // half outside
        public void PlanarHoleFiller_FailsOnlyWhereTheFillCoversAreaTwice(double x, double y, int dropped)
        {
            var mesh = new DMesh3();
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(Wall(mesh, Square(0, 0, 10).Reverse().ToArray()));
            filler.AddFillLoop(Wall(mesh, Square(x, y, 3)));
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(dropped == 0, filler.Fill());
            Assert.Equal(dropped, filler.DroppedHoleLoops);
        }

        // a short wall under the loop, so that the loop is a boundary loop of the mesh
        static EdgeLoop Wall(DMesh3 mesh, Vector2d[] loop)
        {
            int[] top = loop.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
            int[] bottom = loop.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, -1))).ToArray();
            for (int i = 0; i < loop.Length; ++i) {
                int j = (i + 1) % loop.Length;
                mesh.AppendTriangle(top[i], bottom[i], bottom[j]);
                mesh.AppendTriangle(top[i], bottom[j], top[j]);
            }
            return EdgeLoop.FromVertices(mesh, top);
        }

        [Theory]
        [InlineData(3, 1)]
        [InlineData(6, 0)]
        [InlineData(8, 1)]       // half outside the outer loop: it becomes a solid of its own
        public void PlanarHoleFiller_FailsAndCountsTheHolesItDoesNotCutOut(double at, int dropped)
        {
            var mesh = new DMesh3();
            var filler = new PlanarHoleFiller(mesh);
            // (the filler trusts orientations, as a plane cut gives them: the holes run the other way round than the outer loop)
            filler.AddFillLoop(Wall(mesh, Square(0, 0, 10).Reverse().ToArray()));
            filler.AddFillLoop(Wall(mesh, Square(1, 1, 4)));
            filler.AddFillLoop(Wall(mesh, Square(at, at, at == 3 ? 4 : 3)));
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            // (a hole that is not cut out leaves the fill wrong: not a success)
            Assert.Equal(dropped == 0, filler.Fill());
            Assert.Equal(dropped, filler.DroppedHoleLoops);
            filler.Fill();
            Assert.Equal(dropped, filler.DroppedHoleLoops);
        }
    }
}
