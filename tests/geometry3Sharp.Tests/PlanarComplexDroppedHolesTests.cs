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

        [Theory]
        [InlineData(3, 1)]
        [InlineData(6, 0)]
        public void PlanarHoleFiller_CountsTheHolesItLeavesOpen(double at, int dropped)
        {
            var mesh = new DMesh3();
            EdgeLoop Ring(Vector2d[] loop)
            {
                // a short wall under the loop, so that the loop is a boundary loop of the mesh
                int[] top = loop.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
                int[] bottom = loop.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, -1))).ToArray();
                for (int i = 0; i < 4; ++i) {
                    int j = (i + 1) % 4;
                    mesh.AppendTriangle(top[i], bottom[i], bottom[j]);
                    mesh.AppendTriangle(top[i], bottom[j], top[j]);
                }
                return EdgeLoop.FromVertices(mesh, top);
            }
            var filler = new PlanarHoleFiller(mesh);
            // (the filler trusts orientations, as a plane cut gives them: the holes run the other way round than the outer loop)
            filler.AddFillLoop(Ring(Square(0, 0, 10).Reverse().ToArray()));
            filler.AddFillLoop(Ring(Square(1, 1, 4)));
            filler.AddFillLoop(Ring(Square(at, at, at == 3 ? 4 : 3)));
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            filler.Fill();
            Assert.Equal(dropped, filler.DroppedHoleLoops);
            filler.Fill();
            Assert.Equal(dropped, filler.DroppedHoleLoops);
        }
    }
}
