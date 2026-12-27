// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The bound of one composite triangle of the snap certificate (SlopeComposite.TriangleBound, docs/internal/design/TERRAIN.md
    /// 5.5) on synthetic surfaces, one case per candidate class where that class alone holds the extreme of
    /// f = z - max(S_fill, min(T, S_cut)), and the steps at a slope surface's boundary edge. The triangle t is
    /// (0, 0), (10, 0), (0, 10) at z = 0, a terrain triangle unless said otherwise.
    /// </summary>
    public class TerrainSlopeSnapBoundTests
    {
        static readonly Vector3d A = new Vector3d(0, 0, 0), B = new Vector3d(10, 0, 0), C = new Vector3d(0, 10, 0);

        // a fan from a centre over the square [-20, 40]^2 (counter-clockwise), z = f at the corners, zc at the centre
        static DMesh3 Fan(Vector2d centre, double zc, Func<double, double, double> f)
        {
            var m = new DMesh3();
            var corners = new[] { new Vector2d(-20, -20), new Vector2d(40, -20), new Vector2d(40, 40), new Vector2d(-20, 40) };
            int c = m.AppendVertex(new Vector3d(centre.x, centre.y, zc));
            var ids = new int[4];
            for (int i = 0; i < 4; ++i) ids[i] = m.AppendVertex(new Vector3d(corners[i].x, corners[i].y, f(corners[i].x, corners[i].y)));
            for (int i = 0; i < 4; ++i) m.AppendTriangle(c, ids[i], ids[(i + 1) % 4]);
            return m;
        }

        // two triangles over the square, split by the diagonal x + y = 20, which misses t
        static DMesh3 Plane(Func<double, double, double> f, double x0 = -20, double y0 = -20, double x1 = 40, double y1 = 40)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x0, y0, f(x0, y0))), b = m.AppendVertex(new Vector3d(x1, y0, f(x1, y0)));
            int c = m.AppendVertex(new Vector3d(x1, y1, f(x1, y1))), d = m.AppendVertex(new Vector3d(x0, y1, f(x0, y1)));
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            return m;
        }

        // a valley along the line x = xv (an edge of the mesh): z = k |x - xv| + o over the square
        static DMesh3 Valley(double xv, double k, double o)
        {
            var m = new DMesh3();
            Func<double, double, int> v = (x, y) => m.AppendVertex(new Vector3d(x, y, k * Math.Abs(x - xv) + o));
            int a = v(-20, -20), b = v(xv, -20), c = v(40, -20), d = v(-20, 40), e = v(xv, 40), f = v(40, 40);
            m.AppendTriangle(a, b, d); m.AppendTriangle(b, e, d);
            m.AppendTriangle(b, c, e); m.AppendTriangle(c, f, e);
            return m;
        }

        static double Bound(DMesh3 terrain, DMesh3 cut, DMesh3 fill = null, int ownRun = -1, double move = 0.01,
                            Vector3d? a = null, Vector3d? b = null, Vector3d? c = null, Func<int, int, int, bool> inRegion = null)
        {
            var slopes = new List<SlopeComposite.SurfaceIndex>();
            var dirs = new List<int>();
            if (cut != null) { slopes.Add(new SlopeComposite.SurfaceIndex(cut)); dirs.Add(+1); }
            if (fill != null) { slopes.Add(new SlopeComposite.SurfaceIndex(fill)); dirs.Add(-1); }
            return SlopeComposite.TriangleBound(a ?? A, b ?? B, c ?? C, ownRun, new SlopeComposite.SurfaceIndex(terrain), slopes, dirs.ToArray(), move, null, inRegion);
        }

        // (no slope surface where t is)
        static DMesh3 Away() => Plane((x, y) => -5, 100, 100, 110, 110);

        // class 1, the corners: T = -0.1 x, f = z - T = 0.1 x, largest at (10, 0)
        [Fact]
        public void Corner()
        {
            Assert.Equal(1.0, Bound(Plane((x, y) => -0.1 * x), Away()), 12);
        }

        // class 2, a terrain vertex inside t: a pit of the terrain at (2, 2), 1 below the plane z = 0
        [Fact]
        public void TerrainVertexInside()
        {
            Assert.Equal(1.0, Bound(Fan(new Vector2d(2, 2), -1, (x, y) => 0), Away()), 12);
        }

        // class 3, a slope vertex inside t: the terrain 0.5 above, the cut slope with a pit at (2, 2) 1 below; also as the
        // lower bound of a fill slope with a peak there
        [Fact]
        public void SlopeVertexInside()
        {
            Assert.Equal(1.0, Bound(Plane((x, y) => 0.5), Fan(new Vector2d(2, 2), -1, (x, y) => 0)), 12);
            Assert.Equal(1.0, Bound(Plane((x, y) => 0), null, Fan(new Vector2d(2, 2), 1, (x, y) => 0)), 12);
        }

        // class 4, a crossing of t's edge with a mesh edge: a terrain valley along x = 3, 3 below t there, so z - T is
        // largest on the valley's line, from (3, 0) to (3, 7) on t's edges (1.5 at the corners (0, 0) and (0, 10))
        [Fact]
        public void CrossingOfTheTrianglesEdge()
        {
            Assert.Equal(3.0, Bound(Valley(3, 0.5, -3), Away()), 12);
        }

        // the steps at a boundary edge of a slope surface: the cut slope at z = -1 on y >= -0.1 (its lower edge the toe),
        // the terrain at z = 0, so t (a terrain triangle) is 1 above the slope where it overlaps it. Its overlap within
        // the move m (0.01) of the edge's line is that step, displaced by the move (not compared); farther it counts
        [Theory]
        [InlineData(0.0, 0.3, 1.0)]       // t from 0.1 to 0.4 from the line: 1
        [InlineData(-0.1, -0.095, 0.0)]   // t within 0.005 of the line: the step
        [InlineData(-0.1, -0.08, 1.0)]    // t up to 0.02 from it: 1
        public void Steps(double y0, double y1, double expected)
        {
            DMesh3 cut = Plane((x, y) => -1, -20, -0.1, 40, 40);
            double b = Bound(Plane((x, y) => 0), cut, null, -1, 0.01,
                             new Vector3d(0, y0, 0), new Vector3d(10, y0, 0), new Vector3d(5, y1, 0));
            Assert.Equal(expected, b, 12);
        }

        // the steps at a corner of the toe: the cut slope at z = -1 outside the quadrant x, y >= 0 (its toe the two half
        // axes from the corner (0, 0)), the terrain at z = 0, and t from (-e, -0.75 e) to (10, 0) and (0, 10), so it overlaps
        // the slope in a sliver along each toe segment. No one capsule holds both slivers, but each slope triangle's part
        // lies within 1.25 e of one segment: within the move m (0.01) that is the step, displaced by the move (not
        // compared); with the slivers wider than m it counts, 1 (the campaign's open finding 2, #567)
        [Theory]
        [InlineData(0.004, 0.0)]
        [InlineData(0.02, 1.0)]
        public void StepsAtACornerOfTheToe(double e, double expected)
        {
            var cut = new DMesh3();
            Func<double, double, int> v = (x, y) => cut.AppendVertex(new Vector3d(x, y, -1));
            int a = v(-20, -20), b = v(40, -20), c = v(40, 0), o = v(0, 0), d = v(0, 40), f = v(-20, 40);
            cut.AppendTriangle(a, b, c); cut.AppendTriangle(a, c, o); cut.AppendTriangle(a, o, f); cut.AppendTriangle(o, d, f);
            Assert.Equal(expected, Bound(Plane((x, y) => 0), cut, null, -1, 0.01,
                                         new Vector3d(-e, -0.75 * e, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0)), 12);
        }

        // the overlap of t with one slope triangle s spans the capsules of two of s's boundary edges: every candidate lies
        // within m of one of them, but not all within m of the same one, and the overlap (a convex set, the hull of the
        // candidates) reaches 2.5 from both. It is compared: 1 (a rule "each candidate in some capsule" would give 0)
        [Fact]
        public void StepsOfTwoEdgesOfOneTriangle_AreNotOneStep()
        {
            var cut = new DMesh3();
            int a = cut.AppendVertex(new Vector3d(0, 0, -1)), b = cut.AppendVertex(new Vector3d(40, 0, -1)), c = cut.AppendVertex(new Vector3d(0, 40, -1));
            cut.AppendTriangle(a, b, c);
            Assert.Equal(1.0, Bound(Plane((x, y) => 0), cut, null, -1, 0.01,
                                    new Vector3d(-0.004, -0.004, 0), new Vector3d(5, 0.005, 0), new Vector3d(0.005, 5, 0)), 12);
        }

        // a triangle without area in XY (a vertical wall of a step, eg at a toe crossing) holds no point of the height
        // field: 0, whatever the surfaces
        [Fact]
        public void NoAreaInXY()
        {
            Assert.Equal(0.0, Bound(Plane((x, y) => -10), Away(), null, -1, 0.01,
                                    new Vector3d(0, 0, 0), new Vector3d(5, 0, 1), new Vector3d(10, 0, 0)));
        }

        // a candidate off the terrain (t reaches beyond it): not certified
        [Fact]
        public void OffTheTerrain()
        {
            Assert.Equal(double.PositiveInfinity, Bound(Plane((x, y) => 0, -20, -20, 5, 40), Away()));
        }

        // t reaches beyond the terrain's outer edge by no more than the move (0.01): the part beyond holds no terrain, and
        // the crossings of t's edges with that edge are candidates: there the terrain is 1 below t. Farther out than the move:
        // not certified
        [Fact]
        public void AcrossTheTerrainsEdge()
        {
            foreach (double beyond in new[] { 1e-12, 0.005, 0.0099 })
                Assert.Equal(1.0, Bound(Plane((x, y) => -0.1 * x, -20, -20, 10, 40), Away(), null, -1, 0.01,
                                        new Vector3d(0, 0, 0), new Vector3d(10 + beyond, 0, 0), new Vector3d(0, 10, 0)), 12);
            Assert.Equal(double.PositiveInfinity, Bound(Plane((x, y) => -0.1 * x, -20, -20, 10, 40), Away(), null, -1, 0.01,
                                                        new Vector3d(0, 0, 0), new Vector3d(10.011, 0, 0), new Vector3d(0, 10, 0)));
            // (a sliver wholly beyond the edge, 5 above the terrain's height there, has nothing to be compared with)
            Assert.Equal(0.0, Bound(Plane((x, y) => 0, -20, -20, 10, 40), Away(), null, -1, 0.01,
                                    new Vector3d(10.001, 0, 5), new Vector3d(10.005, 0, 5), new Vector3d(10.001, 5, 5)));
        }

        // the step's capsule is around the boundary edge, not its line: the cut slope at z = -1 on an L-shaped domain
        // whose edge on y = -0.1 runs from x = -20 to -5 only (below it, for x > -5, the domain goes on). The slope
        // triangle of that edge, (a, b, q), overlaps t, so the edge is tested: near t the overlap is within m (0.5) of
        // its line but 5 from the edge, so it counts, 1
        [Fact]
        public void StepCapsuleNotLine()
        {
            var cut = new DMesh3();
            Func<double, double, int> v = (x, y) => cut.AppendVertex(new Vector3d(x, y, -1));
            int a = v(-20, -0.1), b = v(-5, -0.1), c = v(-5, -20), d = v(40, -20), q = v(40, 0.5), e = v(40, 40), f = v(-20, 40);
            cut.AppendTriangle(a, b, q); cut.AppendTriangle(b, c, d); cut.AppendTriangle(b, d, q);
            cut.AppendTriangle(a, q, e); cut.AppendTriangle(a, e, f);
            Assert.Equal(1.0, Bound(Plane((x, y) => 0), cut, null, -1, 0.5,
                                    new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(5, 0.3, 0)), 12);
        }

        // the slope triangles of the run itself: on its own plane (a cut triangle 1 below the terrain: 0; above it: by how
        // much), a fill triangle never above the clamp
        [Fact]
        public void OwnRun()
        {
            DMesh3 under = Plane((x, y) => -1);
            Assert.Equal(0.0, Bound(Plane((x, y) => 1), under, null, 0), 12);
            Assert.Equal(0.5, Bound(Plane((x, y) => -0.05 * x), under, null, 0), 12);
            Assert.Equal(0.0, Bound(Plane((x, y) => -1), null, under, 0), 12);
            // (a fill triangle below the terrain: f = z - max(S_fill, T) = -1)
            Assert.Equal(1.0, Bound(Plane((x, y) => 1), null, under, 0), 12);
        }

        // two planes over the square, split along y = ys: z = f, the triangles 0 and 1 below that line, 2 and 3 above it
        static DMesh3 SplitAtY(double ys, Func<double, double, double> f)
        {
            var m = new DMesh3();
            Func<double, double, int> v = (x, y) => m.AppendVertex(new Vector3d(x, y, f(x, y)));
            int a = v(-20, -20), b = v(40, -20), c = v(-20, ys), d = v(40, ys), e = v(-20, 40), g = v(40, 40);
            m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c);
            m.AppendTriangle(c, d, e); m.AppendTriangle(d, g, e);
            return m;
        }

        // the cut slope lies 1 below t at x = 0 and falls with x, the terrain lies on t (a wall or hill that the slope does
        // not reach stays). The slope counts only where its overlay face is in the region: nowhere 0, everywhere what the
        // bound without a region says; on x <= 3 (the terrain's triangles 0 and 1) up to that line, 1.3. The mirrored fill
        // slope gives the same
        [Fact]
        public void OnlyTheRegionCounts()
        {
            DMesh3 ground = Valley(3, 0, 0);
            Func<double, double, double> h = (x, y) => -1 - 0.1 * x;
            foreach (bool fill in new[] { false, true }) {
                DMesh3 slope = Plane((x, y) => fill ? -h(x, y) : h(x, y));
                DMesh3 cut = fill ? null : slope, up = fill ? slope : null;
                Assert.Equal(2.0, Bound(ground, cut, up), 12);
                Assert.Equal(0.0, Bound(ground, cut, up, inRegion: (r, ta, tb) => false), 12);
                Assert.Equal(2.0, Bound(ground, cut, up, inRegion: (r, ta, tb) => true), 12);
                Assert.Equal(1.3, Bound(ground, cut, up, inRegion: (r, ta, tb) => tb < 2), 12);
                Assert.Equal(2.0, Bound(ground, cut, up, inRegion: (r, ta, tb) => tb >= 2), 12);
            }
        }

        // the corners of a face in the region, each class where it alone holds the extreme: a slope vertex, a terrain vertex
        // and a crossing of a slope edge with a terrain edge, all inside t; the terrain keeps its own bound (0 here)
        [Fact]
        public void CornersOfAFaceInTheRegion()
        {
            Func<int, int, int, bool> all = (r, ta, tb) => true;
            // (a slope vertex 2 below t, the slope 1 below at t's corners or less)
            Assert.Equal(2.0, Bound(Plane((x, y) => 0), Fan(new Vector2d(2, 2), -2, (x, y) => 0), inRegion: all), 12);
            // (a terrain fan with its centre at (4, 4): only its triangle to the lower edge is in the region, whose top is there)
            Assert.Equal(1.4, Bound(Fan(new Vector2d(4, 4), 0, (x, y) => 0), Plane((x, y) => -1 - 0.1 * y), inRegion: (r, ta, tb) => tb == 0), 12);
            // (the slope highest above its edge y = 2, the region on x <= 3: at (3, 2) 1.3)
            DMesh3 roof = SplitAtY(2, (x, y) => -1 - 0.1 * x + 0.2 * Math.Abs(y - 2));
            Assert.Equal(1.3, Bound(Valley(3, 0, 0), roof, inRegion: (r, ta, tb) => tb < 2), 12);
            // (a slope corner on t's edge, at (3, 0), and only the slope triangle to its left in the region: that corner is
            // found from both of its edges, and the first points of the face lie on one line although it has an area)
            Func<double, double, double> h = (x, y) => -1 - 0.1 * x;
            Assert.Equal(1.3, Bound(Plane((x, y) => 0), Fan(new Vector2d(3, 0), h(3, 0), h), inRegion: (r, ta, tb) => ta == 3), 12);
        }

        // with both runs (the cut slope 50 above, the ground on t) the second one's region counts too
        [Fact]
        public void TheRegionOfTheSecondRunCounts()
        {
            Assert.Equal(2.0, Bound(Plane((x, y) => 0), Plane((x, y) => 50), Plane((x, y) => 1 + 0.1 * x), inRegion: (r, ta, tb) => r == 1), 12);
            Assert.Equal(0.0, Bound(Plane((x, y) => 0), Plane((x, y) => 50), Plane((x, y) => 1 + 0.1 * x), inRegion: (r, ta, tb) => false), 12);
        }

        // a slope triangle with a corner at t's corner (0, 0) and the two others beyond t's longest edge: the first two points
        // of the face are that corner, found twice, and the face has an area. Its deepest corner is on x + y = 10, at x = 20/3
        [Fact]
        public void AFaceWhoseFirstCornerIsFoundTwice_Counts()
        {
            var slope = new DMesh3();
            Func<double, double, int> v = (x, y) => slope.AppendVertex(new Vector3d(x, y, -1 - 0.1 * x));
            slope.AppendTriangle(v(0, 0), v(40, 20), v(20, 40));
            Assert.Equal(1 + 2.0 / 3, Bound(Plane((x, y) => 0), slope, inRegion: (r, ta, tb) => true), 12);
        }

        // a face in the region counts only if t reaches into it: t overlaps the slope triangle and the terrain triangle of
        // the face, and those overlap each other, but the three have no point, or only a line, in common
        [Fact]
        public void AFaceNextToTheTriangle_DoesNotCount()
        {
            DMesh3 ground = Valley(3, 0, 0), slope = SplitAtY(8, (x, y) => -1);
            // (above y = 8 t ends at x = 2: nothing of it where x >= 3)
            Assert.Equal(0.0, Bound(ground, slope, inRegion: (r, ta, tb) => ta >= 2 && tb >= 2), 12);
            Assert.Equal(1.0, Bound(ground, slope, inRegion: (r, ta, tb) => ta >= 2 && tb < 2), 12);
            // (above y = 7 it ends at the line x = 3 itself, in the point (3, 7))
            Assert.Equal(0.0, Bound(ground, SplitAtY(7, (x, y) => -1), inRegion: (r, ta, tb) => ta >= 2 && tb >= 2), 12);
            // (t's edge on y = 0 is the edge of the slope triangles below it: a line in common)
            Assert.Equal(0.0, Bound(ground, SplitAtY(0, (x, y) => -1), inRegion: (r, ta, tb) => ta < 2), 12);
            // (as for the terrain's own triangles: t's longest edge is on the terrain's edge x + y = 20, and the face with the
            // terrain triangle beyond it has only that line in common with t, with the slope's edge y = 9 across it)
            Vector3d a = new Vector3d(5, 15, 0), b = new Vector3d(4, 4, 0), c = new Vector3d(15, 5, 0);
            Assert.Equal(0.0, Bound(Plane((x, y) => 0), SplitAtY(9, (x, y) => -1), null, -1, 0.01, a, b, c, (r, ta, tb) => tb == 1), 12);
            Assert.Equal(1.0, Bound(Plane((x, y) => 0), SplitAtY(9, (x, y) => -1), null, -1, 0.01, a, b, c, (r, ta, tb) => tb == 0), 12);
            // (a terrain triangle without area in XY has no face)
            DMesh3 folded = Plane((x, y) => 0);
            folded.AppendTriangle(folded.AppendVertex(new Vector3d(1, 1, 0)), folded.AppendVertex(new Vector3d(2, 2, 0)), folded.AppendVertex(new Vector3d(3, 3, 0)));
            Assert.Equal(0.0, Bound(folded, slope, inRegion: (r, ta, tb) => tb == 2), 12);
            Assert.Equal(1.0, Bound(folded, slope, inRegion: (r, ta, tb) => tb < 2), 12);
        }

        // the terrain counts everywhere, whatever the region
        [Fact]
        public void TheTerrainCountsBeyondTheRegion()
        {
            Assert.Equal(1.0, Bound(Plane((x, y) => -0.1 * x), Plane((x, y) => -5), inRegion: (r, ta, tb) => false), 12);
        }
    }
}
