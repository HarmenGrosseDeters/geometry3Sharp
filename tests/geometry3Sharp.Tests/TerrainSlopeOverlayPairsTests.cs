// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SlopeTerrainOverlay looks only at terrain triangles near each slope triangle (#4308): its faces, crossings and contained vertices are those of
    /// all pairs, each decided by the signs of docs/internal/design/TERRAIN.md 5.5 alone, and it tests few pairs that do not meet.
    /// </summary>
    public class TerrainSlopeOverlayPairsTests
    {
        // the overlay of the slope surface around a square of 6 m, turned by the angle, with a wavy terrain of n x n cells of 1 m
        static SlopeTerrainOverlay Overlay(int n, double degrees, Vector2d origin, bool fill, double ratio, double wave, double band = 0, double level = 5, Action<DMesh3> change = null)
        {
            double h = 0.5 * n;
            var terrain = TerrainSlopeCatchLineTests.Grid(new AxisAlignedBox2d(origin.x - h, origin.y - h, origin.x + h, origin.y + h), n, n,
                (x, y) => 0.3 * (x - origin.x) + wave * Math.Sin(0.9 * (x - origin.x)) * Math.Cos(0.7 * (y - origin.y)));
            if (change != null) change(terrain);
            double z = fill ? level : -level, c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
            var pts = new[] { new Vector2d(-3, -3), new Vector2d(3, -3), new Vector2d(3, 3), new Vector2d(-3, 3) }
                .Select(p => new Vector3d(origin.x + c * p.x - s * p.y, origin.y + s * p.x + c * p.y, z)).ToList();
            var d = new TerrainSlopeDesign() {
                Toes = { SlopeToe.Constant(pts, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(ratio)) }, Tolerance = 0.05,
                HeightLimit = fill ? -20 : 20, Direction = fill ? TerrainSlopeDesign.Directions.Fill : TerrainSlopeDesign.Directions.Cut
            };
            Assert.True(d.Compute(), d.Message);
            var kinds = d.SlopeSurface.BoundaryEdgeIndices().ToDictionary(e => e, e => {
                Index2i ev = d.SlopeSurface.GetEdgeV(e);
                return Math.Abs(d.SlopeSurface.GetVertex(ev.a).z - z) < 1 && Math.Abs(d.SlopeSurface.GetVertex(ev.b).z - z) < 1 ? SlopeTerrainOverlay.KindToe : SlopeTerrainOverlay.KindOther;
            });
            var o = new SlopeTerrainOverlay(d.SlopeSurface, terrain, fill, kinds, null, band);
            Assert.True(o.Compute(), o.Problem);
            return o;
        }

        // the overlay vertices and the pairs that meet, from the signs of every pair
        static void AllPairs(SlopeTerrainOverlay o, out HashSet<long> vertices, out HashSet<Index2i> pairs)
        {
            vertices = new HashSet<long>(); pairs = new HashSet<Index2i>();
            DMesh3 A = o.Slope, B = o.Terrain;
            foreach (int ta in A.TriangleIndices())
                foreach (int tb in B.TriangleIndices()) {
                    Index3i av = A.GetTriangle(ta), ae = A.GetTriEdges(ta), bv = B.GetTriangle(tb), be = B.GetTriEdges(tb);
                    var a = Enumerable.Range(0, 3).Select(i => A.GetVertex(av[i]).xy).ToArray();
                    var b = Enumerable.Range(0, 3).Select(i => B.GetVertex(bv[i]).xy).ToArray();
                    int found = vertices.Count;
                    bool meet = false;
                    for (int i = 0; i < 3; ++i) {
                        if (Enumerable.Range(0, 3).All(j => SlopeTerrainOverlay.OrientBBA(b[j], b[(j + 1) % 3], a[i]) > 0)) { meet = true; vertices.Add(SlopeTerrainOverlay.vkeyA(av[i])); }
                        if (Enumerable.Range(0, 3).All(j => SlopeTerrainOverlay.OrientAAB(a[j], a[(j + 1) % 3], b[i]) > 0)) { meet = true; vertices.Add(SlopeTerrainOverlay.vkeyB(bv[i])); }
                        for (int j = 0; j < 3; ++j) {
                            Vector2d a0 = a[i], a1 = a[(i + 1) % 3], b0 = b[j], b1 = b[(j + 1) % 3];
                            if (SlopeTerrainOverlay.OrientAAB(a0, a1, b0) == SlopeTerrainOverlay.OrientAAB(a0, a1, b1)
                                || SlopeTerrainOverlay.OrientBBA(b0, b1, a0) == SlopeTerrainOverlay.OrientBBA(b0, b1, a1)) continue;
                            meet = true;
                            vertices.Add(SlopeTerrainOverlay.vkeyX(ae[i], be[j]));
                        }
                    }
                    if (meet) pairs.Add(new Index2i(ta, tb));
                }
        }

        [Theory]
        [InlineData(0, 0, 0, false)]            // (the toe's corners on terrain vertices, its sides along terrain edges)
        [InlineData(45, 0, 0, true)]            // (sides along the cells' diagonals)
        [InlineData(17, 0, 0, false)]
        [InlineData(200, 632117.25, 5712043.5, true)]
        [InlineData(90, 632117, 5712043, false)]
        public void TheFacesAreThoseOfAllPairs(double degrees, double x, double y, bool fill)
        {
            var o = Overlay(22, degrees, new Vector2d(x, y), fill, 1.5, 0.8);
            HashSet<long> vertices;
            HashSet<Index2i> pairs;
            AllPairs(o, out vertices, out pairs);
            Assert.True(pairs.Count > 400, $"{pairs.Count} pairs");
            Assert.Equal(pairs.OrderBy(p => p.a).ThenBy(p => p.b), o.Faces.Select(f => new Index2i(f.TA, f.TB)));
            Assert.Equal(vertices.OrderBy(k => k), o.Sign.Keys.OrderBy(k => k));
            // (again on the same instance)
            var before = o.Sign.OrderBy(k => k.Key).ToList();
            Assert.True(o.Compute(), o.Problem);
            Assert.Equal(pairs.Count, o.Faces.Count);
            Assert.Equal(before, o.Sign.OrderBy(k => k.Key));
        }

        [Fact]
        public void LongThinTriangles_AreNotComparedWithAllTerrainInTheirBox()
        {
            // the slope's surface is made of long thin triangles; compared by boxes alone, 140 x 140 cells need 14 pairs for each that meets
            var o = Overlay(140, 17, Vector2d.Zero, false, 3, 0.8);
            Assert.True(o.Faces.Count > 10000, $"{o.Faces.Count} faces");
            Assert.True(o.PairsTested < 1.5 * o.Faces.Count, $"{o.PairsTested} pairs tested for {o.Faces.Count} that meet");
        }

        // D̃ at the vertices of a face: slope over terrain (fill: terrain over slope), positive where nothing is to be done
        static IEnumerable<double> Differences(SlopeTerrainOverlay o, SlopeTerrainOverlay.Face f)
        {
            foreach (var oe in f.Edges)
                foreach (long k in new[] { oe.P, oe.Q }) {
                    double zs, zt;
                    o.Heights(k, out zs, out zt);
                    yield return o.Dir * (zs - zt);
                }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ADifferenceOfExactlyTheBandsEnd_Counts(bool fill)
        {
            // flat terrain at 0 and the toe 1 beyond it: the least difference of a face at a corner of the toe is the corner's height, exactly, and the
            // interval around it has a width
            var o = Overlay(22, 17, Vector2d.Zero, fill, 1.5, 0, level: -1, change: terrain => {
                foreach (int v in terrain.VertexIndices()) terrain.SetVertex(v, new Vector3d(terrain.GetVertex(v).x, terrain.GetVertex(v).y, 0));
            });
            int tried = 0;
            for (int i = 0; i < o.Faces.Count; ++i) {
                double least = Differences(o, o.Faces[i]).Min();
                if (!(least > 0) || o.Faces[i].Edges.All(e => o.Dir * height(e.P) != least)) continue;
                tried++;
                Assert.True(SlopeCatchLineBound.IsLow(o, i, least), $"face {i}, difference {least:R}");
            }
            Assert.True(tried > 3, $"{tried} faces");
            double height(long k) { return SlopeTerrainOverlay.vkind(k) == 0 ? o.Slope.GetVertex(SlopeTerrainOverlay.vfirst(k)).z : double.NaN; }
        }

        [Fact]
        public void SecondRun_OnAChangedTerrain_KnowsNothingOfTheFirst()
        {
            // the terrain's vertices moved by half a cell between the runs: other faces at other overlay vertices
            var o = Overlay(22, 17, Vector2d.Zero, false, 1.5, 0.8);
            var first = SlopeCatchLineBound.Reachable(o, 0.4);
            foreach (int v in o.Terrain.VertexIndices()) o.Terrain.SetVertex(v, o.Terrain.GetVertex(v) + new Vector3d(0.5, 0.25, 0.1));
            Assert.True(o.Compute(), o.Problem);
            var again = SlopeCatchLineBound.Reachable(o, 0.4);
            var fresh = Overlay(22, 17, Vector2d.Zero, false, 1.5, 0.8, change: terrain => {
                foreach (int v in terrain.VertexIndices()) terrain.SetVertex(v, terrain.GetVertex(v) + new Vector3d(0.5, 0.25, 0.1));
            });
            Assert.NotEqual(first, again);
            Assert.Equal(SlopeCatchLineBound.Reachable(fresh, 0.4), again);
        }

        [Theory]
        [InlineData(false, 0, 5, 0.4)]
        [InlineData(true, 0, 5, 0.4)]
        [InlineData(false, 0.3, 5, 0.4)]            // (with a toe band)
        [InlineData(true, 0, -0.3, 0.7)]            // (the toe partly above, partly below the ground)
        [InlineData(false, 0, -0.3, 0.7)]
        [InlineData(false, 0, 0.5, 0)]
        public void TheFacesTheTrueLineCanBeIn_AreThoseOfAPlainSearch(bool fill, double band, double level, double hi)
        {
            // one terrain triangle is a sliver that the intervals cannot decide: (0, 0), (1/2 + 1 ulp, 1/2), (1, 1)
            var o = Overlay(22, 17, new Vector2d(-5, -5), fill, 1.5, 0.8, band, level, terrain => {
                int v = terrain.VertexIndices().Single(i => terrain.GetVertex(i).xy == new Vector2d(1, 0));
                terrain.SetVertex(v, new Vector3d(0.5 + 1.1102230246251565e-16, 0.5, terrain.GetVertex(v).z));
            });
            int n = o.Faces.Count, undecided = 0;
            var low = new bool[n];
            for (int i = 0; i < n; ++i) {
                var f = o.Faces[i];
                Index3i a = o.Slope.GetTriangle(f.TA), b = o.Terrain.GetTriangle(f.TB);
                bool decided = SlopeCatchLineBound.PlaneDecided(o.Slope.GetVertex(a.a), o.Slope.GetVertex(a.b), o.Slope.GetVertex(a.c))
                            && SlopeCatchLineBound.PlaneDecided(o.Terrain.GetVertex(b.a), o.Terrain.GetVertex(b.b), o.Terrain.GetVertex(b.c));
                if (decided == false) undecided++;
                double least = decided ? Differences(o, f).Min() : double.NegativeInfinity;
                Assert.False(Math.Abs(least - hi) < 1e-9 && hi > 0, "a tie: choose another hi");
                low[i] = least <= hi;
                Assert.True(low[i] == SlopeCatchLineBound.IsLow(o, i, hi), $"face {i}, terrain triangle {f.TB}, decided {decided}, least difference {least:R}: {low[i]}");
            }
            Assert.True(undecided > 0);
            // from the region and the low faces on the toe, over shared overlay vertices
            var reach = new bool[n];
            var at = new HashSet<long>();
            for (int i = 0; i < n; ++i)
                reach[i] = o.Faces[i].Region || (low[i] && o.Faces[i].Edges.Any(e => SlopeTerrainOverlay.ekind(e.Key) == 0 && o.BoundaryKind(SlopeTerrainOverlay.eedge(e.Key)) == SlopeTerrainOverlay.KindToe));
            for (bool more = true; more; ) {
                more = false;
                for (int i = 0; i < n; ++i)
                    if (reach[i] || (low[i] && o.Faces[i].Edges.Any(e => at.Contains(e.P) || at.Contains(e.Q)))) {
                        reach[i] = true;
                        foreach (var e in o.Faces[i].Edges) more |= at.Add(e.P) | at.Add(e.Q);
                    }
            }
            Assert.Equal(reach, SlopeCatchLineBound.Reachable(o, hi));
            Assert.True(reach.Any(r => r) && reach.Any(r => r == false), "the search has something to find and to leave out");
        }
    }
}
