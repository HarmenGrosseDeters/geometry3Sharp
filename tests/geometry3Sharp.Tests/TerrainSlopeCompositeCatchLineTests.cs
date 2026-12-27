using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Directions = gs.TerrainSlopeDesign.Directions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The catch lines are the edges that the slope part and the terrain part of the composite share (#3908), and with
    /// Direction Auto the composite has no slit where the terrain crosses the toe (#3907). Judged on the returned doubles,
    /// without a tolerance.
    /// </summary>
    public class TerrainSlopeCompositeCatchLineTests
    {
        static Similarity ZUp(string name)
        {
            Similarity s = Similarity.ByName(name);
            return s.IsRotated ? new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation) : s;
        }

        // a bench or pad in rough ground at map coordinates (seeded), 1 m grid
        static TerrainSlopeDesign Rough(int seed, Similarity s, Directions dir)
        {
            var r = new Random(seed);
            Func<double, double, double> u = (a, b) => a + (b - a) * r.NextDouble();
            const int n = 21;
            var terrain = new DMesh3();
            double wave = u(3, 8), phase = u(0, 6), z = Math.Round(u(-1, 1), 2);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    terrain.AppendVertex(s.Apply(new Vector3d(i - 10, j - 10, Math.Sin(i / wave + phase) * Math.Cos(j / wave) + u(0, 0.3))));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int k = j * n + i; terrain.AppendTriangle(k, k + 1, k + n + 1); terrain.AppendTriangle(k, k + n + 1, k + n); }
            int m = 3 + r.Next(4);
            var toe = new List<Vector3d>();
            for (int i = 0; i < m; ++i) {
                double a = 2 * Math.PI * i / m + u(-0.2, 0.2), d = u(2, 4);
                toe.Add(s.Apply(new Vector3d(Math.Round(d * Math.Cos(a), 2), Math.Round(d * Math.Sin(a), 2), z)));
            }
            var design = new TerrainSlopeDesign { Terrain = terrain, Tolerance = s.ApplyLength(0.05), BuildComposite = true, Direction = dir };
            design.Toes.Add(SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)));
            return design;
        }

        static TerrainSlopeDesign Computed(int seed, Similarity s, Directions dir)
        {
            var d = Rough(seed, s, dir);
            // (a toe of a few millimetres at map coordinates is below their resolution)
            d.LocalFrame = s.Scale < 0.01 && s.Translation != Vector3d.Zero;
            Assert.True(d.Compute(), $"seed {seed} {s.Name}: {d.Status} {d.Message}");
            return d;
        }

        static int Segments(CatchLine l) => l.Closed ? l.Points.Count : l.Points.Count - 1;

        // the edges between a slope triangle and a terrain triangle, both directions
        static HashSet<(Vector3d, Vector3d)> SharedEdges(TerrainSlopeDesign d)
        {
            var m = d.Composite ?? d.Replacement;
            var shared = new HashSet<(Vector3d, Vector3d)>();
            foreach (int e in m.EdgeIndices()) {
                Index2i t = m.GetEdgeT(e), v = m.GetEdgeV(e);
                if (t.b < 0 || (m.GetTriangleGroup(t.a) < d.Pieces.Count) == (m.GetTriangleGroup(t.b) < d.Pieces.Count)) continue;
                shared.Add((m.GetVertex(v.a), m.GetVertex(v.b))); shared.Add((m.GetVertex(v.b), m.GetVertex(v.a)));
            }
            return shared;
        }

        static void AssertLinesAreTheSharedEdges(TerrainSlopeDesign d)
        {
            var shared = SharedEdges(d);
            int n = 0;
            Assert.NotEmpty(d.CatchLines);
            foreach (CatchLine l in d.CatchLines) {
                Assert.Equal(Segments(l), l.Gradient.Count); Assert.Equal(Segments(l), l.Tangential.Count);
                Assert.Equal(Segments(l), l.Uncertainty.Count); Assert.Equal(Segments(l), l.ProvenUncertainty.Count);
                for (int i = 0; i < Segments(l); ++i, ++n) {
                    Vector3d a = l.Points[i], b = l.Points[(i + 1) % l.Points.Count];
                    Assert.True(a.xy != b.xy, $"segment {i} has no length");
                    Assert.True(shared.Contains((a, b)), $"segment {i} ({a}) - ({b}) is no edge between the slope and the terrain");
                }
            }
            Assert.Equal(shared.Count / 2, n);
        }

        // #3908: a pad of 20 m in waving ground at map coordinates, without LocalFrame: a point merged with its neighbour in
        // the composite stayed where it was on the line (0.14 mm here)
        [Theory]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Full)]
        [InlineData(TerrainSlopeDesign.CompositeKinds.Replacement)]
        public void PadAtMapCoordinates_LinesAreTheEdgesOfTheRegion(TerrainSlopeDesign.CompositeKinds kind)
        {
            const double x0 = 423500, y0 = 5694500;
            var terrain = new DMesh3();
            for (int j = 0; j < 81; ++j)
                for (int i = 0; i < 81; ++i) terrain.AppendVertex(new Vector3d(x0 + i, y0 + j, 330 + 4 * Math.Sin(i / 25.0) * Math.Cos(j / 25.0) + 0.08 * (i - 40)));
            for (int j = 0; j < 80; ++j)
                for (int i = 0; i < 80; ++i) { int k = j * 81 + i; terrain.AppendTriangle(k, k + 1, k + 82); terrain.AppendTriangle(k, k + 82, k + 81); }
            double z = double.MaxValue;
            for (int j = 30; j <= 50; ++j)
                for (int i = 30; i <= 50; ++i) z = Math.Min(z, terrain.GetVertex(j * 81 + i).z);
            z -= 3;
            var toe = new List<Vector3d> { new Vector3d(x0 + 30, y0 + 30, z), new Vector3d(x0 + 50, y0 + 30, z), new Vector3d(x0 + 50, y0 + 50, z), new Vector3d(x0 + 30, y0 + 50, z) };
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, CompositeKind = kind };
            d.Toes.Add(SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)));
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.True(d.CatchMove > 1e-4, "no point moved: the case tests nothing");
            AssertLinesAreTheSharedEdges(d);
        }

        [Theory]
        [InlineData(0, Directions.Cut, "utm")]
        [InlineData(1, Directions.Cut, "identity")]
        [InlineData(2, Directions.Fill, "utm")]
        [InlineData(3, Directions.Fill, "identity")]
        [InlineData(4, Directions.Auto, "utm")]
        [InlineData(5, Directions.Auto, "identity")]
        public void RoughGround_LinesAreTheEdgesOfTheRegion(int from, Directions dir, string frame)
        {
            int withLines = 0;
            for (int seed = from; seed < from + 72; seed += 6) {
                var d = Computed(seed, ZUp(frame), dir);
                if (d.CatchLines.Count == 0) { Assert.Equal(0, d.Volume); continue; }   // (nothing to cut, or to fill)
                ++withLines;
                AssertLinesAreTheSharedEdges(d);
            }
            Assert.True(withLines >= 4, "too few designs with a catch line");
        }

        // the points that fall together: the segment that stays takes the larger proven bound of those that went, and what
        // the bound of an overlay segment covered is still covered. Without a composite the lines are the overlay's
        [Theory]
        [InlineData(6, Directions.Cut)]
        [InlineData(7, Directions.Fill)]
        [InlineData(8, Directions.Auto)]
        public void MergedPoints_KeepTheProvenBound(int seed, Directions dir)
        {
            int dropped = 0, compared = 0;
            for (int k = seed; k < seed + 120; k += 3) {
                var d = Computed(k, Similarity.Utm, dir);
                var raw = Rough(k, Similarity.Utm, dir);
                raw.BuildComposite = false;
                Assert.True(raw.Compute(), raw.Message);
                if (Invariance.Difference(raw.SlopeSurface, d.SlopeSurface) != "") continue;    // (another margin, another surface)
                ++compared;
                Assert.Equal(0, raw.CatchMove);
                Assert.Equal(raw.CatchLines.Count, d.CatchLines.Count);
                double reach = d.CatchMove * (1 + 1e-6) + 1e-8;
                for (int li = 0; li < raw.CatchLines.Count; ++li) {
                    CatchLine a = raw.CatchLines[li], b = d.CatchLines[li];
                    Assert.Equal(a.Closed, b.Closed); Assert.Equal(a.StartReason, b.StartReason); Assert.Equal(a.EndReason, b.EndReason);
                    int gone = Segments(a) - Segments(b);
                    dropped += gone;
                    // (and no more than that: only a segment next to a dropped one has another bound)
                    var left = a.ProvenBand.ToList();
                    Assert.True(b.ProvenBand.Count(x => left.Remove(x) == false) <= gone);
                    for (int i = 0; i < Segments(a); ++i)
                        foreach (double t in new[] { 0.01, 0.5, 0.99 }) {
                            Vector2d p = Vector2d.Lerp(a.Points[i].xy, a.Points[(i + 1) % a.Points.Count].xy, t);
                            Assert.Contains(Enumerable.Range(0, Segments(b)), j => b.ProvenBand[j] >= a.ProvenBand[i] &&
                                new Segment2d(b.Points[j].xy, b.Points[(j + 1) % b.Points.Count].xy).DistanceSquared(p) <= reach * reach);
                        }
                }
            }
            Assert.True(compared >= 5, "too few designs with one surface");
            Assert.True(dropped > 0, "no points fell together: the case tests nothing");
        }

        // wherever a line's largest bound is, also on a segment that goes at its start or its end, it is kept
        [Fact]
        public void LargestBound_IsKeptWhereverItIs()
        {
            int atStart = 0, atEnd = 0;
            for (int seed = 0; seed < 150 && (atStart == 0 || atEnd == 0); ++seed) {
                var d = Computed(seed, Similarity.Utm, Directions.Cut);
                var c = new SlopeComposite(d.lastOverlay, d.Pieces.Count, d.UsedMinFeatureSize, null);
                Assert.True(c.Build(), c.Problem);
                for (int li = 0; li < d.lastOverlay.CatchLines.Count; ++li) {
                    CatchLine own = d.lastOverlay.CatchLines[li];
                    int n = Segments(own);
                    if (Segments(c.PlacedCatchLines()[li]) == n) continue;
                    var band = own.ProvenBand;
                    for (int i = 0; i < n; ++i) {
                        own.ProvenBand = Enumerable.Range(0, n).Select(j => j == i ? 1.0 : 0.0).ToList();
                        var placed = c.PlacedCatchLines()[li].ProvenBand;
                        Assert.Equal(1, placed.Max());
                        if (i == 0) { own.ProvenBand[0] = 0; own.ProvenBand[1] = 1; if (c.PlacedCatchLines()[li].ProvenBand[0] == 1) ++atStart; }
                        if (i == n - 1) { own.ProvenBand[n - 1] = 0; own.ProvenBand[n - 2] = 1; if (c.PlacedCatchLines()[li].ProvenBand.Last() == 1) ++atEnd; }
                    }
                    own.ProvenBand = band;
                }
            }
            Assert.True(atStart > 0 && atEnd > 0, "no line loses its first and its last segment: the case tests nothing");
        }

        // a cut or fill that is narrower than MinFeatureSize as a whole is not in the composite: its line stays as measured,
        // so the volume it has and the bound still have a place
        [Fact]
        public void LineThatFallsTogether_StaysAsMeasured()
        {
            var d = Computed(256, Similarity.Utm, Directions.Auto);
            var shared = SharedEdges(d);
            var gone = d.CatchLines.Where(l => Enumerable.Range(0, Segments(l)).All(i => shared.Contains((l.Points[i], l.Points[(i + 1) % l.Points.Count])) == false)).ToList();
            CatchLine line = Assert.Single(gone);
            Assert.True(line.Points.Count > 2);
            Assert.True(line.Points.All(p => p.xy.Distance(line.Points[0].xy) < 2 * d.UsedMinFeatureSize));
            Assert.Contains(d.AutoCut.lastOverlay.CatchLines.Concat(d.AutoFill.lastOverlay.CatchLines), l => l.Points.SequenceEqual(line.Points));
        }

        // #3907: where the terrain crosses the toe, the cut and the fill had a vertex each, about 1e-10 apart in height, and the
        // terrain between their catch lines used one of them: a slit, in these designs long enough for a refusal (bowtie)
        [Theory]
        [InlineData(34, "identity")]
        [InlineData(94, "identity")]
        [InlineData(691, "identity")]
        [InlineData(1286, "identity")]
        [InlineData(34, "utm")]
        [InlineData(282, "utm")]
        [InlineData(157, "utm")]
        public void SlitAtTheToe_IsClosed(int seed, string frame)
        {
            var d = Computed(seed, ZUp(frame), Directions.Auto);
            Assert.True(d.CutVolume > 0 && d.FillVolume > 0);
            AssertLinesAreTheSharedEdges(d);
            // (each side's own heights pass the exact check in the region)
            TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            Assert.True(d.SnapCertificate > 0);
            int joined = 0;
            var atToe = d.SlopeRegion.VertexIndices().Select(v => d.SlopeRegion.GetVertex(v)).ToLookup(p => p.xy);
            foreach (Vector3d p in d.CatchLines.SelectMany(l => new[] { l.Points[0], l.Points[l.Points.Count - 1] }).Distinct()) {
                var own = atToe[p.xy].Select(q => q.z).ToList();
                if (own.Count < 2) continue;
                ++joined;
                Assert.Single(d.Composite.VertexIndices(), v => d.Composite.GetVertex(v).xy == p.xy);
                Assert.True(own.Max() - own.Min() <= 4 * (d.AutoCut.UsedToeLowering + d.AutoFill.UsedToeLowering));
            }
            Assert.True(joined > 0, "no toe crossing: the case tests nothing");
        }

        // a crossing whose join would make a slope triangle steeper keeps its two vertices
        [Fact]
        public void JoinThatWouldSteepenASlope_IsNotMade()
        {
            var d = Computed(34, Similarity.Identity, Directions.Auto);
            Func<bool, double, SlopeComposite> build = (refuse, height) => {
                int nc = d.AutoCut.Pieces.Count;
                var box = AxisAlignedBox2d.Empty;
                foreach (var p in d.Toes[0].Points) box.Contain(p.xy);
                int asked = 0;
                var c = new SlopeComposite(d.AutoCut.lastOverlay, d.Pieces.Count, d.AutoCut.UsedMinFeatureSize, null) {
                    Partner = new SlopeComposite(d.AutoFill.lastOverlay, d.Pieces.Count, d.AutoFill.UsedMinFeatureSize, null) { GroupOffset = nc },
                    SegmentOfGroup = d.Pieces.Select(p => ((long)p.Toe << 20) + p.Segment).ToArray(),
                    PartnerSnapRadius = 1e-4 * box.DiagonalLength,
                    JoinHeight = height * (d.AutoCut.UsedToeLowering + d.AutoFill.UsedToeLowering),
                    JoinCheck = (g, p, q, r) => { ++asked; return refuse == false; }
                };
                Assert.True(c.Build(), c.Problem);
                Assert.Equal(height > 0, asked > 0);
                return c;
            };
            SlopeComposite one = build(false, 4), two = build(true, 4), far = build(false, 0);
            Assert.True(one.MaxJoin > 0);
            Assert.Equal(0, two.MaxJoin);
            Assert.Equal(0, far.MaxJoin);
            Assert.Equal("", Invariance.Difference(two.Composite, far.Composite));      // (heights too far apart are not joined)
            Assert.True(two.Composite.VertexCount > one.Composite.VertexCount);
            Assert.True(two.Builds > one.Builds);
            Assert.Equal("", Invariance.Difference(one.Region, two.Region));
            Assert.Equal("", Invariance.Difference(one.Composite, d.Composite));
            // the certificate has the change of the heights; it is the largest one
            Assert.Equal(ExactInterval.Up(one.SnapDeviation() + one.MaxJoin), d.SnapCertificate);
            var height = one.Region.VertexIndices().Select(v => one.Region.GetVertex(v)).ToLookup(p => p.xy, p => p.z);
            double change = one.Composite.VertexIndices().Select(v => one.Composite.GetVertex(v)).Where(p => height[p.xy].Any())
                .GroupBy(p => p.xy).Max(g => height[g.Key].Max(z => g.Min(p => Math.Abs(p.z - z))));
            Assert.Equal(ExactInterval.Up(change), one.MaxJoin);
            // (a second Build does not keep the refusals of the first)
            two.JoinCheck = (g, p, q, r) => true;
            Assert.True(two.Build(), two.Problem);
            Assert.Equal("", Invariance.Difference(one.Composite, two.Composite));
        }

        // no terrain that rises above the slope stays here, so the certificate with each slope surface only in its run's
        // region (a room below every bound) gives each triangle the bound it has with the slope surface everywhere, up to
        // the rounding at map coordinates. One of them is a terrain triangle over the region at a toe crossing, about 1 mm
        // above the slope and on the terrain: a certificate that left the region out would not see it
        [Fact]
        public void CertificateInTheRegionOnly_KeepsTheBounds()
        {
            var d = TerrainSlopeMixedTests.Make(0.23, 0.3, 3.9, Directions.Auto, ZUp("utm"));
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            var box = AxisAlignedBox2d.Empty;
            foreach (var p in d.Toes[0].Points) box.Contain(p.xy);
            var c = new SlopeComposite(d.AutoCut.lastOverlay, d.Pieces.Count, d.AutoCut.UsedMinFeatureSize, null) {
                Partner = new SlopeComposite(d.AutoFill.lastOverlay, d.Pieces.Count, d.AutoFill.UsedMinFeatureSize, null) { GroupOffset = d.AutoCut.Pieces.Count },
                SegmentOfGroup = d.Pieces.Select(p => ((long)p.Toe << 20) + p.Segment).ToArray(),
                PartnerSnapRadius = 1e-4 * box.DiagonalLength
            };
            Assert.True(c.Build(), c.Problem);
            c.SnapDeviation();
            List<double> everywhere = c.SnapTriangleBounds;
            c.SnapDeviation(-1);
            Assert.Equal(everywhere.Count, c.SnapTriangleBounds.Count);
            var terrain = new SlopeComposite.SurfaceIndex(d.Terrain);
            int fromSlope = 0;
            for (int i = 0; i < everywhere.Count; ++i) {
                Assert.Equal(everywhere[i], c.SnapTriangleBounds[i], 1e-8);
                if (everywhere[i] < 1e-4 || c.Composite.GetTriangleGroup(c.SnapTriangles[i]) != d.Pieces.Count) continue;
                Index3i t = c.Composite.GetTriangle(c.SnapTriangles[i]);
                double terrainOnly = SlopeComposite.TriangleBound(c.Composite.GetVertex(t.a), c.Composite.GetVertex(t.b), c.Composite.GetVertex(t.c), -1,
                    terrain, new List<SlopeComposite.SurfaceIndex>(), new int[0], c.SnapStep);
                if (terrainOnly < 1e-6) ++fromSlope;
            }
            Assert.True(fromSlope > 0, "no bound comes from a slope surface: the case tests nothing");
        }

        // the terrain crosses the toe in two of its corners, on terrain vertices: the one vertex there is the terrain's
        [Theory]
        [InlineData("identity")]
        [InlineData("utm")]
        [InlineData("scale 2^10")]
        public void ToeCrossingOnATerrainVertex_IsThatVertex(string frame)
        {
            Similarity s = ZUp(frame);
            var terrain = TerrainSlopeCatchLineTests.Grid(new AxisAlignedBox2d(-12, -12, 12, 12), 24, 24, (x, y) => 0.25 * x);
            foreach (int v in terrain.VertexIndices().ToList()) terrain.SetVertex(v, s.Apply(terrain.GetVertex(v)));
            var toe = new[] { new Vector3d(0, -4, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0), new Vector3d(-4, 0, 0) }.Select(p => s.Apply(p)).ToList();
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = s.ApplyLength(0.05), BuildComposite = true, Direction = Directions.Auto };
            d.Toes.Add(SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)));
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            foreach (Vector3d corner in new[] { toe[0], toe[2] }) {
                int tv = terrain.VertexIndices().Single(v => terrain.GetVertex(v) == corner);
                int cv = d.TerrainCompositeVertices[tv];
                Assert.True(cv >= 0);
                Assert.Equal(corner, d.Composite.GetVertex(cv));
                Assert.Single(d.Composite.VertexIndices(), v => d.Composite.GetVertex(v).xy == corner.xy);
            }
            AssertLinesAreTheSharedEdges(d);
        }

        // no composite (here its parts cross after rounding): the lines are the overlays', not placed by the composites of the
        // two runs, whose moves the proven bound does not have then
        [Fact]
        public void CompositeFailed_LinesAsMeasured()
        {
            var d = Rough(2203, Similarity.Utm, Directions.Auto);
            Assert.False(d.Compute());
            Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
            Assert.Null(d.Composite);
            Assert.Equal(0, d.CatchMove);
            Assert.NotEmpty(d.CatchLines);
            Assert.Equal(d.AutoCut.lastOverlay.CatchLines.Concat(d.AutoFill.lastOverlay.CatchLines).SelectMany(l => l.Points), d.CatchLines.SelectMany(l => l.Points));
        }

        // the reports of an Auto design are of its own lines, each segment once
        [Fact]
        public void Auto_ReportsEachSegmentOnce()
        {
            var d = Rough(34, Similarity.Utm, Directions.Auto);
            d.CatchLineWarningThreshold = 1e-3;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(d.CatchLines.Sum(l => Segments(l)), d.IllConditionedCatchLine.Count);
            Assert.Equal(d.IllConditionedCatchLine.Count, d.IllConditionedCatchLine.Distinct().Count());
            Assert.All(d.IllConditionedCatchLine, x => Assert.InRange(x.b, 0, Segments(d.CatchLines[x.a]) - 1));
        }

        static DMesh3 Ground(int n, double step, Vector3d at, Func<int, int, double> z, Func<int, int, bool> other, int slit = -1)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(at + new Vector3d(i * step, j * step, z(i, j)));
            var twin = new int[n];
            if (slit >= 0) for (int j = 0; j < n; ++j) twin[j] = m.AppendVertex(m.GetVertex(j * n + slit));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int a = j * n + i, b = a + 1, c = a + n + 1, d = a + n;
                    if (i == slit) { a = twin[j]; d = twin[j + 1]; }
                    if (other(i, j)) { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                }
            return m;
        }

        // designs that need one of the exact checks of a mixed run: of the joined heights in the composite (scene 0), of the region's
        // slopes (1, 2) and of the region's toe (3). Without it a triangle that is too steep, or above its toe, is returned as Success
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void EveryTriangleOfAMixedDesign_KeepsItsSlope(int scene)
        {
            // (heights of the nodes in whole metres, f is 0)
            string[] rough = (
                "efffhgehdehefg fhddeddhdgdgfd hehfhgddgdfffe gfedddfddhhhef egeddehgfffgfe edfhfgefedgefh eifhfgghgfeefh dhfegdhhedefeg " +
                "fefgghffcgdhge fdfdeeffgegfde gffdfhffhfgffg hhegfffdfddheh fddehdgfddfghh ddfhhhghihhggf").Split(' ');
            string[] steps = (
                "efgfehfgeeeeegefffe gfgefgdggeeeeefgfee gfggfdfgegfegdgegee fgeefgegeegggfegfeg feegggegfeeeffegeff eeeefgeeggfefgeggee " +
                "eeegfgggeefgeeegfee ggggeeeggffgffgfeee fefeggfgeefeffffffe ggfggfffgeefgffggef gegegffeefddfegefef fgeegfgfffegfegfeef " +
                "gefefggegfgfgfffgfg efegggegfggfgeeeeef gegeeegeeehfhgeeggf ffeeffeeeegeffegfee ggefggfegffeefgfege fgedgefgfegefgfgffg " +
                "efgeeffgffggeefgfgg").Split(' ');
            Func<string[], Func<int, int, double>> of = rows => (i, j) => rows[j][i] - 'f';
            Func<int, int, bool> odd = (i, j) => ((i + j) & 1) == 1;
            DMesh3 terrain; double[] xy; double z, ratio; bool closed = false; var side = SlopeToe.Sides.Left;
            if (scene == 0) {
                terrain = Ground(14, 1.146351168093435, new Vector3d(412345.5, 5654321.25, -1), of(rough), (i, j) => true, 11);
                xy = new[] { 412348.9512825926, 5654325.2012825925, 412353.9512825926, 5654325.2012825925, 412353.9512825926, 5654328.2012825925, 412348.9512825926, 5654328.2012825925 };
                z = 0; ratio = 1; closed = true; side = SlopeToe.Sides.Outside;
            } else if (scene == 1) {
                const double amp = 0.45569207577765547;
                terrain = Ground(21, 1.3994171841998666, Vector3d.Zero, (i, j) => Math.Round(amp * Math.Abs(i - 10) * .4 - amp * Math.Abs(j - 10) * .3) + 1, odd);
                xy = new[] { 13.494171841998664, 11.994171841998666, 15.994171841998664, 9.994171841998666, 18.494171841998664, 9.994171841998666, 19.994171841998664, 12.494171841998666 };
                z = 1; ratio = 0.5; side = SlopeToe.Sides.Right;
            } else if (scene == 2) {
                const double amp = 0.5376444099180607;
                terrain = Ground(19, 0.9587632705265485, Vector3d.Zero, (i, j) => Math.Round((amp * Math.Abs(i - 9) * .4 - amp * Math.Abs(j - 9) * .3) / 0.5) * 0.5 - 1.5, (i, j) => false);
                xy = new[] { 4.768399558695644, 3.25786932398121, 9.380770412110504, 5.735254951144409, 6.284038378156507, 11.500718517912984, 1.671667524741646, 9.023332890749787 };
                z = -0.5; ratio = 1.5;
            } else {
                terrain = Ground(19, 1, Vector3d.Zero, of(steps), odd);
                xy = new[] { 6.5, 8.0, 6.5, 14 };
                z = 0; ratio = 0.5;
            }
            var toe = Enumerable.Range(0, xy.Length / 2).Select(i => new Vector3d(xy[2 * i], xy[2 * i + 1], z)).ToList();
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, Direction = Directions.Auto };
            d.Toes.Add(SlopeToe.Constant(toe, closed, side, SlopeSpec.Ratio(ratio)));
            if (d.Compute() == false) {
                // (scene 3 is refused: the region of its first try passes the toe, that of its second is not simple)
                Assert.True(scene == 3, $"{d.Status} {d.Message}");
                Assert.Null(d.Composite);
                return;
            }
            TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            foreach (int t in d.Composite.TriangleIndices()) {
                int g = d.Composite.GetTriangleGroup(t);
                if (g >= d.Pieces.Count) continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                d.Composite.GetTriVertices(t, ref a, ref b, ref c);
                if (d.Pieces[g].Direction == Directions.Fill) { a.z = -a.z; b.z = -b.z; c.z = -c.z; }
                Assert.True(Slope.IsNotSteeper(a, b, c, d.Pieces[g].Spec), $"triangle {t} of the composite is steeper than its slope");
            }
        }

        static readonly Lazy<TerrainSlopeDesign> reference = new Lazy<TerrainSlopeDesign>(() => Computed(34, Similarity.Identity, Directions.Auto));

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = ZUp(name);
            var d = Computed(34, s, Directions.Auto);
            var r = reference.Value;
            Assert.Equal(r.CatchLines.Select(l => (l.Closed, l.StartReason, l.EndReason)), d.CatchLines.Select(l => (l.Closed, l.StartReason, l.EndReason)));
            AssertLinesAreTheSharedEdges(d);
            if (s.IsExact == false) return;
            Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
            Assert.Equal("", Invariance.Difference(r.SlopeRegion, Invariance.MappedBack(d.SlopeRegion, s)));
            for (int i = 0; i < r.CatchLines.Count; ++i) {
                Assert.Equal(r.CatchLines[i].Points, d.CatchLines[i].Points.Select(p => p / s.Scale).ToList());
                Assert.Equal(r.CatchLines[i].ProvenUncertainty.Select(u => u * s.Scale).ToList(), d.CatchLines[i].ProvenUncertainty);
            }
        }

        [Fact]
        public void ComputeTwice_TheSame()
        {
            var d = Computed(34, Similarity.Utm, Directions.Auto);
            var composite = d.Composite; var lines = d.CatchLines;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal("", Invariance.Difference(composite, d.Composite));
            Assert.Equal(lines.Count, d.CatchLines.Count);
            for (int i = 0; i < lines.Count; ++i) {
                Assert.Equal(lines[i].Points, d.CatchLines[i].Points);
                Assert.Equal(lines[i].ProvenUncertainty, d.CatchLines[i].ProvenUncertainty);
            }
        }
    }
}
