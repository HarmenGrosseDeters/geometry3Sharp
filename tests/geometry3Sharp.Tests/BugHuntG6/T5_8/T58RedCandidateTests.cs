using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8
{
    /// <summary>
    /// Candidate RED reproductions for Wave T5-8 (10 classes).
    /// Each test asserts the documented / mathematical invariant; a RED failure proves the silent-wrong-answer bug on origin/master.
    /// Candidates will be audited against docs/guides/open-issues and fresh adversarial doubters before final classification.
    /// </summary>
    [Trait("Category", "BugHuntG6_T5_8_Candidates")]
    public class T58RedCandidateTests
    {
        readonly ITestOutputHelper _out;
        public T58RedCandidateTests(ITestOutputHelper output) { _out = output; }

        static HeightGrid MakeGrid(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> zf)
        {
            var z = new double[nx * ny];
            var g = new HeightGrid(z, nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                g[i, j] = zf(g.X(i), g.Y(j));
            return g;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new TrivialBox3Generator { Box = new Box3d(c, ext) }.Generate().MakeDMesh();
        }

        // C01: TerrainVolumeDifference zeroTol vertex-snapping breaks linearity -> CutArea + FillArea > OverlapArea!
        [Fact]
        public void C01_TerrainVolumeDifference_ZeroTolSnapping_DoubleCountsArea()
        {
            // Two overlapping triangles whose 2D intersection is a regular hexagon (6 vertices) of radius 1
            // Triangle A: equilateral pointing up, Triangle B: equilateral pointing down (Star of David)
            double r = 2.0;
            var before = new DMesh3();
            int a0 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2), r * Math.Sin(Math.PI / 2), 0));
            int a1 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2 + 2 * Math.PI / 3), r * Math.Sin(Math.PI / 2 + 2 * Math.PI / 3), 0));
            int a2 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2 + 4 * Math.PI / 3), r * Math.Sin(Math.PI / 2 + 4 * Math.PI / 3), 0));
            before.AppendTriangle(a0, a1, a2);

            // Slight tilt z = slope * x where max |z| on hexagon vertices is slightly above zeroTol (~3.5e-10)
            // while the 4 inner-x vertices have |z| < zeroTol and snap to 0!
            double zeroTolApprox = 1e-10 * Math.Max(1.0, before.CachedBounds.MaxDim);
            double slope = 1.4 * zeroTolApprox; // at x = +-1/sqrt(3) (~0.577) -> |z| < zeroTol; at x = +-2/sqrt(3) (~1.155) -> |z| > zeroTol!
            var after = new DMesh3();
            double ang0 = -Math.PI / 2;
            int b0 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0), r * Math.Sin(ang0), slope * r * Math.Cos(ang0)));
            int b1 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0 + 2 * Math.PI / 3), r * Math.Sin(ang0 + 2 * Math.PI / 3), slope * r * Math.Cos(ang0 + 2 * Math.PI / 3)));
            int b2 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0 + 4 * Math.PI / 3), r * Math.Sin(ang0 + 4 * Math.PI / 3), slope * r * Math.Cos(ang0 + 4 * Math.PI / 3)));
            after.AppendTriangle(b0, b1, b2);

            var op = new TerrainVolumeDifference(before, after);
            Assert.True(op.Compute());
            _out.WriteLine($"OverlapArea={op.OverlapArea:G10}, FillArea={op.FillArea:G10}, CutArea={op.CutArea:G10}, Sum={op.FillArea + op.CutArea:G10}");
            // Mathematical invariant: cut and fill regions are disjoint subsets of the overlap footprint -> CutArea + FillArea <= OverlapArea!
            Assert.True(op.CutArea + op.FillArea <= op.OverlapArea + 1e-9,
                $"CutArea ({op.CutArea:G9}) + FillArea ({op.FillArea:G9}) = {op.CutArea + op.FillArea:G9} exceeds OverlapArea ({op.OverlapArea:G9})!");
        }

        // C02: TerrainVolumeDifference unreferenced far vertex poisons CachedBounds/zeroTol -> silently returns FillVolume == 0
        [Fact]
        public void C02_TerrainVolumeDifference_UnreferencedFarVertex_ZeroesRealVolume()
        {
            var before = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.0).BuildMesh();
            var after = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.001).BuildMesh(); // exact FillVolume = 4 * 0.001 = 0.004
            before.AppendVertex(new Vector3d(1e10, 0, 0)); // unreferenced vertex (as left by RemoveTriangle(..., false))

            var op = new TerrainVolumeDifference(before, after);
            Assert.True(op.Compute());
            _out.WriteLine($"FillVolume={op.FillVolume:G10} (expected 0.004), OverlapArea={op.OverlapArea:G10}");
            Assert.InRange(op.FillVolume, 0.00399, 0.00401);
        }

        // C03: TerrainGridTin crossing FromInput breakline loses precedence after a crease splits the earlier breakline
        [Fact]
        public void C03_TerrainGridTin_CrossingFromInputBreakline_LosesPrecedenceAfterCreaseSplit()
        {
            // Grid has a sharp 0.4 crease right along the cell diagonal y = x + 1 (passing through (1,2)-(2,3)):
            //   y <= x + 1 -> z = 10.00 everywhere (so bl1 and bl0[1.5..5.5] lie right on the flat side!)
            //   y >  x + 1 -> z = 10.00 + 0.4 * (y - x - 1), so at (1.3, 2.5) grid z = 10.08 (dev 0.08 < Epsilon = 0.1)!
            var g = MakeGrid(7, 7, 0, 0, 1.0, (x, y) => 10.0 + 0.4 * Math.Max(0.0, y - x - 1.0));

            // Breakline 0 (GIVEN FIRST, z = 10.00): crosses the crease (1,2)-(2,3) at (1.5, 2.5) AND crosses bl1 at (3.5, 2.5)
            var bl0 = new TerrainBreakline(new[] { new Vector3d(1.3, 2.5, 10.00), new Vector3d(5.5, 2.5, 10.00) }, TerrainBreaklineHeights.FromInput);
            // Breakline 1 (GIVEN SECOND, z = 10.05): crosses bl0 at (3.5, 2.5)
            var bl1 = new TerrainBreakline(new[] { new Vector3d(3.5, 0.5, 10.05), new Vector3d(3.5, 4.5, 10.05) }, TerrainBreaklineHeights.FromInput);

            var op = new TerrainGridTin { Grid = g, Epsilon = 0.1, Breaklines = new List<TerrainBreakline> { bl0, bl1 } };
            bool ok = op.Compute();
            _out.WriteLine($"ok={ok}, Status={op.Status}, Rounds={op.Rounds}, LockedCreases={op.LockedCreases}, Msg={op.Message}");
            Assert.True(ok, $"Expected Status=Ok, got {op.Status}: {op.Message}");

            bool found = false;
            double zFound = double.NaN;
            foreach (int v in op.Result.VertexIndices()) {
                Vector3d p = op.Result.GetVertex(v);
                if (Math.Abs(p.x - 3.5) < 1e-6 && Math.Abs(p.y - 2.5) < 1e-6) {
                    found = true; zFound = p.z; break;
                }
            }
            _out.WriteLine($"Crossing (3.5, 2.5): found={found}, z={zFound:G10} (expected bl0=10.00, bl1=10.05)");
            Assert.True(found, "Crossing vertex (3.5, 2.5) not found in Result");
            Assert.InRange(zFound, 9.999, 10.001);
        }

        // C04: TerrainGridTin at UTM X0 = 500000 produces degenerate/inverted world-space triangles (orient2d <= 0) while Status == Ok
        [Fact]
        public void C04_TerrainGridTin_UtmCoordinates_ProducesDegenerateOrInvertedTriangle()
        {
            // Exact everyday UTM case from random campaign seed 20261431 (i=5):
            var rng = new Random(20261431);
            double ox = 500000.0;
            double oy = -50 + 100 * rng.NextDouble();
            double cell = 0.5 + 1.5 * rng.NextDouble();
            int nx = rng.Next(7, 13), ny = rng.Next(7, 13);
            double eps = 0.02 + 0.18 * rng.NextDouble();
            var g = MakeGrid(nx, ny, ox, oy, cell, (x, y) =>
                10.0 + 0.3 * (x - ox) - 0.2 * (y - oy) + 1.5 * Math.Sin((x - ox) / (2 * cell)) * Math.Cos((y - oy) / (2 * cell)));
            var op = new TerrainGridTin {
                Grid = g, Epsilon = eps,
                Breaklines = new List<TerrainBreakline> {
                    new TerrainBreakline(new[] { new Vector2d(ox + cell, oy + cell), new Vector2d(ox + (nx - 2) * cell, oy + cell) })
                }
            };
            Assert.True(op.Compute(), $"Status={op.Status}: {op.Message}");

            int badCount = 0;
            string firstBad = "";
            foreach (int t in op.Result.TriangleIndices()) {
                Index3i tv = op.Result.GetTriangle(t);
                Vector3d a = op.Result.GetVertex(tv.a), b = op.Result.GetVertex(tv.b), c = op.Result.GetVertex(tv.c);
                int s = T58IndependentChecker.ExactOrient2d(a.xy, b.xy, c.xy);
                if (s <= 0) {
                    badCount++;
                    if (firstBad == "")
                        firstBad = $"tri {t} orient2d={s}: a=({a.x:R},{a.y:R}), b=({b.x:R},{b.y:R}), c=({c.x:R},{c.y:R})";
                }
            }
            int xyOv = TerrainVolumeDifference.XYOverlaps(op.Result);
            _out.WriteLine($"nx={nx}, ny={ny}, cell={cell:G6}, badTris={badCount}, XYOverlaps={xyOv}, first={firstBad}");
            Assert.True(badCount == 0, $"TerrainGridTin returned Status=Ok with {badCount} degenerate/inverted world triangles: {firstBad}");
        }

        // C05: TerrainGridTin at UTM X0=500000, CellSize=0.1 silently drops breakline on exact east border x = g.X1
        [Fact]
        public void C05_TerrainGridTin_UtmBoundaryBreakline_SilentlyDroppedOnExactGridBorder()
        {
            var g = MakeGrid(5, 5, 500000.0, 0.0, 0.1, (x, y) => 10.0);
            double xEast = g.X(4); // exact east border 500000.4
            var bl = new TerrainBreakline(new[] { new Vector2d(xEast, g.Y(0)), new Vector2d(xEast, g.Y(4)) });
            var op = new TerrainGridTin { Grid = g, Epsilon = 0.05, Breaklines = new List<TerrainBreakline> { bl } };
            Assert.True(op.Compute(), $"Status={op.Status}: {op.Message}");
            _out.WriteLine($"xEast={xEast:R}, (xEast-X0)/cell={(xEast - g.X0) / g.CellSize:R}, Dropped={op.DroppedBreaklineSegments}, BreaklineEdges={op.BreaklineEdges.Count}");
            Assert.Equal(0, op.DroppedBreaklineSegments);
            Assert.NotEmpty(op.BreaklineEdges);
        }

        // C06: TerrainGridTin dropped breakline segment still injects orphan FromInput vertex into Result
        [Fact]
        public void C06_TerrainGridTin_DroppedBreakline_InjectsOrphanFromInputVertex()
        {
            var g = MakeGrid(5, 5, 0, 0, 1.0, (x, y) => 10.0);
            // P0=(2,2) inside grid with z=10.04, P1=(10,2) outside grid -> segment dropped, yet P0 is inserted with z=10.04!
            var bl = new TerrainBreakline(new[] { new Vector3d(2.0, 2.0, 10.04), new Vector3d(10.0, 2.0, 10.04) }, TerrainBreaklineHeights.FromInput);
            var op = new TerrainGridTin { Grid = g, Epsilon = 0.1, Breaklines = new List<TerrainBreakline> { bl } };
            Assert.True(op.Compute(), $"Status={op.Status}: {op.Message}");
            double maxZ = op.Result.VertexIndices().Max(v => op.Result.GetVertex(v).z);
            _out.WriteLine($"Dropped={op.DroppedBreaklineSegments}, BreaklineEdges={op.BreaklineEdges.Count}, ResultMaxZ={maxZ:G10} (grid is flat z=10.0)");
            Assert.Equal(1, op.DroppedBreaklineSegments);
            Assert.True(Math.Abs(maxZ - 10.0) < 1e-12, $"Dropped breakline still injected orphan survey vertex z={maxZ:G10} into flat z=10 TIN!");
        }

        // C07: TerrainGridTin.ErrorOfTin at UTM X0=500000 snaps thin spike triangle vertices onto grid line -> reports error 0 instead of 1000
        [Fact]
        public void C07_TerrainGridTin_ErrorOfTin_UtmSnappingMissesSpikeTriangle()
        {
            var g = MakeGrid(3, 3, 500000.0, 0.0, 1.0, (x, y) => 0.0);
            var tin = new DMesh3();
            int v0 = tin.AppendVertex(new Vector3d(500001.0, 0.0, 0.0));
            int v1 = tin.AppendVertex(new Vector3d(500001.0 + 5e-10, 0.0, 1000.0)); // distinct double (> 8 ulp at 500000), huge z=1000 spike!
            int v2 = tin.AppendVertex(new Vector3d(500001.0, 1.0, 0.0));
            tin.AppendTriangle(v0, v1, v2);
            // Verify world triangle is strictly CCW (non-degenerate)!
            Assert.Equal(1, T58IndependentChecker.ExactOrient2d(new Vector2d(500001.0, 0.0), new Vector2d(500001.0 + 5e-10, 0.0), new Vector2d(500001.0, 1.0)));

            TerrainGridTin.ErrorOfTin(g, tin, out double nodeErr, out double surfErr);
            _out.WriteLine($"ErrorOfTin: nodeErr={nodeErr:G10}, surfErr={surfErr:G10} (actual vertex z=1000 on flat z=0 grid!)");
            Assert.True(surfErr > 999.0, $"ErrorOfTin silently reported surfErr={surfErr} on a non-degenerate triangle with a z=1000 spike!");
        }

        // C08: TerrainGreedyTIN CancelF during RemoveVertices silently returns true
        [Fact]
        public void C08_TerrainGreedyTIN_CancelDuringRemoveVertices_ReturnsTrue()
        {
            var g = MakeGrid(15, 15, 0, 0, 1.0, (x, y) => 3.0 * Math.Sin(x * 0.4) * Math.Cos(y * 0.4));
            int insertCalls = 0;
            var probe = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) {
                MaxError = 0.05, RemoveVertices = false, CancelF = () => { insertCalls++; return false; }
            };
            Assert.True(probe.Compute());

            int calls = 0;
            bool cancelled = false;
            var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) {
                MaxError = 0.05, RemoveVertices = true,
                CancelF = () => { calls++; if (calls > insertCalls + 1) { cancelled = true; return true; } return false; }
            };
            bool ok = op.Compute();
            _out.WriteLine($"insertCalls={insertCalls}, totalCalls={calls}, cancelled={cancelled}, Compute()={ok}, IsCompact={op.Result?.IsCompact}");
            Assert.True(cancelled, "Expected CancelF to trigger during RemoveVertices");
            Assert.False(ok, "Compute() silently returned true even though CancelF returned true during RemoveVertices!");
        }

        // C09: TerrainGreedyTIN AchievedError stale/over-reported when RemoveVertices = true
        [Fact]
        public void C09_TerrainGreedyTIN_RemoveVertices_AchievedErrorStale()
        {
            // Test across several seeds/smooth hills where RemoveVertices improves the worst triangle error
            double maxGap = 0;
            string worstInfo = "";
            for (int seed = 1; seed <= 40; ++seed) {
                var rng = new Random(seed);
                double f1 = 0.25 + 0.5 * rng.NextDouble(), f2 = 0.25 + 0.5 * rng.NextDouble();
                var g = MakeGrid(12, 12, 0, 0, 1.0, (x, y) => 2.5 * Math.Sin(x * f1) * Math.Cos(y * f2) + 0.3 * x);
                var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = 0.15, RemoveVertices = true };
                if (!op.Compute()) continue;
                T58IndependentChecker.CheckTerrainTin(g, op.Result, 1e9, false, out double actualNodeErr, out _);
                double gap = op.AchievedError - actualNodeErr;
                if (gap > maxGap) {
                    maxGap = gap;
                    worstInfo = $"seed={seed}: AchievedError={op.AchievedError:G8}, actualMaxNodeErr={actualNodeErr:G8}, Removed={op.RemovedVertices}";
                }
            }
            _out.WriteLine($"Worst AchievedError over-report: gap={maxGap:G6} ({worstInfo})");
            Assert.True(maxGap < 1e-6, $"AchievedError violates contract (stale pre-removal max): {worstInfo}");
        }

        // C10: TerrainSafetyLines PointHashGrid2d strict `<` misses exact-radius point source -> skips NoDataValue spike
        [Fact]
        public void C10_TerrainSafetyLines_ExactRadiusPointSource_MissesNoDataSpike()
        {
            // Flat mesh on [0, 10] x [-5, 5], source at (0, 0, 0), SafetyDistance = 5.0.
            // Edge from A=(5, 0, -9999) to B=(10, 0, 0): length = 5.0 (horizontal), midpoint M=(7.5, 0),
            // outlier search radius r = SafetyDistance + 0.5 * segLen = 5.0 + 2.5 = 7.5 EXACTLY!
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(5, 0, -9999)); // NoDataValue RIGHT AT SafetyDistance = 5.0!
            int v2 = m.AppendVertex(new Vector3d(10, 0, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 5, 0));
            int v4 = m.AppendVertex(new Vector3d(5, 5, 0));
            int v5 = m.AppendVertex(new Vector3d(10, 5, 0));
            int v6 = m.AppendVertex(new Vector3d(0, -5, 0));
            int v7 = m.AppendVertex(new Vector3d(5, -5, 0));
            int v8 = m.AppendVertex(new Vector3d(10, -5, 0));
            // Only keep edge v1-v2 as the edge touching v1? Wait: v1 is also connected to v0, v4, v7!
            // If v1 is connected to v0=(0,0), edge v0-v1 has midpoint (2.5,0) < 7.5, which WOULD trigger has_outliers!
            // To make ONLY edges with midpoint >= r touch the NoData vertex, place the NoData vertex at (5,0,-9999)
            // on a mesh starting at x = 5: vertices at (5,0,-9999), (10,0,0), (10,5,0) (with source point at (0,0,0) off to the left)!
            // Wait: edge (5,0)-(10,0) has mid=(7.5,0) at dist 7.5 == 5 + 2.5, and edge (5,0)-(10,5) has mid=(7.5,2.5) at dist 7.905 > 5 + 3.535 = 8.535?
            // Let's compute: edge (5,0)-(10,5) has halfLen = sqrt(50)/2 = 3.5355, dist(mid)=sqrt(7.5^2+2.5^2)=7.9057 < 8.5355!
            // So use a single thin strip or put second edge from (5,0) to (10, 0.001) or (10, 0) & (12, 0)? Better:
            // Triangle: A=(5, 0, -9999), B=(10, 0, 0), C=(8, 4, 0)!
            // Wait: for A-C: mid=(6.5, 2.0), |mid|=sqrt(46.25)=6.80, halfLen=sqrt(9+16)/2=2.5 -> 6.80 < 7.5!
            // Any edge from A=(5,0) going radially AWAY from (0,0) has |mid| = 5 + halfLen = SafetyDistance + halfLen EXACTLY!
            // So triangle A=(5,0,-9999), B=(10,0,0), C=(15, 0.01, 0):
            //   A-B: |mid|=7.5 == 5+2.5 (exact tie -> MISSED!)
            //   A-C: mid=(10, 0.005), |mid|=10.00000125, halfLen=sqrt(100+0.0001)/2=5.0000025 -> STILL slightly < r!
            // Wait: what if A=(5, 0, -9999), B=(10, 0, 0), and C=(10, 1, 0), with source at (0,0,0)?
            // No, triangle inequality: |A+B|/2 <= (|A|+|B|)/2 <= |A| + |B-A|/2, with EQUALITY iff A and B-A are positively collinear!
            // For A=(5,0), B=(10,0), C=(10, 1e-8) -> B-A is collinear, and C-A has |mid| = |A| + |C-A|/2 to within double precision!
            // Even cleaner: A=(5,0,-9999), B=(10,0,0), C=(10, 1e-10, 0) -> wait, in double:
            //   halfLen(A,C) = 2.5, dist(mid(A,C), (0,0)) = 7.5 EXACTLY!
            // Let's also include a flat piece on [0, 5] so safety lines actually draw on the terrain!
            var mesh = new DMesh3();
            int p0 = mesh.AppendVertex(new Vector3d(5, 0, -9999)); // NoData vertex right at SafetyDistance = 5.0!
            int p1 = mesh.AppendVertex(new Vector3d(10, 0, 0));
            int p2 = mesh.AppendVertex(new Vector3d(10, 1e-8, 0));
            mesh.AppendTriangle(p0, p1, p2);
            // Also add a nearby valid flat tile at x in [0, 4.9] (doesn't touch p0, ensures mesh is non-empty near source)
            int q0 = mesh.AppendVertex(new Vector3d(-2, -6, 0));
            int q1 = mesh.AppendVertex(new Vector3d(4.9, -6, 0));
            int q2 = mesh.AppendVertex(new Vector3d(4.9, 6, 0));
            int q3 = mesh.AppendVertex(new Vector3d(-2, 6, 0));
            mesh.AppendTriangle(q0, q1, q2);
            mesh.AppendTriangle(q0, q2, q3);

            var op = new TerrainSafetyLines(mesh, Array.Empty<int>(), 5.0) {
                SourcePoints = new List<Vector3d> { new Vector3d(0, 0, 0) },
                Mode = TerrainSafetyLines.Modes.Horizontal,
                NoDataValue = -9999
            };
            bool ok = op.Compute();
            _out.WriteLine($"ok={ok}, Status={op.Status}, Outliers={op.OutlierVertices.Count}, Lines={op.Lines.Count}, Error={op.Error}");
            Assert.False(ok, $"TerrainSafetyLines returned Status=Success while skipping a NoDataValue=-9999 vertex right at SafetyDistance=5.0!");
            Assert.Equal(TerrainSafetyLines.Statuses.NoDataVertex, op.Status);
        }

        // C11: TerrainSafetyLines Horizontal mode at UTM Y0=5000000 dips below SafetyDistance - Tolerance while DistanceGuaranteed == true
        [Fact]
        public void C11_TerrainSafetyLines_HorizontalModeUtm_ChordViolatesTolerance()
        {
            double y0 = 5000000.0;
            var m = MakeGrid(15, 15, 0.0, y0, 1.0, (x, y) => 0.0).BuildMesh();
            Vector3d src = new Vector3d(7.0, y0 + 7.0, 0.0);
            double sd = 3.0;
            double worstViolation = 0;
            string info = "";
            foreach (double testTol in new[] { 0.05, 0.01, 1e-4, 1e-6 }) {
                var op = new TerrainSafetyLines(m, Array.Empty<int>(), sd) {
                    SourcePoints = new List<Vector3d> { src },
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = testTol
                };
                if (!op.Compute()) continue;
                double minDist = double.MaxValue;
                foreach (var line in op.Lines) {
                    for (int k = 0; k + 1 < line.Count; ++k) {
                        Vector2d a = line[k].xy, b = line[k + 1].xy, s2 = src.xy;
                        Vector2d ab = b - a;
                        double u = ab.LengthSquared > 0 ? Math.Clamp((s2 - a).Dot(ab) / ab.LengthSquared, 0, 1) : 0;
                        double d = (a + u * ab - s2).Length;
                        if (d < minDist) minDist = d;
                    }
                }
                double viol = (sd - testTol) - minDist;
                _out.WriteLine($"tol={testTol}: minChordDist={minDist:R}, sd-tol={sd - testTol:R}, violation={viol:G6}, DistGuaranteed={op.DistanceGuaranteed}");
                if (viol > worstViolation) { worstViolation = viol; info = $"tol={testTol}, minDist={minDist:R} < {sd - testTol:R} (viol={viol:G6})"; }
            }
            Assert.True(worstViolation <= 0, $"Horizontal mode with DistanceGuaranteed=true violated SafetyDistance-Tolerance: {info}");
        }

        // C12: TerrainSafetyLines empty-certificate contract violated when MaxCertifyRelaxations == 0 and Lines.Count == 0
        [Fact]
        public void C12_TerrainSafetyLines_EmptyCertificateWithZeroMaxCertifyRelaxations()
        {
            var m = MakeGrid(5, 5, 0, 0, 1.0, (x, y) => 0.0).BuildMesh();
            // SafetyDistance=100 is way beyond the 4x4 terrain -> 0 lines exist ("empty certificate")
            var op = new TerrainSafetyLines(m, Array.Empty<int>(), 100.0) {
                SourcePoints = new List<Vector3d> { new Vector3d(2, 2, 0) },
                Mode = TerrainSafetyLines.Modes.Guaranteed,
                MaxCertifyRelaxations = 0,
                RequireCertified = true
            };
            bool ok = op.Compute();
            _out.WriteLine($"ok={ok}, Status={op.Status}, Certified={op.Certified}, MaxExcess={op.MaxExcess}, Lines={op.Lines.Count}, Error={op.Error}");
            Assert.True(ok, $"Documented empty-certificate contract violated: Status={op.Status}, Certified={op.Certified}, MaxExcess={op.MaxExcess}");
            Assert.True(op.Certified);
        }

        // C13: ConvexHull3.IsClosedMeshConvex silently accepts open, unwelded, disconnected 24-vertex flat-shaded cube
        [Fact]
        public void C13_ConvexHull3_IsClosedMeshConvex_AcceptsOpenUnweldedCube()
        {
            // Build a standard flat-shaded/unwelded unit cube: 6 disconnected quads = 24 vertices, 24 open boundary edges!
            var closed = MakeBox(Vector3d.Zero, Vector3d.One);
            var openCube = new DMesh3();
            foreach (int t in closed.TriangleIndices()) {
                Index3i tv = closed.GetTriangle(t);
                int a = openCube.AppendVertex(closed.GetVertex(tv.a));
                int b = openCube.AppendVertex(closed.GetVertex(tv.b));
                int c = openCube.AppendVertex(closed.GetVertex(tv.c));
                openCube.AppendTriangle(a, b, c);
            }
            Assert.False(openCube.IsClosed());
            bool res = ConvexHull3.IsClosedMeshConvex(openCube);
            _out.WriteLine($"openCube: V={openCube.VertexCount}, T={openCube.TriangleCount}, IsClosed={openCube.IsClosed()}, IsClosedMeshConvex={res}");
            Assert.False(res, "ConvexHull3.IsClosedMeshConvex returned true for an open, unwelded, disconnected 36-vertex soup (IsClosed==false)!");
        }

        // C14: MeshSweepCollision SolidParts=true with TimeLimit==0 silently returns NoCollision for nested solid (and CollectAll drops VertexInSolid)
        [Fact]
        public void C14_MeshSweepCollision_SolidPartsTimeLimitZero_ReturnsNoCollision()
        {
            var inner = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var sweep = new MeshSweepCollision(inner, Vector3d.Zero, outer) {
                SolidParts = true,
                ExactCertification = true
            };
            sweep.Options.TimeLimit = 0.0;
            var st = sweep.Compute();
            _out.WriteLine($"TimeLimit=0 nested cubes: Status={st}, TOI={sweep.EarliestTimeOfImpact}, Contacts={sweep.Contacts.Count}");
            Assert.Equal(MeshSweepStatus.Collision, st);
            Assert.Equal(0.0, sweep.EarliestTimeOfImpact);
            Assert.NotEmpty(sweep.Contacts);
        }

        // C14b: MeshSweepCollision SolidParts=true + CollectAll=true drops VertexInSolid when another component touches at t=0
        [Fact]
        public void C14b_MeshSweepCollision_SolidPartsCollectAll_DropsNestedComponentWhenOtherTouchesAtT0()
        {
            // meshA = cube C1 touching outer exterior at x=4, plus cube C2 wholly inside outer [0,4]^3
            var meshA = MakeBox(new Vector3d(4, 1, 1), new Vector3d(5, 2, 2)); // touches x=4 at t=0
            MeshEditor.Append(meshA, MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2))); // wholly inside [0,4]^3!
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));

            var sweep = new MeshSweepCollision(meshA, Vector3d.Zero, outer) {
                SolidParts = true,
                CollectAll = true,
                ExactCertification = true
            };
            var st = sweep.Compute();
            int solidContacts = sweep.Contacts.Count(c => c.Kind == SweepContactKind.VertexInSolid);
            _out.WriteLine($"CollectAll=true: Status={st}, TotalContacts={sweep.Contacts.Count}, VertexInSolid={solidContacts}");
            Assert.Equal(MeshSweepStatus.Collision, st);
            Assert.True(solidContacts > 0, "CollectAll=true silently omitted VertexInSolid contact for the nested component because another component touched at t=0!");
        }

        // C15: PassageWrap CancelF tripping during SimplifyWithin silently returns Success
        [Fact]
        public void C15_PassageWrap_CancelDuringSimplifyWithin_ReturnsSuccess()
        {
            var bLeft = MakeBox(new Vector3d(-3, -3, -2), new Vector3d(-1.2, 3, 2));
            var bRight = MakeBox(new Vector3d(1.2, -3, -2), new Vector3d(3, 3, 2));
            var bBot = MakeBox(new Vector3d(-1.5, -3, -2), new Vector3d(1.5, -1.2, 2));
            var bTop = MakeBox(new Vector3d(-1.5, 1.2, -2), new Vector3d(1.5, 3, 2));
            var eb = new ExactMeshBoolean(new[] { bLeft, bRight, bBot, bTop }, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute());
            DMesh3 tunnel = eb.Result;
            var pin = new PassagePin(new[] { new Vector3d(0, 0, -4), new Vector3d(0, 0, 4) }, 0.6);

            int noSimpCalls = 0;
            var wProbe = new PassageWrap(tunnel) { Pins = new List<PassagePin> { pin }, Simplify = false, CancelF = () => { noSimpCalls++; return false; } };
            Assert.True(wProbe.Compute());

            int c2 = 0;
            bool tripped = false;
            var w2 = new PassageWrap(tunnel) {
                Pins = new List<PassagePin> { pin }, Simplify = true,
                CancelF = () => { c2++; if (c2 > noSimpCalls + 10) { tripped = true; return true; } return false; }
            };
            bool ok = w2.Compute();
            _out.WriteLine($"noSimpCalls={noSimpCalls}, c2={c2}, tripped={tripped}, Compute()={ok}, Status={w2.Status}, Simplified={w2.Simplified}");
            Assert.True(tripped, "CancelF did not trip during SimplifyWithin");
            Assert.False(ok, $"PassageWrap silently returned true (Status={w2.Status}, Simplified={w2.Simplified}) despite CancelF returning true!");
            Assert.Equal(PassageWrap.PassageStatus.Cancelled, w2.Status);
        }

        // C16: PolyhedralCutCellMesher silently attaches a boundary-touching cavity to the WRONG enclosing cell (Status == Success!)
        [Fact]
        public void C16_PolyhedralCutCellMesher_BoundaryTouchingCavity_SilentlyAttachedToWrongCell()
        {
            // Single material, two nested hollow solids:
            //   P_outer = [0, 10]^3 \ [1, 9]^3 (true volume = 488, 2 shells)
            //   P_inner = ([2, 4]^3 clipped by x+y+z <= 10.8) \ tet(v0, v1, v2, v3)
            //     where v0=(4,3,3) on +X, v1=(3,4,3) on +Y, v2=(3,3,4) on +Z, v3=(3.6,3.6,3.6) on x+y+z=10.8!
            // ALL 4 vertices of the tetrahedral cavity touch P_inner's faces in their strict interiors (edges strictly inside P_inner),
            // AND at EVERY ONE of those 4 vertices, IsShellInsideShellExact's shifted +X ray (y+eps, z+eps^2) escapes P_inner (0 crossings)
            // and hits P_outer (1 crossing) -> cavity is silently attached to P_outer while Status == Success!
            var outerBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10));
            var outerCav = MakeBox(new Vector3d(1, 1, 1), new Vector3d(9, 9, 9));
            var outerHollow = new ExactMeshBoolean(new[] { outerBox, outerCav }, ExactMeshBoolean.Operations.Difference);
            Assert.True(outerHollow.Compute());

            // Clip corner x+y+z > 10.8 off [2,4]^3 using a large tetrahedron whose plane is x+y+z = 10.8
            var innerRaw = MakeBox(new Vector3d(2, 2, 2), new Vector3d(4, 4, 4));
            var clipTet = new DMesh3();
            // Plane x+y+z = 10.8 passes through (2.8, 4, 4), (4, 2.8, 4), (4, 4, 2.8); extend outward to (5,5,5)
            int c0 = clipTet.AppendVertex(new Vector3d(2.8, 4.0, 4.0));
            int c1 = clipTet.AppendVertex(new Vector3d(4.0, 2.8, 4.0));
            int c2 = clipTet.AppendVertex(new Vector3d(4.0, 4.0, 2.8));
            int c3 = clipTet.AppendVertex(new Vector3d(5.0, 5.0, 5.0));
            // Outward CCW: face (c0,c2,c1) has normal (-1,-1,-1) pointing away from c3=(5,5,5)
            clipTet.AppendTriangle(c0, c2, c1);
            clipTet.AppendTriangle(c0, c1, c3);
            clipTet.AppendTriangle(c1, c2, c3);
            clipTet.AppendTriangle(c2, c0, c3);
            var innerChamf = new ExactMeshBoolean(new[] { innerRaw, clipTet }, ExactMeshBoolean.Operations.Difference);
            Assert.True(innerChamf.Compute());

            // Tetrahedral cavity whose 4 vertices lie on x=4, y=4, z=4, and x+y+z=10.8 (exact volume = 2/15)
            var cavTet = new DMesh3();
            int t0 = cavTet.AppendVertex(new Vector3d(4.0, 3.0, 3.0));
            int t1 = cavTet.AppendVertex(new Vector3d(3.0, 4.0, 3.0));
            int t2 = cavTet.AppendVertex(new Vector3d(3.0, 3.0, 4.0));
            int t3 = cavTet.AppendVertex(new Vector3d(3.6, 3.6, 3.6));
            // (t1-t0)x(t2-t0) = (1,1,1), dot(t3-t0) = +0.8 > 0 -> outward CCW: (t0,t2,t1), (t0,t1,t3), (t1,t2,t3), (t2,t0,t3)
            cavTet.AppendTriangle(t0, t2, t1);
            cavTet.AppendTriangle(t0, t1, t3);
            cavTet.AppendTriangle(t1, t2, t3);
            cavTet.AppendTriangle(t2, t0, t3);

            var innerHollow = new ExactMeshBoolean(new[] { innerChamf.Result, cavTet }, ExactMeshBoolean.Operations.Difference);
            Assert.True(innerHollow.Compute());

            double expOuterVol = 488.0;
            double expInnerVol = (8.0 - 1.2 * 1.2 * 1.2 / 6.0) - (2.0 / 15.0); // 7.712 - 0.133333... = 7.578666667

            // Combine outerHollow and innerHollow into ONE single-material mesh!
            DMesh3 combined = new DMesh3(outerHollow.Result);
            MeshEditor.Append(combined, innerHollow.Result);

            var mesher = new PolyhedralCutCellMesher(new[] { combined }) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            bool ok = mesher.Compute();
            _out.WriteLine($"ok={ok}, Status={mesher.Status}, Error={mesher.Error}, expOuter={expOuterVol:G10}, expInner={expInnerVol:G10}");
            if (ok) {
                foreach (var c in mesher.Result.Cells)
                    _out.WriteLine($"  Cell[{c.CellId}]: Mat={c.MaterialId}, Vol={c.Volume:G10}, Shells={c.ShellCount}, IsConvex={c.IsConvex}");
            }
            Assert.True(ok, $"Expected DirectBRep to succeed on valid 2-shell mesh, got {mesher.Status}: {mesher.Error}");
            Assert.Equal(2, mesher.Result.Cells.Count);
            var vols = mesher.Result.Cells.Select(c => c.Volume).OrderBy(v => v).ToArray();
            Assert.InRange(vols[0], expInnerVol - 1e-4, expInnerVol + 1e-4);
            Assert.InRange(vols[1], expOuterVol - 1e-4, expOuterVol + 1e-4);
            Assert.All(mesher.Result.Cells, c => Assert.Equal(2, c.ShellCount));
            Assert.All(mesher.Result.Cells, c => Assert.False(c.IsConvex));
        }

        // C17: PolyhedralCutCellMesher Centroid rounds outside thin cell at UTM X0 = 500000
        [Fact]
        public void C17_PolyhedralCutCellMesher_UtmThinTriangularPrism_CentroidOutsideCellAABB()
        {
            double x0 = 500000.0;
            double x1 = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x0) + 1); // 1 ulp thick
            var prism = new DMesh3();
            int b0 = prism.AppendVertex(new Vector3d(x0, 0, 0));
            int b1 = prism.AppendVertex(new Vector3d(x0, 1, 0));
            int b2 = prism.AppendVertex(new Vector3d(x0, 0, 1));
            int t0 = prism.AppendVertex(new Vector3d(x1, 0, 0));
            int t1 = prism.AppendVertex(new Vector3d(x1, 1, 0));
            int t2 = prism.AppendVertex(new Vector3d(x1, 0, 1));
            prism.AppendTriangle(b0, b2, b1);
            prism.AppendTriangle(t0, t1, t2);
            prism.AppendTriangle(b0, b1, t1); prism.AppendTriangle(b0, t1, t0);
            prism.AppendTriangle(b1, b2, t2); prism.AppendTriangle(b1, t2, t1);
            prism.AppendTriangle(b2, b0, t0); prism.AppendTriangle(b2, t0, t2);

            var mesher = new PolyhedralCutCellMesher(new[] { prism }) { CutMode = PolyhedralCutMode.DirectBRep };
            Assert.True(mesher.Compute(), $"Status={mesher.Status}: {mesher.Error}");
            var cell = mesher.Result.Cells[0];
            _out.WriteLine($"x0={x0:R}, x1={x1:R}, Centroid.x={cell.Centroid.x:R}, insideX={cell.Centroid.x >= x0 && cell.Centroid.x <= x1}");
            Assert.True(cell.Centroid.x >= x0 && cell.Centroid.x <= x1,
                $"Centroid.x={cell.Centroid.x:R} lies strictly outside cell AABB [{x0:R}, {x1:R}]!");
        }

        // C18: IntrinsicTriangulation.InsertVertex silently accepts near-edge point and creates zero-area degenerate triangle
        [Fact]
        public void C18_IntrinsicTriangulation_InsertVertexNearEdge_CreatesZeroAreaTriangle()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0.5, Math.Sqrt(3) / 2.0, 0));
            m.AppendTriangle(v0, v1, v2);

            var intr = new IntrinsicTriangulation(m, 0.0);
            int nv = intr.InsertVertex(0, new Vector2d(0.5, 1e-10));
            _out.WriteLine($"InsertVertex returned nv={nv}");
            if (nv >= 0) {
                bool ok = intr.CheckConsistency(out string reason);
                double minArea = Enumerable.Range(0, intr.TriangleCount).Min(t => intr.TriangleArea(t));
                _out.WriteLine($"After InsertVertex: CheckConsistency={ok} ({reason}), minArea={minArea:G6}");
                Assert.True(ok, $"InsertVertex returned success (v={nv}) but corrupted triangulation: {reason}");
                Assert.True(minArea > 0, $"InsertVertex returned success (v={nv}) but created zero-area triangle (minArea={minArea})!");
            }
        }

        // C19: IntrinsicTriangulation.TraceEdge silently returns truncated path when walk_input exceeds 6*F0+20 steps
        [Fact]
        public void C19_IntrinsicTriangulation_TraceEdge_SilentlyTruncatesLongGeodesic()
        {
            // Clean 3-sided open triangular prism (flat cylinder, F0 = 6 -> walk_input maxSteps = 6*6 + 20 = 56!).
            // Apply valid public FlipEdge calls (winding the triangulation cleanly around the cylinder) so an intrinsic edge
            // crosses > 56 input triangles while CheckConsistency() == true and all lengths are exact.
            var cyl = new DMesh3();
            double r = 1.0, h = 1.0;
            for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; cyl.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0)); }
            for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; cyl.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h)); }
            for (int k = 0; k < 3; ++k) {
                int kn = (k + 1) % 3;
                cyl.AppendTriangle(k, kn, 3 + kn);
                cyl.AppendTriangle(k, 3 + kn, 3 + k);
            }
            var intr = new IntrinsicTriangulation(cyl, 0.0);
            // Flip each interior edge (in rounds, advancing Dehn twist around cylinder: always choose the shorter-progress or consistent direction)
            // On a 3-quad flat cylinder, the 6 interior edges alternate between 3 vertical edges and 3 diagonals.
            // Flipping the 3 edges of one parallel family shifts every edge's twist by +1/3 turn!
            int totalFlips = 0;
            // Start by identifying the 3 vertical interior edges (tail in {0,1,2}, head in {3,4,5}, length == h)
            // After flipping the 3 vertical edges, the 3 unflipped edges become the shorter family; flipping THEM winds further!
            var prevSet = new HashSet<int>();
            for (int step = 0; step < 35; ++step) {
                // Pick the 3 interior edges that were NOT flipped in the previous step (excluding boundary edges)
                var toFlip = new List<int>();
                for (int hh = 0; hh < intr.HalfedgeCount; ++hh) {
                    int tw = intr.Twin(hh);
                    if (tw < hh) continue; // boundary or duplicate
                    if (prevSet.Contains(hh)) continue;
                    // On initial step 0, flip the 3 vertical edges (length ~ h = 1.0 < diagonal sqrt(4) = 2.0)
                    if (step == 0 && intr.Length(hh) > 1.5) continue;
                    toFlip.Add(hh);
                }
                prevSet.Clear();
                foreach (int hh in toFlip) {
                    if (intr.FlipEdge(hh)) { totalFlips++; prevSet.Add(Math.Min(hh, intr.Twin(hh))); }
                }
            }
            Assert.True(intr.CheckConsistency(out string reason), $"Expected consistent intrinsic triangulation after FlipEdge, got: {reason}");
            double maxEndErr = 0, maxLen = 0;
            int worstH = -1, worstPts = 0;
            for (int hh = 0; hh < intr.HalfedgeCount; ++hh) {
                if (intr.Twin(hh) < hh) continue;
                var path = intr.TraceEdge(hh);
                Vector3d expEnd = intr.VertexPosition(intr.Head(hh));
                double err = path[path.Count - 1].Distance(expEnd);
                if (intr.Length(hh) > maxLen) maxLen = intr.Length(hh);
                if (err > maxEndErr) { maxEndErr = err; worstH = hh; worstPts = path.Count; }
            }
            _out.WriteLine($"Cyl F0={cyl.TriangleCount}, flips={totalFlips}, maxEdgeLen={maxLen:G6}, worstH={worstH}, pathPts={worstPts}, maxEndErr={maxEndErr:G8}");
            Assert.True(maxEndErr < 1e-4, $"TraceEdge silently returned a truncated path ending {maxEndErr:G8} away from Head(h) (pathPts={worstPts}, maxEdgeLen={maxLen:G6})!");
        }

        // C20: IntrinsicTriangulation.FlipToDelaunay hits silent maxFlips cutoff on clean sheared strip (HasLengthDisparity == false)
        [Fact]
        public void C20_IntrinsicTriangulation_FlipToDelaunay_SilentMaxFlipsCutoff()
        {
            // Clean flat sheared rectangular strip: bottom (i, 0, 0), top (S + i, 0.1, 0), n = 2000, S = 800
            // F = 4000, maxFlips = 100*3*4000 + 1000 = 1,201,000; HasLengthDisparity == false; unwinding shear exceeds maxFlips!
            var strip = new DMesh3();
            int n = 2000;
            double S = 800.0;
            for (int i = 0; i <= n; ++i) strip.AppendVertex(new Vector3d(i, 0, 0));
            for (int i = 0; i <= n; ++i) strip.AppendVertex(new Vector3d(S + i, 0.1, 0));
            for (int i = 0; i < n; ++i) {
                int b0 = i, b1 = i + 1, t0 = (n + 1) + i, t1 = (n + 1) + i + 1;
                strip.AppendTriangle(b0, b1, t0);
                strip.AppendTriangle(b1, t1, t0);
            }
            var intr = new IntrinsicTriangulation(strip, 0.0);
            Assert.False(intr.HasLengthDisparity);
            int flips = intr.FlipToDelaunay();
            bool isDel = intr.IsDelaunay(1e-6);
            double minCotan = Enumerable.Range(0, intr.HalfedgeCount)
                .Where(h => intr.Twin(h) > h)
                .Min(h => intr.OppositeCotan(h) + intr.OppositeCotan(intr.Twin(h)));
            _out.WriteLine($"F={intr.TriangleCount}, flips={flips}, IsDelaunay={isDel}, minCotanSum={minCotan:G8}, HasLengthDisparity={intr.HasLengthDisparity}");
            Assert.True(isDel, $"FlipToDelaunay returned silently after {flips} flips with IsDelaunay()=false (minCotanSum={minCotan:G6})!");
        }
    }
}
