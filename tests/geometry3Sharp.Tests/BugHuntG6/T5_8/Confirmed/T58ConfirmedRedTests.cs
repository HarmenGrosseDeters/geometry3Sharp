using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8.Confirmed
{
    /// <summary>
    /// Independently doubter-confirmed RED regression tests for Wave T5-8.
    /// Every test asserts a documented contract or mathematical invariant that currently fails on origin/master.
    /// Ordered by how easily ordinary everyday input encounters each defect.
    /// </summary>
    [Trait("Category", "BugHuntG6_T5_8_Confirmed")]
    public class T58ConfirmedRedTests
    {
        readonly ITestOutputHelper _out;
        public T58ConfirmedRedTests(ITestOutputHelper output) { _out = output; }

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

        // F01a: TerrainGridTin raw (w - X0)/CellSize on grid-node breaklines creates ghost vertices & zero-area world triangles (Status=Ok).
        // Reproduces on UTM X0=500000 (random campaign seed 20261431) AND on small non-UTM X0=100, CellSize=0.1.
        [Fact]
        public void F01a_TerrainGridTin_GridNodeBreakline_CreatesDegenerateWorldTriangles()
        {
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
            _out.WriteLine($"UTM seed=20261431: badTris={badCount}, first={firstBad}");
            Assert.True(badCount == 0, $"TerrainGridTin returned Status=Ok with {badCount} degenerate/inverted world triangles: {firstBad}");
        }

        // F01b: Same raw (w - X0)/CellSize cause drops breaklines along the exact east grid border g.X(NX-1), even at tiny X0=100, CellSize=0.1!
        [Fact]
        public void F01b_TerrainGridTin_ExactBorderBreakline_SilentlyDroppedOnDecimalCellSize()
        {
            // Reproduces even at tiny non-UTM origin X0 = 100.0, CellSize = 0.1, NX = 5!
            var g = MakeGrid(5, 5, 100.0, 0.0, 0.1, (x, y) => 10.0);
            double xEast = g.X(4); // exact east border 100.4; (100.4 - 100.0) / 0.1 = 4.000000000000057 > 4
            var bl = new TerrainBreakline(new[] { new Vector2d(xEast, g.Y(0)), new Vector2d(xEast, g.Y(4)) });
            var op = new TerrainGridTin { Grid = g, Epsilon = 0.05, Breaklines = new List<TerrainBreakline> { bl } };
            Assert.True(op.Compute(), $"Status={op.Status}: {op.Message}");
            _out.WriteLine($"X0=100, cell=0.1, xEast={xEast:R}, (xEast-X0)/cell={(xEast - g.X0) / g.CellSize:R}, Dropped={op.DroppedBreaklineSegments}, BreaklineEdges={op.BreaklineEdges.Count}");
            Assert.Equal(0, op.DroppedBreaklineSegments);
            Assert.NotEmpty(op.BreaklineEdges);
        }

        // F02: TerrainGreedyTIN.AchievedError is stale/over-reported when RemoveVertices=true replaces the worst pre-removal triangle.
        [Fact]
        public void F02_TerrainGreedyTIN_RemoveVertices_AchievedErrorStale()
        {
            var rng = new Random(23);
            double f1 = 0.25 + 0.5 * rng.NextDouble(), f2 = 0.25 + 0.5 * rng.NextDouble();
            var g = MakeGrid(12, 12, 0, 0, 1.0, (x, y) => 2.5 * Math.Sin(x * f1) * Math.Cos(y * f2) + 0.3 * x);
            var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = 0.15, RemoveVertices = true };
            Assert.True(op.Compute());

            T58IndependentChecker.CheckTerrainTin(g, op.Result, 1e9, false, out double actualNodeErr, out _);
            _out.WriteLine($"AchievedError={op.AchievedError:G9}, actualMaxNodeErr={actualNodeErr:G9}, Removed={op.RemovedVertices}");
            Assert.True(Math.Abs(op.AchievedError - actualNodeErr) < 1e-6,
                $"AchievedError={op.AchievedError:G9} violates contract (actual max vertical node distance is {actualNodeErr:G9})!");
        }

        // F03: TerrainGreedyTIN CancelF returning true during RemoveVertices causes Compute() to silently return true (with non-compact Result).
        [Fact]
        public void F03_TerrainGreedyTIN_CancelDuringRemoveVertices_ReturnsTrue()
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
            Assert.False(ok, "Compute() silently returned true despite CancelF returning true during RemoveVertices!");
        }

        // F04: PassageWrap CancelF tripping during SimplifyWithin swallows OperationCanceledException and silently returns Status=Success.
        [Fact]
        public void F04_PassageWrap_CancelDuringSimplifyWithin_ReturnsSuccess()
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

        // F05: MeshSweepCollision SolidParts=true with valid Options.TimeLimit=0.0 silently returns NoCollision for a nested solid.
        [Fact]
        public void F05_MeshSweepCollision_SolidPartsTimeLimitZero_ReturnsNoCollision()
        {
            var inner = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var sweep = new MeshSweepCollision(inner, Vector3d.Zero, outer) {
                SolidParts = true,
                ExactCertification = true
            };
            sweep.Options.TimeLimit = 0.0; // valid per CcdOptions.IsValid()
            var st = sweep.Compute();
            _out.WriteLine($"TimeLimit=0 nested cubes: Status={st}, TOI={sweep.EarliestTimeOfImpact}, Contacts={sweep.Contacts.Count}");
            Assert.Equal(MeshSweepStatus.Collision, st);
            Assert.Equal(0.0, sweep.EarliestTimeOfImpact);
            Assert.NotEmpty(sweep.Contacts);
        }

        // F06: TerrainVolumeDifference zeroTol vertex-snapping breaks linearity -> CutArea + FillArea > OverlapArea (+67%).
        [Fact]
        public void F06_TerrainVolumeDifference_ZeroTolSnapping_DoubleCountsArea()
        {
            double r = 2.0;
            var before = new DMesh3();
            int a0 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2), r * Math.Sin(Math.PI / 2), 0));
            int a1 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2 + 2 * Math.PI / 3), r * Math.Sin(Math.PI / 2 + 2 * Math.PI / 3), 0));
            int a2 = before.AppendVertex(new Vector3d(r * Math.Cos(Math.PI / 2 + 4 * Math.PI / 3), r * Math.Sin(Math.PI / 2 + 4 * Math.PI / 3), 0));
            before.AppendTriangle(a0, a1, a2);

            double zeroTolApprox = 1e-10 * Math.Max(1.0, before.CachedBounds.MaxDim);
            double slope = 1.4 * zeroTolApprox;
            var after = new DMesh3();
            double ang0 = -Math.PI / 2;
            int b0 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0), r * Math.Sin(ang0), slope * r * Math.Cos(ang0)));
            int b1 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0 + 2 * Math.PI / 3), r * Math.Sin(ang0 + 2 * Math.PI / 3), slope * r * Math.Cos(ang0 + 2 * Math.PI / 3)));
            int b2 = after.AppendVertex(new Vector3d(r * Math.Cos(ang0 + 4 * Math.PI / 3), r * Math.Sin(ang0 + 4 * Math.PI / 3), slope * r * Math.Cos(ang0 + 4 * Math.PI / 3)));
            after.AppendTriangle(b0, b1, b2);

            var op = new TerrainVolumeDifference(before, after);
            Assert.True(op.Compute());
            _out.WriteLine($"OverlapArea={op.OverlapArea:G10}, FillArea={op.FillArea:G10}, CutArea={op.CutArea:G10}, Sum={op.FillArea + op.CutArea:G10}");
            Assert.True(op.CutArea + op.FillArea <= op.OverlapArea + 1e-9,
                $"CutArea ({op.CutArea:G9}) + FillArea ({op.FillArea:G9}) = {op.CutArea + op.FillArea:G9} exceeds OverlapArea ({op.OverlapArea:G9})!");
        }

        // F07: TerrainVolumeDifference unreferenced far vertex bypasses TerrainInputRange.Check yet pollutes CachedBounds/zeroTol -> FillVolume == 0.
        [Fact]
        public void F07_TerrainVolumeDifference_UnreferencedFarVertex_ZeroesRealVolume()
        {
            var before = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.0).BuildMesh();
            var after = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.001).BuildMesh(); // exact FillVolume = 0.004
            before.AppendVertex(new Vector3d(1e10, 0, 0)); // unreferenced vertex (not part of any triangle)

            var op = new TerrainVolumeDifference(before, after);
            Assert.True(op.Compute());
            _out.WriteLine($"FillVolume={op.FillVolume:G10} (expected 0.004), OverlapArea={op.OverlapArea:G10}");
            Assert.InRange(op.FillVolume, 0.00399, 0.00401);
        }

        // F08: TerrainSafetyLines PointHashGrid2d strict `<` with absorbed MathUtil.Epsilon skips NoDataValue=-9999 edge on a normal 1m HeightGrid.
        [Fact]
        public void F08_TerrainSafetyLines_ExactRadiusPointSource_MissesNoDataOnRegularGrid()
        {
            // Regular 1m HeightGrid on [0, 10] x [0, 10], point source at (0, 0, 0), SafetyDistance = 5.0.
            // Vertex (6, 0) has NoDataValue = -9999: its nearest edge (5,0)-(6,0) has midpoint (5.5, 0),
            // exact distance 5.5 == reach (5.0) + 0.5 * edgeLen (0.5). has_outliers misses it due to strict `<`,
            // while refine_near_sources splits and refines the -9999 spike edge anyway!
            var g = MakeGrid(11, 11, 0, 0, 1.0, (x, y) => (Math.Abs(x - 6.0) < 1e-9 && Math.Abs(y) < 1e-9) ? -9999.0 : 0.0);
            var mesh = g.BuildMesh();

            var op = new TerrainSafetyLines(mesh, Array.Empty<int>(), 5.0) {
                SourcePoints = new List<Vector3d> { new Vector3d(0, 0, 0) },
                Mode = TerrainSafetyLines.Modes.Horizontal,
                NoDataValue = -9999.0
            };
            bool ok = op.Compute();
            _out.WriteLine($"ok={ok}, Status={op.Status}, Outliers={op.OutlierVertices.Count}, Lines={op.Lines.Count}, RefinedTris={op.RefinedTerrain?.TriangleCount}");
            Assert.False(ok, "TerrainSafetyLines returned Status=Success while skipping a NoDataValue=-9999 vertex on an edge refined by refine_near_sources!");
            Assert.Equal(TerrainSafetyLines.Statuses.NoDataVertex, op.Status);
        }

        // F09: IntrinsicTriangulation.FlipToDelaunay hits undocumented maxFlips cap and silently returns non-Delaunay (negative cotan weights).
        [Fact]
        public void F09_IntrinsicTriangulation_FlipToDelaunay_SilentMaxFlipsCutoff()
        {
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

        // F10: IntrinsicTriangulation.TraceEdge discards walk_input failure and silently returns truncated polyline past 6*F0+20 crossings.
        [Fact]
        public void F10_IntrinsicTriangulation_TraceEdge_SilentlyTruncatesLongGeodesic()
        {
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
            int totalFlips = 0;
            var prevSet = new HashSet<int>();
            for (int step = 0; step < 35; ++step) {
                var toFlip = new List<int>();
                for (int hh = 0; hh < intr.HalfedgeCount; ++hh) {
                    int tw = intr.Twin(hh);
                    if (tw < hh) continue;
                    if (prevSet.Contains(hh)) continue;
                    if (step == 0 && intr.Length(hh) > 1.5) continue;
                    toFlip.Add(hh);
                }
                prevSet.Clear();
                foreach (int hh in toFlip)
                    if (intr.FlipEdge(hh)) { totalFlips++; prevSet.Add(Math.Min(hh, intr.Twin(hh))); }
            }
            Assert.True(intr.CheckConsistency(out string reason), $"Expected consistent intrinsic triangulation, got: {reason}");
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
            Assert.True(maxEndErr < 1e-4, $"TraceEdge silently returned a truncated path ending {maxEndErr:G8} away from Head(h) (pathPts={worstPts})!");
        }

        // F11 (extra confirmed beyond top-10 report cap): TerrainSafetyLines empty-certificate contract violated when MaxCertifyRelaxations == 0.
        [Fact]
        public void F11_TerrainSafetyLines_EmptyCertificateWithZeroMaxCertifyRelaxations()
        {
            var m = MakeGrid(5, 5, 0, 0, 1.0, (x, y) => 0.0).BuildMesh();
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
    }
}
