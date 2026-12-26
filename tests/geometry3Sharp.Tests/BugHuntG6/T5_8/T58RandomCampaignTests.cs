using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8
{
    /// <summary>
    /// Step 3 fixed-seed random everyday campaign for Wave T5-8 (only the 10 specified classes, in order):
    ///   1. TerrainVolumeDifference, TerrainGridTin, TerrainGreedyTIN, TerrainSafetyLines (skip #4045)
    ///   2. ConvexHull3, MeshSweepCollision, ContinuousCollision
    ///   3. PassageWrap, PolyhedralCutCellMesher
    ///   4. IntrinsicTriangulation
    /// Enforces a per-case timeout, compares actual geometric content via T58IndependentChecker,
    /// prints exact totals (run, right, refused by reason, timed out, silently wrong), and logs a
    /// separate 1-line NaN/extreme-number probe (not findings).
    /// </summary>
    [Trait("Category", "BugHuntG6_T5_8_Campaign")]
    public class T58RandomCampaignTests
    {
        const int PerCaseTimeoutMs = 8000;
        readonly ITestOutputHelper _out;
        public T58RandomCampaignTests(ITestOutputHelper output) { _out = output; }

        enum OutcomeKind { Right, Refused, SilentWrong }
        struct CaseOutcome
        {
            public OutcomeKind Kind;
            public string Category;
            public string Detail;
            public static CaseOutcome Ok() => new CaseOutcome { Kind = OutcomeKind.Right };
            public static CaseOutcome Refused(string reason) => new CaseOutcome { Kind = OutcomeKind.Refused, Category = reason };
            public static CaseOutcome Silent(string cat, string detail) => new CaseOutcome { Kind = OutcomeKind.SilentWrong, Category = cat, Detail = detail };
        }

        sealed class CampaignStats
        {
            public int Run, Right, TimedOut, SilentlyWrong;
            public Dictionary<string, int> RefusedByReason = new Dictionary<string, int>();
            public Dictionary<string, int> SilentByCategory = new Dictionary<string, int>();
            public List<string> SilentSamples = new List<string>();

            public void RecordRight() { Run++; Right++; }
            public void RecordTimeout(ITestOutputHelper o, string label) { Run++; TimedOut++; o.WriteLine($"[TIMEOUT] {label}"); }
            public void RecordRefusal(string reason)
            {
                Run++;
                if (!RefusedByReason.ContainsKey(reason)) RefusedByReason[reason] = 0;
                RefusedByReason[reason]++;
            }
            public void RecordSilent(string cat, string detail)
            {
                Run++; SilentlyWrong++;
                if (!SilentByCategory.ContainsKey(cat)) SilentByCategory[cat] = 0;
                SilentByCategory[cat]++;
                if (SilentByCategory[cat] <= 3) SilentSamples.Add($"[{cat}] {detail}");
            }
            public void Print(ITestOutputHelper o, string title)
            {
                o.WriteLine($"=== {title} ===");
                o.WriteLine($"run={Run} right={Right} refused={RefusedByReason.Values.Sum()} timedOut={TimedOut} silentlyWrong={SilentlyWrong}");
                if (RefusedByReason.Count > 0) {
                    o.WriteLine("Refused by reason:");
                    foreach (var kv in RefusedByReason.OrderByDescending(x => x.Value))
                        o.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                }
                if (SilentByCategory.Count > 0) {
                    o.WriteLine("Silently wrong by category:");
                    foreach (var kv in SilentByCategory.OrderByDescending(x => x.Value))
                        o.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                    o.WriteLine("Samples:");
                    foreach (var s in SilentSamples) o.WriteLine("  " + s);
                }
            }
        }

        void ExecWithTimeout(CampaignStats stats, string label, Func<CaseOutcome> work, int timeoutMs = PerCaseTimeoutMs)
        {
            try {
                var task = Task.Run(work);
                if (!task.Wait(timeoutMs)) { stats.RecordTimeout(_out, label); return; }
                var res = task.Result;
                if (res.Kind == OutcomeKind.Right) stats.RecordRight();
                else if (res.Kind == OutcomeKind.Refused) stats.RecordRefusal(res.Category);
                else stats.RecordSilent(res.Category, $"{label}: {res.Detail}");
            } catch (AggregateException ae) {
                var ex = ae.InnerException ?? ae;
                stats.RecordRefusal($"UncaughtException:{ex.GetType().Name}:{Short(ex.Message)}");
            } catch (Exception ex) {
                stats.RecordRefusal($"UncaughtException:{ex.GetType().Name}:{Short(ex.Message)}");
            }
        }

        static string Short(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            s = s.Replace('\r', ' ').Replace('\n', ' ').Trim();
            return s.Length > 72 ? s.Substring(0, 72) : s;
        }

        static double Rand(Random r, double lo, double hi) => lo + r.NextDouble() * (hi - lo);

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d c = 0.5 * (min + max), ext = 0.5 * (max - min);
            return new TrivialBox3Generator { Box = new Box3d(c, ext) }.Generate().MakeDMesh();
        }

        static HeightGrid MakeGrid(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> zf)
        {
            var g = new HeightGrid(new double[nx * ny], nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                g[i, j] = zf(g.X(i), g.Y(j));
            return g;
        }

        static DMesh3 PermuteFromZUp(DMesh3 src, TerrainUpAxis up)
        {
            if (up == TerrainUpAxis.Z) return src;
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices()) {
                var p = m.GetVertex(v);
                // inverse of PermuteToZUp: Y-up=(y,z,x), X-up=(z,x,y)
                m.SetVertex(v, up == TerrainUpAxis.Y ? new Vector3d(p.y, p.z, p.x) : new Vector3d(p.z, p.x, p.y));
            }
            return m;
        }

        [Fact]
        public void T58_RunFullRandomCampaign()
        {
            var stats = new CampaignStats();
            const int BaseSeed = 20261226;

            // =========================================================================
            // 1. TERRAIN: TerrainVolumeDifference, TerrainGridTin, TerrainGreedyTIN, TerrainSafetyLines
            // =========================================================================
            RunTerrainVolumeCampaign(stats, BaseSeed + 100);
            RunTerrainGridTinCampaign(stats, BaseSeed + 200);
            RunTerrainGreedyTinCampaign(stats, BaseSeed + 300);
            RunTerrainSafetyLinesCampaign(stats, BaseSeed + 400);

            // =========================================================================
            // 2. HULL & COLLISION: ConvexHull3, MeshSweepCollision, ContinuousCollision
            // =========================================================================
            RunConvexHull3Campaign(stats, BaseSeed + 500);
            RunContinuousCollisionCampaign(stats, BaseSeed + 600);
            RunMeshSweepCollisionCampaign(stats, BaseSeed + 700);

            // =========================================================================
            // 3. WRAP & CUT-CELL: PassageWrap, PolyhedralCutCellMesher
            // =========================================================================
            RunPassageWrapCampaign(stats, BaseSeed + 800);
            RunPolyhedralCutCellCampaign(stats, BaseSeed + 900);

            // =========================================================================
            // 4. INTRINSIC: IntrinsicTriangulation
            // =========================================================================
            RunIntrinsicCampaign(stats, BaseSeed + 1000);

            stats.Print(_out, "Wave T5-8 Full Random Campaign (seed=20261226)");
            RunNanExtremeProbe();
        }

        // ---------------- 1A. TerrainVolumeDifference ----------------
        void RunTerrainVolumeCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 25; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"TerrainVol_{seed}", () => {
                    var rng = new Random(seed);
                    var up = (TerrainUpAxis)(i % 3);
                    double ox = (i % 5 == 0) ? 500000.0 : Rand(rng, -20, 20);
                    double oy = Rand(rng, -20, 20);
                    double cell = Rand(rng, 0.5, 3.0);
                    int nx = rng.Next(4, 8), ny = rng.Next(4, 8);
                    double a0 = Rand(rng, -5, 5), ax = Rand(rng, -0.5, 0.5), ay = Rand(rng, -0.5, 0.5);
                    double b0 = Rand(rng, -5, 5), bx = Rand(rng, -0.5, 0.5), by = Rand(rng, -0.5, 0.5);
                    bool ridged = (i % 2 == 1);
                    double cx = ox + 0.5 * (nx - 1) * cell;

                    var mA = MakeGrid(nx, ny, ox, oy, cell, (x, y) => a0 + ax * (x - ox) + ay * (y - oy) + (ridged ? 0.4 * Math.Abs(x - cx) : 0)).BuildMesh();
                    double shiftX = (i % 4 == 0) ? cell * 1.3 : 0.0;
                    var mB = MakeGrid(nx, ny, ox + shiftX, oy, cell, (x, y) => b0 + bx * (x - ox) + by * (y - oy) + (ridged ? -0.3 * Math.Abs(y - oy - cell) : 0)).BuildMesh();
                    mA = PermuteFromZUp(mA, up);
                    mB = PermuteFromZUp(mB, up);

                    var op = new TerrainVolumeDifference(mA, mB) { UpAxis = up };
                    if (!op.Compute()) return CaseOutcome.Refused($"TerrainVol:ComputeFalse(ov={op.BeforeOverlaps}/{op.AfterOverlaps})");
                    string err = T58IndependentChecker.CheckTerrainVolumeDifference(mA, mB, up, op);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("TerrainVol_Mismatch", err);
                });
            }

            // Targeted probe: unreferenced far vertex distorting CachedBounds/zeroTol in TerrainVolumeDifference
            ExecWithTimeout(stats, "TerrainVol_UnreferencedFarVertex", () => {
                var a = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.0).BuildMesh();
                var b = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.0 + 1e-3).BuildMesh(); // exact FillVolume = 4 * 1e-3 = 0.004
                a.AppendVertex(new Vector3d(1e10, 0, 0)); // unreferenced vertex!
                var op = new TerrainVolumeDifference(a, b);
                if (!op.Compute()) return CaseOutcome.Refused("TerrainVol_UnrefFar:False");
                string err = T58IndependentChecker.CheckTerrainVolumeDifference(a, b, TerrainUpAxis.Z, op, relTol: 1e-3, absTol: 1e-5);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("TerrainVol_UnrefFarVertex_PoisonsZeroTol", err);
            });

            // Targeted probe: unreferenced NaN vertex in Before/After
            ExecWithTimeout(stats, "TerrainVol_UnreferencedNaNVertex", () => {
                var a = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 10.0).BuildMesh();
                var b = MakeGrid(3, 3, 0, 0, 1.0, (x, y) => 11.0).BuildMesh();
                a.AppendVertex(new Vector3d(double.NaN, 0, 0));
                var op = new TerrainVolumeDifference(a, b);
                if (!op.Compute()) return CaseOutcome.Refused("TerrainVol_UnrefNaN:False");
                if (double.IsNaN(op.FillVolume) || Math.Abs(op.FillVolume - 4.0) > 1e-5)
                    return CaseOutcome.Silent("TerrainVol_UnrefNaN_CorruptsResult", $"FillVolume={op.FillVolume} (expected 4.0)");
                return CaseOutcome.Ok();
            });
        }

        // ---------------- 1B. TerrainGridTin ----------------
        void RunTerrainGridTinCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 25; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"TerrainGridTin_{seed}", () => {
                    var rng = new Random(seed);
                    double ox = (i % 5 == 0) ? 500000.0 : Rand(rng, -50, 50);
                    double oy = Rand(rng, -50, 50);
                    double cell = Rand(rng, 0.5, 2.0);
                    int nx = rng.Next(7, 13), ny = rng.Next(7, 13);
                    double eps = Rand(rng, 0.02, 0.2);
                    double cx = ox + 0.5 * (nx - 1) * cell, cy = oy + 0.5 * (ny - 1) * cell;
                    bool hasHole = (i % 3 == 0);

                    var g = MakeGrid(nx, ny, ox, oy, cell, (x, y) => {
                        if (hasHole && Math.Abs(x - cx) < 0.7 * cell && Math.Abs(y - cy) < 0.7 * cell) return double.NaN;
                        return 10.0 + 0.3 * (x - ox) - 0.2 * (y - oy) + 1.5 * Math.Sin((x - ox) / (2 * cell)) * Math.Cos((y - oy) / (2 * cell));
                    });
                    var op = new TerrainGridTin { Grid = g, Epsilon = eps };
                    if (i % 4 == 1) {
                        op.Breaklines = new List<TerrainBreakline> {
                            new TerrainBreakline(new[] { new Vector2d(ox + cell, oy + cell), new Vector2d(ox + (nx - 2) * cell, oy + cell) })
                        };
                    }
                    if (!op.Compute()) return CaseOutcome.Refused($"TerrainGridTin:{op.Status}:{Short(op.Message)}");
                    string err = T58IndependentChecker.CheckTerrainTin(g, op.Result, eps, true, out double ne, out double se);
                    if (err != "") return CaseOutcome.Silent("TerrainGridTin_Mismatch", $"{err} (repSurf={op.SurfaceError:G6}, repNode={op.NodeError:G6})");
                    if (se > op.SurfaceError + 1e-5)
                        return CaseOutcome.Silent("TerrainGridTin_UnderreportedSurfaceError", $"measuredSurf={se:G8} > reported SurfaceError={op.SurfaceError:G8}");
                    return CaseOutcome.Ok();
                });
            }

            // Targeted probe: two crossing FromInput breaklines where breakline 0 splits during refinement (precedence bug?)
            ExecWithTimeout(stats, "TerrainGridTin_CrossingFromInputPrecedence", () => {
                // Curved hill so breakline 0 gets split during refinement, while breakline 1 crosses it at (5,5)!
                var g = MakeGrid(11, 11, 0, 0, 1.0, (x, y) => 2.0 * Math.Sin(x * 0.5) * Math.Sin(y * 0.5));
                double zMid = g[5, 5];
                // Breakline 0 (GIVEN FIRST!): along y=5 from x=1 to x=9 with survey height z0 = zMid + 0.04
                // Breakline 1 (GIVEN SECOND!): along x=5 from y=1 to y=9 with survey height z1 = zMid - 0.04
                // Both within Epsilon=0.1 so both are valid FromInput breaklines; doc says "the one given first wins at the common vertex"!
                double z0 = zMid + 0.04, z1 = zMid - 0.04;
                var bl0 = new TerrainBreakline(new[] { new Vector3d(1, 5, g[1, 5] + 0.04), new Vector3d(9, 5, g[9, 5] + 0.04) }, TerrainBreaklineHeights.FromInput);
                // Put exact point at (5,5) on bl0? Actually crossing at midpoint (5,5) where z0(5,5) = avg = 0.5*(g[1,5]+g[9,5])+0.04
                // Even cleaner: flat plane z=0 so linear interpolation along bl0 is exact constant +0.04 and along bl1 is exact constant -0.04!
                var flat = MakeGrid(11, 11, 0, 0, 1.0, (x, y) => (x > 2 && x < 4 && y > 4 && y < 6) ? 1.0 : 0.0); // bump on bl0 at x=3 forces bl0 to split!
                bl0 = new TerrainBreakline(new[] { new Vector3d(1, 5, 0.04), new Vector3d(9, 5, 0.04) }, TerrainBreaklineHeights.FromInput);
                var bl1 = new TerrainBreakline(new[] { new Vector3d(5, 1, -0.04), new Vector3d(5, 9, -0.04) }, TerrainBreaklineHeights.FromInput);
                var op = new TerrainGridTin { Grid = flat, Epsilon = 0.1, Breaklines = new List<TerrainBreakline> { bl0, bl1 } };
                if (!op.Compute()) return CaseOutcome.Refused($"CrossingFromInput:{op.Status}:{Short(op.Message)}");
                // Find vertex at (5,5) in op.Result
                foreach (int v in op.Result.VertexIndices()) {
                    Vector3d p = op.Result.GetVertex(v);
                    if (Math.Abs(p.x - 5.0) < 1e-6 && Math.Abs(p.y - 5.0) < 1e-6) {
                        if (Math.Abs(p.z - 0.04) > 1e-4)
                            return CaseOutcome.Silent("TerrainGridTin_CrossingBreaklinePrecedenceLost", $"Crossing vertex (5,5) got z={p.z:G6}, expected bl0 z=0.04 (bl1 z=-0.04 won after split!)");
                        return CaseOutcome.Ok();
                    }
                }
                return CaseOutcome.Silent("TerrainGridTin_CrossingVertexMissing", "No vertex at (5,5)!");
            });
        }

        // ---------------- 1C. TerrainGreedyTIN ----------------
        void RunTerrainGreedyTinCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 20; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"TerrainGreedyTIN_{seed}", () => {
                    var rng = new Random(seed);
                    int nx = rng.Next(7, 15), ny = rng.Next(7, 15);
                    double cell = Rand(rng, 0.5, 2.5);
                    double eps = Rand(rng, 0.02, 0.15);
                    bool removeV = (i % 2 == 1);
                    var g = MakeGrid(nx, ny, Rand(rng, -10, 10), Rand(rng, -10, 10), cell,
                        (x, y) => 2.0 * Math.Sin(x * 0.4) + 1.5 * Math.Cos(y * 0.35) + 0.1 * x);
                    var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) {
                        MaxError = eps, RemoveVertices = removeV
                    };
                    if (!op.Compute()) return CaseOutcome.Refused("TerrainGreedyTIN:False");
                    string err = T58IndependentChecker.CheckTerrainTin(g, op.Result, eps, false, out double ne, out _);
                    if (err != "") return CaseOutcome.Silent("TerrainGreedyTIN_NodeErrorExceeded", $"{err} (AchievedError={op.AchievedError:G7}, removeV={removeV})");
                    if (ne > op.AchievedError + 1e-6)
                        return CaseOutcome.Silent("TerrainGreedyTIN_UnderreportedAchievedError", $"measuredNodeErr={ne:G8} > AchievedError={op.AchievedError:G8}");
                    return CaseOutcome.Ok();
                });
            }

            // Targeted probe: CancelF trips during RemoveVertices -> does Compute() silently return true?
            ExecWithTimeout(stats, "TerrainGreedyTIN_CancelDuringRemove", () => {
                var g = MakeGrid(15, 15, 0, 0, 1.0, (x, y) => 3.0 * Math.Sin(x * 0.4) * Math.Cos(y * 0.4));
                int calls = 0;
                bool inRemove = false;
                // Count how many CancelF calls happen without RemoveVertices, then cancel right after!
                var probe = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = 0.05, RemoveVertices = false, CancelF = () => { calls++; return false; } };
                probe.Compute();
                int insertCalls = calls;
                int c2 = 0;
                var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) {
                    MaxError = 0.05, RemoveVertices = true,
                    CancelF = () => { c2++; if (c2 > insertCalls + 1) { inRemove = true; return true; } return false; }
                };
                bool ok = op.Compute();
                if (inRemove && ok)
                    return CaseOutcome.Silent("TerrainGreedyTIN_CancelDuringRemove_ReturnsTrue", $"CancelF returned true during RemoveVertices (call {c2} > {insertCalls}), yet Compute() returned true!");
                return ok ? CaseOutcome.Ok() : CaseOutcome.Refused("TerrainGreedyTIN_Cancel:False");
            });

            // Targeted probe: MaxError = double.NaN
            ExecWithTimeout(stats, "TerrainGreedyTIN_MaxErrorNaN", () => {
                var g = MakeGrid(9, 9, 0, 0, 1.0, (x, y) => 5.0 * Math.Sin(x * 0.6));
                var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = double.NaN };
                bool ok = op.Compute();
                if (ok) return CaseOutcome.Silent("TerrainGreedyTIN_NaNMaxError_ReturnsTrue", $"MaxError=NaN returned true with {op.Result.TriangleCount} tris and AchievedError={op.AchievedError:G6}");
                return CaseOutcome.Refused("TerrainGreedyTIN_NaN:False");
            });
        }

        // ---------------- 1D. TerrainSafetyLines ----------------
        void RunTerrainSafetyLinesCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 20; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"TerrainSafety_{seed}", () => {
                    var rng = new Random(seed);
                    bool guar = (i % 2 == 1);
                    double slopeX = Rand(rng, -0.6, 0.6), slopeY = Rand(rng, -0.4, 0.4);
                    bool vFold = (i % 4 == 3);
                    double foldSlope = Rand(rng, 0.3, 0.8);
                    var m = MakeGrid(19, 19, 0, 0, 1.0, (x, y) => vFold ? foldSlope * Math.Abs(x - 9.0) : slopeX * x + slopeY * y).BuildMesh();
                    int svid = 9 + 19 * 9;
                    Vector3d sPt = m.GetVertex(svid);
                    double sd = Rand(rng, 2.0, 4.5);

                    var op = new TerrainSafetyLines(m, new[] { svid }, sd) {
                        Mode = guar ? TerrainSafetyLines.Modes.Guaranteed : TerrainSafetyLines.Modes.Horizontal,
                        Tolerance = 0.05,
                        ExcessTolerance = 0.3,
                        RequireCertified = guar
                    };
                    if (!op.Compute()) return CaseOutcome.Refused($"TerrainSafety({op.Mode}):{op.Status}:{Short(op.Error)}");
                    // On flat tilted plane or symmetric V-fold centered at source x=9, shortest geodesic from (9,9,0) to (x,y,z) is exact 3D Euclidean!
                    string err = T58IndependentChecker.CheckTerrainSafetyLines(new[] { sPt }, sd, op, p => (p - sPt).Length);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent($"TerrainSafety_{op.Mode}_Mismatch", err);
                });
            }

            // Targeted probe: TerrainSafetyLines reuse after invalid vertex id in ctor
            ExecWithTimeout(stats, "TerrainSafety_ReuseAfterInvalidCtorVertex", () => {
                var m = MakeGrid(11, 11, 0, 0, 1.0, (x, y) => 0.0).BuildMesh();
                var op = new TerrainSafetyLines(m, new[] { 999999 }, 2.0);
                bool ok1 = op.Compute(); // fails InvalidInput
                op.SourcePoints = new List<Vector3d> { new Vector3d(5, 5, 0) };
                bool ok2 = op.Compute();
                if (!ok1 && !ok2 && op.Status == TerrainSafetyLines.Statuses.InvalidInput)
                    return CaseOutcome.Silent("TerrainSafety_StaleInvalidVertexFlag", $"After fixing SourcePoints, second Compute() still failed with {op.Status}: {op.Error}");
                return ok2 ? CaseOutcome.Ok() : CaseOutcome.Refused($"TerrainSafety_Reuse:{op.Status}");
            });
        }

        // ---------------- 2A. ConvexHull3 ----------------
        void RunConvexHull3Campaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 35; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"ConvexHull3_{seed}", () => {
                    var rng = new Random(seed);
                    int n = (i < 10) ? rng.Next(10, 40) : (i < 20 ? 64 + (i % 3) : rng.Next(70, 120));
                    var pts = new List<Vector3d>(n);
                    bool lattice = (i % 3 == 0);
                    bool shifted = (i % 7 == 0);
                    Vector3d shift = shifted ? new Vector3d(500000, -10000, 20000) : Vector3d.Zero;
                    for (int k = 0; k < n; ++k) {
                        if (lattice)
                            pts.Add(shift + new Vector3d(rng.Next(-3, 4), rng.Next(-3, 4), rng.Next(-3, 4)));
                        else
                            pts.Add(shift + new Vector3d(Rand(rng, -10, 10), Rand(rng, -10, 10), Rand(rng, -10, 10)));
                    }
                    // Add -0.0 duplicate on some cases
                    if (i % 4 == 0) pts.Add(new Vector3d(-0.0, 0.0, -0.0) + shift);
                    bool merge = (i % 5 != 0);
                    var hull = new ConvexHull3(pts) { MergeCoplanarFaces = merge };
                    if (!hull.Compute()) return CaseOutcome.Refused($"ConvexHull3:{hull.Status}:{Short(hull.Error)}");
                    string err = T58IndependentChecker.CheckConvexHull3(pts, hull, checkAllExtreme: merge);
                    if (err != "") return CaseOutcome.Silent("ConvexHull3_Mismatch", err);
                    // Also check permutation invariance when MergeCoplanarFaces==true
                    if (merge && i % 5 == 1) {
                        var rev = pts.AsEnumerable().Reverse().ToList();
                        var h2 = new ConvexHull3(rev) { MergeCoplanarFaces = true };
                        if (!h2.Compute() || h2.HullVertices.Length != hull.HullVertices.Length || h2.HullTriangles.Length != hull.HullTriangles.Length)
                            return CaseOutcome.Silent("ConvexHull3_PermutationMismatch", $"v={hull.HullVertices.Length}/{h2.HullVertices.Length}, t={hull.HullTriangles.Length}/{h2.HullTriangles.Length}");
                    }
                    return CaseOutcome.Ok();
                });
            }
        }

        // ---------------- 2B. ContinuousCollision ----------------
        void RunContinuousCollisionCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 60; ++i) {
                int seed = baseSeed + i;
                bool isVT = (i % 2 == 0);
                ExecWithTimeout(stats, $"CCD_{(isVT ? "VT" : "EE")}_{seed}", () => {
                    var rng = new Random(seed);
                    bool withSep = (i % 4 == 1);
                    bool shifted = (i % 10 == 0);
                    Vector3d sh = shifted ? new Vector3d(500000, -25000, 10000) : Vector3d.Zero;
                    var opts = new CcdOptions {
                        MinSeparation = withSep ? Rand(rng, 0.01, 0.2) : 0.0,
                        TimeLimit = (i % 6 == 0) ? Rand(rng, 0.2, 0.9) : 1.0
                    };
                    Vector3d RV(double r) => sh + new Vector3d(Rand(rng, -r, r), Rand(rng, -r, r), Rand(rng, -r, r));
                    if (isVT) {
                        Vector3d a0 = RV(2), b0 = RV(2), c0 = RV(2), p0 = RV(2);
                        Vector3d a1 = a0 + (RV(1) - sh), b1 = b0 + (RV(1) - sh), c1 = c0 + (RV(1) - sh);
                        // Aim p1 across triangle center on half the cases so we get rich hits AND misses
                        Vector3d p1 = (i % 4 == 0) ? ((a1 + b1 + c1) / 3.0 - (p0 - (a0 + b0 + c0) / 3.0)) : (p0 + (RV(3) - sh));
                        var res = ContinuousCollision.VertexTriangle(p0, a0, b0, c0, p1, a1, b1, c1, opts);
                        if (res.Status == CcdStatus.InvalidInput || res.Status == CcdStatus.IterationLimit)
                            return CaseOutcome.Refused($"CCD_VT:{res.Status}");
                        string err = T58IndependentChecker.CheckContinuousCollisionVT(p0, a0, b0, c0, p1, a1, b1, c1, opts, res);
                        return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("CCD_VT_Mismatch", err);
                    } else {
                        Vector3d a0 = RV(2), b0 = RV(2), c0 = RV(2), d0 = RV(2);
                        Vector3d a1 = a0 + (RV(2) - sh), b1 = b0 + (RV(2) - sh), c1 = c0 + (RV(2) - sh), d1 = d0 + (RV(2) - sh);
                        var res = ContinuousCollision.EdgeEdge(a0, b0, c0, d0, a1, b1, c1, d1, opts);
                        if (res.Status == CcdStatus.InvalidInput || res.Status == CcdStatus.IterationLimit)
                            return CaseOutcome.Refused($"CCD_EE:{res.Status}");
                        string err = T58IndependentChecker.CheckContinuousCollisionEE(a0, b0, c0, d0, a1, b1, c1, d1, opts, res);
                        return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("CCD_EE_Mismatch", err);
                    }
                });
            }
        }

        // ---------------- 2C. MeshSweepCollision ----------------
        void RunMeshSweepCollisionCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 25; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"MeshSweep_{seed}", () => {
                    var rng = new Random(seed);
                    bool solidParts = (i % 3 == 0);
                    bool exactCert = (i % 2 == 0);
                    bool collectAll = (i % 5 == 0);
                    Vector3d minA = new Vector3d(Rand(rng, -2, 2), Rand(rng, -2, 2), Rand(rng, -2, 2));
                    Vector3d sizeA = new Vector3d(Rand(rng, 0.5, 1.5), Rand(rng, 0.5, 1.5), Rand(rng, 0.5, 1.5));
                    Vector3d minB = (i % 4 == 0)
                        ? minA - new Vector3d(1, 1, 1) // nested at t=0!
                        : new Vector3d(Rand(rng, -2, 4), Rand(rng, -2, 2), Rand(rng, -2, 2));
                    Vector3d sizeB = (i % 4 == 0) ? sizeA + new Vector3d(2, 2, 2) : new Vector3d(Rand(rng, 0.5, 1.5), Rand(rng, 0.5, 1.5), Rand(rng, 0.5, 1.5));

                    var a = MakeBox(minA, minA + sizeA);
                    var b = MakeBox(minB, minB + sizeB);
                    Vector3d dispA = new Vector3d(Rand(rng, -3, 3), Rand(rng, -2, 2), Rand(rng, -2, 2));
                    Vector3d dispB = new Vector3d(Rand(rng, -1, 1), Rand(rng, -1, 1), Rand(rng, -1, 1));
                    var endA = a.VertexIndices().Select(v => a.GetVertex(v) + dispA).ToArray();
                    var endB = b.VertexIndices().Select(v => b.GetVertex(v) + dispB).ToArray();

                    var sweep = new MeshSweepCollision(a, endA, b, endB) {
                        SolidParts = solidParts,
                        ExactCertification = exactCert,
                        CollectAll = collectAll,
                        Parallel = (i % 2 == 1)
                    };
                    if (i % 6 == 0) sweep.Options.TimeLimit = 0.0; // explicitly probe TimeLimit==0!
                    var st = sweep.Compute();
                    if (st == MeshSweepStatus.InvalidInput || st == MeshSweepStatus.IterationLimit || st == MeshSweepStatus.Cancelled)
                        return CaseOutcome.Refused($"MeshSweep:{st}:{Short(sweep.Error)}");
                    string err = T58IndependentChecker.CheckMeshSweepCollision(a, endA, b, endB, sweep);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("MeshSweep_Mismatch", err);
                });
            }
        }

        // ---------------- 3A. PassageWrap ----------------
        void RunPassageWrapCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 12; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"PassageWrap_{seed}", () => {
                    var rng = new Random(seed);
                    double holeHalf = Rand(rng, 1.1, 1.6);
                    double outerHalf = holeHalf + Rand(rng, 1.2, 2.0);
                    double hz = Rand(rng, 1.2, 2.2);
                    // Build clean 4-pillar tunnel mesh
                    var b1 = MakeBox(new Vector3d(-outerHalf, -outerHalf, -hz), new Vector3d(-holeHalf, outerHalf, hz));
                    var b2 = MakeBox(new Vector3d(holeHalf, -outerHalf, -hz), new Vector3d(outerHalf, outerHalf, hz));
                    var b3 = MakeBox(new Vector3d(-holeHalf - 0.2, -outerHalf, -hz), new Vector3d(holeHalf + 0.2, -holeHalf, hz));
                    var b4 = MakeBox(new Vector3d(-holeHalf - 0.2, holeHalf, -hz), new Vector3d(holeHalf + 0.2, outerHalf, hz));
                    var u3 = new ExactMeshBoolean(new[] { b1, b2, b3, b4 }, ExactMeshBoolean.Operations.Union); u3.Compute();
                    DMesh3 tunnel = u3.Result;

                    double pinR = holeHalf * Rand(rng, 0.35, 0.65);
                    double tailZ = (i % 4 == 3) ? 5000.0 : hz + 2.0; // probe long exterior pin tail!
                    var pin = new PassagePin(new[] { new Vector3d(0, 0, -tailZ), new Vector3d(0, 0, tailZ) }, pinR);
                    var wrap = new PassageWrap(tunnel) {
                        Pins = new List<PassagePin> { pin },
                        Simplify = (i % 2 == 0),
                        PullPinchPoints = (i % 3 == 0),
                        OffsetRatio = Rand(rng, 15, 40)
                    };
                    if (!wrap.Compute()) return CaseOutcome.Refused($"PassageWrap:{wrap.Status}:{Short(wrap.Error)}");
                    string err = T58IndependentChecker.CheckPassageWrap(tunnel, wrap.Pins, wrap);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("PassageWrap_Mismatch", err);
                }, timeoutMs: 12000);
            }

            // Targeted probe: CancelF trips during SimplifyWithin -> does Compute() silently return Success?
            ExecWithTimeout(stats, "PassageWrap_CancelDuringSimplify", () => {
                var b1 = MakeBox(new Vector3d(-3, -3, -2), new Vector3d(-1.2, 3, 2));
                var b2 = MakeBox(new Vector3d(1.2, -3, -2), new Vector3d(3, 3, 2));
                var b3 = MakeBox(new Vector3d(-1.5, -3, -2), new Vector3d(1.5, -1.2, 2));
                var b4 = MakeBox(new Vector3d(-1.5, 1.2, -2), new Vector3d(1.5, 3, 2));
                var u3 = new ExactMeshBoolean(new[] { b1, b2, b3, b4 }, ExactMeshBoolean.Operations.Union); u3.Compute();
                var pin = new PassagePin(new[] { new Vector3d(0, 0, -4), new Vector3d(0, 0, 4) }, 0.6);
                int count = 0;
                var wNoSimp = new PassageWrap(u3.Result) { Pins = new List<PassagePin> { pin }, Simplify = false, CancelF = () => { count++; return false; } };
                wNoSimp.Compute();
                int beforeSimplifyCalls = count;
                int c2 = 0;
                bool tripped = false;
                var wSimp = new PassageWrap(u3.Result) {
                    Pins = new List<PassagePin> { pin }, Simplify = true,
                    CancelF = () => { c2++; if (c2 > beforeSimplifyCalls + 1) { tripped = true; return true; } return false; }
                };
                bool ok = wSimp.Compute();
                if (tripped && ok)
                    return CaseOutcome.Silent("PassageWrap_CancelSwallowedInSimplify", $"CancelF tripped at call {c2} (> {beforeSimplifyCalls}), yet Compute() returned true with Status={wSimp.Status}, Simplified={wSimp.Simplified}!");
                return ok ? CaseOutcome.Ok() : CaseOutcome.Refused($"PassageWrap_Cancel:{wSimp.Status}");
            }, timeoutMs: 12000);
        }

        // ---------------- 3B. PolyhedralCutCellMesher ----------------
        void RunPolyhedralCutCellCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 20; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"CutCell_{seed}", () => {
                    var rng = new Random(seed);
                    var mode = (PolyhedralCutMode)(i % 4);
                    // Build 2 overlapping axis-aligned boxes with exact known volumes
                    double x0 = Math.Round(Rand(rng, -2, 2), 1), y0 = Math.Round(Rand(rng, -2, 2), 1), z0 = Math.Round(Rand(rng, -2, 2), 1);
                    double sx0 = Math.Round(Rand(rng, 1.5, 3.0), 1), sy0 = Math.Round(Rand(rng, 1.5, 3.0), 1), sz0 = Math.Round(Rand(rng, 1.5, 3.0), 1);
                    double x1 = x0 + Math.Round(Rand(rng, 0.5, sx0 + 0.5), 1);
                    double y1 = y0 + Math.Round(Rand(rng, -0.5, 0.5), 1);
                    double z1 = z0 + Math.Round(Rand(rng, -0.5, 0.5), 1);
                    double sx1 = Math.Round(Rand(rng, 1.5, 3.0), 1), sy1 = Math.Round(Rand(rng, 1.5, 3.0), 1), sz1 = Math.Round(Rand(rng, 1.5, 3.0), 1);

                    var b0 = MakeBox(new Vector3d(x0, y0, z0), new Vector3d(x0 + sx0, y0 + sy0, z0 + sz0));
                    var b1 = MakeBox(new Vector3d(x1, y1, z1), new Vector3d(x1 + sx1, y1 + sy1, z1 + sz1));
                    double v0 = sx0 * sy0 * sz0;
                    double ovX = Math.Max(0, Math.Min(x0 + sx0, x1 + sx1) - Math.Max(x0, x1));
                    double ovY = Math.Max(0, Math.Min(y0 + sy0, y1 + sy1) - Math.Max(y0, y1));
                    double ovZ = Math.Max(0, Math.Min(z0 + sz0, z1 + sz1) - Math.Max(z0, z1));
                    double v1 = sx1 * sy1 * sz1 - ovX * ovY * ovZ;

                    var mesher = new PolyhedralCutCellMesher(new[] { b0, b1 }) {
                        CutMode = mode,
                        GridResolution = new Index3i(2 + (i % 3), 2, 2),
                        OctreeMinDepth = 1, OctreeMaxDepth = 2,
                        MergeCoplanarFaces = (i % 2 == 0)
                    };
                    if (mode == PolyhedralCutMode.CustomPlanes) {
                        mesher.CustomPlanes = new List<RationalPlane> {
                            new RationalPlane(0, new BigInteger((long)Math.Round((x0 + 0.5 * sx0) * 10)), new BigInteger(10)),
                            new RationalPlane(1, new BigInteger((long)Math.Round((y0 + 0.5 * sy0) * 10)), new BigInteger(10)),
                            new RationalPlane(2, new BigInteger((long)Math.Round((z0 + 0.5 * sz0) * 10)), new BigInteger(10))
                        };
                    }
                    if (!mesher.Compute()) return CaseOutcome.Refused($"CutCell({mode}):{mesher.Status}:{Short(mesher.Error)}");
                    var expVol = new Dictionary<int, double> { [1] = v0 };
                    if (v1 > 1e-9) expVol[2] = v1;
                    var probes = new List<(Vector3d, int)> {
                        (new Vector3d(x0 + 0.13 * sx0, y0 + 0.29 * sy0, z0 + 0.37 * sz0), 1),
                        (new Vector3d(x0 - 5, y0 - 5, z0 - 5), -1)
                    };
                    if (x1 + sx1 > x0 + sx0 + 0.2)
                        probes.Add((new Vector3d(x1 + sx1 - 0.09, y1 + 0.29 * sy1, z1 + 0.37 * sz1), 2));
                    string err = T58IndependentChecker.CheckPolyhedralCutCellMesher(mesher.Result, expVol, probes);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent($"CutCell({mode})_Mismatch", err);
                }, timeoutMs: 12000);
            }

            // Targeted probe: Inscribed octahedral cavity whose 6 vertices touch the 6 face centers of cube [0,2]^3
            ExecWithTimeout(stats, "CutCell_InscribedOctahedronCavity", () => {
                // Build cube [0,2]^3 with face centers subdivided so outer shell shares the 6 octahedron vertices!
                var outer = new GridBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)), EdgeVertices = 3 }.Generate().MakeDMesh();
                // Build octahedron with vertices (1,1,0), (1,1,2), (0,1,1), (2,1,1), (1,0,1), (1,2,1) (volume = 4/3)
                var oct = new DMesh3();
                int vzm = oct.AppendVertex(new Vector3d(1, 1, 0));
                int vzp = oct.AppendVertex(new Vector3d(1, 1, 2));
                int vxm = oct.AppendVertex(new Vector3d(0, 1, 1));
                int vxp = oct.AppendVertex(new Vector3d(2, 1, 1));
                int vym = oct.AppendVertex(new Vector3d(1, 0, 1));
                int vyp = oct.AppendVertex(new Vector3d(1, 2, 1));
                // Outward CCW octahedron
                oct.AppendTriangle(vzp, vxp, vyp); oct.AppendTriangle(vzp, vyp, vxm);
                oct.AppendTriangle(vzp, vxm, vym); oct.AppendTriangle(vzp, vym, vxp);
                oct.AppendTriangle(vzm, vyp, vxp); oct.AppendTriangle(vzm, vxm, vyp);
                oct.AppendTriangle(vzm, vym, vxm); oct.AppendTriangle(vzm, vxp, vym);
                var diff = new ExactMeshBoolean(new[] { outer, oct }, ExactMeshBoolean.Operations.Difference);
                if (!diff.Compute()) return CaseOutcome.Refused("CutCell_OctCavity:BoolFailed");
                var mesher = new PolyhedralCutCellMesher(new[] { diff.Result }) { CutMode = PolyhedralCutMode.DirectBRep };
                if (!mesher.Compute()) return CaseOutcome.Refused($"CutCell_OctCavity:{mesher.Status}:{Short(mesher.Error)}");
                string err = T58IndependentChecker.CheckPolyhedralCutCellMesher(mesher.Result, new Dictionary<int, double> { [1] = 8.0 - 4.0 / 3.0 });
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("CutCell_OctCavity_Mismatch", err);
            });
        }

        // ---------------- 4. IntrinsicTriangulation ----------------
        void RunIntrinsicCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 30; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"Intrinsic_{seed}", () => {
                    var rng = new Random(seed);
                    DMesh3 mesh;
                    int kind = i % 3; // 0=box, 1=prism, 2=folded plane
                    if (kind == 0) {
                        double lx = Rand(rng, 0.5, 8.0), ly = Rand(rng, 0.5, 4.0), lz = Rand(rng, 0.5, 4.0);
                        mesh = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(lx, ly, lz)), EdgeVertices = 2 + (i % 2) }.Generate().MakeDMesh();
                    } else if (kind == 1) {
                        // Triangular or hexagonal prism with varying aspect ratio (include tall thin prism!)
                        int sides = rng.Next(3, 7);
                        double r = 1.0;
                        double h = (i == 28) ? 200.0 : Rand(rng, 1.0, 20.0);
                        mesh = new DMesh3();
                        for (int k = 0; k < sides; ++k) {
                            double ang = 2 * Math.PI * k / sides;
                            mesh.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), 0));
                        }
                        for (int k = 0; k < sides; ++k) {
                            double ang = 2 * Math.PI * k / sides;
                            mesh.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), h));
                        }
                        int botC = mesh.AppendVertex(new Vector3d(0, 0, 0));
                        int topC = mesh.AppendVertex(new Vector3d(0, 0, h));
                        for (int k = 0; k < sides; ++k) {
                            int kn = (k + 1) % sides;
                            mesh.AppendTriangle(k, kn, sides + kn);
                            mesh.AppendTriangle(k, sides + kn, sides + k);
                            mesh.AppendTriangle(botC, kn, k);
                            mesh.AppendTriangle(topC, sides + k, sides + kn);
                        }
                    } else {
                        // Folded plane (2 or 3 hinged rectangular panels, convex & concave angles!)
                        double angDeg = Rand(rng, -135, 135);
                        double rad = angDeg * Math.PI / 180.0;
                        double w1 = Rand(rng, 1.5, 5.0), w2 = Rand(rng, 1.5, 5.0), l = Rand(rng, 1.0, 3.0);
                        mesh = new DMesh3();
                        int v0 = mesh.AppendVertex(new Vector3d(-w1, 0, 0));
                        int v1 = mesh.AppendVertex(new Vector3d(0, 0, 0));
                        int v2 = mesh.AppendVertex(new Vector3d(w2 * Math.Cos(rad), 0, w2 * Math.Sin(rad)));
                        int v3 = mesh.AppendVertex(new Vector3d(-w1, l, 0));
                        int v4 = mesh.AppendVertex(new Vector3d(0, l, 0));
                        int v5 = mesh.AppendVertex(new Vector3d(w2 * Math.Cos(rad), l, w2 * Math.Sin(rad)));
                        mesh.AppendTriangle(v0, v1, v4); mesh.AppendTriangle(v0, v4, v3);
                        mesh.AppendTriangle(v1, v2, v5); mesh.AppendTriangle(v1, v5, v4);
                    }

                    var intr = new IntrinsicTriangulation(mesh, 0.0);
                    bool useIntCoords = (i % 2 == 0);
                    if (useIntCoords) intr.EnableIntegerCoordinates();
                    intr.FlipToDelaunay();
                    if (i % 5 == 4) {
                        var refRes = intr.DelaunayRefine(25.0, 100);
                        if (refRes.Status == IntrinsicRefinementStatus.Incomplete)
                            return CaseOutcome.Refused("Intrinsic_Refine:Incomplete");
                    }
                    string err = T58IndependentChecker.CheckIntrinsicTriangulation(mesh, intr, expectDelaunay: true, checkCommonSubdivision: true);
                    if (err != "") return CaseOutcome.Silent($"Intrinsic(kind={kind},intC={useIntCoords})_Mismatch", err);

                    // Hand-unfolded check on folded plane: direct distance between opposite corners (v0 and v2) in unfolded 2D net
                    if (kind == 2 && i % 5 != 4) {
                        // Also check unfolded distance along any intrinsic edge connecting v0 to v5 or v3 to v2!
                        for (int h = 0; h < intr.HalfedgeCount; ++h) {
                            int a = intr.VertexID(intr.Tail(h)), b = intr.VertexID(intr.Head(h));
                            if ((a == 0 && b == 5) || (a == 5 && b == 0) || (a == 3 && b == 2) || (a == 2 && b == 3)) {
                                double w1 = (mesh.GetVertex(0) - mesh.GetVertex(1)).Length;
                                double w2 = (mesh.GetVertex(2) - mesh.GetVertex(1)).Length;
                                double l = (mesh.GetVertex(3) - mesh.GetVertex(0)).Length;
                                double expDiag = Math.Sqrt((w1 + w2) * (w1 + w2) + l * l);
                                if (Math.Abs(intr.Length(h) - expDiag) > 1e-5)
                                    return CaseOutcome.Silent("Intrinsic_UnfoldedFoldedPlaneLength", $"h={h} ({a}->{b}) Length={intr.Length(h):G10} != unfolded diag={expDiag:G10}");
                            }
                        }
                    }
                    return CaseOutcome.Ok();
                });
            }

            // Targeted probe: high-aspect-ratio prism hitting silent maxFlips cutoff in FlipToDelaunay
            ExecWithTimeout(stats, "Intrinsic_HighAspectPrism_MaxFlips", () => {
                // Triangular prism with 12 triangles (maxFlips = 100*3*12 + 1000 = 4600), height = 6000, radius = 1
                var m = new DMesh3();
                double r = 1.0, h = 6000.0;
                for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0)); }
                for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h)); }
                for (int k = 0; k < 3; ++k) {
                    int kn = (k + 1) % 3;
                    m.AppendTriangle(k, kn, 3 + kn);
                    m.AppendTriangle(k, 3 + kn, 3 + k);
                }
                m.AppendTriangle(0, 2, 1);
                m.AppendTriangle(3, 4, 5);
                var intr = new IntrinsicTriangulation(m, 0.0);
                intr.FlipToDelaunay();
                if (!intr.IsDelaunay(1e-6))
                    return CaseOutcome.Silent("Intrinsic_FlipToDelaunay_SilentMaxFlipsCutoff", $"FlipToDelaunay returned silently with IsDelaunay()=false on 6000:1 prism!");
                return CaseOutcome.Ok();
            });
        }

        void RunNanExtremeProbe()
        {
            var notes = new List<string>();
            void Try(string name, Func<string> f) { try { notes.Add($"{name}={f()}"); } catch (Exception ex) { notes.Add($"{name}=THREW:{ex.GetType().Name}"); } }

            var mNan = MakeBox(Vector3d.Zero, Vector3d.One);
            mNan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Try("TerrainVol", () => new TerrainVolumeDifference(mNan, MakeBox(Vector3d.Zero, Vector3d.One)).Compute().ToString());
            Try("GridTin", () => { var g = MakeGrid(3, 3, 0, 0, 1, (x, y) => double.NaN); var op = new TerrainGridTin { Grid = g }; op.Compute(); return op.Status.ToString(); });
            Try("GreedyTin", () => new TerrainGreedyTIN(new[] { double.NaN, 0, 0, 0 }, 2, 2, 0, 0, 1).Compute().ToString());
            Try("Safety", () => { var op = new TerrainSafetyLines(mNan, new[] { 1 }, 1.0); op.Compute(); return op.Status.ToString(); });
            Try("ConvexHull3", () => { var h = new ConvexHull3(new[] { new Vector3d(double.NaN, 0, 0), Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }); h.Compute(); return h.Status.ToString(); });
            Try("CCD_VT", () => ContinuousCollision.VertexTriangle(new Vector3d(double.NaN, 0, 0), Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.Zero, Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY).Status.ToString());
            Try("MeshSweep", () => new MeshSweepCollision(mNan, new Vector3d(1, 0, 0), MakeBox(Vector3d.Zero, Vector3d.One)).Compute().ToString());
            Try("PassageWrap", () => { var w = new PassageWrap(mNan) { Pins = new List<PassagePin> { new PassagePin(new[] { new Vector3d(5, 5, 5) }, 0.5) } }; w.Compute(); return w.Status.ToString(); });
            Try("CutCell", () => { var c = new PolyhedralCutCellMesher(new[] { mNan }); c.Compute(); return c.Status.ToString(); });
            Try("Intrinsic", () => { var it = new IntrinsicTriangulation(mNan); it.FlipToDelaunay(); return it.CheckConsistency(out _).ToString(); });

            _out.WriteLine("NaN/Extreme probe (not findings): " + string.Join(", ", notes));
        }
    }
}
