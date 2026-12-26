using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8
{
    /// <summary>
    /// Step 2 verification for Wave T5-8 independent checker:
    ///  - 20 known-answer cases (2 per class across all 10 Wave T5-8 classes) -> 0/20 false alarms.
    ///  - 5 planted-fault probes targeting 5 separate library files (TerrainVolumeDifference.cs,
    ///    ConvexHull3.Quickhull.cs, ContinuousCollision.cs, PolyhedralCutCellMesher.Finalize.cs,
    ///    IntrinsicTriangulation.cs) with SHA-256 output digests.
    /// </summary>
    [Trait("Category", "BugHuntG6_T5_8")]
    public class T58CheckerVerificationTests
    {
        readonly ITestOutputHelper _out;
        public T58CheckerVerificationTests(ITestOutputHelper output) { _out = output; }

        static string HashStr(string s)
        {
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(Encoding.UTF8.GetBytes(s))).Replace("-", "").Substring(0, 16);
        }

        static DMesh3 MakePlaneGrid(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> zf)
        {
            var g = new HeightGrid(new double[nx * ny], nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                g[i, j] = zf(g.X(i), g.Y(j));
            return g.BuildMesh();
        }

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

        static DMesh3 MakeBoxWithSubdiv(Vector3d min, Vector3d max, int edgeVerts)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new GridBox3Generator { Box = new Box3d(c, ext), EdgeVertices = edgeVerts }.Generate().MakeDMesh();
        }

        static DMesh3 MakeFoldedPlane(double angleDeg)
        {
            // Two 4x2 rectangles hinged along x = 0: left half lies on z = 0, right half tilted by angleDeg
            double rad = angleDeg * Math.PI / 180.0;
            double ca = Math.Cos(rad), sa = Math.Sin(rad);
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(-4, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(4 * ca, 0, 4 * sa));
            int v3 = m.AppendVertex(new Vector3d(-4, 2, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 2, 0));
            int v5 = m.AppendVertex(new Vector3d(4 * ca, 2, 4 * sa));
            m.AppendTriangle(v0, v1, v4);
            m.AppendTriangle(v0, v4, v3);
            m.AppendTriangle(v1, v2, v5);
            m.AppendTriangle(v1, v5, v4);
            return m;
        }

        static DMesh3 MakeHollowBoxWithTunnel()
        {
            // Clean closed shell made of 4 pillars around an open central tunnel along Z (x,y in [-1,1])
            // Build via exact union of 4 overlapping wall boxes around [-1.2, 1.2]^2 hole inside [-3, 3]^2 x [-2, 2]
            var bLeft = MakeBox(new Vector3d(-3, -3, -2), new Vector3d(-1.2, 3, 2));
            var bRight = MakeBox(new Vector3d(1.2, -3, -2), new Vector3d(3, 3, 2));
            var bBot = MakeBox(new Vector3d(-1.5, -3, -2), new Vector3d(1.5, -1.2, 2));
            var bTop = MakeBox(new Vector3d(-1.5, 1.2, -2), new Vector3d(1.5, 3, 2));
            var eb = new ExactMeshBoolean(new[] { bLeft, bRight, bBot, bTop }, ExactMeshBoolean.Operations.Union);
            eb.Compute();
            return eb.Result;
        }

        [Fact]
        public void T58_KnownAnswer20_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            int passed = 0;

            void RunCase(int id, string name, Func<string> fn)
            {
                string err = fn();
                if (string.IsNullOrEmpty(err)) {
                    passed++;
                    _out.WriteLine($"[Known {id:D2}/20] PASS: {name}");
                } else {
                    failures.Add($"Known {id:D2} ({name}): {err}");
                    _out.WriteLine($"[Known {id:D2}/20] FAIL: {name} -> {err}");
                }
            }

            // 01. TerrainVolumeDifference: crossing tilted planes (exact analytical Cut=Fill=100)
            RunCase(1, "TerrainVolumeDifference crossing tilted planes", () => {
                var a = MakePlaneGrid(5, 5, 0, 0, 2.5, (x, y) => 10.0);
                var b = MakePlaneGrid(5, 5, 0, 0, 2.5, (x, y) => 10.0 + (x - 5.0)); // x in [0,10]: cut on [0,5], fill on [5,10]
                var op = new TerrainVolumeDifference(a, b);
                if (!op.Compute()) return "Compute() returned false";
                if (Math.Abs(op.CutVolume - 125.0) > 1e-6 || Math.Abs(op.FillVolume - 125.0) > 1e-6)
                    return $"analytic mismatch: cut={op.CutVolume}, fill={op.FillVolume} (exp 125,125)";
                return T58IndependentChecker.CheckTerrainVolumeDifference(a, b, TerrainUpAxis.Z, op);
            });

            // 02. TerrainVolumeDifference: Y-up tilted planes with partial footprint overlap
            RunCase(2, "TerrainVolumeDifference Y-up partial overlap", () => {
                var aZ = MakePlaneGrid(4, 4, 0, 0, 2.0, (x, y) => 2.0 + 0.3 * x - 0.1 * y);
                var bZ = MakePlaneGrid(4, 4, 2, 0, 2.0, (x, y) => 3.0 + 0.1 * x + 0.2 * y);
                // Convert Z-up (x,y,z) -> Y-up (y,z,x)
                DMesh3 ToYUp(DMesh3 src) {
                    var m = new DMesh3(src);
                    foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.y, p.z, p.x)); }
                    return m;
                }
                var a = ToYUp(aZ); var b = ToYUp(bZ);
                var op = new TerrainVolumeDifference(a, b) { UpAxis = TerrainUpAxis.Y };
                if (!op.Compute()) return "Compute() returned false";
                return T58IndependentChecker.CheckTerrainVolumeDifference(a, b, TerrainUpAxis.Y, op);
            });

            // 03. TerrainGridTin: tilted plane -> 2 triangles, exact zero error
            RunCase(3, "TerrainGridTin exact tilted plane", () => {
                var g = MakeGrid(9, 9, 10, 20, 1.0, (x, y) => 5.0 + 0.4 * x - 0.25 * y);
                var op = new TerrainGridTin { Grid = g, Epsilon = 0.01 };
                if (!op.Compute()) return $"Status={op.Status} {op.Message}";
                return T58IndependentChecker.CheckTerrainTin(g, op.Result, 0.01, true, out _, out _);
            });

            // 04. TerrainGridTin: creased ridge with no-data hole and FromGrid breakline
            RunCase(4, "TerrainGridTin ridge + no-data hole + breakline", () => {
                var g = MakeGrid(11, 11, 0, 0, 1.0, (x, y) => (x >= 4 && x <= 5 && y >= 4 && y <= 5) ? double.NaN : 3.0 - Math.Abs(x - 5.0) * 0.5 + 0.2 * y);
                var op = new TerrainGridTin {
                    Grid = g,
                    Epsilon = 0.05,
                    Breaklines = new List<TerrainBreakline> {
                        new TerrainBreakline(new[] { new Vector2d(5, 0), new Vector2d(5, 3) })
                    }
                };
                if (!op.Compute()) return $"Status={op.Status} {op.Message}";
                return T58IndependentChecker.CheckTerrainTin(g, op.Result, 0.05, true, out _, out _);
            });

            // 05. TerrainGreedyTIN: exact plane
            RunCase(5, "TerrainGreedyTIN tilted plane", () => {
                var g = MakeGrid(9, 9, 0, 0, 2.0, (x, y) => 1.5 + 0.2 * x + 0.3 * y);
                var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = 0.01 };
                if (!op.Compute()) return "Compute() returned false";
                return T58IndependentChecker.CheckTerrainTin(g, op.Result, 0.01, false, out _, out _);
            });

            // 06. TerrainGreedyTIN: smooth hill with RemoveVertices = true
            RunCase(6, "TerrainGreedyTIN hill with RemoveVertices=true", () => {
                var g = MakeGrid(13, 13, 0, 0, 1.0, (x, y) => 4.0 * Math.Exp(-((x - 6) * (x - 6) + (y - 6) * (y - 6)) / 18.0));
                var op = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = 0.05, RemoveVertices = true };
                if (!op.Compute()) return "Compute() returned false";
                return T58IndependentChecker.CheckTerrainTin(g, op.Result, 0.05, false, out _, out _);
            });

            // 07. TerrainSafetyLines Horizontal on flat plane from central line
            RunCase(7, "TerrainSafetyLines Horizontal flat plane", () => {
                var m = MakePlaneGrid(21, 21, 0, 0, 1.0, (x, y) => 0.0);
                var src = new List<Vector3d> { new Vector3d(10, 10, 0) };
                var op = new TerrainSafetyLines(m, new[] { new List<Vector3d> { new Vector3d(10, 10, 0), new Vector3d(10, 10, 0) } }, 3.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = 0.05
                };
                // Use vertex id constructor for clean single source point (10,10,0) = vid 10 + 21*10 = 220
                op = new TerrainSafetyLines(m, new[] { 220 }, 3.0) { Mode = TerrainSafetyLines.Modes.Horizontal, Tolerance = 0.05 };
                if (!op.Compute()) return $"Status={op.Status} {op.Error}";
                if (op.Lines.Count == 0) return "expected non-empty safety line ring";
                return T58IndependentChecker.CheckTerrainSafetyLines(src, 3.0, op);
            });

            // 08. TerrainSafetyLines Guaranteed on tilted slope (exact geodesic = 3D Euclidean on plane!)
            RunCase(8, "TerrainSafetyLines Guaranteed tilted plane", () => {
                var m = MakePlaneGrid(17, 17, 0, 0, 1.0, (x, y) => 0.5 * x);
                int centerVid = 8 + 17 * 8;
                Vector3d sPt = m.GetVertex(centerVid);
                var op = new TerrainSafetyLines(m, new[] { centerVid }, 3.0) {
                    Mode = TerrainSafetyLines.Modes.Guaranteed,
                    Tolerance = 0.05,
                    ExcessTolerance = 0.25,
                    RequireCertified = true
                };
                if (!op.Compute()) return $"Status={op.Status} {op.Error}";
                if (!op.Certified || op.Lines.Count == 0) return $"Certified={op.Certified}, lines={op.Lines.Count}";
                return T58IndependentChecker.CheckTerrainSafetyLines(new[] { sPt }, 3.0, op, p => (p - sPt).Length);
            });

            // 09. ConvexHull3: cube with interior & face-center coplanar points (MergeCoplanarFaces=true)
            RunCase(9, "ConvexHull3 cube with coplanar & interior points", () => {
                var pts = new List<Vector3d> {
                    new Vector3d(0,0,0), new Vector3d(2,0,0), new Vector3d(2,2,0), new Vector3d(0,2,0),
                    new Vector3d(0,0,2), new Vector3d(2,0,2), new Vector3d(2,2,2), new Vector3d(0,2,2),
                    new Vector3d(1,1,1), new Vector3d(1,1,0), new Vector3d(1,1,2), new Vector3d(1,0,1), new Vector3d(0,1,0)
                };
                var hull = new ConvexHull3(pts) { MergeCoplanarFaces = true };
                if (!hull.Compute()) return $"Status={hull.Status} {hull.Error}";
                if (hull.HullVertices.Length != 8) return $"expected 8 extreme vertices, got {hull.HullVertices.Length}";
                return T58IndependentChecker.CheckConvexHull3(pts, hull, checkAllExtreme: true);
            });

            // 10. ConvexHull3: 80 random points (tests > SmallPreSortLimit=64 hash dedup path!)
            RunCase(10, "ConvexHull3 80 random points (>64 hash path)", () => {
                var rng = new Random(1010);
                var pts = new List<Vector3d>();
                for (int i = 0; i < 80; ++i)
                    pts.Add(new Vector3d(rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5));
                var hull = new ConvexHull3(pts) { MergeCoplanarFaces = true };
                if (!hull.Compute()) return $"Status={hull.Status} {hull.Error}";
                return T58IndependentChecker.CheckConvexHull3(pts, hull, checkAllExtreme: true);
            });

            // 11. ContinuousCollision VT: vertex crossing stationary triangle at exact t=0.5
            RunCase(11, "ContinuousCollision VT exact hit at t=0.5", () => {
                Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(2, 0, 0), c = new Vector3d(0, 2, 0);
                Vector3d p0 = new Vector3d(0.5, 0.5, 1.0), p1 = new Vector3d(0.5, 0.5, -1.0);
                var opts = new CcdOptions();
                var res = ContinuousCollision.VertexTriangle(p0, a, b, c, p1, a, b, c, opts);
                if (res.Status != CcdStatus.Collision || Math.Abs(res.TimeOfImpact - 0.5) > 1e-4)
                    return $"Status={res.Status}, TOI={res.TimeOfImpact}";
                return T58IndependentChecker.CheckContinuousCollisionVT(p0, a, b, c, p1, a, b, c, opts, res);
            });

            // 12. ContinuousCollision EE: crossing edges at t=0.5 + separating edges NoCollision
            RunCase(12, "ContinuousCollision EE hit + miss", () => {
                var opts = new CcdOptions();
                var r1 = ContinuousCollision.EdgeEdge(
                    new Vector3d(0, 0, 1), new Vector3d(2, 0, 1), new Vector3d(1, -1, 0), new Vector3d(1, 1, 0),
                    new Vector3d(0, 0, -1), new Vector3d(2, 0, -1), new Vector3d(1, -1, 0), new Vector3d(1, 1, 0), opts);
                if (r1.Status != CcdStatus.Collision || Math.Abs(r1.TimeOfImpact - 0.5) > 1e-4)
                    return $"hit failed: Status={r1.Status}, TOI={r1.TimeOfImpact}";
                string e1 = T58IndependentChecker.CheckContinuousCollisionEE(
                    new Vector3d(0, 0, 1), new Vector3d(2, 0, 1), new Vector3d(1, -1, 0), new Vector3d(1, 1, 0),
                    new Vector3d(0, 0, -1), new Vector3d(2, 0, -1), new Vector3d(1, -1, 0), new Vector3d(1, 1, 0), opts, r1);
                if (e1 != "") return e1;

                var r2 = ContinuousCollision.EdgeEdge(
                    new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(5, 0, 0), new Vector3d(6, 0, 0),
                    new Vector3d(0, 0, -1), new Vector3d(1, 0, -1), new Vector3d(5, 0, 0), new Vector3d(6, 0, 0), opts);
                if (r2.Status != CcdStatus.NoCollision) return $"miss failed: Status={r2.Status}";
                return T58IndependentChecker.CheckContinuousCollisionEE(
                    new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(5, 0, 0), new Vector3d(6, 0, 0),
                    new Vector3d(0, 0, -1), new Vector3d(1, 0, -1), new Vector3d(5, 0, 0), new Vector3d(6, 0, 0), opts, r2);
            });

            // 13. MeshSweepCollision: translating box hits stationary box at exact t=0.5 (ExactCertification=true)
            RunCase(13, "MeshSweepCollision box hit at t=0.5 exact", () => {
                var a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
                var b = MakeBox(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1));
                var endA = a.VertexIndices().Select(v => a.GetVertex(v) + new Vector3d(2, 0, 0)).ToArray();
                var endB = b.VertexIndices().Select(v => b.GetVertex(v)).ToArray();
                var sweep = new MeshSweepCollision(a, endA, b, endB) { ExactCertification = true };
                var st = sweep.Compute();
                if (st != MeshSweepStatus.Collision || Math.Abs(sweep.EarliestTimeOfImpact - 0.5) > 1e-6)
                    return $"Status={st}, TOI={sweep.EarliestTimeOfImpact}";
                return T58IndependentChecker.CheckMeshSweepCollision(a, endA, b, endB, sweep);
            });

            // 14. MeshSweepCollision: SolidParts nested box strictly inside outer box at t=0 -> VertexInSolid
            RunCase(14, "MeshSweepCollision SolidParts nested at t=0", () => {
                var inner = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
                var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
                var endIn = inner.VertexIndices().Select(v => inner.GetVertex(v) + new Vector3d(0.2, 0, 0)).ToArray();
                var endOut = outer.VertexIndices().Select(v => outer.GetVertex(v)).ToArray();
                var sweep = new MeshSweepCollision(inner, endIn, outer, endOut) { SolidParts = true };
                var st = sweep.Compute();
                if (st != MeshSweepStatus.Collision || sweep.EarliestTimeOfImpact != 0)
                    return $"Status={st}, TOI={sweep.EarliestTimeOfImpact}";
                return T58IndependentChecker.CheckMeshSweepCollision(inner, endIn, outer, endOut, sweep);
            });

            // 15. PassageWrap: box with central open tunnel, pin passing cleanly through tunnel (Simplify=false)
            RunCase(15, "PassageWrap tunnel box Simplify=false", () => {
                var tunnel = MakeHollowBoxWithTunnel();
                var pin = new PassagePin(new[] { new Vector3d(0, 0, -4), new Vector3d(0, 0, 4) }, 0.6);
                var wrap = new PassageWrap(tunnel) { Pins = new List<PassagePin> { pin }, Simplify = false };
                if (!wrap.Compute()) return $"Status={wrap.Status} {wrap.Error}";
                return T58IndependentChecker.CheckPassageWrap(tunnel, wrap.Pins, wrap);
            });

            // 16. PassageWrap: same tunnel box with Simplify=true
            RunCase(16, "PassageWrap tunnel box Simplify=true", () => {
                var tunnel = MakeHollowBoxWithTunnel();
                var pin = new PassagePin(new[] { new Vector3d(0, 0, -4), new Vector3d(0, 0, 4) }, 0.6);
                var wrap = new PassageWrap(tunnel) { Pins = new List<PassagePin> { pin }, Simplify = true };
                if (!wrap.Compute()) return $"Status={wrap.Status} {wrap.Error}";
                return T58IndependentChecker.CheckPassageWrap(tunnel, wrap.Pins, wrap);
            });

            // 17. PolyhedralCutCellMesher: UniformGrid on overlapping 2-material boxes (volumes add up!)
            RunCase(17, "PolyhedralCutCellMesher UniformGrid 2-material overlap", () => {
                var b0 = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)); // V=8, mat 1 wins (ExactMeshPartition uses 1-based material IDs)
                var b1 = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2)); // overlap V=4 -> mat 2 keeps V=4
                var mesher = new PolyhedralCutCellMesher(new[] { b0, b1 }) {
                    CutMode = PolyhedralCutMode.UniformGrid,
                    GridResolution = new Index3i(3, 2, 2)
                };
                if (!mesher.Compute()) return $"Status={mesher.Status} {mesher.Error}";
                var expVol = new Dictionary<int, double> { [1] = 8.0, [2] = 4.0 };
                var probes = new List<(Vector3d, int)> {
                    (new Vector3d(0.37, 0.41, 0.53), 1), (new Vector3d(1.37, 0.41, 0.53), 1),
                    (new Vector3d(2.37, 0.41, 0.53), 2), (new Vector3d(-1, 0.41, 0.53), -1)
                };
                return T58IndependentChecker.CheckPolyhedralCutCellMesher(mesher.Result, expVol, probes);
            });

            // 18. PolyhedralCutCellMesher: AdaptiveOctree on box with enclosed cavity (nested solid)
            RunCase(18, "PolyhedralCutCellMesher AdaptiveOctree box with cavity", () => {
                var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4)); // V=64
                var cavity = MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)); // V=8
                var diff = new ExactMeshBoolean(new[] { outer, cavity }, ExactMeshBoolean.Operations.Difference);
                diff.Compute();
                var mesher = new PolyhedralCutCellMesher(new[] { diff.Result }) {
                    CutMode = PolyhedralCutMode.AdaptiveOctree,
                    OctreeMinDepth = 1, OctreeMaxDepth = 2
                };
                if (!mesher.Compute()) return $"Status={mesher.Status} {mesher.Error}";
                var expVol = new Dictionary<int, double> { [1] = 56.0 };
                var probes = new List<(Vector3d, int)> {
                    (new Vector3d(0.37, 0.41, 0.53), 1), (new Vector3d(2.0, 2.0, 2.0), -1), (new Vector3d(5, 5, 5), -1)
                };
                return T58IndependentChecker.CheckPolyhedralCutCellMesher(mesher.Result, expVol, probes);
            });

            // 19. IntrinsicTriangulation: unfolded folded plane (60 deg crease) + FlipToDelaunay + CommonSubdivision
            RunCase(19, "IntrinsicTriangulation folded plane 60 deg", () => {
                var folded = MakeFoldedPlane(60.0);
                var intr = new IntrinsicTriangulation(folded, 0.0);
                intr.EnableIntegerCoordinates();
                intr.FlipToDelaunay();
                return T58IndependentChecker.CheckIntrinsicTriangulation(folded, intr, expectDelaunay: true, checkCommonSubdivision: true);
            });

            // 20. IntrinsicTriangulation: stretched box prism + FlipToDelaunay + CommonSubdivision
            RunCase(20, "IntrinsicTriangulation stretched box prism", () => {
                var box = MakeBoxWithSubdiv(new Vector3d(0, 0, 0), new Vector3d(6, 1, 1), edgeVerts: 3);
                var intr = new IntrinsicTriangulation(box, 0.0);
                intr.FlipToDelaunay();
                return T58IndependentChecker.CheckIntrinsicTriangulation(box, intr, expectDelaunay: true, checkCommonSubdivision: true);
            });

            _out.WriteLine($"T5-8 Known-Answer Summary: {passed}/20 passed, {failures.Count} false alarms.");
            Assert.True(failures.Count == 0, "Known-answer false alarms:\n" + string.Join("\n", failures));
        }

        /// <summary>
        /// Step 2 planted-fault verification harness targeting 5 separate library files:
        ///   P1: mesh_ops/TerrainVolumeDifference.cs
        ///   P2: comp_geom/ConvexHull3.Quickhull.cs
        ///   P3: intersection/ContinuousCollision.cs
        ///   P4: mesh_ops/PolyhedralCutCellMesher.Finalize.cs
        ///   P5: mesh_ops/IntrinsicTriangulation.cs
        /// Prints SHA-256 output digests and PASS / CAUGHT verdicts for each probe.
        /// </summary>
        [Fact]
        public void T58_PlantedFaultsProbe()
        {
            var results = new List<string>();

            // P1: TerrainVolumeDifference
            {
                var a = MakePlaneGrid(5, 5, 0, 0, 2.5, (x, y) => 10.0);
                var b = MakePlaneGrid(5, 5, 0, 0, 2.5, (x, y) => 10.0 + (x - 5.0));
                var op = new TerrainVolumeDifference(a, b);
                bool ok = op.Compute();
                string h = HashStr(string.Format(CultureInfo.InvariantCulture, "{0}|{1:G15}|{2:G15}|{3:G15}|{4:G15}", ok, op.CutVolume, op.FillVolume, op.NetVolume, op.OverlapArea));
                string err = !ok ? "Compute=false" : T58IndependentChecker.CheckTerrainVolumeDifference(a, b, TerrainUpAxis.Z, op);
                results.Add($"P1_TerrainVol  | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P2: ConvexHull3
            {
                var rng = new Random(2026);
                var pts = new List<Vector3d>();
                for (int i = 0; i < 40; ++i)
                    pts.Add(new Vector3d(rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5));
                var hull = new ConvexHull3(pts) { MergeCoplanarFaces = true };
                bool ok = hull.Compute();
                string h = ok
                    ? HashStr($"{hull.HullVertices.Length}|{hull.HullTriangles.Length}|{hull.Volume:G15}|{string.Join(",", hull.HullTriangles.Take(10))}")
                    : HashStr($"FAIL:{hull.Status}");
                string err = !ok ? $"Status={hull.Status}" : T58IndependentChecker.CheckConvexHull3(pts, hull, checkAllExtreme: true);
                results.Add($"P2_ConvexHull3 | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P3: ContinuousCollision
            {
                Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(2, 0, 0), c = new Vector3d(0, 2, 0);
                Vector3d p0 = new Vector3d(0.5, 0.5, 1.0), p1 = new Vector3d(0.5, 0.5, -1.0);
                var opts = new CcdOptions();
                var res = ContinuousCollision.VertexTriangle(p0, a, b, c, p1, a, b, c, opts);
                string h = HashStr(string.Format(CultureInfo.InvariantCulture, "{0}|{1:G12}|{2:G12}", res.Status, res.TimeOfImpact, res.NearContactTime));
                string err = T58IndependentChecker.CheckContinuousCollisionVT(p0, a, b, c, p1, a, b, c, opts, res);
                results.Add($"P3_ContColl    | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P4: PolyhedralCutCellMesher
            {
                var b0 = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                var b1 = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
                var mesher = new PolyhedralCutCellMesher(new[] { b0, b1 }) {
                    CutMode = PolyhedralCutMode.UniformGrid,
                    GridResolution = new Index3i(3, 2, 2)
                };
                bool ok = mesher.Compute();
                string h = ok
                    ? HashStr($"{mesher.Result.Cells.Count}|{mesher.Result.Faces.Count}|{mesher.Result.Cells.Sum(c => c.Volume):G15}")
                    : HashStr($"FAIL:{mesher.Status}");
                var expVol = new Dictionary<int, double> { [1] = 8.0, [2] = 4.0 };
                var probes = new List<(Vector3d, int)> { (new Vector3d(0.37, 0.41, 0.53), 1), (new Vector3d(2.37, 0.41, 0.53), 2) };
                string err = !ok ? $"Status={mesher.Status}" : T58IndependentChecker.CheckPolyhedralCutCellMesher(mesher.Result, expVol, probes);
                results.Add($"P4_CutCellMesh | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P5: IntrinsicTriangulation (diamond folded 60 deg along its long diagonal -> FlipToDelaunay MUST flip!)
            {
                double rad = 60.0 * Math.PI / 180.0;
                var m = new DMesh3();
                int v0 = m.AppendVertex(new Vector3d(-0.5, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(0, -3, 0));
                int v2 = m.AppendVertex(new Vector3d(0.5 * Math.Cos(rad), 0, 0.5 * Math.Sin(rad)));
                int v3 = m.AppendVertex(new Vector3d(0, 3, 0));
                m.AppendTriangle(v0, v1, v3);
                m.AppendTriangle(v1, v2, v3);
                var intr = new IntrinsicTriangulation(m, 0.0);
                int flips = intr.FlipToDelaunay();
                var sb = new StringBuilder();
                sb.Append(flips).Append('|');
                for (int i = 0; i < intr.HalfedgeCount; ++i) sb.AppendFormat(CultureInfo.InvariantCulture, "{0:G10},", intr.Length(i));
                string h = HashStr(sb.ToString());
                string err = T58IndependentChecker.CheckIntrinsicTriangulation(m, intr, expectDelaunay: true, checkCommonSubdivision: true);
                results.Add($"P5_Intrinsic   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            foreach (var r in results) _out.WriteLine(r);
        }
    }
}
