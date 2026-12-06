using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reproducers of the 2026-12 audit of untouched upstream (1.0.324) classes (docs/ROBUSTNESS_SWEEP.md, ids R37 and
    /// up). Each case calls the library on a small procedural input and returns "" when the behaviour is correct, else
    /// what is wrong; the failing ones are strict entries of KnownFailures ("hang R..": not run, see SkipKnownHang).
    /// </summary>
    public partial class RobustnessSweepTests
    {
        sealed class AuditCase
        {
            public string Op, Case;
            public Func<string> Run;
        }

        /// <summary> the CPU budget of one audit case: a hang is reported as one after it (a case takes milliseconds) </summary>
        static readonly TimeSpan AuditBudget = TimeSpan.FromSeconds(2);

        static AuditCase A(string op, string c, Func<string> run) => new AuditCase { Op = op, Case = "audit: " + c, Run = run };

        static string Ok(bool good, string what) => good ? "" : what;

        static DGraph2 Ring(int n)
        {
            var g = new DGraph2();
            for (int i = 0; i < n; ++i) g.AppendVertex(new Vector2d(Math.Cos(i * 2 * Math.PI / n), Math.Sin(i * 2 * Math.PI / n)));
            for (int i = 0; i < n; ++i) g.AppendEdge(i, (i + 1) % n);
            return g;
        }

        static DMesh3 Grid(int n = 5)
        {
            var gen = new GriddedRectGenerator() { Width = 1, Height = 1, EdgeVertices = n };
            return gen.Generate().MakeDMesh();
        }

        static DijkstraGraphDistance PathGraphDijkstra(int n, bool sparse, Func<int, IEnumerable<int>> nbrs)
        {
            return new DijkstraGraphDistance(n, sparse, id => true, (a, b) => 1.0f, nbrs);
        }

        static IEnumerable<AuditCase> Audit()
        {
            // ---- (A) hangs ----
            yield return A("DGraph2Util.WalkToNextNonRegularVtx", "ring of valence-2 vertices", () => {
                DGraph2 g = Ring(6);
                List<int> path = DGraph2Util.WalkToNextNonRegularVtx(g, 0, g.FindEdge(0, 1));
                return Ok(path.Count <= 7, $"path of {path.Count} vertices on a ring of 6");
            });
            yield return A("Polygon2dBoxTree", "empty polygon", () => {
                var tree = new Polygon2dBoxTree(new Polygon2d());
                return "";
            });
            yield return A("DGraph2Resampler.SplitToMaxEdgeLength", "max length below the coordinate resolution", () => {
                // an edge of one ulp at 1e6: the midpoint rounds onto an endpoint, the edge never gets shorter
                var g = new DGraph2();
                double x = 1e6;
                g.AppendVertex(new Vector2d(x, 0)); g.AppendVertex(new Vector2d(BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1), 0));
                g.AppendEdge(0, 1);
                new DGraph2Resampler(g).SplitToMaxEdgeLength(1e-12);
                return Ok(g.VertexCount < 100, $"{g.VertexCount} vertices");
            });
            yield return A("CurveUtils2.LaplacianSmoothConstrained", "max_dist 0, the halving stalls", () => {
                // the step towards curpos stalls one ulp away (ties to even): the while loop never ends
                double a = 1 + 3 * Math.Pow(2, -52);
                var poly = new Polygon2d(new[] { new Vector2d(1 + Math.Pow(2, -52), 0), new Vector2d(a, -1), new Vector2d(a, 1) });
                CurveUtils2.LaplacianSmoothConstrained(poly, 0.5, 1, 0, true, true);
                return "";
            });
            yield return A("CurveUtils2.SplitToTargetLength", "length 0", () => {
                var poly = Polygon2d.MakeRectangle(Vector2d.Zero, 1, 1);
                Polygon2d r = CurveUtils2.SplitToTargetLength(poly, 0);
                return Ok(r.VertexCount <= 4, $"{r.VertexCount} vertices");
            });
            yield return A("TriangleBinsGrid2d.InsertTriangle", "after a triangle outside the bounds", () => {
                var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
                Vector2d a = new Vector2d(100, 100), b = new Vector2d(101, 100), c = new Vector2d(100, 101);
                try { grid.InsertTriangle(0, ref a, ref b, ref c); } catch (Exception) { }
                // (the next insert, from another thread: the lock of the failed call was never released)
                Vector2d p = new Vector2d(0.1, 0.1), q = new Vector2d(0.2, 0.1), r = new Vector2d(0.1, 0.2);
                bool done = Timed.Finishes(() => grid.InsertTriangle(1, ref p, ref q, ref r), TimeSpan.FromSeconds(0.5), TimeSpan.FromSeconds(2));
                return Ok(done, "deadlock: the next InsertTriangle spins forever");
            });

            // ---- (B) wrong answers ----
            yield return A("DistPoint3Cylinder3", "point on the midplane of a flat cylinder", () => {
                var cyl = new Cylinder3d(Vector3d.Zero, Vector3d.AxisZ, 10, 1);
                double d = new DistPoint3Cylinder3(Vector3d.Zero, cyl).Get();
                double d2 = new DistPoint3Cylinder3(new Vector3d(0, 0, 1e-9), cyl).Get();
                return Ok(Math.Abs(d - 0.5) < 1e-9, $"distance {d} at the centre (0.5 expected; {d2} at z = 1e-9)");
            });
            yield return A("DistSegment2Segment2", "crossing nearly parallel segments", () => {
                // (they cross at x = 3333; below an angle of about 1e-4 the segments are treated as parallel)
                var s0 = new Segment2d(new Vector2d(0, 0), new Vector2d(2e4, 0));
                var s1 = new Segment2d(new Vector2d(-1e4, -0.5), new Vector2d(1e4, 0.25));
                double d = new DistSegment2Segment2(s0, s1).Get();
                return Ok(d < 1e-6, $"distance {d} between segments that cross at x = 3333");
            });
            yield return A("DistLine2Line2", "crossing nearly parallel lines", () => {
                var l0 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
                var l1 = new Line2d(new Vector2d(-1e4, -0.1), new Vector2d(1, 1e-5).Normalized);
                double d = new DistLine2Line2(l0, l1).Get();
                return Ok(d < 1e-6, $"distance {d} between lines that cross at x = 0");
            });
            yield return A("DistRay3Segment3", "crossing nearly parallel ray and segment", () => {
                var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
                var seg = new Segment3d(new Vector3d(0, -0.5, 0), new Vector3d(1e5, 0.5, 0));
                double d = new DistRay3Segment3(ray, seg).Get();
                return Ok(d < 1e-6, $"distance {d} between a ray and a segment that cross at x = 5e4");
            });
            yield return A("DistRay3Ray3", "diverging nearly parallel rays", () => {
                var r0 = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
                var r1 = new Ray3d(new Vector3d(0, 1, 0), new Vector3d(1, 1e-5, 0).Normalized);
                var dist = new DistRay3Ray3(r0, r1);
                double d = dist.Get();
                return Ok(Math.Abs(d - 1) < 1e-9 && dist.Ray1Parameter >= 0 && dist.Ray2Parameter >= 0,
                    $"distance {d}, parameters {dist.Ray1Parameter}, {dist.Ray2Parameter} (1 at the origins expected)");
            });
            yield return A("DistLine3Ray3", "crossing nearly parallel line and ray", () => {
                var line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
                var ray = new Ray3d(new Vector3d(-1e4, -0.5, 0), new Vector3d(1, 0.5e-4, 0).Normalized);
                double d = new DistLine3Ray3(ray, line).Get();
                return Ok(d < 1e-6, $"distance {d}");
            });
            yield return A("GraphCells2d.FindCells", "figure 8 (two triangles at a pinch vertex)", () => {
                // the face walks of a figure 8: two triangles and the outer face through the pinch twice (3 + 3 + 6
                // half-edges); the result must not depend on the vertex ids
                string Cells(bool pinchFirst) {
                    var g = new DGraph2();
                    var pts = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(1, -1), new Vector2d(-1, 1), new Vector2d(-1, -1) };
                    if (pinchFirst == false) { pts.Add(pts[0]); pts.RemoveAt(0); }
                    foreach (var p in pts) g.AppendVertex(p);
                    int P = pinchFirst ? 0 : 4, a = pinchFirst ? 1 : 0, b = a + 1, c = a + 2, d = a + 3;
                    g.AppendEdge(P, a); g.AppendEdge(a, b); g.AppendEdge(b, P);
                    g.AppendEdge(P, c); g.AppendEdge(c, d); g.AppendEdge(d, P);
                    var cells = new GraphCells2d(g); cells.FindCells();
                    return string.Join(",", cells.CellLoops.Select(l => l.Length).OrderBy(x => x));
                }
                string first = Cells(true), last = Cells(false);
                return Ok(first == "3,3,6" && last == "3,3,6", $"cell sizes {first} with the pinch vertex first, {last} with it last (3,3,6 expected)");
            });
            yield return A("GraphCells2d.FindCells", "square with a dangling spur", () => {
                var g = new DGraph2();
                foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1), new Vector2d(0.5, 0.5) }) g.AppendVertex(p);
                g.AppendEdge(0, 1); g.AppendEdge(1, 2); g.AppendEdge(2, 3); g.AppendEdge(3, 0); g.AppendEdge(0, 4);
                var cells = new GraphCells2d(g); cells.FindCells();
                string sizes = string.Join(",", cells.CellLoops.Select(l => l.Length).OrderBy(x => x));
                return Ok(sizes == "4,6", $"cell sizes {sizes} (4,6 expected: the outer face and the inner one with the spur)");
            });
            yield return A("GraphCells2d.ContainedCells", "cells of 2^-24", () => {
                string Count(double s) {
                    var g = new DGraph2();
                    foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }) g.AppendVertex(s * p);
                    g.AppendEdge(0, 1); g.AppendEdge(1, 2); g.AppendEdge(2, 3); g.AppendEdge(3, 0);
                    var cells = new GraphCells2d(g); cells.FindCells();
                    var container = new GeneralPolygon2d(Polygon2d.MakeRectangle(new Vector2d(0.5 * s, 0.5 * s), 2 * s, 2 * s));
                    return cells.ContainedCells(container).Count.ToString();
                }
                string one = Count(1), small = Count(Math.Pow(2, -24));
                return Ok(one == small, $"{one} contained cells at scale 1, {small} at scale 2^-24");
            });
            yield return A("DijkstraGraphDistance.GetDistance", "sparse, after GetPathToSeed of an unreachable node", () => {
                // two components 0-1 and 2-3, seed 0
                Func<int, IEnumerable<int>> nbrs = id => id < 2 ? new[] { 1 - id } : new[] { 5 - id };
                var dj = PathGraphDijkstra(4, true, nbrs);
                dj.AddSeed(0, 0); dj.Compute();
                bool path = dj.GetPathToSeed(2, new List<int>());
                float d = dj.GetDistance(2);
                return Ok(path == false && d == DijkstraGraphDistance.InvalidValue, $"GetDistance {d} of an unreachable node (InvalidValue expected)");
            });
            yield return A("DijkstraGraphDistance.GetDistance", "sparse, a node not yet frozen", () => {
                Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
                var dj = PathGraphDijkstra(4, true, nbrs);
                dj.AddSeed(0, 0); dj.ComputeToMaxDistance(0.5f);
                float d = dj.GetDistance(1);
                return Ok(d == DijkstraGraphDistance.InvalidValue, $"GetDistance {d} of a node beyond the max distance (InvalidValue expected, as the dense version)");
            });
            yield return A("DijkstraGraphDistance.ComputeToMaxDistance", "sparse, resumed with a larger distance", () => {
                Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
                var dj = PathGraphDijkstra(4, true, nbrs);
                dj.AddSeed(0, 0); dj.ComputeToMaxDistance(1.5f); dj.ComputeToMaxDistance(10f);
                float d = dj.GetDistance(3);
                return Ok(d == 3, $"distance {d} of the end of a path of 3 unit edges (3 expected; the dense version gives 3)");
            });
            yield return A("RegionOperator.BackPropropagate", "unmodified region", () => {
                DMesh3 mesh = Grid(4);
                int nv = mesh.VertexCount, nt = mesh.TriangleCount;
                // two triangles that share an edge between two border vertices of the region
                int t0 = 0, t1 = mesh.GetTriNeighbourTris(0).array.First(t => t >= 0);
                var op = new RegionOperator(mesh, new[] { t0, t1 });
                op.BackPropropagate();
                return Ok(mesh.VertexCount == nv && mesh.TriangleCount == nt, $"{mesh.VertexCount} vertices, {mesh.TriangleCount} triangles after back-propagating the unchanged region ({nv}, {nt} before)");
            });
            yield return A("RegionRemesher.BackPropropagate", "unmodified region", () => {
                DMesh3 mesh = Grid(4);
                int nv = mesh.VertexCount, nt = mesh.TriangleCount;
                int t0 = 0, t1 = mesh.GetTriNeighbourTris(0).array.First(t => t >= 0);
                var op = new RegionRemesher(mesh, new[] { t0, t1 });
                op.BackPropropagate();
                return Ok(mesh.VertexCount == nv && mesh.TriangleCount == nt, $"{mesh.VertexCount} vertices, {mesh.TriangleCount} triangles after back-propagating the unchanged region ({nv}, {nt} before)");
            });
            yield return A("LaplacianMeshDeformer.SolveAndUpdateMesh", "at UTM coordinates", () => {
                // soft constraints at the corners and one moved vertex; the same grid at the origin and at UTM
                Vector3d Moved(Vector3d shift) {
                    DMesh3 mesh = Grid(20);
                    MeshTransforms.Translate(mesh, shift);
                    var def = new LaplacianMeshDeformer(mesh);
                    int[] corners = mesh.VertexIndices().Where(v => mesh.GetVtxEdgeCount(v) <= 3).ToArray();
                    foreach (int v in corners) def.SetConstraint(v, mesh.GetVertex(v), 1);
                    int center = mesh.VertexIndices().OrderBy(v => mesh.GetVertex(v).DistanceSquared(shift)).First();
                    def.SetConstraint(center, mesh.GetVertex(center) + new Vector3d(0, 0, 0.1), 1);
                    def.SolveAndUpdateMesh();
                    return mesh.GetVertex(mesh.VertexIndices().First(v => v != center && corners.Contains(v) == false)) - shift;
                }
                Vector3d a = Moved(Vector3d.Zero), b = Moved(new Vector3d(500000, 5700000, 0));
                return Ok(a.Distance(b) < 1e-6, $"a free vertex moves to {a} at the origin, {b} at UTM (difference {a.Distance(b):E2})");
            });
            yield return A("BiArcFit2", "at scale 2^-14", () => {
                // two half circles from (0,0) up and from (1,0) down; compared in units of the scale at 2^-14 and 1
                Vector2d[] Samples(double sc) {
                    var f = new BiArcFit2(Vector2d.Zero, Vector2d.AxisY, sc * Vector2d.AxisX, -Vector2d.AxisY);
                    return new[] { 0, 0.25, 0.5, 0.75, 1 }.SelectMany(t => new[] { f.Curve1.SampleT(t) / sc, f.Curve2.SampleT(t) / sc }).ToArray();
                }
                double diff = Samples(1).Zip(Samples(Math.Pow(2, -14)), (u, v) => u.Distance(v)).Max();
                return Ok(diff <= 1e-9, $"the curves at scale 2^-14 differ from those at scale 1 by {diff:E2} (in units of the scale)");
            });
            yield return A("MeshAssembly.Decompose", "one closed solid keeps its face groups", () => {
                DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 4);
                sphere.EnableTriangleGroups();
                foreach (int t in sphere.TriangleIndices()) sphere.SetTriangleGroup(t, sphere.GetTriCentroid(t).z > 0 ? 1 : 2);
                var asm = new MeshAssembly(sphere); asm.Decompose();
                int groups = asm.ClosedSolids.Count == 1 ? FaceGroupUtil.FindAllGroups(asm.ClosedSolids[0]).Count : -1;
                return Ok(groups == 2, $"{asm.ClosedSolids.Count} solids, {groups} face groups (1 solid with its 2 groups expected)");
            });
            yield return A("QuadraticFit2.FitCircle2", "circle at UTM coordinates", () => {
                Vector2d c = new Vector2d(500000, 5700000);
                Vector2d[] pts = Enumerable.Range(0, 8).Select(i => c + 10 * new Vector2d(Math.Cos(i * Math.PI / 4), Math.Sin(i * Math.PI / 4))).ToArray();
                QuadraticFit2.FitCircle2(pts, out Circle2d circle);
                double err = Math.Max(circle.Center.Distance(c), Math.Abs(circle.Radius - 10));
                return Ok(err < 1e-6, $"centre {circle.Center}, radius {circle.Radius} for a circle of radius 10 (error {err:E2})");
            });
            yield return A("ContMinBox2", "points at scale 2^-56", () => {
                Vector2d[] pts = { new Vector2d(0, 0), new Vector2d(2, 1), new Vector2d(1, 3), new Vector2d(-1, 2) };
                double s = Math.Pow(2, -56);
                Box2d one = new ContMinBox2(pts, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
                Box2d small = new ContMinBox2(pts.Select(p => s * p).ToArray(), 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
                double a = one.Area, b = small.Area / (s * s);
                return Ok(Math.Abs(a - b) <= 1e-9 * a, $"box area {a} at scale 1, {b} at scale 2^-56 (in units of the scale)");
            });

            // ---- (C) crashes and garbage on degenerate input, reuse ----
            yield return A("DGraph2Util.PathLength", "empty path", () => Ok(DGraph2Util.PathLength(Ring(3), new List<int>()) == 0, "not 0"));
            yield return A("DGraph2Util.DisconnectJunctions", "junction of overlapping edges", () => {
                var g = new DGraph2();
                foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) }) g.AppendVertex(p);
                g.AppendEdge(0, 1); g.AppendEdge(0, 2); g.AppendEdge(0, 3);
                DGraph2Util.DisconnectJunctions(g);
                return Ok(g.GetVtxEdgeCount(0) == 2, $"{g.GetVtxEdgeCount(0)} edges left at the junction (2 expected: one pair stays connected)");
            });
            yield return A("Polygon2dBoxTree", "one-vertex polygon", () => {
                var tree = new Polygon2dBoxTree(new Polygon2d(new[] { new Vector2d(1, 2) }));
                return "";
            });
            yield return A("DCurve3BoxTree.NearestPoint", "one-vertex curve", () => {
                var tree = new DCurve3BoxTree(new DCurve3(new List<Vector3d> { new Vector3d(1, 2, 3) }, false));
                Vector3d p = tree.NearestPoint(Vector3d.Zero);
                return Ok(p == new Vector3d(1, 2, 3), $"nearest point {p}");
            });
            yield return A("CurveUtils2.SplitToTargetLength", "empty polygon", () => Ok(CurveUtils2.SplitToTargetLength(new Polygon2d(), 1).VertexCount == 0, "vertices"));
            yield return A("CurveUtils2.LaplacianSmooth", "empty open list", () => { CurveUtils2.LaplacianSmooth(new List<Vector2d>(), 0.5, 1, false); return ""; });
            yield return A("DistSegment2Segment2", "disjoint zero-length segments", () => {
                double d = new DistSegment2Segment2(new Segment2d(Vector2d.Zero, Vector2d.Zero), new Segment2d(Vector2d.AxisX, Vector2d.AxisX)).Get();
                return Ok(Math.Abs(d - 1) < 1e-12, $"distance {d} between the points (0,0) and (1,0)");
            });
            yield return A("IntrTriangle2Triangle2.Test", "disjoint collinear triangles", () => {
                var t0 = new Triangle2d(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0));
                var t1 = new Triangle2d(new Vector2d(5, 0), new Vector2d(6, 0), new Vector2d(7, 0));
                return Ok(new IntrTriangle2Triangle2(t0, t1).Test() == false, "Test() true for disjoint triangles");
            });
            yield return A("IntrTriangle2Triangle2.Test", "NaN vertex", () => {
                var t0 = new Triangle2d(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1));
                var t1 = new Triangle2d(new Vector2d(double.NaN, 5), new Vector2d(6, 5), new Vector2d(5, 6));
                return Ok(new IntrTriangle2Triangle2(t0, t1).Test() == false, "Test() true for a triangle with a NaN vertex, far from the other");
            });
            yield return A("RegionOperator.BackPropropagate", "after an aborted reinsert", () => {
                // a two-triangle pillow: the region's triangle, reinserted, duplicates the other one, and AssertAbort stops
                var mesh = new DMesh3();
                mesh.AppendVertex(Vector3d.Zero); mesh.AppendVertex(Vector3d.AxisX); mesh.AppendVertex(Vector3d.AxisY);
                mesh.AppendTriangle(0, 1, 2); int t1 = mesh.AppendTriangle(0, 2, 1);
                var op = new RegionOperator(mesh, new[] { t1 }) { ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort };
                bool ok = op.BackPropropagate(false);
                int[] cur = op.CurrentBaseTriangles;
                return Ok(ok || cur.All(t => t != 0), $"BackPropropagate {ok}, CurrentBaseTriangles [{string.Join(",", cur)}] (triangle 0 is not in the region)");
            });
            yield return A("MeshAssembly.Decompose", "called twice", () => {
                DMesh3 open = Grid(3);
                var asm = new MeshAssembly(open); asm.Decompose(); asm.Decompose();
                return Ok(asm.OpenMeshes.Count == 1, $"{asm.OpenMeshes.Count} open meshes after the second call (1 expected)");
            });
            yield return A("MeshFaceSelection.ExpandToFaceNeighbours", "filter on an open boundary", () => {
                DMesh3 mesh = Grid(3);
                mesh.EnableTriangleGroups(0);
                var sel = new MeshFaceSelection(mesh); sel.Select(0);
                var seen = new List<int>();
                sel.ExpandToFaceNeighbours(t => { seen.Add(t); return true; });
                return Ok(seen.All(mesh.IsTriangle), $"the filter was called with [{string.Join(",", seen.Where(t => mesh.IsTriangle(t) == false))}]");
            });
            yield return A("MeshFaceSelection.FloodFill", "invalid seed", () => {
                var sel = new MeshFaceSelection(Grid(3)); sel.FloodFill(-1);
                return Ok(sel.Count == 0, $"{sel.Count} triangles selected");
            });
            yield return A("MeshVertexSelection.FloodFill", "invalid seed", () => {
                var sel = new MeshVertexSelection(Grid(3)); sel.FloodFill(new[] { -1 });
                return Ok(sel.Count == 0, $"{sel.Count} vertices selected");
            });
            yield return A("MeshIterativeSmooth.Smooth", "reuse with more vertices", () => {
                DMesh3 mesh = Grid(4);
                var s = new MeshIterativeSmooth(mesh, new[] { 5 }); s.Smooth();
                s.Vertices = new[] { 5, 6 }; s.Smooth();
                return "";
            });
            yield return A("MeshIterativeSmooth.Smooth", "Alpha NaN", () => {
                DMesh3 mesh = Grid(4);
                var s = new MeshIterativeSmooth(mesh, mesh.VertexIndices().ToArray()) { Alpha = double.NaN };
                bool ok = s.Smooth();
                return Ok(ok == false || NonFiniteVertices(mesh) == 0, $"success with {NonFiniteVertices(mesh)} non-finite vertices");
            });
            yield return A("MeshIterativeSmooth.Smooth", "isolated vertex", () => {
                DMesh3 mesh = Grid(3);
                int v = mesh.AppendVertex(new Vector3d(5, 5, 5));
                new MeshIterativeSmooth(mesh, new[] { v }).Smooth();
                return Ok(mesh.GetVertex(v) == new Vector3d(5, 5, 5), $"the isolated vertex moved to {mesh.GetVertex(v)}");
            });
            yield return A("MeshConnectedComponents.FindConnectedT", "FilterSet with an invalid id", () => {
                var c = new MeshConnectedComponents(Grid(3)) { FilterSet = new[] { 0, 1000 } }; c.FindConnectedT();
                return Ok(c.Count == 1, $"{c.Count} components");
            });
            yield return A("MeshConnectedComponents.LargestByCount", "empty mesh", () => {
                var c = new MeshConnectedComponents(new DMesh3()); c.FindConnectedT();
                int l = c.LargestByCount;
                return "";
            });
            yield return A("MeshConnectedComponents.FindConnectedT", "static, invalid seed", () => {
                HashSet<int> s = MeshConnectedComponents.FindConnectedT(Grid(3), -1);
                return Ok(s.Contains(-1) == false, $"result [{string.Join(",", s)}]");
            });
            yield return A("MeshTrimLoop.Trim", "open mesh: failure after removing triangles", () => {
                DMesh3 mesh = Grid(9);
                int nt = mesh.TriangleCount;
                var line = new DCurve3 { Closed = true };
                for (int k = 0; k < 16; ++k) line.AppendVertex(new Vector3d(0.2 * Math.Cos(k * Math.PI / 8), 0, 0.2 * Math.Sin(k * Math.PI / 8)));
                bool ok = new MeshTrimLoop(mesh, line, Vector3d.Zero).Trim();
                return Ok(ok || mesh.TriangleCount == nt, $"Trim false, but {nt - mesh.TriangleCount} of {nt} triangles were removed");
            });
            yield return A("MeshValidation.IsBoundaryLoop", "invalid vertex id", () => {
                DMesh3 mesh = Grid(3);
                var st = MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { -1, 0, 1 }, new int[3], false));
                return Ok(st != ValidationStatus.Ok, "Ok");
            });
            yield return A("MeshValidation.IsBoundaryLoop", "boundary loop listed twice", () => {
                DMesh3 mesh = Grid(3);
                EdgeLoop loop = new MeshBoundaryLoops(mesh)[0];
                int[] twice = loop.Vertices.Concat(loop.Vertices).ToArray();
                var st = MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, twice, loop.Edges.Concat(loop.Edges).ToArray(), false));
                return Ok(st != ValidationStatus.Ok, "Ok for a loop that goes around twice");
            });
            yield return A("MeshValidation.IsEdgeLoop", "two-vertex loop", () => {
                DMesh3 mesh = Grid(3);
                Index2i ev = mesh.GetEdgeV(0);
                var st = MeshValidation.IsEdgeLoop(mesh, new EdgeLoop(mesh, new[] { ev.a, ev.b }, new[] { 0, 0 }, false));
                return Ok(st != ValidationStatus.Ok, "Ok for one edge walked back and forth");
            });
            yield return A("EdgeSpan.FromVertices", "empty list", () => { EdgeSpan.FromVertices(Grid(3), new List<int>()); return ""; });
            yield return A("EdgeSpan.FromEdges", "empty list", () => { EdgeSpan.FromEdges(Grid(3), new List<int>()); return ""; });
            yield return A("EdgeSpan.IsInternalSpan", "vertices without an edge", () => {
                DMesh3 mesh = Grid(4);
                int far = mesh.VertexIndices().First(v => mesh.FindEdge(0, v) < 0 && v != 0);
                bool r = new EdgeSpan(mesh, new[] { 0, far }, new[] { 0 }, false).IsInternalSpan();
                return Ok(r == false, "true");
            });
            yield return A("SimpleHoleFiller.Fill", "outputs after a failed second call", () => {
                DMesh3 mesh = Grid(3);
                mesh.RemoveTriangle(mesh.TriangleIndices().First(t => mesh.GetTriNeighbourTris(t).array.All(n => n >= 0)));
                EdgeLoop hole = new MeshBoundaryLoops(mesh).OrderBy(l => l.VertexCount).First();
                var fill = new SimpleHoleFiller(mesh, hole);
                bool first = fill.Fill(), second = fill.Fill();
                return Ok(first == false || second || fill.NewTriangles == null, $"Fill {first} then {second}, NewTriangles [{string.Join(",", fill.NewTriangles ?? new int[0])}] after the failure");
            });
            yield return A("MeshDecomposition.BuildLinear", "MaxComponentSize 2", () => {
                var m = new CountingManager();
                new MeshDecomposition(Grid(3), m) { MaxComponentSize = 2 }.BuildLinear();
                return "";
            });
            yield return A("InPlaceIterativeCurveSmooth", "Alpha NaN", () => {
                var curve = new DCurve3(new List<Vector3d> { Vector3d.Zero, Vector3d.AxisX, new Vector3d(2, 1, 0), new Vector3d(3, 0, 0) }, false);
                new InPlaceIterativeCurveSmooth(curve, float.NaN).UpdateDeformation(1);
                int bad = curve.Vertices.Count(v => v.IsFinite == false);
                return Ok(bad == 0, $"{bad} non-finite vertices");
            });
            yield return A("ArcLengthSoftTranslation", "empty curve", () => {
                var def = new ArcLengthSoftTranslation() { Curve = new DCurve3(), Handle = Vector3d.Zero };
                def.BeginDeformation(); def.UpdateDeformation(Vector3d.AxisX);
                return "";
            });
            yield return A("LaplacianMeshDeformer.SolveAndUpdateMesh", "constraint on a deleted vertex", () => {
                DMesh3 mesh = Grid(4);
                int v = mesh.VertexIndices().First(x => mesh.IsBoundaryVertex(x) == false);
                mesh.RemoveVertex(v, true, false);
                Vector3d v0 = mesh.GetVertex(0);
                var def = new LaplacianMeshDeformer(mesh);
                foreach (int b in mesh.VertexIndices()) def.SetConstraint(b, mesh.GetVertex(b), 1);
                def.SetConstraint(v, new Vector3d(9, 9, 9), 1, true);
                def.SolveAndUpdateMesh();
                return Ok(mesh.GetVertex(0).Distance(v0) < 1e-6, $"vertex 0 moved from {v0} to {mesh.GetVertex(0)}");
            });
            yield return A("QuadraticFit2.FitCircle2", "collinear points", () => {
                Vector2d[] pts = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) };
                double err = QuadraticFit2.FitCircle2(pts, out Circle2d circle);
                bool finite = circle.Center.IsFinite && double.IsNaN(circle.Radius) == false && double.IsInfinity(circle.Radius) == false;
                return Ok(finite || err > 0, $"error {err} (an exact fit) with centre {circle.Center}, radius {circle.Radius}");
            });
            yield return A("PointSetHashtable.FindInBall", "coincident points", () => {
                var pts = new DMesh3();
                for (int i = 0; i < 3; ++i) pts.AppendVertex(new Vector3d(1, 2, 3));
                var h = new PointSetHashtable(pts); h.Build();
                int[] buf = new int[8];
                h.FindInBall(new Vector3d(1, 2, 3), 0.1, buf, out int n);
                return Ok(n == 3, $"{n} points found");
            });
        }

        sealed class CountingManager : IMeshComponentManager
        {
            public int Triangles;
            public void AddComponent(MeshDecomposition.Component c) { Triangles += c.tri_count; }
            public void ClearAllComponents() { Triangles = 0; }
        }

        public static IEnumerable<object[]> AuditCases() => Audit().Select(a => new object[] { a.Op, a.Case });

        [Theory]
        [MemberData(nameof(AuditCases))]
        public void Sweep_UpstreamAudit(string op, string c)
        {
            if (SkipKnownHang(op + "|" + c)) return;
            AuditCase a = Audit().First(x => x.Op == op && x.Case == c);
            string outcome;
            try {
                string r = null;
                outcome = Timed.Finishes(() => r = a.Run(), AuditBudget) ? r : $"hang: did not finish within {AuditBudget.TotalSeconds} s";
            } catch (Exception e) {
                outcome = Describe(e);
            }
            Expect(op + "|" + c, outcome);
        }
    }
}
