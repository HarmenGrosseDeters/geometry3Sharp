using System;
using System.Collections.Generic;
using g3;
using g3.Clipper2;

namespace RealData2DBenchmark
{
    public sealed class SliceCase
    {
        public string Tag;
        public double Height;
        public bool IsVertexHeight;
        public List<Polygon2d> RawLoops = new List<Polygon2d>();
        public List<(Vector2d A, Vector2d B)> OpenSegments = new List<(Vector2d, Vector2d)>();
        public bool HasRawCrossings;
        public bool HasOpenPaths => OpenSegments.Count > 0;
        public ConstrainedMesh2Input RawCdtInput;
        public Clipper2Result ClipperResolveResult;
        public List<GeneralPolygon2d> ResolvedPolygons = new List<GeneralPolygon2d>();
        public ConstrainedMesh2Input ClipperCdtInput;
    }

    public sealed class SilhouetteCase
    {
        public string Tag;
        public List<Polygon2d> FrontTriangles = new List<Polygon2d>();
        public List<(Vector2d A, Vector2d B)> SilhouetteEdges = new List<(Vector2d, Vector2d)>();
        public ConstrainedMesh2Input EdgeCdtInput;
        public bool HasEdgeCrossings;
    }

    public static class Generators
    {
        /// <summary>
        /// Builds the procedural canary 3D mesh: a stepped hollow square tower.
        /// z in [0, 10]: outer [-10, 10]^2, inner hole [-4, 4]^2 (slice area = 336).
        /// z in [10, 20]: outer [-6, 6]^2, inner hole [-4, 4]^2 (slice area = 80).
        /// Watertight closed 2-manifold torus-genus mesh with zero T-junctions.
        /// </summary>
        public static DMesh3 BuildSteppedHollowTower()
        {
            var mesh = new DMesh3();
            int[] AddRing(double s, double z)
            {
                return new[]
                {
                    mesh.AppendVertex(new Vector3d(-s, -s, z)),
                    mesh.AppendVertex(new Vector3d( s, -s, z)),
                    mesh.AppendVertex(new Vector3d( s,  s, z)),
                    mesh.AppendVertex(new Vector3d(-s,  s, z))
                };
            }

            void AddStrip(int[] rA, int[] rB)
            {
                for (int k = 0; k < 4; ++k)
                {
                    int kn = (k + 1) & 3;
                    mesh.AppendTriangle(rA[k], rA[kn], rB[kn]);
                    mesh.AppendTriangle(rA[k], rB[kn], rB[k]);
                }
            }

            int[] r0 = AddRing(10.0, 0.0);
            int[] r1 = AddRing(10.0, 10.0);
            int[] r2 = AddRing(6.0, 10.0);
            int[] r3 = AddRing(6.0, 20.0);
            int[] r4 = AddRing(4.0, 20.0);
            int[] r5 = AddRing(4.0, 0.0);

            AddStrip(r0, r1);
            AddStrip(r1, r2);
            AddStrip(r2, r3);
            AddStrip(r3, r4);
            AddStrip(r4, r5);
            AddStrip(r5, r0);
            return mesh;
        }

        public static DMesh3 LoadCompactMesh(string path, out int submeshCount, out string error)
        {
            submeshCount = 0;
            error = null;
            var builder = new DMesh3Builder();
            IOReadResult res;
            try
            {
                res = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
            }
            catch (Exception ex)
            {
                error = $"{ex.GetType().Name}: {ex.Message}";
                return null;
            }
            if (res.code != IOCode.Ok || builder.Meshes == null || builder.Meshes.Count == 0)
            {
                error = $"ReadFile failed ({res.code}): {res.message}";
                return null;
            }

            submeshCount = builder.Meshes.Count;
            DMesh3 merged;
            if (builder.Meshes.Count == 1)
            {
                merged = new DMesh3(builder.Meshes[0], true, false, false, false);
            }
            else
            {
                merged = new DMesh3();
                var editor = new MeshEditor(merged);
                foreach (var sub in builder.Meshes)
                {
                    if (sub == null || sub.TriangleCount == 0) continue;
                    editor.AppendMesh(sub);
                }
                merged = new DMesh3(merged, true, false, false, false);
            }

            if (merged.TriangleCount == 0)
            {
                error = "empty mesh (0 triangles)";
                return null;
            }

            foreach (int vid in merged.VertexIndices())
            {
                Vector3d v = merged.GetVertex(vid);
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                {
                    error = "mesh contains non-finite coordinates";
                    return null;
                }
            }
            return merged;
        }

        public static List<Vector2d> DeduplicateConsecutiveAndSpike(IReadOnlyList<Vector2d> pts)
        {
            var res = new List<Vector2d>(pts.Count);
            for (int i = 0; i < pts.Count; ++i)
            {
                Vector2d p = ExactMath.CanonicalPoint(pts[i]);
                if (res.Count == 0 || !ExactMath.PointsEqual(res[^1], p))
                    res.Add(p);
            }
            while (res.Count > 1 && ExactMath.PointsEqual(res[0], res[^1]))
                res.RemoveAt(res.Count - 1);
            return res;
        }

        public static List<double> ComputeSliceHeights(DMesh3 mesh, bool includeVertexLevel = true)
        {
            AxisAlignedBox3d bounds = mesh.GetBounds();
            double zMin = bounds.Min.z, zMax = bounds.Max.z;
            double zSpan = zMax - zMin;
            var heights = new List<double>(6);
            if (!(zSpan > 0) || !double.IsFinite(zSpan)) return heights;

            double[] fracs = { 0.10, 0.30, 0.50, 0.70, 0.90 };
            foreach (double f in fracs)
                heights.Add(zMin + f * zSpan);

            if (includeVertexLevel)
            {
                // Pick median vertex Z strictly inside (zMin, zMax) so horizontal plateaus / shared vertices are exercised
                var interiorZs = new List<double>(Math.Min(mesh.VertexCount, 65536));
                int step = Math.Max(1, mesh.VertexCount / 65536);
                int idx = 0;
                foreach (int vid in mesh.VertexIndices())
                {
                    if ((idx++ % step) != 0) continue;
                    double z = mesh.GetVertex(vid).z;
                    if (z > zMin + 1e-12 * zSpan && z < zMax - 1e-12 * zSpan)
                        interiorZs.Add(z);
                }
                if (interiorZs.Count > 0)
                {
                    interiorZs.Sort();
                    double vz = interiorZs[interiorZs.Count / 2];
                    bool dup = false;
                    foreach (double h in heights)
                        if (Math.Abs(h - vz) <= 1e-12 * zSpan) { dup = true; break; }
                    if (!dup) heights.Add(vz);
                }
            }
            return heights;
        }

        public static SliceCase ExtractSlice(DMesh3 mesh, double z, string tag, bool isVertexHeight)
        {
            var sc = new SliceCase
            {
                Tag = tag,
                Height = z,
                IsVertexHeight = isVertexHeight
            };

            var iso = new MeshIsoCurves(mesh, p => p.z - z);
            iso.Compute();
            var curves = DGraph3Util.ExtractCurves(iso.Graph);

            foreach (var loop in curves.Loops)
            {
                var pts2 = new List<Vector2d>(loop.VertexCount);
                for (int i = 0; i < loop.VertexCount; ++i)
                {
                    Vector3d v = loop.GetVertex(i);
                    pts2.Add(new Vector2d(v.x, v.y));
                }
                var clean = DeduplicateConsecutiveAndSpike(pts2);
                if (clean.Count < 3) continue;
                if (ExactMath.ExactTwiceArea(clean).Sign == 0) continue;
                sc.RawLoops.Add(new Polygon2d(clean.ToArray()));
            }

            foreach (var path in curves.Paths)
            {
                for (int i = 0; i + 1 < path.VertexCount; ++i)
                {
                    Vector3d va = path.GetVertex(i);
                    Vector3d vb = path.GetVertex(i + 1);
                    Vector2d pa = ExactMath.CanonicalPoint(new Vector2d(va.x, va.y));
                    Vector2d pb = ExactMath.CanonicalPoint(new Vector2d(vb.x, vb.y));
                    if (!ExactMath.PointsEqual(pa, pb))
                        sc.OpenSegments.Add((pa, pb));
                }
            }

            // Detect intersections among raw loops + open paths so VerifyCdt knows whether boundary was clean
            var rawSegs = new List<Seg2>();
            for (int r = 0; r < sc.RawLoops.Count; ++r)
            {
                var poly = sc.RawLoops[r];
                for (int i = 0; i < poly.VertexCount; ++i)
                {
                    Vector2d a = poly[i];
                    Vector2d b = poly[(i + 1) % poly.VertexCount];
                    rawSegs.Add(new Seg2(a, b, r, i));
                }
            }
            for (int i = 0; i < sc.OpenSegments.Count; ++i)
                rawSegs.Add(new Seg2(sc.OpenSegments[i].A, sc.OpenSegments[i].B, -1 - i, i));

            var rawReport = new OracleReport();
            new SegmentBvh(rawSegs).CheckAllIntersections(rawReport, allowSharedEndpoints: true);
            sc.HasRawCrossings = !rawReport.Ok;

            // Build RawCdtInput using exact even-odd containment depth on loops + any open segments
            sc.RawCdtInput = BuildRawCdtInput(sc.RawLoops, sc.OpenSegments);

            // Resolve raw loops with Clipper2 BooleanPaths Union(EvenOdd) to produce clean nested GeneralPolygon2d polygons
            if (sc.RawLoops.Count > 0)
            {
                sc.ClipperResolveResult = Clipper2Polygons.BooleanPaths(
                    ClipType.Union,
                    sc.RawLoops,
                    Array.Empty<Polygon2d>(),
                    new Clipper2Options { FillRule = FillRule.EvenOdd });
                if (sc.ClipperResolveResult.Ok && sc.ClipperResolveResult.Polygons != null)
                {
                    sc.ResolvedPolygons = sc.ClipperResolveResult.Polygons;
                    sc.ClipperCdtInput = BuildInputFromGeneralPolygons(sc.ResolvedPolygons);
                }
            }

            return sc;
        }

        public static ConstrainedMesh2Input BuildRawCdtInput(
            IReadOnlyList<Polygon2d> loops,
            IReadOnlyList<(Vector2d A, Vector2d B)> openSegs)
        {
            var input = new ConstrainedMesh2Input();
            var ptMap = new Dictionary<(double, double), int>();
            int AddPt(Vector2d p)
            {
                double x = p.x == 0.0 ? 0.0 : p.x;
                double y = p.y == 0.0 ? 0.0 : p.y;
                if (!ptMap.TryGetValue((x, y), out int id))
                {
                    id = input.Points.Count;
                    input.Points.Add(new Vector2d(x, y));
                    ptMap[(x, y)] = id;
                }
                return id;
            }

            // Compute loop nesting depth accurately even for concentric annuli:
            // exclude any smaller overlapping loops when finding an interior witness of loop i,
            // and only test candidate enclosing loops j with strictly larger exact |area|.
            int n = loops.Count;
            var boxes = new AxisAlignedBox2d[n];
            var areas = new DyadicVal[n];
            var absAreas = new DyadicVal[n];
            for (int i = 0; i < n; ++i)
            {
                boxes[i] = loops[i].Bounds;
                areas[i] = ExactMath.ExactTwiceArea(loops[i].Vertices);
                absAreas[i] = areas[i].Abs();
            }

            for (int i = 0; i < n; ++i)
            {
                var ring = loops[i].Vertices;
                var smallerExclude = new List<IReadOnlyList<Vector2d>>();
                for (int k = 0; k < n; ++k)
                {
                    if (k != i && absAreas[k].CompareTo(absAreas[i]) < 0 && boxes[k].Intersects(boxes[i]))
                        smallerExclude.Add(loops[k].Vertices);
                }
                int depth = 0;
                if (ExactMath.FindExactInteriorWitness(ring, areas[i].Sign >= 0 ? +1 : -1, smallerExclude, out var wx, out var wy) ||
                    ExactMath.FindExactInteriorWitness(ring, areas[i].Sign >= 0 ? +1 : -1, null, out wx, out wy))
                {
                    for (int j = 0; j < n; ++j)
                    {
                        if (i == j || absAreas[j].CompareTo(absAreas[i]) <= 0) continue;
                        if (ExactMath.RatInBox(wx, wy, boxes[j]) && ExactMath.ExactWinding(loops[j].Vertices, wx, wy) != 0)
                            depth++;
                    }
                }
                bool isHole = (depth & 1) == 1;
                bool wantCCW = !isHole;
                bool isCCW = areas[i].Sign > 0;
                int m = ring.Count;
                var idx = new int[m];
                if (isCCW == wantCCW)
                {
                    for (int k = 0; k < m; ++k) idx[k] = AddPt(ring[k]);
                }
                else
                {
                    for (int k = 0; k < m; ++k) idx[k] = AddPt(ring[m - 1 - k]);
                }
                input.Rings.Add(new Mesh2Ring(idx, isHole, i));
            }

            foreach (var (a, b) in openSegs)
            {
                int ia = AddPt(a);
                int ib = AddPt(b);
                if (ia != ib) input.Segments.Add(new Mesh2Segment(ia, ib));
            }
            return input;
        }

        public static ConstrainedMesh2Input BuildInputFromGeneralPolygons(IReadOnlyList<GeneralPolygon2d> polys)
        {
            var input = new ConstrainedMesh2Input();
            var ptMap = new Dictionary<(double, double), int>();
            int AddPt(Vector2d p)
            {
                double x = p.x == 0.0 ? 0.0 : p.x;
                double y = p.y == 0.0 ? 0.0 : p.y;
                if (!ptMap.TryGetValue((x, y), out int id))
                {
                    id = input.Points.Count;
                    input.Points.Add(new Vector2d(x, y));
                    ptMap[(x, y)] = id;
                }
                return id;
            }

            for (int pi = 0; pi < polys.Count; ++pi)
            {
                var gp = polys[pi];
                if (gp?.Outer == null || gp.Outer.VertexCount < 3) continue;
                int[] outerIdx = new int[gp.Outer.VertexCount];
                for (int k = 0; k < outerIdx.Length; ++k) outerIdx[k] = AddPt(gp.Outer[k]);
                input.Rings.Add(new Mesh2Ring(outerIdx, hole: false, marker: pi));

                for (int hi = 0; hi < gp.Holes.Count; ++hi)
                {
                    var h = gp.Holes[hi];
                    if (h == null || h.VertexCount < 3) continue;
                    int[] holeIdx = new int[h.VertexCount];
                    for (int k = 0; k < holeIdx.Length; ++k) holeIdx[k] = AddPt(h[k]);
                    input.Rings.Add(new Mesh2Ring(holeIdx, hole: true, marker: pi));
                }
            }
            return input;
        }

        public static SilhouetteCase ExtractSilhouette(DMesh3 mesh, Vector3d viewDir, string tag)
        {
            Vector3d d = viewDir.Normalized;
            Vector3d up = Math.Abs(d.z) < 0.9 ? Vector3d.AxisZ : Vector3d.AxisY;
            Vector3d u, v;
            if (d == Vector3d.AxisZ)
            {
                u = Vector3d.AxisX;
                v = Vector3d.AxisY;
            }
            else
            {
                u = up.Cross(d).Normalized;
                v = d.Cross(u).Normalized;
            }

            var sc = new SilhouetteCase { Tag = tag };
            bool closed = mesh.IsClosed();
            var triSign = new Dictionary<int, int>(mesh.TriangleCount);
            List<Polygon2d> backFallback = null;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tri = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tri.a);
                Vector3d b = mesh.GetVertex(tri.b);
                Vector3d c = mesh.GetVertex(tri.c);
                Vector2d pa = ExactMath.CanonicalPoint(new Vector2d(a.Dot(u), a.Dot(v)));
                Vector2d pb = ExactMath.CanonicalPoint(new Vector2d(b.Dot(u), b.Dot(v)));
                Vector2d pc = ExactMath.CanonicalPoint(new Vector2d(c.Dot(u), c.Dot(v)));

                int o = ExactMath.ExactOrient(pa, pb, pc);
                triSign[tid] = o;
                if (o > 0)
                {
                    sc.FrontTriangles.Add(new Polygon2d(new[] { pa, pb, pc }));
                }
                else if (o < 0)
                {
                    var ccw = new Polygon2d(new[] { pa, pc, pb });
                    if (!closed)
                        sc.FrontTriangles.Add(ccw);
                    else
                        (backFallback ??= new List<Polygon2d>()).Add(ccw);
                }
            }
            if (closed && sc.FrontTriangles.Count == 0 && backFallback != null)
            {
                sc.FrontTriangles.AddRange(backFallback);
            }

            // Silhouette edges: boundary edges OR edges shared by front (+1) and back/edge-on (<= 0) or vice-versa
            var cdt = new ConstrainedMesh2Input();
            var ptMap = new Dictionary<(double, double), int>();
            int AddPt(Vector2d p)
            {
                double x = p.x == 0.0 ? 0.0 : p.x;
                double y = p.y == 0.0 ? 0.0 : p.y;
                if (!ptMap.TryGetValue((x, y), out int id))
                {
                    id = cdt.Points.Count;
                    cdt.Points.Add(new Vector2d(x, y));
                    ptMap[(x, y)] = id;
                }
                return id;
            }

            var segSet = new HashSet<(int, int)>();
            var segList = new List<Seg2>();
            foreach (int eid in mesh.EdgeIndices())
            {
                Index2i et = mesh.GetEdgeT(eid);
                int s0 = et.a >= 0 && triSign.TryGetValue(et.a, out int v0) ? v0 : 0;
                int s1 = et.b >= 0 && triSign.TryGetValue(et.b, out int v1) ? v1 : 0;
                bool isSil = et.b == DMesh3.InvalidID || (s0 != s1 && (s0 >= 0) != (s1 >= 0)) || (s0 * s1 <= 0 && (s0 != 0 || s1 != 0));
                if (!isSil) continue;

                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d a3 = mesh.GetVertex(ev.a);
                Vector3d b3 = mesh.GetVertex(ev.b);
                Vector2d pa = ExactMath.CanonicalPoint(new Vector2d(a3.Dot(u), a3.Dot(v)));
                Vector2d pb = ExactMath.CanonicalPoint(new Vector2d(b3.Dot(u), b3.Dot(v)));
                if (ExactMath.PointsEqual(pa, pb)) continue;

                int ia = AddPt(pa), ib = AddPt(pb);
                if (ia == ib) continue;
                var key = ia < ib ? (ia, ib) : (ib, ia);
                if (segSet.Add(key))
                {
                    sc.SilhouetteEdges.Add((pa, pb));
                    cdt.Segments.Add(new Mesh2Segment(ia, ib));
                    segList.Add(new Seg2(pa, pb, 0, cdt.Segments.Count - 1));
                }
            }

            sc.EdgeCdtInput = cdt;
            var rep = new OracleReport();
            new SegmentBvh(segList).CheckAllIntersections(rep, allowSharedEndpoints: true);
            sc.HasEdgeCrossings = !rep.Ok;
            return sc;
        }

        public static List<Vector2d> ScalePoints(IReadOnlyList<Vector2d> pts, double scale)
        {
            var res = new List<Vector2d>(pts.Count);
            for (int i = 0; i < pts.Count; ++i)
                res.Add(new Vector2d(pts[i].x * scale, pts[i].y * scale));
            return res;
        }

        public static ConstrainedMesh2Input ScaleInput(ConstrainedMesh2Input src, double scale)
        {
            var dst = new ConstrainedMesh2Input();
            foreach (var p in src.Points)
                dst.Points.Add(new Vector2d(p.x * scale, p.y * scale));
            foreach (var s in src.Segments)
                dst.Segments.Add(s);
            foreach (var r in src.Rings)
                dst.Rings.Add(new Mesh2Ring((int[])r.Vertices.Clone(), r.Hole, r.Marker) { Locked = r.Locked });
            foreach (var h in src.HoleSeeds)
                dst.HoleSeeds.Add(new Vector2d(h.x * scale, h.y * scale));
            foreach (var rg in src.Regions)
                dst.Regions.Add(new Mesh2Region
                {
                    Ring = rg.Ring == null ? null : (int[])rg.Ring.Clone(),
                    Seed = new Vector2d(rg.Seed.x * scale, rg.Seed.y * scale),
                    Label = rg.Label,
                    MaxArea = rg.MaxArea.HasValue ? rg.MaxArea.Value * scale * scale : (double?)null
                });
            return dst;
        }

        /// <summary> Translates &amp; scales input so max box side equals targetSize (centered at origin) plus optional offset. </summary>
        public static ConstrainedMesh2Input NormalizeInput(ConstrainedMesh2Input src, double targetSize, Vector2d offset, out double maxDiag)
        {
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            foreach (var p in src.Points)
            {
                if (p.x < minX) minX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.x > maxX) maxX = p.x;
                if (p.y > maxY) maxY = p.y;
            }
            double dx = maxX - minX, dy = maxY - minY;
            maxDiag = Math.Sqrt(dx * dx + dy * dy);
            double span = Math.Max(dx, dy);
            double s = span > 0 ? targetSize / span : 1.0;
            double cx = 0.5 * (minX + maxX);
            double cy = 0.5 * (minY + maxY);

            var dst = new ConstrainedMesh2Input();
            foreach (var p in src.Points)
                dst.Points.Add(new Vector2d((p.x - cx) * s + offset.x, (p.y - cy) * s + offset.y));
            foreach (var seg in src.Segments)
                dst.Segments.Add(seg);
            foreach (var r in src.Rings)
                dst.Rings.Add(new Mesh2Ring((int[])r.Vertices.Clone(), r.Hole, r.Marker) { Locked = r.Locked });
            foreach (var h in src.HoleSeeds)
                dst.HoleSeeds.Add(new Vector2d((h.x - cx) * s + offset.x, (h.y - cy) * s + offset.y));
            return dst;
        }

        public static List<GeneralPolygon2d> ScalePolygons(IReadOnlyList<GeneralPolygon2d> polys, double scale)
        {
            var res = new List<GeneralPolygon2d>(polys.Count);
            foreach (var gp in polys)
            {
                var ngp = new GeneralPolygon2d();
                var outerPts = new Vector2d[gp.Outer.VertexCount];
                for (int i = 0; i < outerPts.Length; ++i)
                    outerPts[i] = new Vector2d(gp.Outer[i].x * scale, gp.Outer[i].y * scale);
                ngp.Outer = new Polygon2d(outerPts);
                foreach (var h in gp.Holes)
                {
                    var hp = new Vector2d[h.VertexCount];
                    for (int i = 0; i < hp.Length; ++i)
                        hp[i] = new Vector2d(h[i].x * scale, h[i].y * scale);
                    ngp.AddHole(new Polygon2d(hp), false, false);
                }
                res.Add(ngp);
            }
            return res;
        }

        public static double BoundingBoxDiag(ConstrainedMesh2Input input)
        {
            if (input == null || input.Points.Count == 0) return 0.0;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            foreach (var p in input.Points)
            {
                if (p.x < minX) minX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.x > maxX) maxX = p.x;
                if (p.y > maxY) maxY = p.y;
            }
            double dx = maxX - minX, dy = maxY - minY;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        public static double BoundingBoxDiag(IReadOnlyList<GeneralPolygon2d> polys)
        {
            if (polys == null || polys.Count == 0) return 0.0;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            foreach (var gp in polys)
            {
                if (gp?.Outer == null) continue;
                var b = gp.Outer.Bounds;
                if (b.Min.x < minX) minX = b.Min.x;
                if (b.Min.y < minY) minY = b.Min.y;
                if (b.Max.x > maxX) maxX = b.Max.x;
                if (b.Max.y > maxY) maxY = b.Max.y;
            }
            if (!double.IsFinite(minX)) return 0.0;
            double dx = maxX - minX, dy = maxY - minY;
            return Math.Sqrt(dx * dx + dy * dy);
        }
    }
}
