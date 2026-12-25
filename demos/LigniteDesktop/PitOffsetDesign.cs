using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary>
    /// Pit and bench design from offsets (docs/internal/design/MINE_PIT_OFFSETS.md). The pit void of a <see cref="PitDesign"/> becomes a closed, faceted solid
    /// (planar wall, berm and floor facets, sharp bench edges); <see cref="MeshMiteredOffset"/> grows it into the crest safety envelope and
    /// <see cref="MeshOffset"/> grows protected areas into buffer zones. The separation of the two is decided exactly (boolean) and cross-checked by sampled distances.
    /// Everything here is a design aid of the demo: NOT CERTIFIED. Coordinates are metres; an origin (UTM easting and northing) can be added to every vertex so that the
    /// offsets run in the frame of the real data.
    /// </summary>
    public static class PitSolids
    {
        /// <summary> the polygon moved outward by <paramref name="d"/> (inward when negative) with sharp (mitered) corners; the polygon is counter-clockwise and convex </summary>
        public static List<(double X, double Y)> MiteredRing(IReadOnlyList<(double X, double Y)> ccw, double d)
        {
            int n = ccw.Count;
            var res = new List<(double, double)>(n);
            for (int i = 0; i < n; ++i) {
                var p0 = ccw[(i + n - 1) % n]; var p1 = ccw[i]; var p2 = ccw[(i + 1) % n];
                double ax = p1.X - p0.X, ay = p1.Y - p0.Y, bx = p2.X - p1.X, by = p2.Y - p1.Y;
                double la = Math.Sqrt(ax * ax + ay * ay), lb = Math.Sqrt(bx * bx + by * by);
                // outward normals (right of the direction of travel of a counter-clockwise polygon)
                double n1x = ay / la, n1y = -ax / la, n2x = by / lb, n2y = -bx / lb;
                double k = 1.0 + n1x * n2x + n1y * n2y;
                if (!(k > 1e-9)) throw new ArgumentException("the polygon has a reversal");
                if (ax * by - ay * bx < -1e-9 * la * lb) throw new ArgumentException("the polygon must be convex and counter-clockwise");
                res.Add((p1.X + d * (n1x + n2x) / k, p1.Y + d * (n1y + n2y) / k));
            }
            return res;
        }

        /// <summary> the corners (signed plan distance to the floor, height) of the design stair from the floor to the outer rim of the top berm </summary>
        public static List<(double D, double Z)> StairProfile(PitDesign design)
        {
            var pts = new List<(double D, double Z)> { (0.0, design.P.FloorZ) };
            void Add(double d, double z) { var l = pts[pts.Count - 1]; if (Math.Abs(l.D - d) > 1e-9 || Math.Abs(l.Z - z) > 1e-9) pts.Add((d, z)); }
            foreach (var b in design.Benches) { Add(b.ToeD, b.ToeZ); Add(b.CrestD, b.CrestZ); Add(b.ToeD + design.CycleM, b.CrestZ); }
            return pts;
        }

        /// <summary>
        /// The air above the design surface as a closed solid: floor, the stair of walls and berms (a ring of the floor outline at every corner of the profile),
        /// the vertical rim wall at the outer edge of the top berm and a flat roof <paramref name="roofAboveTopM"/> above the top berm.
        /// Every wall and berm facet is a planar trapezoid between two mitered rings; the origin is added to the coordinates.
        /// </summary>
        public static DMesh3 VoidSolid(PitDesign design, double roofAboveTopM = 20.0, double originX = 0, double originY = 0, double originZ = 0)
        {
            if (design == null || !design.Valid) throw new ArgumentException("the design must be valid");
            var prof = StairProfile(design);
            var last = prof[prof.Count - 1];
            prof.Add((last.D, last.Z + roofAboveTopM));
            var floorV = design.Floor.Vertices;
            int n = floorV.Count, m = prof.Count;
            var mesh = new DMesh3(false, false, false);
            var ring = new int[m][];
            for (int j = 0; j < m; ++j) {
                var r = j == 0 ? floorV.ToList() : MiteredRing(floorV, prof[j].D);
                ring[j] = new int[n];
                for (int i = 0; i < n; ++i) ring[j][i] = mesh.AppendVertex(new Vector3d(r[i].X + originX, r[i].Y + originY, prof[j].Z + originZ));
            }
            for (int j = 0; j + 1 < m; ++j)
                for (int i = 0; i < n; ++i) {
                    int i1 = (i + 1) % n;
                    int a = ring[j][i], b = ring[j][i1], c = ring[j + 1][i1], d = ring[j + 1][i];
                    // the normal points out of the void (into the rock below and beside it)
                    mesh.AppendTriangle(a, b, c); mesh.AppendTriangle(a, c, d);
                }
            // floor (normal down) and roof (normal up) as fans; a convex polygon
            for (int i = 1; i + 1 < n; ++i) {
                mesh.AppendTriangle(ring[0][0], ring[0][i + 1], ring[0][i]);
                mesh.AppendTriangle(ring[m - 1][0], ring[m - 1][i], ring[m - 1][i + 1]);
            }
            return mesh;
        }

        /// <summary> the polygon (simple, any orientation) as a closed prism between two heights; ear clipping in a local frame, then the origin is added </summary>
        public static DMesh3 ExtrudeFootprint(IReadOnlyList<(double X, double Y)> polygon, double zLo, double zHi, double originX = 0, double originY = 0, double originZ = 0)
        {
            var p = polygon.ToList();
            if (p.Count > 1 && p[0] == p[p.Count - 1]) p.RemoveAt(p.Count - 1);
            if (p.Count < 3) throw new ArgumentException("a footprint needs three vertices");
            double cx = p.Average(q => q.X), cy = p.Average(q => q.Y);
            var l = p.Select(q => (X: q.X - cx, Y: q.Y - cy)).ToList();
            if (SignedArea(l) < 0) l.Reverse();
            var tris = EarClip(l);
            int n = l.Count;
            var mesh = new DMesh3(false, false, false);
            var lo = new int[n]; var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                lo[i] = mesh.AppendVertex(new Vector3d(l[i].X + cx + originX, l[i].Y + cy + originY, zLo + originZ));
                hi[i] = mesh.AppendVertex(new Vector3d(l[i].X + cx + originX, l[i].Y + cy + originY, zHi + originZ));
            }
            foreach (var t in tris) { mesh.AppendTriangle(hi[t.a], hi[t.b], hi[t.c]); mesh.AppendTriangle(lo[t.a], lo[t.c], lo[t.b]); }
            for (int i = 0; i < n; ++i) {
                int i1 = (i + 1) % n;
                mesh.AppendTriangle(lo[i], lo[i1], hi[i1]); mesh.AppendTriangle(lo[i], hi[i1], hi[i]);
            }
            return mesh;
        }

        /// <summary>
        /// A closed block under a terrain: the heights of <paramref name="terrain"/> on a regular grid of cells (two triangles per cell, the diagonal alternating),
        /// vertical sides and a flat bottom at <paramref name="bottomZ"/>. Nearly coplanar real terrain (centimetre noise on kilometres) is the demanding input of an offset.
        /// </summary>
        public static DMesh3 TerrainBlock(Func<double, double, double> terrain, double x0, double y0, double x1, double y1, double cellM, double bottomZ, double originX = 0, double originY = 0, double originZ = 0)
        {
            int nx = Math.Max(1, (int)Math.Round((x1 - x0) / cellM)), ny = Math.Max(1, (int)Math.Round((y1 - y0) / cellM));
            double dx = (x1 - x0) / nx, dy = (y1 - y0) / ny;
            var mesh = new DMesh3(false, false, false);
            var top = new int[(nx + 1) * (ny + 1)];
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) {
                double x = x0 + i * dx, y = y0 + j * dy, z = terrain(x, y);
                if (!(z > bottomZ + 1.0)) throw new ArgumentException("the terrain must lie above the bottom everywhere");
                top[i + j * (nx + 1)] = mesh.AppendVertex(new Vector3d(x + originX, y + originY, z + originZ));
            }
            var bot = new Dictionary<int, int>();   // bottom vertices under the boundary of the grid
            int Bot(int i, int j)
            {
                int key = i + j * (nx + 1);
                if (!bot.TryGetValue(key, out int v)) { v = mesh.AppendVertex(new Vector3d(x0 + i * dx + originX, y0 + j * dy + originY, bottomZ + originZ)); bot[key] = v; }
                return v;
            }
            int T(int i, int j) => top[i + j * (nx + 1)];
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                if (((i + j) & 1) == 0) { mesh.AppendTriangle(T(i, j), T(i + 1, j), T(i + 1, j + 1)); mesh.AppendTriangle(T(i, j), T(i + 1, j + 1), T(i, j + 1)); }
                else { mesh.AppendTriangle(T(i, j), T(i + 1, j), T(i, j + 1)); mesh.AppendTriangle(T(i + 1, j), T(i + 1, j + 1), T(i, j + 1)); }
            }
            // bottom: one quad, fanned over the boundary of the grid; the sides connect the top boundary to it
            var ring = new List<(int i, int j)>();
            for (int i = 0; i < nx; ++i) ring.Add((i, 0));
            for (int j = 0; j < ny; ++j) ring.Add((nx, j));
            for (int i = nx; i > 0; --i) ring.Add((i, ny));
            for (int j = ny; j > 0; --j) ring.Add((0, j));
            for (int k = 0; k < ring.Count; ++k) {
                var a = ring[k]; var b = ring[(k + 1) % ring.Count];
                // outward side facet (counter-clockwise ring seen from above): bottom a, bottom b, top b, top a
                mesh.AppendTriangle(Bot(a.i, a.j), Bot(b.i, b.j), T(b.i, b.j)); mesh.AppendTriangle(Bot(a.i, a.j), T(b.i, b.j), T(a.i, a.j));
            }
            // the flat bottom is a fan from a centre vertex (a fan from a corner would be flat triangles along the collinear boundary vertices)
            int c0 = mesh.AppendVertex(new Vector3d(0.5 * (x0 + x1) + originX, 0.5 * (y0 + y1) + originY, bottomZ + originZ));
            for (int k = 0; k < ring.Count; ++k) { var a = ring[k]; var b = ring[(k + 1) % ring.Count]; mesh.AppendTriangle(c0, Bot(b.i, b.j), Bot(a.i, a.j)); }
            return mesh;
        }

        /// <summary> a road centre line as a corridor polygon of the given half width (left side, then right side back); null where the polygon would not be simple (tight bends) </summary>
        public static List<(double X, double Y)> CorridorPolygon(IReadOnlyList<(double X, double Y)> line, double halfWidth)
        {
            var pts = new List<(double X, double Y)>();
            foreach (var q in line) if (pts.Count == 0 || Math.Abs(q.X - pts[pts.Count - 1].X) + Math.Abs(q.Y - pts[pts.Count - 1].Y) > 1e-3) pts.Add(q);
            if (pts.Count < 2) return null;
            var left = new List<(double X, double Y)>(); var right = new List<(double X, double Y)>();
            for (int i = 0; i < pts.Count; ++i) {
                double tx0 = i > 0 ? pts[i].X - pts[i - 1].X : pts[i + 1].X - pts[i].X, ty0 = i > 0 ? pts[i].Y - pts[i - 1].Y : pts[i + 1].Y - pts[i].Y;
                double tx1 = i + 1 < pts.Count ? pts[i + 1].X - pts[i].X : tx0, ty1 = i + 1 < pts.Count ? pts[i + 1].Y - pts[i].Y : ty0;
                double l0 = Math.Sqrt(tx0 * tx0 + ty0 * ty0), l1 = Math.Sqrt(tx1 * tx1 + ty1 * ty1);
                double n0x = -ty0 / l0, n0y = tx0 / l0, n1x = -ty1 / l1, n1y = tx1 / l1;   // left normals
                double k = 1.0 + n0x * n1x + n0y * n1y;
                if (!(k > 0.2)) return null;
                double mx = (n0x + n1x) / k * halfWidth, my = (n0y + n1y) / k * halfWidth;
                left.Add((pts[i].X + mx, pts[i].Y + my)); right.Add((pts[i].X - mx, pts[i].Y - my));
            }
            right.Reverse(); left.AddRange(right);
            return left;
        }

        public static double SignedArea(IReadOnlyList<(double X, double Y)> p)
        {
            double a = 0; for (int i = 0; i < p.Count; ++i) { var u = p[i]; var v = p[(i + 1) % p.Count]; a += u.X * v.Y - v.X * u.Y; }
            return a * 0.5;
        }

        /// <summary> ear clipping of a simple counter-clockwise polygon (O(n^3) worst case; footprints have a few hundred vertices) </summary>
        public static List<(int a, int b, int c)> EarClip(IReadOnlyList<(double X, double Y)> p)
        {
            var idx = Enumerable.Range(0, p.Count).ToList();
            var res = new List<(int, int, int)>();
            double Cross(int a, int b, int c) => (p[b].X - p[a].X) * (p[c].Y - p[a].Y) - (p[b].Y - p[a].Y) * (p[c].X - p[a].X);
            int guard = 0;
            while (idx.Count > 3 && guard++ < 100000) {
                bool clipped = false;
                for (int k = 0; k < idx.Count; ++k) {
                    int ia = idx[(k + idx.Count - 1) % idx.Count], ib = idx[k], ic = idx[(k + 1) % idx.Count];
                    if (Cross(ia, ib, ic) <= 0) continue;
                    bool ear = true;
                    foreach (int q in idx) {
                        if (q == ia || q == ib || q == ic) continue;
                        if (Cross(ia, ib, q) >= 0 && Cross(ib, ic, q) >= 0 && Cross(ic, ia, q) >= 0) { ear = false; break; }
                    }
                    if (!ear) continue;
                    res.Add((ia, ib, ic)); idx.RemoveAt(k); clipped = true; break;
                }
                if (!clipped) { // collinear or degenerate remainder: drop the flattest vertex
                    int best = 0; double bc = double.MaxValue;
                    for (int k = 0; k < idx.Count; ++k) { double c = Math.Abs(Cross(idx[(k + idx.Count - 1) % idx.Count], idx[k], idx[(k + 1) % idx.Count])); if (c < bc) { bc = c; best = k; } }
                    idx.RemoveAt(best);
                }
            }
            if (idx.Count == 3) res.Add((idx[0], idx[1], idx[2]));
            return res;
        }
    }

    /// <summary> the outcome of one offset call: status, size and cleanliness are recorded, never hidden </summary>
    public sealed class OffsetOutcome
    {
        public string Kind;                 // "mitered" or "euclid"
        public double DistanceM;
        public string Status;               // library status name
        public bool Ok;                     // success and clean
        public string Error = "";
        public string NotClean;             // MeshRobustRepair.NotCleanReason of the result, null = clean
        public DMesh3 Result;
        public double VolumeM3;
        public int Triangles;
        public long Milliseconds;
        public bool BandCertified;          // MeshOffset only
        public double BandDeviationM = double.NaN;
        public bool RoundingClean = true;   // MeshMiteredOffset only
        /// <summary> a buffer counts only when it is clean, its distance band is certified and it is free of self-intersections </summary>
        public static bool BufferAccepted(string notClean, bool bandCertified, bool selfIntersectionFree) => notClean == null && bandCertified && selfIntersectionFree;
        public override string ToString() => $"{Kind} d={DistanceM:G6} {Status} ok={Ok} tris={Triangles} vol={VolumeM3:G9} {Milliseconds} ms {Error}{(NotClean != null ? " [not clean: " + NotClean + "]" : "")}";
    }

    /// <summary> safety envelope and buffer zones of a pit design, decided with exact booleans </summary>
    public static class PitSafetyZones
    {
        public static double Volume(DMesh3 m)
        {
            // about the first vertex: the volume of a part far from the origin (UTM) is otherwise cancellation noise
            var o = m.GetVertex(m.VertexIndices().First()); double v = 0;
            Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero, p2 = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref p0, ref p1, ref p2);
                Vector3d a = p0 - o, b = p1 - o, c = p2 - o;
                v += a.Dot(b.Cross(c));
            }
            return v / 6.0;
        }

        /// <summary> the crest safety envelope: the pit void with every face moved out by <paramref name="setbackM"/>, edges mitered (sharp bench edges) </summary>
        public static OffsetOutcome Envelope(DMesh3 pitVoid, double setbackM, Action<MeshMiteredOffset> tweak = null)
        {
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset { Mesh = pitVoid, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = setbackM };
            tweak?.Invoke(op);
            var o = new OffsetOutcome { Kind = "mitered", DistanceM = setbackM };
            bool ran = false;
            try { ran = op.Compute(); } catch (Exception e) { o.Error = "exception: " + e.GetType().Name + ": " + e.Message; }
            o.Milliseconds = sw.ElapsedMilliseconds;
            o.Status = op.Status.ToString(); if (o.Error.Length == 0) o.Error = op.Error ?? "";
            o.RoundingClean = op.RoundingClean;
            if (ran && op.Status == MeshMiteredOffset.OffsetStatus.Success && op.Result != null) {
                o.Result = op.Result; o.Triangles = op.Result.TriangleCount; o.VolumeM3 = Volume(op.Result);
                o.NotClean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(op.Result)) ? null : MeshRobustRepair.NotCleanReason(op.Result);
                o.Ok = o.NotClean == null;
            }
            return o;
        }

        /// <summary> the buffer zone of a protected area: a Euclidean offset with a certified distance band </summary>
        public static OffsetOutcome Buffer(DMesh3 zoneSolid, double bufferM, Action<MeshOffset> tweak = null)
        {
            var sw = Stopwatch.StartNew();
            var op = new MeshOffset(zoneSolid, bufferM);
            tweak?.Invoke(op);
            var o = new OffsetOutcome { Kind = "euclid", DistanceM = bufferM };
            bool ran = false;
            try { ran = op.Compute(); } catch (Exception e) { o.Error = "exception: " + e.GetType().Name + ": " + e.Message; }
            o.Milliseconds = sw.ElapsedMilliseconds;
            o.Status = op.ResultStatus.ToString();
            o.BandCertified = op.BandCertified; o.BandDeviationM = op.BandDeviation;
            if (ran && op.ResultStatus == MeshOffset.Status.Success && op.Result != null) {
                o.Result = op.Result; o.Triangles = op.Result.TriangleCount; o.VolumeM3 = Volume(op.Result);
                o.NotClean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(op.Result)) ? null : MeshRobustRepair.NotCleanReason(op.Result);
                o.Ok = OffsetOutcome.BufferAccepted(o.NotClean, op.BandCertified, op.SelfIntersectionFree);
                if (!o.Ok && o.NotClean == null) o.Error = (op.BandCertified ? "" : "band not certified; ") + (op.SelfIntersectionFree ? "" : "self-intersections");
            }
            return o;
        }

        /// <summary> exact volume of the intersection of two closed solids (0 = they do not overlap; touching counts as 0); NaN when the boolean failed </summary>
        public static double OverlapVolume(DMesh3 a, DMesh3 b, out string status)
        {
            var bo = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Intersection);
            bool ok;
            try { ok = bo.Compute(); } catch (Exception e) { status = "exception: " + e.Message; return double.NaN; }
            status = bo.Status.ToString();
            if (!ok) return double.NaN;
            if (bo.Result == null || bo.Result.TriangleCount == 0) return 0.0;
            return Volume(bo.Result);
        }

        /// <summary> cross-check without the boolean: the smallest distance from the vertices and edge midpoints of each mesh to the other mesh's surface (an upper bound of the surface distance, exact where the closest pair involves a vertex) </summary>
        public static double SampledMinDistance(DMesh3 a, DMesh3 b)
        {
            return Math.Min(OneWay(a, b), OneWay(b, a));
        }

        static double OneWay(DMesh3 from, DMesh3 to)
        {
            var tree = new DMeshAABBTree3(to, true);
            double best = double.MaxValue;
            foreach (int e in from.EdgeIndices()) {
                var ev = from.GetEdgeV(e);
                Vector3d p = from.GetVertex(ev.a), q = from.GetVertex(ev.b);
                foreach (var s in new[] { p, (p + q) * 0.5 }) {
                    int t = tree.FindNearestTriangle(s);
                    if (t < 0) continue;
                    Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                    to.GetTriVertices(t, ref v0, ref v1, ref v2);
                    double d = Math.Sqrt(new DistPoint3Triangle3(s, new Triangle3d(v0, v1, v2)).Compute().DistanceSquared);
                    if (d < best) best = d;
                }
            }
            return best;
        }
    }

    /// <summary> a closed way of OpenStreetMap as a polygon in the store's local metres (UTM 32N minus the origin) </summary>
    public sealed class OsmFootprint
    {
        public long Id; public string Name, Landuse, Highway;
        /// <summary> the way's first and last point are the same node (an area); an open way is a line (a road) </summary>
        public bool Closed;
        public List<(double X, double Y)> Polygon = new List<(double, double)>();
        public override string ToString() => $"way {Id} {Landuse} {Name} ({Polygon.Count} vertices)";
    }

    /// <summary> reads Overpass JSON (out geom) of closed ways; (c) OpenStreetMap contributors, ODbL: the data is never committed </summary>
    public static class OsmFootprints
    {
        const double A = 6378137.0, K0 = 0.9996, FalseE = 500000.0;

        /// <summary> longitude and latitude (degrees) to UTM 32N by Newton's method on <see cref="CopernicusDem.Utm32ToLonLat"/> (converges below a micrometre in a few steps) </summary>
        public static void LonLatToUtm32(double lonDeg, double latDeg, out double easting, out double northing)
        {
            double lon0 = 9.0 * Math.PI / 180.0, lat = latDeg * Math.PI / 180.0, dl = lonDeg * Math.PI / 180.0 - lon0;
            double e = FalseE + K0 * A * dl * Math.Cos(lat), n = K0 * A * lat;   // start: sphere-like
            for (int it = 0; it < 12; ++it) {
                CopernicusDem.Utm32ToLonLat(e, n, out double lo, out double la);
                CopernicusDem.Utm32ToLonLat(e + 1.0, n, out double loE, out double laE);
                CopernicusDem.Utm32ToLonLat(e, n + 1.0, out double loN, out double laN);
                double r0 = lonDeg - lo, r1 = latDeg - la;
                double a11 = loE - lo, a12 = loN - lo, a21 = laE - la, a22 = laN - la, det = a11 * a22 - a12 * a21;
                double de = (r0 * a22 - r1 * a12) / det, dn = (a11 * r1 - a21 * r0) / det;
                e += de; n += dn;
                if (Math.Abs(de) + Math.Abs(dn) < 1e-7) break;
            }
            easting = e; northing = n;
        }

        public static List<OsmFootprint> Load(string overpassJson, double originEasting, double originNorthing)
        {
            var res = new List<OsmFootprint>();
            using var doc = JsonDocument.Parse(overpassJson);
            foreach (var el in doc.RootElement.GetProperty("elements").EnumerateArray()) {
                if (el.GetProperty("type").GetString() != "way" || !el.TryGetProperty("geometry", out var g)) continue;
                var f = new OsmFootprint { Id = el.GetProperty("id").GetInt64() };
                if (el.TryGetProperty("tags", out var tags)) {
                    if (tags.TryGetProperty("name", out var nm)) f.Name = nm.GetString();
                    if (tags.TryGetProperty("landuse", out var lu)) f.Landuse = lu.GetString();
                    if (tags.TryGetProperty("highway", out var hw)) f.Highway = hw.GetString();
                }
                foreach (var pt in g.EnumerateArray()) {
                    LonLatToUtm32(pt.GetProperty("lon").GetDouble(), pt.GetProperty("lat").GetDouble(), out double e, out double n);
                    f.Polygon.Add((e - originEasting, n - originNorthing));
                }
                if (f.Polygon.Count > 3 && f.Polygon[0] == f.Polygon[f.Polygon.Count - 1]) { f.Polygon.RemoveAt(f.Polygon.Count - 1); f.Closed = true; }
                if (f.Polygon.Count >= 2 && (f.Closed || f.Highway != null)) res.Add(f);
            }
            return res;
        }

        /// <summary>
        /// Parses an OpenStreetMap API v0.6 /relation/{id}/full.json payload and stitches its outer way members into closed ring(s)
        /// in local store metres (UTM 32N minus origin). (c) OpenStreetMap contributors, ODbL 1.0 — cached in LocalAppData, never committed.
        /// </summary>
        public static List<List<(double X, double Y)>> LoadRelationOuterRings(string osmFullJson, double originEasting, double originNorthing)
        {
            var rings = new List<List<(double X, double Y)>>();
            if (string.IsNullOrWhiteSpace(osmFullJson)) return rings;

            var nodes = new Dictionary<long, (double lon, double lat)>();
            var ways = new Dictionary<long, List<long>>();
            var outerWayIds = new List<long>();

            using (var doc = JsonDocument.Parse(osmFullJson)) {
                if (!doc.RootElement.TryGetProperty("elements", out var elems)) return rings;
                foreach (var el in elems.EnumerateArray()) {
                    string type = el.GetProperty("type").GetString();
                    long id = el.GetProperty("id").GetInt64();
                    if (type == "node") {
                        nodes[id] = (el.GetProperty("lon").GetDouble(), el.GetProperty("lat").GetDouble());
                    } else if (type == "way" && el.TryGetProperty("nodes", out var wn)) {
                        var list = new List<long>();
                        foreach (var nid in wn.EnumerateArray()) list.Add(nid.GetInt64());
                        if (list.Count >= 2) ways[id] = list;
                    } else if (type == "relation" && el.TryGetProperty("members", out var members)) {
                        foreach (var m in members.EnumerateArray()) {
                            if (m.GetProperty("type").GetString() != "way") continue;
                            string role = m.TryGetProperty("role", out var r) ? (r.GetString() ?? "") : "";
                            if (role == "outer" || role == "") outerWayIds.Add(m.GetProperty("ref").GetInt64());
                        }
                    }
                }
            }

            // Stitch outer ways end-to-end into closed node-ID rings
            var unused = new List<List<long>>();
            foreach (long wid in outerWayIds)
                if (ways.TryGetValue(wid, out var w) && w.Count >= 2) unused.Add(new List<long>(w));

            while (unused.Count > 0) {
                var chain = unused[0];
                unused.RemoveAt(0);
                bool progress = true;
                while (progress && chain[0] != chain[chain.Count - 1]) {
                    progress = false;
                    long tail = chain[chain.Count - 1];
                    long head = chain[0];
                    for (int i = 0; i < unused.Count; ++i) {
                        var w = unused[i];
                        if (w[0] == tail) {
                            for (int k = 1; k < w.Count; ++k) chain.Add(w[k]);
                            unused.RemoveAt(i); progress = true; break;
                        }
                        if (w[w.Count - 1] == tail) {
                            for (int k = w.Count - 2; k >= 0; --k) chain.Add(w[k]);
                            unused.RemoveAt(i); progress = true; break;
                        }
                        if (w[w.Count - 1] == head) {
                            var next = new List<long>(w);
                            for (int k = 1; k < chain.Count; ++k) next.Add(chain[k]);
                            chain = next;
                            unused.RemoveAt(i); progress = true; break;
                        }
                        if (w[0] == head) {
                            var next = new List<long>(w); next.Reverse();
                            for (int k = 1; k < chain.Count; ++k) next.Add(chain[k]);
                            chain = next;
                            unused.RemoveAt(i); progress = true; break;
                        }
                    }
                }
                if (chain.Count >= 4 && chain[0] == chain[chain.Count - 1]) chain.RemoveAt(chain.Count - 1);
                var poly = new List<(double X, double Y)>(chain.Count);
                foreach (long nid in chain) {
                    if (!nodes.TryGetValue(nid, out var ll)) continue;
                    LonLatToUtm32(ll.lon, ll.lat, out double e, out double n);
                    poly.Add((e - originEasting, n - originNorthing));
                }
                if (poly.Count >= 3) rings.Add(poly);
            }
            return rings;
        }

        /// <summary>
        /// Rasterises closed polygon ring(s) into a maskSize x maskSize R8 clip mask (255 inside, 0 outside) with a smooth rounded
        /// outward margin of <paramref name="marginMetres"/> so the terrain rim stays intact.
        /// </summary>
        public static byte[] RasterizeClipMask(
            IReadOnlyList<IReadOnlyList<(double X, double Y)>> rings, double widthM, double heightM, int maskSize = 1024, double marginMetres = 250.0)
        {
            int S = Math.Clamp(maskSize, 64, 2048);
            var inside = new bool[S * S];
            if (rings == null || rings.Count == 0 || widthM <= 0 || heightM <= 0) return new byte[S * S];

            // Scanline even-odd rasterisation of all rings (parallel per row)
            System.Threading.Tasks.Parallel.For(0, S, iy => {
                double y = (iy + 0.5) * heightM / S;
                var xs = new List<double>();
                for (int r = 0; r < rings.Count; ++r) {
                    var poly = rings[r];
                    int m = poly.Count;
                    for (int i = 0, j = m - 1; i < m; j = i++) {
                        double y0 = poly[j].Y, y1 = poly[i].Y;
                        if ((y0 > y) == (y1 > y)) continue;
                        double x0 = poly[j].X, x1 = poly[i].X;
                        xs.Add(x0 + (y - y0) * (x1 - x0) / (y1 - y0));
                    }
                }
                if (xs.Count < 2) return;
                xs.Sort();
                int row = iy * S;
                for (int k = 0; k + 1 < xs.Count; k += 2) {
                    int raw0 = (int)Math.Floor(xs[k] / widthM * S);
                    int raw1 = (int)Math.Ceiling(xs[k + 1] / widthM * S);
                    if (raw1 < 0 || raw0 >= S) continue;
                    int ix0 = Math.Max(0, raw0);
                    int ix1 = Math.Min(S - 1, raw1);
                    for (int ix = ix0; ix <= ix1; ++ix) inside[row + ix] = true;
                }
            });

            // Fast exact metric Euclidean distance transform (Felzenszwalb-Huttenlocher 1D squared distance scaled to metres)
            // for isotropic rounded outward margin even when widthM != heightM
            double dxM = widthM / S, dyM = heightM / S;
            double edgeM = 0.5 * (dxM + dyM);
            var mask = new byte[S * S];
            if (marginMetres < 0.25 * edgeM) {
                for (int i = 0; i < inside.Length; ++i) mask[i] = inside[i] ? (byte)255 : (byte)0;
                return mask;
            }

            const float Inf = 1e12f;
            float xScale = (float)(dxM / dyM);
            var d1 = new float[S * S];
            var d2 = new float[S * S];
            System.Threading.Tasks.Parallel.For(0, S, y => {
                int row = y * S;
                float prev = Inf;
                for (int x = 0; x < S; ++x) {
                    prev = inside[row + x] ? 0f : prev + xScale;
                    d1[row + x] = prev * prev;
                }
                prev = Inf;
                for (int x = S - 1; x >= 0; --x) {
                    prev = inside[row + x] ? 0f : prev + xScale;
                    float sq = prev * prev;
                    if (sq < d1[row + x]) d1[row + x] = sq;
                }
            });

            // Vertical pass (exact parabola lower envelope per column, in units of dyM)
            System.Threading.Tasks.Parallel.For(0, S, x => {
                var v = new int[S];
                var z = new float[S + 1];
                int k = 0;
                v[0] = 0; z[0] = float.NegativeInfinity; z[1] = float.PositiveInfinity;
                for (int q = 1; q < S; ++q) {
                    float fq = d1[q * S + x];
                    float s;
                    while (true) {
                        int vk = v[k];
                        s = ((fq + q * q) - (d1[vk * S + x] + vk * vk)) / (2f * (q - vk));
                        if (s <= z[k]) { k--; } else break;
                    }
                    k++; v[k] = q; z[k] = s; z[k + 1] = float.PositiveInfinity;
                }
                k = 0;
                for (int q = 0; q < S; ++q) {
                    while (z[k + 1] < q) k++;
                    int vk = v[k];
                    float dq = q - vk;
                    d2[q * S + x] = dq * dq + d1[vk * S + x];
                }
            });

            float rOutM = (float)Math.Max(0.0, marginMetres);
            float dyMf = (float)dyM;
            float invEdgeM = (float)(1.0 / Math.Max(1e-6, edgeM));
            for (int i = 0; i < mask.Length; ++i) {
                float distM = MathF.Sqrt(d2[i]) * dyMf;
                float alpha = Math.Clamp((rOutM + 0.5f * (float)edgeM - distM) * invEdgeM, 0f, 1f);
                mask[i] = (byte)Math.Round(alpha * 255f);
            }
            return mask;
        }
    }
}
