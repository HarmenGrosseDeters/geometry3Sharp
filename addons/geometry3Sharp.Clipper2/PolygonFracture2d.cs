// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace g3.Clipper2
{
    /// <summary> One piece of a fractured polygon. </summary>
    public sealed class Fracture2dShard
    {
        /// <summary> The piece: outer boundary counter-clockwise, holes clockwise. </summary>
        public GeneralPolygon2d Polygon { get; }
        /// <summary> Index (in the sites list) of the site whose Voronoi cell holds the piece. </summary>
        public int Site { get; }

        internal Fracture2dShard(GeneralPolygon2d polygon, int site)
        {
            Polygon = polygon; Site = site;
        }
    }

    /// <summary> The pieces of a fractured polygon. </summary>
    public sealed class Fracture2dResult
    {
        public Clipper2Status Status { get; }
        /// <summary> Why the status is not Success; null on success. </summary>
        public string Error { get; }
        public bool Ok => Status == Clipper2Status.Success;
        /// <summary> The pieces, ordered by site. A cell that does not meet the polygon has none; a cell can have several. </summary>
        public IReadOnlyList<Fracture2dShard> Shards { get; }
        /// <summary> Indices of sites that fell on the same grid point as an earlier site and were merged into it. </summary>
        public IReadOnlyList<int> MergedSites { get; }
        /// <summary> The integer grid of the computation; all shard vertices are on it. </summary>
        public ClipperFrame Frame { get; }

        internal Fracture2dResult(Clipper2Status status, string error, IReadOnlyList<Fracture2dShard> shards, IReadOnlyList<int> merged, ClipperFrame frame)
        {
            Status = status; Error = error; Shards = shards ?? new Fracture2dShard[0]; MergedSites = merged ?? new int[0]; Frame = frame;
        }
    }

    /// <summary>
    /// Fracture of a polygon (holes allowed) into the parts that lie in the Voronoi cells of given sites, eg for destructible 2D
    /// objects. The cells are the dual of the exact Delaunay triangulation of the sites (<see cref="DelaunayMesh2"/>) plus four
    /// far auxiliary points that close the outer cells. Sites are snapped to the grid of the computation and every Voronoi vertex
    /// is computed once, exactly, and rounded once to that grid, so neighbouring shards share their vertices. Each cell is then
    /// intersected with the polygon (<see cref="Clipper2Polygons"/>). The result is deterministic.
    /// </summary>
    public static class PolygonFracture2d
    {
        /// <summary>
        /// The shards of <paramref name="polygon"/> for the Voronoi cells of <paramref name="sites"/> (inside or outside the
        /// polygon). Options: <see cref="Clipper2Options.PrecisionBits"/>, <see cref="Clipper2Options.Frame"/>,
        /// <see cref="Clipper2Options.FillRule"/> and <see cref="Clipper2Options.PreserveCollinear"/> as for the booleans. The grid
        /// covers polygon and sites, so far sites make it coarser; without a Frame a polygon below 16 grid units gets a status. A polygon
        /// thinner than a grid unit can give no shard.
        /// </summary>
        public static Fracture2dResult Voronoi(GeneralPolygon2d polygon, IReadOnlyList<Vector2d> sites, Clipper2Options options = null)
        {
            if (polygon == null) throw new ArgumentNullException(nameof(polygon));
            if (sites == null) throw new ArgumentNullException(nameof(sites));
            options = options ?? new Clipper2Options();
            if (sites.Count == 0) return Fail(Clipper2Status.InvalidParameter, "no sites");
            var bounds = AxisAlignedBox2d.Empty;
            if (polygon.Outer != null)
                foreach (Vector2d v in polygon.Outer.Vertices) {
                    if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y)) return Fail(Clipper2Status.InvalidInput, "polygon vertex is not finite");
                    bounds.Contain(v);
                }
            // the extent of the polygon alone (0 for an empty polygon, which has no shards)
            double polygonExtent = bounds.Min.x <= bounds.Max.x ? Math.Max(bounds.Width, bounds.Height) : 0;
            foreach (Vector2d v in sites) {
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y)) return Fail(Clipper2Status.InvalidInput, "site is not finite");
                bounds.Contain(v);
            }
            if (!ClipperFrame.IsFinite(bounds.Width) || !ClipperFrame.IsFinite(bounds.Height))
                return Fail(Clipper2Status.InvalidInput, "input coordinate is not finite or too large");

            // the auxiliary points sit at Far times the half extent; the grid must hold them
            const int Far = 8;
            double half = Math.Max(bounds.Width, bounds.Height) * 0.5;
            if (half == 0) half = 1;
            ClipperFrame frame;
            if (options.Frame.HasValue) frame = options.Frame.Value;
            else if (!ClipperFrame.ForBounds(bounds, Far * half, options.PrecisionBits, out frame))
                return Fail(Clipper2Status.InvalidInput, "no grid for this input (extent or PrecisionBits out of range)");
            if (!(frame.Scale > 0) || !((Far + 2) * half * frame.Scale <= ClipperFrame.MaxIntegerCoordinate))
                return Fail(Clipper2Status.InvalidParameter, "Frame: the input with its auxiliary points does not fit into 2^52 grid units");

            if (!options.Frame.HasValue && polygonExtent > 0 && polygonExtent * frame.Scale < 16)
                return Fail(Clipper2Status.InvalidParameter, "the polygon spans less than 16 grid units: a site is too far from it, or PrecisionBits is too low");

            // sites on the grid, duplicates merged (the first one wins)
            var points = new List<Vector2d>();
            var siteOfPoint = new List<int>();
            var merged = new List<int>();
            var seen = new HashSet<(double, double)>();
            var box = AxisAlignedBox2d.Empty;
            try {
                box.Contain(Grid(frame, bounds.Min));
                box.Contain(Grid(frame, bounds.Max));
                for (int i = 0; i < sites.Count; ++i) {
                    Vector2d g = Grid(frame, sites[i]);
                    if (!seen.Add((g.x, g.y))) { merged.Add(i); continue; }
                    points.Add(g);
                    siteOfPoint.Add(i);
                }
            } catch (ArgumentOutOfRangeException) {
                return Fail(Clipper2Status.InvalidParameter, "input outside the given Frame");
            }
            int n = points.Count;
            double r = Math.Max(1.0, Math.Round(Far * half * frame.Scale));
            Vector2d c = new Vector2d(Math.Round(box.Center.x), Math.Round(box.Center.y));
            points.Add(c + new Vector2d(r, 0)); points.Add(c + new Vector2d(0, r));
            points.Add(c - new Vector2d(r, 0)); points.Add(c - new Vector2d(0, r));

            var tri = new DelaunayMesh2().Compute(points);
            if (tri.Status != Triangulation2Status.Success)
                return Fail(Clipper2Status.Failed, "Delaunay triangulation of the sites: " + tri.FailureKind);

            // per site: for the triangle (site, a, b): a -> (b, circumcentre); the triangles around the site chain up counter-clockwise
            var fans = new Dictionary<int, (int next, Vector2d centre)>[n];
            for (int i = 0; i < n; ++i) fans[i] = new Dictionary<int, (int, Vector2d)>();
            foreach (Index3i t in tri.Mesh.Triangles) {
                Vector2d centre = Circumcentre(points[t.a], points[t.b], points[t.c]);
                for (int k = 0; k < 3; ++k)
                    if (t[k] < n) fans[t[k]][t[(k + 1) % 3]] = (t[(k + 2) % 3], centre);
            }

            var cellOptions = new Clipper2Options { FillRule = options.FillRule, PrecisionBits = options.PrecisionBits, Frame = frame, PreserveCollinear = options.PreserveCollinear };
            var subject = polygonExtent > 0 ? new[] { polygon } : new GeneralPolygon2d[0];
            var shards = new List<Fracture2dShard>();
            for (int i = 0; i < n; ++i) {
                int start = int.MaxValue;
                foreach (int a in fans[i].Keys) start = Math.Min(start, a);
                var cell = new Polygon2d();
                int at = start;
                for (int count = 0; count < fans[i].Count; ++count) {
                    var (next, centre) = fans[i][at];
                    var v = new Vector2d(frame.Origin.x + centre.x / frame.Scale, frame.Origin.y + centre.y / frame.Scale);
                    if (cell.VertexCount == 0 || cell[cell.VertexCount - 1] != v) cell.AppendVertex(v);
                    at = next;
                }
                if (cell.VertexCount < 3) continue;
                var cut = Clipper2Polygons.Intersection(subject, new[] { new GeneralPolygon2d(cell) }, cellOptions);
                if (!cut.Ok) return Fail(cut.Status, "site " + siteOfPoint[i] + ": " + cut.Error);
                foreach (GeneralPolygon2d g in cut.Polygons) shards.Add(new Fracture2dShard(g, siteOfPoint[i]));
            }
            return new Fracture2dResult(Clipper2Status.Success, null, shards, merged, frame);
        }

        static Fracture2dResult Fail(Clipper2Status status, string error) => new Fracture2dResult(status, error, null, null, default(ClipperFrame));

        /// <summary> p in grid units. </summary>
        static Vector2d Grid(ClipperFrame frame, Vector2d p)
        {
            var q = frame.ToPoint(p);
            return new Vector2d((double)q.X, (double)q.Y);   // (without the casts the float constructor is chosen)
        }

        /// <summary> The circumcentre of a counter-clockwise triangle with integer corners, computed exactly and rounded to integers. </summary>
        static Vector2d Circumcentre(Vector2d a, Vector2d b, Vector2d c)
        {
            BigInteger bx = (long)b.x - (long)a.x, by = (long)b.y - (long)a.y;
            BigInteger cx = (long)c.x - (long)a.x, cy = (long)c.y - (long)a.y;
            BigInteger d = 2 * (bx * cy - by * cx);       // > 0
            BigInteger b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
            return new Vector2d((double)((long)a.x + (long)Round(cy * b2 - by * c2, d)), (double)((long)a.y + (long)Round(bx * c2 - cx * b2, d)));
        }

        /// <summary> num / den rounded to the nearest integer (halves up), den > 0. </summary>
        static BigInteger Round(BigInteger num, BigInteger den)
        {
            BigInteger twice = 2 * num + den, q = BigInteger.DivRem(twice, 2 * den, out BigInteger rem);
            return rem.Sign < 0 ? q - 1 : q;
        }
    }
}
