// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3.Clipper2.Vendored;
// ClipType, FillRule, JoinType, EndType: this package's public enums (Enums.cs, found before the vendored ones);
// the work is done by the vendored sources (Bridge maps the enums)
using V = g3.Clipper2.Vendored;

namespace g3.Clipper2
{
    /// <summary> outcome of a Clipper2Polygons operation </summary>
    public enum Clipper2Status
    {
        /// <summary> computed; an empty result (eg the intersection of disjoint polygons) is also a success </summary>
        Success,
        /// <summary> an input coordinate is NaN or infinite, or the coordinates are too large or the extent too small for a grid (see ClipperFrame.ForBounds) </summary>
        InvalidInput,
        /// <summary> an option or argument is out of its range (see Error) </summary>
        InvalidParameter,
        /// <summary> Clipper2 reported a failure </summary>
        Failed
    }

    /// <summary>
    /// Options of the Clipper2Polygons operations. Each field says which operations read it; the defaults suit
    /// polygons in any units at any position.
    /// </summary>
    public class Clipper2Options
    {
        /// <summary>
        /// booleans: how the polygons of one operand combine where they overlap. Each GeneralPolygon2d is first
        /// turned into its region on its own: inside its outer ring (NonZero, either orientation) and outside all of its
        /// holes (overlapping holes, or holes reaching outside the outer ring, just subtract). So NonZero (default) and
        /// Positive give the union of overlapping polygons, EvenOdd lets overlaps cancel, Negative gives nothing. For
        /// raw rings (BooleanPaths) the winding numbers of the rings as given count.
        /// </summary>
        public FillRule FillRule = FillRule.NonZero;

        /// <summary>
        /// all operations: the inputs (with the margin of an offset or Minkowski pattern) are mapped to integers in
        /// ±2^PrecisionBits (ClipperFrame.ForBounds); the result vertices lie on that grid. Range 8 to 50.
        /// </summary>
        public int PrecisionBits = ClipperFrame.DefaultPrecisionBits;

        /// <summary>
        /// all operations: use this grid instead of one fitted to the input, eg a millimetre grid shared by several
        /// calls. The inputs (with the margin) must map within ±2^52 integer units, otherwise InvalidParameter.
        /// </summary>
        public ClipperFrame? Frame = null;

        /// <summary> booleans: keep vertices in the middle of straight edges (Clipper2 removes them by default) </summary>
        public bool PreserveCollinear = false;

        /// <summary>
        /// offsets: a concave vertex whose two offset edges meet inside both gets one point (their intersection) instead of
        /// the 3 points of Clipper2's detour, which the final union removes again (#1169). On by default (owner 2026-11-19):
        /// linear instead of quadratic time on dense smooth rings (100k vertices: 0.2 s instead of 20 s). The result differs
        /// from the detour's by the rounding of that point (a few grid units, more at the tip of a thin spike of the result or at a nearly straight vertex, where the single point is the more accurate);
        /// set false for Clipper2's output bit for bit.
        /// </summary>
        public bool SinglePointInnerJoin = true;

        /// <summary> offsets: corner treatment (Round default, Miter, Square, Bevel) </summary>
        public JoinType JoinType = JoinType.Round;

        /// <summary>
        /// offsets of polylines: end treatment (Round default, Butt, Square, or Joined to offset a closed polyline on
        /// both sides). EndType.Polygon is not allowed here (use Offset for polygons).
        /// </summary>
        public EndType EndType = EndType.Round;

        /// <summary>
        /// offsets with JoinType.Miter: the largest distance of a miter tip from the input vertex, in multiples of the
        /// offset distance; sharper corners are squared off. At least 1, default 2 (as in Clipper2); values above
        /// MaxMiterLimit are taken as MaxMiterLimit (the margin of the grid grows with it).
        /// </summary>
        public double MiterLimit = 2.0;

        /// <summary> the largest effective MiterLimit (1000: only corners sharper than about 0.1 degrees are cut differently) </summary>
        public const double MaxMiterLimit = 1000;

        /// <summary>
        /// offsets with round joins or ends: the largest distance between a true arc and its polygon, in input units.
        /// 0 (default): |delta| / 1000, about 70 segments per full circle, independent of the units. Values above
        /// |delta| / 4 are taken as |delta| / 4 (about 4 segments per circle).
        /// </summary>
        public double ArcTolerance = 0;
    }

    /// <summary> result of a Clipper2Polygons operation </summary>
    public class Clipper2Result
    {
        public Clipper2Status Status;
        /// <summary> why the status is not Success; null on success </summary>
        public string Error;
        /// <summary>
        /// closed results: one GeneralPolygon2d per outer boundary (counterclockwise) with its holes (clockwise);
        /// islands in holes are separate entries. The polygons do not overlap.
        /// </summary>
        public List<GeneralPolygon2d> Polygons = new List<GeneralPolygon2d>();
        /// <summary> open results: the pieces of clipped polylines (ClipPolyLines), simplified polylines (SimplifyPolyLines) </summary>
        public List<PolyLine2d> PolyLines = new List<PolyLine2d>();
        /// <summary> the integer grid the operation ran on; result vertices are on it </summary>
        public ClipperFrame Frame;

        public bool Ok => Status == Clipper2Status.Success;

        /// <summary> total area of Polygons (outer areas minus hole areas) </summary>
        public double Area => Polygons.Sum(p => p.Area);

        public override string ToString()
        {
            return Ok ? string.Format("Success: {0} polygons ({1} holes), {2} polylines, area {3}",
                                      Polygons.Count, Polygons.Sum(p => p.Holes.Count), PolyLines.Count, Area)
                      : Status + ": " + Error;
        }
    }

    /// <summary>
    /// Robust 2D polygon booleans, offsets, Minkowski sums and simplification for Polygon2d, GeneralPolygon2d and
    /// PolyLine2d, with Clipper2 (Angus Johnson, Boost-1.0; https://github.com/AngusJohnson/Clipper2).
    ///
    /// Clipper2 computes on integer coordinates; each call maps its inputs to a grid fitted to their bounds
    /// (ClipperFrame.ForBounds; Clipper2Options.PrecisionBits, default 2^40 grid units across the half extent) and
    /// the result back. So the results are robust for touching, overlapping and collinear input, scale invariant for
    /// power-of-two scales (bit for bit), independent of the position (UTM coordinates) up to the rounding of the
    /// translation. Input vertices are snapped to the grid and new vertices (intersections, offset arcs) are rounded to
    /// it, so a result vertex is off by about a grid spacing from its exact position. Results are
    /// deterministic (single-threaded). Nothing throws on bad input: see Clipper2Result.Status.
    ///
    /// The region of a GeneralPolygon2d is the inside of its outer ring (nonzero winding, so either orientation and
    /// both lobes of a self-intersecting ring count) minus the inside of its holes; rings of zero area add nothing.
    /// Limits: features smaller than the grid spacing vanish or are snapped (eg slivers of a few grid units of width).
    /// </summary>
    public static class Clipper2Polygons
    {
        /// <summary> union of all polygons of subject and clip (clip may be null) </summary>
        public static Clipper2Result Union(IEnumerable<GeneralPolygon2d> subject, IEnumerable<GeneralPolygon2d> clip = null, Clipper2Options options = null)
            => Boolean(ClipType.Union, subject, clip, options);

        /// <summary> the region inside both subject and clip </summary>
        public static Clipper2Result Intersection(IEnumerable<GeneralPolygon2d> subject, IEnumerable<GeneralPolygon2d> clip, Clipper2Options options = null)
            => Boolean(ClipType.Intersection, subject, clip, options);

        /// <summary> subject minus clip </summary>
        public static Clipper2Result Difference(IEnumerable<GeneralPolygon2d> subject, IEnumerable<GeneralPolygon2d> clip, Clipper2Options options = null)
            => Boolean(ClipType.Difference, subject, clip, options);

        /// <summary> the region inside exactly one of subject and clip </summary>
        public static Clipper2Result Xor(IEnumerable<GeneralPolygon2d> subject, IEnumerable<GeneralPolygon2d> clip, Clipper2Options options = null)
            => Boolean(ClipType.Xor, subject, clip, options);

        /// <summary>
        /// Boolean operation of two polygon sets. Each set is first filled with options.FillRule (its rings oriented,
        /// see Clipper2Options.FillRule), then combined by op.
        /// </summary>
        public static Clipper2Result Boolean(ClipType op, IEnumerable<GeneralPolygon2d> subject, IEnumerable<GeneralPolygon2d> clip, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<GeneralPolygon2d> s = List(subject), c = List(clip);
            var result = new Clipper2Result();
            if (!CheckBoolean(op, options, result) || !Prepare(Points(s).Concat(Points(c)), 0, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => Execute(op, options, Regions(frame, s), Regions(frame, c), null, result));
        }

        /// <summary>
        /// Boolean operation of raw rings, oriented as given: with FillRule NonZero, Positive or Negative a clockwise
        /// ring counts with winding number -1. Use this for self-intersecting rings or to control the fill exactly.
        /// </summary>
        public static Clipper2Result BooleanPaths(ClipType op, IEnumerable<Polygon2d> subject, IEnumerable<Polygon2d> clip, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<Polygon2d> s = List(subject), c = List(clip);
            var result = new Clipper2Result();
            if (!CheckBoolean(op, options, result) || !Prepare(s.Concat(c).SelectMany(p => p.Vertices), 0, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => Execute(op, options, Paths(s.Select(frame.ToPath)), Paths(c.Select(frame.ToPath)), null, result));
        }

        /// <summary>
        /// Clips open polylines by polygons: op Intersection keeps the pieces inside clip, Difference the pieces
        /// outside (Union and Xor keep the pieces outside, as in Clipper2). Pieces go to Result.PolyLines; Polygons
        /// stays empty. Polylines with fewer than 2 vertices are ignored.
        /// </summary>
        public static Clipper2Result ClipPolyLines(ClipType op, IEnumerable<PolyLine2d> lines, IEnumerable<GeneralPolygon2d> clip, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<PolyLine2d> l = List(lines).Where(p => p.VertexCount >= 2).ToList();
            List<GeneralPolygon2d> c = List(clip);
            var result = new Clipper2Result();
            if (!CheckBoolean(op, options, result) || !Prepare(l.SelectMany(p => p.Vertices).Concat(Points(c)), 0, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => Execute(op, options, new Paths64(), Regions(frame, c), Paths(l.Select(frame.ToPath)), result));
        }

        /// <summary>
        /// Offsets polygons by delta: delta &gt; 0 inflates (outer boundaries grow, holes shrink), delta &lt; 0 deflates.
        /// Overlapping inputs are merged. Corners follow options.JoinType (MiterLimit, ArcTolerance).
        /// </summary>
        public static Clipper2Result Offset(IEnumerable<GeneralPolygon2d> polygons, double delta, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<GeneralPolygon2d> p = List(polygons);
            var result = new Clipper2Result();
            if (!CheckOffset(delta, options, result))
                return result;
            if (!Prepare(Points(p), Math.Max(0, delta) * MarginFactor(options), options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => ExecuteOffset(Regions(frame, p), EndType.Polygon, delta, options, result, null));
        }

        /// <summary>
        /// Offsets open polylines by delta &gt;= 0 to both sides: a band of width 2 delta around each line, with ends
        /// per options.EndType (EndType.Joined: the polyline is taken as closed). Polylines with fewer than 2 vertices
        /// are ignored, except a single point with round or square ends (a disc or square).
        /// </summary>
        public static Clipper2Result OffsetPolyLines(IEnumerable<PolyLine2d> lines, double delta, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<PolyLine2d> l = List(lines).Where(p => p.VertexCount >= 1).ToList();
            var result = new Clipper2Result();
            if (!CheckOffset(delta, options, result))
                return result;
            if (delta < 0)
                return Fail(result, Clipper2Status.InvalidParameter, "delta of a polyline offset must not be negative");
            if (options.EndType == EndType.Polygon)
                return Fail(result, Clipper2Status.InvalidParameter, "EndType.Polygon: use Offset for polygons");
            if (!Prepare(l.SelectMany(p => p.Vertices), delta * MarginFactor(options), options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => {
                // a polyline that is a single grid point: Clipper2 2.0 computes square and butt ends of a point with an
                // int half size, which overflows on our grid; round ends are fine. Square ends give the square here,
                // butt and joined ends give nothing (no length)
                var lines = new Paths64();
                var squares = new Paths64();
                long d = (long)Math.Round(delta * frame.Scale);
                foreach (PolyLine2d line in l) {
                    Path64 path = WithoutDuplicates(frame.ToPath(line));
                    if (path.Count > 1 || options.EndType == EndType.Round)
                        lines.Add(path);
                    else if (options.EndType == EndType.Square && d > 0) {
                        Point64 q = path[0];
                        squares.Add(new Path64 { new Point64(q.X - d, q.Y - d), new Point64(q.X + d, q.Y - d),
                                                 new Point64(q.X + d, q.Y + d), new Point64(q.X - d, q.Y + d) });
                    }
                }
                ExecuteOffset(lines, options.EndType, delta, options, result, squares);
            });
        }

        /// <summary>
        /// Minkowski sum of the pattern (a closed polygon, its interior included; coordinates relative to the
        /// reference point, eg a circle around (0,0)) and the path: the union of the pattern placed at every point of
        /// the path. pathIsClosed: path is a closed ring and its interior is included too; otherwise an open
        /// polyline. The result has holes where the sweep encloses one.
        /// </summary>
        public static Clipper2Result MinkowskiSum(Polygon2d pattern, Polygon2d path, bool pathIsClosed, Clipper2Options options = null)
            => Minkowski(pattern, path, pathIsClosed, false, options);

        /// <summary> Minkowski difference: MinkowskiSum with the pattern mirrored at its reference point (path ⊕ -pattern) </summary>
        public static Clipper2Result MinkowskiDifference(Polygon2d pattern, Polygon2d path, bool pathIsClosed, Clipper2Options options = null)
            => Minkowski(pattern, path, pathIsClosed, true, options);

        static Clipper2Result Minkowski(Polygon2d pattern, Polygon2d path, bool closed, bool difference, Clipper2Options options)
        {
            options = options ?? new Clipper2Options();
            var result = new Clipper2Result();
            if (pattern == null || path == null)
                return Fail(result, Clipper2Status.InvalidParameter, "pattern and path are required");
            if (!CheckCommon(options, result))
                return result;
            double margin = 0;
            foreach (Vector2d v in pattern.Vertices) {
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y))
                    return Fail(result, Clipper2Status.InvalidInput, "pattern coordinate is not finite");
                margin = Math.Max(margin, Math.Max(Math.Abs(v.x), Math.Abs(v.y)));
            }
            if (!Prepare(path.Vertices, margin, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => {
                var pat = new Path64(pattern.VertexCount);
                foreach (Vector2d v in pattern.Vertices)
                    pat.Add(frame.ToDisplacement(difference ? -v : v));
                Path64 p = frame.ToPath(path);
                if (pat.Count == 0 || p.Count == 0)
                    return;
                // Clipper2 sweeps the pattern's boundary along the path's edges (boundary ⊕ boundary). The interiors
                // are added as one copy of the pattern at a path vertex and, for a closed path, one copy of the path at
                // a pattern vertex: for connected A and B, A ⊕ B = (∂A ⊕ ∂B) ∪ (a + B) ∪ (A + b) for any a in A, b in B
                // (Minkowski.Sum returns a union: outer rings positive, holes negative; the copies are made positive)
                Paths64 all = V.Minkowski.Sum(pat, p, closed);
                all.Add(Positive(Translated(pat, p[0])));
                if (closed)
                    all.Add(Positive(Translated(p, pat[0])));
                var clipper = new Clipper64();
                clipper.AddSubject(all);
                var tree = new PolyTree64();
                if (!clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, tree))
                    throw new ClipperLibException("Minkowski union failed");
                result.Polygons = frame.ToGeneralPolygons(tree);
            });
        }

        static Path64 Translated(Path64 path, Point64 d)
        {
            var result = new Path64(path.Count);
            foreach (Point64 q in path)
                result.Add(new Point64(q.X + d.X, q.Y + d.Y));
            return result;
        }

        static Path64 Positive(Path64 path)
        {
            if (InternalClipper.ExactTwiceArea(path).Sign < 0)
                path.Reverse();
            return path;
        }

        /// <summary>
        /// Simplifies polygons: removes vertices closer than epsilon to the line through their neighbours (Clipper2
        /// SimplifyPaths), then repairs any overlaps this creates with a union under options.FillRule.
        /// </summary>
        public static Clipper2Result Simplify(IEnumerable<GeneralPolygon2d> polygons, double epsilon, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<GeneralPolygon2d> p = List(polygons);
            var result = new Clipper2Result();
            if (!CheckSimplify(epsilon, options, result) || !Prepare(Points(p), 0, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => {
                // the union of the regions (options.FillRule), simplified, and the overlaps this creates merged
                var merged = new Paths64();
                var clipper = new Clipper64 { PreserveCollinear = options.PreserveCollinear };
                clipper.AddSubject(Regions(frame, p));
                if (!clipper.Execute(V.ClipType.Union, Bridge.ToVendored(options.FillRule), merged))
                    throw new ClipperLibException("Clipper64.Execute failed");
                Paths64 simplified = Clipper.SimplifyPaths(merged, epsilon * frame.Scale, true);
                Execute(ClipType.Union, new Clipper2Options { FillRule = FillRule.Positive }, simplified, new Paths64(), null, result);
            });
        }

        /// <summary> Simplifies open polylines (Clipper2 SimplifyPaths, ends kept); result in PolyLines </summary>
        public static Clipper2Result SimplifyPolyLines(IEnumerable<PolyLine2d> lines, double epsilon, Clipper2Options options = null)
        {
            options = options ?? new Clipper2Options();
            List<PolyLine2d> l = List(lines).Where(p => p.VertexCount >= 2).ToList();
            var result = new Clipper2Result();
            if (!CheckSimplify(epsilon, options, result) || !Prepare(l.SelectMany(p => p.Vertices), 0, options, result))
                return result;
            ClipperFrame frame = result.Frame;
            return Run(result, () => {
                Paths64 simplified = Clipper.SimplifyPaths(Paths(l.Select(frame.ToPath)), epsilon * frame.Scale, false);
                foreach (Path64 path in simplified)
                    result.PolyLines.Add(frame.ToPolyLine2d(path));
            });
        }


        // Thread-local Clipper64 reuse: Clipper64 owns internal object pools (VertexPoolList, OutPtPoolList,
        // OutRecPoolList, HorzJoinPoolList, Stack<Active>) designed to survive Clear(). Detaching the slot during
        // execution keeps reuse re-entrancy-safe; abandoning the instance on exception avoids poisoning the slot;
        // AcquireClipper / ReleaseClipper explicitly reset _using_polytree (which ClipperBase.Clear does not clear).
        // Retention bound: MaxPooledClipperVertices counts input vertices only (to keep vendored Clipper2Lib untouched);
        // internal pools also grow with intersection/output counts and stay live for the lifetime of each pool thread
        // (~2 MB for Vertex nodes alone at the 65,536-vertex input cap).
        [ThreadStatic]
        static Clipper64 t_clipper;
        const int MaxPooledClipperVertices = 65536;

        static Clipper64 AcquireClipper(bool preserveCollinear)
        {
            Clipper64 clipper = t_clipper;
            if (clipper != null) {
                t_clipper = null;
            } else {
                clipper = new Clipper64();
            }
            clipper.PreserveCollinear = preserveCollinear;
            clipper.ReverseSolution = false; // defensive reset to fresh Clipper64 default (no caller currently sets ReverseSolution)
            clipper._using_polytree = false;
            return clipper;
        }

        static void ReleaseClipper(Clipper64 clipper, long vertexCount)
        {
            if (clipper == null || vertexCount > MaxPooledClipperVertices)
                return;
            clipper.Clear();
            clipper._using_polytree = false;
            t_clipper = clipper;
        }

        static long CountVertices(Paths64 paths)
        {
            if (paths == null)
                return 0;
            long total = 0;
            for (int i = 0; i < paths.Count; ++i) {
                Path64 p = paths[i];
                if (p != null) {
                    total += p.Count;
                    if (total > MaxPooledClipperVertices)
                        return total;
                }
            }
            return total;
        }

        static void Execute(ClipType op, Clipper2Options options, Paths64 subject, Paths64 clip, Paths64 openSubject, Clipper2Result result)
        {
            if (TryExecuteSpatialTreeUnion(op, options, subject, clip, openSubject, result))
                return;
            Clipper64 clipper = AcquireClipper(options.PreserveCollinear);
            long verts = CountVertices(subject) + CountVertices(clip) + CountVertices(openSubject);
            bool ok = false;
            try {
                clipper.AddSubject(subject);
                if (openSubject != null)
                    clipper.AddOpenSubject(openSubject);
                clipper.AddClip(clip);
                var tree = new PolyTree64();
                var open = new Paths64();
                if (!clipper.Execute(Bridge.ToVendored(op), Bridge.ToVendored(options.FillRule), tree, open))
                    throw new ClipperLibException("Clipper64.Execute failed");
                ok = true;
                result.Polygons = result.Frame.ToGeneralPolygons(tree);
                foreach (Path64 path in open)
                    result.PolyLines.Add(result.Frame.ToPolyLine2d(path));
            } finally {
                if (ok)
                    ReleaseClipper(clipper, verts);
            }
        }

        const int SpatialTreeUnionThreshold = 2048;
        const int SpatialTreeLeafSize = 256;
        const int SpatialTreeMaxOtherPaths = 256;

        struct BoundedPath64
        {
            public Path64 Path;
            public long MinX;
            public long MinY;
            public long MaxX;
            public long MaxY;
        }

        static BoundedPath64 MakeBoundedPath(Path64 p)
        {
            long x0 = p[0].X, x1 = x0, y0 = p[0].Y, y1 = y0;
            for (int k = 1; k < p.Count; ++k) {
                Point64 pt = p[k];
                if (pt.X < x0) x0 = pt.X;
                else if (pt.X > x1) x1 = pt.X;
                if (pt.Y < y0) y0 = pt.Y;
                else if (pt.Y > y1) y1 = pt.Y;
            }
            return new BoundedPath64 { Path = p, MinX = x0, MinY = y0, MaxX = x1, MaxY = y1 };
        }

        static bool IsConvexPositivePath(Path64 p)
        {
            int n = p.Count;
            if (n < 3) return false;
            if (n == 3)
                return InternalClipper.ExactTwiceAreaTriangle(p[0], p[1], p[2]).Sign > 0;

            int firstDir = 0;
            int prevDir = 0;
            int upTransitions = 0;
            for (int i = 0; i < n; ++i) {
                Point64 a = p[i];
                Point64 b = p[i + 1 < n ? i + 1 : 0];
                Point64 c = p[(i + 2) % n];
                if (a.X == b.X && a.Y == b.Y)
                    return false;

                int cross = Int192.CrossDiff(a, b, b, c).Sign;
                if (cross < 0)
                    return false;
                if (cross == 0) {
                    Int192 dot = Int192.MulDiffSigned(b.X, a.X, c.X, b.X) + Int192.MulDiffSigned(b.Y, a.Y, c.Y, b.Y);
                    if (dot.Sign <= 0)
                        return false;
                }

                int dy = b.Y.CompareTo(a.Y);
                if (dy != 0) {
                    if (firstDir == 0) {
                        firstDir = dy;
                    } else if (prevDir < 0 && dy > 0) {
                        upTransitions++;
                        if (upTransitions > 1) return false;
                    }
                    prevDir = dy;
                }
            }
            if (firstDir == 0) return false;
            if (prevDir < 0 && firstDir > 0) upTransitions++;
            if (upTransitions != 1) return false;
            return InternalClipper.ExactTwiceArea(p).Sign > 0;
        }

        internal static bool TryExecuteSpatialTreeUnion(
            ClipType op, Clipper2Options options, Paths64 subject, Paths64 clip, Paths64 openSubject, Clipper2Result result)
        {
            if (op != ClipType.Union || openSubject != null || options.PreserveCollinear)
                return false;
            if (options.FillRule != FillRule.NonZero && options.FillRule != FillRule.Positive)
                return false;

            int validCount = 0;
            for (int i = 0; i < subject.Count; ++i)
                if (subject[i].Count >= 3) validCount++;
            for (int i = 0; i < clip.Count; ++i)
                if (clip[i].Count >= 3) validCount++;
            if (validCount < SpatialTreeUnionThreshold)
                return false;

            var posConvex = new List<BoundedPath64>(validCount);
            var other = new List<BoundedPath64>();

            bool ClassifyPaths(Paths64 paths)
            {
                for (int i = 0; i < paths.Count; ++i) {
                    Path64 p = paths[i];
                    if (p.Count < 3) continue;
                    if (p.Count == 3 && InternalClipper.ExactTwiceAreaTriangle(p[0], p[1], p[2]).Sign == 0)
                        continue;
                    BoundedPath64 bp = MakeBoundedPath(p);
                    if (IsConvexPositivePath(p)) {
                        posConvex.Add(bp);
                    } else {
                        other.Add(bp);
                        if (other.Count > SpatialTreeMaxOtherPaths)
                            return false;
                    }
                }
                return true;
            }

            if (!ClassifyPaths(subject) || !ClassifyPaths(clip))
                return false;

            List<BoundedPath64> freePos;
            Paths64 touchPos;
            if (other.Count == 0) {
                freePos = posConvex;
                touchPos = new Paths64(0);
            } else {
                freePos = new List<BoundedPath64>(posConvex.Count);
                touchPos = new Paths64();
                for (int i = 0; i < posConvex.Count; ++i) {
                    BoundedPath64 p = posConvex[i];
                    bool touchesOther = false;
                    for (int j = 0; j < other.Count; ++j) {
                        BoundedPath64 r = other[j];
                        bool separated =
                            (p.MaxX < r.MinX && unchecked((ulong) r.MinX - (ulong) p.MaxX) > 1UL) ||
                            (r.MaxX < p.MinX && unchecked((ulong) p.MinX - (ulong) r.MaxX) > 1UL) ||
                            (p.MaxY < r.MinY && unchecked((ulong) r.MinY - (ulong) p.MaxY) > 1UL) ||
                            (r.MaxY < p.MinY && unchecked((ulong) p.MinY - (ulong) r.MaxY) > 1UL);
                        if (!separated) {
                            touchesOther = true;
                            break;
                        }
                    }
                    if (touchesOther)
                        touchPos.Add(p.Path);
                    else
                        freePos.Add(p);
                }
            }

            if (freePos.Count < SpatialTreeUnionThreshold)
                return false;

            int n = freePos.Count;
            long gMinX = long.MaxValue, gMinY = long.MaxValue;
            long gMaxX = long.MinValue, gMaxY = long.MinValue;
            for (int i = 0; i < n; ++i) {
                BoundedPath64 p = freePos[i];
                if (p.MinX < gMinX) gMinX = p.MinX;
                if (p.MaxX > gMaxX) gMaxX = p.MaxX;
                if (p.MinY < gMinY) gMinY = p.MinY;
                if (p.MaxY > gMaxY) gMaxY = p.MaxY;
            }

            ulong spanX = unchecked((ulong) gMaxX - (ulong) gMinX);
            ulong spanY = unchecked((ulong) gMaxY - (ulong) gMinY);
            var keys = new (uint Morton, int Index)[n];
            for (int i = 0; i < n; ++i) {
                BoundedPath64 p = freePos[i];
                uint qx = QuantizeMorton16(p.MinX, p.MaxX, gMinX, spanX);
                uint qy = QuantizeMorton16(p.MinY, p.MaxY, gMinY, spanY);
                keys[i] = (Part1By1(qx) | (Part1By1(qy) << 1), i);
            }
            Array.Sort(keys, (a, b) =>
            {
                int cmp = a.Morton.CompareTo(b.Morton);
                return cmp != 0 ? cmp : a.Index.CompareTo(b.Index);
            });

            var level = new List<Paths64>((n + SpatialTreeLeafSize - 1) / SpatialTreeLeafSize);
            for (int start = 0; start < n; start += SpatialTreeLeafSize) {
                int end = Math.Min(start + SpatialTreeLeafSize, n);
                var chunk = new Paths64(end - start);
                for (int k = start; k < end; ++k)
                    chunk.Add(freePos[keys[k].Index].Path);
                var c = new Clipper64 { PreserveCollinear = false };
                c.AddSubject(chunk);
                var leafOut = new Paths64();
                if (!c.Execute(V.ClipType.Union, V.FillRule.Positive, leafOut))
                    throw new ClipperLibException("Clipper64.Execute failed");
                if (leafOut.Count > 0)
                    level.Add(leafOut);
            }

            int maxRootInputs = (touchPos.Count > 0 || other.Count > 0) ? 1 : 2;
            while (level.Count > maxRootInputs) {
                var nextLevel = new List<Paths64>((level.Count + 1) / 2);
                for (int i = 0; i < level.Count; i += 2) {
                    if (i + 1 >= level.Count) {
                        nextLevel.Add(level[i]);
                        continue;
                    }
                    var c = new Clipper64 { PreserveCollinear = false };
                    c.AddSubject(level[i]);
                    c.AddSubject(level[i + 1]);
                    var merged = new Paths64();
                    if (!c.Execute(V.ClipType.Union, V.FillRule.Positive, merged))
                        throw new ClipperLibException("Clipper64.Execute failed");
                    if (merged.Count > 0)
                        nextLevel.Add(merged);
                }
                level = nextLevel;
            }

            if (level.Count == 0 && touchPos.Count == 0 && other.Count == 0) {
                result.Polygons = new List<GeneralPolygon2d>();
                return true;
            }

            var root = new Clipper64 { PreserveCollinear = false };
            for (int i = 0; i < level.Count; ++i)
                root.AddSubject(level[i]);
            if (touchPos.Count > 0)
                root.AddSubject(touchPos);
            if (other.Count > 0) {
                var otherPaths = new Paths64(other.Count);
                for (int i = 0; i < other.Count; ++i)
                    otherPaths.Add(other[i].Path);
                root.AddSubject(otherPaths);
            }
            var tree = new PolyTree64();
            var open = new Paths64();
            if (!root.Execute(V.ClipType.Union, Bridge.ToVendored(options.FillRule), tree, open))
                throw new ClipperLibException("Clipper64.Execute failed");
            result.Polygons = result.Frame.ToGeneralPolygons(tree);
            return true;
        }

        static uint QuantizeMorton16(long pMin, long pMax, long gMin, ulong span)
        {
            if (span == 0) return 0;
            ulong dMin = unchecked((ulong) pMin - (ulong) gMin);
            ulong dMax = unchecked((ulong) pMax - (ulong) gMin);
            ulong mid = dMin + ((dMax - dMin) >> 1);
            if (span <= ulong.MaxValue / 65535UL)
                return (uint) ((mid * 65535UL) / span);
            int shift = InternalClipper.HighestBit64(span) - 47;
            ulong shiftedSpan = span >> shift;
            return shiftedSpan == 0 ? 0U : (uint) (((mid >> shift) * 65535UL) / shiftedSpan);
        }

        static uint Part1By1(uint n)
        {
            n &= 0x0000FFFFu;
            n = (n ^ (n << 8)) & 0x00FF00FFu;
            n = (n ^ (n << 4)) & 0x0F0F0F0Fu;
            n = (n ^ (n << 2)) & 0x33333333u;
            n = (n ^ (n << 1)) & 0x55555555u;
            return n;
        }

        static void ExecuteOffset(Paths64 paths, EndType endType, double delta, Clipper2Options options, Clipper2Result result, Paths64 extra)
        {
            double scale = result.Frame.Scale;
            double absDelta = Math.Abs(delta);
            double arcTolerance = options.ArcTolerance > 0 ? Math.Min(options.ArcTolerance, absDelta / 4) : absDelta / 1000;
            var offset = new Paths64();
            if (absDelta * scale < 0.5) {
                // below half a grid unit Clipper2 offsets nothing (its PolyTree output is then empty): the regions
                // themselves; open paths give a band of zero width, ie nothing
                if (endType == EndType.Polygon)
                    offset.AddRange(paths);
            } else if (paths.Count > 0) {
                var clipperOffset = new ClipperOffset(Math.Min(options.MiterLimit, Clipper2Options.MaxMiterLimit), arcTolerance * scale);
                clipperOffset.SinglePointInnerJoin = options.SinglePointInnerJoin;
                clipperOffset.AddPaths(paths, Bridge.ToVendored(options.JoinType), Bridge.ToVendored(endType));
                clipperOffset.Execute(delta * scale, offset);
            }
            if (extra != null)
                offset.AddRange(extra);
            // once more through a union for the hole nesting (the offset's output rings are oriented, outer positive)
            Clipper64 clipper = AcquireClipper(true);
            long verts = CountVertices(offset);
            bool ok = false;
            try {
                clipper.AddSubject(offset);
                var tree = new PolyTree64();
                if (!clipper.Execute(V.ClipType.Union, V.FillRule.Positive, tree))
                    throw new ClipperLibException("Clipper64.Execute failed");
                ok = true;
                result.Polygons = result.Frame.ToGeneralPolygons(tree);
            } finally {
                if (ok)
                    ReleaseClipper(clipper, verts);
            }
        }

        /// <summary>
        /// The region of each polygon on the grid, as oriented rings without overlaps (outer positive, holes negative):
        /// its outer ring (NonZero) minus its holes (NonZero). Each region has winding number 1 inside, so the fill
        /// rule only decides how different polygons combine.
        /// </summary>
        static Paths64 Regions(ClipperFrame frame, List<GeneralPolygon2d> polygons)
        {
            var result = new Paths64();
            if (polygons.Count == 0)
                return result;
            Clipper64 clipper = AcquireClipper(true);
            long maxVerts = 0;
            bool ok = false;
            try {
                var region = new Paths64();
                var open = new Paths64();
                foreach (GeneralPolygon2d g in polygons) {
                    if (g.Outer == null)
                        continue;
                    long verts = g.Outer.VertexCount;
                    clipper.AddSubject(frame.ToPath(g.Outer));
                    foreach (Polygon2d hole in g.Holes) {
                        verts += hole.VertexCount;
                        clipper.AddClip(frame.ToPath(hole));
                    }
                    if (verts > maxVerts)
                        maxVerts = verts;
                    if (!clipper.Execute(V.ClipType.Difference, V.FillRule.NonZero, region, open))
                        throw new ClipperLibException("Clipper64.Execute failed");
                    result.AddRange(region);
                    clipper.Clear();
                }
                ok = true;
            } finally {
                if (ok)
                    ReleaseClipper(clipper, maxVerts);
            }
            return result;
        }

        /// <summary> how far an offset can reach beyond delta: miter tips up to MiterLimit, square corners and ends up to sqrt(2) </summary>
        static double MarginFactor(Clipper2Options options)
            => options.JoinType == JoinType.Miter ? Math.Max(Math.Min(options.MiterLimit, Clipper2Options.MaxMiterLimit), 1.5) : 1.5;

        static Path64 WithoutDuplicates(Path64 path)
        {
            var result = new Path64(path.Count);
            foreach (Point64 q in path)
                if (result.Count == 0 || result[result.Count - 1] != q)
                    result.Add(q);
            while (result.Count > 1 && result[result.Count - 1] == result[0])
                result.RemoveAt(result.Count - 1);
            return result;
        }

        static Clipper2Result Run(Clipper2Result result, Action compute)
        {
            try {
                compute();
                result.Status = Clipper2Status.Success;
            } catch (ClipperLibException e) {
                result.Polygons.Clear();
                result.PolyLines.Clear();
                Fail(result, Clipper2Status.Failed, e.Message);
            }
            return result;
        }

        /// <summary> finite input, then the grid (given or fitted to the points plus margin) </summary>
        static bool Prepare(IEnumerable<Vector2d> points, double margin, Clipper2Options options, Clipper2Result result)
        {
            var bounds = AxisAlignedBox2d.Empty;
            foreach (Vector2d v in points) {
                if (!ClipperFrame.IsFinite(v.x) || !ClipperFrame.IsFinite(v.y)) {
                    Fail(result, Clipper2Status.InvalidInput, "input coordinate is not finite");
                    return false;
                }
                bounds.Contain(v);
            }
            if (bounds.Min.x > bounds.Max.x)
                bounds = new AxisAlignedBox2d(Vector2d.Zero, 0);   // no input: an empty result on any grid
            if (!ClipperFrame.IsFinite(margin)) {
                Fail(result, Clipper2Status.InvalidParameter, "offset distance too large (margin not finite)");
                return false;
            }
            if (options.Frame.HasValue) {
                ClipperFrame f = options.Frame.Value;
                if (!(f.Scale > 0) || !ClipperFrame.IsFinite(f.Scale) || !ClipperFrame.IsFinite(1.0 / f.Scale)
                    || !ClipperFrame.IsFinite(f.Origin.x) || !ClipperFrame.IsFinite(f.Origin.y)) {
                    Fail(result, Clipper2Status.InvalidParameter, "Frame: scale must be positive, finite and not subnormal (default(ClipperFrame) is not a frame)");
                    return false;
                }
                double reach = Math.Max(Math.Max(Math.Abs(bounds.Min.x - f.Origin.x), Math.Abs(bounds.Max.x - f.Origin.x)),
                                        Math.Max(Math.Abs(bounds.Min.y - f.Origin.y), Math.Abs(bounds.Max.y - f.Origin.y))) + margin;
                if (!((reach * f.Scale) <= ClipperFrame.MaxIntegerCoordinate)) {
                    Fail(result, Clipper2Status.InvalidParameter, "input (with margin) outside the given Frame: more than 2^52 grid units from its origin");
                    return false;
                }
                result.Frame = f;
                return true;
            }
            if (!ClipperFrame.ForBounds(bounds, margin, options.PrecisionBits, out result.Frame)) {
                Fail(result, Clipper2Status.InvalidInput, "coordinates out of range for an integer grid (extent " + bounds.MaxDim + ", margin " + margin + ")");
                return false;
            }
            return true;
        }

        static bool CheckCommon(Clipper2Options options, Clipper2Result result)
        {
            if (!options.Frame.HasValue && (options.PrecisionBits < ClipperFrame.MinPrecisionBits || options.PrecisionBits > ClipperFrame.MaxPrecisionBits))
                return Fail(result, Clipper2Status.InvalidParameter, "PrecisionBits must be in [" + ClipperFrame.MinPrecisionBits + ", " + ClipperFrame.MaxPrecisionBits + "]").Ok;
            if (!Enum.IsDefined(typeof(FillRule), options.FillRule))
                return Fail(result, Clipper2Status.InvalidParameter, "unknown FillRule").Ok;
            return true;
        }

        static bool CheckBoolean(ClipType op, Clipper2Options options, Clipper2Result result)
        {
            if (op == ClipType.NoClip || !Enum.IsDefined(typeof(ClipType), op))
                return Fail(result, Clipper2Status.InvalidParameter, "op must be Union, Intersection, Difference or Xor").Ok;
            return CheckCommon(options, result);
        }

        static bool CheckOffset(double delta, Clipper2Options options, Clipper2Result result)
        {
            if (!ClipperFrame.IsFinite(delta))
                return Fail(result, Clipper2Status.InvalidParameter, "delta is not finite").Ok;
            if (!(options.MiterLimit >= 1) || !ClipperFrame.IsFinite(options.MiterLimit))
                return Fail(result, Clipper2Status.InvalidParameter, "MiterLimit must be finite and at least 1").Ok;
            if (!(options.ArcTolerance >= 0) || !ClipperFrame.IsFinite(options.ArcTolerance))
                return Fail(result, Clipper2Status.InvalidParameter, "ArcTolerance must be finite and not negative").Ok;
            if (!Enum.IsDefined(typeof(JoinType), options.JoinType) || !Enum.IsDefined(typeof(EndType), options.EndType))
                return Fail(result, Clipper2Status.InvalidParameter, "unknown JoinType or EndType").Ok;
            return CheckCommon(options, result);
        }

        static bool CheckSimplify(double epsilon, Clipper2Options options, Clipper2Result result)
        {
            if (!(epsilon >= 0) || !ClipperFrame.IsFinite(epsilon))
                return Fail(result, Clipper2Status.InvalidParameter, "epsilon must be finite and not negative").Ok;
            return CheckCommon(options, result);
        }

        static Clipper2Result Fail(Clipper2Result result, Clipper2Status status, string error)
        {
            result.Status = status;
            result.Error = error;
            return result;
        }

        static List<T> List<T>(IEnumerable<T> items) where T : class
            => items == null ? new List<T>() : items.Where(x => x != null).ToList();

        static IEnumerable<Vector2d> Points(IEnumerable<GeneralPolygon2d> polygons)
        {
            foreach (GeneralPolygon2d p in polygons) {
                if (p.Outer == null) continue;
                foreach (Vector2d v in p.Outer.Vertices) yield return v;
                foreach (Polygon2d h in p.Holes)
                    foreach (Vector2d v in h.Vertices) yield return v;
            }
        }

        static Paths64 Paths(IEnumerable<Path64> paths)
        {
            var result = new Paths64();
            result.AddRange(paths);
            return result;
        }
    }
}
