// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    /// <summary> A place where breaklines meet with different heights (<see cref="TerrainScatteredTINStatus.ContradictingLines"/>). </summary>
    public readonly struct TerrainLineContradiction
    {
        /// <summary> the place in plan </summary>
        public readonly Vector2d Position;
        /// <summary> the lowest and the highest height the lines have there </summary>
        public readonly double MinHeight, MaxHeight;

        /// <summary> a place with the lowest and the highest height the lines have there </summary>
        public TerrainLineContradiction(Vector2d position, double minHeight, double maxHeight)
        {
            Position = position;
            MinHeight = minHeight;
            MaxHeight = maxHeight;
        }

        /// <summary> the place and both heights </summary>
        public override string ToString() => FormattableString.Invariant($"({Position.x}, {Position.y}): {MinHeight} to {MaxHeight}");
    }

    /// <summary>
    /// Breaklines, outline and holes (issue #3844, docs/internal/design/TERRAIN_SCATTERED_TIN.md section 5). All lines and rings are cut against each other
    /// in plan first, then the lines are fixed as edges, then the points refine the surface, then the rings cut it. No step moves a
    /// line, a ring or a point; lines that contradict the points are kept and reported.
    /// </summary>
    public partial class TerrainScatteredTIN
    {
        /// <summary>
        /// Lines that become edges of the surface (crests, toes, kerbs), with surveyed heights (<see cref="TerrainBreakline.Z"/> is
        /// required). Every vertex keeps its position, and its height unless other surveyed vertices lie at the same place (then the
        /// middle of their heights). Between its vertices a line is straight, except where lines or rings meet: there it can be off by
        /// the mesher's tolerance in plan (2^-41 of the largest plan coordinate or extent) and, where lines meet, by up to
        /// <see cref="MaxError"/> in height. Lines may cross, touch and overlap. Null or empty: none.
        /// </summary>
        public IReadOnlyList<TerrainBreakline> Breaklines;

        /// <summary>
        /// Closed ring in plan; no triangle is built outside it. A ring that crosses itself is read by the even-odd rule. Null: the border of
        /// the points as without rings. The border gets vertices where it needs them to stay within <see cref="MaxError"/> of the surface that
        /// the points and lines give without rings (as far as <see cref="MaxVertices"/> let that one be refined).
        /// </summary>
        public IReadOnlyList<Vector2d> Outline;

        /// <summary> Closed rings in plan; no triangle is built inside them. They may touch or overlap each other and the outline. </summary>
        public IReadOnlyList<IReadOnlyList<Vector2d>> Holes;

        /// <summary>
        /// Refines the points a second time without the lines, to compare the lines with that surface (<see cref="LineHeightGap"/>,
        /// <see cref="LinesAgree"/>). Takes about as long as the run itself. Only used with breaklines.
        /// </summary>
        public bool CheckLineHeights = true;

        // outputs
        /// <summary> The edges of Result (pairs of vertex ids) that belong to breaklines. </summary>
        public IReadOnlyList<Index2i> BreaklineEdges { get; private set; } = Array.Empty<Index2i>();
        /// <summary> Number of places where a breakline meets another line or a ring between two of its own vertices, and so got a vertex there. </summary>
        public int Junctions { get; private set; }
        /// <summary> With <see cref="TerrainScatteredTINStatus.ContradictingLines"/>: all places where the heights of the lines differ by more than <see cref="MaxError"/>. </summary>
        public IReadOnlyList<TerrainLineContradiction> ContradictingPlaces { get; private set; } = Array.Empty<TerrainLineContradiction>();
        /// <summary>
        /// Input points (indices, ascending; of points at one position the first) in the domain that lie exactly on a breakline or at a
        /// vertex of one, or beside one on the border by less than a rounding (2^-41 of the coordinates), and are more than <see cref="MaxError"/> off it. The line is kept, so these are the only points that can be over
        /// the bound; <see cref="MaxErrorMet"/> is false if there are any.
        /// </summary>
        public IReadOnlyList<int> Conflicts { get; private set; } = Array.Empty<int>();
        /// <summary> Upper bound of the largest error of a point in <see cref="Conflicts"/> (0 if there are none). </summary>
        public double MaxConflict { get; private set; }
        /// <summary> Input points outside the outline or in a hole. They are not part of the error bound. </summary>
        public int PointsOutsideDomain { get; private set; }
        /// <summary>
        /// Triangles of Result with a corner on a breakline that rise more than <see cref="MaxError"/> within <see cref="StepDistance"/>:
        /// walls where a line contradicts the points or another line beside it. Real cliffs show up here too.
        /// </summary>
        public IReadOnlyList<int> StepTriangles { get; private set; } = Array.Empty<int>();
        /// <summary> The plan length for <see cref="StepTriangles"/>: sqrt(area of the convex hull / number of points) / 50. 0 without breaklines. </summary>
        public double StepDistance { get; private set; }
        /// <summary>
        /// Per breakline the largest height difference to the surface that the points give without lines, over the whole line. NaN for a
        /// line wholly outside the hull of the points. Null if it was not computed (<see cref="CheckLineHeights"/> off, no lines, or
        /// that surface stopped at <see cref="MaxVertices"/>).
        /// </summary>
        public IReadOnlyList<double> LineHeightGap { get; private set; }
        /// <summary> Length in plan of the breaklines outside the convex hull of the points, where nothing can confirm them. </summary>
        public double LineLengthWithoutData { get; private set; }
        /// <summary>
        /// False if there is a conflict, a <see cref="LineHeightGap"/> above <see cref="MaxError"/> or a line part without data; null if
        /// nothing of this is known to be wrong but the heights were not checked, and without breaklines. An agreeing line can still differ from a nearby point by up to
        /// twice <see cref="MaxError"/>, because the surface without lines is itself within <see cref="MaxError"/> of the points.
        /// </summary>
        public bool? LinesAgree { get; private set; }

        void ResetLineOutputs()
        {
            BreaklineEdges = Array.Empty<Index2i>();
            Junctions = 0;
            ContradictingPlaces = Array.Empty<TerrainLineContradiction>();
            Conflicts = Array.Empty<int>();
            MaxConflict = 0;
            PointsOutsideDomain = 0;
            StepTriangles = Array.Empty<int>();
            StepDistance = 0;
            LineHeightGap = null;
            LineLengthWithoutData = 0;
            LinesAgree = null;
        }

        bool HasLines => Breaklines != null && Breaklines.Count > 0;
        bool HasRings => Outline != null || (Holes != null && Holes.Count > 0);
        bool HasConstraints => HasLines || HasRings;

        bool CheckConstraintInput(out string problem)
        {
            problem = null;
            double limit = DelaunayMesh2.CoordinateLimit;
            bool Good(double v) => Math.Abs(v) <= limit;
            if (HasLines) {
                for (int i = 0; i < Breaklines.Count; ++i) {
                    TerrainBreakline line = Breaklines[i];
                    if (line == null || line.Points == null || line.Points.Count < 2)
                        problem = "breakline " + i + " has fewer than 2 points";
                    else if (line.Z == null)
                        problem = "breakline " + i + " has no heights (use TerrainBreaklineHeights.FromInput)";
                    else
                        for (int j = 0; j < line.Points.Count && problem == null; ++j)
                            if (!Good(line.Points[j].x) || !Good(line.Points[j].y) || !Good(line.Z[j]))
                                problem = "point " + j + " of breakline " + i + " is not finite or outside the coordinate limit";
                    if (problem != null) return false;
                }
            }
            int rings = Holes != null ? Holes.Count : 0;
            for (int r = Outline != null ? -1 : 0; r < rings; ++r) {
                IReadOnlyList<Vector2d> ring = r < 0 ? Outline : Holes[r];
                string name = r < 0 ? "the outline" : "hole " + r;
                if (ring == null || ring.Count < 3)
                    problem = name + " has fewer than 3 points";
                else
                    for (int j = 0; j < ring.Count && problem == null; ++j)
                        if (!Good(ring[j].x) || !Good(ring[j].y))
                            problem = "point " + j + " of " + name + " is not finite or outside the coordinate limit";
                if (problem != null) return false;
            }
            return true;
        }

        /// <summary>
        /// a scan point that is not inserted: exactly on the fixed line edge between kernel vertices A and B, or at vertex A == B; or Beside that edge, outside a
        /// border that runs along it, by at most the plan's tolerance
        /// </summary>
        struct LinePoint { public int U, A, B; public bool Beside; }

        static Vector2d NoNegativeZero(Vector2d p) => new Vector2d(p.x == 0 ? 0.0 : p.x, p.y == 0 ? 0.0 : p.y);

        static int ComparePlan(Vector2d a, Vector2d b)
        {
            int c = a.x.CompareTo(b.x);
            return c != 0 ? c : a.y.CompareTo(b.y);
        }

        // Strict convex hull (CCW) of points in any order; duplicates allowed.
        static List<Vector2d> ConvexHullOf(List<Vector2d> points)
        {
            points.Sort(ComparePlan);
            var x = new double[points.Count];
            var y = new double[points.Count];
            int n = 0;
            for (int i = 0; i < points.Count; ++i) {
                if (n > 0 && x[n - 1] == points[i].x && y[n - 1] == points[i].y) continue;
                x[n] = points[i].x;
                y[n++] = points[i].y;
            }
            int[] hull = ComputeConvexHullStrict(x, y, n, () => false, out _);
            var r = new List<Vector2d>(hull.Length);
            foreach (int i in hull) r.Add(new Vector2d(x[i], y[i]));
            return r;
        }

        // ---------------------------------------------------------------- plan stage

        /// <summary>
        /// Step 1 and 2: the lines, the rings and (for the rings) the hull cut against each other in plan by <see cref="ConstrainedDelaunayMesh2"/>,
        /// the heights at the vertices of the lines, and the border of the domain. Its pieces are edges of one valid triangulation, so
        /// two of them share at most an end point; the later steps use them as they are.
        /// </summary>
        sealed class LinePlan
        {
            public struct Segment
            {
                public Vector2d P, Q;
                public double ZP, ZQ;
                public int Line;
            }

            public struct Piece
            {
                public int A, B;
                /// <summary> the breaklines (input indices) that run through it </summary>
                public int[] Lines;
            }

            /// <summary> the plan vertices, and the height of each that lies on a breakline (NaN: not on one) </summary>
            public IReadOnlyList<Vector2d> V;
            public double[] Z;
            public readonly List<Piece> LinePieces = new List<Piece>();
            /// <summary> the pieces of rings and hull with the domain on exactly one side </summary>
            public readonly List<Index2i> Border = new List<Index2i>();
            /// <summary> the places of all vertices of a breakline (plan vertices) </summary>
            public int[][] LineVertices;
            public readonly List<TerrainLineContradiction> Contradictions = new List<TerrainLineContradiction>();
            public int Junctions;
            public double Tolerance;
            public bool EmptyDomain;

            readonly List<Segment> segments = new List<Segment>();
            ConstrainedMesh2 mesh;
            Dictionary<Vector2d, int> index;
            /// <summary> per edge of the plan the rings that run through it an odd number of times (0 the hull, 1 the outline, 2.. the holes) </summary>
            Dictionary<Index2i, int[]> ringsOfEdge;
            /// <summary> only of a plan made by <see cref="Within"/>: per vertex on a breakline the vertex of the plan it was made from, else -1 </summary>
            public int[] LineVertexOf;
            /// <summary> only of a plan made by <see cref="Within"/>: the height at each vertex on the border of the points </summary>
            public readonly Dictionary<int, double> HullHeight = new Dictionary<int, double>();

            public string Build(TerrainScatteredTIN tin, List<Vector2d> scanHull)
            {
                var linePoints = new List<Vector2d>();
                int lineCount = tin.HasLines ? tin.Breaklines.Count : 0;
                for (int i = 0; i < lineCount; ++i) {
                    TerrainBreakline line = tin.Breaklines[i];
                    for (int j = 0; j < line.Points.Count; ++j) {
                        Vector2d p = NoNegativeZero(line.Points[j]);
                        linePoints.Add(p);
                        if (j == 0) continue;
                        Vector2d o = NoNegativeZero(line.Points[j - 1]);
                        int c = ComparePlan(o, p);
                        // (from the smaller end to the larger, so that the direction of a line does not matter)
                        if (c < 0) segments.Add(new Segment { P = o, Q = p, ZP = line.Z[j - 1], ZQ = line.Z[j], Line = i });
                        else if (c > 0) segments.Add(new Segment { P = p, Q = o, ZP = line.Z[j], ZQ = line.Z[j - 1], Line = i });
                    }
                }
                segments.Sort((a, b) => {
                    int c = ComparePlan(a.P, b.P);
                    if (c == 0) c = ComparePlan(a.Q, b.Q);
                    if (c == 0) c = a.ZP.CompareTo(b.ZP);
                    if (c == 0) c = a.ZQ.CompareTo(b.ZQ);
                    return c != 0 ? c : a.Line.CompareTo(b.Line);
                });

                // rings: 0 the hull, 1 the outline, 2.. the holes (the hull only when there are rings: nothing else needs it here)
                var ringEdges = new List<Index2i>();
                var ringOf = new List<int>();
                var ringPoints = new List<Vector2d>();
                var hull = new List<Vector2d>();
                if (tin.HasRings) {
                    hull = ConvexHullOf(new List<Vector2d>(scanHull.Concat(linePoints)));
                    if (tin.Outline != null) ringPoints.AddRange(tin.Outline.Select(NoNegativeZero));
                    if (tin.Holes != null)
                        foreach (IReadOnlyList<Vector2d> h in tin.Holes) ringPoints.AddRange(h.Select(NoNegativeZero));
                }

                // points of the plan in a sorted order, so that the order of the input does not matter. Points closer than the tolerance merge
                // into the first of them: line vertices win over the scan's hull corners, these over ring vertices
                var input = new ConstrainedMesh2Input();
                index = new Dictionary<Vector2d, int>();
                void AddSorted(List<Vector2d> list)
                {
                    foreach (Vector2d p in list.OrderBy(q => q.x).ThenBy(q => q.y))
                        if (!index.ContainsKey(p)) { index.Add(p, input.Points.Count); input.Points.Add(p); }
                }
                AddSorted(linePoints);
                AddSorted(hull);
                AddSorted(ringPoints);
                Tolerance = ConstrainedDelaunayMesh2.AutoToleranceFactor * AddCorners(input);

                void AddRing(IReadOnlyList<Vector2d> ring, int id)
                {
                    for (int i = 0; i < ring.Count; ++i) {
                        int a = index[NoNegativeZero(ring[i])], b = index[NoNegativeZero(ring[i + 1 < ring.Count ? i + 1 : 0])];
                        if (a == b) continue;
                        ringEdges.Add(new Index2i(Math.Min(a, b), Math.Max(a, b)));
                        ringOf.Add(id);
                    }
                }
                if (tin.HasRings) {
                    AddRing(hull, 0);
                    if (tin.Outline != null) AddRing(tin.Outline, 1);
                    for (int h = 0; tin.Holes != null && h < tin.Holes.Count; ++h) AddRing(tin.Holes[h], 2 + h);
                }
                int[] order = Enumerable.Range(0, ringEdges.Count).OrderBy(i => ringEdges[i].a).ThenBy(i => ringEdges[i].b).ToArray();
                // (only the lines have markers: a piece's markers also name segments within twice the tolerance, which matters for the heights)
                for (int i = 0; i < segments.Count; ++i)
                    input.Segments.Add(new Mesh2Segment(index[segments[i].P], index[segments[i].Q], i + 1));
                foreach (int i in order) input.Segments.Add(new Mesh2Segment(ringEdges[i].a, ringEdges[i].b));

                ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
                mesh = result.Mesh;
                if (result.Status != Triangulation2Status.Success || mesh == null || mesh.SubsegmentSources == null)
                    return "the plan of the lines and rings failed: " + result.Status + " " + result.FailureKind + " " + result.FailureDetail;
                V = mesh.Vertices;

                LineVertices = new int[lineCount][];
                for (int i = 0; i < lineCount; ++i)
                    LineVertices[i] = tin.Breaklines[i].Points.Select(p => mesh.InputToVertex[index[NoNegativeZero(p)]]).ToArray();
                SetHeights(tin);
                if (!tin.HasRings) return null;
                Vector2d[] places = V.ToArray();
                Dictionary<Vector2d, Vector2d> next = Enumerable.Range(0, hull.Count).ToDictionary(i => hull[i], i => hull[i + 1 < hull.Count ? i + 1 : 0]);
                for (int k = 0; k < mesh.Subsegments.Count; ++k)
                    foreach (int side in mesh.SubsegmentSources[k]) {
                        if (side < segments.Count || ringOf[order[side - segments.Count]] != 0) continue;
                        Mesh2Segment hullSide = input.Segments[side];
                        Vector2d a = input.Points[hullSide.A], b = input.Points[hullSide.B];
                        if (next[a] != b) (a, b) = (b, a);
                        foreach (int v in new[] { mesh.Subsegments[k].A, mesh.Subsegments[k].B })
                            if (double.IsNaN(Z[v]) && !index.ContainsKey(places[v])) places[v] = InFront(a, b, places[v]);
                    }
                V = places;
                return FindBorder(order.Select(i => ringOf[i]).ToArray(), tin.Outline != null);
            }

            // Four corners outside, so that lines on one straight line have a triangulation too. Returns the largest coordinate or extent.
            static double AddCorners(ConstrainedMesh2Input input)
            {
                double minX = input.Points.Min(p => p.x), maxX = input.Points.Max(p => p.x), minY = input.Points.Min(p => p.y), maxY = input.Points.Max(p => p.y);
                double extent = Math.Max(maxX - minX, maxY - minY), largest = Math.Max(Math.Max(Math.Abs(minX), Math.Abs(maxX)), Math.Max(Math.Abs(minY), Math.Abs(maxY)));
                double margin = Math.Max(extent / 16, largest / (1 << 30));   // (far above the mesher's tolerance, also for a line of some micrometres)
                if (margin == 0) margin = 1;
                foreach (Vector2d p in new[] { new Vector2d(minX - margin, minY - margin), new Vector2d(maxX + margin, minY - margin),
                                               new Vector2d(maxX + margin, maxY + margin), new Vector2d(minX - margin, maxY + margin) })
                    input.Points.Add(p);
                return Math.Max(largest, extent);
            }

            // The crossing p of a ring with side a-b of the border of the points is rounded. Points can lie on that side or a rounding behind it, so a crossing
            // that came out behind it goes to the front of it, by a few units. (The mesher keeps everything else much farther away.)
            static Vector2d InFront(Vector2d a, Vector2d b, Vector2d p)
            {
                Vector2d d = b - a, r = p;
                for (int n = 1; ExactPredicates.Orient2d(a, b, r) > 0 && n <= 16; n *= 2) r = p + n * Unit(a, b) / d.Length * new Vector2d(d.y, -d.x);
                return r;
            }

            struct Claim
            {
                /// <summary> the range of all heights at the place, narrowed by what the plan's rounding makes of a sloping line there </summary>
                public double Low, High, SureLow, SureHigh;
                public double SurveyLow, SurveyHigh;
                public bool Surveyed;
            }

            // The height at every vertex on a line: the surveyed one (the middle, if there are several), else the middle between the lowest and
            // the highest of the lines meeting there; more than MaxError between any two of all of them is a contradiction.
            void SetHeights(TerrainScatteredTIN tin)
            {
                Z = new double[V.Count];
                for (int i = 0; i < Z.Length; ++i) Z[i] = double.NaN;
                var claims = new Dictionary<int, Claim>();
                void Add(int v, double z, double slack, bool surveyed)
                {
                    if (!claims.TryGetValue(v, out Claim c))
                        c = new Claim { Low = z, High = z, SureLow = z + slack, SureHigh = z - slack };
                    c.Low = Math.Min(c.Low, z);
                    c.High = Math.Max(c.High, z);
                    c.SureLow = Math.Min(c.SureLow, z + slack);
                    c.SureHigh = Math.Max(c.SureHigh, z - slack);
                    if (surveyed) {
                        c.SurveyLow = c.Surveyed ? Math.Min(c.SurveyLow, z) : z;
                        c.SurveyHigh = c.Surveyed ? Math.Max(c.SurveyHigh, z) : z;
                        c.Surveyed = true;
                    }
                    claims[v] = c;
                }
                for (int i = 0; i < LineVertices.Length; ++i)
                    for (int j = 0; j < LineVertices[i].Length; ++j) Add(LineVertices[i][j], tin.Breaklines[i].Z[j], 0, true);

                var junction = new HashSet<int>();
                for (int k = 0; k < mesh.Subsegments.Count; ++k) {
                    Mesh2Subsegment piece = mesh.Subsegments[k];
                    int[] lines = mesh.SubsegmentSources[k].Where(s => s < segments.Count).Select(s => segments[s].Line).Distinct().OrderBy(l => l).ToArray();
                    if (lines.Length == 0) continue;
                    LinePieces.Add(new Piece { A = piece.A, B = piece.B, Lines = lines });
                    foreach (int marker in piece.Markers) {
                        Segment s = segments[marker - 1];
                        int p = mesh.InputToVertex[index[s.P]], q = mesh.InputToVertex[index[s.Q]];
                        double dx = s.Q.x - s.P.x, dy = s.Q.y - s.P.y, dz = s.ZQ - s.ZP, length2 = dx * dx + dy * dy;
                        double slack = Math.Abs(dz) / Math.Sqrt(length2) * (2 * Tolerance) + 8 * UnitRoundoff * Math.Max(Math.Abs(s.ZP), Math.Abs(s.ZQ));
                        for (int end = 0; end < 2; ++end) {
                            int v = end == 0 ? piece.A : piece.B;
                            if (v == p || v == q) continue;   // its own surveyed height, added above
                            double t = Math.Max(0, Math.Min(1, ((V[v].x - s.P.x) * dx + (V[v].y - s.P.y) * dy) / length2));
                            Add(v, s.ZP + t * dz, slack, false);
                        }
                    }
                    foreach (int s in mesh.SubsegmentSources[k]) {
                        if (s >= segments.Count) continue;
                        int p = mesh.InputToVertex[index[segments[s].P]], q = mesh.InputToVertex[index[segments[s].Q]];
                        if (piece.A != p && piece.A != q) junction.Add(piece.A);
                        if (piece.B != p && piece.B != q) junction.Add(piece.B);
                    }
                }
                Junctions = junction.Count;

                foreach (int v in claims.Keys.OrderBy(v => v)) {
                    Claim c = claims[v];
                    Z[v] = c.Surveyed ? 0.5 * c.SurveyLow + 0.5 * c.SurveyHigh : 0.5 * c.Low + 0.5 * c.High;
                    if (c.SureHigh > c.SureLow && ExactDiffExceeds(c.SureHigh, c.SureLow, tin.MaxError))
                        Contradictions.Add(new TerrainLineContradiction(V[v], c.Low, c.High));
                }
            }

            // Which rings hold each cell of the plan (even-odd per ring, from the pieces each ring runs through), and from that the border.
            string FindBorder(int[] ringOf, bool hasOutline)
            {
                ringsOfEdge = new Dictionary<Index2i, int[]>();
                for (int k = 0; k < mesh.Subsegments.Count; ++k) {
                    int[] odd = mesh.SubsegmentSources[k].Where(s => s >= segments.Count).Select(s => ringOf[s - segments.Count])
                        .GroupBy(r => r).Where(g => g.Count() % 2 == 1).Select(g => g.Key).OrderBy(r => r).ToArray();
                    if (odd.Length > 0)
                        ringsOfEdge[new Index2i(Math.Min(mesh.Subsegments[k].A, mesh.Subsegments[k].B), Math.Max(mesh.Subsegments[k].A, mesh.Subsegments[k].B))] = odd;
                }
                IReadOnlyList<Index3i> tris = mesh.Triangles, neighbours = mesh.Neighbours;
                var inside = new int[tris.Count][];
                int[] Across(int t, int k)
                {
                    int a = tris[t][(k + 1) % 3], b = tris[t][(k + 2) % 3];
                    return ringsOfEdge.TryGetValue(new Index2i(Math.Min(a, b), Math.Max(a, b)), out int[] odd) ? Xor(inside[t], odd) : inside[t];
                }
                // (the four outer corners are outside every ring; they are all in one component of the triangulation)
                int corner = mesh.InputToVertex[mesh.InputCount - 1];
                var queue = new Queue<int>();
                for (int t = 0; t < tris.Count && queue.Count == 0; ++t)
                    if (tris[t].a == corner || tris[t].b == corner || tris[t].c == corner) { inside[t] = new int[0]; queue.Enqueue(t); }
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    for (int k = 0; k < 3; ++k) {
                        int n = neighbours[t][k];
                        if (n < 0) continue;
                        int[] there = Across(t, k);
                        if (inside[n] == null) { inside[n] = there; queue.Enqueue(n); }
                        else if (inside[n] != there && !inside[n].SequenceEqual(there)) return "the plan of the rings failed: a ring is not closed";
                    }
                }
                bool Kept(int t) => inside[t].Length == (hasOutline ? 2 : 1) && inside[t][0] == 0 && (!hasOutline || inside[t][1] == 1);
                EmptyDomain = true;
                for (int t = 0; t < tris.Count; ++t) {
                    if (!Kept(t)) continue;
                    EmptyDomain = false;
                    for (int k = 0; k < 3; ++k) {
                        if (neighbours[t][k] >= 0 && Kept(neighbours[t][k])) continue;
                        int a = tris[t][(k + 1) % 3], b = tris[t][(k + 2) % 3];
                        Border.Add(new Index2i(a, b));
                    }
                }
                return null;
            }

            /// <summary>
            /// The same lines and rings, with the sides P-Q (the border of the points, heights ZP and ZQ) in place of the hull. Null if that would
            /// split or move a breakline: a side then runs within the mesher's tolerance of the line without sharing a vertex with it.
            /// </summary>
            public LinePlan Within(List<Segment> sides, bool hasOutline)
            {
                var plan = new LinePlan { Tolerance = Tolerance, index = new Dictionary<Vector2d, int>() };
                var input = new ConstrainedMesh2Input();
                int At(Vector2d p)
                {
                    if (!plan.index.TryGetValue(p, out int i)) { plan.index.Add(p, i = input.Points.Count); input.Points.Add(p); }
                    return i;
                }
                // (first come first kept: a line vertex wins over a point of the border, this over a vertex of a ring)
                foreach (Piece piece in LinePieces) {
                    plan.segments.Add(new Segment { P = V[piece.A], Q = V[piece.B] });
                    input.Segments.Add(new Mesh2Segment(At(V[piece.A]), At(V[piece.B])));
                }
                foreach (Segment side in sides) { At(side.P); At(side.Q); }
                var ringOf = new List<int>();
                foreach (Segment side in sides) {
                    input.Segments.Add(new Mesh2Segment(At(side.P), At(side.Q)));
                    ringOf.Add(0);
                }
                foreach (Index2i e in ringsOfEdge.Keys.OrderBy(e => e.a).ThenBy(e => e.b))
                    foreach (int ring in ringsOfEdge[e]) {
                        if (ring == 0) continue;
                        input.Segments.Add(new Mesh2Segment(At(V[e.a]), At(V[e.b])));
                        ringOf.Add(ring);
                    }
                AddCorners(input);

                ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
                plan.mesh = result.Mesh;
                if (result.Status != Triangulation2Status.Success || plan.mesh == null || plan.mesh.SubsegmentSources == null) return null;
                Vector2d[] places = plan.mesh.Vertices.ToArray();
                plan.V = places;
                plan.Z = new double[plan.V.Count];
                plan.LineVertexOf = new int[plan.V.Count];
                for (int v = 0; v < plan.Z.Length; ++v) { plan.Z[v] = double.NaN; plan.LineVertexOf[v] = -1; }
                var given = new HashSet<Vector2d>(index.Keys);
                foreach (Segment side in sides) given.Add(side.P);
                foreach (Piece piece in LinePieces) { given.Add(V[piece.A]); given.Add(V[piece.B]); }
                int same = 0;
                for (int k = 0; k < plan.mesh.Subsegments.Count; ++k) {
                    int a = plan.mesh.Subsegments[k].A, b = plan.mesh.Subsegments[k].B;
                    foreach (int s in plan.mesh.SubsegmentSources[k]) {
                        if (s < LinePieces.Count) {
                            Piece piece = LinePieces[s];
                            if (plan.V[a] != V[piece.A]) (a, b) = (b, a);
                            if (plan.V[a] != V[piece.A] || plan.V[b] != V[piece.B]) return null;
                            plan.LinePieces.Add(new Piece { A = a, B = b, Lines = piece.Lines });
                            plan.LineVertexOf[a] = piece.A;
                            plan.LineVertexOf[b] = piece.B;
                            plan.Z[a] = Z[piece.A];
                            plan.Z[b] = Z[piece.B];
                            same++;
                        } else if (s < LinePieces.Count + sides.Count) {
                            Segment side = sides[s - LinePieces.Count];
                            Vector2d d = side.Q - side.P;
                            foreach (int v in new[] { a, b }) {
                                if (!given.Contains(places[v]) && !plan.HullHeight.ContainsKey(v)) places[v] = InFront(side.P, side.Q, places[v]);
                                double t = Math.Max(0, Math.Min(1, (plan.V[v] - side.P).Dot(d) / d.LengthSquared));
                                if (!plan.HullHeight.ContainsKey(v)) plan.HullHeight[v] = side.ZP + t * (side.ZQ - side.ZP);
                            }
                        }
                    }
                }
                if (same != LinePieces.Count) return null;
                return plan.FindBorder(ringOf.ToArray(), hasOutline) == null ? plan : null;
            }

            /// <summary> per plan vertex the other ends of all line and border pieces there </summary>
            public Dictionary<int, List<int>> FixedNeighbours()
            {
                var r = new Dictionary<int, List<int>>();
                foreach (Piece p in LinePieces) { AddTo(r, p.A, p.B); AddTo(r, p.B, p.A); }
                foreach (Index2i p in Border) { AddTo(r, p.a, p.b); AddTo(r, p.b, p.a); }
                return r;
            }

            /// <summary> the vertices of the border that lie on no breakline </summary>
            public List<int> RingVertices()
            {
                var seen = new HashSet<int>();
                var r = new List<int>();
                foreach (Index2i piece in Border)
                    for (int end = 0; end < 2; ++end)
                        if (double.IsNaN(Z[piece[end]]) && seen.Add(piece[end])) r.Add(piece[end]);
                return r;
            }

            static void AddTo(Dictionary<int, List<int>> lists, int key, int value)
            {
                if (!lists.TryGetValue(key, out List<int> l)) lists[key] = l = new List<int>();
                l.Add(value);
            }

            static int[] Xor(int[] a, int[] b)
            {
                var r = new List<int>(a.Length + b.Length);
                int i = 0, j = 0;
                while (i < a.Length || j < b.Length) {
                    if (j == b.Length || (i < a.Length && a[i] < b[j])) r.Add(a[i++]);
                    else if (i == a.Length || b[j] < a[i]) r.Add(b[j++]);
                    else { ++i; ++j; }
                }
                return r.ToArray();
            }
        }

        // ---------------------------------------------------------------- the constrained run

        /// <summary> What a run with lines or rings knows beyond the refinement; sets the outputs that need the mesh. </summary>
        sealed class LineRun
        {
            public LinePlan Plan;
            /// <summary> per plan vertex its kernel vertex, or -1 </summary>
            public int[] KernelVertex;
            public readonly List<int> Conflicts = new List<int>();
            public double StepDistance;
            public string Note = "";

            public bool SetResults(TerrainScatteredTIN tin, Refinement run, DMesh3 mesh, int[] kvToMesh)
            {
                DelaunayKernel2 k = run.Kernel;
                var edges = new List<Index2i>();
                var onLine = new bool[mesh.MaxVertexID];
                foreach (LinePlan.Piece piece in Plan.LinePieces) {
                    int a = KernelVertex[piece.A], b = KernelVertex[piece.B], e = k.FindEdge(a, b);
                    if (e < 0 || !run.IsFixed(e, Refinement.LineEdge)) return false;
                    if (InDomain(k, e / 3) || InDomain(k, k.H[e] / 3)) edges.Add(new Index2i(kvToMesh[a], kvToMesh[b]));
                }
                bool lines = false;
                for (int v = 0; v < Plan.Z.Length; ++v) {
                    if (double.IsNaN(Plan.Z[v])) continue;
                    lines = true;
                    int m = kvToMesh[KernelVertex[v]];
                    if (m >= 0) onLine[m] = true;
                }
                tin.BreaklineEdges = edges;
                tin.Conflicts = Conflicts;
                if (!lines) return true;
                tin.StepDistance = StepDistance;
                var steps = new List<int>();
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tri = mesh.GetTriangle(t);
                    if ((onLine[tri.a] || onLine[tri.b] || onLine[tri.c]) && IsStep(mesh.GetVertex(tri.a), mesh.GetVertex(tri.b), mesh.GetVertex(tri.c), tin.MaxError))
                        steps.Add(t);
                }
                tin.StepTriangles = steps;
                return true;
            }

            bool IsStep(Vector3d a, Vector3d b, Vector3d c, double maxError)
            {
                if (!(Math.Max(a.z, Math.Max(b.z, c.z)) - Math.Min(a.z, Math.Min(b.z, c.z)) > maxError)) return false;
                double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z, vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
                double det = ux * vy - uy * vx;
                if (!(det > 0)) return true;   // too thin for its area in doubles
                double gx = (uz * vy - vz * uy) / det, gy = (ux * vz - vx * uz) / det;
                return Math.Sqrt(gx * gx + gy * gy) * StepDistance > maxError;
            }
        }

        bool ComputeConstrained(Cloud cloud, Func<bool> cancel)
        {
            if (!ScanHull(cloud, cancel, out int[] hull)) return false;
            var scanHull = new List<Vector2d>(hull.Length);
            foreach (int u in hull) scanHull.Add(new Vector2d(cloud.X[u], cloud.Y[u]));

            // 1. and 2.: the plan, the heights of the lines and the border of the domain
            var plan = new LinePlan();
            try {
                string problem = plan.Build(this, scanHull);
                if (problem != null) return Fail(TerrainScatteredTINStatus.TriangulationFailed, problem);
            } catch (Exception ex) when (ex is ArgumentException || ex is InvalidOperationException) {
                return Fail(TerrainScatteredTINStatus.TriangulationFailed, "the plan of the lines and rings failed: " + ex.Message);
            }
            if (cancel()) return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
            Junctions = plan.Junctions;
            if (plan.Contradictions.Count > 0) {
                ContradictingPlaces = plan.Contradictions;
                return Fail(TerrainScatteredTINStatus.ContradictingLines, "breaklines meet at " + plan.Contradictions.Count
                    + " place(s) with heights that differ by more than MaxError (" + MaxError + "), first " + plan.Contradictions[0]);
            }
            if (plan.EmptyDomain) return Fail(TerrainScatteredTINStatus.EmptyDomain, "the outline and the holes leave no part of the area of the points");

            // the points: the scan in Hilbert order, then the vertices of the lines, then those of the rings (added in step 4)
            if (!Renumber(cloud, hull, cancel)) return false;
            int un = cloud.Count;
            var ringVertexAt = new HashSet<Vector2d>(plan.RingVertices().Select(v => plan.V[v]));
            var lineVertices = new List<int>();
            var lineVertexAt = new Dictionary<Vector2d, int>();
            for (int v = 0; v < plan.Z.Length; ++v)
                if (!double.IsNaN(plan.Z[v])) { lineVertexAt.Add(plan.V[v], un + lineVertices.Count); lineVertices.Add(v); }
            Extend(cloud, un + lineVertices.Count);
            for (int i = 0; i < lineVertices.Count; ++i) {
                cloud.X[un + i] = plan.V[lineVertices[i]].x;
                cloud.Y[un + i] = plan.V[lineVertices[i]].y;
                cloud.Z[un + i] = plan.Z[lineVertices[i]];
            }

            // 3. the hull corners of the points and lines, and the other line vertices, seed the kernel; the lines are fixed before any
            // other point is inserted. No vertex lies inside a piece then (the plan is a triangulation, and a strict corner of the hull
            // is inside no segment between points of the hull).
            int[] seeds = Seeds(cloud, hull, lineVertices.Count, lineVertexAt);
            var lineRun = new LineRun { Plan = plan, KernelVertex = new int[plan.V.Count] };
            for (int v = 0; v < lineRun.KernelVertex.Length; ++v) lineRun.KernelVertex[v] = -1;
            var skip = new bool[un];
            for (int i = 0; i < seeds.Length; ++i) {
                if (seeds[i] < un) skip[seeds[i]] = true;
                else lineRun.KernelVertex[lineVertices[seeds[i] - un]] = i;
            }
            var linePoints = new List<LinePoint>();
            var scanAtRing = new Dictionary<Vector2d, int>();   // place of a ring vertex -> the scan point there
            for (int u = 0; u < un; ++u) {
                if ((u & 65535) == 0 && cancel()) return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                var p = new Vector2d(cloud.X[u], cloud.Y[u]);
                if (lineVertexAt.TryGetValue(p, out int at)) {
                    skip[u] = true;
                    int kv = lineRun.KernelVertex[lineVertices[at - un]];
                    linePoints.Add(new LinePoint { U = u, A = kv, B = kv });
                } else if (ringVertexAt.Count > 0 && ringVertexAt.Contains(p)) {
                    scanAtRing.Add(p, u);
                }
            }

            var run = new Refinement(cloud, cancel, MaxError, MaxVertices);
            var outside = new List<int>();
            var nearLines = new List<LinePoint>();
            bool[] used;
            bool tooManyFixed;
            try {
                if (!run.Seed(seeds)) return Fail(run.FailStatus, run.FailMessage);
                foreach (LinePlan.Piece piece in plan.LinePieces)
                    run.FixSegment(lineRun.KernelVertex[piece.A], lineRun.KernelVertex[piece.B], Refinement.LineEdge);
                if (!run.AssignPoints(skip, linePoints) || !run.EvaluateAll() || !run.Refine())
                    return Fail(run.FailStatus, run.FailMessage);

                // 4. the rings, at the height of the surface as it is now (a line's or a scan point's height where there is one)
                int fixedCount = seeds.Length;
                LinePlan ringPlan = plan;
                HullBorder border = run.HitLimit ? null : FindHullBorder(run, MaxError, Width(cloud, hull), HasRings ? plan.Tolerance : 0);
                if (border != null && HasRings) {
                    ringPlan = plan.Within(run.SidesOf(border), Outline != null);
                    if (ringPlan == null) { ringPlan = plan; border = null; }
                }
                if (border != null) nearLines.AddRange(border.NearLines.Values);
                if (border != null && !FixHullBorder(run, border)) return Fail(run.FailStatus, run.FailMessage);
                if (HasRings) {
                    int before = run.TotalVertices;
                    if (!FixBorder(run, ringPlan, lineRun.KernelVertex, scanAtRing, un + lineVertices.Count, MaxError, outside, cancel))
                        return Fail(run.FailStatus, run.FailMessage);
                    fixedCount += run.TotalVertices - before;
                }
                tooManyFixed = fixedCount > MaxVertices;
                if (HasRings && !tooManyFixed && !run.Refine()) return Fail(run.FailStatus, run.FailMessage);
                if (tooManyFixed) run.HitLimit = true;
                used = run.VerticesInDomain();
            } catch (InvalidOperationException ex) {
                return Fail(TerrainScatteredTINStatus.TriangulationFailed, ex.Message);
            }

            PointsOutsideDomain = CountOutside(run, outside, used, un, nearLines);
            linePoints.AddRange(nearLines);
            var bound = new Bound();
            JudgeLinePoints(run, lineRun, linePoints, used, ref bound);
            if (!run.FinalBound(ref bound, used)) return Fail(run.FailStatus, run.FailMessage);
            if (HasLines) {
                double area = 0;
                for (int i = 1; i + 1 < hull.Length; ++i) {
                    Vector2d a = scanHull[0], b = scanHull[i], c = scanHull[i + 1];
                    area += 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                }
                lineRun.StepDistance = Math.Sqrt(area / un) / 50;
                if (!CompareLines(cloud, hull, scanHull, plan, lineRun, cancel)) return false;
            }
            return Finish(run, bound, lineRun);
        }

        static void Extend(Cloud cloud, int n)
        {
            Array.Resize(ref cloud.X, n);
            Array.Resize(ref cloud.Y, n);
            Array.Resize(ref cloud.Z, n);
            Array.Resize(ref cloud.HalfSpread, n);
            // (the arrays before the Hilbert order can be longer than the number of points)
            Array.Clear(cloud.HalfSpread, cloud.Count, n - cloud.Count);
            if (cloud.ZMin != null) {
                Array.Resize(ref cloud.ZMin, n);
                Array.Resize(ref cloud.ZMax, n);
            }
        }

        // The strict hull corners (CCW) of the scan and the line vertices, then the remaining line vertices. A line vertex replaces a scan point at its place.
        static int[] Seeds(Cloud cloud, int[] scanHull, int lineVertexCount, Dictionary<Vector2d, int> lineVertexAt)
        {
            int un = cloud.Count;
            var candidates = new List<int>(scanHull.Length + lineVertexCount);
            foreach (int u in scanHull)
                if (!lineVertexAt.ContainsKey(new Vector2d(cloud.X[u], cloud.Y[u]))) candidates.Add(u);
            for (int i = 0; i < lineVertexCount; ++i) candidates.Add(un + i);
            candidates.Sort((a, b) => ComparePlan(new Vector2d(cloud.X[a], cloud.Y[a]), new Vector2d(cloud.X[b], cloud.Y[b])));
            var x = new double[candidates.Count];
            var y = new double[candidates.Count];
            for (int i = 0; i < x.Length; ++i) { x[i] = cloud.X[candidates[i]]; y[i] = cloud.Y[candidates[i]]; }
            int[] corners = ComputeConvexHullStrict(x, y, x.Length, () => false, out _);
            var seeds = new List<int>(candidates.Count);
            var taken = new bool[lineVertexCount];
            foreach (int i in corners) {
                seeds.Add(candidates[i]);
                if (candidates[i] >= un) taken[candidates[i] - un] = true;
            }
            for (int i = 0; i < lineVertexCount; ++i)
                if (!taken[i]) seeds.Add(un + i);
            return seeds.ToArray();
        }

        // Step 4: inserts the ring vertices, fixes the border of the domain and takes the points outside it out of the refinement. The border
        // follows the surface of step 3: a piece gets vertices where that surface is more than MaxError off the straight edge.
        static bool FixBorder(Refinement run, LinePlan plan, int[] lineKernelVertex, Dictionary<Vector2d, int> scanAtRing, int firstIndex, double maxError, List<int> outside, Func<bool> cancel)
        {
            Cloud cloud = run.Cloud;
            List<int> ringVertices = plan.RingVertices();
            var kernelVertex = new int[plan.V.Count];
            for (int v = 0; v < kernelVertex.Length; ++v) {
                int line = plan.LineVertexOf == null ? v : plan.LineVertexOf[v];
                kernelVertex[v] = line < 0 ? -1 : lineKernelVertex[line];
            }
            // all heights first: they are those of the surface before any ring vertex changes it
            var height = (double[])plan.Z.Clone();
            int hint = -1;
            for (int i = 0; i < ringVertices.Count; ++i) {
                int v = ringVertices[i];
                if (scanAtRing.TryGetValue(plan.V[v], out int u)) height[v] = cloud.Z[u];
                else if (plan.HullHeight.TryGetValue(v, out double z)) height[v] = z;
                else height[v] = run.HeightAt(plan.V[v].x, plan.V[v].y, ref hint);
            }
            Dictionary<int, List<int>> neighbours = plan.FixedNeighbours();
            var inside = new List<Refinement.Place>[plan.Border.Count];
            var places = new List<Refinement.Place>();
            int next = firstIndex + ringVertices.Count, total = next;
            for (int i = 0; i < inside.Length; ++i) {
                if ((i & 255) == 0 && cancel()) return run.Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                Index2i piece = plan.Border[i];
                Vector2d a = plan.V[piece.a], b = plan.V[piece.b];
                if (run.Profile(a, b, ref hint, places)) run.AddHullVertices(a, b, 4 * Unit(a, b), places);
                inside[i] = BorderPoints(plan, piece, height[piece.a], height[piece.b], places, neighbours, maxError);
                foreach (Refinement.Place p in inside[i]) if (p.Vertex < 0) total++;
            }

            run.ReleaseRings();
            run.Grow(total);
            void SetPoint(int u, Vector2d p, double z)
            {
                cloud.X[u] = p.x;
                cloud.Y[u] = p.y;
                cloud.Z[u] = z;
            }
            for (int i = 0; i < ringVertices.Count; ++i) {
                SetPoint(firstIndex + i, plan.V[ringVertices[i]], height[ringVertices[i]]);
                kernelVertex[ringVertices[i]] = run.InsertFixedVertex(firstIndex + i);
            }
            for (int i = 0; i < inside.Length; ++i) {
                if ((i & 255) == 0 && cancel()) return run.Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                int from = kernelVertex[plan.Border[i].a], to = kernelVertex[plan.Border[i].b];
                foreach (Refinement.Place p in inside[i]) {
                    int v = p.Vertex;
                    if (v < 0) {
                        SetPoint(next, p.P, p.Z);
                        v = run.InsertFixedVertex(next++);
                    }
                    run.FixSegment(from, v, Refinement.RingEdge);
                    from = v;
                }
                run.FixSegment(from, to, Refinement.RingEdge);
            }
            if (cancel()) return run.Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
            if (!run.TagDomain()) return run.Fail(TerrainScatteredTINStatus.TriangulationFailed, "the border of the domain is not closed");
            return run.Reassign(outside);
        }

        // at least one unit in the last place of the coordinates of the segment
        static double Unit(Vector2d a, Vector2d b) => Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y))) / (1L << 52);

        // A rounded place is off its piece by up to 4 units in the last place. Two pieces that share an end could meet when both are bent like
        // this, so a place must keep 16 units from the others at the end piece.a. Pieces without a common end are the mesher's business: it
        // keeps vertices 2048 units off segments, but a rounded crossing can come closer (18 units seen in 100 million pairs). Two bent
        // pieces need 8. Should they ever cross, FixSegment sees it exactly and the run ends with a status.
        static bool Apart(LinePlan plan, Index2i piece, Vector2d p, Dictionary<int, List<int>> neighbours, double unit)
        {
            Vector2d end = plan.V[piece.a];
            double px = p.x - end.x, py = p.y - end.y;
            foreach (int x in neighbours[piece.a]) {
                if (x == piece.b) continue;
                double dx = plan.V[x].x - end.x, dy = plan.V[x].y - end.y;
                double off = px * dx + py * dy <= 0 ? Math.Sqrt(px * px + py * py) : Math.Abs(dx * py - dy * px) / Math.Sqrt(dx * dx + dy * dy);
                if (!(off >= 16 * unit)) return false;
            }
            return true;
        }

        // The vertices that the border piece needs between its ends (heights za, zb): those of the surface exactly on it, and as few of the
        // other places of its profile as keep it within maxError of the surface.
        static List<Refinement.Place> BorderPoints(LinePlan plan, Index2i piece, double za, double zb, List<Refinement.Place> places,
                                              Dictionary<int, List<int>> neighbours, double maxError)
        {
            Vector2d a = plan.V[piece.a], b = plan.V[piece.b];
            double unit = Unit(a, b);
            var back = new Index2i(piece.b, piece.a);
            bool alongX = Math.Abs(b.x - a.x) >= Math.Abs(b.y - a.y);
            bool Before(Vector2d p, Vector2d q) => alongX ? (b.x > a.x ? p.x < q.x : p.x > q.x) : (b.y > a.y ? p.y < q.y : p.y > q.y);

            // in order along the piece, by the larger coordinate (exact); at one place a vertex goes first
            places.Sort((p, q) => {
                if (Before(p.P, q.P)) return -1;
                if (Before(q.P, p.P)) return 1;
                int c = q.Vertex.CompareTo(p.Vertex);
                return c != 0 ? c : p.Z.CompareTo(q.Z);
            });
            var line = new List<Refinement.Place> { new Refinement.Place { P = a, Z = za, Vertex = -1 } };
            foreach (Refinement.Place q in places)
                if (Before(line[line.Count - 1].P, q.P) && Before(q.P, b) && (q.Vertex >= 0 || Apart(plan, piece, q.P, neighbours, unit) && Apart(plan, back, q.P, neighbours, unit)))
                    line.Add(q);
            line.Add(new Refinement.Place { P = b, Z = zb, Vertex = -1 });

            // between two kept places the one farthest off the straight edge, until all are within maxError (Douglas and Peucker, by height)
            var keep = new bool[line.Count];
            keep[0] = keep[keep.Length - 1] = true;
            var ranges = new Stack<Index2i>();
            for (int i = 1, last = 0; i < keep.Length; ++i) {
                if (line[i].Vertex < 0 && i + 1 < keep.Length) continue;
                keep[i] = true;
                ranges.Push(new Index2i(last, i));
                last = i;
            }
            double Along(int i) => alongX ? line[i].P.x - a.x : line[i].P.y - a.y;
            while (ranges.Count > 0) {
                Index2i r = ranges.Pop();
                double from = Along(r.a), rise = (line[r.b].Z - line[r.a].Z) / (Along(r.b) - from), most = maxError;
                int worst = -1;
                for (int i = r.a + 1; i < r.b; ++i) {
                    double d = Math.Abs(line[r.a].Z + (Along(i) - from) * rise - line[i].Z);
                    if (d > most) { most = d; worst = i; }
                }
                if (worst < 0) continue;
                keep[worst] = true;
                ranges.Push(new Index2i(r.a, worst));
                ranges.Push(new Index2i(worst, r.b));
            }
            return line.Where((p, i) => keep[i] && i > 0 && i + 1 < keep.Length).ToList();
        }

        // The input points (duplicates included) that are in no triangle of the domain. Those near a line are left to be judged there, and the others of
        // that list (they are in the domain) are taken out of it.
        static int CountOutside(Refinement run, List<int> outside, bool[] used, int un, List<LinePoint> nearLines)
        {
            int n = 0;
            var near = new HashSet<int>(nearLines.Select(p => p.U));
            var left = new HashSet<int>();
            void Count(int u)
            {
                if (near.Contains(u)) left.Add(u);
                else n += run.Cloud.GroupSize(u);
            }
            foreach (int u in outside) Count(u);
            for (int kv = 0; kv < used.Length; ++kv)
                if (kv != run.Kernel.Infinite && !used[kv] && run.State.KToU[kv] < un) Count(run.State.KToU[kv]);
            nearLines.RemoveAll(p => !left.Contains(p.U));
            return n;
        }

        // The scan points exactly on a line or at a vertex of one: not inserted, so judged here. Lists those over MaxError.
        void JudgeLinePoints(Refinement run, LineRun lineRun, List<LinePoint> points, bool[] used, ref Bound bound)
        {
            DelaunayKernel2 k = run.Kernel;
            Cloud cloud = run.Cloud;
            foreach (LinePoint p in points) {
                double err, margin;
                bool over, rawOver;
                double low = cloud.HalfSpread[p.U] > 0 ? cloud.ZMin[p.U] : cloud.Z[p.U], high = cloud.HalfSpread[p.U] > 0 ? cloud.ZMax[p.U] : cloud.Z[p.U];
                if (p.A == p.B) {
                    if (!used[p.A]) { PointsOutsideDomain += cloud.GroupSize(p.U); continue; }
                    double z = cloud.Z[run.State.KToU[p.A]];
                    err = Math.Abs(z - cloud.Z[p.U]);
                    margin = err == 0 || Math.Abs(z) + Math.Abs(cloud.Z[p.U]) < SubnormalSafeFloor ? 0 : 2 * UnitRoundoff * err;
                    over = ExactDiffExceeds(z, cloud.Z[p.U], MaxError);
                    rawOver = ExactDiffExceeds(z, low, MaxError) || ExactDiffExceeds(z, high, MaxError);
                } else {
                    int e = k.FindEdge(p.A, p.B), t = e / 3;
                    if (!InDomain(k, t)) t = k.H[e] / 3;
                    if (!InDomain(k, t)) { PointsOutsideDomain += cloud.GroupSize(p.U); continue; }
                    if (p.Beside) {
                        // up to the plan's tolerance outside the triangle, whose slope says nothing there: by the height of the line itself
                        Vector2d a = k.Pts[p.A], d = k.Pts[p.B] - a;
                        double s = Math.Max(0, Math.Min(1, (new Vector2d(cloud.X[p.U], cloud.Y[p.U]) - a).Dot(d) / d.LengthSquared));
                        double za = cloud.Z[run.State.KToU[p.A]], z = za + s * (cloud.Z[run.State.KToU[p.B]] - za);
                        err = Math.Abs(z - cloud.Z[p.U]);
                        margin = 8 * UnitRoundoff * (Math.Abs(za) + Math.Abs(z) + Math.Abs(cloud.Z[p.U]));
                        over = err > MaxError + margin;
                        rawOver = Math.Max(Math.Abs(z - low), Math.Abs(z - high)) > MaxError + margin;
                    } else {
                        run.State.EvalError(t, p.U, out err, out margin);
                        over = run.State.CheckExceeds(t, p.U, err, margin);
                        rawOver = run.State.ExactExceedsAtZ(t, p.U, low) || run.State.ExactExceedsAtZ(t, p.U, high);
                    }
                }
                double upper = err + margin, raw = upper + cloud.HalfSpread[p.U];
                if (cloud.HalfSpread[p.U] > 0 && raw >= SubnormalSafeFloor) raw += 2 * UnitRoundoff * raw;
                bound.MaxError = Math.Max(bound.MaxError, upper);
                bound.MaxMargin = Math.Max(bound.MaxMargin, margin);
                bound.MaxRawError = Math.Max(bound.MaxRawError, raw);
                if (rawOver && cloud.HalfSpread[p.U] > 0) bound.DuplicateOverMax = true;
                if (over) {
                    lineRun.Conflicts.Add(cloud.FirstInput(p.U));
                    MaxConflict = Math.Max(MaxConflict, upper);
                }
            }
            lineRun.Conflicts.Sort();
            if (lineRun.Conflicts.Count > 0)
                lineRun.Note = lineRun.Conflicts.Count + " point(s) lie on a breakline and are more than MaxError off it (Conflicts, at most " + MaxConflict + ").";
        }

        // ---------------------------------------------------------------- do the lines agree with the points?

        // Sets LineHeightGap, LineLengthWithoutData and LinesAgree. False (with the status set) only when cancelled or failed.
        bool CompareLines(Cloud cloud, int[] hull, List<Vector2d> scanHull, LinePlan plan, LineRun lineRun, Func<bool> cancel)
        {
            foreach (LinePlan.Piece piece in plan.LinePieces)
                LineLengthWithoutData += LengthOutside(scanHull, plan.V[piece.A], plan.V[piece.B], plan.Tolerance);
            bool disagree = lineRun.Conflicts.Count > 0 || LineLengthWithoutData > 0;
            if (CheckLineHeights) {
                var bare = new Refinement(cloud, cancel, MaxError, MaxVertices);
                if (!bare.Seed(hull) || !bare.AssignPoints(null, null) || !bare.EvaluateAll() || !bare.Refine())
                    return Fail(bare.FailStatus, bare.FailMessage);
                if (bare.HitLimit) {
                    lineRun.Note = (lineRun.Note + " The lines were not compared with the points: the surface without lines stopped at MaxVertices.").Trim();
                } else {
                    double[] gap = LineGaps(bare, plan, cancel);
                    if (gap == null) return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                    LineHeightGap = gap;
                    LinesAgree = true;
                    foreach (double g in gap) if (!(g <= MaxError)) disagree = true;
                }
            }
            if (disagree) LinesAgree = false;
            return true;
        }

        // Length of a-b outside the convex polygon (CCW). A part that is outside by no more than the tolerance of the plan does not count: a
        // rounded crossing or a line along an oblique side of the hull lies there.
        static double LengthOutside(List<Vector2d> hull, Vector2d a, Vector2d b, double tolerance)
        {
            double t0 = 0, t1 = 1, length = Math.Sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            for (int i = 0; i < hull.Count; ++i) {
                Vector2d p = hull[i], q = hull[i + 1 < hull.Count ? i + 1 : 0];
                if (ExactPredicates.Orient2d(p, q, a) >= 0 && ExactPredicates.Orient2d(p, q, b) >= 0) continue;
                double ex = q.x - p.x, ey = q.y - p.y, el = Math.Sqrt(ex * ex + ey * ey);
                double da = (ex * (a.y - p.y) - ey * (a.x - p.x)) / el, db = (ex * (b.y - p.y) - ey * (b.x - p.x)) / el;
                if (da >= -2 * tolerance && db >= -2 * tolerance) continue;
                if (da < 0 && db < 0) return length;
                if (da == db) continue;
                double t = da / (da - db);
                if (da < 0) t0 = Math.Max(t0, t);
                else t1 = Math.Min(t1, t);
            }
            return t0 >= t1 ? length : length * (t0 + (1 - t1));
        }

        // Per line the largest |line - surface of bare| over the line. Both are linear between the line's vertices and its crossings with the
        // edges of the surface, so these places are enough. Null: cancelled.
        double[] LineGaps(Refinement bare, LinePlan plan, Func<bool> cancel)
        {
            var gap = new double[plan.LineVertices.Length];
            for (int i = 0; i < gap.Length; ++i) gap[i] = double.NaN;
            DelaunayKernel2 k = bare.Kernel;
            double[] zs = bare.Cloud.Z;
            int hint = -1;
            void Raise(int line, double d) { if (!(d <= gap[line])) gap[line] = d; }

            for (int i = 0; i < plan.LineVertices.Length; ++i)
                foreach (int v in plan.LineVertices[i]) {
                    int t = k.LocatePointFrom(plan.V[v].x, plan.V[v].y, hint, out int existing);
                    if (k.IsGhost(t)) continue;
                    hint = t;
                    Raise(i, Math.Abs(plan.Z[v] - (existing >= 0 ? zs[bare.State.KToU[existing]] : bare.HeightIn(t, plan.V[v].x, plan.V[v].y))));
                }

            var places = new List<Refinement.Place>();
            for (int n = 0; n < plan.LinePieces.Count; ++n) {
                if ((n & 1023) == 0 && cancel()) return null;
                LinePlan.Piece piece = plan.LinePieces[n];
                Vector2d a = plan.V[piece.A], b = plan.V[piece.B];
                double za = plan.Z[piece.A], zb = plan.Z[piece.B], best = -1;
                foreach (Vector2d end in new[] { a, b }) {
                    int t = k.LocatePointFrom(end.x, end.y, hint, out int existing);
                    if (k.IsGhost(t)) continue;
                    hint = t;
                    best = Math.Max(best, Math.Abs((end == a ? za : zb) - (existing >= 0 ? zs[bare.State.KToU[existing]] : bare.HeightIn(t, end.x, end.y))));
                }
                bare.Profile(a, b, ref hint, places);
                foreach (Refinement.Place p in places) best = Math.Max(best, Math.Abs(za + p.T * (zb - za) - p.Z));
                if (best >= 0)
                    foreach (int line in piece.Lines) Raise(line, best);
            }
            return gap;
        }
    }
}
