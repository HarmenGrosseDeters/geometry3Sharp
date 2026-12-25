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
        /// Closed ring in plan; no triangle is built outside it. A ring that crosses itself is read by the even-odd rule. Null: the convex hull.
        /// The border gets vertices where it needs them to stay within <see cref="MaxError"/> of the surface that the points and lines give
        /// without rings (as far as <see cref="MaxVertices"/> let that one be refined).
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
        /// vertex of one and are more than <see cref="MaxError"/> off it. The line is kept, so these are the only points that can be over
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

        /// <summary> a scan point that is not inserted: exactly on the fixed line edge between kernel vertices A and B, or at vertex A == B </summary>
        struct LinePoint { public int U, A, B; }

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
            struct Segment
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
            /// <summary> which of <see cref="Border"/> run along the hull </summary>
            public readonly HashSet<int> HullPieces = new HashSet<int>();
            /// <summary> per vertex on the hull the other ends of the hull's pieces there (only with rings) </summary>
            public readonly Dictionary<int, List<int>> HullNeighbours = new Dictionary<int, List<int>>();
            /// <summary> the places of all vertices of a breakline (plan vertices) </summary>
            public int[][] LineVertices;
            public readonly List<TerrainLineContradiction> Contradictions = new List<TerrainLineContradiction>();
            public int Junctions;
            public double Tolerance;
            public bool EmptyDomain;

            readonly List<Segment> segments = new List<Segment>();
            ConstrainedMesh2 mesh;
            Dictionary<Vector2d, int> index;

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
                double minX = input.Points.Min(p => p.x), maxX = input.Points.Max(p => p.x), minY = input.Points.Min(p => p.y), maxY = input.Points.Max(p => p.y);
                // four corners outside, so that lines on one straight line have a triangulation too
                double extent = Math.Max(maxX - minX, maxY - minY), largest = Math.Max(Math.Max(Math.Abs(minX), Math.Abs(maxX)), Math.Max(Math.Abs(minY), Math.Abs(maxY)));
                double margin = Math.Max(extent / 16, largest / (1 << 30));   // (far above the mesher's tolerance, also for a line of some micrometres)
                if (margin == 0) margin = 1;
                foreach (Vector2d p in new[] { new Vector2d(minX - margin, minY - margin), new Vector2d(maxX + margin, minY - margin),
                                               new Vector2d(maxX + margin, maxY + margin), new Vector2d(minX - margin, maxY + margin) })
                    input.Points.Add(p);
                Tolerance = ConstrainedDelaunayMesh2.AutoToleranceFactor * Math.Max(largest, extent);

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
                return tin.HasRings ? FindBorder(order.Select(i => ringOf[i]).ToArray(), tin.Outline != null) : null;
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
                var ringsOfEdge = new Dictionary<Index2i, int[]>();
                for (int k = 0; k < mesh.Subsegments.Count; ++k) {
                    int[] odd = mesh.SubsegmentSources[k].Where(s => s >= segments.Count).Select(s => ringOf[s - segments.Count])
                        .GroupBy(r => r).Where(g => g.Count() % 2 == 1).Select(g => g.Key).OrderBy(r => r).ToArray();
                    if (odd.Length > 0)
                        ringsOfEdge[new Index2i(Math.Min(mesh.Subsegments[k].A, mesh.Subsegments[k].B), Math.Max(mesh.Subsegments[k].A, mesh.Subsegments[k].B))] = odd;
                }
                var hullEdges = new HashSet<Index2i>();
                for (int k = 0; k < mesh.Subsegments.Count; ++k) {
                    if (!mesh.SubsegmentSources[k].Any(s => s >= segments.Count && ringOf[s - segments.Count] == 0)) continue;
                    int a = mesh.Subsegments[k].A, b = mesh.Subsegments[k].B;
                    hullEdges.Add(new Index2i(Math.Min(a, b), Math.Max(a, b)));
                    AddTo(HullNeighbours, a, b);
                    AddTo(HullNeighbours, b, a);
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
                        if (hullEdges.Contains(new Index2i(Math.Min(a, b), Math.Max(a, b)))) HullPieces.Add(Border.Count);
                        Border.Add(new Index2i(a, b));
                    }
                }
                return null;
            }

            /// <summary> per plan vertex the other ends of all line and border pieces there </summary>
            public Dictionary<int, List<int>> FixedNeighbours()
            {
                var r = new Dictionary<int, List<int>>();
                foreach (Piece p in LinePieces) { AddTo(r, p.A, p.B); AddTo(r, p.B, p.A); }
                foreach (Index2i p in Border) { AddTo(r, p.a, p.b); AddTo(r, p.b, p.a); }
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
            var ringVertices = new List<int>();
            var ringVertexAt = new Dictionary<Vector2d, int>();
            foreach (Index2i piece in plan.Border)
                for (int end = 0; end < 2; ++end) {
                    int v = piece[end];
                    if (double.IsNaN(plan.Z[v]) && !ringVertexAt.ContainsKey(plan.V[v])) { ringVertexAt.Add(plan.V[v], v); ringVertices.Add(v); }
                }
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
            var scanAtRing = new Dictionary<int, int>();   // plan vertex of a ring -> the scan point there
            for (int u = 0; u < un; ++u) {
                if ((u & 65535) == 0 && cancel()) return Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                var p = new Vector2d(cloud.X[u], cloud.Y[u]);
                if (lineVertexAt.TryGetValue(p, out int at)) {
                    skip[u] = true;
                    int kv = lineRun.KernelVertex[lineVertices[at - un]];
                    linePoints.Add(new LinePoint { U = u, A = kv, B = kv });
                } else if (ringVertexAt.Count > 0 && ringVertexAt.TryGetValue(p, out int ring)) {
                    scanAtRing.Add(ring, u);
                }
            }

            var run = new Refinement(cloud, cancel, MaxError, MaxVertices);
            var outside = new List<int>();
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
                if (HasRings) {
                    int before = run.TotalVertices;
                    if (!FixBorder(run, lineRun, ringVertices, scanAtRing, un + lineVertices.Count, MaxError, outside, cancel))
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

            PointsOutsideDomain = CountOutside(run, outside, used, un);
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
        static bool FixBorder(Refinement run, LineRun lineRun, List<int> ringVertices, Dictionary<int, int> scanAtRing, int firstIndex, double maxError, List<int> outside, Func<bool> cancel)
        {
            LinePlan plan = lineRun.Plan;
            Cloud cloud = run.Cloud;
            // all heights first: they are those of the surface before any ring vertex changes it
            var height = (double[])plan.Z.Clone();
            int hint = -1;
            for (int i = 0; i < ringVertices.Count; ++i) {
                int v = ringVertices[i];
                height[v] = run.HeightAt(plan.V[v].x, plan.V[v].y, ref hint);
                if (scanAtRing.TryGetValue(v, out int u)) height[v] = cloud.Z[u];
            }
            Dictionary<int, List<int>> neighbours = plan.FixedNeighbours();
            var walls = new Dictionary<Index2i, Vector2d>();
            HeightsBehindHull(run, plan, ringVertices.Where(v => plan.HullNeighbours.ContainsKey(v) && !scanAtRing.ContainsKey(v)), height, maxError, walls, ref hint);
            var inside = new List<Refinement.Place>[plan.Border.Count];
            var places = new List<Refinement.Place>();
            int next = firstIndex + ringVertices.Count, total = next;
            for (int i = 0; i < inside.Length; ++i) {
                if ((i & 255) == 0 && cancel()) return run.Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                Index2i piece = plan.Border[i];
                Vector2d a = plan.V[piece.a], b = plan.V[piece.b];
                if (plan.HullPieces.Contains(i)) run.PlacesAlongHull(a, b, 2 * plan.Tolerance, places);
                else if (run.Profile(a, b, ref hint, places)) run.AddHullVertices(a, b, 4 * Unit(a, b), places);
                LeaveWall(run, plan, piece, places, walls, maxError, ref hint);
                LeaveWall(run, plan, new Index2i(piece.b, piece.a), places, walls, maxError, ref hint);
                inside[i] = BorderPoints(plan, piece, height[piece.a], height[piece.b], places, neighbours, maxError, plan.HullPieces.Contains(i));
                foreach (Refinement.Place p in inside[i]) if (p.Vertex < 0) total++;
            }

            run.Grow(total);
            void SetPoint(int u, Vector2d p, double z)
            {
                cloud.X[u] = p.x;
                cloud.Y[u] = p.y;
                cloud.Z[u] = z;
            }
            for (int i = 0; i < ringVertices.Count; ++i) {
                SetPoint(firstIndex + i, plan.V[ringVertices[i]], height[ringVertices[i]]);
                lineRun.KernelVertex[ringVertices[i]] = run.InsertFixedVertex(firstIndex + i);
            }
            for (int i = 0; i < inside.Length; ++i) {
                if ((i & 255) == 0 && cancel()) return run.Fail(TerrainScatteredTINStatus.Cancelled, "cancelled");
                int from = lineRun.KernelVertex[plan.Border[i].a], to = lineRun.KernelVertex[plan.Border[i].b];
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

        // Scan points on one straight line are a few units off it after a turn, so the hull passes some of them by, and the surface has a wall
        // there, too thin for a vertex of the border behind it. A ring vertex on the hull would have the height at the top of the wall and
        // spread the jump over the whole piece that leads inwards. So it takes the height behind the wall, 16 units straight inside the hull.
        // Walls: that step inwards, per piece (from the hull vertex a) that starts with a wall.
        static void HeightsBehindHull(Refinement run, LinePlan plan, IEnumerable<int> onHull, double[] height, double maxError, Dictionary<Index2i, Vector2d> walls, ref int hint)
        {
            var top = onHull.ToDictionary(v => v, v => height[v]);
            for (int i = 0; i < plan.Border.Count && top.Count > 0; ++i) {
                if (plan.HullPieces.Contains(i)) continue;
                Index2i piece = plan.Border[i];
                foreach (Index2i way in new[] { piece, new Index2i(piece.b, piece.a) }) {
                    if (!top.TryGetValue(way.a, out double z0)) continue;
                    Vector2d end = plan.V[way.a], d = plan.V[way.b] - end, side = plan.V[plan.HullNeighbours[way.a][0]] - end;
                    Vector2d step = 16 * Unit(end, plan.V[way.b]) / side.Length * new Vector2d(-side.y, side.x);
                    if (d.Dot(step) < 0) step = -step;
                    double z = run.HeightAt(end.x + step.x, end.y + step.y, ref hint);
                    if (Math.Abs(z - z0) <= maxError) continue;
                    height[way.a] = z;
                    walls.Add(way, step);
                }
            }
        }

        // Takes the places out of a piece's profile that lie in the wall at its hull end: less than 16 units inside the hull, with another height
        // than the surface behind the wall. (At a small angle to the hull rounding moves them along the piece, even behind the next place.)
        static void LeaveWall(Refinement run, LinePlan plan, Index2i piece, List<Refinement.Place> places, Dictionary<Index2i, Vector2d> walls, double maxError, ref int hint)
        {
            if (!walls.TryGetValue(piece, out Vector2d step)) return;
            int h = hint;
            places.RemoveAll(q => q.Vertex < 0 && (q.P - plan.V[piece.a]).Dot(step) <= step.LengthSquared
                                  && Math.Abs(run.HeightAt(q.P.x + step.x, q.P.y + step.y, ref h) - q.Z) > maxError);
            hint = h;
        }

        // A rounded place is off its piece by up to 4 units in the last place. Two pieces that share an end could meet when both are bent like
        // this, so a place must keep 16 units from the others at the end piece.a, and more by as much as it is off its own piece (a scan point behind
        // the hull). Pieces without a common end are the mesher's business: it
        // keeps vertices 2048 units off segments, but a rounded crossing can come closer (18 units seen in 100 million pairs). Two bent
        // pieces need 8. Should they ever cross, FixSegment sees it exactly and the run ends with a status.
        static bool Apart(LinePlan plan, Index2i piece, Vector2d p, Dictionary<int, List<int>> neighbours, double unit)
        {
            Vector2d end = plan.V[piece.a];
            double px = p.x - end.x, py = p.y - end.y, ex = plan.V[piece.b].x - end.x, ey = plan.V[piece.b].y - end.y;
            double least = 16 * unit + Math.Abs(ex * py - ey * px) / Math.Sqrt(ex * ex + ey * ey);
            foreach (int x in neighbours[piece.a]) {
                if (x == piece.b) continue;
                double dx = plan.V[x].x - end.x, dy = plan.V[x].y - end.y;
                double off = px * dx + py * dy <= 0 ? Math.Sqrt(px * px + py * py) : Math.Abs(dx * py - dy * px) / Math.Sqrt(dx * dx + dy * dy);
                if (!(off >= least)) return false;
            }
            return true;
        }

        // The vertices that the border piece needs between its ends (heights za, zb): those of the surface exactly on it, and as few of the
        // other places of its profile as keep it within maxError of the surface. Along the hull no point may end up on the other side of the
        // border, which has the domain to its left: it would count as outside.
        static List<Refinement.Place> BorderPoints(LinePlan plan, Index2i piece, double za, double zb, List<Refinement.Place> places,
                                              Dictionary<int, List<int>> neighbours, double maxError, bool alongHull)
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
                if (Before(line[line.Count - 1].P, q.P) && Before(q.P, b)
                    && (q.Vertex >= 0 && ExactPredicates.Orient2d(a, b, q.P) == 0 || Apart(plan, piece, q.P, neighbours, unit) && Apart(plan, back, q.P, neighbours, unit)))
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
                    if (alongHull && ExactPredicates.Orient2d(line[r.a].P, line[r.b].P, line[i].P) < 0) d = double.MaxValue;
                    if (d > most) { most = d; worst = i; }
                }
                if (worst < 0) continue;
                keep[worst] = true;
                ranges.Push(new Index2i(r.a, worst));
                ranges.Push(new Index2i(worst, r.b));
            }
            return line.Where((p, i) => keep[i] && i > 0 && i + 1 < keep.Length).ToList();
        }

        // the input points (duplicates included) that are in no triangle of the domain
        static int CountOutside(Refinement run, List<int> outside, bool[] used, int un)
        {
            int n = 0;
            foreach (int u in outside) n += run.Cloud.GroupSize(u);
            for (int kv = 0; kv < used.Length; ++kv) {
                if (kv == run.Kernel.Infinite || used[kv] || run.State.KToU[kv] >= un) continue;
                n += run.Cloud.GroupSize(run.State.KToU[kv]);
            }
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
                    run.State.EvalError(t, p.U, out err, out margin);
                    over = run.State.CheckExceeds(t, p.U, err, margin);
                    rawOver = run.State.ExactExceedsAtZ(t, p.U, low) || run.State.ExactExceedsAtZ(t, p.U, high);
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
                lineRun.Note = lineRun.Conflicts.Count + " point(s) lie exactly on a breakline and are more than MaxError off it (Conflicts, at most " + MaxConflict + ").";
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
