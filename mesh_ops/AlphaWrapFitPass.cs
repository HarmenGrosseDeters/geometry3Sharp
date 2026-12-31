// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Refines a wrap that was snapped onto its input (AlphaWrapSnapPass) where its triangles still lie away from the input: across
    /// rounded inner corners and on curves (MeshAlphaWrap.FitToInput, issue #4474). Three steps, tried on the longest edges first:
    ///   - split an edge whose midpoint is farther than Tolerance from the input: the new vertex goes to the crease of the input planes at the
    ///     edge's two ends, if the input has a point there, else to the input point nearest the midpoint;
    ///   - insert a vertex in a triangle whose centroid is farther than Tolerance, in the same way;
    ///   - flip an edge.
    /// The error of a triangle is its area times the mean distance to the input at its three edge midpoints and its centroid. A step is kept
    /// only if it lowers the error of the triangles it replaces, none of the new samples is farther from the input than the farthest old one,
    /// no new triangle is degenerate (the threshold of MeshRobustRepair.NotCleanReason, and not collinear) or turned away from the old ones, and
    /// none meets another triangle beyond shared vertices and edges (exact, as in AlphaWrapSnapPass). So the mesh stays closed, 2-manifold,
    /// oriented, free of self-intersections and of the same topology, by induction over the steps.
    /// A new vertex must move mostly along the surface's normal (MinNormalShare): the input point nearest to a lid over an opening lies on its rim,
    /// beside the lid, so the lid stays where the wrap put it. Vertices never move.
    /// Order: the edges are taken in a fixed order, Window of them at a time. Their steps are evaluated in parallel on the mesh as it is at the start of
    /// the window and made one after the other; a step whose box meets the box of one made since then is evaluated again at its turn. Everything
    /// an evaluation reads of the mesh lies in its box, so the result is that of the serial loop (Window = 1), bit for bit, for every MaxThreads.
    /// Relative thresholds only: scaling by 2^k gives the scaled result bit for bit.
    /// </summary>
    internal sealed class AlphaWrapFitPass
    {
        internal DMesh3 Mesh;
        readonly DMesh3 input;
        internal Func<bool> CancelF = () => false;

        /// <summary> an edge or triangle whose sample is nearer to the input than this is not split </summary>
        internal double Tolerance;
        /// <summary> no split leaves a half shorter than this, and no vertex is put nearer than this to a corner of its triangle </summary>
        internal double MinEdgeLength;
        /// <summary> the pass stops after adding this many times the triangles it started with </summary>
        internal double MaxGrowth = 4;
        internal int MaxRounds = 20;
        internal double MinNormalShare = 0.5;
        internal int MaxThreads = 0;
        /// <summary> edges evaluated in parallel at a time (1: the serial loop); the result does not depend on it </summary>
        internal int Window = 128;
        internal WorkerTeam Team;
        /// <summary> (tests) switch off a check or a step, to show that it is needed </summary>
        internal bool CheckIntersections = true, CheckFarther = true, CheckNormalShare = true, UseCreases = true, UseFlips = true, UsePokes = true;

        /// <summary> refuse a flip that takes the surface off a place of the input it covered. The error above looks from the surface to the input only: a
        /// large triangle over the end of a thin sheet can be flipped away from it, with less error. On with MeshAlphaWrap.SkipNearFacets (#4708),
        /// whose triangles are large there; without it such places are small, and the results stay as they are </summary>
        internal bool CheckUncovered = false;
        /// <summary> (tests) after each step: the box of all that its evaluation read of the mesh, its edge, the new vertex (-1 for a flip) </summary>
        internal Action<AxisAlignedBox3d, int, int> OnStep;

        // a split must lower the error to this share of the old one, a flip to this
        const double SplitGain = 0.9, FlipGain = 0.8;
        // planes that differ by less than 15 degrees have no crease
        const double CreaseCos = 0.9659258262890683;
        // no new normal more than 100 degrees from the old one
        const double TurnCos = -0.17364817766693033;

        // outputs
        internal int Splits, Pokes, Flips, RoundsRun;
        /// <summary> steps evaluated a second time, because a step before them in the window was too near </summary>
        internal long Reevaluated;
        /// <summary> the largest share of the old error that a step left (below 1: every step lowered the error) </summary>
        internal double WorstStep;
        /// <summary> steps with a new sample farther from the input than the farthest old one (0 with CheckFarther) </summary>
        internal int StepsFarther;
        internal bool LimitReached;
        /// <summary> area-weighted mean and largest distance of the samples to the input, before and after </summary>
        internal double MeanBefore, MeanAfter, MaxBefore, MaxAfter;

        DMeshAABBTree3 tree;
        TriangleHashGrid grid;
        double minArea;
        double[] edgeDist = new double[0], triDist = new double[0];     // distance of the edge midpoint, of the centroid (NaN: not measured)

        enum Kind { None, Flip, Split, Poke }

        // the evaluated step of one edge, with everything the change needs; Box holds all that the evaluation read of the mesh
        sealed class Step
        {
            public Kind Kind;
            public int Edge, Triangle;
            public Vector3d X;
            public double Share;            // new error / old error
            public bool Farther;            // a new sample is farther from the input than the farthest old one
            public AxisAlignedBox3d Box;
            public readonly double[] Mid = new double[4], Centroid = new double[4];
        }

        // the buffers of one thread
        sealed class Scratch
        {
            public readonly TriangleHashGrid.QueryBuffer Buffer = new TriangleHashGrid.QueryBuffer();
            public readonly List<AxisAlignedBox3d> Boxes = new List<AxisAlignedBox3d>(4);
            public readonly List<Index3i> Ids = new List<Index3i>(4);
            public readonly List<Triangle3d> Tris = new List<Triangle3d>(4);
            public readonly List<int> Replaced = new List<int>(2);
            public readonly Vector3d[] Targets = new Vector3d[2];
            public readonly double[] Weights = new double[8];
            public void Clear() { Ids.Clear(); Tris.Clear(); }
            public void Add(Index3i id, Triangle3d t) { Ids.Add(id); Tris.Add(t); }
        }

        /// <summary> mesh: the snapped wrap (changed in place); input: the wrap's input triangles </summary>
        internal AlphaWrapFitPass(DMesh3 mesh, DMesh3 input)
        {
            Mesh = mesh; this.input = input;
        }

        /// <summary> (optional) a built tree of the input, read only </summary>
        internal DMeshAABBTree3 InputTree { set { tree = value; } }

        /// <summary> runs the pass on Mesh; false if cancelled (Mesh is then partly refined, every step checked) </summary>
        internal bool Compute()
        {
            Splits = Pokes = Flips = RoundsRun = 0;
            Reevaluated = 0;
            WorstStep = 0; StepsFarther = 0;
            LimitReached = false;
            MeanBefore = MeanAfter = MaxBefore = MaxAfter = 0;
            if (Mesh.TriangleCount == 0 || input == null || input.TriangleCount == 0 || !(Tolerance > 0) || !(MinEdgeLength > 0))
                return true;
            if (CancelF()) return false;
            if (tree == null || !tree.IsValid)
                tree = new DMeshAABBTree3(input, true);
            double diag = MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength;
            minArea = 1e-12 * diag * diag;
            grid = AlphaWrapFeaturePass.BuildGrid(Mesh);
            int threads = AlphaWrapVertexRounds.ResolveThreads(MaxThreads);
            WorkerTeam own = null, team = null;
            if (threads > 1)
                team = Team != null && Team.Threads == threads ? Team : (own = new WorkerTeam(threads));
            try {
                if (!measure_all(team)) return false;
                summarize(out MeanBefore, out MaxBefore);
                bool finished = refine(team);
                summarize(out MeanAfter, out MaxAfter);
                return finished;
            } finally {
                own?.Dispose();
            }
        }

        bool refine(WorkerTeam team)
        {
            long maxTriangles = Mesh.TriangleCount + (long)Math.Ceiling(MaxGrowth * Mesh.TriangleCount);
            var todo = new List<int>();
            foreach (int e in Mesh.EdgeIndices()) todo.Add(e);
            var next = new HashSet<int>();
            var order = new List<KeyValuePair<double, int>>();
            int window = Math.Max(1, Window);
            var steps = new Step[window];
            for (int i = 0; i < window; ++i) steps[i] = new Step();
            var scratches = new Scratch[team != null ? team.Threads : 1];
            for (int i = 0; i < scratches.Length; ++i) scratches[i] = new Scratch();
            var made = new List<AxisAlignedBox3d>();
            int first = 0;
            Action<int, int> body = (i, worker) => evaluate(order[first + i].Value, steps[i], scratches[worker]);
            while (todo.Count > 0) {
                if (RoundsRun == MaxRounds) { LimitReached = true; break; }
                RoundsRun++;
                order.Clear();
                foreach (int e in todo) {
                    if (!worth_a_try(e)) continue;
                    Index2i ev = Mesh.GetEdgeV(e);
                    order.Add(new KeyValuePair<double, int>((Mesh.GetVertex(ev.a) - Mesh.GetVertex(ev.b)).LengthSquared, e));
                }
                order.Sort((x, y) => x.Key != y.Key ? y.Key.CompareTo(x.Key) : x.Value.CompareTo(y.Value));
                next.Clear();
                for (first = 0; first < order.Count; first += window) {
                    if (CancelF()) return false;
                    int n = Math.Min(window, order.Count - first);
                    AlphaWrapVertexRounds.Run(team, n, body);
                    made.Clear();
                    for (int i = 0; i < n; ++i) {
                        Step step = steps[i];
                        foreach (AxisAlignedBox3d b in made)
                            if (step.Box.IntersectsOrTouches(b)) { Reevaluated++; evaluate(order[first + i].Value, step, scratches[0]); break; }
                        if (step.Kind == Kind.None) continue;
                        if (step.Kind != Kind.Flip && Mesh.TriangleCount >= maxTriangles) { LimitReached = true; return true; }
                        if (!make(step, next)) continue;
                        made.Add(step.Box);
                        WorstStep = Math.Max(WorstStep, step.Share);
                        if (step.Farther) StepsFarther++;
                    }
                }
                todo.Clear();
                todo.AddRange(next);
            }
            return true;
        }

        // (a cheap filter with the conditions that evaluate starts with; the edge can still change before its turn in the round, then the change puts it on the next list)
        bool worth_a_try(int e)
        {
            Index2i et = Mesh.GetEdgeT(e);
            return et.b >= 0 && (edgeDist[e] > Tolerance || triDist[et.a] > Tolerance || triDist[et.b] > Tolerance || flip_wanted(et, area(triangle(et.a)), area(triangle(et.b)), out _));
        }

        bool flip_wanted(Index2i et, double a0, double a1, out double old)
        {
            old = error(et.a, a0) + error(et.b, a1);
            return old > 0.25 * Tolerance * (a0 + a1);
        }

        // the step for edge e on the mesh as it is (read only): a flip, else a split, else a vertex in a triangle whose edge of the smallest id e is
        void evaluate(int e, Step step, Scratch sc)
        {
            step.Kind = Kind.None;
            step.Edge = e;
            Index2i et = Mesh.GetEdgeT(e);
            Triangle3d t0 = triangle(et.a), t1 = triangle(et.b);
            step.Box = AlphaWrapVertexRounds.TriBox(t0.V0, t0.V1, t0.V2);
            step.Box.Contain(t1.V0); step.Box.Contain(t1.V1); step.Box.Contain(t1.V2);
            if (UseFlips && flips(e, step, sc)) { step.Kind = Kind.Flip; return; }
            if (edgeDist[e] > Tolerance && splits(e, step, sc)) { step.Kind = Kind.Split; return; }
            if (!UsePokes) return;
            for (int k = 0; k < 2; ++k) {
                int t = k == 0 ? et.a : et.b;
                if (triDist[t] > Tolerance && smallest_edge(t) == e && pokes(t, step, sc)) { step.Kind = Kind.Poke; step.Triangle = t; return; }
            }
        }

        bool make(Step step, HashSet<int> next)
        {
            if (step.Kind == Kind.Flip) {
                if (!make_flip(step)) return false;
                Flips++;
                Index2i et = Mesh.GetEdgeT(step.Edge);
                touch(et.a, next); touch(et.b, next);
                OnStep?.Invoke(step.Box, step.Edge, -1);
                return true;
            }
            int w = step.Kind == Kind.Split ? make_split(step) : make_poke(step);
            if (w < 0) return false;
            if (step.Kind == Kind.Split) Splits++; else Pokes++;
            foreach (int t in Mesh.VtxTrianglesItr(w)) touch(t, next);
            OnStep?.Invoke(step.Box, step.Edge, w);
            return true;
        }

        int smallest_edge(int t)
        {
            Index3i te = Mesh.GetTriEdges(t);
            return Math.Min(te.a, Math.Min(te.b, te.c));
        }

        void touch(int t, HashSet<int> set)
        {
            Index3i te = Mesh.GetTriEdges(t);
            set.Add(te.a); set.Add(te.b); set.Add(te.c);
        }

        // --- distances

        /// <summary>
        /// tree.FindNearestTriangle(p), the same triangle, faster where most points are nearer than reach: a search with a limit skips more of the tree. The
        /// limit does not change the order in which the triangles are met, so of several equally near ones the same is found. Farther points are searched again (reach 0: no limit)
        /// </summary>
        internal static int NearestTriangle(DMeshAABBTree3 tree, Vector3d p, double reach)
        {
            if (reach > 0) {
                int tid = tree.FindNearestTriangle(p, reach);
                if (tid < 0) tid = tree.FindNearestTriangle(p, 8 * reach);
                if (tid >= 0) return tid;
            }
            return tree.FindNearestTriangle(p);
        }

        Vector3d nearest(Vector3d p, out int tid)
        {
            tid = NearestTriangle(tree, p, Tolerance);
            return tid < 0 ? new Vector3d(double.NaN, double.NaN, double.NaN) : MeshQueries.TriangleDistance(input, tid, p).TriangleClosest;
        }

        double distance(Vector3d p)
        {
            int tid = NearestTriangle(tree, p, Tolerance);
            return tid < 0 ? double.PositiveInfinity : Math.Sqrt(MeshQueries.TriDistanceSqr(input, tid, p));
        }

        Vector3d midpoint(int e)
        {
            Index2i ev = Mesh.GetEdgeV(e);
            return 0.5 * (Mesh.GetVertex(ev.a) + Mesh.GetVertex(ev.b));
        }

        Triangle3d triangle(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            return new Triangle3d(Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
        }

        static Vector3d centroid(Triangle3d t) { return (t.V0 + t.V1 + t.V2) / 3.0; }
        static double area(Triangle3d t) { return MathUtil.Area(t.V0, t.V1, t.V2); }

        // the first measurement: every edge midpoint and centroid, in parallel chunks (each writes its own slot)
        bool measure_all(WorkerTeam team)
        {
            edgeDist = new double[Mesh.MaxEdgeID];
            triDist = new double[Mesh.MaxTriangleID];
            const int Chunk = 4096;
            for (int off = 0; off < edgeDist.Length; off += Chunk) {
                if (CancelF()) return false;
                int start = off;
                AlphaWrapVertexRounds.Run(team, Math.Min(Chunk, edgeDist.Length - off), i => {
                    edgeDist[start + i] = Mesh.IsEdge(start + i) ? distance(midpoint(start + i)) : 0;
                });
            }
            for (int off = 0; off < triDist.Length; off += Chunk) {
                if (CancelF()) return false;
                int start = off;
                AlphaWrapVertexRounds.Run(team, Math.Min(Chunk, triDist.Length - off), i => {
                    triDist[start + i] = Mesh.IsTriangle(start + i) ? distance(centroid(triangle(start + i))) : 0;
                });
            }
            return true;
        }

        /// <summary>
        /// mean (by triangle area) and largest distance of the vertices, edge midpoints and centroids of a to the mesh of b (verticesOnly: the largest distance of the vertices); false if cancelled.
        /// cells: the samples are spread by area instead. A triangle with more than its share of so many equal areas is sampled at the centroids of n x n equal
        /// parts too, and its mean is theirs (a flat face of two triangles would otherwise be seen at a handful of points); the others have no samples
        /// on their edges, and their mean is the quadratic rule over corners and centroid; below a tenth of a share the corners alone do (dense inputs).
        /// reach: a guess of the distances, for speed only (NearestTriangle)
        /// </summary>
        internal static bool Distances(DMesh3 a, DMeshAABBTree3 b, int maxThreads, WorkerTeam shared, Func<bool> cancel, out double mean, out double max, bool verticesOnly = false, int cells = 0, double reach = 0)
        {
            mean = max = 0;
            int nv = a.MaxVertexID, ne = verticesOnly || cells > 0 ? 0 : a.MaxEdgeID, nt = verticesOnly ? 0 : a.MaxTriangleID;
            // the parts of the large triangles: part j of partOf[k] is sample nv + ne + nt + partStart[k] + j
            var partOf = new List<int>(); var partSide = new List<int>(); var partStart = new List<int>();
            int parts = 0;
            bool[] cornersOnly = null;
            if (cells > 0 && !verticesOnly) {
                double all = 0;
                foreach (int t in a.TriangleIndices()) all += a.GetTriArea(t);
                cornersOnly = new bool[nt];
                foreach (int t in a.TriangleIndices()) {
                    double share = a.GetTriArea(t) / all * cells;
                    cornersOnly[t] = share < 0.1;
                    if (!(share > 1)) continue;
                    int n = (int)Math.Ceiling(Math.Sqrt(share));
                    partOf.Add(t); partSide.Add(n); partStart.Add(parts);
                    parts += n * n;
                }
            }
            var d = new double[nv + ne + nt + parts];
            Func<int, Vector3d> partCentroid = j => {
                int k = partStart.BinarySearch(j);
                if (k < 0) k = ~k - 1;
                Index3i tv = a.GetTriangle(partOf[k]);
                return PartCentroid(a.GetVertex(tv.a), a.GetVertex(tv.b), a.GetVertex(tv.c), partSide[k], j - partStart[k]);
            };
            Func<Vector3d, double> dist = p => {
                int tid = NearestTriangle(b, p, reach);
                return tid < 0 ? double.PositiveInfinity : Math.Sqrt(MeshQueries.TriDistanceSqr(b.Mesh, tid, p));
            };
            int threads = AlphaWrapVertexRounds.ResolveThreads(maxThreads);
            WorkerTeam own = null, team = null;
            if (threads > 1)
                team = shared != null && shared.Threads == threads ? shared : (own = new WorkerTeam(threads));
            try {
                const int Chunk = 4096;
                for (int off = 0; off < d.Length; off += Chunk) {
                    if (cancel()) return false;
                    int start = off;
                    AlphaWrapVertexRounds.Run(team, Math.Min(Chunk, d.Length - off), k => {
                        int i = start + k;
                        if (i < nv) { if (a.IsVertex(i) && a.GetVtxEdgeCount(i) > 0) d[i] = dist(a.GetVertex(i)); }
                        else if (i < nv + ne) { if (a.IsEdge(i - nv)) { Index2i ev = a.GetEdgeV(i - nv); d[i] = dist(0.5 * (a.GetVertex(ev.a) + a.GetVertex(ev.b))); } }
                        else if (i < nv + ne + nt) { if (a.IsTriangle(i - nv - ne) && !(cornersOnly != null && cornersOnly[i - nv - ne])) d[i] = dist(a.GetTriCentroid(i - nv - ne)); }
                        else d[i] = dist(partCentroid(i - nv - ne - nt));
                    });
                }
            } finally {
                own?.Dispose();
            }
            foreach (double x in d) if (!(x <= max)) max = x;
            if (verticesOnly) return true;
            double sum = 0, total = 0;
            int next = 0;
            foreach (int t in a.TriangleIndices()) {
                double w = a.GetTriArea(t), m;
                if (next < partOf.Count && partOf[next] == t) {
                    int count = partSide[next] * partSide[next], first = nv + ne + nt + partStart[next];
                    m = 0;
                    for (int j = 0; j < count; ++j) m += d[first + j];
                    m /= count;
                    next++;
                } else if (cells > 0) {
                    Index3i tv = a.GetTriangle(t);
                    double corners = (d[tv.a] + d[tv.b] + d[tv.c]) / 3;
                    m = cornersOnly[t] ? corners : 0.25 * corners + 0.75 * d[nv + ne + t];
                } else {
                    Index3i te = a.GetTriEdges(t);
                    m = (d[nv + te.a] + d[nv + te.b] + d[nv + te.c] + d[nv + ne + t]) / 4;
                }
                sum += w * m;
                total += w;
            }
            mean = total > 0 ? sum / total : 0;
            return true;
        }

        /// <summary> centroid of part j of the n x n equal triangles of (p, q, r): row i has 2 (n - i) - 1 of them, upright and inverted in turn </summary>
        internal static Vector3d PartCentroid(Vector3d p, Vector3d q, Vector3d r, int n, int j)
        {
            int i = 0;
            while (j >= 2 * (n - i) - 1) { j -= 2 * (n - i) - 1; i++; }
            int third = (j & 1) == 0 ? 1 : 2;   // thirds of a cell from its lower left corner: (1, 1) upright, (2, 2) inverted
            double u = 3 * (j / 2) + third, v = 3 * i + third, s = 3 * n;
            return (u * q + v * r + (s - u - v) * p) / s;
        }

        void summarize(out double mean, out double max)
        {
            double sum = 0, total = 0; max = 0;
            foreach (int t in Mesh.TriangleIndices()) {
                double a = area(triangle(t));
                sum += error(t, a); total += a;
                max = Math.Max(max, farthest(t));
            }
            mean = total > 0 ? sum / total : 0;
        }

        double error(int t, double a)
        {
            Index3i te = Mesh.GetTriEdges(t);
            return a * (edgeDist[te.a] + edgeDist[te.b] + edgeDist[te.c] + triDist[t]) / 4;
        }

        double farthest(int t)
        {
            Index3i te = Mesh.GetTriEdges(t);
            return Math.Max(Math.Max(edgeDist[te.a], edgeDist[te.b]), Math.Max(edgeDist[te.c], triDist[t]));
        }

        static void put(ref double[] a, int i, double v)
        {
            if (i >= a.Length) Array.Resize(ref a, Math.Max(i + 1, 2 * a.Length));
            a[i] = v;
        }

        // --- the steps

        // where a new vertex between a and b goes: the crease of the input planes at the two ends (if any), then the input point nearest to m
        int find_targets(Vector3d a, Vector3d b, Vector3d m, Vector3d[] targets)
        {
            int n = 0;
            if (UseCreases) {
                // (a tenth of the way in from each end, so that an end on the crease takes the plane of its side)
                int ta = NearestTriangle(tree, a + 0.1 * (b - a), Tolerance), tb = NearestTriangle(tree, b + 0.1 * (a - b), Tolerance);
                if (ta >= 0 && tb >= 0 && ta != tb) {
                    Vector3d na = input.GetTriNormal(ta), nb = input.GetTriNormal(tb);
                    double c = na.Dot(nb);
                    if (Math.Abs(c) < CreaseCos) {
                        double da = na.Dot(input.GetTriCentroid(ta) - m), db = nb.Dot(input.GetTriCentroid(tb) - m), det = 1 - c * c;
                        Vector3d x = m + ((da - c * db) / det) * na + ((db - c * da) / det) * nb;
                        if (x.IsFinite && (x - m).LengthSquared < (b - a).LengthSquared) {
                            Vector3d y = nearest(x, out _);
                            if (y.IsFinite && (y - x).Length < 0.25 * Tolerance) targets[n++] = y;
                        }
                    }
                }
            }
            Vector3d q = nearest(m, out _);
            if (q.IsFinite) targets[n++] = q;
            return n;
        }

        bool shapes_ok(List<Triangle3d> tris, Vector3d oldNormal, int from, int to)
        {
            for (int i = from; i < to; ++i) {
                Triangle3d t = tris[i];
                if (!(area(t) >= minArea) || !AlphaWrapFeaturePass.NotDegenerate(t, out Vector3d n) || !(n.Dot(oldNormal) >= TurnCos)) return false;
            }
            return true;
        }

        bool clear(Scratch sc)
        {
            return !CheckIntersections || AlphaWrapVertexRounds.ClearReadOnly(Mesh, grid, sc.Buffer, sc.Ids, sc.Tris, sc.Boxes, sc.Replaced);
        }

        bool moves_along_normal(Vector3d d, Vector3d n)
        {
            double len = d.Length;
            return len > 0 && (!CheckNormalShare || Math.Abs(d.Dot(n)) >= MinNormalShare * len);
        }

        static Triangle3d replace(Index3i tv, Triangle3d t, int v, Vector3d x) { return new Triangle3d(tv.a == v ? x : t.V0, tv.b == v ? x : t.V1, tv.c == v ? x : t.V2); }
        static Index3i replace(Index3i tv, int v, int w) { return new Index3i(tv.a == v ? w : tv.a, tv.b == v ? w : tv.b, tv.c == v ? w : tv.c); }

        void refresh(int t, bool isNew)
        {
            Triangle3d x = triangle(t);
            AxisAlignedBox3d b = AlphaWrapVertexRounds.TriBox(x.V0, x.V1, x.V2);
            if (isNew) grid.Insert(t, b); else grid.Update(t, b);
        }

        bool splits(int e, Step step, Scratch sc)
        {
            Index2i ev = Mesh.GetEdgeV(e), et = Mesh.GetEdgeT(e), ov = Mesh.GetEdgeOpposingV(e);
            if (et.b < 0) return false;
            Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b), c = Mesh.GetVertex(ov.a), d = Mesh.GetVertex(ov.b);
            if (!((a - b).Length >= 2 * MinEdgeLength)) return false;
            Index3i v0 = Mesh.GetTriangle(et.a), v1 = Mesh.GetTriangle(et.b);
            Triangle3d t0 = triangle(et.a), t1 = triangle(et.b);
            if (!AlphaWrapFeaturePass.UnitNormal(t0, out Vector3d n0) || !AlphaWrapFeaturePass.UnitNormal(t1, out Vector3d n1)) return false;
            Vector3d n = (n0 + n1).Normalized, m = 0.5 * (a + b);
            double old = error(et.a, area(t0)) + error(et.b, area(t1)), limit = Math.Max(farthest(et.a), farthest(et.b));
            // the four outer edges, whose midpoints stay: a-c, b-c, a-d, b-d
            double ac = edgeDist[Mesh.FindEdge(ev.a, ov.a)], bc = edgeDist[Mesh.FindEdge(ev.b, ov.a)], ad = edgeDist[Mesh.FindEdge(ev.a, ov.b)], bd = edgeDist[Mesh.FindEdge(ev.b, ov.b)];
            int found = find_targets(a, b, m, sc.Targets), nv = Mesh.MaxVertexID;
            for (int k = 0; k < found; ++k) {
                Vector3d x = sc.Targets[k];
                step.Box.Contain(x);
                if (!moves_along_normal(x - m, n) || !((x - a).Length >= MinEdgeLength) || !((x - b).Length >= MinEdgeLength)) continue;
                sc.Clear();
                // in the order (a, c), (b, c), (a, d), (b, d): the vertex replaced is the other end
                sc.Add(replace(v0, ev.b, nv), replace(v0, t0, ev.b, x)); sc.Add(replace(v0, ev.a, nv), replace(v0, t0, ev.a, x));
                sc.Add(replace(v1, ev.b, nv), replace(v1, t1, ev.b, x)); sc.Add(replace(v1, ev.a, nv), replace(v1, t1, ev.a, x));
                if (!shapes_ok(sc.Tris, n0, 0, 2) || !shapes_ok(sc.Tris, n1, 2, 4)) continue;
                // (the sums only grow, so a step that fails on some of its samples needs no more of them)
                double r0 = area(sc.Tris[0]), r1 = area(sc.Tris[1]), r2 = area(sc.Tris[2]), r3 = area(sc.Tris[3]), kept = 4 * SplitGain * old - (r0 * ac + r1 * bc + r2 * ad + r3 * bd);
                if (!(kept > 0)) continue;
                double[] weights = sc.Weights;
                weights[0] = r0 + r2; weights[1] = r1 + r3; weights[2] = r0 + r1; weights[3] = r2 + r3;
                weights[4] = r0; weights[5] = r1; weights[6] = r2; weights[7] = r3;
                bool fails = false;
                for (int i = 0; i < 8 && !fails; ++i) {
                    double dist = distance(i == 0 ? 0.5 * (a + x) : i == 1 ? 0.5 * (b + x) : i == 2 ? 0.5 * (c + x) : i == 3 ? 0.5 * (d + x) : centroid(sc.Tris[i - 4]));
                    if (i < 4) step.Mid[i] = dist; else step.Centroid[i - 4] = dist;
                    kept -= weights[i] * dist;
                    fails = !(kept > -1e-9 * old) || (CheckFarther && !(dist <= limit));
                }
                if (fails) continue;
                double now = (area(sc.Tris[0]) * (ac + step.Mid[0] + step.Mid[2] + step.Centroid[0]) + area(sc.Tris[1]) * (bc + step.Mid[1] + step.Mid[2] + step.Centroid[1])
                    + area(sc.Tris[2]) * (ad + step.Mid[0] + step.Mid[3] + step.Centroid[2]) + area(sc.Tris[3]) * (bd + step.Mid[1] + step.Mid[3] + step.Centroid[3])) / 4;
                double far = 0;
                for (int i = 0; i < 4; ++i) far = Math.Max(far, Math.Max(step.Mid[i], step.Centroid[i]));
                if (!(now < SplitGain * old) || (CheckFarther && !(far <= limit))) continue;
                sc.Replaced.Clear(); sc.Replaced.Add(et.a); sc.Replaced.Add(et.b);
                if (!clear(sc)) continue;
                step.X = x;
                step.Share = now / old; step.Farther = !(far <= limit);
                return true;
            }
            return false;
        }

        // the new vertex, or -1
        int make_split(Step step)
        {
            int e = step.Edge;
            Index2i ev = Mesh.GetEdgeV(e), et = Mesh.GetEdgeT(e), ov = Mesh.GetEdgeOpposingV(e);
            if (Mesh.SplitEdge(e, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) return -1;
            int w = info.vNew;
            Mesh.SetVertex(w, step.X);
            put(ref edgeDist, Mesh.FindEdge(ev.a, w), step.Mid[0]); put(ref edgeDist, Mesh.FindEdge(ev.b, w), step.Mid[1]);
            put(ref edgeDist, Mesh.FindEdge(ov.a, w), step.Mid[2]); put(ref edgeDist, Mesh.FindEdge(ov.b, w), step.Mid[3]);
            refresh(et.a, false); refresh(et.b, false); refresh(info.eNewT2, true); refresh(info.eNewT3, true);
            put(ref triDist, Mesh.FindTriangle(ev.a, ov.a, w), step.Centroid[0]); put(ref triDist, Mesh.FindTriangle(ev.b, ov.a, w), step.Centroid[1]);
            put(ref triDist, Mesh.FindTriangle(ev.a, ov.b, w), step.Centroid[2]); put(ref triDist, Mesh.FindTriangle(ev.b, ov.b, w), step.Centroid[3]);
            return w;
        }

        bool pokes(int t, Step step, Scratch sc)
        {
            Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
            Triangle3d o = triangle(t);
            if (!AlphaWrapFeaturePass.UnitNormal(o, out Vector3d n)) return false;
            double old = error(t, area(o)), limit = farthest(t);
            Vector3d m = centroid(o), x = nearest(m, out _);
            if (!x.IsFinite || !moves_along_normal(x - m, n)) return false;
            for (int i = 0; i < 3; ++i)
                if (!((x - o[i]).Length >= MinEdgeLength)) return false;
            step.Box.Contain(x);
            int nv = Mesh.MaxVertexID;
            sc.Clear();
            for (int i = 0; i < 3; ++i) sc.Add(replace(tv, tv[i], nv), replace(tv, o, tv[i], x));         // without corner i: across the edge (i + 1, i + 2)
            if (!shapes_ok(sc.Tris, n, 0, 3)) return false;
            double now = 0, far = 0;
            for (int i = 0; i < 3; ++i) { step.Mid[i] = distance(0.5 * (o[i] + x)); step.Centroid[i] = distance(centroid(sc.Tris[i])); far = Math.Max(far, Math.Max(step.Mid[i], step.Centroid[i])); }
            for (int i = 0; i < 3; ++i)
                now += area(sc.Tris[i]) * (edgeDist[te[(i + 1) % 3]] + step.Mid[(i + 1) % 3] + step.Mid[(i + 2) % 3] + step.Centroid[i]) / 4;
            if (!(now < SplitGain * old) || (CheckFarther && !(far <= limit))) return false;
            sc.Replaced.Clear(); sc.Replaced.Add(t);
            if (!clear(sc)) return false;
            step.X = x;
            step.Share = now / old; step.Farther = !(far <= limit);
            return true;
        }

        // the new vertex, or -1
        int make_poke(Step step)
        {
            int t = step.Triangle;
            Index3i tv = Mesh.GetTriangle(t);
            if (Mesh.PokeTriangle(t, out DMesh3.PokeTriangleInfo info) != MeshResult.Ok) return -1;
            int w = info.new_vid;
            Mesh.SetVertex(w, step.X);
            for (int i = 0; i < 3; ++i) {
                put(ref edgeDist, Mesh.FindEdge(tv[i], w), step.Mid[i]);
                int nt = Mesh.FindTriangle(tv[(i + 1) % 3], tv[(i + 2) % 3], w);
                put(ref triDist, nt, step.Centroid[i]);
                refresh(nt, nt != t);
            }
            return w;
        }

        bool flips(int e, Step step, Scratch sc)
        {
            Index2i et = Mesh.GetEdgeT(e);
            if (et.b < 0) return false;
            Triangle3d t0 = triangle(et.a), t1 = triangle(et.b);
            if (!flip_wanted(et, area(t0), area(t1), out double old)) return false;
            Index2i ev = Mesh.GetEdgeV(e), ov = Mesh.GetEdgeOpposingV(e);
            if (Mesh.FindEdge(ov.a, ov.b) >= 0) return false;
            int ia = flip_start(e), ib = ia == ev.a ? ev.b : ev.a;
            Vector3d a = Mesh.GetVertex(ia), b = Mesh.GetVertex(ib), c = Mesh.GetVertex(ov.a), d = Mesh.GetVertex(ov.b);
            if (!AlphaWrapFeaturePass.UnitNormal(t0, out Vector3d n0) || !AlphaWrapFeaturePass.UnitNormal(t1, out Vector3d n1)) return false;
            sc.Clear();
            sc.Add(new Index3i(ov.a, ia, ov.b), new Triangle3d(c, a, d));
            sc.Add(new Index3i(ov.b, ib, ov.a), new Triangle3d(d, b, c));
            Vector3d sum = n0 + n1;
            foreach (Triangle3d t in sc.Tris)
                if (!(area(t) >= minArea) || !AlphaWrapFeaturePass.NotDegenerate(t, out Vector3d nn) || !(nn.Dot(sum) > 0)) return false;
            double ac = edgeDist[Mesh.FindEdge(ia, ov.a)], bc = edgeDist[Mesh.FindEdge(ib, ov.a)], ad = edgeDist[Mesh.FindEdge(ia, ov.b)], bd = edgeDist[Mesh.FindEdge(ib, ov.b)];
            double limit = Math.Max(farthest(et.a), farthest(et.b)), r0 = area(sc.Tris[0]), r1 = area(sc.Tris[1]);
            double mid = distance(0.5 * (c + d)), now = (r0 * (ac + ad + mid) + r1 * (bc + bd + mid)) / 4;
            if (!(now < FlipGain * old) || (CheckFarther && !(mid <= limit))) return false;
            double c0 = distance(centroid(sc.Tris[0])), c1 = distance(centroid(sc.Tris[1]));
            now += (r0 * c0 + r1 * c1) / 4;
            if (!(now < FlipGain * old) || (CheckFarther && !(Math.Max(c0, c1) <= limit))) return false;
            if (CheckUncovered && (uncovers(edgeDist[e], 0.5 * (a + b), sc) || uncovers(triDist[et.a], centroid(t0), sc) || uncovers(triDist[et.b], centroid(t1), sc))) return false;
            sc.Replaced.Clear(); sc.Replaced.Add(et.a); sc.Replaced.Add(et.b);
            if (!clear(sc)) return false;
            step.Mid[0] = mid; step.Centroid[0] = c0; step.Centroid[1] = c1;
            step.Share = now / old; step.Farther = !(Math.Max(mid, Math.Max(c0, c1)) <= limit);
            return true;
        }

        // is the old sample p (dist from the input) on the input, and the two new triangles away from it?
        bool uncovers(double dist, Vector3d p, Scratch sc)
        {
            double near = 2 * Tolerance, near2 = near * near;
            return dist <= near && !(new DistPoint3Triangle3(p, sc.Tris[0]).GetSquared() <= near2) && !(new DistPoint3Triangle3(p, sc.Tris[1]).GetSquared() <= near2);
        }

        bool make_flip(Step step)
        {
            int e = step.Edge;
            Index2i ov = Mesh.GetEdgeOpposingV(e), et = Mesh.GetEdgeT(e);
            int ia = flip_start(e);
            if (Mesh.FlipEdge(e, out _) != MeshResult.Ok) return false;
            edgeDist[e] = step.Mid[0];
            refresh(et.a, false); refresh(et.b, false);
            int withA = Mesh.FindTriangle(ia, ov.a, ov.b);
            triDist[withA] = step.Centroid[0]; triDist[withA == et.a ? et.b : et.a] = step.Centroid[1];
            return true;
        }

        // the end of edge e that its first triangle runs from
        int flip_start(int e)
        {
            Index2i ev = Mesh.GetEdgeV(e);
            Index3i tv = Mesh.GetTriangle(Mesh.GetEdgeT(e).a);
            return (tv.a == ev.a && tv.b == ev.b) || (tv.b == ev.a && tv.c == ev.b) || (tv.c == ev.a && tv.a == ev.b) ? ev.a : ev.b;
        }
    }
}
