// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the longest connected piece of a solid's surface that a result of any step but the alpha wrap lost, more than a quarter of a grid cell from the result: the diagonal of its bounds, as a share of the
        /// diagonal of the input. The cell is 1 / SolidifyResolution of the diagonal. Asked of the file as given: a step before the grid step can lose a piece too, eg a hole fill that runs through a corner. Where the file is open only surface
        /// that clearly bounds a solid counts (winding numbers above 3/4 and below 1/4 in magnitude beside it, so parts that are inside out count too). A piece that is 1 / SolidifyResolution of the diagonal long or deep sets Losses.OuterSurface, or Losses.OpenSurface if all such pieces
        /// lie on open sheets that only read like the wall of a solid because of a hole or turned triangles of a body near them. NaN if not measured
        /// </summary>
        public double LostSolidLength { get; private set; } = double.NaN;
        /// <summary> (tests, benchmarks) the largest distance of such a place from the result, as a share of the diagonal of the input </summary>
        internal double LostSolidDepth = double.NaN;

        // the mark for what any step lost
        void mark_lost_solid(DMesh3 given)
        {
            phase_timer.Restart();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            var places = new MeshRobustRepairLostSolid(given, diagonal / SolidifyResolution);
            if (diagonal > 0 && places.Look(Mesh, CancelF)) {
                double depth, length;
                var tree = new DMeshAABBTree3(Mesh, true);
                if (places.Largest(Mesh, tree, out depth, out length)) {
                    double depthOfSolid, lengthOfSolid;
                    bool leftOut = places.LeaveOutSheets(CancelF);
                    if (CancelF()) {
                        end_phase("lost_solid");
                        return;
                    }
                    if (leftOut == false)
                        ResultLosses |= Losses.OuterSurface;
                    else if (places.Largest(Mesh, tree, out depthOfSolid, out lengthOfSolid)) {
                        ResultLosses |= Losses.OuterSurface;
                        depth = depthOfSolid;
                        length = lengthOfSolid;
                    } else
                        ResultLosses |= Losses.OpenSurface;
                }
                LostSolidLength = length / diagonal;
                LostSolidDepth = depth / diagonal;
            }
            end_phase("lost_solid");
        }
    }

    // What a repair lost of the solids of a file: a corner that a hole fill cut off, or a piece that is not much thicker than a cell of the grid step and passes between its nodes. The surface of the file is sampled in steps of
    // Spacing; a sample counts if it bounds a solid (sure) and lies more than Far from the result and outside it. Surface inside the result is another matter (filled space, or parts that were joined). All lengths are shares of the cell
    internal sealed class MeshRobustRepairLostSolid
    {
        internal const double Far = 0.25, Spacing = 0.25, MarkDepth = 1, MarkLength = 1;
        // (a long thin triangle has one row of samples; this is only for one that is huge beside the cell)
        const int maxRow = 2000, batch = 4096;

        // surface bounds a solid if the winding number is above this on one side in magnitude, and not above 1 - sure on the other: an open sheet alone has 1/2 and -1/2
        const double sure = 0.75;

        /// <summary> the samples that count </summary>
        public readonly List<Vector3d> Points = new List<Vector3d>();
        readonly List<int> ofTriangle = new List<int>();

        readonly DMesh3 file;
        readonly DMeshAABBTree3 tree;
        readonly double cell;
        // (LeaveOutSheets) the Points left out
        bool[] onSheet;
        const sbyte notAsked = 0, noBound = 1, bound = 2;

        public MeshRobustRepairLostSolid(DMesh3 file, double cell)
        {
            this.file = file;
            this.cell = cell;
            tree = new DMeshAABBTree3(file, true);
            tree.FastWindingNumber(Vector3d.Zero);      // (its caches, before the parallel queries)
        }

        /// <summary> once for each instance. false if cancelled </summary>
        public bool Look(DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            var ids = new List<int>(file.TriangleIndices());
            var found = new List<Vector3d>[ids.Count];
            var made = new DMeshAABBTree3(result, true);
            made.FastWindingNumber(Vector3d.Zero);
            if (for_each(ids.Count, i => { found[i] = look_at(ids[i], made); }, cancelF, parallel) == false)
                return false;
            for (int i = 0; i < ids.Count; ++i) {
                if (found[i] == null)
                    continue;
                Points.AddRange(found[i]);
                foreach (Vector3d _ in found[i])
                    ofTriangle.Add(ids[i]);
            }
            return cancelF() == false;
        }

        // false if cancelled
        static bool for_each(int count, Action<int> f, Func<bool> cancelF, bool parallel)
        {
            for (int first = 0; first < count; first += batch) {
                if (cancelF())
                    return false;
                int end = Math.Min(count, first + batch);
                if (parallel)
                    gParallel.ForEach(new Interval1i(first, end - 1), f);
                else
                    for (int i = first; i < end; ++i)
                        f(i);
            }
            return true;
        }

        struct Sample
        {
            public int At;
            public Vector3d X;
            public sbyte Is;
        }

        // the samples of a triangle that are far from the result and outside it, null if there are none
        List<Sample> far_samples(int t, DMeshAABBTree3 made)
        {
            Vector3d a = file.GetTriVertex(t, 0), b = file.GetTriVertex(t, 1), c = file.GetTriVertex(t, 2), normal = file.GetTriNormal(t);
            double ab = a.Distance(b), bc = b.Distance(c), ca = c.Distance(a), area = file.GetTriArea(t);
            if (!(area > 0) || !(normal.LengthSquared > 0.5))
                return null;
            // (a-b the longest edge: rows along it)
            if (bc >= ab && bc >= ca) {
                Vector3d first = a;
                a = b;
                b = c;
                c = first;
                ab = bc;
            } else if (ca >= ab) {
                Vector3d last = b;
                b = a;
                a = c;
                c = last;
                ab = ca;
            }
            double far = Far * cell, spacing = Spacing * cell;
            int rows = (int)Math.Min(maxRow, Math.Ceiling(2 * area / ab / spacing));
            // every second row backwards, so that samples that follow each other are neighbours
            int at = 0, near = DMesh3.InvalidID;
            List<Sample> away = null;
            // (the first row leaves out 1/2 / rows of the longest edge at its ends: many cells at the tip of a long thin spike. There a row close to the edge comes before it)
            for (int r = 0.5 * ab / rows > 2 * spacing ? -1 : 0; r < rows; ++r) {
                double v = r < 0 ? 0.5 * spacing / ab : (r + 0.5) / rows;
                Vector3d p = a + v * (c - a), along = (1 - v) * (b - a);
                int n = (int)Math.Min(maxRow, Math.Ceiling((1 - v) * ab / spacing));
                for (int k = 0; k < n; ++k, ++at) {
                    Vector3d x = p + ((r % 2 == 0 ? k : n - 1 - k) + 0.5) / n * along;
                    // (mostly the triangle near the sample before is near this one too)
                    if (near == DMesh3.InvalidID || !(MeshQueries.TriDistanceSqr(made.Mesh, near, x) < far * far))
                        near = made.FindNearestTriangle(x, far);
                    if (near != DMesh3.InvalidID)
                        continue;
                    if (made.FastWindingFor(x, 0.5) <= 0.5) {
                        (away = away ?? new List<Sample>()).Add(new Sample() { At = at, X = x });
                        continue;
                    }
                    // (inside the result: surface there does not count, and neither do the samples that follow until the surface of the result can be near again)
                    int inside = (int)Math.Min(n - 1 - k, Math.Max(0, Math.Floor((MeshQueries.NearestPointDistance(made.Mesh, made, x) - far) * n / along.Length)));
                    k += inside;
                    at += inside;
                }
            }
            return away;
        }

        // the samples of a triangle that count, null if there are none
        List<Vector3d> look_at(int t, DMeshAABBTree3 made)
        {
            List<Sample> far = far_samples(t, made);
            if (far == null)
                return null;
            Sample[] away = far.ToArray();
            Vector3d normal = file.GetTriNormal(t);
            Func<int, sbyte> ask = i => away[i].Is != notAsked ? away[i].Is : away[i].Is = beside_of(tree, away[i].X, normal);
            // Surface deep inside the solid is far from the result too, and winding numbers take most of the time: every fourth sample first, then those between where one of the two bounds a solid. (A piece between two of them
            // is shorter than a cell)
            for (int first = 0, last; first < away.Length; first = last) {
                last = first + 1;
                while (last < away.Length && last < first + 4 && away[last].At == away[last - 1].At + 1)
                    ++last;
                bool goesOn = last < away.Length && away[last].At == away[last - 1].At + 1;
                bool none = ask(first) == noBound && ask(goesOn ? last : last - 1) == noBound;
                for (int i = first + 1; i < last && none == false; ++i)
                    ask(i);
            }
            List<Vector3d> found = null;
            foreach (Sample s in away)
                if (s.Is == bound)
                    (found = found ?? new List<Vector3d>()).Add(s.X);
            return found;
        }

        // neighbours among the samples
        sealed class Group
        {
            public double Depth, Length;
        }

        List<Group> groups(DMesh3 result, DMeshAABBTree3 ofResult)
        {
            var cells = new Dictionary<Vector3i, List<int>>();
            var depth = new Dictionary<int, double>();
            var order = new List<Vector3i>();
            double wide = 2 * Spacing * cell;
            for (int i = 0; i < Points.Count; ++i) {
                if (onSheet != null && onSheet[i])
                    continue;
                Vector3d p = Points[i];
                double d = MeshQueries.NearestPointDistance(result, ofResult, p);
                depth[i] = d;
                var at = new Vector3i((int)Math.Floor(p.x / wide), (int)Math.Floor(p.y / wide), (int)Math.Floor(p.z / wide));
                List<int> here;
                if (cells.TryGetValue(at, out here) == false) {
                    cells[at] = here = new List<int>();
                    order.Add(at);
                }
                here.Add(i);
            }
            var all = new List<Group>();
            var next = new Stack<Vector3i>();
            var seen = new HashSet<Vector3i>();
            foreach (Vector3i start in order) {
                if (seen.Add(start) == false)
                    continue;
                var group = new Group();
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                next.Push(start);
                while (next.Count > 0) {
                    Vector3i u = next.Pop();
                    foreach (int i in cells[u]) {
                        group.Depth = Math.Max(group.Depth, depth[i]);
                        box.Contain(Points[i]);
                    }
                    for (int i = 0; i < 27; ++i) {
                        var v = new Vector3i(u.x + i % 3 - 1, u.y + i / 3 % 3 - 1, u.z + i / 9 - 1);
                        if (cells.ContainsKey(v) && seen.Add(v))
                            next.Push(v);
                    }
                }
                group.Length = box.DiagonalLength;
                all.Add(group);
            }
            return all;
        }

        /// <summary>
        /// of the samples: the largest distance from the result, and the diagonal of the largest group of neighbours (0 for a single sample). true if one of the two is large enough for a mark
        /// </summary>
        public bool Largest(DMesh3 result, DMeshAABBTree3 ofResult, out double depth, out double length)
        {
            depth = length = 0;
            bool large = false;
            foreach (Group g in groups(result, ofResult)) {
                depth = Math.Max(depth, g.Depth);
                length = Math.Max(length, g.Length);
                large |= g.Depth >= MarkDepth * cell || g.Length >= MarkLength * cell;
            }
            return large;
        }

        /// <summary>
        /// from now on Largest passes over the samples on open sheets. The winding number always differs by 1 between the two sides of a sheet; next to holes or turned triangles of a body beside it the two values can be those
        /// of a solid and of free space. So it is asked again of the sample's own part alone: triangles that meet at their edges (by position), and a part of whose border at least half lies next to others with those, eg the loose walls of a body.
        /// false if there are none, or cancelled
        /// </summary>
        public bool LeaveOutSheets(Func<bool> cancelF, bool parallel = true)
        {
            var ids = new List<int>(file.TriangleIndices());
            var part = new int[file.MaxTriangleID];
            for (int t = 0; t < part.Length; ++t)
                part[t] = t;
            int root(int t) { while (part[t] != t) t = part[t] = part[part[t]]; return t; }
            // (the first triangle at each edge, -1 - it once there is a second one)
            var at = new Dictionary<(Vector3d, Vector3d), int>();
            foreach (int t in ids)
                for (int k = 0; k < 3; ++k) {
                    (Vector3d, Vector3d) edge = edge_of(t, k);
                    int first;
                    if (at.TryGetValue(edge, out first) == false)
                        at[edge] = t;
                    else {
                        part[root(t)] = root(first < 0 ? -1 - first : first);
                        at[edge] = first < 0 ? first : -1 - first;
                    }
                }
            Func<int, bool> before = tree.TriangleFilterF;
            try {
                int own = -1, asked = 0;
                var edges = new int[part.Length];
                foreach (int t in ids)
                    edges[t] = root(t);
                var border = new double[part.Length];
                var beside = new double[part.Length];
                var next = new List<Index2i>();
                tree.TriangleFilterF = t => edges[t] != own;
                foreach (int t in ids)
                    for (int k = 0; k < 3; ++k) {
                        (Vector3d a, Vector3d b) = edge_of(t, k);
                        if (at[(a, b)] < 0)
                            continue;
                        if ((++asked & 255) == 0 && cancelF())
                            return false;
                        own = edges[t];
                        border[own] += a.Distance(b);
                        int near = tree.FindNearestTriangle(0.5 * (a + b), Far * cell);
                        if (near != DMesh3.InvalidID) {
                            beside[own] += a.Distance(b);
                            next.Add(new Index2i(own, near));
                        }
                    }
                foreach (Index2i n in next)
                    if (2 * beside[n.a] >= border[n.a])
                        part[root(n.a)] = root(n.b);
            } finally {
                tree.TriangleFilterF = before;
            }
            var partsAsked = new Dictionary<int, DMesh3>();
            for (int i = 0; i < Points.Count; ++i)
                partsAsked[root(ofTriangle[i])] = null;
            foreach (int t in ids) {
                int p = root(t);
                DMesh3 m;
                if (partsAsked.TryGetValue(p, out m) == false)
                    continue;
                if (m == null)
                    partsAsked[p] = m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(file.GetTriVertex(t, 0)), m.AppendVertex(file.GetTriVertex(t, 1)), m.AppendVertex(file.GetTriVertex(t, 2)));
            }
            var trees = new Dictionary<int, DMeshAABBTree3>();
            foreach (var p in partsAsked)
                if (p.Value.TriangleCount < ids.Count) {
                    trees[p.Key] = new DMeshAABBTree3(p.Value, true);
                    trees[p.Key].FastWindingNumber(Vector3d.Zero);
                }
            var of = new DMeshAABBTree3[Points.Count];
            for (int i = 0; i < of.Length; ++i)
                trees.TryGetValue(root(ofTriangle[i]), out of[i]);
            onSheet = new bool[Points.Count];
            if (for_each(of.Length, i => { onSheet[i] = of[i] != null && beside_of(of[i], Points[i], file.GetTriNormal(ofTriangle[i])) == noBound; }, cancelF, parallel) == false)
                return false;
            return Array.IndexOf(onSheet, true) >= 0;
        }

        // Does the surface at x bound a solid? The winding number is asked a little beside it, in magnitude: a body that is inside out is a solid too
        sbyte beside_of(DMeshAABBTree3 surface, Vector3d x, Vector3d normal)
        {
            double step = 0.01 * Far * cell;
            double behind = Math.Abs(surface.FastWindingFor(x - step * normal, sure, 1 - sure)), before = Math.Abs(surface.FastWindingFor(x + step * normal, sure, 1 - sure));
            return (behind > sure && !(before > 1 - sure)) || (before > sure && !(behind > 1 - sure)) ? bound : noBound;
        }

        // the ends of an edge, the smaller one first
        (Vector3d, Vector3d) edge_of(int t, int k)
        {
            Vector3d a = file.GetTriVertex(t, k) + Vector3d.Zero, b = file.GetTriVertex(t, (k + 1) % 3) + Vector3d.Zero;     // (+ 0: the hash of -0 is another one)
            return a.CompareTo(b) <= 0 ? (a, b) : (b, a);
        }
    }
}
