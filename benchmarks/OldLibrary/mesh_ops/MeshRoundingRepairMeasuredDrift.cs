// The measured drift of MeshRoundingRepair (#2641): the last stage of Apply, only where defects are left. Design and proof:
// docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 9. Prior art: the Hausdorff distance to the original mesh tracked through a
// simplification (Klein, Liebich, Strasser 1996, "Mesh reduction with error control"), see section 8 there; no code taken over.
using System;
using System.Collections.Generic;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        // for tests: no measured drift on this thread (the repairs made by the boolean, which a test cannot set)
        [ThreadStatic] internal static bool NoMeasuredDriftOnThisThread;
        /// <summary> (for tests) rounds of the measured-drift stage in which the records were replaced by measured ones </summary>
        internal int MeasuredDriftRounds;
        /// <summary> (for tests) parts of triangles measured by the stage in the last Apply </summary>
        internal long MeasuredDriftParts;
        /// <summary> (for tests) vertices and triangles the stage has passed over in the last Apply, per round once for all components </summary>
        internal long MeasuredDriftScanned;
        /// <summary> (for tests) the stage has ended for its own limits: its evaluations or pair tests, or the parts of a measurement, or it has left out a component with too many defects </summary>
        internal bool MeasuredDriftStopped;
        /// <summary> (for tests) the stage's own evaluations and pair tests are divided by this </summary>
        internal long MeasuredEffortDivisor = 1;
        /// <summary> (for tests) the parts of all measurements of a round </summary>
        internal long MeasuredPartsPerRound = MaxPartsPerRound;
        // the components (componentOf) that remove_tiny_components has taken a part of: their surface at the start is not the one to
        // measure against any more, so they are left out
        readonly HashSet<int> removedFrom = new HashSet<int>();

        // the rounds of the stage; it ends earlier when a round leaves as many defects as it found
        const int MaxMeasuredRounds = 4;
        // more triangles with a defect than this in one component are not the case of a few needles whose neighbourhood has used up its bound: the
        // component is not measured (the cost grows with the number of places)
        const int MaxMeasuredDefects = 64;
        // the records of the triangles at the vertices within this many bounds of a corner of a defect are measured again
        const double MeasuredReach = 4;
        /// <summary> (internal, for tests) a part is not split any more once its distance is at most this fraction of the bound (or close to the
        /// largest distance found at a corner, NearSurface.Distance) </summary>
        internal double MeasuredTarget = 1.0 / 4;
        // the parts one triangle is split into at most, and the parts of one round: what is left unsplit keeps its larger bound
        const int MaxPartsPerTriangle = 4096, MaxPartsPerRound = 1 << 16;

        // The carried bounds add up displacements: a vertex that slides along a flat crease uses up the bound although the surface
        // has not moved, and at a needle in a corner nothing is left for the contraction that would remove it. Where defects are
        // left, the distance between the surface now and the surface at the start is measured around them, in both directions, the
        // records there are replaced by the measured ones (measure_drift), and the passes and searches run again. The bound itself is
        // the same. A result without a defect before this stage is the same with it, bit for bit
        void measured_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a repair at its effort limit is over: no records would help it)
            if (EvaluationLimitReached)
                return;
            long evaluationsBefore = maxEvaluations, pairsBefore = pairBudget;
            for (int round = 0; round < MaxMeasuredRounds && (bad.Count > 0 || pairs.Count > 0); ++round) {
                // (a round that ended at its limit and left fewer defects is followed by the next one with a budget of its own, #2764: among dozens of
                // defects the few that a round cannot repair used up the evaluations of all)
                MeasuredDriftStopped |= EvaluationLimitReached;
                EvaluationLimitReached = StoppedByPairTests = false;
                int defects = bad.Count + pairs.Count;
                if (measure_drift(bad, pairs) == false)
                    break;
                MeasuredDriftRounds++;
                // (a budget of its own, for the defects that are left)
                maxEvaluations = evaluations + (10000 + (long)MaxEvaluationsPerDefect * defects) / MeasuredEffortDivisor;
                pairBudget = pairTests + part_pair_budget(pairs, bad) / 4 / MeasuredEffortDivisor;
                repair_passes(ref pairs, ref bad);
                for (int k = 0; k < MaxSearchRounds && (bad.Count > 0 || pairs.Count > 0) && stopped == false && position_search(bad, pairs) > 0; ++k) {
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                if (JointSearch && NoJointSearchOnThisThread == false && bad.Count > 0 && stopped == false)
                    joint_stage(ref pairs, ref bad);
                if (bad.Count + pairs.Count >= defects)
                    break;
            }
            // (its limit is not the repair's: the edits before it ended by themselves, and what EvaluationLimitReached says is said of them)
            maxEvaluations = evaluationsBefore;
            pairBudget = pairsBefore;
            MeasuredDriftStopped |= EvaluationLimitReached;
            EvaluationLimitReached = StoppedByPairTests = false;
        }

        // replaces the records around the defects by measured ones, component by component; true if any was replaced
        bool measure_drift(List<int> bad, List<Index2i> pairs)
        {
            if (snapshotTaken == false)
                return false;       // (nothing was edited: every record is already exact)
            var corners = new SortedDictionary<int, List<int>>();
            var defects = new HashSet<int>();
            var count = new Dictionary<int, int>();
            void add(int t)
            {
                if (Mesh.IsTriangle(t) == false || defects.Add(t) == false)
                    return;
                Index3i tv = Mesh.GetTriangle(t);
                int comp = componentOf[tv.a];
                if (corners.TryGetValue(comp, out List<int> list) == false) {
                    corners[comp] = list = new List<int>();
                    count[comp] = 0;
                }
                count[comp]++;
                list.Add(tv.a); list.Add(tv.b); list.Add(tv.c);
            }
            foreach (int t in bad)
                add(t);
            foreach (Index2i p in pairs) {
                add(p.a); add(p.b);
            }
            // (one pass over the mesh for all components: a pass each would cost the number of components times the mesh)
            var surfaces = new Dictionary<int, Surface>();
            foreach (KeyValuePair<int, int> c in count)
                if (c.Value > MaxMeasuredDefects)
                    MeasuredDriftStopped = true;
                else if (removedFrom.Contains(c.Key) == false)
                    surfaces[c.Key] = new Surface();
            if (surfaces.Count == 0)
                return false;
            foreach (int v in Mesh.VertexIndices()) {
                MeasuredDriftScanned++;
                if (surfaces.TryGetValue(componentOf[v], out Surface s))
                    s.Vertices.Add(v);
            }
            foreach (int t in Mesh.TriangleIndices()) {
                MeasuredDriftScanned++;
                if (surfaces.TryGetValue(componentOf[Mesh.GetTriangle(t).a], out Surface s))
                    s.Now.Add(t);
            }
            for (int t = 0; 3 * t < snapTriangles.Length; ++t) {
                MeasuredDriftScanned++;
                if (snapTriangles[3 * t] >= 0 && surfaces.TryGetValue(componentOf[snapTriangles[3 * t]], out Surface s))
                    s.Start.Add(t);
            }
            bool any = false;
            long parts = MeasuredPartsPerRound;
            foreach (KeyValuePair<int, List<int>> c in corners)
                if (surfaces.TryGetValue(c.Key, out Surface s))
                    any |= measure_component(c.Key, s, c.Value, ref parts);
            MeasuredDriftParts += MeasuredPartsPerRound - parts;
            return any;
        }

        // the vertices and triangles of one component now, and its triangles at the start (ids of the snapshot)
        sealed class Surface
        {
            public readonly List<int> Vertices = new List<int>(), Now = new List<int>(), Start = new List<int>();
        }

        // The records of the triangles R and ghosts G near the defects (corners: their vertices) of component comp are replaced. With S0
        // the surface at the start (the snapshot) and S the surface now, both of this component:
        // (1) every triangle t of R gets its corners now as anchors, and carries c(t) >= the largest distance of a point of t from S0;
        // (2) the points of S0 that only a replaced record vouched for lie within that record's carried bound of its anchors'
        //     triangle, so in the box around it: each part of S0 that meets such a box is measured against S, and the triangle of S
        //     it is close to carries at least that distance (a triangle outside R: with its corners now as anchors and at least its
        //     own bound, which vouches for all that its old record did).
        // So both halves of the invariant of the class comment hold with the new records, and G is no longer needed. False, with nothing
        // changed, if a measured distance is not within the bound (the parts ran out before it was measured finely enough)
        bool measure_component(int comp, Surface surface, List<int> corners, ref long parts)
        {
            double bound = maxLengthC[comp];
            if (!(bound > 0) || double.IsInfinity(bound))
                return false;
            double target = MeasuredTarget * bound;
            var region = new List<int>();
            var inRegion = new HashSet<int>();
            var ghosts = new List<Ghost>();
            var inGhosts = new HashSet<Ghost>();
            double reach2 = MeasuredReach * bound * MeasuredReach * bound;
            foreach (int v in surface.Vertices) {
                Vector3d p = Mesh.GetVertex(v);
                bool near = false;
                for (int i = 0; i < corners.Count && near == false; ++i)
                    near = corners[i] == v || p.DistanceSquared(Mesh.GetVertex(corners[i])) <= reach2;
                if (near == false)
                    continue;
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (inRegion.Add(t))
                        region.Add(t);
                if (ghostsAt.TryGetValue(v, out List<Ghost> list))
                    foreach (Ghost g in list)
                        if (g.lost == false && inGhosts.Add(g))
                            ghosts.Add(g);
            }
            // the replaced records: what they vouched for (lost), and where the other surface can be close to it (around)
            var lost = new NearList();
            var around = new NearList();
            var measure = new List<int>();
            var bounds = new List<double>();
            foreach (int t in region) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                double old = triangle_bound(t, a, b, c);
                if (old == 0)
                    continue;       // (its corners were never moved, or it is a retriangulation in one plane: the record is exact)
                measure.Add(t);
                bounds.Add(old);
                lost.Add(refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2], refCarry[t]);
                around.Add(refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2], refCarry[t] + bound);
                around.Add(a, b, c, bound);
            }
            foreach (Ghost g in ghosts) {
                lost.Add(g.a0, g.a1, g.a2, g.carry);
                around.Add(g.a0, g.a1, g.a2, g.carry + bound);
            }
            if (lost.Count == 0)
                return false;
            var start = new NearSurface();
            foreach (int t in surface.Start)
                start.AddIfNear(around, t, snap_position(snapTriangles[3 * t]), snap_position(snapTriangles[3 * t + 1]), snap_position(snapTriangles[3 * t + 2]));
            var now = new NearSurface();
            foreach (int t in surface.Now) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                now.AddIfNear(around, t, a, b, c);
            }
            if (start.Count == 0 || now.Count == 0)
                return false;
            start.Build();
            now.Build();
            var carry = new SortedDictionary<int, double>();
            // (1): the measured distance, or the old bound where that is smaller (it is one too)
            for (int i = 0; i < measure.Count; ++i) {
                triangle_corners(measure[i], out Vector3d a, out Vector3d b, out Vector3d c);
                carry[measure[i]] = bounds[i] <= target ? bounds[i] : Math.Min(bounds[i], start.Distance(a, b, c, target, bound, null, null, ref parts));
            }
            // (2)
            var close = new Dictionary<int, double>();
            bool within = true;
            for (int i = 0; i < start.Count && within; ++i) {
                start.Corners(i, out Vector3d a, out Vector3d b, out Vector3d c);
                NearPart lostHere = lost.Near(a, b, c);
                if (lostHere.Any)
                    within = now.Distance(a, b, c, target, bound, lostHere, close, ref parts) <= bound;
            }
            MeasuredDriftStopped |= start.Stopped || now.Stopped;
            if (within == false)
                return false;
            foreach (KeyValuePair<int, double> e in close) {
                if (carry.TryGetValue(e.Key, out double own) == false) {
                    triangle_corners(e.Key, out Vector3d a, out Vector3d b, out Vector3d c);
                    own = triangle_bound(e.Key, a, b, c);
                }
                carry[e.Key] = Math.Max(own, e.Value);
            }
            foreach (KeyValuePair<int, double> e in carry)
                if (!(e.Value <= bound))
                    return false;
            foreach (KeyValuePair<int, double> e in carry) {
                set_reference(e.Key, e.Value);
                MaxDrift = Math.Max(MaxDrift, e.Value);
            }
            foreach (Ghost g in ghosts) {
                g.lost = true;
                ghost_unlist(g);
                GhostsLost++;
            }
            return true;
        }

        // for tests (Script): the records of the whole neighbourhood of v replaced by measured ones
        bool measure_at(int v)
        {
            return Mesh.IsVertex(v) && measure_drift(new List<int>(Mesh.VtxTrianglesItr(v)).GetRange(0, 1), new List<Index2i>());
        }

        // for tests: the largest bound of a triangle or ghost now, from the records of the last Apply (MaxDrift is the largest one it ever had)
        internal double LargestBound()
        {
            double most = 0;
            foreach (var record in Records())
                most = Math.Max(most, record.bound);
            return most;
        }

        // for tests: the records now, per triangle and ghost the anchors, the carried bound and the bound
        internal List<(Vector3d a, Vector3d b, Vector3d c, double carry, double bound)> Records()
        {
            var list = new List<(Vector3d, Vector3d, Vector3d, double, double)>();
            foreach (int t in Mesh.TriangleIndices()) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                list.Add((refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2], refCarry[t], triangle_bound(t, a, b, c)));
            }
            foreach (KeyValuePair<int, List<Ghost>> e in ghostsAt)
                foreach (Ghost g in e.Value)
                    list.Add((g.a0, g.a1, g.a2, g.carry, ghost_bound(g, -1, -1, Vector3d.Zero)));
            return list;
        }

        void triangle_corners(int t, out Vector3d a, out Vector3d b, out Vector3d c)
        {
            Index3i tv = Mesh.GetTriangle(t);
            a = Mesh.GetVertex(tv.a); b = Mesh.GetVertex(tv.b); c = Mesh.GetVertex(tv.c);
        }

        Vector3d snap_position(int v)
        {
            return new Vector3d(snapPositions[3 * v], snapPositions[3 * v + 1], snapPositions[3 * v + 2]);
        }

        // Triangles with a radius each, and whether another triangle can have a point within the radius of one of them. False is a proof (a gap wider than the
        // radius along an axis of the coordinates or of one of the two triangles), true is not. The boxes alone say nothing about long thin triangles that
        // lie askew to the axes: at a turned part each of them met nearly the whole surface, and the parts of the measurement ran out (#2764)
        internal sealed class NearList
        {
            readonly List<AxisAlignedBox3d> boxes = new List<AxisAlignedBox3d>();
            readonly List<Vector3d> corners = new List<Vector3d>();
            readonly List<double> radii = new List<double>();
            // per triangle its axes, with its interval on each widened by the radius (TriangleSeparatingAxes)
            readonly List<double[]> axes = new List<double[]>();
            // the boxes in a tree, built at the first question after an Add: a list of thousands was scanned for every triangle of the surface (#3697)
            TriangleBoxTree tree;

            public int Count { get { return boxes.Count; } }

            // (the radius is wider by the rounding of the distances: 2^-48 of the largest coordinate)
            public void Add(Vector3d a, Vector3d b, Vector3d c, double radius)
            {
                radius += 3.5527136788005009e-15 * (Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)) + radius);
                var box = new AxisAlignedBox3d(a);
                box.Contain(b); box.Contain(c);
                box.Expand(radius);
                var data = new double[TriangleSeparatingAxes.Stride];
                axes_of(a, b, c, data);
                for (int k = 0; k < 4; ++k) {
                    double wide = widened(data, k, radius);
                    data[12 + 2 * k] = below(data[12 + 2 * k], wide);
                    data[13 + 2 * k] = -below(-data[13 + 2 * k], wide);
                }
                boxes.Add(box);
                corners.Add(a); corners.Add(b); corners.Add(c);
                radii.Add(radius);
                axes.Add(data);
                tree = null;
            }

            // the radius along axis k of data (no unit vector), rounded up
            static double widened(double[] data, int k, double radius)
            {
                double x = data[3 * k], y = data[3 * k + 1], z = data[3 * k + 2];
                return radius * Math.Sqrt(x * x + y * y + z * z) * (1 + 1e-14);
            }

            // lo - wide, rounded down
            static double below(double lo, double wide) { return lo - wide - 1e-15 * (Math.Abs(lo) + wide); }

            // the axes of (a, b, c) into data. For a needle whose normal is only rounding: along it and square to it
            static void axes_of(Vector3d a, Vector3d b, Vector3d c, double[] data)
            {
                TriangleSeparatingAxes.Compute(a, b, c, data, 0);
                Vector3d ab = b - a, bc = c - b, ca = a - c;
                double l0 = ab.LengthSquared, l1 = bc.LengthSquared, l2 = ca.LengthSquared, most = Math.Max(l0, Math.Max(l1, l2));
                if (new Vector3d(data[0], data[1], data[2]).Length > 1e-6 * most || most == 0)
                    return;
                Vector3d d = (l0 == most ? ab : l1 == most ? bc : ca) / Math.Sqrt(most);
                double x = Math.Abs(d.x), y = Math.Abs(d.y), z = Math.Abs(d.z);
                Vector3d u = d.Cross(x <= y && x <= z ? Vector3d.AxisX : y <= z ? Vector3d.AxisY : Vector3d.AxisZ), w = d.Cross(u);
                for (int k = 0; k < 3; ++k) {
                    Vector3d axis = k == 0 ? d : k == 1 ? u : w;
                    data[3 * k] = axis.x; data[3 * k + 1] = axis.y; data[3 * k + 2] = axis.z;
                    TriangleSeparatingAxes.SetOwnInterval(data, 0, k, a, b, c);
                }
            }

            // can (a, b, c) have a point within the radius of one of the triangles
            public bool Meets(Vector3d a, Vector3d b, Vector3d c) { return ask(a, b, c, false, null, 0); }

            // the same by the axes of the listed triangles alone. A triangle within r of a point that Meets with radius R always meets so with radius R + r: which
            // triangles are taken as the surface around the listed ones (with the other axes a point could be taken as near and the surface at it as far)
            public bool MeetsWide(Vector3d a, Vector3d b, Vector3d c) { return ask(a, b, c, true, null, 0); }

            // the triangles that (a, b, c) can have a point within the radius of: all that its parts can meet. Valid until the next Near of this list
            public NearPart Near(Vector3d a, Vector3d b, Vector3d c)
            {
                var part = new NearPart(this, ++parts, a, b, c);
                axes_of(a, b, c, part.Axes);
                if (known.Length < boxes.Count)
                    known = new int[boxes.Count];
                part.Any = Meets(a, b, c);
                return part;
            }
            // per triangle the last part that was compared with it, negative where it is apart
            int[] known = new int[0];
            int parts;

            // the question at hand: (qa, qb, qc) with its axes in own and its intervals there widened by more
            Vector3d qa, qb, qc;
            readonly double[] own = new double[TriangleSeparatingAxes.Stride];
            static readonly double[] NoAxes = new double[TriangleSeparatingAxes.Stride];
            bool wide, found;
            double more;
            NearPart part;
            Func<int, bool> visit;

            // is there a triangle that (a, b, c), wider by more, can be near; of: only those that this part can be near
            internal bool ask(Vector3d a, Vector3d b, Vector3d c, bool wide, NearPart of, double more)
            {
                if (boxes.Count == 0)
                    return false;
                if (tree == null) {
                    tree = new TriangleBoxTree(new List<AxisAlignedBox3d>(boxes));
                    visit = goes_on;
                }
                var box = new AxisAlignedBox3d(a);
                box.Contain(b); box.Contain(c);
                if (more > 0) {
                    more += 3.5527136788005009e-15 * (Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)) + more);
                    box.Expand(more);
                }
                if (wide == false) {
                    axes_of(a, b, c, own);
                    if (more > 0)
                        for (int k = 0; k < 4; ++k) {
                            double w = widened(own, k, more);
                            own[12 + 2 * k] = below(own[12 + 2 * k], w);
                            own[13 + 2 * k] = -below(-own[13 + 2 * k], w);
                        }
                }
                qa = a; qb = b; qc = c;
                this.wide = wide; this.more = more; part = of;
                found = false;
                tree.QueryAgainstAxes(box, wide ? NoAxes : own, 0, visit);
                return found;
            }

            // triangle i, whose box overlaps the one of the question: false where the question is answered
            bool goes_on(int i)
            {
                if (more > 0 ? apart_along_listed(i) : TriangleSeparatingAxes.Apart(axes[i], 0, qa, qb, qc))
                    return true;
                if (part != null && of_part(i) == false)
                    return true;
                if (wide == false && apart_along(own, i))
                    return true;
                found = true;
                return false;
            }

            bool of_part(int i)
            {
                if (Math.Abs(known[i]) != part.Id) {
                    var box = new AxisAlignedBox3d(part.A);
                    box.Contain(part.B); box.Contain(part.C);
                    bool near = boxes[i].Intersects(box) && TriangleSeparatingAxes.Apart(axes[i], 0, part.A, part.B, part.C) == false && apart_along(part.Axes, i) == false;
                    known[i] = near ? part.Id : -part.Id;
                }
                return known[i] > 0;
            }

            // Apart along the axes of triangle i, with the question wider by more
            bool apart_along_listed(int i)
            {
                double[] data = axes[i];
                for (int k = 0; k < 4; ++k) {
                    double lo, hi, w = widened(data, k, more);
                    TriangleSeparatingAxes.Interval(data[3 * k], data[3 * k + 1], data[3 * k + 2], qa, qb, qc, out lo, out hi);
                    if (below(lo, w) > data[13 + 2 * k] || data[12 + 2 * k] > -below(-hi, w))
                        return true;
                }
                return false;
            }

            bool apart_along(double[] own, int i)
            {
                for (int k = 0; k < 4; ++k) {
                    double lo, hi, wide = widened(own, k, radii[i]);
                    TriangleSeparatingAxes.Interval(own[3 * k], own[3 * k + 1], own[3 * k + 2], corners[3 * i], corners[3 * i + 1], corners[3 * i + 2], out lo, out hi);
                    if (below(lo, wide) > own[13 + 2 * k] || own[12 + 2 * k] > -below(-hi, wide))
                        return true;
                }
                return false;
            }
        }

        // the triangles of a list that one triangle can be near (NearList.Near)
        internal sealed class NearPart
        {
            readonly NearList list;
            internal readonly int Id;
            internal readonly Vector3d A, B, C;
            internal readonly double[] Axes = new double[TriangleSeparatingAxes.Stride];
            // are there any
            public bool Any;
            // all radii are larger by this (a needle measured as its longest side)
            public double Wider;

            internal NearPart(NearList list, int id, Vector3d a, Vector3d b, Vector3d c)
            {
                this.list = list;
                Id = id;
                A = a; B = b; C = c;
            }

            // can (a, b, c), a part of the triangle, have a point within the radius of one of them
            public bool Meets(Vector3d a, Vector3d b, Vector3d c) { return list.ask(a, b, c, false, this, Wider); }
        }

        // the triangles of a surface near the defects, and an upper bound of the distance of every point of a triangle from them
        internal sealed class NearSurface
        {
            readonly List<int> ids = new List<int>();
            readonly List<Vector3d> points = new List<Vector3d>();
            DMeshAABBTree3 tree;
            // the parts of the triangle being measured: a binary heap, the largest distance first (the part made first on a tie)
            readonly List<Part> heap = new List<Part>();

            struct Part
            {
                public Vector3d A, B, C;
                public double Far;
                public int Near, Mid, Made, Depth;
            }

            public int Count { get { return ids.Count; } }
            // the parts (of a triangle or of the round) ran out before the bound was close enough
            public bool Stopped;

            public void AddIfNear(NearList around, int id, Vector3d a, Vector3d b, Vector3d c)
            {
                if (around.MeetsWide(a, b, c) == false)
                    return;
                ids.Add(id);
                points.Add(a); points.Add(b); points.Add(c);
            }

            public void Corners(int i, out Vector3d a, out Vector3d b, out Vector3d c)
            {
                a = points[3 * i]; b = points[3 * i + 1]; c = points[3 * i + 2];
            }

            public void Build()
            {
                // (every triangle with its own three vertices: the surface may be no manifold here, and only distances are asked for)
                var mesh = new DMesh3(false);
                for (int i = 0; i < ids.Count; ++i)
                    mesh.AppendTriangle(mesh.AppendVertex(points[3 * i]), mesh.AppendVertex(points[3 * i + 1]), mesh.AppendVertex(points[3 * i + 2]));
                tree = new DMeshAABBTree3(mesh, true);
            }

            // The distance from a convex set is a convex function, so over a triangle it is largest at a corner: the largest distance of
            // the corners of a part from one triangle of the surface bounds the distance of all its points. The part with the largest
            // bound is split until it is at most target, or close to the largest distance found at a corner (no split gets below that: it is
            // the distance itself; close: a quarter of the way to its double or to limit), or the parts run out. So the largest bound left is
            // an upper bound at any time. only: parts whose box meets none of these boxes are left out (distance 0). close: per
            // triangle of the surface (by id) the largest distance of a part that it is the near triangle of
            public double Distance(Vector3d a, Vector3d b, Vector3d c, double target, double limit, NearPart only, Dictionary<int, double> close, ref long parts)
            {
                heap.Clear();
                int made = 0;
                double least = 0;
                needle = as_segment(ref a, ref b, ref c, target);
                // (a point of the needle can be nearer to a listed triangle than its longest edge, by the height)
                if (only != null)
                    only.Wider = needle;
                push(a, b, c, only, 0, ref made, ref least);
                double enough = target;
                for (; ; ) {
                    if (least < limit)
                        enough = Math.Max(target, least + 0.25 * Math.Min(least, limit - least));
                    if (heap[0].Far <= enough || least >= limit)
                        break;
                    if (made >= MaxPartsPerTriangle || parts <= 0) {
                        Stopped = true;
                        break;
                    }
                    Part p = pop();
                    if (cut_along(ref p, enough, out Vector3d tip, out Vector3d u, out Vector3d v, out Vector3d x, out Vector3d y)) {
                        push(tip, x, y, only, p.Depth + 1, ref made, ref least); push(x, u, v, only, p.Depth + 1, ref made, ref least);
                        if (p.B != p.C)
                            push(x, v, y, only, p.Depth + 1, ref made, ref least);
                        parts -= 3;
                        continue;
                    }
                    split_edge(ref p, enough, out int k, out Vector3d m);
                    if (p.B == p.C) {
                        push(p.A, m, m, only, p.Depth + 1, ref made, ref least); push(m, p.B, p.B, only, p.Depth + 1, ref made, ref least);
                    } else if (k == 0) {
                        push(p.A, m, p.C, only, p.Depth + 1, ref made, ref least); push(m, p.B, p.C, only, p.Depth + 1, ref made, ref least);
                    } else if (k == 1) {
                        push(p.A, p.B, m, only, p.Depth + 1, ref made, ref least); push(p.A, m, p.C, only, p.Depth + 1, ref made, ref least);
                    } else {
                        push(p.A, p.B, m, only, p.Depth + 1, ref made, ref least); push(m, p.B, p.C, only, p.Depth + 1, ref made, ref least);
                    }
                    parts -= 2;
                }
                if (close != null)
                    foreach (Part p in heap)
                        if (p.Near >= 0) {
                            close.TryGetValue(ids[p.Near], out double far);
                            close[ids[p.Near]] = Math.Max(far, p.Far);
                        }
                return heap[0].Far;
            }

            // A needle lower than 2^-20 of the target is measured as its longest edge (b = c), and its height is added to every distance (needle): each of its
            // points is within the height of that edge. Split as a triangle, both parts of a needle still reach over each other, and the parts ran out (#2764)
            double needle;
            static double as_segment(ref Vector3d a, ref Vector3d b, ref Vector3d c, double target)
            {
                double ab = a.Distance(b), bc = b.Distance(c), ca = c.Distance(a), most = Math.Max(ab, Math.Max(bc, ca));
                if (!(most > 0) || b == c)
                    return 0;
                double height = (b - a).Cross(c - a).Length / most * (1 + 1e-14) + 1e-15 * Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs));
                if (!(height <= target / (1 << 20)))
                    return 0;
                if (most == bc)
                    a = b;
                else if (most == ab)
                    c = b;
                b = c;
                return height;
            }

            // The part cut along the side of the triangle at its middle that a corner is farthest beyond (more than half of target): the piece on the near side
            // is over that triangle after at most three such cuts, so a part is cut into about as many pieces as it overlaps triangles, also where these are
            // long and thin and none of its corners is near them (the splits below went down to the width of the triangles there, and the parts ran out, #2764).
            // tip: the corner alone on its side, u and v the others (in the order of the part), x on tip-u, y on tip-v. False: no corner is beyond a side
            bool cut_along(ref Part p, double target, out Vector3d tip, out Vector3d u, out Vector3d v, out Vector3d x, out Vector3d y)
            {
                tip = p.A; u = p.B; v = p.C; x = y = p.A;
                if (p.Mid < 0)
                    return false;
                Vector3d a = points[3 * p.Mid], b = points[3 * p.Mid + 1], c = points[3 * p.Mid + 2];
                Vector3d n = (b - a).Cross(c - a);
                double most = 0.5 * target, da = 0, db = 0, dc = 0;
                for (int e = 0; e < 3; ++e) {
                    Vector3d from = e == 0 ? a : e == 1 ? b : c, side = (e == 0 ? b : e == 1 ? c : a) - from, beyond = side.Cross(n);
                    double length = beyond.Length;
                    if (!(length > 0))
                        return false;
                    beyond /= length;
                    double pa = beyond.Dot(p.A - from), pb = beyond.Dot(p.B - from), pc = beyond.Dot(p.C - from), far = Math.Max(pa, Math.Max(pb, pc));
                    // (with the middle on the near side: else the part is not over the triangle there)
                    if (far > most && pa + pb + pc <= 0) {
                        most = far;
                        da = pa; db = pb; dc = pc;
                    }
                }
                if (da == 0 && db == 0 && dc == 0)
                    return false;
                if (da > 0 == dc > 0) {
                    tip = p.B; u = p.C; v = p.A;
                    double d = da; da = db; db = dc; dc = d;
                } else if (da > 0 == db > 0) {
                    tip = p.C; u = p.A; v = p.B;
                    double d = da; da = dc; dc = db; db = d;
                }
                x = tip + (da / (da - db)) * (u - tip);
                y = tip + (da / (da - dc)) * (v - tip);
                return true;
            }

            // Where a part is split: on edge k (AB, BC, CA) at m. Where one end of an edge is within target of the near triangle and the
            // other is not, at the last point found within it (the distance is convex along the edge: a bisection), so that a part that
            // overlaps several triangles is cut along their sides, not down to the size of target; else, and at every third depth (so that every part gets small), in the middle of the longest edge
            void split_edge(ref Part p, double target, out int k, out Vector3d m)
            {
                double ab = p.A.DistanceSquared(p.B), bc = p.B.DistanceSquared(p.C), ca = p.C.DistanceSquared(p.A);
                k = (ab >= bc && ab >= ca) ? 0 : (bc >= ca) ? 1 : 2;
                m = 0.5 * (k == 0 ? p.A + p.B : k == 1 ? p.B + p.C : p.C + p.A);
                if (p.Near < 0 || p.Depth % 3 == 2)
                    return;
                double da = distance(p.Near, p.A), db = distance(p.Near, p.B), dc = distance(p.Near, p.C);
                double best = 0;
                for (int e = 0; e < 3; ++e) {
                    Vector3d u = e == 0 ? p.A : e == 1 ? p.B : p.C, v = e == 0 ? p.B : e == 1 ? p.C : p.A;
                    double du = e == 0 ? da : e == 1 ? db : dc, dv = e == 0 ? db : e == 1 ? dc : da;
                    if (du <= target == dv <= target)
                        continue;
                    if (du > target) {
                        Vector3d w = u; u = v; v = w;
                    }
                    double lo = 0, hi = 1;
                    for (int i = 0; i < 12; ++i) {
                        double h = 0.5 * (lo + hi);
                        if (distance(p.Near, u + h * (v - u)) <= target) lo = h; else hi = h;
                    }
                    // (the edge with the longest piece within target; a piece below 1/16 of the edge does not get on)
                    double piece = lo * u.Distance(v);
                    if (lo >= 1.0 / 16 && piece > best) {
                        best = piece;
                        k = e;
                        m = u + lo * (v - u);
                    }
                }
            }

            void push(Vector3d a, Vector3d b, Vector3d c, NearPart only, int depth, ref int made, ref double least)
            {
                var part = new Part { A = a, B = b, C = c, Far = 0, Near = -1, Mid = -1, Made = made++, Depth = depth };
                if (only == null || only.Meets(a, b, c)) {
                    part.Far = double.PositiveInfinity;
                    for (int k = 0; k < 4; ++k) {
                        // (a choice only: any triangle of the surface gives a bound)
                        int t = tree.FindNearestTriangle(k == 0 ? (a + b + c) / 3 : k == 1 ? a : k == 2 ? b : c);
                        if (t < 0)
                            continue;
                        if (k == 0)
                            part.Mid = t;
                        if (k > 0) {
                            // (a corner in none of the boxes says nothing: the surface near it may not be in the tree)
                            Vector3d p = k == 1 ? a : k == 2 ? b : c;
                            if (only == null || only.Meets(p, p, p))
                                least = Math.Max(least, distance(t, p));
                        }
                        if (t == part.Near)
                            continue;
                        double da = distance(t, a), db = distance(t, b), dc = distance(t, c), far = Math.Max(da, Math.Max(db, dc)) + needle;
                        if (far < part.Far) {
                            part.Far = far;
                            part.Near = t;
                        }
                    }
                }
                heap.Add(part);
                for (int i = heap.Count - 1; i > 0 && before(heap[i], heap[(i - 1) / 2]); i = (i - 1) / 2)
                    swap(i, (i - 1) / 2);
            }

            Part pop()
            {
                Part top = heap[0];
                heap[0] = heap[heap.Count - 1];
                heap.RemoveAt(heap.Count - 1);
                for (int i = 0; ; ) {
                    int k = 2 * i + 1;
                    if (k >= heap.Count)
                        break;
                    if (k + 1 < heap.Count && before(heap[k + 1], heap[k]))
                        ++k;
                    if (before(heap[k], heap[i]) == false)
                        break;
                    swap(i, k);
                    i = k;
                }
                return top;
            }

            static bool before(Part x, Part y)
            {
                return x.Far > y.Far || (x.Far == y.Far && x.Made < y.Made);
            }

            void swap(int i, int k)
            {
                Part p = heap[i]; heap[i] = heap[k]; heap[k] = p;
            }

            // the distance of p from a point of triangle t (its nearest point as the distance query gives it, with its barycentric
            // coordinates put into the triangle), so never below the distance from the triangle but for the rounding of a few operations;
            // infinite if it is not a number
            double distance(int t, Vector3d p)
            {
                Vector3d a = points[3 * t], b = points[3 * t + 1], c = points[3 * t + 2];
                var query = new DistPoint3Triangle3(p, new Triangle3d(a, b, c));
                query.GetSquared();
                double u = MathUtil.Clamp(query.TriangleBaryCoords.y, 0, 1), v = MathUtil.Clamp(query.TriangleBaryCoords.z, 0, 1 - u);
                double d = p.Distance(a + u * (b - a) + v * (c - a));
                return d >= 0 ? d : double.PositiveInfinity;
            }
        }
    }
}
