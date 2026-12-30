// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeComposite: this file holds the composite's build (catch points, the partner of a mixed run, split terrain triangles). Further parts of this class are in the TerrainSlopeComposite*.cs files beside it:
//   TerrainSlopeComposite.Bounds.cs: exact 2D helpers, the surface index and the bound of the height deviation the catch points add
//   TerrainSlopeComposite.Triangulate.cs: whole and partial triangles, their exact triangulation and the nudges of crossings
namespace gs
{
    /// <summary>
    /// The composite terrain from the overlay (TERRAIN_1B_PLAN.md, scope 5): the slope surface clipped to the region
    /// (SlopeRegion) and the terrain minus the region. A triangle wholly inside (outside) is kept as it is; a partial
    /// one is triangulated by an exact CDT with the boundary of the region in it as constraints, and its part found by
    /// parity from outside its triangle. The nodes on the boundary are overlay identities, so neighbouring triangles
    /// split their shared edges at the same nodes: along the catch line both parts share their vertices (z on S̃), along
    /// the toe and the lateral limits the terrain has its own vertices (a step), moved off the slope side by ulps where
    /// rounding put them on it. In a mixed run (Partner) the cut part and the fill part meet at a toe crossing at one XY
    /// with different heights (λ_cut below the toe, λ_fill above): a step there too, along the first catch segment of
    /// one of them, which the terrain part beside it does not share.
    /// </summary>
    internal sealed partial class SlopeComposite
    {
        readonly SlopeTerrainOverlay O;
        readonly DMesh3 A, B;
        readonly int terrainGroup;
        readonly Func<bool> cancel;

        public DMesh3 Region, Composite;
        public string Problem = "";
        /// <summary> the type and message of the exception that ended the last Build() (null: none; Problem has the message) </summary>
        public string Thrown;
        /// <summary> for tests: called at the start of every Build(); true makes it throw an InvalidOperationException (as an unexpected inconsistency would) </summary>
        [ThreadStatic] internal static Func<bool> ThrowOnBuildForTests;
        /// <summary> for tests: the same for the composite of the cut and the fill of Direction Auto only </summary>
        [ThreadStatic] internal static Func<bool> ThrowOnMixedBuildForTests;
        /// <summary> for tests: called at the start of every triangulate(); true makes it throw an InvalidOperationException before the pieces are emitted (an exception that is not the double emission) </summary>
        [ThreadStatic] internal static Func<bool> ThrowInTriangulateForTests;

        readonly Dictionary<int, List<int>> facesOfA = new Dictionary<int, List<int>>(), facesOfB = new Dictionary<int, List<int>>();
        // (shared with the partner of a mixed run, which writes into the same meshes)
        Dictionary<Vector3d, int> regionVerts = new Dictionary<Vector3d, int>(), compVerts = new Dictionary<Vector3d, int>();
        // the height of the terrain at the crossings on it, one for each place
        readonly Dictionary<Vector2d, double> terrainZ = new Dictionary<Vector2d, double>();
        readonly Dictionary<long, Vector2d> nudged = new Dictionary<long, Vector2d>(EdgeKeyComparer.Instance);

        readonly double minFeature;
        // the realized position of each catch point: snapped to a slope vertex nearer than minFeature, or merged with
        // the catch points nearer than minFeature (TERRAIN.md 5.5: the terrain side absorbs the move)
        readonly Dictionary<long, Vector3d> catchAt = new Dictionary<long, Vector3d>(EdgeKeyComparer.Instance);

        public SlopeComposite(SlopeTerrainOverlay overlay, int terrainGroup, double minFeature, Func<bool> cancel)
        {
            O = overlay; A = overlay.Slope; B = overlay.Terrain;
            this.terrainGroup = terrainGroup;
            this.minFeature = minFeature;
            this.cancel = cancel;
        }

        // two catch points may share a position if one of them can take the other's without leaving its slope planes:
        // both on the same slope edge, or one inside a slope triangle and the other inside it or on one of its edges
        bool mergeable(long a, long b)
        {
            int ka = SlopeTerrainOverlay.ekind(a), kb = SlopeTerrainOverlay.ekind(b);
            if (ka == 0 && kb == 0) return SlopeTerrainOverlay.eedge(a) == SlopeTerrainOverlay.eedge(b);
            if (ka == 1 && kb == 1) return SlopeTerrainOverlay.etri(a) == SlopeTerrainOverlay.etri(b);
            long e = ka == 0 ? a : b, t = ka == 0 ? b : a;
            Index3i te = A.GetTriEdges(SlopeTerrainOverlay.etri(t));
            int ea = SlopeTerrainOverlay.eedge(e);
            return te.a == ea || te.b == ea || te.c == ea;
        }

        void snap_catch_points()
        {
            var keys = new List<long>();
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (var f in O.Faces)
                if (f.Region && f.C0 != -1)
                    foreach (long k in new[] { f.C0, f.C1 })
                        if (seen.Add(k)) keys.Add(k);
            keys.Sort();
            var snapped = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (long k in keys) {
                Vector3d p;
                if (catchOwn.TryGetValue(k, out p) == false) {
                    p = O.CatchPoint(k);
                    p.x += 0.0; p.y += 0.0;
                    // a catch point on a boundary edge of the slope surface (the toe, a lateral limit, where a catch line
                    // ends) on the slope side of the edge's line, by ulps where rounding put it off: the slope part's
                    // boundary from the edge's end to it then stays on the slope side, which the terrain nodes on the
                    // edge leave (nudge)
                    if (SlopeTerrainOverlay.ekind(k) == 0 && A.IsBoundaryEdge(SlopeTerrainOverlay.eedge(k)))
                        { Vector2d q = onto_slope_side(SlopeTerrainOverlay.eedge(k), p.xy, +1); p = new Vector3d(q.x, q.y, p.z); }
                    p.z = SlopeTerrainOverlay.ekind(k) == 0 ? edge_z(SlopeTerrainOverlay.eedge(k), p.xy) : tri_z(SlopeTerrainOverlay.etri(k), p.xy);
                    catchOwn[k] = p;
                }
                catchAt[k] = p;
                if (noSnap.Contains(k)) continue;
                // the slope vertices of its edge (on an edge of A) or of its triangle (inside one)
                int[] vs;
                if (SlopeTerrainOverlay.ekind(k) == 0) { Index2i ev = A.GetEdgeV(SlopeTerrainOverlay.eedge(k)); vs = new[] { ev.a, ev.b }; }
                else { Index3i t = A.GetTriangle(SlopeTerrainOverlay.etri(k)); vs = new[] { t.a, t.b, t.c }; }
                double best = minFeature;
                foreach (int v in vs) {
                    Vector3d q = A.GetVertex(v);
                    double dd = q.xy.Distance(p.xy);
                    if (dd < best) { best = dd; catchAt[k] = q; snapped.Add(k); }
                }
            }
            // catch points nearer than minFeature: one position. Greedy, so a point moves by less than minFeature from
            // its own (snapped) position: in the order snapped, then on a slope edge, then inside a slope triangle (the
            // position must lie on the planes of all slope triangles that use it: a vertex, else a point on an edge, else
            // a point inside the one triangle), then by key, each point joins the nearest representative it may share a
            // position with, else it becomes one. (Pairs from a grid of cells of size minFeature, so a line along y is
            // not quadratic.)
            Func<long, int> priority = (x) => snapped.Contains(x) ? 0 : SlopeTerrainOverlay.ekind(x) == 0 ? 1 : 2;
            Dictionary<long, long> repOf = MergeNear(keys, catchAt, priority, mergeable, noSnap, minFeature);
            foreach (long k in keys) {
                catchAt[k] = catchAt[repOf[k]];
                List<long> l;
                if (catchOfVertex.TryGetValue(catchAt[k], out l) == false) { l = new List<long>(); catchOfVertex[catchAt[k]] = l; }
                l.Add(k);
            }
        }

        /// <summary>
        /// the representative of each point: in the order of priority, then key, each point (not in fixed) joins the
        /// nearest representative nearer than radius that it may share a position with, else it becomes one; so every
        /// point is less than radius from its representative (no chains)
        /// </summary>
        internal static Dictionary<long, long> MergeNear(List<long> keys, Dictionary<long, Vector3d> at, Func<long, int> priority,
                                                         Func<long, long, bool> mayShare, HashSet<long> fixedPoints, double radius)
        {
            var order = new List<long>(keys);
            order.Sort((x, y) => priority(x) != priority(y) ? priority(x).CompareTo(priority(y)) : x.CompareTo(y));
            var grid = new Dictionary<long, List<long>>(EdgeKeyComparer.Instance);
            Func<double, long> cell = (x) => MathUtil.FloorToLongSaturating(x / radius);     // (NaN and overflow: the same cell on every runtime, #804)
            var repOf = new Dictionary<long, long>(EdgeKeyComparer.Instance);
            foreach (long k in order) {
                repOf[k] = k;
                if (fixedPoints.Contains(k)) continue;
                Vector2d p = at[k].xy;
                long cx = cell(p.x), cy = cell(p.y), best = -1;
                double bestD = radius;
                for (long gx = cx - 1; gx <= cx + 1; ++gx)
                    for (long gy = cy - 1; gy <= cy + 1; ++gy) {
                        List<long> l;
                        if (grid.TryGetValue(gx * 0x100000007L + gy, out l) == false) continue;
                        foreach (long r in l) {
                            double dd = at[r].xy.Distance(p);
                            if (dd < bestD && mayShare(k, r)) { bestD = dd; best = r; }
                            else if (dd == bestD && best >= 0 && r < best && mayShare(k, r)) best = r;
                        }
                    }
                if (best >= 0) { repOf[k] = best; continue; }
                long ck = cx * 0x100000007L + cy;
                List<long> cl;
                if (grid.TryGetValue(ck, out cl) == false) { cl = new List<long>(); grid[ck] = cl; }
                cl.Add(k);
            }
            return repOf;
        }

        // a node of a partial triangle: an overlay vertex (Catch = false) or a catch point (Catch = true, Key an edge key)
        struct Node : IEquatable<Node>
        {
            public bool Catch;
            public long Key;
            public bool Equals(Node o) { return Catch == o.Catch && Key == o.Key; }
            public override int GetHashCode() { return Key.GetHashCode() * 2 + (Catch ? 1 : 0); }
        }

        static Node V(long k) { return new Node() { Catch = false, Key = k }; }
        static Node C(long k) { return new Node() { Catch = true, Key = k }; }

        // catch points that keep their own position: a move made the region boundary of a triangle not simple
        readonly HashSet<long> noSnap = new HashSet<long>(EdgeKeyComparer.Instance);
        readonly Dictionary<long, Vector3d> catchOwn = new Dictionary<long, Vector3d>(EdgeKeyComparer.Instance);
        List<long> movedInFailure = new List<long>();

        public bool Build()
        {
            // (a second call starts from scratch)
            facesOfA.Clear(); facesOfB.Clear(); noSnap.Clear(); catchOwn.Clear(); nudged.Clear(); terrainZ.Clear(); notJoined.Clear();
            alongEdge = false;
            RegionFailed = false; Builds = 0; RegionFailures = 0;
            if (Partner != null) {
                Partner.partnerNoSnap.Clear();
                if (Partner.B != B) throw new ArgumentException("SlopeComposite: the partner overlays another terrain");
                Partner.facesOfA.Clear(); Partner.facesOfB.Clear(); Partner.noSnap.Clear(); Partner.catchOwn.Clear(); Partner.nudged.Clear(); Partner.terrainZ.Clear();
                Partner.alongEdge = false;
            }
            Thrown = null;
            try {
                if (ThrowOnBuildForTests != null && ThrowOnBuildForTests()) throw new InvalidOperationException("SlopeComposite: thrown on request of a test");
                if (Partner != null && ThrowOnMixedBuildForTests != null && ThrowOnMixedBuildForTests()) throw new InvalidOperationException("SlopeComposite: thrown on request of a test");
                return build();
            } catch (InvalidOperationException e) {
                Problem = e.Message;
                Thrown = e.GetType().Name + ": " + e.Message;
                return false;
            }
        }

        // the faces of the triangles that have a face in the region: the others stay as they are, and nothing asks for their faces
        void collect_faces()
        {
            var a = new HashSet<int>(); var b = new HashSet<int>();
            foreach (SlopeTerrainOverlay.Face f in O.Faces)
                if (f.Region) { a.Add(f.TA); b.Add(f.TB); }
            for (int i = 0; i < O.Faces.Count; ++i) {
                SlopeTerrainOverlay.Face f = O.Faces[i];
                if (a.Contains(f.TA)) add(facesOfA, f.TA, i);
                if (b.Contains(f.TB)) add(facesOfB, f.TB, i);
            }
        }

        bool build()
        {
            foreach (SlopeComposite c in Partner != null ? new[] { this, Partner } : new[] { this })
                c.collect_faces();
            while (true) {
                ++Builds;
                if (build_once() && no_overlaps()) {
                    if (steeper_by_join()) continue;
                    return true;
                }
                // a snapped or merged catch point can cross another part of the boundary where the features are below
                // MinFeatureSize: those points keep their own positions, and the composite is built again
                Func<int> held = () => noSnap.Count + (Partner != null ? Partner.noSnap.Count + Partner.partnerNoSnap.Count : 0);
                int before = held();
                foreach (long k in movedInFailure) noSnap.Add(k);
                // (the partner's points moved onto this one's: not again; moved by their own snapping: not that again)
                if (Partner != null)
                    foreach (long k in Partner.movedInFailure) (Partner.partnerSnapped.Contains(k) ? Partner.partnerNoSnap : Partner.noSnap).Add(k);
                if (held() != before) continue;
                // (nothing left to hold: once more, from scratch, with the nudge along axis-parallel terrain edges (#3817), and
                // if that fails too with the crossings at a terrain vertex joined (#4110))
                if (atVertex) return false;
                foreach (SlopeComposite c in Partner != null ? new[] { this, Partner } : new[] { this }) {
                    if (c.alongEdge) c.atVertex = true;
                    c.alongEdge = true;
                    c.noSnap.Clear(); c.partnerNoSnap.Clear(); c.nudged.Clear(); c.terrainZ.Clear(); c.catchOwn.Clear();
                }
            }
        }

        // the composite is a height field (exact); overlapping triangles name the moved catch points at their vertices.
        // Only the triangles made here (the slope and the cut terrain triangles) are checked, against each other and
        // the copied terrain triangles within their box: two copied ones are the terrain as given (within the slope's
        // box the overlay rejects their overlaps, NotHeightField; outside it they are not this operation's concern).
        bool no_overlaps()
        {
            DMesh3 near;
            List<Index2i> pairs = OverlapsOfMade(composite_triangles(constructed), kept_terrain_within, out near);
            if (pairs.Count == 0) return true;
            Problem = $"{pairs.Count} pairs of composite triangles overlap in XY";
            foreach (Index2i pr in pairs)
                foreach (int t in new[] { pr.a, pr.b }) {
                    Index3i tv = near.GetTriangle(t);
                    foreach (int v in new[] { tv.a, tv.b, tv.c })
                        foreach (SlopeComposite c in Partner != null ? new[] { this, Partner } : new[] { this }) {
                            List<long> ks;
                            if (c.catchOfVertex.TryGetValue(near.GetVertex(v), out ks))
                                foreach (long k in ks)
                                    if (c.catchAt[k] != c.catchOwn[k]) c.movedInFailure.Add(k);
                        }
                }
            return false;
        }

        // the composite triangles made here (not copied from the terrain), for the overlap check
        List<int> constructed = new List<int>();

        /// <summary>
        /// the XY overlaps among the triangles 'made' and of them with the 'others' within their box, as pairs of
        /// triangles of 'near' (the made ones in order, then those others in order); overlaps of two others are not
        /// looked for
        /// </summary>
        internal static List<Index2i> OverlapsOfMade(IEnumerable<Vector3d[]> made, Func<AxisAlignedBox2d, IEnumerable<Vector3d[]>> othersWithin, out DMesh3 near)
        {
            // (not welded: the overlap test is geometric, and a triangle that welding would make non-manifold, eg at
            // terrain vertices with the same position, must not drop out of the check)
            near = new DMesh3(false, false, false, false);
            var box = AxisAlignedBox2d.Empty;
            var boxes = new List<AxisAlignedBox2d>();
            foreach (Vector3d[] t in made) {
                boxes.Add(box_of(t)); box.Contain(boxes[boxes.Count - 1]);
                if (near.AppendTriangle(near.AppendVertex(t[0]), near.AppendVertex(t[1]), near.AppendVertex(t[2])) < 0)
                    throw new InvalidOperationException("SlopeComposite: overlap check");
            }
            if (near.TriangleCount == 0) return new List<Index2i>();
            // (the made triangles can lie along a long catch line, with much terrain within their common box that none of them is near)
            var tree = new LooseQuadtree2d(boxes, false);
            foreach (Vector3d[] t in othersWithin(box)) {
                var meets = new MeetsAny() { Box = box_of(t), Boxes = boxes };
                if (tree.Traverse(ref meets))
                    if (near.AppendTriangle(near.AppendVertex(t[0]), near.AppendVertex(t[1]), near.AppendVertex(t[2])) < 0)
                        throw new InvalidOperationException("SlopeComposite: overlap check");
            }
            return TerrainVolumeDifference.XYOverlapPairs(near);
        }

        static AxisAlignedBox2d box_of(Vector3d[] t)
        {
            var b = new AxisAlignedBox2d(t[0].xy); b.Contain(t[1].xy); b.Contain(t[2].xy);
            return b;
        }

        // whether Box meets one of Boxes (inclusive)
        struct MeetsAny : IQuadtreeVisitor2d
        {
            public AxisAlignedBox2d Box;
            public List<AxisAlignedBox2d> Boxes;
            public bool TestRegion(AxisAlignedBox2d b) { return b.Intersects(Box); }
            public bool Visit(int id) { return Boxes[id].Intersects(Box); }
        }

        // the triangles of 'all' whose XY box meets 'box' (inclusive)
        internal static IEnumerable<Vector3d[]> Within(IEnumerable<Vector3d[]> all, AxisAlignedBox2d box)
        {
            foreach (Vector3d[] t in all) {
                var tb = new AxisAlignedBox2d(t[0].xy); tb.Contain(t[1].xy); tb.Contain(t[2].xy);
                if (tb.Intersects(box)) yield return t;
            }
        }

        IEnumerable<Vector3d[]> composite_triangles(IEnumerable<int> tids)
        {
            foreach (int t in tids) {
                Index3i tv = Composite.GetTriangle(t);
                yield return new[] { Composite.GetVertex(tv.a), Composite.GetVertex(tv.b), Composite.GetVertex(tv.c) };
            }
        }

        // the terrain triangles not replaced, as given (copied into a full composite), whose XY box meets 'box'
        IEnumerable<Vector3d[]> kept_terrain_within(AxisAlignedBox2d box)
        {
            // (those of the overlay's near list if the box lies in its box: every triangle that meets the box is in it)
            bool inNear = O.NearBox.Contains(box.Min) && O.NearBox.Contains(box.Max);
            foreach (int tb in inNear ? (IEnumerable<int>)O.NearTerrain : B.TriangleIndices()) {
                Index3i v = B.GetTriangle(tb);
                Vector3d a = B.GetVertex(v.a), b = B.GetVertex(v.b), c = B.GetVertex(v.c);
                if (Math.Max(a.x, Math.Max(b.x, c.x)) < box.Min.x || Math.Min(a.x, Math.Min(b.x, c.x)) > box.Max.x ||
                    Math.Max(a.y, Math.Max(b.y, c.y)) < box.Min.y || Math.Min(a.y, Math.Min(b.y, c.y)) > box.Max.y) continue;
                if (replacedSet.Contains(tb)) continue;
                yield return new[] { a, b, c };
            }
        }

        // the region triangles of the slope surface, whole or in part
        bool slope_part()
        {
            foreach (int ta in A.TriangleIndices()) {
                if (cancel != null && cancel()) throw new OperationCanceledException();
                List<int> fl;
                if (facesOfA.TryGetValue(ta, out fl) == false) continue;
                if (slope_whole(ta, fl)) {
                    Index3i t = A.GetTriangle(ta);
                    emit(true, A.GetTriangleGroup(ta) + GroupOffset, A.GetVertex(t.a), A.GetVertex(t.b), A.GetVertex(t.c), ta);
                    continue;
                }
                if (partial(true, ta, fl) == false) return false;
            }
            return true;
        }

        /// <summary>
        /// a mixed run (TERRAIN_1C_PLAN.md, section 10): the composite of the fill overlay of the same terrain, built into
        /// the same meshes; the two regions are disjoint (S_fill &lt;= S_cut) and meet at the toe crossings
        /// </summary>
        public SlopeComposite Partner;
        /// <summary>
        /// a mixed run: per slope group (piece) its toe segment (toe index × 2^20 + segment), of this composite and of the
        /// partner (their groups offset), and the radius within which a toe crossing's two catch points are one
        /// </summary>
        public long[] SegmentOfGroup;
        public double PartnerSnapRadius;
        // (of the partner: its catch points moved onto this one's in this build, and those that keep their position)
        readonly HashSet<long> partnerSnapped = new HashSet<long>(EdgeKeyComparer.Instance), partnerNoSnap = new HashSet<long>(EdgeKeyComparer.Instance);

        /// <summary>
        /// a mixed run whose two regions end short of each other at a toe crossing (a toe band wider than the lowering, #3870): their catch
        /// points there are not joined. Terrain points can lie between them, at the toe's height, and one of the catch points would move
        /// past those: its region's boundary would turn back over them
        /// </summary>
        public bool EndsApart;

        // the partner's catch points on the boundary of its slope surface (the toe, a lateral limit) take the XY of the
        // nearest of this one's there, within minFeature: at a toe crossing both catch lines end at the point where the
        // terrain meets the toe, realized λ below it (cut) and λ above (fill), a few ulps apart in XY; their regions would
        // overlap between the two points, and at one XY they meet there
        void snap_partner()
        {
            // (on the same toe segment; the two points are (λ_cut + λ_fill) / (the terrain's slope along the toe) apart)
            Func<SlopeComposite, long, long> segment = (c, k) =>
                SegmentOfGroup[c.A.GetTriangleGroup(c.A.GetEdgeT(SlopeTerrainOverlay.eedge(k)).a) + c.GroupOffset];
            var mineAt = new List<KeyValuePair<long, Vector3d>>();
            foreach (var kv in catchAt)
                if (SlopeTerrainOverlay.ekind(kv.Key) == 0 && A.IsBoundaryEdge(SlopeTerrainOverlay.eedge(kv.Key)))
                    mineAt.Add(new KeyValuePair<long, Vector3d>(segment(this, kv.Key), kv.Value));
            mineAt.Sort((x, y) => x.Key != y.Key ? x.Key.CompareTo(y.Key) : x.Value.x != y.Value.x ? x.Value.x.CompareTo(y.Value.x) :
                                  x.Value.y != y.Value.y ? x.Value.y.CompareTo(y.Value.y) : x.Value.z.CompareTo(y.Value.z));
            var keys = new List<long>(Partner.catchAt.Keys);
            keys.Sort();
            Partner.partnerSnapped.Clear();
            foreach (long k in keys) {
                if (EndsApart || Partner.partnerNoSnap.Contains(k)) continue;
                if (SlopeTerrainOverlay.ekind(k) != 0 || Partner.A.IsBoundaryEdge(SlopeTerrainOverlay.eedge(k)) == false) continue;
                Vector3d p = Partner.catchAt[k], best = p;
                long seg = segment(Partner, k);
                double bestD = Math.Max(minFeature, PartnerSnapRadius);
                foreach (var q in mineAt) {
                    if (q.Key != seg) continue;
                    double dd = q.Value.xy.Distance(p.xy);
                    if (dd < bestD) { bestD = dd; best = q.Value; }
                }
                if (best == p) continue;
                // (and the nearest of the partner's on that segment to it is this one: a pair, not two crossings near each other)
                bool mutual = true;
                foreach (long k2 in keys) {
                    if (k2 == k || SlopeTerrainOverlay.ekind(k2) != 0 || Partner.A.IsBoundaryEdge(SlopeTerrainOverlay.eedge(k2)) == false) continue;
                    if (segment(Partner, k2) != seg) continue;
                    // (a key merged with this one, at its position or already moved with it, is no other crossing)
                    if (Partner.catchAt[k2] == p || Partner.catchAt[k2].xy == best.xy) continue;
                    if (Partner.catchAt[k2].xy.Distance(best.xy) < bestD) { mutual = false; break; }
                }
                if (mutual == false) continue;
                // (the XY only: the cut point is realized λ below the toe, the fill point λ above, each on its own slope's
                // planes; the exact check of each region needs its own height there, so the two parts meet at one XY
                // with a step, as the terrain and the slope do along the toe)
                // (with the catch points merged with it, MergeNear's group at its position: each on its own planes)
                List<long> group;
                if (Partner.catchOfVertex.TryGetValue(p, out group) == false) group = new List<long>() { k };
                Partner.catchOfVertex.Remove(p);
                foreach (long g in group) {
                    double z = SlopeTerrainOverlay.ekind(g) == 0 ? Partner.edge_z(SlopeTerrainOverlay.eedge(g), best.xy) : Partner.tri_z(SlopeTerrainOverlay.etri(g), best.xy);
                    var q = new Vector3d(best.x, best.y, z);
                    Partner.catchAt[g] = q;
                    Partner.partnerSnapped.Add(g);
                    List<long> l;
                    if (Partner.catchOfVertex.TryGetValue(q, out l) == false) { l = new List<long>(); Partner.catchOfVertex[q] = l; }
                    l.Add(g);
                }
            }
            // where a catch point of both is at one XY (moved there, or both at a corner of the toe) the composite has one
            // vertex: at the terrain's height if a terrain vertex is there, else at the cut's
            var cutAt = new Dictionary<Vector2d, Vector3d>();
            foreach (var q in mineAt) if (cutAt.ContainsKey(q.Value.xy) == false) cutAt[q.Value.xy] = q.Value;
            foreach (long k in keys) {
                Vector3d one;
                if (cutAt.TryGetValue(Partner.catchAt[k].xy, out one) == false || notJoined.Contains(one.xy)) continue;
                if (joinAt.ContainsKey(one.xy) == false) joinAt[one.xy] = one;
                // (the terrain vertices of its terrain triangle, or of its terrain edge)
                Index3i bv;
                if (SlopeTerrainOverlay.ekind(k) == 0) bv = B.GetTriangle(SlopeTerrainOverlay.etri(k));
                else { Index2i be = B.GetEdgeV(SlopeTerrainOverlay.eedge(k)); bv = new Index3i(be.a, be.b, be.b); }
                foreach (int v in new[] { bv.a, bv.b, bv.c }) {
                    Vector3d q = B.GetVertex(v);
                    if (q.xy == one.xy && Math.Abs(q.z - one.z) <= JoinHeight) joinAt[one.xy] = new Vector3d(q.x + 0.0, q.y + 0.0, q.z + 0.0);
                }
            }
        }

        /// <summary>
        /// a mixed run: at a toe crossing the cut and the fill have one XY, but each its own height, λ below the toe and λ
        /// above it. In Region both stay, as the exact check needs them; in Composite those within JoinHeight of each other
        /// are one vertex, or the terrain between the two catch lines, which has one height there, would leave a slit along
        /// one of them (#3907). The composite's surface changes there by up to MaxJoin, which the certificate adds
        /// </summary>
        public double JoinHeight;
        // (the joined vertex at the XY of each toe crossing, and the largest change of a height by it, rounded up)
        Dictionary<Vector2d, Vector3d> joinAt = new Dictionary<Vector2d, Vector3d>();
        double maxJoin;
        internal double MaxJoin { get { return Partner == null ? maxJoin : Math.Max(maxJoin, Partner.maxJoin); } }
        /// <summary>
        /// a mixed run: whether a slope triangle (group, corners) with a joined vertex is still not steeper than its slope.
        /// Where one is (a needle, narrower than JoinHeight needs), that crossing keeps two vertices
        /// </summary>
        public Func<int, Vector3d, Vector3d, Vector3d, bool> JoinCheck;
        readonly HashSet<Vector2d> notJoined = new HashSet<Vector2d>();
        List<int> joinedSlopes = new List<int>();

        bool steeper_by_join()
        {
            int before = notJoined.Count;
            foreach (int t in joinedSlopes) {
                Index3i tv = Composite.GetTriangle(t);
                Vector3d a = Composite.GetVertex(tv.a), b = Composite.GetVertex(tv.b), c = Composite.GetVertex(tv.c);
                if (JoinCheck == null || JoinCheck(Composite.GetTriangleGroup(t), a, b, c)) continue;
                foreach (Vector3d p in new[] { a, b, c })
                    if (joinAt.ContainsKey(p.xy)) notJoined.Add(p.xy);
            }
            return notJoined.Count != before;
        }

        Vector3d joined(Vector3d p)
        {
            Vector3d q;
            if (joinAt.Count == 0 || joinAt.TryGetValue(p.xy, out q) == false || p.z == q.z) return p;
            double d = Math.Abs(p.z - q.z);
            if (!(d <= JoinHeight)) return p;
            maxJoin = Math.Max(maxJoin, ExactInterval.Up(d));
            return q;
        }

        // per terrain triangle without a region face next to a replaced one: the points of the replaced one's part
        // exactly inside their shared edge, at which it is split (TERRAIN.md §11, T-junctions next to a replaced triangle)
        readonly Dictionary<int, List<PNode>> splits = new Dictionary<int, List<PNode>>();
        // the part inputs of replaced terrain triangles made by find_splits, for their part (made once)
        readonly Dictionary<int, PartInput> terrainInputs = new Dictionary<int, PartInput>();

        struct PNode
        {
            public Vector3d Pos;
            public bool Catch;
            public long Key;
            public SlopeComposite Owner;
        }

        // the replaced triangles' part inputs (of each run that replaces one) have points exactly inside an edge whose
        // neighbour has no region face: the start of a lateral limit or the end of a toe along that edge, a catch point
        // rounded onto it. The part's triangulation splits the edge there, the copied neighbour would not: a T-junction.
        // (A node of the edge's own sequence inside it means a region at that edge, so its neighbour has a region face
        // too; none occurs in the tests with a neighbour that is not replaced. Only the points exactly on the edge make
        // a T-junction: one off it by rounding is the same ulp gap as between two replaced triangles)
        void find_splits(HashSet<int> mine, HashSet<int> theirs, bool[] cut, List<int> cutVerts)
        {
            splits.Clear();
            var runs = Partner != null ? new[] { this, Partner } : new[] { this };
            foreach (SlopeComposite c in runs) c.terrainInputs.Clear();
            var replaced = new List<int>(replacedSet);
            replaced.Sort();
            // the part inputs of the replaced triangles with a terrain part (of each run that replaces one; with the
            // edge constraints where the part is made by partial, without them by joint), made once and kept for the
            // parts (collect depends on the build only)
            var inputsOf = new Dictionary<int, List<KeyValuePair<SlopeComposite, PartInput>>>();
            foreach (int tb in replaced) {
                SlopeComposite own = mine.Contains(tb) ? this : Partner;
                bool joint = mine.Contains(tb) && theirs.Contains(tb);
                // (wholly in the region: no terrain part, the main loop makes none either)
                if (joint == false && own.terrain_whole(tb, own.facesOfB[tb])) continue;
                var inputs = new List<KeyValuePair<SlopeComposite, PartInput>>();
                foreach (SlopeComposite c in runs) {
                    if ((c == this ? mine : theirs).Contains(tb) == false) continue;
                    PartInput x = c.collect(false, tb, c.facesOfB[tb], joint == false);
                    if (x == null) continue;
                    c.terrainInputs[tb] = x;
                    inputs.Add(new KeyValuePair<SlopeComposite, PartInput>(c, x));
                }
                // (none: its part fails below, as before)
                if (inputs.Count > 0) inputsOf[tb] = inputs;
            }
            // the points of each part exactly inside an edge, for the triangle across it: split if it is not replaced,
            // else added to its part's input (another run's part, or one whose own nodes on the edge do not include them)
            var added = new Dictionary<int, List<PNode>>();
            foreach (int tb in replaced) {
                List<KeyValuePair<SlopeComposite, PartInput>> inputs;
                if (inputsOf.TryGetValue(tb, out inputs) == false) continue;
                SlopeComposite own = mine.Contains(tb) ? this : Partner;
                int[] tv = own.O.bTriV[tb], te = own.O.bTriE[tb];
                for (int j = 0; j < 3; ++j) {
                    Index2i et = B.GetEdgeT(te[j]);
                    int nb = et.a == tb ? et.b : et.a;
                    if (nb < 0) continue;
                    bool isReplaced = replacedSet.Contains(nb);
                    if (isReplaced && inputsOf.ContainsKey(nb) == false) continue;
                    Vector2d p0 = B.GetVertex(tv[j]).xy, p1 = B.GetVertex(tv[(j + 1) % 3]).xy;
                    var target = isReplaced ? added : splits;
                    List<PNode> at = null;
                    foreach (var kv in inputs) {
                        PartInput x = kv.Value;
                        for (int i = 0; i < x.Pos.Count; ++i) {
                            Vector2d q = x.Pos[i].xy;
                            // (strictly inside, as triangulate splits a constraint; on its line exactly)
                            if (q == p0 || q == p1 || (q - p0).Dot(p1 - p0) <= 0 || (q - p1).Dot(p0 - p1) <= 0 || ExactPredicates.Orient2d(p0, p1, q) != 0) continue;
                            if (at == null && target.TryGetValue(nb, out at) == false) { at = new List<PNode>(); target[nb] = at; }
                            at.Add(new PNode() { Pos = x.Pos[i], Catch = x.IsCatch[i], Key = x.Key[i], Owner = kv.Key });
                        }
                    }
                }
            }
            // (into the first input of the part, which joint merges first. Only points at an XY where the part has no node:
            // at one where it has, its own node keeps its z, as before; where the two parts' z differ there, by λ at
            // least, it is a step by design, eg the cut and the fill part at a toe crossing of a mixed run)
            foreach (var kv in added) {
                PartInput x = inputsOf[kv.Key][0].Value;
                var have = new HashSet<Vector2d>();
                foreach (var inp in inputsOf[kv.Key]) foreach (Vector3d p in inp.Value.Pos) have.Add(p.xy);
                foreach (PNode n in kv.Value) {
                    if (have.Add(n.Pos.xy) == false) continue;
                    x.Pos.Add(n.Pos); x.IsCatch.Add(n.Catch); x.Owner.Add(n.Owner); x.Key.Add(n.Key);
                }
            }
            foreach (int nb in splits.Keys) {
                replacedSet.Add(nb);
                Index3i v = B.GetTriangle(nb);
                foreach (int x in new[] { v.a, v.b, v.c })
                    if (cut[x] == false) { cut[x] = true; cutVerts.Add(x); }
            }
        }

        // a split terrain triangle: its corners (as the cut triangles take them), its edges as constraints and the
        // points inside them; the exact triangulation splits the edges at those points (the whole triangle is the part)
        bool split(int tb, Func<int, Vector3d> cutPos)
        {
            Index3i t = B.GetTriangle(tb);
            int[] tv = { t.a, t.b, t.c };
            var inp = new PartInput();
            foreach (int v in tv) { inp.Pos.Add(cutPos(v)); inp.IsCatch.Add(false); inp.Owner.Add(this); inp.Key.Add(SlopeTerrainOverlay.vkeyB(v)); }
            for (int j = 0; j < 3; ++j) inp.Constraints.Add(new Index2i(j, (j + 1) % 3));
            foreach (PNode n in splits[tb]) { inp.Pos.Add(n.Pos); inp.IsCatch.Add(n.Catch); inp.Owner.Add(n.Owner); inp.Key.Add(n.Key); }
            return triangulate(false, tb, terrainGroup, inp);
        }

        // a terrain triangle that both overlays of a mixed run cut: one part, the triangle minus both regions. Their
        // boundaries inside (catch segments, slope boundaries) are constraints, and the pieces of its edges in both
        // regions or in neither (the two overlays' nodes along an edge merged, each overlay's in its own order)
        bool joint(int tb)
        {
            PartInput a, b;
            if (terrainInputs.TryGetValue(tb, out a) == false) a = collect(false, tb, facesOfB[tb], false);
            if (a == null) return false;
            if (Partner.terrainInputs.TryGetValue(tb, out b) == false) b = Partner.collect(false, tb, Partner.facesOfB[tb], false);
            if (b == null) { Problem = Partner.Problem; return false; }
            var inp = new PartInput();
            foreach (PartInput x in new[] { a, b }) {
                int off = inp.Pos.Count;
                inp.Pos.AddRange(x.Pos); inp.IsCatch.AddRange(x.IsCatch); inp.Owner.AddRange(x.Owner); inp.Key.AddRange(x.Key);
                foreach (Index2i c in x.Constraints) inp.Constraints.Add(new Index2i(c.a + off, c.b + off));
            }
            int offB = a.Pos.Count;
            // the edges: the terrain part's boundary is the triangle's boundary plus both regions' boundaries, mod 2,
            // where the regions do not overlap (an assumption here: regions that overlap are found by no_overlaps, the
            // exact check of the composite). Along an edge, a piece is a constraint where it is in both regions or in
            // neither; in both happens where one region is a sliver of zero width along the edge (the toe meets the
            // terrain on its crossing: the catch point of the cut part is the toe point, rounded), and its other side, a
            // constraint inside with the same ends, cancels it (with other ends, a sliver is left, which no_overlaps finds). The two node sequences are merged keeping each one's own order, with the
            // corners at the ends, so a piece's flags are those of the gaps that hold it in each sequence: the parity is
            // consistent at every node by construction, whatever the order between the two (t, by rounded positions,
            // only orders them; a node snapped off the edge can have the parameter of a corner, or of another node. A tie
            // between the two at the same XY does not matter; at different XY a wrong order is a piece there and back,
            // which check_graph or no_overlaps finds)
            for (int j = 0; j < 3; ++j) {
                List<int> na = a.EdgeNodes[j], nb = b.EdgeNodes[j].ConvertAll(i => i + offB);
                List<bool> fa = a.EdgeFlags[j], fb = b.EdgeFlags[j];
                Vector2d p0 = inp.Pos[na[0]].xy, p1 = inp.Pos[na[na.Count - 1]].xy;
                Func<int, double> t = (i) => (inp.Pos[i].xy - p0).Dot(p1 - p0);
                // (both start and end at the triangle's corners; between them the inner nodes of both, merged)
                int ia = 1, ib = 1, la = na.Count - 1, lb = nb.Count - 1, prev = na[0];
                while (ia < la || ib < lb) {
                    // (the piece from prev to the next node is in A's gap before na[ia] and B's gap before nb[ib])
                    bool inA = fa[ia - 1], inB = fb[ib - 1];
                    int next = ib >= lb || (ia < la && t(na[ia]) <= t(nb[ib])) ? na[ia++] : nb[ib++];
                    if (inA == inB) inp.Constraints.Add(new Index2i(prev, next));
                    prev = next;
                }
                if (fa[la - 1] == fb[lb - 1]) inp.Constraints.Add(new Index2i(prev, na[la]));
            }
            return triangulate(false, tb, terrainGroup, inp);
        }

        // the catch points at each realized position (to find the moved ones)
        readonly Dictionary<Vector3d, List<long>> catchOfVertex = new Dictionary<Vector3d, List<long>>();

        bool build_once()
        {
            foreach (SlopeComposite c in Partner != null ? new[] { this, Partner } : new[] { this }) {
                c.catchOfVertex.Clear();
                c.Problem = "";
                c.movedInFailure = new List<long>();
                c.catchAt.Clear();
                c.snap_catch_points();
            }
            joinAt.Clear(); joinedSlopes.Clear(); maxJoin = 0;
            if (Partner != null) {
                Partner.maxJoin = 0;
                Partner.joinAt = joinAt; Partner.JoinHeight = JoinHeight; Partner.joinedSlopes = joinedSlopes;
                snap_partner();
            }
            regionVerts.Clear(); compVerts.Clear();
            RegionParent.Clear();
            Region = new DMesh3(false, false, false, true);
            Composite = new DMesh3(false, false, false, true);
            constructed.Clear();
            if (Partner != null) {
                Partner.Region = Region; Partner.Composite = Composite;
                Partner.regionVerts = regionVerts; Partner.compVerts = compVerts; Partner.constructed = constructed;
            }
            // the slope part (of both surfaces of a mixed run)
            if (slope_part() == false) return false;
            if (Partner != null && Partner.slope_part() == false) { Problem = Partner.Problem; return false; }
            // (the region is complete here. If it fails the caller's check, this build cannot be the result: the rest
            // of the terrain is copied only where it could change the outcome. The made triangles still are, so the
            // overlap check and a rebuild decide as they would. A copied triangle can only meet a made one, or make
            // the composite non-manifold, at an edge whose ends are both cut terrain vertices (the copied vertices
            // that are not cut are its own, and the terrain is manifold): those triangles are still copied, in the
            // same order, so the same exceptions are thrown. The outcome is the same, with most of the copy saved)
            RegionFailed = RegionCheck != null && RegionCheck(Region) == false;
            bool copy = CopyTerrain && RegionFailed == false;
            CopiedTerrain = copy;
            if (RegionFailed) ++RegionFailures;
            // the terrain part. The vertices of the copied triangles are found by position (compVerts) only where a cut
            // triangle meets them; elsewhere by terrain vertex id (no slope vertex can be there: a position in the region
            // lies in a cut terrain triangle, and at a terrain vertex in one of its triangles)
            var cut = new bool[B.MaxVertexID];
            Replaced.Clear(); replacedSet.Clear();
            var cutVerts = new List<int>();
            // (a mixed run: the triangles that either overlay replaces, those that both replace got one part)
            var mine = new HashSet<int>();
            var theirs = new HashSet<int>();
            foreach (SlopeComposite c in Partner != null ? new[] { this, Partner } : new[] { this })
                foreach (var kv in c.facesOfB) {
                    Index3i v = B.GetTriangle(kv.Key);
                    foreach (int x in new[] { v.a, v.b, v.c })
                        if (cut[x] == false) { cut[x] = true; cutVerts.Add(x); }
                    replacedSet.Add(kv.Key);
                    (c == this ? mine : theirs).Add(kv.Key);
                }
            // a terrain triangle without a region face that shares an edge with a replaced one, where the replaced one
            // has nodes inside that edge (the toe or a lateral limit along the edge, a catch point on it): it is split
            // at those nodes, so that both share the pieces of the edge (no T-junction); it is replaced too
            find_splits(mine, theirs, cut, cutVerts);
            Replaced.AddRange(replacedSet);
            Replaced.Sort();
            var outOf = new int[CopyTerrain ? B.MaxVertexID : 0];
            for (int i = 0; i < outOf.Length; ++i) outOf[i] = -1;
            // (as the cut triangles take a terrain vertex: -0 as +0)
            Func<int, Vector3d> cutPos = (bv) => { Vector3d p = B.GetVertex(bv); p.x += 0.0; p.y += 0.0; p.z += 0.0; return p; };
            Func<int, int> copied = (bv) => {
                if (cut[bv]) return vertex(Composite, compVerts, cutPos(bv));
                if (outOf[bv] < 0) outOf[bv] = Composite.AppendVertex(B.GetVertex(bv));
                return outOf[bv];
            };
            int checkAt = 0;
            // (only the replaced ones without the copy, in the same order)
            foreach (int tb in CopyTerrain ? B.TriangleIndices() : Replaced) {
                if ((++checkAt & 1023) == 0 && cancel != null && cancel()) throw new OperationCanceledException();
                if (replacedSet.Contains(tb) == false) {
                    if (CopyTerrain == false) continue;
                    Index3i v = B.GetTriangle(tb);
                    if (copy == false && (cut[v.a] ? 1 : 0) + (cut[v.b] ? 1 : 0) + (cut[v.c] ? 1 : 0) < 2) continue;
                    int ca = copied(v.a), cb = copied(v.b), cc = copied(v.c);
                    if (ExactPredicates.Orient2d(Composite.GetVertex(ca).xy, Composite.GetVertex(cb).xy, Composite.GetVertex(cc).xy) < 0) { int x = cb; cb = cc; cc = x; }
                    if (Composite.AppendTriangle(ca, cb, cc, terrainGroup) < 0)
                        throw new InvalidOperationException("SlopeComposite: non-manifold composite");
                    continue;
                }
                if (splits.ContainsKey(tb)) {
                    if (split(tb, cutPos) == false) return false;
                    continue;
                }
                if (mine.Contains(tb) && theirs.Contains(tb)) {
                    if (joint(tb) == false) return false;
                    continue;
                }
                SlopeComposite own = mine.Contains(tb) ? this : Partner;
                if (own.terrain_whole(tb, own.facesOfB[tb])) continue;
                if (own.partial(false, tb, own.facesOfB[tb]) == false) { Problem = own.Problem; return false; }
            }
            // the terrain vertex at each composite vertex (copied, or a corner of a cut terrain triangle that stayed)
            TerrainVertexOf = new int[Composite.MaxVertexID];
            for (int i = 0; i < TerrainVertexOf.Length; ++i) TerrainVertexOf[i] = -1;
            // and the other way round, per terrain vertex (several terrain vertices at one position, an unwelded TIN, all
            // name the one composite vertex there)
            CompositeVertexOf = new int[B.MaxVertexID];
            for (int i = 0; i < CompositeVertexOf.Length; ++i) CompositeVertexOf[i] = -1;
            if (CopyTerrain)
                for (int bv = 0; bv < outOf.Length; ++bv)
                    if (outOf[bv] >= 0) { TerrainVertexOf[outOf[bv]] = bv; CompositeVertexOf[bv] = outOf[bv]; }
            foreach (int bv in cutVerts) {
                int cv;
                if (compVerts.TryGetValue(cutPos(bv), out cv)) { TerrainVertexOf[cv] = bv; CompositeVertexOf[bv] = cv; }
            }
            return true;
        }
        static readonly ExactDyadic one = new ExactDyadic(System.Numerics.BigInteger.One, 0);
        /// <summary> tests: the composite triangles the last certificate bounded, and its step width m </summary>
        internal List<int> SnapTriangles = new List<int>();
        internal List<double> SnapTriangleBounds = new List<double>();
        /// <summary> tests: the moved points of the last certificate, (own position, composite vertex) </summary>
        internal List<KeyValuePair<Vector2d, int>> SnapMoves = new List<KeyValuePair<Vector2d, int>>();

        /// <summary> added to the slope surface's group ids (the second overlay of a mixed run: its pieces after the first's) </summary>
        public int GroupOffset;
        /// <summary> build the whole terrain with the region replaced (else only the replacement: Replaced are not in it) </summary>
        public bool CopyTerrain = true;
        /// <summary>
        /// a check of each build's region, made as soon as the region is complete (null: none). If it fails, the build
        /// does not copy the rest of the terrain (the composite is then not the whole terrain) and RegionFailed is set;
        /// the overlap check and the rebuilds go on as without it, so the final build is the same
        /// </summary>
        internal Func<DMesh3, bool> RegionCheck;
        /// <summary> the final build's region failed RegionCheck (its Composite lacks the copied terrain) </summary>
        internal bool RegionFailed;
        /// <summary> diagnostics: the builds made by the last Build (more than one: rebuilds with catch points held) </summary>
        internal int Builds;
        /// <summary> diagnostics: the builds of the last Build whose region failed RegionCheck </summary>
        internal int RegionFailures;
        /// <summary> diagnostics: the final build copied the whole rest of the terrain (else only the triangles at cut edges) </summary>
        internal bool CopiedTerrain;
        /// <summary> the terrain triangles replaced (cut by the region, or split at a cut neighbour's nodes), sorted </summary>
        public readonly List<int> Replaced = new List<int>();
        readonly HashSet<int> replacedSet = new HashSet<int>();
        /// <summary> per composite vertex: the terrain vertex at its position, or -1 </summary>
        public int[] TerrainVertexOf;
        /// <summary> per terrain vertex: the composite vertex at its position (copied, or a corner of a cut triangle), or -1 </summary>
        public int[] CompositeVertexOf;

        static void add(Dictionary<int, List<int>> d, int k, int v)
        {
            List<int> l;
            if (d.TryGetValue(k, out l) == false) { l = new List<int>(); d[k] = l; }
            l.Add(v);
        }

        /// <summary>
        /// per triangle of Region, its slope triangle (of A, the realized surface of the run that made it) in XY: the
        /// position of its corners, in A's order. A region triangle that fails the exact check names the realized triangle
        /// it was cut from (TerrainSlopeDesign: a needle there is merged on the next realization, TERRAIN.md 5.5). Of this
        /// composite's own slope triangles only (a mixed run's partner keeps its own)
        /// </summary>
        internal Dictionary<int, Vector2d[]> RegionParent = new Dictionary<int, Vector2d[]>();
    }
}
