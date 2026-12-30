// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeMap: this file holds the half-edge structure and the labelling of the domain with the planes of the pieces. Further parts of this class are in the TerrainSlopeMap*.cs files beside it:
//   TerrainSlopeMap.Domain.cs: the domain, the box minus the design side of the toes, cut at their lateral limits
//   TerrainSlopeMap.Simplify.cs: the canonical partition of the labelled domain (Compact, Simplify)
//   TerrainSlopeMap.Realize.cs: the faces as a mesh (Undercuts, Realize, merge and stitch of rounded vertices, triangulation)
//   TerrainSlopeMap.Repair.cs: the repairs of a realization (needle flips, edge collapses, band merge)
namespace gs
{
    /// <summary>
    /// The planar map of the slope envelope (docs/design/TERRAIN_1A_PLAN.md): convex faces in a half-edge structure,
    /// each labelled with a plane (the cap, or a plane of a toe piece). Faces are split along lines of the exact kernel
    /// only, so neighbouring faces share their vertices. All decisions are exact (ExactSlopeKernel); approximations
    /// serve the bounding boxes and a conservative prefilter only.
    /// </summary>
    internal sealed partial class SlopeMap
    {
        readonly ExactSlopeKernel K;

        // half-edges
        readonly List<int> hOrig = new List<int>(), hTwin = new List<int>(), hNext = new List<int>(), hPrev = new List<int>(),
            hFace = new List<int>(), hLine = new List<int>(), hBar = new List<int>(), hBarSide = new List<int>();
        // faces
        readonly List<int> fEdge = new List<int>(), fLabel = new List<int>(), fQt = new List<int>();
        // the box of each face in the quadtree (as of its last qt_update)
        readonly List<AxisAlignedBox2d> fBox = new List<AxisAlignedBox2d>();
        readonly List<bool> fDomain = new List<bool>(), fAlive = new List<bool>();
        // several toes: those whose slope does not reach the face (it lies beyond the toe or its own end limits), as
        // an index into excluded; 0: every toe reaches it
        readonly List<int> fClip = new List<int>();
        readonly List<HashSet<int>> excluded = new List<HashSet<int>>() { new HashSet<int>() };
        readonly List<bool> hAlive = new List<bool>();
        LooseQuadtree2d qt;
        readonly List<int> qtFace = new List<int>();
        // barriers: the toe segments in order (barrier id = piece index), then the lateral rays
        readonly List<int> barToe = new List<int>(), barSeg = new List<int>(), barDomainSign = new List<int>();
        int toeBarriers, mouthBars;      // (the toe segments, then the segments between the ends of a U with level ends)
        // plane -> piece (-1: the cap)
        readonly Dictionary<int, int> owner = new Dictionary<int, int>();

        public SlopeMap(ExactSlopeKernel kernel) { K = kernel; }
        /// <summary>
        /// an upper bound of the gradient of every plane handed to the map so far (the cap and the pieces' planes, from the
        /// kernel's enclosures of their normals): the prefilter's error of a label's height at an approximate corner
        /// </summary>
        public double MaxGradient { get; private set; }

        void bound_gradients(List<int> planes)
        {
            foreach (int p in planes) MaxGradient = Math.Max(MaxGradient, K.GradientBound(p));
        }
        public int FaceCount { get { return fEdge.Count; } }
        /// <summary> tests and benchmarks: the calls of split_face so far </summary>
        internal long SplitCalls;

        // ---------------------------------------------------------------- structure

        int new_half_edge(int orig, int face, int line)
        {
            hAlive.Add(true);
            hOrig.Add(orig); hTwin.Add(-1); hNext.Add(-1); hPrev.Add(-1); hFace.Add(face); hLine.Add(line); hBar.Add(-1); hBarSide.Add(0);
            return hOrig.Count - 1;
        }

        int dest(int h) { return hOrig[hTwin[h]]; }

        List<int> cycle(int f)
        {
            var c = new List<int>(8);
            int h0 = fEdge[f], h = h0;
            do { c.Add(h); h = hNext[h]; if (c.Count > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0);
            return c;
        }

        Vector2d to_local(Vector2d p)
        {
            Vector2d o = K.Origin;
            return (o.x == 0 && o.y == 0) ? p : new Vector2d(p.x - o.x, p.y - o.y);
        }

        internal AxisAlignedBox2d to_local_outward(AxisAlignedBox2d b)
        {
            Vector2d o = K.Origin;
            if (o.x == 0 && o.y == 0) return b;
            double minX = ExactSlopeKernel.ExactDifference(b.Min.x, o.x) ? b.Min.x - o.x : ExactInterval.Down(b.Min.x - o.x);
            double minY = ExactSlopeKernel.ExactDifference(b.Min.y, o.y) ? b.Min.y - o.y : ExactInterval.Down(b.Min.y - o.y);
            double maxX = ExactSlopeKernel.ExactDifference(b.Max.x, o.x) ? b.Max.x - o.x : ExactInterval.Up(b.Max.x - o.x);
            double maxY = ExactSlopeKernel.ExactDifference(b.Max.y, o.y) ? b.Max.y - o.y : ExactInterval.Up(b.Max.y - o.y);
            return new AxisAlignedBox2d(minX, minY, maxX, maxY);
        }

        AxisAlignedBox2d face_box(int f)
        {
            var b = AxisAlignedBox2d.Empty;
            int h0 = fEdge[f], h = h0, guard = 0;
            do { b.Contain(K.ApproxLocal(hOrig[h])); h = hNext[h]; if (++guard > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0);
            b.Expand(1e-9 * (b.MaxDim + Math.Max(Math.Max(Math.Abs(b.Min.x), Math.Abs(b.Max.x)), Math.Max(Math.Abs(b.Min.y), Math.Abs(b.Max.y)))));
            return b;
        }

        void qt_update(int f) { qt_set(f, face_box(f)); }

        void qt_set(int f, AxisAlignedBox2d box)
        {
            if (fQt[f] >= 0) qt.Remove(fQt[f]);
            fBox[f] = box;
            int id = qt.Insert(box);
            while (qtFace.Count <= id) qtFace.Add(-1);
            qtFace[id] = f;
            fQt[f] = id;
        }

        // split the edge h (and its twin) at vertex v, which lies on its line strictly between its ends
        void split_edge(int h, int v)
        {
            int t = hTwin[h];
            int h2 = new_half_edge(v, hFace[h], hLine[h]);
            int t2 = new_half_edge(v, hFace[t], hLine[t]);
            hBar[h2] = hBar[h]; hBarSide[h2] = hBarSide[h];
            hBar[t2] = hBar[t]; hBarSide[t2] = hBarSide[t];
            // (Simplify: a ray's chord split by a later ray stays a cut)
            if (cut != null) {
                if (cut.Contains(h)) cut.Add(h2);
                if (cut.Contains(t)) cut.Add(t2);
            }
            // h: u -> v, h2: v -> w; t: w -> v, t2: v -> u
            int hn = hNext[h], tn = hNext[t];
            hNext[h] = h2; hPrev[h2] = h; hNext[h2] = hn; if (hn >= 0) hPrev[hn] = h2;
            hNext[t] = t2; hPrev[t2] = t; hNext[t2] = tn; if (tn >= 0) hPrev[tn] = t2;
            hTwin[h] = t2; hTwin[t2] = h;
            hTwin[h2] = t; hTwin[t] = h2;
        }

        /// <summary>
        /// split face f by the line: neg is the part where the line's sign is negative, pos the rest (either -1 if
        /// the line does not cut f; all zero counts as pos). chord: the new half-edge in neg (-1 if no cut).
        /// </summary>
        readonly List<int> splitCycle = new List<int>();
        int[] splitSigns = new int[64], splitSigns2 = new int[64];

        bool split_face(int f, int line, out int neg, out int pos, out int chord)
        {
            neg = -1; pos = -1; chord = -1;
            SplitCalls++;
            // (most calls do not cut: the signs first, into reused buffers, the same predicates as before)
            List<int> c = splitCycle;
            c.Clear();
            { int h0 = fEdge[f], x = h0; do { c.Add(x); x = hNext[x]; if (c.Count > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (x != h0); }
            int n = c.Count;
            if (splitSigns.Length < n) splitSigns = new int[2 * n];
            int[] s = splitSigns;
            bool anyNeg = false, anyPos = false;
            for (int i = 0; i < n; ++i) {
                s[i] = K.Side(hOrig[c[i]], line);
                if (s[i] < 0) anyNeg = true;
                if (s[i] > 0) anyPos = true;
            }
            if (anyNeg == false) { pos = f; return false; }
            if (anyPos == false) { neg = f; return false; }
            // (c is reused buffers' content: copy the cycle, which split_edge below changes; the signs s stay as they are, the buffer is not
            // touched before the loop below ends. A clone of s copied the whole buffer, which grows with the largest face ever seen)
            c = new List<int>(c);
            // split the edges whose ends are strictly on both sides
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                if (s[i] * s[j] < 0) {
                    int v = K.Crossing(hLine[c[i]], line);
                    if (v < 0) throw new InvalidOperationException("SlopeMap: parallel crossing");
                    split_edge(c[i], v);
                }
            }
            c = cycle(f);
            n = c.Count;
            if (splitSigns2.Length < n) splitSigns2 = new int[2 * n];
            s = splitSigns2;
            for (int i = 0; i < n; ++i) s[i] = K.Side(hOrig[c[i]], line);
            // the two zero vertices: z1 between the negative and the positive run, z2 after the positive run
            int i1 = -1, i2 = -1;
            for (int i = 0; i < n; ++i) {
                if (s[i] != 0) continue;
                int prev = s[(i + n - 1) % n], next = s[(i + 1) % n];
                if (prev < 0 && next > 0) i1 = i;
                else if (prev > 0 && next < 0) i2 = i;
            }
            if (i1 < 0 || i2 < 0)
                throw new InvalidOperationException("SlopeMap: face is not convex");
            int z1out = c[i1], z1in = c[(i1 + n - 1) % n], z2out = c[i2], z2in = c[(i2 + n - 1) % n];
            int g = fEdge.Count;
            fEdge.Add(-1); fLabel.Add(fLabel[f]); fDomain.Add(fDomain[f]); fClip.Add(fClip[f]); fQt.Add(-1); fAlive.Add(true); fBox.Add(AxisAlignedBox2d.Empty);
            int n1 = new_half_edge(hOrig[z1out], f, line);      // z1 -> z2, in neg (f)
            int n2 = new_half_edge(hOrig[z2out], g, line);      // z2 -> z1, in pos (g)
            hTwin[n1] = n2; hTwin[n2] = n1;
            hNext[z1in] = n1; hPrev[n1] = z1in; hNext[n1] = z2out; hPrev[z2out] = n1;
            hNext[z2in] = n2; hPrev[n2] = z2in; hNext[n2] = z1out; hPrev[z1out] = n2;
            fEdge[f] = n1;
            fEdge[g] = n2;
            int h = n2;
            do { hFace[h] = g; h = hNext[h]; } while (h != n2);
            qt_update(f);
            qt_update(g);
            neg = f; pos = g; chord = n1;
            return true;
        }

        public void LabelDomain(int cap)
        {
            owner[cap] = -1;
            MaxGradient = Math.Max(MaxGradient, K.GradientBound(cap));
            for (int f = 0; f < fEdge.Count; ++f) fLabel[f] = fDomain[f] ? cap : -1;
        }

        // ---------------------------------------------------------------- inserting a piece

        /// <summary>
        /// the faces where F_k = max of the piece's planes is lower than their label get the piece's planes
        /// (ties keep the earlier label). A, B: the piece's (lowered) end points; zmin, slb: F_k &gt;= zmin + slb * distance
        /// to the segment (the prefilter); reach: no effect beyond it.
        /// </summary>
        public void InsertPiece(int k, List<int> strip, List<int> fanA, List<double> angA, List<int> fanB, List<double> angB,
                                Vector3d A, Vector3d B, double zmin, double slb, AxisAlignedBox2d reach, double theta, int toe = -1)
        {
            ordered = null;
            foreach (int p in strip) owner[p] = k;
            foreach (int p in fanA) owner[p] = k;
            foreach (int p in fanB) owner[p] = k;
            // (the labels a face can have: the cap and the planes of the pieces inserted so far, this one's included)
            bound_gradients(strip); bound_gradients(fanA); bound_gradients(fanB);
            AxisAlignedBox2d reachLoc = to_local_outward(reach);
            Vector2d aLoc = to_local(A.xy), bLoc = to_local(B.xy);
            var hits = hitBuffer;
            hits.Clear();
            qt.QueryRectangle(reachLoc, hits);
            // (the live domain faces of the hits, each once, in ascending id: a stamp per face instead of Distinct and OrderBy)
            if (faceStamp.Length < fEdge.Count) Array.Resize(ref faceStamp, 2 * fEdge.Count);
            ++stampNow;
            var faces = faceBuffer;
            faces.Clear();
            foreach (int id in hits) {
                int f = qtFace[id];
                if (f >= 0 && fAlive[f] && fDomain[f] && faceStamp[f] != stampNow && excluded[fClip[f]].Contains(toe) == false) { faceStamp[f] = stampNow; faces.Add(f); }
            }
            faces.Sort();
            var relevant = new List<int>();
            foreach (int f in faces) {
                int label = fLabel[f];
                // the same prefilter on the face's box first (no cycle): the box's highest corner bounds the plane over
                // the face from above, its distance to the segment bounds the face's from below, so it skips no face
                // the test below keeps; except a face narrower than the rounding, whose approximate corners are one
                // point: the polygon test below takes its distance as 0 (a degenerate polygon counts as containing the
                // segment's end), the box (which contains the face, its expansion exceeds the error of Approx) does not
                {
                    AxisAlignedBox2d bb = fBox[f];
                    double upperB = double.MinValue;
                    for (int i = 0; i < 4; ++i) { Vector2d q = bb.GetCorner(i); upperB = Math.Max(upperB, K.ApproxHeightLocal(label, q.x, q.y)); }
                    double dminB = box_segment_distance(bb, aLoc, bLoc);
                    double lowerB = zmin + slb * dminB;
                    double sizeB = bb.Diagonal.Length;
                    if (NoPrefilters == false && lowerB > upperB + 1e-9 * (Math.Abs(upperB) + Math.Abs(lowerB) + slb * (sizeB + dminB)))
                        continue;
                }
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[f], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                // prefilter (conservative): F_k over the face is at least zmin + slb * dmin, with the corners' error
                double upper = double.MinValue;
                foreach (var q in pos) upper = Math.Max(upper, K.ApproxHeightLocal(label, q.x, q.y));
                if (NoPrefilters == false && prefilter_skips(pos, upper, zmin, slb, aLoc, bLoc, MaxGradient))
                    continue;
                relevant.Clear();
                relevant.AddRange(strip);
                add_sector(relevant, fanB, angB, B.xy, pos, theta);
                add_sector(relevant, fanA, angA, A.xy, pos, theta);
                set_sectors(strip, theta, fanB, angB, B.xy, fanA, angA, A.xy);
                insert_into(f, label, relevant);
            }
        }

        /// <summary>
        /// the second prefilter of InsertPiece (conservative): a face with the approximate corners pos, whose label is at
        /// most 'upper' at them, is skipped if the piece (at least zmin + slb x the distance to the segment AB) is higher
        /// everywhere on it. The corners are within e = 4e-12 (|x| + |y|) (+ the smallest double) of the exact ones
        /// (ExactSlopeKernel.Approx / ApproxLocal): the distance is taken e shorter, and the label's height at a corner may be off by
        /// maxGradient x e. Without both, a face smaller than e (at an apex where many planes meet) was skipped by its
        /// approximate distance alone, although the piece is lower there, and differently at different scales
        /// </summary>
        internal static bool prefilter_skips(List<Vector2d> pos, double upper, double zmin, double slb, Vector2d A, Vector2d B, double maxGradient)
        {
            double e = 0;
            foreach (var q in pos) e = Math.Max(e, Math.Abs(q.x) + Math.Abs(q.y));
            e = 4e-12 * e + double.Epsilon;
            double dmin = poly_segment_distance(pos, A, B);
            double lowerF = zmin + slb * Math.Max(0, dmin - e);
            double size = 0;
            foreach (var q in pos) size = Math.Max(size, q.Distance(pos[0]));
            return lowerF > upper + maxGradient * e + 1e-9 * (Math.Abs(upper) + Math.Abs(lowerF) + slb * (size + dmin));
        }

        /// <summary>
        /// A convex polygon piece (a ramp's road part, docs/internal/design/TERRAIN_RAMPS.md): F = max(the road plane, the walls'
        /// strip planes, the corner fans), which is the road plane on the polygon and its slope cone outside. The faces
        /// where F is lower than their label get its planes, as InsertPiece does; the road plane is owned by roadOwner,
        /// the wall planes by wallOwner. zmin, slb: F &gt;= zmin + slb * distance to the polygon (its box bounds the
        /// distance from below, the prefilter); reach: no effect beyond it.
        /// </summary>
        public void InsertPolygonPiece(int roadOwner, int wallOwner, int roadPlane, List<int> walls, List<Vector2d> apexes,
                                       List<List<int>> fans, List<List<double>> angles, AxisAlignedBox2d polyBox, double zmin,
                                       double slb, AxisAlignedBox2d reach, double theta)
        {
            InsertPolygonPiece(roadOwner, wallOwner, roadPlane, walls, apexes, fans, angles, polyBox, zmin, slb, reach, theta, null);
        }

        /// <summary> InsertPolygonPiece with the polygon (counter-clockwise, its corners: apexes) for the distance prefilter </summary>
        public void InsertPolygonPiece(int roadOwner, int wallOwner, int roadPlane, List<int> walls, List<Vector2d> apexes,
                                       List<List<int>> fans, List<List<double>> angles, AxisAlignedBox2d polyBox, double zmin,
                                       double slb, AxisAlignedBox2d reach, double theta, List<Vector2d> polygon)
        {
            ordered = null;
            owner[roadPlane] = roadOwner;
            foreach (int p in walls) owner[p] = wallOwner;
            foreach (var l in fans) foreach (int p in l) owner[p] = wallOwner;
            // (the labels a face can have include these planes from now on)
            bound_gradients(new List<int> { roadPlane }); bound_gradients(walls); foreach (var l in fans) bound_gradients(l);
            AxisAlignedBox2d reachLoc = to_local_outward(reach);
            AxisAlignedBox2d polyBoxLoc = to_local_outward(polyBox);
            List<Vector2d> polygonLoc = null;
            if (polygon != null) {
                if (K.Origin.x == 0 && K.Origin.y == 0) polygonLoc = polygon;
                else {
                    polygonLoc = new List<Vector2d>(polygon.Count);
                    for (int i = 0; i < polygon.Count; ++i) polygonLoc.Add(to_local(polygon[i]));
                }
            }
            var hits = hitBuffer;
            hits.Clear();
            qt.QueryRectangle(reachLoc, hits);
            if (faceStamp.Length < fEdge.Count) Array.Resize(ref faceStamp, 2 * fEdge.Count);
            ++stampNow;
            var faces = faceBuffer;
            faces.Clear();
            foreach (int id in hits) {
                int f = qtFace[id];
                if (f >= 0 && fAlive[f] && fDomain[f] && faceStamp[f] != stampNow) { faceStamp[f] = stampNow; faces.Add(f); }
            }
            faces.Sort();
            var relevant = new List<int>();
            foreach (int f in faces) {
                int label = fLabel[f];
                AxisAlignedBox2d bb = fBox[f];
                double upperB = double.MinValue;
                for (int i = 0; i < 4; ++i) { Vector2d q = bb.GetCorner(i); upperB = Math.Max(upperB, K.ApproxHeightLocal(label, q.x, q.y)); }
                // (the distance of the boxes is at most the distance of the face to the polygon)
                double dx = Math.Max(Math.Max(polyBoxLoc.Min.x - bb.Max.x, bb.Min.x - polyBoxLoc.Max.x), 0);
                double dy = Math.Max(Math.Max(polyBoxLoc.Min.y - bb.Max.y, bb.Min.y - polyBoxLoc.Max.y), 0);
                double dminB = Math.Sqrt(dx * dx + dy * dy);
                double lowerB = zmin + slb * dminB;
                if (NoPrefilters == false && lowerB > upperB + 1e-9 * (Math.Abs(upperB) + Math.Abs(lowerB) + slb * (bb.Diagonal.Length + polyBoxLoc.Diagonal.Length + dminB)))
                    continue;
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[f], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                if (polygonLoc != null && NoPrefilters == false) {
                    // the prefilter on the face's approximate corners (as InsertPiece's): the distance of the face to the
                    // polygon taken e shorter, the label's heights at the corners off by at most MaxGradient e
                    double upper = double.MinValue, e = 0;
                    foreach (var q in pos) { upper = Math.Max(upper, K.ApproxHeightLocal(label, q.x, q.y)); e = Math.Max(e, Math.Abs(q.x) + Math.Abs(q.y)); }
                    e = 4e-12 * e + double.Epsilon;
                    double dmin = poly_poly_distance(pos, polygonLoc);
                    double lowerF = zmin + slb * Math.Max(0, dmin - e);
                    double size = 0;
                    foreach (var q in pos) size = Math.Max(size, q.Distance(pos[0]));
                    if (lowerF > upper + MaxGradient * e + 1e-9 * (Math.Abs(upper) + Math.Abs(lowerF) + slb * (size + polyBoxLoc.Diagonal.Length + dmin)))
                        continue;
                }
                relevant.Clear();
                relevant.Add(roadPlane);
                relevant.AddRange(walls);
                for (int i = 0; i < apexes.Count; ++i) add_sector(relevant, fans[i], angles[i], apexes[i], pos, theta);
                sectorFixed.Clear(); sectorFixed.Add(roadPlane); sectorFixed.AddRange(walls);
                sectorFans.Clear();
                for (int i = 0; i < apexes.Count; ++i) sectorFans.Add((fans[i], angles[i], apexes[i]));
                sectorTheta = theta;
                insert_into(f, label, relevant);
            }
        }

        // the distance of two convex counter-clockwise polygons (approximate, as poly_segment_distance): 0 if one contains a
        // corner of the other or their edges cross
        static double poly_poly_distance(List<Vector2d> a, List<Vector2d> b)
        {
            foreach (Vector2d p in a) if (inside_convex(b, p)) return 0;
            foreach (Vector2d p in b) if (inside_convex(a, p)) return 0;
            double d = double.MaxValue;
            for (int i = 0; i < b.Count; ++i) {
                double di = poly_segment_distance(a, b[i], b[(i + 1) % b.Count]);
                if (di == 0) return 0;
                d = Math.Min(d, di);
            }
            return d;
        }

        static bool inside_convex(List<Vector2d> poly, Vector2d p)
        {
            if (poly.Count < 3) return false;
            for (int i = 0; i < poly.Count; ++i)
                if (cross(poly[(i + 1) % poly.Count] - poly[i], p - poly[i]) < 0) return false;
            return true;
        }

        readonly List<int> hitBuffer = new List<int>(), faceBuffer = new List<int>();
        int[] faceStamp = new int[0];
        int stampNow;
        readonly List<Vector2d> prefilterPos = new List<Vector2d>();
        readonly List<int> prefilterVerts = new List<int>();

        internal void add_sector(List<int> relevant, List<int> fan, List<double> ang, Vector2d apex, List<Vector2d> pos, double theta)
        {
            if (fan.Count == 0) return;
            if (NoPrefilters) { relevant.AddRange(fan); return; }
            Vector2d apexLoc = to_local(apex);
            double refAngle = double.NaN, lo = 0, hi = 0;
            for (int i = 0; i < pos.Count; ++i) {
                Vector2d q = pos[i];
                Vector2d d = q - apexLoc;
                // (a corner at the apex (exact) has no direction: the corners next to it bound the face's. A corner near
                // it: its approximate position (within 1e-12 of its coordinates, ApproxLocal) gives its direction within
                // 0.1 theta only from a distance of 1e-11 / theta of the coordinates; nearer, all of the fan)
                if (d.x == 0 && d.y == 0 && K.IsAt(prefilterVerts[i], apex)) continue;
                double near = 1e-11 * (Math.Abs(q.x) + Math.Abs(q.y) + Math.Abs(apexLoc.x) + Math.Abs(apexLoc.y)) / theta;
                if (d.Length < near) { relevant.AddRange(fan); return; }
                double a = CoreMath.Atan2(d.y, d.x);
                if (double.IsNaN(refAngle)) { refAngle = a; continue; }
                double r = wrap(a - refAngle);
                lo = Math.Min(lo, r); hi = Math.Max(hi, r);
            }
            if (double.IsNaN(refAngle)) { relevant.AddRange(fan); return; }
            if (hi - lo > Math.PI - 4 * theta) { relevant.AddRange(fan); return; }
            // centred on the sector, so that the window never wraps (its half width is below pi / 2 + 2 theta)
            double mid = refAngle + 0.5 * (lo + hi), half = 0.5 * (hi - lo) + 2 * theta;
            // (and the first plane beyond each end of the window: the fan's planes are tangent planes of one cone at the apex, so
            // in a direction the highest is the nearest in angle on either side. Where the fan has a gap wider than the margin
            // (the design side between its end planes, or directions left out next to a wall), the nearest one lies outside the
            // window, and leaving it out lowered the piece there: #1530)
            int below = -1, above = -1;
            double dBelow = double.MaxValue, dAbove = double.MaxValue;
            for (int i = 0; i < fan.Count; ++i) {
                double w = wrap(ang[i] - mid);
                if (Math.Abs(w) <= half) { relevant.Add(fan[i]); continue; }
                // (beyond the upper end: w - half > 0 going up from mid; beyond the lower end: going down)
                double up = w > half ? w - half : w + 2 * Math.PI - half, down = w < -half ? -half - w : 2 * Math.PI - half - w;
                if (up < dAbove) { dAbove = up; above = i; }
                if (down < dBelow) { dBelow = down; below = i; }
            }
            if (above >= 0) relevant.Add(fan[above]);
            if (below >= 0 && below != above) relevant.Add(fan[below]);
        }


        static double wrap(double a)
        {
            while (a > Math.PI) a -= 2 * Math.PI;
            while (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        // the distance of the box to the segment ab (0 if they meet), approximate as poly_segment_distance
        static double box_segment_distance(AxisAlignedBox2d box, Vector2d a, Vector2d b)
        {
            if (box.Contains(a) || box.Contains(b)) return 0;
            double d = Math.Min(point_box_distance(box, a), point_box_distance(box, b));
            var s = new Segment2d(a, b);
            for (int i = 0; i < 4; ++i) {
                Vector2d p = box.GetCorner(i), q = box.GetCorner((i + 1) % 4);
                if (segments_cross(a, b, p, q)) return 0;
                d = Math.Min(d, Math.Sqrt(s.DistanceSquared(p)));
            }
            return d;
        }

        static double point_box_distance(AxisAlignedBox2d box, Vector2d p)
        {
            double dx = Math.Max(Math.Max(box.Min.x - p.x, p.x - box.Max.x), 0), dy = Math.Max(Math.Max(box.Min.y - p.y, p.y - box.Max.y), 0);
            return Math.Sqrt(dx * dx + dy * dy);
        }

        static double poly_segment_distance(List<Vector2d> poly, Vector2d a, Vector2d b)
        {
            // inside (convex, counter-clockwise): 0
            bool inside = true;
            for (int i = 0; i < poly.Count && inside; ++i) {
                Vector2d p = poly[i], q = poly[(i + 1) % poly.Count];
                if (cross(q - p, a - p) < 0) inside = false;
            }
            if (inside) return 0;
            double d = double.MaxValue;
            var s = new Segment2d(a, b);
            for (int i = 0; i < poly.Count; ++i) {
                var e = new Segment2d(poly[i], poly[(i + 1) % poly.Count]);
                d = Math.Min(d, Math.Sqrt(s.DistanceSquared(poly[i])));
                d = Math.Min(d, Math.Sqrt(e.DistanceSquared(a)));
                d = Math.Min(d, Math.Sqrt(e.DistanceSquared(b)));
                if (segments_cross(a, b, poly[i], poly[(i + 1) % poly.Count])) return 0;
            }
            return d;
        }

        static double cross(Vector2d u, Vector2d v) { return u.x * v.y - u.y * v.x; }

        static bool segments_cross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double o1 = cross(b - a, c - a), o2 = cross(b - a, d - a), o3 = cross(d - c, a - c), o4 = cross(d - c, b - c);
            return o1 * o2 <= 0 && o3 * o4 <= 0;
        }

        // the sector context of the piece being inserted (InsertPiece, InsertPolygonPiece): the planes every part takes, the fans
        readonly List<int> sectorFixed = new List<int>();
        readonly List<(List<int> fan, List<double> ang, Vector2d apex)> sectorFans = new List<(List<int>, List<double>, Vector2d)>();
        double sectorTheta;
        /// <summary> tests: filter the planes per part of a face by its sector (default); false: every part takes every plane of the face </summary>
        internal bool PartSectors = true;
        /// <summary> tests: no prefilter and no fan sectors in the insertion (every face the reach box meets is clipped exactly with every plane: the reference labels) </summary>
        internal bool NoPrefilters;

        void set_sectors(List<int> strip, double theta, List<int> fanB, List<double> angB, Vector2d b, List<int> fanA, List<double> angA, Vector2d a)
        {
            sectorFixed.Clear(); sectorFixed.AddRange(strip);
            sectorFans.Clear();
            sectorFans.Add((fanB, angB, b)); sectorFans.Add((fanA, angA, a));
            sectorTheta = theta;
        }

        readonly List<int> partPlanes = new List<int>();

        bool part_allows(Dictionary<int, HashSet<int>> allowed, int g, int p)
        {
            if (PartSectors == false) return true;
            HashSet<int> set;
            if (allowed.TryGetValue(g, out set) == false) {
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[g], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                partPlanes.Clear();
                partPlanes.AddRange(sectorFixed);
                foreach (var fa in sectorFans) add_sector(partPlanes, fa.fan, fa.ang, fa.apex, pos, sectorTheta);
                set = new HashSet<int>(partPlanes);
                allowed[g] = set;
            }
            return set.Contains(p);
        }

        void insert_into(int f, int label, List<int> planes)
        {
            // W = f ∩ {P_j < label for all j}, clipped virtually first, so that f is only split if W is not empty
            // (the corners and the lines of the edges from them, walked in place into lists of the right size)
            int n = 0;
            { int h0 = fEdge[f], h = h0; do { ++n; h = hNext[h]; if (n > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0); }
            var verts = new List<int>(n + 2);
            var elines = new List<int>(n + 2);
            { int h0 = fEdge[f], h = h0; do { verts.Add(hOrig[h]); elines.Add(hLine[h]); h = hNext[h]; } while (h != h0); }
            // (a plane the same as the label's, a line that is zero everywhere: F_k equals the label where it is the
            // maximum; the lower plane id wins the tie, so that the labels do not depend on the order of the pieces)
            var applied = new List<int>();
            int tied = int.MaxValue;
            foreach (int p in planes) {
                int line = K.PlaneLine(p, label);
                int r = clip(ref verts, ref elines, line);
                if (r < 0)
                    return;     // empty
                if (r == 0) { tied = Math.Min(tied, p); continue; }
                applied.Add(line);
            }
            if (tied < int.MaxValue && tied > label)
                return;
            // replay the lines that bound W, in order
            var bounding = new HashSet<int>(elines);
            int cur = f;
            foreach (int line in applied) {
                if (bounding.Contains(line) == false) continue;
                int neg, pos, chord;
                split_face(cur, line, out neg, out pos, out chord);
                if (neg < 0) throw new InvalidOperationException("SlopeMap: replay");
                cur = neg;
            }
            // W gets the maximum of the planes (incremental: the parts where the next plane is higher)
            var parts = new List<int>() { cur };
            fLabel[cur] = planes[0];
            // (each part takes only the planes that can be the piece's maximum on it: the fixed ones and the fan planes of its own
            // sector, add_sector on the part's corners. A part lies in the face, so its window lies in the face's, and a fan plane
            // outside the part's window is below one inside it there: the maximum, and so every label, is the same as with all
            // planes; only the splits by planes that lose at once are left out)
            var allowed = new Dictionary<int, HashSet<int>>();
            for (int i = 1; i < planes.Count; ++i) {
                int p = planes[i];
                var next = new List<int>();
                foreach (int g in parts) {
                    if (part_allows(allowed, g, p) == false) { next.Add(g); continue; }
                    int neg, pos, chord;
                    if (split_face(g, K.PlaneLine(p, fLabel[g]), out neg, out pos, out chord)) allowed.Remove(g);
                    if (neg >= 0) next.Add(neg);
                    if (pos >= 0) {
                        // all zero: the same plane, the lower id
                        if (neg >= 0 || all_positive(pos, K.PlaneLine(p, fLabel[pos])))
                            fLabel[pos] = p;
                        else
                            fLabel[pos] = Math.Min(p, fLabel[pos]);
                        next.Add(pos);
                    }
                }
                parts = next;
            }
            if (Compacting) touched.AddRange(parts);
        }

        bool all_positive(int f, int line)
        {
            bool any = false;
            foreach (int h in cycle(f)) {
                int s = K.Side(hOrig[h], line);
                if (s < 0) return false;
                if (s > 0) any = true;
            }
            return any;
        }

        // keep the part of the polygon where the line is negative or zero: -1 if no corner is negative (nothing is
        // left, or a line zero at every corner, of two planes that are the same, which leaves the polygon as it is: 0)
        int clip(ref List<int> verts, ref List<int> elines, int line)
        {
            int n = verts.Count;
            var s = new int[n];
            bool anyNeg = false, anyPos = false;
            for (int i = 0; i < n; ++i) {
                s[i] = K.Side(verts[i], line);
                if (s[i] < 0) anyNeg = true; else if (s[i] > 0) anyPos = true;
            }
            if (anyNeg == false) return anyPos ? -1 : 0;
            if (anyPos == false) return 1;
            // (vertex, line of the edge from it) of the part where the line is negative or zero
            var nv = new List<int>(n + 2); var nl = new List<int>(n + 2);
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                if (s[i] <= 0) {
                    nv.Add(verts[i]);
                    nl.Add((s[j] > 0 && s[i] == 0) ? line : elines[i]);    // leaving at a vertex on the line: along it
                    if (s[i] < 0 && s[j] > 0) {
                        nv.Add(K.Crossing(elines[i], line));               // leaving inside the edge
                        nl.Add(line);
                    }
                } else if (s[j] < 0) {
                    nv.Add(K.Crossing(elines[i], line));                   // entering inside the edge
                    nl.Add(elines[i]);
                }
            }
            verts = nv; elines = nl;
            return 1;
        }

        // the faces insert_into labelled since the last Compact (while Compacting)
        readonly List<int> touched = new List<int>();

        // the toe ends that the end limits of other toes go through (limits_through_ends)
        readonly HashSet<int> straightCorners = new HashSet<int>();
        internal List<StraightPoint> StraightPoints = new List<StraightPoint>();
        /// <summary> per end (toe, point) of an open toe that a straight stretch of several segments ends at: the stretch, first to last point </summary>
        internal Dictionary<Index2i, Vector2d> StraightEnds = new Dictionary<Index2i, Vector2d>();

        // the half-edges out of the origin of e (all of them: around the box boundary from one outside half-edge to
        // the other)
        readonly List<int> outBuffer = new List<int>();

        /// <summary> Realize: per vertex of the mesh, the planes of its faces, and whether it lies on a toe or a lateral limit </summary>
        public readonly List<List<int>> OutLabels = new List<List<int>>();
        public readonly List<bool> OnBarrier = new List<bool>();
        /// <summary> Realize: the barriers (toe segments first, then the lateral limits) through each rounded position on one </summary>
        public readonly Dictionary<Vector2d, List<int>> BarriersAt = new Dictionary<Vector2d, List<int>>();
    }
}
