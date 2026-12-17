using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace TetCdtReference
{
    public enum FMutant { None, Skip, Centroid, NoSegCheck, OffPlaneBlind, TieAlwaysEncroached, AlwaysRefine, NoTie, StopOneOrder, CentreOffPlane, NoObtuse }

    /// <summary>Facet recovery of the reference CDT (milestone 2; pre-registration: issue 2736, "Step 1, milestone 2"): the classical conforming-Delaunay
    /// route (Shewchuk 2002, Terminator/Pyramid facet rule, papers only). Per input triangle the points that lie in the closed triangle are
    /// collected (input points, Steiner points of the segments, Steiner points of earlier facet steps). Every triple of them with an empty open circumcircle
    /// is a triangle of some 2D Delaunay triangulation of the facet; it is "encroached" when a point outside the facet lies strictly inside its
    /// circumball (centre in the facet plane), or exactly on it unless the triple is a face of the tetrahedralization in both insertion orders (the tie rule of
    /// milestone 1; the registration said "in or on the closed ball", which would split every cube face, see the PR text). An encroached triple makes
    /// its exact rational circumcentre a new point, unless the centre lies outside the facet or strictly inside the open diametral ball of some
    /// sub-segment (a point on a sub-segment counts): then that sub-segment is split instead (the shell rule of milestone 1). Segment recovery is re-run after every
    /// insertion. Termination is NOT proven (the classical proof needs input angles of at least 90 degrees between facets and a quality bound); the loop is bounded by Recovery.Cap.</summary>
    public static class Facets
    {
        public static FMutant Mutation = FMutant.None;

        public sealed class Unresolved : Exception { public Unresolved(string m) : base(m) { } }

        internal sealed class Facet
        {
            public int A, B, C; public Pt E;   // E: an integer point off the facet plane (a + normal), for the in-plane edge tests
        }

        internal static Facet MakeFacet(IList<Pt> p, (int, int, int) t)
        {
            Pt a = p[t.Item1], b = p[t.Item2], c = p[t.Item3];
            if (!a.W.IsOne || !b.W.IsOne || !c.W.IsOne) throw new ArgumentException("integer input triangles only");
            BigInteger ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z, vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z;
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            if (nx.IsZero && ny.IsZero && nz.IsZero) throw new InvalidPlc("degenerate input triangle");
            return new Facet { A = t.Item1, B = t.Item2, C = t.Item3, E = new Pt(a.X + nx, a.Y + ny, a.Z + nz, 1) };
        }

        /// <summary>Position of q relative to the closed triangle: 2 = strictly inside, 1 = in the relative boundary, 0 = not in the closed triangle or not in its plane.</summary>
        public static int Locate(IList<Pt> p, Pt a, Pt b, Pt c, Pt e, Pt q)
        {
            if (Pt.Orient(a, b, c, q) != 0) return 0;
            // side of the other vertex w.r.t. the plane through an edge perpendicular to the facet gives the inside
            int s1 = Pt.Orient(a, b, e, q) * Math.Sign(Pt.Orient(a, b, e, c));
            int s2 = Pt.Orient(b, c, e, q) * Math.Sign(Pt.Orient(b, c, e, a));
            int s3 = Pt.Orient(c, a, e, q) * Math.Sign(Pt.Orient(c, a, e, b));
            if (s1 < 0 || s2 < 0 || s3 < 0) return 0;
            return s1 > 0 && s2 > 0 && s3 > 0 ? 2 : 1;
        }

        /// <summary>The exact circumcentre of a non-degenerate triangle (in its plane).</summary>
        public static Pt Circumcentre(Pt a, Pt b, Pt c)
        {
            var (bx, by, bz, d1) = Sub(a, b);     // components of b - a over d1 = a.W * b.W
            var (cx, cy, cz, d2) = Sub(a, c);
            BigInteger s = d1 * d2;
            BigInteger ux = bx * d2, uy = by * d2, uz = bz * d2, vx = cx * d1, vy = cy * d1, vz = cz * d1;   // (b-a) * s and (c-a) * s
            BigInteger[] u = { ux, uy, uz }, v = { vx, vy, vz };
            var n = Cross(u, v);
            BigInteger nn = Dot(n, n);
            if (nn.IsZero) throw new ArgumentException("degenerate triangle");
            // offset = (|v|^2 (u x v) x u + |u|^2 v x (u x v)) / (2 |u x v|^2), in the units of u and v
            var t1 = Cross(n, u); var t2 = Cross(v, n);
            BigInteger vv = Dot(v, v), uu = Dot(u, u);
            BigInteger[] num = { vv * t1[0] + uu * t2[0], vv * t1[1] + uu * t2[1], vv * t1[2] + uu * t2[2] };
            BigInteger den = 2 * nn * s;   // offset / s in real units
            return new Pt(a.X * den + num[0] * a.W, a.Y * den + num[1] * a.W, a.Z * den + num[2] * a.W, a.W * den);
        }
        static (BigInteger, BigInteger, BigInteger, BigInteger) Sub(Pt a, Pt b)
        {
            return (b.X * a.W - a.X * b.W, b.Y * a.W - a.Y * b.W, b.Z * a.W - a.Z * b.W, a.W * b.W);
        }
        static BigInteger[] Cross(BigInteger[] a, BigInteger[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }
        static BigInteger Dot(BigInteger[] a, BigInteger[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

        /// <summary>Sign of |p - c|^2 - |a - c|^2 (negative: p strictly inside the ball with centre c through a).</summary>
        public static int BallSign(Pt c, Pt a, Pt p)
        {
            var (px, py, pz, dp) = Sub(c, p); var (ax, ay, az, da) = Sub(c, a);
            BigInteger lp = px * px + py * py + pz * pz, la = ax * ax + ay * ay + az * az;
            return (lp * da * da).CompareTo(la * dp * dp);
        }

        /// <summary>Is the point strictly inside the open diametral ball of u, v (exact: (p-u).(p-v) &lt; 0)?</summary>
        static bool InDiametral(Pt u, Pt v, Pt p)
        {
            var (ax, ay, az, _) = Sub(p, u); var (bx, by, bz, _) = Sub(p, v);
            return (ax * bx + ay * by + az * bz).Sign < 0;
        }

        public static FacetResult Run(IList<Pt> input, IList<(int u, int v)> segs, IList<(int a, int b, int c)> tris)
        {
            var st = Recovery.Begin(input, segs);
            var facets = tris.Select(t => MakeFacet(input, t)).ToList();
            // every triangle edge must be an input segment (the caller gives a PLC); checked here, not assumed
            foreach (var f in facets)
                foreach (var (x, y) in new[] { (f.A, f.B), (f.B, f.C), (f.C, f.A) })
                    if (!segs.Any(s => (s.u == x && s.v == y) || (s.u == y && s.v == x))) throw new InvalidPlc("a triangle edge is not an input segment");
            CheckPlc(input, segs, tris);
            int actions = 0;
            for (;;)
            {
                Recovery.Fix(st);
                if (!Step(st, facets)) break;
                actions++;
            }
            var r = Recovery.Finish(st);
            return new FacetResult { Points = r.Points, Chains = r.Chains, InputCount = r.InputCount, Actions = actions };
        }

        /// <summary>Exact PLC check for integer input: no input segment meets an input triangle except in a vertex that is an endpoint of the segment and a vertex of the
        /// triangle, or along an edge of the triangle that the segment is. Since every triangle edge is an input segment, this covers a segment piercing a facet and two
        /// triangles crossing. A segment lying in the plane of a triangle (not its edge) is rejected when an endpoint is inside the triangle or on its boundary without being a vertex, or both endpoints are in the closed triangle; a free segment that ends inside an edge of a triangle is rejected too (stricter than a PLC needs);
        /// a coplanar segment that leaves from a vertex through the interior, or crosses an edge from outside, is not detected; two coplanar triangles that overlap without a vertex of one inside the other (a star of David) are not detected: stated limit.</summary>
        public static void CheckPlc(IList<Pt> pts, IList<(int u, int v)> segs, IList<(int a, int b, int c)> tris)
        {
            if (pts.Any(q => !q.W.IsOne)) throw new ArgumentException("integer input points only");
            foreach (var t in tris)
            {
                if (System.Diagnostics.Stopwatch.GetTimestamp() > Recovery.Deadline) throw new DeadlineExceeded("PLC check");
                var f = MakeFacet(pts, t);
                Pt a = pts[f.A], b = pts[f.B], c = pts[f.C];
                BigInteger nx = f.E.X - a.X, ny = f.E.Y - a.Y, nz = f.E.Z - a.Z;
                var vert = new HashSet<int> { f.A, f.B, f.C };
                foreach (var (u, v) in segs)
                {
                    if (vert.Contains(u) && vert.Contains(v)) continue;   // an edge of the triangle
                    Pt pu = pts[u], pv = pts[v];
                    BigInteger du = (pu.X - a.X) * nx + (pu.Y - a.Y) * ny + (pu.Z - a.Z) * nz, dv = (pv.X - a.X) * nx + (pv.Y - a.Y) * ny + (pv.Z - a.Z) * nz;
                    if (du.Sign * dv.Sign > 0) continue;   // strictly on one side
                    if (du.IsZero && dv.IsZero)
                    {
                        int lu = Locate(pts, a, b, c, f.E, pu), lv = Locate(pts, a, b, c, f.E, pv);
                        bool uVert = vert.Contains(u), vVert = vert.Contains(v);
                        // a coplanar segment (not a triangle edge) is rejected when an endpoint is inside the triangle or on its boundary without being a vertex of it, or both are in it
                        if (lu == 2 || lv == 2 || (lu > 0 && lv > 0) || (lu == 1 && !uVert) || (lv == 1 && !vVert))
                            throw new InvalidPlc("segment " + u + "-" + v + " lies in triangle " + f.A + "," + f.B + "," + f.C);
                        continue;   // a coplanar segment that starts at a vertex and leaves the triangle through its interior, or crosses an edge from outside, is not detected (stated limit)
                    }
                    Pt x;
                    if (du.IsZero) x = pu; else if (dv.IsZero) x = pv; else x = Pt.Lerp(pu, pv, du, du - dv);
                    if (Locate(pts, a, b, c, f.E, x) == 0) continue;
                    // meeting point inside the closed triangle: allowed only at a shared endpoint that is a vertex of the triangle
                    bool shared = (x.Equals(pu) && vert.Contains(u)) || (x.Equals(pv) && vert.Contains(v));
                    if (!shared) throw new InvalidPlc("segment " + u + "-" + v + " meets triangle " + f.A + "," + f.B + "," + f.C + " at " + x);
                }
            }
        }

        /// <summary>One facet step: finds the first encroached triple (facets and triples in index order) and acts on it. Returns false when none is encroached.</summary>
        static bool Step(Recovery.State st, List<Facet> facets)
        {
            if (Mutation == FMutant.Skip) return false;
            var pts = st.Pts;
            Dt3 d1 = null, d2 = null;
            foreach (var f in facets)
            {
                // stop rule: a facet whose area is already covered, in both insertion orders, by faces of the tetrahedralization is recovered; refining it further
                // only adds points (a convex hull in general position never lacks a facet). Only facets that are missing get refined.
                if (Mutation != FMutant.AlwaysRefine)
                {
                    if (d1 == null) { d1 = new Dt3(pts); d2 = new Dt3(pts, Enumerable.Range(0, pts.Count).Reverse().ToList()); }
                    var c1 = Coverage(pts, f, d1); var c2 = Coverage(pts, f, d2);
                    if (Cmp(c1.sum, c1.total) == 0 && (Mutation == FMutant.StopOneOrder || Cmp(c2.sum, c2.total) == 0)) continue;
                }
                Pt a = pts[f.A], b = pts[f.B], c = pts[f.C];
                var members = Enumerable.Range(0, pts.Count).Where(i => Locate(pts, a, b, c, f.E, pts[i]) > 0).ToList();
                var isMember = new HashSet<int>(members);
                for (int x = 0; x < members.Count; x++)
                    for (int y = x + 1; y < members.Count; y++)
                        for (int z = y + 1; z < members.Count; z++)
                        {
                            int i = members[x], j = members[y], k = members[z];
                                            if (Collinear(pts[i], pts[j], pts[k])) continue;
                            Pt cc = Circumcentre(pts[i], pts[j], pts[k]);
                            // an empty open circle among the facet points: a triangle of some 2D Delaunay triangulation
                            bool empty = true;
                            foreach (int m in members) if (m != i && m != j && m != k && BallSign(cc, pts[i], pts[m]) < 0) { empty = false; break; }
                            if (!empty) continue;
                            bool strict = false, tie = false;
                            for (int q = 0; q < pts.Count && !strict; q++)
                            {
                                if (q == i || q == j || q == k || isMember.Contains(q)) continue;
                                if (Mutation == FMutant.OffPlaneBlind) continue;
                                int sg = BallSign(cc, pts[i], pts[q]);
                                if (sg < 0) strict = true; else if (sg == 0) tie = true;
                            }
                            bool encroached = strict;
                            if (!encroached && tie)
                            {
                                if (Mutation == FMutant.NoTie) encroached = false;
                                else if (Mutation == FMutant.TieAlwaysEncroached) encroached = true;
                                else
                                {
                                    if (d1 == null) { d1 = new Dt3(pts); d2 = new Dt3(pts, Enumerable.Range(0, pts.Count).Reverse().ToList()); }
                                    encroached = !(d1.IsFace(i, j, k) && d2.IsFace(i, j, k));
                                }
                            }
                            if (!encroached) continue;
                            Act(st, f, i, j, k);
                            return true;
                        }
                // not covered, and no encroached triple: fail closed (never return an unrecovered result)
                if (Mutation != FMutant.AlwaysRefine) throw new Unresolved("facet " + f.A + "," + f.B + "," + f.C + " is not covered and no triple of its points is encroached");
            }
            return false;
        }

        static bool Collinear(Pt a, Pt b, Pt c)
        {
            var (bx, by, bz, d1) = Sub(a, b); var (cx, cy, cz, d2) = Sub(a, c);
            BigInteger[] u = { bx * d2, by * d2, bz * d2 }, v = { cx * d1, cy * d1, cz * d1 };
            var n = Cross(u, v);
            return n[0].IsZero && n[1].IsZero && n[2].IsZero;
        }

        static void Act(Recovery.State st, Facet f, int i, int j, int k)
        {
            var pts = st.Pts;
            Pt centre;
            if (Mutation == FMutant.Centroid)
                centre = new Pt(pts[i].X * pts[j].W * pts[k].W + pts[j].X * pts[i].W * pts[k].W + pts[k].X * pts[i].W * pts[j].W,
                                pts[i].Y * pts[j].W * pts[k].W + pts[j].Y * pts[i].W * pts[k].W + pts[k].Y * pts[i].W * pts[j].W,
                                pts[i].Z * pts[j].W * pts[k].W + pts[j].Z * pts[i].W * pts[k].W + pts[k].Z * pts[i].W * pts[j].W,
                                3 * pts[i].W * pts[j].W * pts[k].W);
            else centre = Circumcentre(pts[i], pts[j], pts[k]);
            if (Mutation == FMutant.CentreOffPlane) centre = new Pt(centre.X * 1000 + 0, centre.Y * 1000, centre.Z * 1000 + centre.W, centre.W * 1000);
            bool inside = Locate(pts, pts[f.A], pts[f.B], pts[f.C], f.E, centre) == 2;
            if (Recovery.Trace) Console.WriteLine("facet " + f.A + "," + f.B + "," + f.C + " encroached triple " + i + "," + j + "," + k + " centre inside " + inside + " " + centre);
            if (!inside || Mutation != FMutant.NoSegCheck)
            {
                // a sub-segment (of any input segment) that the centre encroaches is split instead; prefer the facet's own boundary when the centre is outside
                for (int s = 0; s < st.Chains.Count; s++)
                    for (int m = 0; m + 1 < st.Chains[s].Count; m++)
                        if (InDiametral(pts[st.Chains[s][m]], pts[st.Chains[s][m + 1]], centre)) { Recovery.SplitSub(st, s, m); return; }
                // an obtuse sub-triangle: its apex is strictly inside the open diametral ball of its longest edge, a sub-segment that the milestone 1 rule may have accepted as
                // a tetrahedralization edge although it is not a Gabriel edge; the lemma of the facet rule needs that encroachment. Only the three vertices of the triple count
                // (a wider scan splits every non-Gabriel sub-segment next to the facet and runs into a descent at the input vertex).
                if (!inside && Mutation != FMutant.NoObtuse)
                    for (int s = 0; s < st.Chains.Count; s++)
                        for (int m = 0; m + 1 < st.Chains[s].Count; m++)
                        {
                            Pt u = pts[st.Chains[s][m]], v = pts[st.Chains[s][m + 1]];
                            foreach (int q in new[] { i, j, k })
                                if (q != st.Chains[s][m] && q != st.Chains[s][m + 1] && InDiametral(u, v, pts[q])) { Recovery.SplitSub(st, s, m); return; }
                        }
                if (!inside) throw new Unresolved("circumcentre " + centre + " of (" + pts[i] + ", " + pts[j] + ", " + pts[k] + ") is outside facet (" + pts[f.A] + ", " + pts[f.B] + ", " + pts[f.C] + ") and encroaches no sub-segment; chains " + string.Join(" ", st.Chains.Select(ch => "[" + string.Join(",", ch) + "]")) + " points " + pts.Count);
            }
            if (st.Splits >= Recovery.Cap) throw new NotTerminated("recovery cap reached after " + Recovery.Cap + " splits");
            if (pts.Contains(centre)) throw new Unresolved("circumcentre coincides with an existing point");
            pts.Add(centre);
            st.Splits++;
            if (Recovery.Trace) Console.WriteLine("facet point p" + (pts.Count - 1) + " " + centre);
        }

        public sealed class FacetResult
        {
            public List<Pt> Points; public List<List<int>> Chains; public int InputCount; public int Actions;   // Actions: how many times the facet stage acted (point inserted or sub-segment split)
            public int Steiner { get { return Points.Count - InputCount; } }
        }

        // ---- verification ---------------------------------------------------------------------------------------------------------------

        /// <summary>Exact check: input points unmoved, segment checks of milestone 1, and per input triangle, in each of two insertion orders, the faces of the
        /// tetrahedralization whose three vertices lie in the closed triangle cover it: their areas (exact rationals, projected along the dominant normal axis) add
        /// up to the area of the triangle. Faces of one tetrahedralization have disjoint interiors, so equal area means a cover. Returns the failures.</summary>
        public static List<string> Verify(IList<Pt> input, IList<(int u, int v)> segs, IList<(int a, int b, int c)> tris, FacetResult r)
        {
            var bad = Recovery.Verify(input, segs, new RecoveryResult { Points = r.Points, Chains = r.Chains, InputCount = r.InputCount });
            // every Steiner point lies on its input segment (checked above, per chain) or inside a closed input triangle
            var onChain = new HashSet<int>(r.Chains.SelectMany(c => c));
            for (int i = r.InputCount; i < r.Points.Count; i++)
            {
                if (onChain.Contains(i)) continue;
                bool inFacet = false;
                foreach (var t in tris) { var ff = MakeFacet(input, t); if (Locate(r.Points, r.Points[ff.A], r.Points[ff.B], r.Points[ff.C], ff.E, r.Points[i]) > 0) { inFacet = true; break; } }
                if (!inFacet) bad.Add("Steiner point " + i + " lies on no segment and in no input triangle");
            }
            var dts = new List<Dt3> { new Dt3(r.Points), new Dt3(r.Points, Enumerable.Range(0, r.Points.Count).Reverse().ToList()) };
            for (int t = 0; t < tris.Count; t++)
            {
                var f = MakeFacet(input, tris[t]);
                for (int o = 0; o < dts.Count; o++)
                {
                    if (VerifyMutation == VMutant.OneOrder && o == 1) continue;
                    var (sum, total) = Coverage(r.Points, f, dts[o]);
                    bool ok = VerifyMutation == VMutant.AcceptBelow ? Cmp(sum, total) <= 0 : Cmp(sum, total) == 0;
                    if (!ok) bad.Add("triangle " + t + ", order " + o + ": the faces inside it cover area " + sum.Item1 + "/" + sum.Item2 + " of " + total.Item1 + "/" + total.Item2);
                }
            }
            return bad;
        }
        /// <summary>Exact area (twice, projected) of the faces of the tetrahedralization that lie inside the closed facet, and the area of the facet.</summary>
        static ((BigInteger, BigInteger) sum, (BigInteger, BigInteger) total) Coverage(List<Pt> pts, Facet f, Dt3 dt)
        {
            Pt a = pts[f.A], b = pts[f.B], c = pts[f.C];
            var mem = new HashSet<int>(Enumerable.Range(0, pts.Count).Where(i => Locate(pts, a, b, c, f.E, pts[i]) > 0));
            int axis = DominantAxis(a, b, c);
            var sum = (BigInteger.Zero, BigInteger.One);
            var seen = new HashSet<(int, int, int)>();
            foreach (var cell in dt.Cells)
                foreach (var fc in new[] { new[] { 0, 1, 2 }, new[] { 0, 1, 3 }, new[] { 0, 2, 3 }, new[] { 1, 2, 3 } })
                {
                    int x = cell[fc[0]] - 4, y = cell[fc[1]] - 4, z = cell[fc[2]] - 4;
                    if (x < 0 || y < 0 || z < 0 || !mem.Contains(x) || !mem.Contains(y) || !mem.Contains(z)) continue;
                    if (!seen.Add(Sorted(x, y, z))) continue;
                    sum = Add(sum, Area2(pts[x], pts[y], pts[z], axis));
                }
            return (sum, Area2(a, b, c, axis));
        }
        /// <summary>True when Verify reports at least one failure for the given points (used as a negative control: an unrecovered facet must be flagged).</summary>
        public static bool VerifyFails(IList<Pt> input, IList<(int u, int v)> segs, IList<(int a, int b, int c)> tris, List<Pt> points, List<List<int>> chains, int inputCount)
        {
            return Verify(input, segs, tris, new FacetResult { Points = points, Chains = chains, InputCount = inputCount }).Count > 0;
        }

        public enum VMutant { None, AcceptBelow, OneOrder }
        public static VMutant VerifyMutation = VMutant.None;

        static (int, int, int) Sorted(int x, int y, int z)
        {
            if (x > y) (x, y) = (y, x); if (y > z) (y, z) = (z, y); if (x > y) (x, y) = (y, x);
            return (x, y, z);
        }
        /// <summary>Area (projected along the dominant axis of the reference triangle) of triangle (x,y,z) as a fraction.</summary>
        internal static (BigInteger, BigInteger) AreaOf(Pt x, Pt y, Pt z, Pt ra, Pt rb, Pt rc) { return Area2(x, y, z, DominantAxis(ra, rb, rc)); }

        static int DominantAxis(Pt a, Pt b, Pt c)
        {
            BigInteger ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z, vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z;
            var n = new[] { BigInteger.Abs(uy * vz - uz * vy), BigInteger.Abs(uz * vx - ux * vz), BigInteger.Abs(ux * vy - uy * vx) };
            return n[0] >= n[1] && n[0] >= n[2] ? 0 : n[1] >= n[2] ? 1 : 2;
        }
        /// <summary>Twice the projected area (drop the coordinate `axis`), exact, as a fraction with positive denominator.</summary>
        static (BigInteger, BigInteger) Area2(Pt a, Pt b, Pt c, int axis)
        {
            Func<Pt, (BigInteger, BigInteger)> pr = p => axis == 0 ? (p.Y, p.Z) : axis == 1 ? (p.Z, p.X) : (p.X, p.Y);
            var (ay, az) = pr(a); var (by, bz) = pr(b); var (cy, cz) = pr(c);
            // det [[ay az aw],[by bz bw],[cy cz cw]] / (aw bw cw)
            BigInteger det = ay * (bz * c.W - b.W * cz) - az * (by * c.W - b.W * cy) + a.W * (by * cz - bz * cy);
            BigInteger den = a.W * b.W * c.W;
            return (BigInteger.Abs(det), den);
        }
        static (BigInteger, BigInteger) Add((BigInteger, BigInteger) x, (BigInteger, BigInteger) y) { return (x.Item1 * y.Item2 + y.Item1 * x.Item2, x.Item2 * y.Item2); }
        static int Cmp((BigInteger, BigInteger) x, (BigInteger, BigInteger) y) { return (x.Item1 * y.Item2).CompareTo(y.Item1 * x.Item2); }
    }
}
