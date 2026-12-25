// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    // where to insert: circumcentre, off-centre, best candidate, petal and maximum-angle candidates
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            /// <summary> the circumcentre of t, or false if it cannot be computed in doubles </summary>
            bool Circumcentre(int t, out Vector2d c)
            {
                var a = Local(t, out var p, out var q, out int ex);
                double bx = p.x, by = p.y, cx = q.x, cy = q.y;
                double d = 2 * (bx * cy - by * cx);
                double b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
                double ux = (cy * b2 - by * c2) / d, uy = (bx * c2 - cx * b2) / d;
                c = new Vector2d(a.x + ExactPoint3.ScaleB(ux, ex), a.y + ExactPoint3.ScaleB(uy, ex));
                return d != 0 && !double.IsNaN(c.x) && !double.IsNaN(c.y) && !double.IsInfinity(c.x) && !double.IsInfinity(c.y)
                    && Math.Abs(c.x) <= DelaunayMesh2.CoordinateLimit && Math.Abs(c.y) <= DelaunayMesh2.CoordinateLimit;
            }

            /// <summary> the off-centre of t (<see cref="OffCentre(Vector2d, Vector2d, Vector2d, double, out Vector2d)"/>), for a triangle
            /// bad by its angle only: one bad by size alone, or whose small angle is forced by the input (O3, a small input angle), takes
            /// its circumcentre, which halves it (review: such a needle under an area bound got off-centres, which only shave it) </summary>
            bool OffCentre(int t, out Vector2d c)
            {
                c = default(Vector2d);
                if (!offCentres || double.IsInfinity(halfCot) || !BadByAngle(t)) return false;
                return OffCentre(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]), halfCot, out c);
            }

            /// <summary> cot(theta / 2) of an angle theta given by sin^2 theta, from square roots only (no Tan: its last bit may differ by
            /// runtime): (1 + cos theta) / sin theta; infinite for 0 </summary>
            internal static double HalfCot(double sin2) => sin2 > 0 ? (1 + Math.Sqrt(1 - sin2)) / Math.Sqrt(sin2) : double.PositiveInfinity;

            /// <summary>
            /// The off-centre of triangle abc (Ungor 2004): on the perpendicular bisector of the shortest edge pq, on the side of the
            /// circumcentre, where the triangle of pq and the point has the angle bound theta at the point: |pq| cot(theta / 2) / 2 from the
            /// midpoint of pq. False if the circumcentre is not farther than that (it is then the point to insert) or nothing can be
            /// computed in doubles. Computed in the triangle's frame scaled by a power of two (<see cref="Local"/>): an input scaled by
            /// 2^k gives the point scaled by 2^k, bit for bit
            /// </summary>
            internal static bool OffCentre(Vector2d a, Vector2d b, Vector2d c, double halfCot, out Vector2d point)
            {
                point = default(Vector2d);
                var d1 = b - a; var d2 = c - a;
                int ex = ScaleOf(d1.x, d1.y, d2.x, d2.y);
                var p1 = ScaleB(d1, -ex); var p2 = ScaleB(d2, -ex);
                double d = 2 * (p1.x * p2.y - p1.y * p2.x);
                if (d == 0) return false;
                double b2 = p1.LengthSquared, c2 = p2.LengthSquared;
                var u = new Vector2d((p2.y * b2 - p1.y * c2) / d, (p1.x * c2 - p2.x * b2) / d);
                // the shortest edge, opposite corner j (ties go to the first)
                int j = 0; double best = double.MaxValue;
                for (int i = 0; i < 3; ++i) {
                    double l2 = (Corner(i + 2, p1, p2) - Corner(i + 1, p1, p2)).LengthSquared;
                    if (l2 < best) { best = l2; j = i; }
                }
                var m = (Corner(j + 1, p1, p2) + Corner(j + 2, p1, p2)) * 0.5;
                double off = Math.Sqrt(best) * 0.5 * halfCot, dist = (u - m).Length;
                if (!(dist > off) || double.IsInfinity(dist)) return false;
                var o = m + (u - m) * (off / dist);
                point = new Vector2d(a.x + ExactPoint3.ScaleB(o.x, ex), a.y + ExactPoint3.ScaleB(o.y, ex));
                return !double.IsNaN(point.x) && !double.IsNaN(point.y) && !double.IsInfinity(point.x) && !double.IsInfinity(point.y);
            }

            readonly Stack<ConstrainedDelaunayMesh2.Builder.Piece> pendingPieces = new Stack<ConstrainedDelaunayMesh2.Builder.Piece>();
            // (buffers of BestCandidate and Score, reused: one refiner runs on one thread)
            readonly List<Vector2d> candidateBuffer = new List<Vector2d>();
            readonly List<Vector2d> seenBuffer = new List<Vector2d>();
            readonly List<int> cavityBuffer = new List<int>();
            readonly Stack<int> stackBuffer = new Stack<int>();
            readonly List<int> boundaryBuffer = new List<int>();
            // marks by triangle slot with a generation instead of sets: a set grown by one large cavity zeroes all its buckets on every
            // clear (profiled: most of the choice's time). cavityMark[t] == cavityGen: t is in the cavity being built; badMark[t] ==
            // badGen: badValue[t] is t's BadByAngle in this choice (the candidates' cavities overlap, the mesh does not change meanwhile)
            int[] cavityMark = new int[0], badMark = new int[0];
            bool[] badValue = new bool[0];
            int cavityGen, badGen;

            static int NextGeneration(ref int gen, int[] marks)
            {
                if (gen == int.MaxValue) { Array.Clear(marks, 0, marks.Length); gen = 0; }
                return ++gen;
            }

            void EnsureMarks()
            {
                int n = k.TriangleSlots;
                if (cavityMark.Length >= n) return;
                int m = Math.Max(n, 2 * cavityMark.Length);
                Array.Resize(ref cavityMark, m); Array.Resize(ref badMark, m); Array.Resize(ref badValue, m);
            }

            // the circumcentre's pixel centre of the triangle being split, once per split (the choice needs it as its default point)
            bool ccPixelKnown, ccPixelOk;
            Vector2d ccPixel;

            bool CircumcentrePixel(int t, out Vector2d c)
            {
                if (!ccPixelKnown) {
                    ccPixelOk = grid.CircumcentrePixelCentre(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]), out ccPixel);
                    ccPixelKnown = true;
                }
                c = ccPixel;
                return ccPixelOk;
            }

            /// <summary> the number of candidates on the bisector besides the default point and the circumcentre </summary>
            const int BisectorCandidates = 6;

            /// <summary>
            /// The split point of a triangle t bad by its angle, chosen among candidates: the default point (the off-centre if there is
            /// one, else the circumcentre) and the candidates in the petal of t's shortest edge pq (<see cref="PetalCandidates"/>; grading
            /// step 2). With <see cref="PetalForBenchmarks"/> off, step 1's candidates on the perpendicular bisector of pq instead: the
            /// circumcentre and six points evenly from the nearer of the off-centre and the circumcentre to 1.3 times the circumcentre's
            /// distance from the midpoint of pq (from the circumcentre with off-centres switched off). On the grid the
            /// default point is the pixel centre refinement inserts without the choice, the others are rounded to their pixel centres. A candidate
            /// counts only where it would be inserted as it is: reached from t without crossing a constraint, encroaching on no
            /// subsegment, with t in its cavity, and on the grid with no constraint across its pixel. Of those the one wins that removes
            /// the most triangles bad by their angle (in its cavity) less those it makes (in the fan of new triangles), ties to the larger
            /// insertion radius (the distance to the nearest vertex of the fan), then to the earlier candidate. The fan's count takes the
            /// angle bound only (a new triangle at a small input angle counts as bad although refinement would leave it): it skews the
            /// score, not the mesh. When the default point wins, nothing is chosen.
            ///
            /// The floor: a candidate's insertion radius must be at least the default point's (capped off-centre under constrained
            /// diametral lenses off the snap grid, uncapped everywhere else), so every point inserted is at least as far from the mesh
            /// as the default point and the insertion-radius termination margin holds as for the default point: under constrained lenses
            /// (<c>Conforming = false</c>, <c>MinAngle</c> at most 25.65°, <see cref="lenses"/> active) the 45-degree cap gives a
            /// <c>1.3066 l</c> floor above the <c>2 / sqrt(3) l ~= 1.1547 l</c> diametral-lens margin; everywhere else (diametral circles
            /// or snap grid) the uncapped off-centre stays active. When the default point itself does not count (it is blocked, encroaches
            /// or lies in a constraint's pixel), nothing is chosen: refinement goes on as without the choice (it splits the subsegment, or
            /// falls back to the circumcentre). Choosing among several points is the idea of Erten and Ungor 2007 (locally optimal Steiner
            /// points, SGP 2007), with step 1's score instead of their farthest point (MESHING2D_GRADING.md 4.3.1).
            /// </summary>
            bool BestCandidate(int t, Vector2d cc, bool off, Vector2d oc, out Vector2d picked, out int bestAt, out bool verified)
            {
                picked = default(Vector2d);
                bestAt = -1;
                verified = false;
                if (!BadByAngle(t)) return false;
                // the frame of Local: t's first vertex at the origin, scaled by a power of two to unit size, so the candidates and the scores
                // of an input scaled by 2^k are the same bit for bit
                var a0 = Local(t, out var q0, out var r0, out int ex);
                int j = 0; double shortest = double.MaxValue;
                for (int i = 0; i < 3; ++i) { double l = (Corner(i + 2, q0, r0) - Corner(i + 1, q0, r0)).LengthSquared; if (l < shortest) { shortest = l; j = i; } }
                Vector2d m = (Corner(j + 1, q0, r0) + Corner(j + 2, q0, r0)) * 0.5;
                Vector2d ccLocal = ScaleB(cc - a0, -ex);
                double dcc = (ccLocal - m).Length;
                if (!(dcc > 0) || double.IsInfinity(dcc)) return false;
                Vector2d dir = (ccLocal - m) / dcc;
                // (with off-centres switched off the candidates start at the circumcentre)
                double dOff = !offCentres || double.IsInfinity(halfCot) ? dcc : Math.Sqrt(shortest) * 0.5 * halfCot;
                double lo = Math.Min(dOff, dcc), hi = dcc * 1.3;
                // the default point exactly as refinement inserts it without the choice: on the grid the off-centre's pixel centre, or the
                // circumcentre's decided exactly (not the rounded double circumcentre: review)
                Vector2d dflt = off ? oc : cc;
                if (grid != null) {
                    if (off) dflt = grid.Round(oc);
                    else if (!CircumcentrePixel(t, out dflt)) return false;
                }
                var candidates = candidateBuffer; candidates.Clear();
                candidates.Add(dflt);
                if (petal) PetalCandidates(t, a0, ex, m, dir, Math.Sqrt(shortest), candidates);
                else {
                    candidates.Add(cc);
                    for (int i = 0; i < BisectorCandidates; ++i) {
                        var l = m + dir * (lo + (hi - lo) * i / (BisectorCandidates - 1));
                        candidates.Add(new Vector2d(a0.x + ExactPoint3.ScaleB(l.x, ex), a0.y + ExactPoint3.ScaleB(l.y, ex)));
                    }
                }
                double floor = -1, bestRadius = -1; int bestScore = int.MinValue, best = -1;
                var seen = seenBuffer; seen.Clear();
                EnsureMarks();
                NextGeneration(ref badGen, badMark);
                for (int i = 0; i < candidates.Count; ++i) {
                    var p = candidates[i];
                    // (finite and in range before rounding: a far candidate's pixel index does not fit the grid's integers; review)
                    if (!(i == 0 ? Usable(p) : RoundableOnGrid(grid, p))) {
                        if (i == 0) return false;
                        continue;
                    }
                    if (grid != null && i > 0) p = grid.Round(p);
                    if (seen.Contains(p)) continue;
                    seen.Add(p);
                    // (the checks that only refuse, the encroachment and the pixel, run only for a candidate that would win: the same
                    // winner, without their cost for the others)
                    if (!Score(t, p, ex, bestScore, out int at, out int score, out double radius)) {
                        if (i == 0) return false;
                        continue;
                    }
                    if (i == 0) floor = radius;
                    if (radius < floor) continue;
                    if (!(score > bestScore || (score == bestScore && radius > bestRadius))) continue;
                    if (!Insertable(at, p)) {
                        if (i == 0) return false;
                        continue;
                    }
                    // (a point other than the default exactly on a constrained edge is not chosen: EncroachedByPoint skips locked and
                    // unsplittable edges, so nothing else would refuse it there; review)
                    if (i > 0 && OnConstrainedEdge(at, p)) continue;
                    bestScore = score; bestRadius = radius; picked = p; best = i; bestAt = at;
                }
                if (PickedForTests != null) PickedForTests(floor, bestRadius, best > 0, picked);
                verified = best >= 0;
                // the default point winning is no choice: refinement goes on as without it (the same point, counted as before)
                return best > 0;
            }

            /// <summary> the arc points of the petal on each side of its far end (<see cref="PetalCandidates"/>) </summary>
            const int PetalArcPoints = 3;
            /// <summary> at most this many triangles near t are searched for circumcentres in the petal </summary>
            const int PetalSearch = 64;
            /// <summary> the arc points of the petal on each side of its far end when <see cref="expandedPetal"/> is active (<see cref="PetalCandidates"/>) </summary>
            const int ExpandedPetalArcPoints = 5;
            readonly Queue<int> petalQueue = new Queue<int>();
            readonly List<int> petalTris = new List<int>(PetalSearch);
            readonly List<Vector2d> petalCentres = new List<Vector2d>(PetalSearch);
            int[] petalMark = new int[0];
            int petalGen;

            /// <summary>
            /// The candidates of the choice besides the default point (<see cref="BestCandidate"/>), in the petal of t's shortest edge pq
            /// (Erten and Ungor 2007): the disk through p and q from which pq is seen under the angle bound theta or more, on t's side of
            /// pq. It lies in t's circumdisk, and its far end on the bisector is the off-centre. Their point is the petal's point farthest
            /// from every vertex, at a Voronoi vertex inside the petal or on its boundary (where a Voronoi edge crosses the petal circle);
            /// here the candidates are where it can lie, and step 1's score decides among them (measured better than the farthest point:
            /// MESHING2D_GRADING.md 4.3.1, section 7):
            /// - the circumcentres (Voronoi vertices) of the triangles reached from t across unconstrained edges whose circumdisks meet the
            ///   petal, at most <see cref="PetalSearch"/> of them, that lie inside it;
            /// - points of its boundary arc: the far end and <see cref="PetalArcPoints"/> (3) on each side, or <see cref="ExpandedPetalArcPoints"/> (5)
            ///   when <see cref="expandedPetal"/> is active (opt-in <see cref="QualityMesh2.GradedMinAreaFirst"/> for pure angle-bound
            ///   grading off the snap grid), by the half-angle parameter s = tan(psi / 2) of the angle psi from the bisector at the petal's
            ///   centre, spaced quadratically (rational in s, no trig);
            /// - when <see cref="expandedPetal"/> is active, the intersections of Voronoi edges incident to those reached triangles with the
            ///   petal circle boundary (on t's side of pq), computed in normalized direction coordinates so distant circumcentres neither
            ///   overflow nor lose <c>2^k</c> bit identity.
            /// In t's frame of <see cref="Local"/> (an input scaled by 2^k gives the candidates scaled by 2^k, bit for bit), returned in
            /// the mesh's coordinates
            /// </summary>
            void PetalCandidates(int t, Vector2d a0, int ex, Vector2d m, Vector2d dir, double len, List<Vector2d> candidates)
            {
                double sinT = Math.Sqrt(sin2Min), cosT = Math.Sqrt(1 - sin2Min);
                if (!(sinT > 0) || double.IsInfinity(halfCot)) return;
                double radius = 0.5 * len / sinT;
                var centre = m + dir * (0.5 * len * cosT / sinT);
                var normal = new Vector2d(-dir.y, dir.x);
                Vector2d Out(Vector2d l) => new Vector2d(a0.x + ExactPoint3.ScaleB(l.x, ex), a0.y + ExactPoint3.ScaleB(l.y, ex));
                int arc = (expandedPetal ? ExpandedPetalArcPoints : PetalArcPoints) + 1;
                for (int i = -arc + 1; i < arc; ++i) {
                    double f = (double)i / arc, s = halfCot * f * Math.Abs(f), d = 1 + s * s;
                    candidates.Add(Out(centre + (dir * ((1 - s * s) / d) + normal * (2 * s / d)) * radius));
                }
                // the Voronoi vertices near t: breadth first across unconstrained edges, through triangles whose circumdisks meet the petal
                if (petalMark.Length < k.TriangleSlots) Array.Resize(ref petalMark, Math.Max(k.TriangleSlots, 2 * petalMark.Length));
                int gen = NextGeneration(ref petalGen, petalMark);
                var queue = petalQueue; queue.Clear();
                var pTris = petalTris; pTris.Clear();
                var pCentres = petalCentres; pCentres.Clear();
                queue.Enqueue(t); petalMark[t] = gen;
                int budget = PetalSearch;
                while (queue.Count > 0 && budget-- > 0) {
                    int u = queue.Dequeue();
                    if (!Circumcentre(u, out var cu)) continue;
                    var lu = ScaleB(cu - a0, -ex);
                    var corner = ScaleB(k.Point(k.V[3 * u]) - a0, -ex);
                    double ru = (corner - lu).Length, dc = (lu - centre).Length;
                    if (u != t && !(dc < radius + ru)) continue;
                    if (dc <= radius && (lu - m).Dot(dir) > 0) candidates.Add(Out(lu));
                    if (expandedPetal) { pTris.Add(u); pCentres.Add(lu); }
                    for (int e = 3 * u; e < 3 * u + 3; ++e) {
                        int w = k.H[e] / 3;
                        if (k.Seg[e] >= 0 || petalMark[w] == gen || k.IsGhost(w) || !InDomain(w)) continue;
                        petalMark[w] = gen;
                        queue.Enqueue(w);
                    }
                }
                if (expandedPetal) {
                    double r2 = radius * radius;
                    for (int i = 0; i < pTris.Count; ++i) {
                        int u = pTris[i]; var lu = pCentres[i];
                        double cu2 = (lu - centre).LengthSquared;
                        for (int e = 3 * u; e < 3 * u + 3; ++e) {
                            int w = k.H[e] / 3;
                            if (k.Seg[e] >= 0 || k.IsGhost(w) || !InDomain(w)) continue;
                            int j = pTris.IndexOf(w);
                            if (j >= 0 && j <= i) continue;
                            Vector2d lw;
                            if (j >= 0) lw = pCentres[j];
                            else if (Circumcentre(w, out var cw)) lw = ScaleB(cw - a0, -ex);
                            else continue;
                            double cw2 = (lw - centre).LengthSquared;
                            if (cu2 <= r2 && cw2 <= r2) continue;
                            // Anchor the ray at the endpoint closer to the petal centre so a very distant circumcentre on the far end
                            // cannot overflow ocu.LengthSquared when the nearer endpoint is inside or near the petal.
                            Vector2d p0 = lu, p1 = lw;
                            double c0 = cu2;
                            if (cw2 < cu2) { p0 = lw; p1 = lu; c0 = cw2; }
                            if (double.IsInfinity(c0)) continue;
                            var seg = p1 - p0;
                            int es = ScaleOf(seg.x, seg.y, 0, 0);
                            var sv = ScaleB(seg, -es);
                            double sl = sv.Length;
                            if (!(sl > 0) || double.IsInfinity(sl)) continue;
                            var d = sv / sl;
                            double segLen = ExactPoint3.ScaleB(sl, es);
                            double bDot = (p0 - centre).Dot(d);
                            double disc = bDot * bDot - (c0 - r2);
                            if (!(disc >= 0)) continue;
                            double sd = Math.Sqrt(disc);
                            double s1 = -bDot - sd, s2 = -bDot + sd;
                            // Fast-path skip of the short petal arc on the non-t side of pq: any point on that arc sees pq under
                            // pi - theta > 90°, so min(|ip - p|, |ip - q|) <= |pq| / (2 cos(theta / 2)) < |pq| / sqrt(2) < floor
                            // (BestCandidate's floor is >= 1.3066 |pq| even under the 45° cap), so BestCandidate would reject it anyway.
                            if (s1 > 0 && s1 < segLen) { var ip = p0 + d * s1; if ((ip - m).Dot(dir) > 0) candidates.Add(Out(ip)); }
                            if (s2 > 0 && s2 < segLen) { var ip = p0 + d * s2; if ((ip - m).Dot(dir) > 0) candidates.Add(Out(ip)); }
                        }
                    }
                }
            }

            /// <summary>
            /// The score of inserting p for triangle t (<see cref="BestCandidate"/>): the triangles of the domain bad by their angle in p's
            /// cavity less the triangles of its fan below the angle bound, and p's insertion radius squared (in the frame scaled by 2^-ex).
            /// False if p cannot be reached from t without crossing a constraint, or t is not in its cavity, or it removes fewer bad
            /// triangles than toBeat (it cannot win: its score is at most that count); the other refusals are
            /// <see cref="Insertable"/>. at: the triangle that holds p
            /// </summary>
            bool Score(int t, Vector2d p, int ex, int toBeat, out int at, out int score, out double radius)
            {
                score = 0; radius = 0;
                at = Walk(t, p, out int blocked);
                if (blocked >= 0) return false;
                if (!InCircle(at, p)) return false;
                // the cavity: the triangles whose circumcircle holds p, connected across unconstrained edges (as the insertion finds it)
                int gen = NextGeneration(ref cavityGen, cavityMark);
                var cavity = cavityBuffer; cavity.Clear(); cavity.Add(at); cavityMark[at] = gen;
                var stack = stackBuffer; stack.Clear();
                stack.Push(at);
                var boundary = boundaryBuffer; boundary.Clear();
                while (stack.Count > 0) {
                    int u = stack.Pop();
                    for (int e = 3 * u; e < 3 * u + 3; ++e) {
                        int w = k.H[e] / 3;
                        if (cavityMark[w] == gen) continue;
                        if (k.Seg[e] < 0 && !k.IsGhost(w) && InCircle(w, p)) { cavity.Add(w); cavityMark[w] = gen; stack.Push(w); }
                        else boundary.Add(e);
                    }
                }
                if (cavityMark[t] != gen) return false;
                int destroyed = 0, created = 0;
                for (int ci = 0; ci < cavity.Count; ++ci) {
                    int u = cavity[ci];
                    if (!InDomain(u)) continue;
                    // (the candidates' cavities overlap: each triangle judged once per choice; the mesh does not change during it)
                    if (badMark[u] != badGen) { badValue[u] = BadByAnyAngle(u); badMark[u] = badGen; }
                    else if (CheckScoresForTests && badValue[u] != BadByAnyAngle(u)) throw new InvalidOperationException("stale angle test of triangle " + u + " in a choice");
                    if (badValue[u]) ++destroyed;
                }
                // (a bound: the score is at most the triangles removed, so a candidate that removes fewer than the best score so far
                // cannot win, whatever its fan; refused here without the fan's angles. The same winner: BestCandidate only takes a
                // score above the best, or equal with a larger radius. The default point, scored first, meets int.MinValue)
                if (destroyed < toBeat && !ScoreBoundOffForTests) return false;
                double nearest = double.MaxValue;
                for (int bi = 0; bi < boundary.Count; ++bi) {
                    int e = boundary[bi];
                    // the new triangle of p and the boundary edge, in the frame scaled by 2^-ex around p
                    var u = ScaleB(k.Point(k.V[e]) - p, -ex); var w = ScaleB(k.Point(k.V[Next(e)]) - p, -ex);
                    double lu = u.LengthSquared, lw = w.LengthSquared, luw = (w - u).LengthSquared;
                    double area2 = u.x * w.y - u.y * w.x, a2 = area2 * area2;
                    double s2 = Math.Min(a2 / (lu * lw), Math.Min(a2 / (lu * luw), a2 / (lw * luw)));
                    if (s2 < sin2Min && destroyed - ++created < toBeat && !ScoreBoundOffForTests) return false;
                    nearest = Math.Min(nearest, Math.Min(lu, lw));
                }
                score = destroyed - created;
                radius = nearest;
                return true;
            }

            /// <summary> p (in triangle at) encroaches on no subsegment, and on the grid no constraint crosses its pixel: refinement would
            /// insert it as it is (<see cref="SplitTriangle"/>) </summary>
            bool Insertable(int at, Vector2d p) => !HasEncroachedByPoint(at, p) && !(grid != null && ConstraintInPixel(at, p));

            static bool Usable(Vector2d p) => !double.IsNaN(p.x) && !double.IsNaN(p.y)
                && Math.Abs(p.x) <= DelaunayMesh2.CoordinateLimit && Math.Abs(p.y) <= DelaunayMesh2.CoordinateLimit;

            /// <summary> p is finite, within the coordinate limit and, on a grid, within 2^52 pixels (2^51 in decimal mode) of the origin in each coordinate
            /// (the bound <see cref="SnapGrid.CircumcentrePixelCentre"/> keeps: the pixel index fits the grid's integers and Pixel(Centre(k)) == k holds) </summary>
            internal static bool RoundableOnGrid(SnapGrid grid, Vector2d p)
            {
                if (!Usable(p)) return false;
                if (grid == null) return true;
                double limit = grid.DecimalScale > 0 ? 2251799813685248.0 : 4503599627370496.0;   // 2^51 decimal, 2^52 binary
                return Math.Abs(p.x) / grid.W < limit && Math.Abs(p.y) / grid.W < limit;
            }

            /// <summary> p lies on a constrained edge of triangle at (which holds it), a locked one also within rounding </summary>
            bool OnConstrainedEdge(int at, Vector2d p)
            {
                for (int e = 3 * at; e < 3 * at + 3; ++e)
                    if (k.Seg[e] >= 0 && ExactPredicates.Orient2d(k.Point(k.V[e]), k.Point(k.V[Next(e)]), p) == 0) return true;
                return anyLocked && LockedEdgeAt(at, p) >= 0;
            }

            /// <summary> a locked constrained edge of triangle at on whose open segment p lies, exactly or (off the grid) within rounding
            /// (<see cref="OnSide"/>), or -1. On a grid a side through a pixel refuses its centre anyway (ConstraintInPixel) </summary>
            int LockedEdgeAt(int at, Vector2d p)
            {
                for (int e = 3 * at; e < 3 * at + 3; ++e) {
                    if (k.Seg[e] < 0 || !Locked(e)) continue;
                    var u = k.Point(k.V[e]); var w = k.Point(k.V[Next(e)]);
                    if (p != u && p != w && (ExactPredicates.Orient2d(u, w, p) == 0 || (grid == null && OnSide(u, w, p)))) return e;
                }
                return -1;
            }

            /// <summary>
            /// p lies on the segment uw as far as doubles can tell: beside it (between its ends) and nearer to its line than 64 units of
            /// roundoff of the coordinates. A locked side is never split, so a vertex there would leave the triangle (u, w, p) without
            /// area in the mesh; a circumcentre or an off-centre of a triangle at the side often lands there (issue #4061).
            /// </summary>
            internal static bool OnSide(Vector2d u, Vector2d w, Vector2d p)
            {
                Vector2d d = w - u, q = p - u;
                // (all in the frame scaled by the side's power of two: no product overflows or underflows, and scaling the input by a
                // power of two gives the same answer)
                int ex = ScaleOf(d.x, d.y, 0, 0);
                Vector2d ds = ScaleB(d, -ex), qs = ScaleB(q, -ex);
                double length2 = ds.LengthSquared, along = ds.Dot(qs);
                if (!(along > 0 && along < length2)) return false;
                double coordinate = Math.Max(Math.Max(Math.Abs(u.x), Math.Abs(u.y)), Math.Max(Math.Abs(w.x), Math.Abs(w.y)));
                double slack = 64 * (1.0 / (1L << 53)) * Math.Max(ExactPoint3.ScaleB(coordinate, -ex), Math.Sqrt(length2));
                return Math.Abs(ds.x * qs.y - ds.y * qs.x) <= slack * Math.Sqrt(length2);
            }

            bool InCircle(int t, Vector2d p) => ExactPredicates.InCircle(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]), p) > 0;

            /// <summary> at most this many triangles near t are searched for the Voronoi edges of <see cref="MaxAngleCandidate"/> </summary>
            const int MaxAngleSearch = 64;
            /// <summary> points on each Voronoi edge of <see cref="MaxAngleCandidate"/> besides its ends </summary>
            const int MaxAngleEdgeSamples = 7;
            int[] maxAngleMark = new int[0];
            int maxAngleGen;
            readonly List<int> maxAngleTriangles = new List<int>();
            readonly List<Vector2d> maxAngleCentres = new List<Vector2d>(), maxAngleCandidates = new List<Vector2d>();

            /// <summary>
            /// The split point of a triangle t bad by its largest angle only (<see cref="QualityMesh2.MaxAngle"/>; not by its smallest angle,
            /// not by its size: those keep their points, whose insertion radius the termination argument covers), after H. Erten, A.
            /// Ungor, <i>Computing triangulations without small and large angles</i>, ISVD 2009: a point on the Voronoi edges near t whose
            /// whole cavity is fit, instead of the circumcentre, whose cavity often makes new obtuse triangles that need splitting in turn.
            /// The candidates, in a fixed order: the circumcentres of the triangles reached from t across unconstrained edges (breadth first,
            /// at most <see cref="MaxAngleSearch"/>, through triangles whose circumcentres lie within twice t's circumradius of t's
            /// circumcentre) that lie inside t's circumcircle, then <see cref="MaxAngleEdgeSamples"/> evenly spaced points of each Voronoi
            /// edge between two of them (in the order the triangles were reached, each edge once) that lie inside it. A candidate is fit when
            /// it can be reached from t without crossing a constraint, t lies in its cavity, every new triangle of its cavity is positively
            /// oriented (exact), at least <see cref="QualityMesh2.MinAngle"/> (refinement's test, but stricter than refinement: without the
            /// exemptions for small angles the input forces) and at most <see cref="QualityMesh2.MaxAngle"/> (the exact predicate),
            /// and it encroaches no subsegment (<see cref="Insertable"/>). Of the fit candidates the one farthest from the vertices of its
            /// fan wins (Score's insertion radius, in t's frame scaled by a power of two), ties to the earlier. False if none is fit: the
            /// circumcentre then. Lists and mark arrays only (no hash iteration): deterministic; the distance tests in t's frame scaled by a
            /// power of two, so an input scaled by 2^k gives the same candidates scaled by 2^k. Not on the snap grid. Termination stays measured (Q3: the corollary bound only).
            /// </summary>
            bool MaxAngleCandidate(int t, Vector2d cc, out Vector2d best)
            {
                best = default(Vector2d);
                // the distance tests in t's frame of Local (scaled by 2^-ex around cc): squared world lengths would underflow on a
                // small input and change the result with the scale (review of #1999)
                Local(t, out _, out _, out int ex);
                double r2 = ScaleB(k.Point(k.V[3 * t]) - cc, -ex).LengthSquared;
                if (!(r2 > 0) || double.IsInfinity(r2)) return false;
                bool Within(Vector2d p, double bound) => ScaleB(p - cc, -ex).LengthSquared < bound;
                if (maxAngleMark.Length < k.TriangleSlots) Array.Resize(ref maxAngleMark, Math.Max(k.TriangleSlots, 2 * maxAngleMark.Length));
                // (the mark holds the generation; a triangle's index among the reached ones is found by a scan of at most 64)
                int gen = NextGeneration(ref maxAngleGen, maxAngleMark);
                var tris = maxAngleTriangles; var centres = maxAngleCentres; var cands = maxAngleCandidates;
                tris.Clear(); centres.Clear(); cands.Clear();
                tris.Add(t); centres.Add(cc); maxAngleMark[t] = gen;
                for (int qi = 0; qi < tris.Count && tris.Count < MaxAngleSearch; ++qi) {
                    int u = tris[qi];
                    for (int e = 3 * u; e < 3 * u + 3 && tris.Count < MaxAngleSearch; ++e) {
                        int w = k.H[e] / 3;
                        if (k.Seg[e] >= 0 || maxAngleMark[w] == gen || k.IsGhost(w) || !InDomain(w)) continue;
                        maxAngleMark[w] = gen;
                        if (!Circumcentre(w, out var cw) || !Within(cw, 4 * r2)) continue;
                        tris.Add(w); centres.Add(cw);
                    }
                }
                for (int i = 0; i < tris.Count; ++i) if (Within(centres[i], r2)) cands.Add(centres[i]);
                for (int i = 0; i < tris.Count; ++i) {
                    int u = tris[i];
                    for (int e = 3 * u; e < 3 * u + 3; ++e) {
                        if (k.Seg[e] >= 0) continue;
                        int w = k.H[e] / 3, j = tris.IndexOf(w);
                        if (j <= i) continue;   // (each Voronoi edge once, from the earlier reached of its two triangles)
                        var cu = centres[i]; var cw = centres[j];
                        for (int s = 1; s <= MaxAngleEdgeSamples; ++s) {
                            var x = cu + (cw - cu) * (s / (MaxAngleEdgeSamples + 1.0));
                            if (Within(x, r2)) cands.Add(x);
                        }
                    }
                }
                EnsureMarks();
                NextGeneration(ref badGen, badMark);
                double bestRadius = -1;
                for (int i = 0; i < cands.Count; ++i) {
                    var x = cands[i];
                    if (!Usable(x)) continue;
                    if (!Score(t, x, ex, int.MinValue, out int at, out _, out double radius) || !(radius > bestRadius)) continue;
                    bool fit = true;
                    for (int bi = 0; bi < boundaryBuffer.Count && fit; ++bi) {
                        int e = boundaryBuffer[bi];
                        var pu = k.Point(k.V[e]); var pw = k.Point(k.V[Next(e)]);
                        // (the orientation holds for every candidate Score reached: the cavity of a point is star-shaped from it; a guard,
                        // measured never to decide alone on 360 random inputs and the benchmark, 2026-12-01.) The suppression covers
                        // mutants of two kinds: Statement (the test removed) and Equality "<" for "<=": both equivalent, because x on a
                        // boundary edge (0) makes a triangle with a 180 degree corner, which the MaxAngle test refuses. Stryker cannot
                        // exclude one replacement only: Equality ">" is not equivalent, and the tests of QualityMesh2MaxAngleCandidateTests
                        // kill it (7 fail by hand, gate review of #1999), not this run
                        // Stryker disable once Equality,Statement: see above
                        if (ExactPredicates.Orient2d(pu, pw, x) <= 0) { fit = false; break; }
                        fit = !(options.MinAngle > 0 && TriMinSin2(pu, pw, x) < sin2Min) && !maxRefine.AnyCornerAbove(pu, pw, x);
                    }
                    if (!fit || !Insertable(at, x)) continue;
                    bestRadius = radius; best = x;
                }
                return bestRadius >= 0;
            }
        }
    }
}
