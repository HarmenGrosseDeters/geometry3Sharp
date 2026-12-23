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
    // locked and encroached subsegments, local Delaunay test
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            bool Locked(int e)
            {
                if (!anyLocked) return false;
                var srcs = k.Sources[k.Seg[e]];
                for (int i = 0; i < srcs.Count; ++i) if (b.sources[srcs[i]].Locked) return true;
                return false;
            }

            /// <summary> a vertex of a triangle in the domain at the edge lies strictly inside its diametral circle (exact) </summary>
            bool Encroached(int e)
            {
                if (Locked(e) || unsplittable.Contains(Key(k.V[e], k.V[Next(e)]))) return false;
                for (int side = 0; side < 2; ++side) {
                    int h = side == 0 ? e : k.H[e];
                    int t = h / 3;
                    // conforming (O2) asks for empty circumcircles against all vertices, so a vertex of a hole or of the outside
                    // encroaches too
                    if (options.Conforming ? k.IsGhost(t) : !InDomain(t)) continue;
                    int apex = k.V[Next(Next(h))];
                    if (EncroachesOn(k.Point(k.V[h]), k.Point(k.V[Next(h)]), k.Point(apex))) {
                        bool exemptHere = ApexExempt(e, apex);
                        ApexLogForTests?.Add((k.Point(k.V[e]), k.Point(k.V[Next(e)]), k.Point(apex), exemptHere));
                        if (!exemptHere) return true;
                        // the conforming mode (O2) leaves a subsegment unsplit for an exempt vertex only while it is a Delaunay edge
                        // (MESHING2D_SMALL_ANGLES_CONFORMING.md, rule C); else the exemption is revoked and the split is needed by every
                        // conforming solution
                        if (options.Conforming && ConformingDelaunayCheckForTests != false && !LocallyDelaunayAt(e)) { Note(16); return true; }
                    }
                }
                return false;
            }

            /// <summary>
            /// the subsegment e is a locally Delaunay edge of the kernel's triangulation: the apex of each of its two triangles (holes and
            /// outside included, as the conforming mode counts them) is not strictly inside the circumcircle of the other (exact). A ghost
            /// side counts as Delaunay (a hull edge: the lemma of Delaunay's theorem needs no test there). With every constrained edge
            /// locally Delaunay at the end, the kernel's triangulation is the Delaunay triangulation of all vertices (O2).
            /// </summary>
            bool LocallyDelaunayAt(int e)
            {
                int h2 = k.H[e];
                if (h2 < 0 || k.IsGhost(e / 3) || k.IsGhost(h2 / 3)) return true;
                return IsLocallyDelaunay(k.Point(k.V[e]), k.Point(k.V[Next(e)]), k.Point(k.V[Next(Next(e))]), k.Point(k.V[Next(Next(h2))]));
            }

            /// <summary>
            /// the edge ab with the apexes c and d on its two sides is locally Delaunay: d is not strictly inside the circumcircle of abc
            /// (exact; a cocircular pair counts as Delaunay, as in the oracle and in the Delaunay lemma)
            /// </summary>
            internal static bool IsLocallyDelaunay(Vector2d a, Vector2d b, Vector2d c, Vector2d d) => ExactPredicates.InCircle(a, b, c, d) <= 0;

            /// <summary> tests only: false drops the Delaunay check of rule C in the conforming mode (the exemption then breaks O2; the tests show it) </summary>
            [ThreadStatic] internal static bool? ConformingDelaunayCheckForTests;

            /// <summary> tests only: false turns the small-angle exemption of ApexExempt off </summary>
            [ThreadStatic] internal static bool? SmallAngleExemptionForTests;
            /// <summary> tests only: every vertex encroachment Encroached looks at (the subsegment's ends, the vertex, whether it is exempt) </summary>
            [ThreadStatic] internal static List<(Vector2d U, Vector2d W, Vector2d V, bool Exempt)> ApexLogForTests;

            /// <summary> Vertex v existed before the first quality refinement pass (input point or crossing, not a Steiner point of this or an earlier pass). </summary>
            bool ExistedBeforeRefinement(int v)
            {
                if (v >= firstSteiner) return false;
                if (b.PreloadedBeforeRefinement != null && v >= 0 && v < k.Representative.Length) {
                    int rep = k.Representative[v];
                    if (rep >= 0 && rep < b.PreloadedBeforeRefinement.Length) return b.PreloadedBeforeRefinement[rep];
                }
                return true;
            }

            /// <summary>
            /// The small-angle rule (MESHING2D_SMALL_ANGLES.md, owner decision 2026-11-06; in the conforming mode with the Delaunay check of Encroached, MESHING2D_SMALL_ANGLES_CONFORMING.md, owner decision 2026-11-08): subsegment e is
            /// not split for vertex v when all of these hold.
            /// - v is a vertex refinement made on exactly one source c: not an input vertex, not a crossing, no third source (Shewchuk 2002
            ///   section 6.2 applies its cure only then: not for a parent that "is an input vertex or lies on a nonincident segment").
            /// - c and a source a of e make an input angle below 60 degrees (SmallPairSin2; the bound until 2026-11-09), their closed input segments meeting exactly (PairOf).
            /// - (i) an end u of e is a vertex on c too (e starts at the apex, or at the crossing of a and c), and v lies on e's side of u;
            ///   or (ii) v and an end of e lie at distances from the apex within a factor of 1.5, on the same side (NearSmallAngle).
            /// Splitting e for such a v is the partner's follow-up in section 6.2's figure-eight cycle (a circumcentre halves a subsegment at
            /// the apex, the partner follows by encroachment, and the next free edge is shorter; found with ext/cdt/island: 38 octaves of
            /// splits towards a 2.6 degree apex of a hull edge and a segment). Only this vertex encroachment is exempt: a circumcentre or
            /// off-centre that is behind e or would encroach it still splits it, and the rule excuses no triangle.
            /// </summary>
            bool ApexExempt(int e, int v)
            {
                // the conforming mode (rule C) has no lenses and no Chew deletion; with lenses forced on by a benchmark the rule stays off there.
                // On the snap grid rule C is on too (MESHING2D_SMALL_ANGLES_CONFORMING.md section 8): a split it forces late can be refused by
                // the pinch rule of ValidGridSplit, and the oracle excuses those subsegments and may demand more (its pinch rule judges chain identity
                // from the output's subsegment graph, Oracle.OwnStretch, as the mesher goes by source)
                if (options.Conforming && lenses || !(sin2Min > 0) || SmallAngleExemptionForTests == false || k.Seg[e] < 0) return false;
                // v is a vertex refinement made on one source c, nothing else: not an input vertex, not a crossing, no third source
                // (Shewchuk 2002 section 6.2 splits for a parent that is an input vertex or lies on a nonincident segment)
                if (ExistedBeforeRefinement(v)) return false;
                int sv = EnsureVertSrc(v);
                if (sv < 1) return false;
                int c = sv - 1;
                var segSrcs = k.Sources[k.Seg[e]];
                for (int si = 0; si < segSrcs.Count; ++si) {
                    int a = segSrcs[si];
                    if (a == c) continue;
                    var pair = PairOf(a, c);
                    if (!pair.Meets) continue;
                    for (int end = 0; end < 2; ++end) {
                        int u = end == 0 ? k.V[e] : k.V[Next(e)], w = end == 0 ? k.V[Next(e)] : k.V[e];
                        // (i) a shell subsegment: u is on c too, and v on e's side of u (at a crossing the opposite ray is the supplement)
                        if (DotSign(k.Point(v), k.Point(w), k.Point(u)) > 0 && VertexHasSource(u, c)) { Note(pair.Kind == 1 ? 8 : 9); return true; }
                        // (ii) matched radii: v and an end of e at distances from the apex within a factor of 1.5, on the same side
                        if (NearSmallAngle(a, c, k.Point(u), k.Point(v), strict: false)) { Note(pair.Kind == 1 ? 8 : 9); return true; }
                    }
                }
                return false;
            }

            /// <summary> benchmarks: one more in CountsForBenchmarks[slot] (8 apex exemptions at a shared endpoint, 9 at a T-junction or a
            /// crossing; 10-12 triangles given up: no circumcentre, a locked or unsplittable subsegment in the way, no vertex made; 13-15
            /// subsegments left unsplit off the grid: below MinRoundedSplitExponent, no progress, near another source; 16 exemptions revoked in the
            /// conforming mode because the subsegment was not locally Delaunay) </summary>
            static void Note(int slot)
            {
                var n = CountsForBenchmarks;
                if (n != null && slot < n.Length) ++n[slot];
            }

            /// <summary> sign of (a - p) . (b - p), exact: a floating-point filter, then integers </summary>
            internal static int DotSign(Vector2d a, Vector2d c, Vector2d p)
            {
                double ax = a.x - p.x, ay = a.y - p.y, cx = c.x - p.x, cy = c.y - p.y;
                double l = ax * cx, r = ay * cy, d = l + r;
                double bound = (Math.Abs(l) + Math.Abs(r)) * 4.5e-16;   // 2 roundings of the differences, 3 of the products and the sum
                if (d > bound && Math.Abs(d) > 1e-290) return 1;
                if (-d > bound && Math.Abs(d) > 1e-290) return -1;
                double[] v = { a.x, a.y, c.x, c.y, p.x, p.y };
                var m = new BigInteger[6];
                var ex = new int[6];
                int emin = int.MaxValue;
                for (int i = 0; i < 6; ++i) { ExactPoint3.Decompose(v[i], out m[i], out ex[i]); if (!m[i].IsZero) emin = Math.Min(emin, ex[i]); }
                if (emin == int.MaxValue) return 0;
                var q = new BigInteger[6];
                for (int i = 0; i < 6; ++i) q[i] = m[i].IsZero ? BigInteger.Zero : m[i] << (ex[i] - emin);
                return ((q[0] - q[4]) * (q[2] - q[4]) + (q[1] - q[5]) * (q[3] - q[5])).Sign;
            }

            /// <summary> benchmarks and tests only (per thread): lenses on or off regardless of the rule; null: the rule </summary>
            [ThreadStatic] internal static bool? LensesForBenchmarks;

            /// <summary> p encroaches on the subsegment ac: p lies in its open diametral circle, or with lenses in its closed diametral
            /// lens </summary>
            bool EncroachesOn(Vector2d a, Vector2d c, Vector2d p) => lenses ? InLens(a, c, p) : DotSign(a, c, p) < 0;

            /// <summary>
            /// p lies in the closed diametral lens of ac (Shewchuk 2002, section 6.4: the intersection of two disks of radius |ac| / sqrt 3
            /// centred on the bisector, |ac| / (2 sqrt 3) from ac on either side; its boundary sees ac under 120 degrees): the angle apc is
            /// at least 120 degrees, ie (pa . pc) &lt; 0 and 4 (pa . pc)^2 &gt;= |pa|^2 |pc|^2. Exact: a floating-point filter, then integers.
            /// The boundary counts as inside, as in the paper; points exactly on it have irrational coordinates, so in doubles it decides
            /// nothing.
            /// </summary>
            internal static bool InLens(Vector2d a, Vector2d c, Vector2d p)
            {
                if (DotSign(a, c, p) >= 0) return false;
                double ax = a.x - p.x, ay = a.y - p.y, cx = c.x - p.x, cy = c.y - p.y;
                double d = ax * cx + ay * cy, la = ax * ax + ay * ay, lc = cx * cx + cy * cy;
                double lhs = 4 * d * d, rhs = la * lc, scale = lhs + rhs;
                // with |pa|^2 and |pc|^2 each in the normal range, their errors are a few ulps, and the error of d is at most some 4 ulps of
                // |pa| |pc| (Cauchy-Schwarz; d itself may cancel), so lhs and rhs are within some 40 ulps of rhs <= scale: a relative margin
                // of 2^-40 decides safely. A factor near underflow loses its relative accuracy (review: |pa|^2 subnormal next to a large
                // |pc|^2), so each factor is checked, not only the sum; outside the range, or closer, integers decide
                if (la > 1e-280 && lc > 1e-280 && la < 1e140 && lc < 1e140 && Math.Abs(lhs - rhs) > scale * (1.0 / (1L << 40))) return lhs > rhs;
                double[] v = { a.x, a.y, c.x, c.y, p.x, p.y };
                var m = new BigInteger[6];
                var ex = new int[6];
                int emin = int.MaxValue;
                for (int i = 0; i < 6; ++i) { ExactPoint3.Decompose(v[i], out m[i], out ex[i]); if (!m[i].IsZero) emin = Math.Min(emin, ex[i]); }
                if (emin == int.MaxValue) return false;
                var q = new BigInteger[6];
                for (int i = 0; i < 6; ++i) q[i] = m[i].IsZero ? BigInteger.Zero : m[i] << (ex[i] - emin);
                BigInteger ux = q[0] - q[4], uy = q[1] - q[5], wx = q[2] - q[4], wy = q[3] - q[5];
                BigInteger dot = ux * wx + uy * wy;
                return 4 * dot * dot >= (ux * ux + uy * uy) * (wx * wx + wy * wy);
            }
        }
    }
}
