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
    // small input angles
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            /// <summary> the sine squared of 60 degrees: two input segments at a smaller angle make a small pair, whatever the angle bound
            /// (owner decision 2026-11-09; refinement towards an apex at less than 60 degrees may not terminate, Shewchuk 2002, 6.2) </summary>
            internal const double SmallPairSin2 = 0.75;

            /// <summary> the slack below SmallPairSin2 under which an input angle counts as small: the oracle's 2^-30 plus 2^-40 for
            /// rounding </summary>
            internal const double SmallAngleSlack = 1.0 / (1L << 30) + 1.0 / (1L << 40);

            readonly List<int> sourcesBufA = new List<int>();
            // lazy per-vertex cache of incident constrained-edge sources:
            //   0  => uncomputed / invalidated
            //  -1  => no incident constrained edges
            // >=1  => single unique source (value - 1)
            //  -2  => multiple unique sources, stored in vertSrcLists[v]
            // Invalidated in SplitSegment whenever constrained edges change.
            int[] vertSrcState = new int[0];
            List<int>[] vertSrcLists = new List<int>[0];
            ConstrainedDelaunayMesh2.Source[] cachedOrigins = new ConstrainedDelaunayMesh2.Source[0];
            bool[] originKnown = new bool[0];

            ConstrainedDelaunayMesh2.Source CachedOriginOf(int si)
            {
                if (grid == null) return b.sources[si];
                if (si >= originKnown.Length) {
                    int cap = Math.Max(si + 1, Math.Max(16, 2 * originKnown.Length));
                    Array.Resize(ref originKnown, cap);
                    Array.Resize(ref cachedOrigins, cap);
                }
                if (!originKnown[si]) {
                    cachedOrigins[si] = OriginOf(b.sources[si]);
                    originKnown[si] = true;
                }
                return cachedOrigins[si];
            }

            /// <summary> tests only: on every vertex-source cache hit, recompute from k.Star(v) and throw on mismatch (modeled on CheckTagsForTests) </summary>
            [ThreadStatic] internal static bool CheckVertexSourcesForTests;

            void InvalidateVertexSources(int v)
            {
                if ((uint)v < (uint)vertSrcState.Length) vertSrcState[v] = 0;
            }

            void VerifyVertSrcCache(int v, int cachedState)
            {
                var actual = new List<int>();
                foreach (int e in k.Star(v)) {
                    int c = k.Seg[e];
                    if (c < 0) continue;
                    var cs = k.Sources[c];
                    for (int i = 0; i < cs.Count; ++i) {
                        int src = cs[i];
                        if (!actual.Contains(src)) actual.Add(src);
                    }
                }
                if (cachedState == -1) {
                    if (actual.Count != 0)
                        throw new InvalidOperationException("stale vertex-source cache for vertex " + v + ": cached empty (-1), actual count " + actual.Count);
                    return;
                }
                if (cachedState >= 1) {
                    int expected = cachedState - 1;
                    if (actual.Count != 1 || actual[0] != expected)
                        throw new InvalidOperationException("stale vertex-source cache for vertex " + v + ": cached single [" + expected + "], actual [" + string.Join(",", actual) + "]");
                    return;
                }
                var list = vertSrcLists[v];
                if (cachedState != -2 || actual.Count < 2 || list == null || list.Count != actual.Count)
                    throw new InvalidOperationException("stale vertex-source cache for vertex " + v + ": cached state " + cachedState + " count " + (list?.Count ?? -1) + ", actual [" + string.Join(",", actual) + "]");
                for (int i = 0; i < actual.Count; ++i) {
                    if (!list.Contains(actual[i]))
                        throw new InvalidOperationException("stale vertex-source cache for vertex " + v + ": cached [" + string.Join(",", list) + "], actual [" + string.Join(",", actual) + "]");
                }
            }

            int EnsureVertSrc(int v)
            {
                if (v >= vertSrcState.Length) {
                    int cap = Math.Max(v + 1, Math.Max(64, 2 * vertSrcState.Length));
                    Array.Resize(ref vertSrcState, cap);
                    Array.Resize(ref vertSrcLists, cap);
                }
                int state = vertSrcState[v];
                if (state != 0) {
                    if (checkVertexSources) VerifyVertSrcCache(v, state);
                    return state;
                }
                var tmp = sourcesBufA;
                tmp.Clear();
                foreach (int e in k.Star(v)) {
                    int c = k.Seg[e];
                    if (c < 0) continue;
                    // the hull edges of a hull domain count (D13: the hull is its boundary, so an input segment at a small angle to it makes a
                    // small input angle as two segments would; found with CDT's issue-211, a segment at 0.096 degrees to a hull edge)
                    var cs = k.Sources[c];
                    for (int i = 0; i < cs.Count; ++i) {
                        int src = cs[i];
                        if (!tmp.Contains(src)) tmp.Add(src);
                    }
                }
                if (tmp.Count == 0) {
                    vertSrcState[v] = -1;
                    return -1;
                }
                if (tmp.Count == 1) {
                    int s = tmp[0] + 1;
                    vertSrcState[v] = s;
                    return s;
                }
                var list = vertSrcLists[v];
                if (list == null) { list = new List<int>(tmp.Count); vertSrcLists[v] = list; }
                else list.Clear();
                list.AddRange(tmp);
                vertSrcState[v] = -2;
                return -2;
            }

            bool SpansSmallAngle(int p, int q)
            {
                int sp = EnsureVertSrc(p);
                if (sp == -1) return false;
                int sq = EnsureVertSrc(q);
                if (sq == -1) return false;
                if (sp >= 1 && sq >= 1) {
                    int a = sp - 1, c = sq - 1;
                    return a != c && NearSmallAngle(a, c, k.Point(p), k.Point(q));
                }
                var P = k.Point(p); var Qv = k.Point(q);
                if (sp >= 1) {
                    int a = sp - 1;
                    var lq = vertSrcLists[q];
                    for (int j = 0; j < lq.Count; ++j) {
                        int c = lq[j];
                        if (a != c && NearSmallAngle(a, c, P, Qv)) return true;
                    }
                    return false;
                }
                if (sq >= 1) {
                    int c = sq - 1;
                    var lp = vertSrcLists[p];
                    for (int i = 0; i < lp.Count; ++i) {
                        int a = lp[i];
                        if (a != c && NearSmallAngle(a, c, P, Qv)) return true;
                    }
                    return false;
                }
                var listP = vertSrcLists[p];
                var listQ = vertSrcLists[q];
                for (int i = 0; i < listP.Count; ++i) {
                    int a = listP[i];
                    for (int j = 0; j < listQ.Count; ++j) {
                        int c = listQ[j];
                        if (a != c && NearSmallAngle(a, c, P, Qv)) return true;
                    }
                }
                return false;
            }

            /// <summary> two sources that make an input angle below the bound: whether and where their input segments meet, in a common
            /// scale (Small: the strict test in doubles SpansSmallAngle uses; Meets: the exact test ApexExempt uses) </summary>
            struct SmallPair
            {
                internal bool Small;
                internal bool Meets;   // angle small, and the closed segments meet (exact)
                internal int Kind;     // 1 a shared endpoint, 2 a T-junction or a crossing
                internal int Scale;
                internal Vector2d From, Apex;   // s1's start (unscaled), the apex relative to it (scaled)
            }

            // per ordered pair of sources (they do not change during refinement): the angle test once, not on every query
            readonly Dictionary<long, SmallPair> smallPairs = new Dictionary<long, SmallPair>(PairKeys.Comparer);

            /// <summary> how the closed input segments s1 and s2 meet, exactly: 0 not at all (or collinear), 1 at a shared endpoint, 2 elsewhere
            /// (an end on the other's interior, or a proper crossing) </summary>
            static int MeetKind(ConstrainedDelaunayMesh2.Source s1, ConstrainedDelaunayMesh2.Source s2)
                => MeetKind(new Vector2d(s1.AX, s1.AY), new Vector2d(s1.BX, s1.BY), new Vector2d(s2.AX, s2.AY), new Vector2d(s2.BX, s2.BY));

            internal static int MeetKind(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
                if (o1 == 0 && o2 == 0) return 0;   // collinear: no apex
                if (o1 * o2 > 0 || o3 * o4 > 0) return 0;
                return a == c || a == d || b == c || b == d ? 1 : 2;
            }

            SmallPair PairOf(int a, int c)
            {
                // on the grid the input angles are those of the input segments, not of their snapped chains (the oracle judges the
                // input; a chain bends by up to half a pixel)
                var s1 = CachedOriginOf(a); var s2 = CachedOriginOf(c);
                if (grid != null && s1.AX == s2.AX && s1.AY == s2.AY && s1.BX == s2.BX && s1.BY == s2.BY)
                    return default(SmallPair);
                double d1x = s1.BX - s1.AX, d1y = s1.BY - s1.AY, d2x = s2.BX - s2.AX, d2y = s2.BY - s2.AY;
                // exact axis-aligned parallel (cross == 0) or exact 90 degrees (sin^2 == 1): never a small pair
                if ((d1x == 0 && d2x == 0) || (d1y == 0 && d2y == 0) || (d1x == 0 && d2y == 0) || (d1y == 0 && d2x == 0))
                    return default(SmallPair);
                // fast-reject angles clearly >= 60 deg (sin^2 > 0.76) in the safe normal double range without ScaleB, Sqrt, or dictionary lookup
                double l1sq = d1x * d1x + d1y * d1y, l2sq = d2x * d2x + d2y * d2y;
                if (l1sq > 1e-140 && l2sq > 1e-140 && l1sq < 1e140 && l2sq < 1e140) {
                    double cr = d1x * d2y - d1y * d2x;
                    if (cr * cr > 0.76 * (l1sq * l2sq)) return default(SmallPair);
                }
                long key = ((long)a << 32) | (uint)c;
                if (smallPairs.TryGetValue(key, out var pair)) return pair;
                pair = new SmallPair();
                // all in a common scale by a power of two (no underflow at small magnitudes, the same bits at any 2^k)
                double ox = s2.AX - s1.AX, oy = s2.AY - s1.AY;
                int ex = Math.Max(ScaleOf(d1x, d1y, d2x, d2y), ScaleOf(ox, oy, 0, 0));
                d1x = ExactPoint3.ScaleB(d1x, -ex); d1y = ExactPoint3.ScaleB(d1y, -ex); d2x = ExactPoint3.ScaleB(d2x, -ex); d2y = ExactPoint3.ScaleB(d2y, -ex);
                ox = ExactPoint3.ScaleB(ox, -ex); oy = ExactPoint3.ScaleB(oy, -ex);
                double cross = d1x * d2y - d1y * d2x, l1 = Math.Sqrt(d1x * d1x + d1y * d1y), l2 = Math.Sqrt(d2x * d2x + d2y * d2y);
                if (Math.Abs(cross) > 0 && l1 > 0 && l2 > 0) {
                    double sin = Math.Abs(cross) / (l1 * l2);
                    // small means strictly below 60 degrees (SmallPairSin2) by the oracle's slack 2^-30 on sin^2 (its AngleBound), and by 2^-40 more for
                    // the rounding of sin^2 here (about 20 units of 2^-53 by the error analysis; 200k random pairs: at most 2.75): never
                    // small where the oracle would not excuse the triangle. 2^-40 = 8192 units is a proven margin, which no mutation test
                    // can pin. Known limit: a segment about 2^1000 times shorter than the other has a subnormal scaled direction, and the
                    // bound no longer holds. A relative 1e-9 (2.5e-10 at 30 degrees) was more lenient than the oracle's 9.3e-10, and
                    // triangles at an input angle just below the bound were kept without the oracle's excuse (found by review of the
                    // small-angle design)
                    if (sin * sin < SmallPairSin2 - SmallAngleSlack) {
                        // where the lines meet
                        double t1 = (ox * d2y - oy * d2x) / cross;
                        double t2 = (ox * d1y - oy * d1x) / cross;
                        // for ApexExempt (which excuses no triangle): the closed segments meet, decided exactly (the oracle's t in
                        // [0, 1]); the test in doubles below misses a shared endpoint when t rounds to 1 + eps
                        int kind = MeetKind(s1, s2);
                        // off the grid an end within the tolerance of the other segment is a vertex of its chain (O11, InsertPiece and
                        // MergeNearPoints), so the chains meet there, at that end, although the input segments miss each other by a
                        // rounding: a T-junction rotated or scaled into doubles is one (#664: an end 4e-17 beside the other segment, no
                        // exemption, a cascade along the whole pair to the Steiner limit). The oracle's small-input-angle excuse takes
                        // the same end as the apex, within its tube (twice this tolerance)
                        bool nearMeet = false;
                        Vector2d nearEnd = default(Vector2d);
                        if (kind == 0 && grid == null && b.EndWithinTolerance(s1, s2, out nearEnd)) { kind = 2; nearMeet = true; }
                        Vector2d apex;
                        if (nearMeet) {
                            apex = new Vector2d(ExactPoint3.ScaleB(nearEnd.x - s1.AX, -ex), ExactPoint3.ScaleB(nearEnd.y - s1.AY, -ex));
                        } else if (kind == 1) {
                            // exact shared endpoint: matters where two segments both end at the shared vertex at ~1e-9..1e-12 rad with nearby vertices (avoids t1 * d1 rounding off the vertex)
                            var s1a = new Vector2d(s1.AX, s1.AY);
                            var s1b = new Vector2d(s1.BX, s1.BY);
                            var s2a = new Vector2d(s2.AX, s2.AY);
                            var s2b = new Vector2d(s2.BX, s2.BY);
                            var sharedEnd = (s1a == s2a || s1a == s2b) ? s1a : s1b;
                            apex = new Vector2d(ExactPoint3.ScaleB(sharedEnd.x - s1.AX, -ex), ExactPoint3.ScaleB(sharedEnd.y - s1.AY, -ex));
                        } else {
                            apex = new Vector2d(t1 * d1x, t1 * d1y);
                        }
                        if (kind > 0) {
                            pair.Meets = true; pair.Kind = kind; pair.Scale = ex;
                            pair.From = new Vector2d(s1.AX, s1.AY); pair.Apex = apex;
                        }
                        // for SpansSmallAngle: the apex is on both segments, an input angle, not two lines that would meet far away
                        // (slightly stricter than the oracle's exact test, so that rounding never exempts what it would not); or exact
                        // shared endpoint (kind == 1); or the chains meet at an end within the tolerance
                        if (nearMeet || kind == 1 || !(t1 < 1e-12 && t1 != 0 || t1 > 1 || t2 < 1e-12 && t2 != 0 || t2 > 1 || t1 < 0 || t2 < 0)) {
                            pair.Small = true; pair.Scale = ex;
                            pair.From = new Vector2d(s1.AX, s1.AY); pair.Apex = apex;
                        }
                    }
                }
                smallPairs.Add(key, pair);
                return pair;
            }

            /// <summary>
            /// sources a and c make a small input angle (strict: Small, otherwise Meets), and p and q lie at distances from its apex within a
            /// factor of 1.5 of each other (2.24 on the squares; the oracle's SpansSmallInputAngle allows 1.5), on the same side of it
            /// </summary>
            bool NearSmallAngle(int a, int c, Vector2d P, Vector2d Qv, bool strict = true)
            {
                var pair = PairOf(a, c);
                if (!(strict ? pair.Small : pair.Meets)) return false;
                // p, q and the apex relative to s1's start, in the common scale
                var Pl = ScaleB(P - pair.From, -pair.Scale) - pair.Apex; var Ql = ScaleB(Qv - pair.From, -pair.Scale) - pair.Apex;
                double rp = Pl.LengthSquared, rq = Ql.LengthSquared;
                if (!(rp > 0) || !(rq > 0) || rp > 2.24 * rq || rq > 2.24 * rp) return false;
                // and p, q lie on the same side of the apex along their lines
                return Pl.Dot(Ql) > 0;
            }

            /// <summary> the input segment a snapped source comes from, as a source with its coordinates (itself if unknown) </summary>
            ConstrainedDelaunayMesh2.Source OriginOf(ConstrainedDelaunayMesh2.Source s)
            {
                if (!snap.TryOrigin(new Vector2d(s.AX, s.AY), new Vector2d(s.BX, s.BY), out var o)) return s;
                s.AX = o.a.x; s.AY = o.a.y; s.BX = o.b.x; s.BY = o.b.y;
                return s;
            }

            bool VertexHasSource(int v, int targetSrc)
            {
                int state = EnsureVertSrc(v);
                if (state == -1) return false;
                if (state >= 1) return state - 1 == targetSrc;
                return vertSrcLists[v].Contains(targetSrc);
            }

            long TriangleKey(int t)
            {
                int a = k.V[3 * t], c = k.V[3 * t + 1], d = k.V[3 * t + 2];
                // the triangle's vertex set, order-free, in 64 bits (collisions only make a triangle exempt that is not)
                ulong h = (ulong)Math.Min(a, Math.Min(c, d)) * 0x9E3779B97F4A7C15UL ^ (ulong)Math.Max(a, Math.Max(c, d)) * 0xC2B2AE3D27D4EB4FUL ^ (ulong)(a + c + d);
                return (long)h;
            }
        }
    }
}
