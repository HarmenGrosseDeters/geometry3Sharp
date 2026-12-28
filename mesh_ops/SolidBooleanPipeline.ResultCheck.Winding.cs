using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        internal sealed partial class ResultCheck
        {
            /// <summary>
            /// The winding number of a mesh as the check needs it. For a file that has as many open edges as triangles or more (its corners do not match) the full sum has a term for every triangle:
            /// 4 ms a point for 112000 of them. From fastTerms triangles on the boxes far away are taken as a whole there (FastWindingNumberWithBound), which comes with a proven bound of the error, and
            /// the value counts only where it is farther than that from all that the check compares it with. So each comparison has the outcome that the full sum gives; where the bound is too large for
            /// that, the full sum is taken. For all other files WindingNumber counts crossings of a ray and adds up the open edges only. That took a half of the time of the fast sum on real files with
            /// 5000 to 11000 open edges, and it is right on a triangle, where the rounding can turn the sign of a term of the fast sum
            /// </summary>
            internal sealed class WindingNumber
            {
                /// <summary> the triangles from which on the fast sum is worth its two caches </summary>
                internal const int FastTerms = 2000;
                /// <summary> how far from a whole number a winding number is still clear (see Clear) </summary>
                internal const double ClearDistance = 0.15;
                // (with the default 2 the bound is too large to decide at most points; 5 takes three times as long and decides hardly more)
                const double Beta = 3;
                // (a point nearer to a triangle than this share of the coordinates' size may be on it. The distance of FindNearestTriangle is off by up to 2^-26 of a triangle's size there)
                const double OnSurface = 1e-6;

                readonly DMeshAABBTree3 tree;
                readonly double onSurface;
                internal readonly int MinTerms;
                internal bool Fast { get { return onSurface > 0; } }

                public WindingNumber(DMesh3 m, int fastTerms = FastTerms) : this(m.TriangleCount == 0 ? null : new DMeshAABBTree3(m, true), fastTerms) { }

                /// <summary> of the mesh of tree (null: no triangle), which nothing else may use: its FWNBeta is set here </summary>
                public WindingNumber(DMeshAABBTree3 tree, int fastTerms = FastTerms)
                {
                    MinTerms = fastTerms;
                    if (tree == null || tree.Mesh.TriangleCount == 0)
                        return;
                    this.tree = tree;
                    // (builds its cache, before the parallel queries)
                    ExactWindingCache cache = tree.GetExactWindingCache();
                    if (!cache.UseDirectSum || cache.TriangleCount < fastTerms)
                        return;
                    tree.FWNBeta = Beta;
                    tree.EnsureFastWindingBoundCache();
                    AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(tree.Mesh);
                    onSurface = OnSurface * Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
                }

                /// <summary>
                /// is there a place of the winding number 0 between the triangle at from and to, inside the part with these triangles? Asked in the middle of each gap between two surfaces, as the part, its
                /// neighbours and the layers where they overlap can all be thinner than the step, up to the part's own opposite wall; and at to, if that wall lies behind it
                /// </summary>
                internal bool IsEmptyBetween(Vector3d from, Vector3d to, HashSet<int> own)
                {
                    double step = from.Distance(to);
                    if (tree == null || !(step > 0))
                        return Math.Abs(At(to)) <= 0.5;
                    // (started a little off the triangle, which can be there several times, up to the rounding of its corners)
                    double off = Math.Max(1e-6 * step, 1e-14 * from.MaxAbs), end = step;
                    var ray = new Ray3d(from + off / step * (to - from), (to - from) / step, true);
                    var hits = new List<int>();
                    tree.FindAllHitTriangles(ray, hits, step);
                    var walls = new List<double>();
                    foreach (int t in hits) {
                        double at = MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter;
                        if (!(at > off && at < step))
                            continue;
                        walls.Add(at);
                        if (own.Contains(t))
                            end = Math.Min(end, at);
                    }
                    walls.Sort();
                    double before = 0;
                    foreach (double at in walls) {
                        if (at > end)
                            break;
                        if (at - before > off && Math.Abs(At(ray.PointAt(0.5 * (before + at)))) <= 0.5)       // (finer: two bodies that touch, a rounding apart)
                            return true;
                        before = at;
                    }
                    return end == step && Math.Abs(At(to)) <= 0.5;
                }

                /// <summary> the full sum </summary>
                public double Exact(Vector3d p) { return tree == null ? 0 : tree.WindingNumber(p); }

                /// <summary> the winding number, or a value on the same side of -/+ 1/2; clear: and of every k + 1/2 and every k -/+ ClearDistance </summary>
                public double At(Vector3d p, bool clear = false) { return At(p, clear, out _); }

                /// <summary> bound: how far the value may be from the winding number, 0 if it is the full sum </summary>
                public double At(Vector3d p, bool clear, out double bound)
                {
                    if (Fast && TryFast(p, (v, b) => Decided(v, b, clear), out double w, out bound))
                        return w;
                    bound = 0;
                    return Exact(p);
                }

                /// <summary> 1: the winding number is above high, -1: below low (low is positive and at most high), 0: neither. As the full sum decides, also where that counts crossings and adds up the open edges </summary>
                public int Side(Vector3d p, double low, double high)
                {
                    if (tree == null)
                        return SideOf(0, low, high);
                    // (the rounding of a sum of up to millions of terms is far below 1e-9)
                    if (Fast && TryFast(p, (v, b) => Math.Abs(v - low) > b + 1e-9 && Math.Abs(v - high) > b + 1e-9, out double w, out _, true) && shadow(true, p, x => SideOf(x, low, high) == SideOf(w, low, high)))
                        return SideOf(w, low, high);
                    // (once, as At: the certified boundary sum of ExactWindingCache.EvaluateAbove would need two questions, and saved nothing where many edges are open)
                    if (tree.GetExactWindingCache().UseDirectSum)
                        ++FullSumsOfSide;
                    return SideOf(Exact(p), low, high);
                }

                /// <summary> is the winding number at least t, or at most -t? (t is positive.) As the full sum decides, as Side </summary>
                public bool IsAtLeast(Vector3d p, double t)
                {
                    if (tree == null)
                        return false;
                    if (Fast && TryFast(p, (v, b) => Math.Abs(Math.Abs(v) - t) > b + 1e-9, out double w, out _, true) && shadow(true, p, x => (Math.Abs(x) >= t) == (Math.Abs(w) >= t)))
                        return Math.Abs(w) >= t;
                    if (tree.GetExactWindingCache().UseDirectSum)
                        ++FullSumsOfSide;
                    return Math.Abs(Exact(p)) >= t;
                }

                // (run branch: every 8th answer of the fast sum against the full one)
                internal static long ShadowAsked, ShadowChecked, ShadowWrong;
                bool shadow(bool ofFast, Vector3d p, Func<double, bool> same)
                {
                    if (ofFast && (System.Threading.Interlocked.Increment(ref ShadowAsked) & 7) == 0) {
                        System.Threading.Interlocked.Increment(ref ShadowChecked);
                        if (same(Exact(p)) == false)
                            System.Threading.Interlocked.Increment(ref ShadowWrong);
                    }
                    return ofFast;
                }

                // test hook: how often Side() took a term for every triangle on this thread
                [ThreadStatic] internal static long FullSumsOfSide;

                static int SideOf(double w, double low, double high) { return w > high ? 1 : w < low ? -1 : 0; }

                // the fast sum, if its bound leaves no doubt by decided (value, bound). onlySide: w is compared and not handed on, so its last digits don't matter, and one arc tangent for all triangles
                // is enough
                bool TryFast(Vector3d p, Func<double, double, bool> decided, out double w, out double bound, bool onlySide = false)
                {
                    bound = double.PositiveInfinity;
                    w = onlySide ? tree.FastWindingWithin(p, out bound) : 0;
                    // (an iso far away: the first bound is taken as it is)
                    if (double.IsPositiveInfinity(bound))
                        w = tree.FastWindingNumberWithBound(p, 1e9, out _, out bound);
                    if (decided(w, bound) == false)
                        return false;
                    // (on a triangle its part of the sum jumps by 1, and the full sum has a rule for it. At about 1e-9 of its size from a triangle, an edge or a corner the full sum itself hangs on
                    // the last digits, and the two may differ)
                    if (tree.FindNearestTriangle(p, onSurface) != DMesh3.InvalidID)
                        w = NearByRule(p);
                    return decided(w, bound);
                }

                static bool Decided(double w, double bound, bool clear)
                {
                    double f = Math.Abs(w - Math.Round(w));
                    return clear ? Math.Abs(f - ClearDistance) > bound && 0.5 - f > bound : Math.Abs(Math.Abs(w) - 0.5) > bound;
                }

                // the same sum, with the terms of the triangles nearby as the full sum has them
                double NearByRule(Vector3d p)
                {
                    DMesh3 m = tree.Mesh;
                    var near = new List<int>();
                    double w = tree.FastWindingFar(p, near);
                    foreach (int t in near) {
                        Index3i v = m.GetTriangle(t);
                        w += ExactWindingCache.TriangleTerm(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c), p);
                    }
                    return w;
                }
            }
        }
    }
}
