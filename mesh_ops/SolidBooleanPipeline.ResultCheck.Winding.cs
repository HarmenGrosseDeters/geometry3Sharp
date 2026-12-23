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

                public WindingNumber(DMesh3 m, int fastTerms = FastTerms)
                {
                    MinTerms = fastTerms;
                    if (m.TriangleCount == 0)
                        return;
                    tree = new DMeshAABBTree3(m, true);
                    // (builds its cache, before the parallel queries)
                    ExactWindingCache cache = tree.GetExactWindingCache();
                    if (!cache.UseDirectSum || cache.TriangleCount < fastTerms)
                        return;
                    tree.FWNBeta = Beta;
                    tree.EnsureFastWindingBoundCache();
                    AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(m);
                    onSurface = OnSurface * Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
                }

                /// <summary> the full sum </summary>
                public double Exact(Vector3d p) { return tree == null ? 0 : tree.WindingNumber(p); }

                /// <summary> the winding number, or a value on the same side of -/+ 1/2; clear: and of every k + 1/2 and every k -/+ ClearDistance </summary>
                public double At(Vector3d p, bool clear = false) { return At(p, clear, out _); }

                /// <summary> bound: how far the value may be from the winding number, 0 if it is the full sum </summary>
                public double At(Vector3d p, bool clear, out double bound)
                {
                    if (Fast) {
                        // (an iso far away: the first bound is taken as it is)
                        double w = tree.FastWindingNumberWithBound(p, 1e9, out _, out bound);
                        if (Decided(w, bound, clear)) {
                            // (on a triangle its part of the sum jumps by 1, and the full sum has a rule for it. At about 1e-9 of its size from a triangle, an edge or a corner the full sum itself hangs on
                            // the last digits, and the two may differ)
                            if (tree.FindNearestTriangle(p, onSurface) != DMesh3.InvalidID)
                                w = NearByRule(p);
                            if (Decided(w, bound, clear))
                                return w;
                        }
                    }
                    bound = 0;
                    return Exact(p);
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
