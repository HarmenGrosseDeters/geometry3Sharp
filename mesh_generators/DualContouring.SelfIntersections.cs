// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // moving the vertices of intersecting triangles apart
    public partial class DualContouring
    {
        // minimize sum_i (n_i . (x - p_i))^2 around the mass point, with truncated pseudo-inverse,
        // and keep the result inside the cell
        /// <summary>
        /// Neighbouring polygons can fold through each other: around vertices on sharp features (QEF of
        /// rank 2 or 3: edges, corners), where fine and coarse cells meet, and where several thin sheets pass
        /// through few cells (eg a winding number field of a non-orientable input). If set, intersecting
        /// triangles are found with exact predicates and their vertices moved until none are left: halfway
        /// to a fallback position four times, then onto it (the QEF solution on the dominant plane only, which
        /// stays on one input surface), then onto a cell-clamped last resort (the cell center for a single-patch
        /// cell at the finest resolution, the clamped crossing centroid for a single-patch coarse cell, or halfway
        /// between the patch's in-cell grid-edge crossing centroid and the cell center for a multi-patch cell;
        /// always clamped inside the cell with QEFCellMargin so no vertex leaves its cell).
        /// </summary>
        public bool ResolveSelfIntersections = true;
        /// <summary>
        /// intersecting triangle pairs found before / left after resolving. Only pairs with a triangle that is not
        /// covered are looked for (see CoveredTriangles); two covered triangles cannot intersect.
        /// </summary>
        public int SelfIntersectionsFound, SelfIntersectionsLeft;
        /// <summary>
        /// true if the last Generate() checked its result for intersecting triangle pairs (exactly, as
        /// MeshRepairMetrics.SelfIntersections) and found none; false if some are left or nothing was checked
        /// (ResolveSelfIntersections false)
        /// </summary>
        public bool SelfIntersectionFree;
        /// <summary> rounds of the self-intersection resolve (each moves the vertices of the intersecting pairs) </summary>
        internal int MaxResolveRounds = 10;
        /// <summary> (tests) the last resolve built a tree of its mesh </summary>
        internal bool ResolveBuiltTree;

        // returns the time spent in the diagnostics (ms)
        long resolve_self_intersections(Func<int, Vector3d> fallback, Func<int, Vector3d> lastResort)
        {
            long diagnosticMs = 0;
            // only triangles the envelope criterion does not cover can intersect (a covered triangle lies in the
            // envelope of its grid edge, and the envelopes of different edges are disjoint): check those against all
            HashSet<int> candidates = new HashSet<int>();
            foreach (int t in Mesh.TriangleIndices())
                if (coveredTriangles.Contains(t) == false)
                    candidates.Add(t);
            CheckedTriangles = candidates.Count;
            // nothing to check (every triangle is covered): no tree is needed. It is built serially and cost about a fifth
            // of a MeshOffset run with millions of triangles (#3201)
            var tree = (candidates.Count > 0 || Diagnostics != null) ? new DMeshAABBTree3(Mesh, true) : null;
            ResolveBuiltTree = tree != null;
            var moves = new Dictionary<int, int>();
            for (int round = 0; round < MaxResolveRounds; ++round) {
                var moving = new HashSet<int>();
                int pairs = 0;
                object lockObj = new object();
                int[] cand = new int[candidates.Count];
                candidates.CopyTo(cand);
                gParallel.ForIndex(cand.Length, (k) => {
                    int ta = cand[k];
                    Index3i ia = Mesh.GetTriangle(ta);
                    Triangle3d A = new Triangle3d(Mesh.GetVertex(ia.a), Mesh.GetVertex(ia.b), Mesh.GetVertex(ia.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref A)) return;
                    AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                    var hits = new List<int>();
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                        NextBoxDF = (b, depth) => b.Intersects(box),
                        NextTriangleF = (tb) => {
                            if (tb == ta || (tb < ta && candidates.Contains(tb))) return;
                            Index3i ib = Mesh.GetTriangle(tb);
                            Triangle3d B = new Triangle3d(Mesh.GetVertex(ib.a), Mesh.GetVertex(ib.b), Mesh.GetVertex(ib.c));
                            if (ExactTriangleIntersection.IsDegenerate(ref B) == false && ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B))
                                hits.Add(tb);
                        }
                    });
                    if (hits.Count > 0) {
                        lock (lockObj) {
                            pairs += hits.Count;
                            moving.Add(ia.a); moving.Add(ia.b); moving.Add(ia.c);
                            foreach (int tb in hits) {
                                Index3i ib = Mesh.GetTriangle(tb);
                                moving.Add(ib.a); moving.Add(ib.b); moving.Add(ib.c);
                            }
                        }
                    }
                });
                if (round == 0) SelfIntersectionsFound = pairs;
                if (round == 0 && Diagnostics != null) {
                    // (serial again, all pairs of all triangles, covered ones included, each once: classify the
                    // triangles of the intersecting pairs)
                    var diagTimer = System.Diagnostics.Stopwatch.StartNew();
                    var hitTris = new HashSet<int>();
                    foreach (int ta in Mesh.TriangleIndices()) {
                        Index3i ia = Mesh.GetTriangle(ta);
                        Triangle3d A = new Triangle3d(Mesh.GetVertex(ia.a), Mesh.GetVertex(ia.b), Mesh.GetVertex(ia.c));
                        if (ExactTriangleIntersection.IsDegenerate(ref A)) continue;
                        AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                        byte clsA;
                        Diagnostics.TriangleClass.TryGetValue(tri_key(ia.a, ia.b, ia.c), out clsA);
                        tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                            NextBoxDF = (bx, depth) => bx.Intersects(box),
                            NextTriangleF = (tb) => {
                                if (tb <= ta) return;
                                Index3i ib = Mesh.GetTriangle(tb);
                                Triangle3d B = new Triangle3d(Mesh.GetVertex(ib.a), Mesh.GetVertex(ib.b), Mesh.GetVertex(ib.c));
                                if (ExactTriangleIntersection.IsDegenerate(ref B) == false && ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B)) {
                                    byte clsB;
                                    Diagnostics.TriangleClass.TryGetValue(tri_key(ib.a, ib.b, ib.c), out clsB);
                                    Diagnostics.Pairs++;
                                    if (clsA == 1 && clsB == 1) Diagnostics.CoveredPairs++;
                                    hitTris.Add(ta); hitTris.Add(tb);
                                }
                            }
                        });
                    }
                    foreach (int t in hitTris) {
                        Index3i it = Mesh.GetTriangle(t);
                        byte cls;
                        Diagnostics.TriangleClass.TryGetValue(tri_key(it.a, it.b, it.c), out cls);
                        Diagnostics.IntersectingByClass[cls]++;
                    }
                    diagnosticMs += diagTimer.ElapsedMilliseconds;
                }
                SelfIntersectionsLeft = pairs;
                if (pairs == 0) {
                    SelfIntersectionFree = true;
                    return diagnosticMs;
                }
                var targets = new List<KeyValuePair<int, Vector3d>>();
                foreach (int v in moving) {
                    int n;
                    moves.TryGetValue(v, out n);
                    moves[v] = n + 1;
                    Vector3d p = Mesh.GetVertex(v);
                    targets.Add(new KeyValuePair<int, Vector3d>(v,
                        (n < 4) ? Vector3d.Lerp(p, fallback(v), 0.5) : (n < 6) ? fallback(v) : lastResort(v)));
                }
                foreach (var kv in targets)
                    Mesh.SetVertex(kv.Key, kv.Value);
                tree = new DMeshAABBTree3(Mesh, true);
                candidates.Clear();
                foreach (int v in moving)
                    foreach (int tt in Mesh.VtxTrianglesItr(v))
                        candidates.Add(tt);
            }
            return diagnosticMs;
        }
    }
}
