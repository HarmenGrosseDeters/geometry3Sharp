// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using ExactInt3 = g3.ConvexHull3.ExactInt3;

namespace g3
{
    public sealed partial class ExactMeshMinkowskiSum
    {
        /// <summary>
        /// Join neighbouring coplanar patches of the general operand to larger convex pieces before their hulls are built
        /// (docs/internal/design/EXACT_MINKOWSKI_SUM.md, "Joined convex patches"). Fewer and larger hulls, the same solid. For tests and
        /// measurements.
        /// </summary>
        internal bool JoinConvexPatches = true;

        const int SinglePatchGroupSize = 8;

        /// <summary>
        /// The rounding of the sum left defects. The same solid from one hull per coplanar patch has other vertices and faces before the
        /// rounding, and may round cleanly: it is computed once and taken if it is clean. ok: what the first try returns.
        /// </summary>
        bool retry_with_single_patches(bool ok)
        {
            if (JoinConvexPatches == false || SafeRounding == false) return ok;
            var sw = Stopwatch.StartNew();
            var other = new ExactMeshMinkowskiSum(MeshA, MeshB) {
                ReadOneSide = false,       // (they are read already)
                LeftoverCure = false,
                JoinConvexPatches = false, TreeGroupSize = Math.Max(TreeGroupSize, SinglePatchGroupSize), SafeRounding = SafeRounding, StrictRounding = StrictRounding,
                RoundingMaxDisplacement = RoundingMaxDisplacement, UnionMode = UnionMode, SingleArrangementPatchLimit = SingleArrangementPatchLimit,
                MaxConvexPointPairs = MaxConvexPointPairs, MaxPatchHulls = MaxPatchHulls, MaxArrangementPieces = MaxArrangementPieces, Cancellation = Cancellation
            };
            bool clean = other.Compute() && other.RoundingClean;
            CuresForTests += other.CuresForTests;
            if (other.Status == MinkowskiStatus.Cancelled)
                return fail(MinkowskiStatus.Cancelled, other.Error);
            if (clean) {
                take(other);
                ok = true;
            }
            Counts["single_patch_retry"] = clean ? 1 : 0;
            PhaseMilliseconds["single_patch_retry"] = sw.ElapsedMilliseconds;
            return ok;
        }

        // the results of another instance with the same operands
        void take(ExactMeshMinkowskiSum o)
        {
            Result = o.Result; Status = o.Status; Error = o.Error; ExecutionPath = o.ExecutionPath; RoundingClean = o.RoundingClean;
            ExactInputsToUnion = o.ExactInputsToUnion; HasSingleExactVolume = o.HasSingleExactVolume;
            MaxInputSumRoundingError = o.MaxInputSumRoundingError; MaxRoundingDrift = o.MaxRoundingDrift;
            exactVolume = o.exactVolume; ExactVolume = o.ExactVolume;
            RoundedVolumeNumerator = o.RoundedVolumeNumerator; RoundedVolumeDenominator = o.RoundedVolumeDenominator; RoundedVolume = o.RoundedVolume;
            RoundingVolumeDifference = o.RoundingVolumeDifference; RoundingVolumeRelativeDifference = o.RoundingVolumeRelativeDifference;
            ResultExactVertices = o.ResultExactVertices; PreRoundingTopology = o.PreRoundingTopology;
            RoundedVolumeRational = o.RoundedVolumeRational;
            Counts = o.Counts; PhaseMilliseconds = o.PhaseMilliseconds;
            ExactOrient3dCalls = o.ExactOrient3dCalls; BigIntOrient3dCalls = o.BigIntOrient3dCalls;
        }

        /// <summary>
        /// Joins the coplanar patches of a closed operand G to clusters P whose convex hull lies in the solid of G. Then
        /// P ⊕ C ⊂ conv(P) ⊕ C ⊂ G ⊕ C, so one hull replaces the hulls of all patches of P, and the union stays G ⊕ C.
        ///
        /// A cluster is grown over the patch adjacency (greedy, largest patches first) as long as every patch of it lies in a
        /// supporting plane of the cluster's vertices. It is accepted if
        ///   (1) no other triangle of G meets the open hull (each has a plane that separates it from the hull weakly), and
        ///   (2) the winding number of G at one point of the open hull is positive.
        /// The triangles of the cluster lie on the boundary of the hull, so by (1) no triangle of G meets the open hull: the winding
        /// number is constant there and (2) makes all of it solid. If (1) fails, the longest accepted prefix of the growth order is
        /// taken (the hulls of the prefixes are nested, so (1) is monotone).
        ///
        /// Every decision is an exact sign on the input coordinates; the growth order uses areas on the common grid. So the result
        /// is the same bit for bit under scaling by 2^k. A triangle for which no separating plane is found only makes a cluster
        /// smaller.
        /// </summary>
        sealed class ConvexPatchJoiner
        {
            // Bounds of one cluster: the growth compares every patch with every vertex of it, and the hull of the cluster and the
            // tool is built from all vertex sums.
            internal const int MaxClusterPatches = 512;
            internal const int MaxClusterVertexSums = 1 << 16;

            readonly List<CoplanarPatch> patches;
            readonly ExactInt3[] grid;
            readonly Vector3d[] position;
            readonly int maxClusterVertices;
            readonly System.Threading.CancellationToken cancellation;

            readonly List<Index3i> triangles = new List<Index3i>();
            readonly List<int> trianglePatch = new List<int>();
            readonly List<int>[] neighbours;
            readonly TriangleBoxTree tree;
            readonly double outsideX;   // greater than every x of G

            // The hull under test: vertices (ids in grid), outward faces, edges with their two faces.
            int[] hullVertices;
            Index3i[] hullFaces;
            readonly List<Index4i> hullEdges = new List<Index4i>();
            readonly Dictionary<long, int> edgeFace = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            readonly int[] clusterOfPatch;
            sbyte[] faceSigns = new sbyte[0];

            public long HullTests;

            // the place of each patch in the list that Join returns; -1 for the patches that it did not reach (more than max clusters)
            public int[] ClusterOfPatch { get { return clusterOfPatch; } }

            public ConvexPatchJoiner(List<CoplanarPatch> patches, ExactInt3[] grid, GridMesh source, int toolVertices,
                System.Threading.CancellationToken cancellation)
            {
                this.patches = patches;
                this.grid = grid;
                this.cancellation = cancellation;
                maxClusterVertices = MaxClusterVertexSums / Math.Max(1, toolVertices);
                position = new Vector3d[grid.Length];
                foreach (int vid in source.VertexLocalByVid.Keys)
                    position[source.VertexToUnique[vid]] = source.Source.GetVertex(vid);

                clusterOfPatch = new int[patches.Count];
                neighbours = new List<int>[patches.Count];
                var patchOfEdge = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                var boxes = new List<AxisAlignedBox3d>();
                AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                for (int i = 0; i < patches.Count; ++i) {
                    clusterOfPatch[i] = -1;
                    foreach (Index3i t in patches[i].Triangles) {
                        triangles.Add(t);
                        trianglePatch.Add(i);
                        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                        for (int j = 0; j < 3; ++j) {
                            box.Contain(position[t[j]]);
                            patchOfEdge[DirectedEdgeKey(t[j], t[(j + 1) % 3])] = i;
                        }
                        boxes.Add(box);
                        bounds.Contain(box);
                    }
                }
                for (int i = 0; i < patches.Count; ++i) {
                    var list = new List<int>();
                    foreach (Index3i t in patches[i].Triangles) {
                        for (int j = 0; j < 3; ++j) {
                            if (patchOfEdge.TryGetValue(DirectedEdgeKey(t[(j + 1) % 3], t[j]), out int o) && o != i && !list.Contains(o))
                                list.Add(o);
                        }
                    }
                    neighbours[i] = list;
                }
                tree = new TriangleBoxTree(boxes);
                outsideX = bounds.Max.x + bounds.Width;
            }

            /// <summary>
            /// the clusters in the order in which they are grown; a patch that joins no other one is returned as it is. More than max of
            /// them are refused, so the work ends there (max + 1 clusters, and patches without one: the list then lacks surface, no caller may use it)
            /// </summary>
            public List<CoplanarPatch> Join(int max)
            {
                int n = patches.Count;
                var order = new int[n];
                var area = new double[n];
                for (int i = 0; i < n; ++i) {
                    order[i] = i;
                    area[i] = grid_area(patches[i]);
                }
                Array.Sort(order, (i, j) => area[i] != area[j] ? area[j].CompareTo(area[i]) : i.CompareTo(j));

                var result = new List<CoplanarPatch>();
                var cluster = new List<int>();
                foreach (int seed in order) {
                    cancellation.ThrowIfCancellationRequested();
                    if (clusterOfPatch[seed] >= 0) continue;
                    if (result.Count > max) break;
                    grow(seed, cluster);
                    ExactInt3[] points = largest_accepted_prefix(cluster);
                    int id = result.Count;
                    foreach (int i in cluster)
                        clusterOfPatch[i] = id;
                    result.Add(points == null ? patches[seed] : new CoplanarPatch { LoopPoints = points });
                }
                return result;
            }

            double grid_area(CoplanarPatch patch)
            {
                double sum = 0;
                foreach (Index3i t in patch.Triangles) {
                    ExactInt3 u = grid[t.b] - grid[t.a], v = grid[t.c] - grid[t.a];
                    var ud = new Vector3d(ExactPoint3.ToDoubleNearest(u.X), ExactPoint3.ToDoubleNearest(u.Y), ExactPoint3.ToDoubleNearest(u.Z));
                    var vd = new Vector3d(ExactPoint3.ToDoubleNearest(v.X), ExactPoint3.ToDoubleNearest(v.Y), ExactPoint3.ToDoubleNearest(v.Z));
                    sum += ud.Cross(vd).Length;
                }
                return double.IsNaN(sum) ? 0 : sum;
            }

            // The side of vertex v of the plane through the vertices a, b, c (+1: the side of the normal), exactly.
            int side(int a, int b, int c, int v)
            {
                if (v == a || v == b || v == c)
                    return 0;
                return ExactPredicates.Orient3d(position[a], position[b], position[c], position[v]);
            }

            bool below_or_on(int patch, int v)
            {
                Index3i t = patches[patch].Triangles[0];
                return side(t.a, t.b, t.c, v) <= 0;
            }

            // Breadth-first growth from the seed over the patches that are still free.
            void grow(int seed, List<int> cluster)
            {
                cluster.Clear();
                var vertices = new List<int>();
                var hasVertex = new HashSet<int>();
                var seen = new HashSet<int> { seed };
                var queue = new Queue<int>();
                queue.Enqueue(seed);
                while (queue.Count > 0 && cluster.Count < MaxClusterPatches && (cluster.Count == 0 || vertices.Count < maxClusterVertices)) {
                    int p = queue.Dequeue();
                    if (!keeps_convex_position(cluster, vertices, hasVertex, p))
                        continue;
                    cluster.Add(p);
                    foreach (int v in patches[p].LoopUniqueIds) {
                        if (hasVertex.Add(v))
                            vertices.Add(v);
                    }
                    foreach (int o in neighbours[p]) {
                        if (clusterOfPatch[o] < 0 && seen.Add(o))
                            queue.Enqueue(o);
                    }
                }
            }

            bool keeps_convex_position(List<int> cluster, List<int> vertices, HashSet<int> hasVertex, int p)
            {
                foreach (int v in vertices) {
                    if (!below_or_on(p, v))
                        return false;
                }
                foreach (int v in patches[p].LoopUniqueIds) {
                    if (hasVertex.Contains(v)) continue;
                    foreach (int c in cluster) {
                        if (!below_or_on(c, v))
                            return false;
                    }
                }
                return true;
            }

            // Cuts the cluster to its longest prefix whose hull lies in the solid and returns the vertices of that hull; null (and the
            // seed alone) if that is no larger piece.
            ExactInt3[] largest_accepted_prefix(List<int> cluster)
            {
                int accepted = 1, rejected = cluster.Count + 1;
                ExactInt3[] points = null;
                int inner = -1;
                for (int count = cluster.Count; rejected - accepted > 1; count = (accepted + rejected) / 2) {
                    if (is_free_of_other_triangles(cluster, count, out ExactInt3[] p, out Vector3d q)) {
                        accepted = count;
                        points = p;
                        inner = p != null && is_inside_hull(q) && winding_number(q) > 0 ? 1 : 0;
                    } else
                        rejected = count;
                }
                if (points == null || inner != 1) {
                    points = null;
                    accepted = 1;
                }
                cluster.RemoveRange(accepted, cluster.Count - accepted);
                return points;
            }

            // Condition (1) for the first count patches. A planar cluster has no open hull: accepted, without points.
            bool is_free_of_other_triangles(List<int> cluster, int count, out ExactInt3[] points, out Vector3d inner)
            {
                cancellation.ThrowIfCancellationRequested();
                HullTests++;
                points = null;
                inner = Vector3d.Zero;
                var ids = new List<int>();
                var members = new HashSet<int>();
                var seen = new HashSet<int>();
                for (int i = 0; i < count; ++i) {
                    members.Add(cluster[i]);
                    foreach (int v in patches[cluster[i]].LoopUniqueIds) {
                        if (seen.Add(v))
                            ids.Add(v);
                    }
                }
                var gridPoints = new ExactInt3[ids.Count];
                var idOf = new Dictionary<ExactInt3, int>(ids.Count);
                for (int i = 0; i < ids.Count; ++i) {
                    gridPoints[i] = grid[ids[i]];
                    idOf[gridPoints[i]] = ids[i];
                }
                ConvexHull3.ExactGridHull h = ConvexHull3.ComputeExactGrid(gridPoints, mergeCoplanarFaces: true, cancellation: cancellation);
                if (h.Status == ConvexHull3.HullStatus.Cancelled)
                    throw new OperationCanceledException();
                if (h.Status != ConvexHull3.HullStatus.Success)
                    return true;

                set_hull(h, idOf);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int v in hullVertices) {
                    box.Contain(position[v]);
                    inner += position[v] / hullVertices.Length;
                }
                bool free = true;
                var hits = new List<int>();
                tree.Query(box, hits);
                for (int i = 0; i < hits.Count && free; ++i) {
                    if (!members.Contains(trianglePatch[hits[i]]))
                        free = is_separated_from_hull(triangles[hits[i]]);
                }
                if (free)
                    points = h.LocalVertices;
                return free;
            }

            void set_hull(ConvexHull3.ExactGridHull h, Dictionary<ExactInt3, int> idOf)
            {
                hullVertices = new int[h.LocalVertices.Length];
                for (int i = 0; i < hullVertices.Length; ++i)
                    hullVertices[i] = idOf[h.LocalVertices[i]];
                hullFaces = new Index3i[h.Triangles.Length];
                hullEdges.Clear();
                edgeFace.Clear();
                for (int f = 0; f < hullFaces.Length; ++f) {
                    Index3i t = h.Triangles[f];
                    t = hullFaces[f] = new Index3i(hullVertices[t.a], hullVertices[t.b], hullVertices[t.c]);
                    for (int j = 0; j < 3; ++j) {
                        int u = t[j], v = t[(j + 1) % 3];
                        if (edgeFace.TryGetValue(DirectedEdgeKey(v, u), out int g))
                            hullEdges.Add(new Index4i(u, v, f, g));
                        else
                            edgeFace[DirectedEdgeKey(u, v)] = f;
                    }
                }
                if (faceSigns.Length < 3 * hullFaces.Length)
                    faceSigns = new sbyte[6 * hullFaces.Length];
            }

            // True if a plane with the hull on one closed side and the triangle on the other is found: a face of the hull, the plane of
            // the triangle, or a plane through an edge of the hull and a vertex of the triangle. (The fourth kind, an edge of the
            // triangle with a vertex of the hull, found nothing more on real models.)
            bool is_separated_from_hull(Index3i t)
            {
                for (int f = 0; f < hullFaces.Length; ++f) {
                    Index3i h = hullFaces[f];
                    bool apart = true;
                    for (int k = 0; k < 3; ++k) {
                        int s = side(h.a, h.b, h.c, t[k]);
                        faceSigns[3 * f + k] = (sbyte)s;
                        apart &= s >= 0;
                    }
                    if (apart)
                        return true;
                }
                if (hull_side(t.a, t.b, t.c) != 0)
                    return true;
                for (int k = 0; k < 3; ++k) {
                    // the planes through vertex q and the edges between a face that q sees and one that it does not: they support the hull
                    int q = t[k], r = t[(k + 1) % 3], s = t[(k + 2) % 3];
                    foreach (Index4i e in hullEdges) {
                        if (faceSigns[3 * e.c + k] > 0 == faceSigns[3 * e.d + k] > 0)
                            continue;
                        int hs = hull_side(e.a, e.b, q);
                        if (hs != 0 && hs * side(e.a, e.b, q, r) <= 0 && hs * side(e.a, e.b, q, s) <= 0)
                            return true;
                    }
                }
                return false;
            }

            // The side of the plane through a, b, c on which the whole hull lies (+1, -1); 0 if it lies on both, or the three points
            // span no plane.
            int hull_side(int a, int b, int c)
            {
                int found = 0;
                foreach (int v in hullVertices) {
                    int s = side(a, b, c, v);
                    if (s == 0) continue;
                    if (found == -s)
                        return 0;
                    found = s;
                }
                return found;
            }

            bool is_inside_hull(Vector3d q)
            {
                foreach (Index3i h in hullFaces) {
                    if (ExactPredicates.Orient3d(position[h.a], position[h.b], position[h.c], q) >= 0)
                        return false;
                }
                return true;
            }

            // Winding number of G at q (not on G): the signed crossings of the ray from q in the direction of x. A through
            // an edge or a vertex crosses exactly one of the triangles there (ExactRayTriangle, perturbed rule).
            int winding_number(Vector3d q)
            {
                int winding = 0;
                var outside = new Vector3d(outsideX, q.y, q.z);
                var box = new AxisAlignedBox3d(q, outside);
                tree.Query(box, (i) => {
                    Index3i t = triangles[i];
                    if (ExactRayTriangle.RayHitPerturbed(q, outside, position[t.a], position[t.b], position[t.c]) == ExactRayTriangle.Ahead)
                        winding += ExactRayTriangle.LineCrossing(q, outside, position[t.a], position[t.b], position[t.c]);
                });
                return winding;
            }
        }
    }
}
