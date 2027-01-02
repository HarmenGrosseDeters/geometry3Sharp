// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        [MethodImpl(JitHints.Optimize)]
        DMesh3 assemble(bool[] keep, bool[] flip)
        {
            PreparedInput[] prepared = currentPrepared;
            // (sub-steps in microseconds, "assembly.<step>_us" in PhaseMilliseconds)
            var steps = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
            int outCount = arr.Output.Count;
            int keptCount = 0;
            for (int i = 0; i < outCount; ++i)
                if (keep[i])
                    keptCount++;
            var tris = new List<Index3i>(keptCount);
            var source = new List<int>(keptCount);
            var flipped = new List<bool>(keptCount);
            for (int i = 0; i < outCount; ++i) {
                if (keep[i] == false)
                    continue;
                var ot = arr.Output[i];
                tris.Add(flip[i] ? new Index3i(ot.A, ot.C, ot.B) : new Index3i(ot.A, ot.B, ot.C));
                source.Add(ot.Source);
                flipped.Add(flip[i]);
            }
            // (per point id; the points of the pieces are below PointCount)
            var inputPoints = new bool[arr.PointCount];
            for (int m = 0; m < arr.VertexPoints.Length; ++m)
                foreach (int vid in arr.Meshes[m].VertexIndices())
                    if (m > 0 || AddedVertices == null || AddedVertices[vid] == false)
                        inputPoints[arr.Canonical(arr.VertexPoints[m][vid])] = true;
            steps.LapMicroseconds("assembly.gather");
            order_pieces(tris, source, flipped);
            steps.LapMicroseconds("assembly.order");
            List<int> triGroups = null;
            // (TrackSources: the pieces as they are before the simplification, which copies its list and leaves these)
            List<Index3i> pieces = tris;
            List<int> pieceSource = source;
            List<bool> pieceFlipped = flipped;
            ExactPlanarSimplify merged = null;
            SimplifyParallelComponents = 0;
            SimplifyKernelFallbacks = 0;
            SimplifyRemoveDegreeSum = 0;
            SimplifyDelaunayScans = 0;
            if (SimplifyFlatRegions) {
                // new points inside flat regions and on straight edges between them are not needed
                var clock = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
                if (TrackFaceProvenance) {
                    var simplify = new ExactPlanarSimplify(arr, tris, source, flipped);
                    simplify.EnablePreserveSources();
                    simplify.KernelEars = SimplifyKernelEars;
                    simplify.MinDegreeOrder = SimplifyMinDegreeOrder;
                    simplify.Run(inputPoints);
                    tris = simplify.Result(out source, out flipped);
                    RemovedVertices = simplify.Removed;
                    SimplifyParallelComponents = simplify.ParallelComponents;
                    SimplifyKernelFallbacks = simplify.KernelFallbacks;
                    SimplifyRemoveDegreeSum = simplify.RemoveDegreeSum;
                    SimplifyDelaunayScans = simplify.DelaunayScans;
                } else if (PreserveTriangleGroups) {
                    var triGroupKeys = new int[arr.Triangles.Count];
                    for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                        var it = arr.Triangles[ti];
                        triGroupKeys[ti] = output_group_of(prepared, it.Mesh, it.Tid);
                    }
                    var simplify = new ExactPlanarSimplify(arr, tris, source, flipped);
                    merged = simplify;
                    simplify.SetGroupKeys(triGroupKeys);
                    simplify.KernelEars = SimplifyKernelEars;
                    simplify.MinDegreeOrder = SimplifyMinDegreeOrder;
                    simplify.Run(inputPoints);
                    tris = simplify.Result(out triGroups);
                    RemovedVertices = simplify.Removed;
                    SimplifyParallelComponents = simplify.ParallelComponents;
                    SimplifyKernelFallbacks = simplify.KernelFallbacks;
                    SimplifyRemoveDegreeSum = simplify.RemoveDegreeSum;
                    SimplifyDelaunayScans = simplify.DelaunayScans;
                } else {
                    var simplify = new ExactPlanarSimplify(arr, tris, source, flipped);
                    merged = simplify;
                    simplify.KernelEars = SimplifyKernelEars;
                    simplify.MinDegreeOrder = SimplifyMinDegreeOrder;
                    simplify.Run(inputPoints);
                    tris = simplify.Result();
                    RemovedVertices = simplify.Removed;
                    SimplifyParallelComponents = simplify.ParallelComponents;
                    SimplifyKernelFallbacks = simplify.KernelFallbacks;
                    SimplifyRemoveDegreeSum = simplify.RemoveDegreeSum;
                    SimplifyDelaunayScans = simplify.DelaunayScans;
                }
                clock.Lap("simplify");
                steps.LapMicroseconds("assembly.simplify");
            } else if (PreserveTriangleGroups && TrackFaceProvenance == false) {
                triGroups = new List<int>(tris.Count);
                for (int t = 0; t < tris.Count; ++t) {
                    var it = arr.Triangles[source[t]];
                    triGroups.Add(output_group_of(prepared, it.Mesh, it.Tid));
                }
            }

            SourceCover cover = null;
            if (TrackSources) {
                // (without merging: each triangle is its piece, with the source and flipped of the list it is in)
                cover = merged != null ? source_cover(merged, pieces, pieceSource, pieceFlipped, tris) : source_cover(null, tris, source, flipped, tris);
                steps.LapMicroseconds("assembly.sources");
            }

            // corner slots (3 per triangle) joined across the edges where the triangles are neighbours (a forest whose roots
            // are the smallest slots of their classes, whatever the order of the unions)
            int[] parent = ExactMeshEdgeGroups.NewForest(3 * tris.Count);
            // slot of point p in triangle t
            Func<int, int, int> slot = (t, p) => slot_of(tris, t, p);

            long[] edgeKeys; int[] edgeTri;
            ExactMeshEdgeGroups.GroupEdges(tris.Count, (t) => tris[t], out edgeKeys, out edgeTri);
            steps.LapMicroseconds("assembly.edges");
            // the pairs at the edges with more than two pieces
            var nonManifold = new List<KeyValuePair<long, List<KeyValuePair<int, int>>>>();
            join_slots(tris, parent, edgeKeys, edgeTri, nonManifold);
            steps.LapMicroseconds("assembly.pairing");

            // coordinates of the points used (rounded from the exact points, in parallel)
            int[] usedIndex;
            List<int> used = ExactMeshEdgeGroups.UsedPoints(tris, inputPoints.Length, out usedIndex);
            steps.LapMicroseconds("assembly.used");
            Vector3d[] coords = arr.PointsToVectors(used);
            steps.LapMicroseconds("assembly.coords");

            // vertices: one per class of corner slots, numbered in the order of their smallest slots
            // per vertex: its point, or for the split vertices -2 - their index into splitPoints (the edge's ends)
            int[] vids, rootSlot;
            int vertexCount = ExactMeshEdgeGroups.NumberClasses(parent, out vids, out rootSlot);
            var vertexPoint = new List<int>(vertexCount);
            var splitPoints = new List<Index2i>();
            for (int vid = 0; vid < vertexCount; ++vid)
                vertexPoint.Add(tris[rootSlot[vid] / 3][rootSlot[vid] % 3]);
            // Without edges of more than two pieces and without two pieces running an edge the same way, no triangle runs
            // an edge of the mesh the same way as the triangle already there (the vertices of an edge are those of
            // one pair of pieces), so append_triangle's checks before AppendTriangle cannot fail: skipped
            bool simple = NonManifoldEdges == 0 && ConflictEdges == 0;
            // (then the mesh is built in one go, with the ids that the appends below give)
            DMesh3 result = simple ? ExactMeshResultBuilder.TryBuild(tris, vids, vertexPoint, coords, usedIndex, edgeKeys, edgeTri) : null;
            bool built = result != null;
            if (built == false) {
                result = DMesh3.WithoutNormals();
                for (int vid = 0; vid < vertexCount; ++vid)
                    result.AppendVertex(coords[usedIndex[vertexPoint[vid]]]);
            }
            if (PreserveTriangleGroups)
                result.EnableTriangleGroups(0);

            steps.LapMicroseconds("assembly.vertices");
            // where the solid touches itself along an edge and its surface is connected around both ends, the pairs
            // at the edge get the same two vertices (the ends cannot be duplicated), which would give an edge with
            // more than two triangles: then the edge is split for each pair at a new vertex of its own (at the
            // midpoint, the same position for all pairs, like other contacts), so that every edge has two triangles
            var splitAt = new Dictionary<int, int>();       // slot 3 t + k (edge from corner k to k + 1) -> vertex
            // in a deterministic order (the new vertices are numbered in it): the edges and their pairs were found in
            // the order of point ids, which depends on the thread schedule; by the slot of the edge in its first
            // triangle, the pairs by their first triangle
            var nmOrder = new List<KeyValuePair<int, int>>();      // (sort key, index into nonManifold)
            for (int i = 0; i < nonManifold.Count; ++i) {
                if (nonManifold[i].Value.Count == 0)
                    continue;       // (no pairs: all pieces run the same way, nothing to split)
                int u = (int)(nonManifold[i].Key >> 32), v = (int)(nonManifold[i].Key & 0xFFFFFFFF);
                int t0 = int.MaxValue;
                foreach (var pair in nonManifold[i].Value)
                    t0 = Math.Min(t0, Math.Min(pair.Key, pair.Value));
                int ku = slot(t0, u) - 3 * t0, kv = slot(t0, v) - 3 * t0;
                nmOrder.Add(new KeyValuePair<int, int>(3 * t0 + (((ku + 1) % 3 == kv) ? ku : kv), i));
                nonManifold[i].Value.Sort((x, y) => Math.Min(x.Key, x.Value).CompareTo(Math.Min(y.Key, y.Value)));
            }
            nmOrder.Sort((x, y) => x.Key.CompareTo(y.Key));
            foreach (var ord in nmOrder) {
                var nm = nonManifold[ord.Value];
                int u = (int)(nm.Key >> 32), v = (int)(nm.Key & 0xFFFFFFFF);
                var byVertices = new Dictionary<long, List<KeyValuePair<int, int>>>(EdgeKeyComparer.Instance);
                var groups = new List<List<KeyValuePair<int, int>>>();      // (in the order of their first pair)
                foreach (var pair in nm.Value) {
                    long key = ExactMeshArrangement.EdgeKey(vids[slot(pair.Key, u)], vids[slot(pair.Key, v)]);
                    List<KeyValuePair<int, int>> group;
                    if (byVertices.TryGetValue(key, out group) == false) {
                        byVertices[key] = group = new List<KeyValuePair<int, int>>();
                        groups.Add(group);
                    }
                    group.Add(pair);
                }
                foreach (var group in groups) {
                    if (group.Count < 2)
                        continue;
                    SplitNonManifoldEdges++;
                    foreach (var pair in group) {
                        Vector3d mid = 0.5 * (coords[usedIndex[u]] + coords[usedIndex[v]]);
                        int m = result.AppendVertex(mid);
                        vertexPoint.Add(-2 - splitPoints.Count);
                        splitPoints.Add(new Index2i(u, v));
                        foreach (int t in new[] { pair.Key, pair.Value }) {
                            int ku = slot(t, u) - 3 * t, kv = slot(t, v) - 3 * t;
                            int k = ((ku + 1) % 3 == kv) ? ku : kv;     // the edge (u, v) or (v, u) of t
                            splitAt[3 * t + k] = m;
                        }
                    }
                }
            }

            steps.LapMicroseconds("assembly.split");
            // (TrackSources, where the triangles are appended one by one: per triangle id its triangle of tris)
            List<int> pieceOfTid = null;
            if (built) {
                if (TrackFaceProvenance) {
                    var prov = new TriangleProvenance[result.MaxTriangleID];
                    for (int i = 0; i < prov.Length; ++i)
                        prov[i] = TriangleProvenance.None;
                    for (int t = 0; t < tris.Count; ++t) {
                        TriangleProvenance p = provenance_of(prepared, source[t], flipped[t]);
                        prov[t] = p;
                        if (PreserveTriangleGroups)
                            result.SetTriangleGroup(t, output_group_of(prepared, p.MeshIndex, p.SourceTriangle));
                    }
                    ResultProvenance = prov;
                } else if (PreserveTriangleGroups) {
                    for (int t = 0; t < tris.Count; ++t)
                        result.SetTriangleGroup(t, triGroups[t]);
                }
            } else {
                if (TrackSources)
                    pieceOfTid = new List<int>(tris.Count);
                List<TriangleProvenance> provList = TrackFaceProvenance ? new List<TriangleProvenance>(tris.Count) : null;
                var poly = new List<int>();
                for (int t = 0; t < tris.Count; ++t) {
                    TriangleProvenance tp = TrackFaceProvenance ? provenance_of(prepared, source[t], flipped[t]) : TriangleProvenance.None;
                    int gid = PreserveTriangleGroups
                        ? (TrackFaceProvenance ? output_group_of(prepared, tp.MeshIndex, tp.SourceTriangle) : triGroups[t])
                        : 0;
                    poly.Clear();
                    int first = -1;
                    for (int k = 0; k < 3; ++k) {
                        poly.Add(vids[3 * t + k]);
                        int m;
                        if (splitAt.TryGetValue(3 * t + k, out m)) {
                            if (first < 0) first = poly.Count;
                            poly.Add(m);
                        }
                    }
                    if (first < 0) {
                        int tid = simple ? result.AppendTriangle(poly[0], poly[1], poly[2]) : DMesh3.InvalidID;
                        if (tid < 0)
                            tid = append_triangle(result, poly[0], poly[1], poly[2], vertexPoint);
                        if (tid >= 0) {
                            if (PreserveTriangleGroups) result.SetTriangleGroup(tid, gid);
                            if (provList != null) {
                                while (provList.Count <= tid) provList.Add(TriangleProvenance.None);
                                provList[tid] = tp;
                            }
                            if (pieceOfTid != null) {
                                while (pieceOfTid.Count <= tid) pieceOfTid.Add(-1);
                                pieceOfTid[tid] = t;
                            }
                        }
                        continue;
                    }
                    // fan from a split vertex: it is on one edge, so no fan triangle is degenerate
                    int n = poly.Count;
                    for (int j = 1; j + 1 < n; ++j) {
                        int tid = append_triangle(result, poly[first], poly[(first + j) % n], poly[(first + j + 1) % n], vertexPoint);
                        if (tid >= 0) {
                            if (PreserveTriangleGroups) result.SetTriangleGroup(tid, gid);
                            if (provList != null) {
                                while (provList.Count <= tid) provList.Add(TriangleProvenance.None);
                                provList[tid] = tp;
                            }
                            if (pieceOfTid != null) {
                                while (pieceOfTid.Count <= tid) pieceOfTid.Add(-1);
                                pieceOfTid[tid] = t;
                            }
                        }
                    }
                }
                if (provList != null) {
                    var prov = new TriangleProvenance[result.MaxTriangleID];
                    for (int i = 0; i < prov.Length; ++i)
                        prov[i] = i < provList.Count ? provList[i] : TriangleProvenance.None;
                    ResultProvenance = prov;
                }
            }

            steps.LapMicroseconds("assembly.triangles");
            if (cover != null)
                Sources = build_sources(prepared, result, cover, pieceOfTid);
            // with an open input, the per-piece classification (front_generalized_winding) can keep pieces whose fans
            // around a vertex meet only at the vertex (the kept region's boundary, {w = 1/2}, does not run along mesh
            // edges): each such vertex gets one copy per fan, so that the result is a valid mesh without bowties
            if (any_generalized())
                SplitBowtieVertices = split_bowties(result, vertexPoint);

            // input vertices (kept by SafeRounding where possible) and exact coordinates
            resultFixed = new bool[vertexPoint.Count];
            for (int vid = 0; vid < vertexPoint.Count; ++vid)
                resultFixed[vid] = vertexPoint[vid] >= 0 && inputPoints[vertexPoint[vid]];
            // the exact point of each vertex, as an id: the arrangement's point id (equal exact points have one id), and
            // for a split vertex the midpoint of its edge, one id per edge beyond the point ids (copies at one edge share
            // it). Vertices at one double position with different ids are a contact the rounding made (SafeRounding)
            resultPointId = new int[vertexPoint.Count];
            var midpointId = new Dictionary<Index2i, int>();
            for (int vid = 0; vid < vertexPoint.Count; ++vid) {
                if (vertexPoint[vid] >= 0) {
                    resultPointId[vid] = vertexPoint[vid];
                } else {
                    Index2i uv = splitPoints[-2 - vertexPoint[vid]];
                    var key = new Index2i(Math.Min(uv.a, uv.b), Math.Max(uv.a, uv.b));
                    int id;
                    if (midpointId.TryGetValue(key, out id) == false)
                        midpointId[key] = id = arr.PointCount + midpointId.Count;
                    resultPointId[vid] = id;
                }
            }
            ResultExactVertices = null;
            if (ComputeExactVertices) {
                var exact = new ExactPoint3[vertexPoint.Count];
                for (int vid = 0; vid < vertexPoint.Count; ++vid) {
                    if (vertexPoint[vid] >= 0) {
                        exact[vid] = arr.ToInputExact(arr.Exact(vertexPoint[vid]));
                    } else {
                        Index2i uv = splitPoints[-2 - vertexPoint[vid]];
                        ExactPoint3 pu = arr.ToInputExact(arr.Exact(uv.a)), pv = arr.ToInputExact(arr.Exact(uv.b));
                        exact[vid] = ExactPoint3.Create(pu.X * pv.W + pv.X * pu.W, pu.Y * pv.W + pv.Y * pu.W, pu.Z * pv.W + pv.Z * pu.W, 2 * pu.W * pv.W);
                    }
                }
                ResultExactVertices = exact;
            }
            steps.LapMicroseconds("assembly.rest");
            return result;
        }

        // The kept pieces in an order that only their geometry gives (#1464): each piece with its corners rotated to start
        // at its smallest point, the pieces sorted by their three points; the points compared by
        // ExactMeshArrangement.ComparePoints (exact, a total order of the points, whatever their ids). Everything after it
        // follows the order of the pieces: the start of the holes and the flips of ExactPlanarSimplify, the numbers of
        // the result's vertices (the classes of corner slots, numbered by their smallest slot) and triangles, the splits of
        // edges where the result touches itself, and with them every choice MeshRoundingRepair makes by id. Before, the
        // pieces came in the order of the input triangles, so the same triangles with other ids or in another order gave
        // another mesh after the repair, and sometimes another verdict. Pieces with the same three points in the same
        // direction (two triangles of the result on one another) keep their order.
        // Why that order cannot change the output: nothing after this sort reads source and flipped apart from
        // ExactPlanarSimplify.group_of, which sorts a piece into the group of its oriented plane (the plane of its source triangle
        // with the orientation of its corners). Two pieces with the same three points in the same direction have the same
        // oriented plane, so they are in the same group, whichever source triangle each has. The group takes the source triangle
        // t and the sign (flipped) of the first piece met, and its decisions are groupSign * InCircle(t, ...): the exact
        // determinant in the projection that drops t's axis (the largest normal component, a tie broken the same way for every
        // triangle of one plane), times t.Sign, which undoes the mirroring of that projection, times the flipped sign. That is
        // the in-circle sign with respect to the oriented normal of the group, whichever of its triangles supplies t; the
        // filter, where it decides, returns the exact sign. Result() hands on the points only, not source or flipped.
        [MethodImpl(JitHints.Optimize)]
        void order_pieces(List<Index3i> tris, List<int> source, List<bool> flipped)
        {
            int n = tris.Count;
            if (n < 2)
                return;
            // the points of the pieces, ranked
            var rank = new int[arr.PointCount];
            var points = new List<int>();
            for (int i = 0; i < n; ++i) {
                Index3i f = tris[i];
                for (int k = 0; k < 3; ++k)
                    if (rank[f[k]] == 0) {
                        rank[f[k]] = 1;
                        points.Add(f[k]);
                    }
            }
            arr.SortPoints(points);
            for (int i = 0; i < points.Count; ++i)
                rank[points[i]] = i;
            // by the first two points as one integer (a sort of integers), then the pieces that share them by the third
            // point and their place in the list (in a manifold result no two pieces share a directed edge)
            var third = new int[n];
            var key = new long[n];
            var order = new int[n];
            for (int i = 0; i < n; ++i) {
                Index3i f = tris[i];
                int ra = rank[f.a], rb = rank[f.b], rc = rank[f.c];
                if (rb < ra && rb < rc) {
                    tris[i] = new Index3i(f.b, f.c, f.a);
                    key[i] = ((long)rb << 32) | (uint)rc;
                    third[i] = ra;
                } else if (rc < ra && rc < rb) {
                    tris[i] = new Index3i(f.c, f.a, f.b);
                    key[i] = ((long)rc << 32) | (uint)ra;
                    third[i] = rb;
                } else {
                    key[i] = ((long)ra << 32) | (uint)rb;
                    third[i] = rc;
                }
                order[i] = i;
            }
            Array.Sort(key, order);
            for (int i0 = 0, i1; i0 < n; i0 = i1) {
                i1 = i0 + 1;
                while (i1 < n && key[i1] == key[i0]) i1++;
                // (an insertion sort of the run: Array.Sort left its pieces in an unspecified order)
                for (int i = i0 + 1; i < i1; ++i) {
                    int x = order[i], j = i;
                    while (j > i0 && (third[order[j - 1]] > third[x] || (third[order[j - 1]] == third[x] && order[j - 1] > x))) {
                        order[j] = order[j - 1];
                        j--;
                    }
                    order[j] = x;
                }
            }
            var t2 = new Index3i[n];
            var s2 = new int[n];
            var f2 = new bool[n];
            for (int i = 0; i < n; ++i) {
                t2[i] = tris[order[i]];
                s2[i] = source[order[i]];
                f2[i] = flipped[order[i]];
            }
            for (int i = 0; i < n; ++i) {
                tris[i] = t2[i];
                source[i] = s2[i];
                flipped[i] = f2[i];
            }
        }

        // Joins the corner slots of the kept pieces across the edges where they are neighbours (assemble). The edges with two
        // pieces are decided in parallel, by blocks of the sorted edge list (a group belongs to the block it starts in): the union
        // of corner slots is an order-independent forest (ExactMeshEdgeGroups.Union), and the count of conflicts is summed per
        // block. The edges with more pieces (solids touching along an edge) are paired serially afterwards, in the order of the
        // sorted edges, which gives their list as before.
        [MethodImpl(JitHints.Optimize)]
        void join_slots(List<Index3i> tris, int[] parent, long[] edgeKeys, int[] edgeTri, List<KeyValuePair<long, List<KeyValuePair<int, int>>>> nonManifold)
        {
            int m = edgeKeys.Length;
            int blocks = ExactMeshEdgeGroups.Blocks(m), per = ExactMeshEdgeGroups.Per(m, blocks);
            bool atomic = blocks > 1;
            var conflicts = new int[blocks];
            var large = new List<int>[blocks];      // per block: the first entries of its groups with more than two pieces
            ExactMeshEdgeGroups.ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int hi = Math.Min(m, (b + 1) * per), g0 = b * per;
                // (the group that began in the block before is its)
                while (g0 > 0 && g0 < hi && edgeKeys[g0] == edgeKeys[g0 - 1])
                    g0++;
                for (int g1; g0 < hi; g0 = g1) {
                    g1 = g0 + 1;
                    while (g1 < m && edgeKeys[g1] == edgeKeys[g0]) g1++;
                    if (g1 - g0 == 2) {
                        int u = (int)(edgeKeys[g0] >> 32), v = (int)(edgeKeys[g0] & 0xFFFFFFFF);
                        // two pieces that run the edge the same way are not neighbours there (see ConflictEdges)
                        if (runs(tris[edgeTri[g0]], u, v) != runs(tris[edgeTri[g0 + 1]], u, v)) {
                            ExactMeshEdgeGroups.Union(parent, slot_of(tris, edgeTri[g0], u), slot_of(tris, edgeTri[g0 + 1], u), atomic);
                            ExactMeshEdgeGroups.Union(parent, slot_of(tris, edgeTri[g0], v), slot_of(tris, edgeTri[g0 + 1], v), atomic);
                        } else {
                            conflicts[b]++;
                        }
                    } else if (g1 - g0 > 2) {
                        if (large[b] == null)
                            large[b] = new List<int>();
                        large[b].Add(g0);
                    }
                }
            });
            var list = new List<int>();
            for (int b = 0; b < blocks; ++b) {
                ConflictEdges += conflicts[b];
                if (large[b] == null)
                    continue;
                foreach (int g0 in large[b]) {
                    int g1 = g0 + 1;
                    while (g1 < m && edgeKeys[g1] == edgeKeys[g0]) g1++;
                    int u = (int)(edgeKeys[g0] >> 32), v = (int)(edgeKeys[g0] & 0xFFFFFFFF);
                    list.Clear();
                    for (int g = g0; g < g1; ++g)
                        list.Add(edgeTri[g]);
                    list.Sort();        // (the first triangle is the reference half-plane; sort_by_key keeps them in order already)
                    var pairs = pair_around_edge(tris, list, u, v);
                    foreach (var pair in pairs) {
                        ExactMeshEdgeGroups.Union(parent, slot_of(tris, pair.Key, u), slot_of(tris, pair.Value, u), false);
                        ExactMeshEdgeGroups.Union(parent, slot_of(tris, pair.Key, v), slot_of(tris, pair.Value, v), false);
                    }
                    // (pieces left without a neighbour: an odd number, or more running one way than the other)
                    if (2 * pairs.Count < g1 - g0)
                        ConflictEdges++;
                    NonManifoldEdges++;
                    nonManifold.Add(new KeyValuePair<long, List<KeyValuePair<int, int>>>(edgeKeys[g0], pairs));
                }
            }
        }

        // The patches of classify: pieces of one mesh joined across the edges that are not on an intersection curve and have exactly
        // two pieces of that mesh with the same stack. Each group of equal edges is decided on its own, so the groups run in parallel
        // by blocks of the sorted edge list (a group belongs to the block it starts in), the pieces joined in an order-independent
        // forest (ExactMeshEdgeGroups.Union: the classes and their roots do not depend on the order); the joins of the L1 list are
        // collected per block and appended in block order, the order of the sorted edges as before.
        // local edge index 0..2 of edgeKey in ot, and directed half-edge orientation (true iff u < v)
        static int local_edge_index(ExactMeshArrangement.OutputTriangle ot, long edgeKey, out bool dir)
        {
            if (ExactMeshArrangement.EdgeKey(ot.A, ot.B) == edgeKey) { dir = ot.A < ot.B; return 0; }
            if (ExactMeshArrangement.EdgeKey(ot.B, ot.C) == edgeKey) { dir = ot.B < ot.C; return 1; }
            dir = ot.C < ot.A;
            return 2;
        }

        [MethodImpl(JitHints.Optimize)]
        void join_pieces(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, bool[] representative, bool keepNonRepStacks, long[] edgeKeys, int[] edgeTri, int[] parent, List<long> joins, CompactPieceStacks cStack = null)
        {
            byte[] safeEdge = safeSurfaceEdges;
            int m = edgeKeys.Length;
            int blocks = ExactMeshEdgeGroups.Blocks(m), per = ExactMeshEdgeGroups.Per(m, blocks);
            bool atomic = blocks > 1;
            var blockJoins = new List<long>[blocks];
            ExactMeshEdgeGroups.ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int hi = Math.Min(m, (b + 1) * per), g0 = b * per;
                // (the group that began in the block before is its)
                while (g0 > 0 && g0 < hi && edgeKeys[g0] == edgeKeys[g0 - 1])
                    g0++;
                var atEdge = new List<int>();
                List<long> myJoins = null;
                for (int g1; g0 < hi; g0 = g1) {
                    g1 = g0 + 1;
                    while (g1 < m && edgeKeys[g1] == edgeKeys[g0]) g1++;
                    if (arr.ConstraintEdges.Contains(edgeKeys[g0]))
                        continue;
                    // the pieces at the edge by mesh (stable insertion sort, the groups are small)
                    atEdge.Clear();
                    for (int g = g0; g < g1; ++g) {
                        int t = edgeTri[g], k = atEdge.Count;
                        atEdge.Add(t);
                        while (k > 0 && output[atEdge[k - 1]].Mesh > output[t].Mesh) {
                            atEdge[k] = atEdge[k - 1];
                            k--;
                        }
                        atEdge[k] = t;
                    }
                    for (int s0 = 0, s1 = 0; s0 < atEdge.Count; s0 = s1) {
                        s1 = s0 + 1;
                        while (s1 < atEdge.Count && output[atEdge[s1]].Mesh == output[atEdge[s0]].Mesh) s1++;
                        if (s1 - s0 != 2)
                            continue;
                        int a = atEdge[s0], bb = atEdge[s0 + 1];
                        // A dropped stack is null like "no stack", so the pair is skipped; nothing is lost, because equal stacks mean both pieces are representatives or neither is.
                        if (keepNonRepStacks == false && (representative[a] == false || representative[bb] == false))
                            continue;
                        bool sameSt = cStack != null ? cStack.SameStack(a, bb) : same_stack(stack[a], stack[bb]);
                        if (sameSt == false)
                            continue;
                        bool noSt = cStack != null ? !cStack.HasStack(a) : (stack[a] == null);
                        if (noSt) {
                            if (joins != null) {
                                if (myJoins == null)
                                    myJoins = new List<long>();
                                myJoins.Add(((long)a << 32) | (uint)bb);
                            }
                            // (#2409 lever 1: !ConstraintEdges + s1 - s0 == 2 + same_stack + stack[a] == null already implies
                            // global valence 2, because any non-coplanar triangle from another mesh sharing this edge puts it
                            // in ConstraintEdges and any coplanar triangle sharing it would overlap a or bb, making stack != null)
                            if (safeEdge != null) {
                                bool dirA, dirB;
                                int ka = local_edge_index(output[a], edgeKeys[g0], out dirA);
                                int kb = local_edge_index(output[bb], edgeKeys[g0], out dirB);
                                if (dirA != dirB) {
                                    safeEdge[3 * a + ka] = 1;
                                    safeEdge[3 * bb + kb] = 1;
                                }
                            }
                        }
                        ExactMeshEdgeGroups.Union(parent, a, bb, atomic);
                    }
                }
                blockJoins[b] = myJoins;
            });
            if (joins != null)
                for (int b = 0; b < blocks; ++b)
                    if (blockJoins[b] != null)
                        joins.AddRange(blockJoins[b]);
        }

        // vertices with an open input whose fans were split (assemble): for tests
        internal int SplitBowtieVertices;

        // every bowtie vertex of mesh (in vertex order) keeps the fan with its smallest triangle id; each other fan, in
        // the order of its smallest triangle id, gets a new vertex at the same position (vertexPoint extended): the same
        // result on every run. Splitting the fans at one vertex makes no new bowtie at another. Returns the vertices split
        [MethodImpl(JitHints.Optimize)]
        internal static int split_bowties(DMesh3 mesh, List<int> vertexPoint)
        {
            int split = 0, nv = mesh.MaxVertexID;
            var parent = new Dictionary<int, int>();
            var fans = new SortedDictionary<int, List<int>>();
            for (int vid = 0; vid < nv; ++vid) {
                if (mesh.IsVertex(vid) == false || mesh.IsBowtieVertex(vid) == false)
                    continue;
                // the fans: the triangles at vid joined across the edges at vid with two triangles
                parent.Clear();
                foreach (int tid in mesh.VtxTrianglesItr(vid))
                    parent[tid] = tid;
                foreach (int eid in mesh.VtxEdgesItr(vid)) {
                    Index2i et = mesh.GetEdgeT(eid);
                    if (et.b != DMesh3.InvalidID) {
                        int ra = root_of(parent, et.a), rb = root_of(parent, et.b);
                        if (ra != rb)
                            parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
                    }
                }
                // (each root is the smallest triangle id of its fan: roots only ever point to smaller ids)
                fans.Clear();
                foreach (int tid in new List<int>(parent.Keys)) {
                    int r = root_of(parent, tid);
                    if (fans.TryGetValue(r, out List<int> fan) == false)
                        fans[r] = fan = new List<int>();
                    fan.Add(tid);
                }
                if (fans.Count < 2)
                    continue;
                split++;
                bool first = true;
                foreach (List<int> fan in fans.Values) {
                    if (first) {
                        first = false;
                        continue;
                    }
                    int copy = mesh.AppendVertex(mesh.GetVertex(vid));
                    // (a mesh with free vertex ids gives one of them)
                    while (vertexPoint.Count <= copy)
                        vertexPoint.Add(-1);
                    vertexPoint[copy] = vertexPoint[vid];
                    fan.Sort();
                    foreach (int tid in fan) {
                        Index3i t = mesh.GetTriangle(tid);
                        if (t.a == vid) t.a = copy;
                        else if (t.b == vid) t.b = copy;
                        else t.c = copy;
                        mesh.SetTriangle(tid, t, false);
                    }
                }
            }
            return split;
        }

        static int root_of(Dictionary<int, int> parent, int x)
        {
            while (parent[x] != x)
                x = parent[x];
            return x;
        }

        // positions with two or more vertices (Contacts)
        static int count_contacts(DMesh3 mesh)
        {
            var seen = new Dictionary<Vector3d, int>();
            int contacts = 0;
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                // (-0.0 and 0.0 are one position: Vector3d's equality compares with ==, and double's hash is the same
                // for both, on .NET Framework as on .NET)
                int n;
                seen.TryGetValue(p, out n);
                if (n == 1)
                    contacts++;
                seen[p] = n + 1;
            }
            return contacts;
        }

        // per vertex of the last assembled result: is it an input vertex; the id of its exact point
        bool[] resultFixed;
        int[] resultPointId;

        [MethodImpl(JitHints.Optimize)]
        internal int append_triangle(DMesh3 result, int a, int b, int c, List<int> vertexPoint)
        {
            // (a triangle that would run an edge of the mesh the same way as the triangle there is not added there
            // either: the pieces' corners can be joined around both ends of an edge where they are not neighbours)
            if (runs_existing(result, a, b) == false && runs_existing(result, b, c) == false && runs_existing(result, c, a) == false) {
                int tid0 = result.AppendTriangle(a, b, c);
                if (tid0 >= 0)
                    return tid0;
            }
            // (an edge with more than two triangles that could not be split, or one that the triangle would run the
            // same way as the triangle there: kept, with copies of as few of its vertices as possible, so that it keeps
            // the neighbours it can have and no vertex is left without triangles)
            NonManifoldTriangles++;
            int[] f = { a, b, c };
            foreach (int mask in new[] { 1, 2, 4, 3, 5, 6, 7 }) {
                bool ok = true;
                for (int k = 0; k < 3 && ok; ++k) {
                    int k1 = (k + 1) % 3;
                    if ((mask & (1 << k)) == 0 && (mask & (1 << k1)) == 0) {
                        // (two corners that are the same vertex and both keep it: AppendTriangle refuses the triangle, so a mask that copies the third one only would lose it)
                        ok = f[k] != f[k1] && can_add_edge(result, f[k], f[k1]);
                    }
                    // (a vertex that keeps its place gets one more triangle: not past the 32,766 of a short count, #1693; AppendTriangle would refuse the triangle
                    // and it would be lost. The vertex that is full gets a copy, like those at an edge that cannot be added; the mask 7 copies all three)
                    if (ok && (mask & (1 << k)) == 0)
                        ok = result.vertex_refs_fit(f[k], 1);
                }
                if (ok == false)
                    continue;
                int[] g = new int[3];
                for (int k = 0; k < 3; ++k) {
                    g[k] = f[k];
                    if ((mask & (1 << k)) != 0) {
                        // (a vertex that is full: the triangles after this one that cannot stay at it go to the same copy while it has room, so that they share one seam,
                        // not one flap each; any other vertex gets a copy of its own for each triangle, as before)
                        bool full = result.vertex_refs_fit(f[k], 1) == false;
                        int copy;
                        if (full && fullVertexCopies != null && fullVertexCopiesOf == result && fullVertexCopies.TryGetValue(f[k], out copy) && result.vertex_refs_fit(copy, 1)) {
                            g[k] = copy;
                            continue;
                        }
                        g[k] = result.AppendVertex(result.GetVertex(f[k]));
                        vertexPoint.Add(vertexPoint[f[k]]);
                        if (full) {
                            if (fullVertexCopies == null || fullVertexCopiesOf != result) {
                                fullVertexCopies = new Dictionary<int, int>();
                                fullVertexCopiesOf = result;
                            }
                            fullVertexCopies[f[k]] = g[k];
                        }
                    }
                }
                int tid = result.AppendTriangle(g[0], g[1], g[2]);
                if (tid < 0)
                    DroppedTriangles++;       // (no known input: the copies are new vertices, so it cannot be refused for a count; counted, not hidden)
                return tid;
            }
            DroppedTriangles++;
            return DMesh3.InvalidID;
        }

        // output TriangleGroup id for input triangle (meshIndex, tid), preserving the input mesh's group (0 if ungrouped)
        // plus GroupOffsets[meshIndex] when configured
        int output_group_of(PreparedInput[] prepared, int meshIndex, int tid)
        {
            int offset = (GroupOffsets != null && meshIndex < GroupOffsets.Length) ? GroupOffsets[meshIndex] : 0;
            DMesh3 src = prepared[meshIndex].Source;
            int raw = src.HasTriangleGroups ? src.GetTriangleGroup(tid) : 0;
            return offset + raw;
        }

        // exact input provenance of arrangement input triangle arrTriIdx with assembly orientation flip isFlipped
        TriangleProvenance provenance_of(PreparedInput[] prepared, int arrTriIdx, bool isFlipped)
        {
            ExactMeshArrangement.InputTriangle it = arr.Triangles[arrTriIdx];
            int m = it.Mesh, tid = it.Tid;
            bool inputFlipped = false;
            if (prepared[m].Input != prepared[m].Source) {
                Index3i orig = prepared[m].Source.GetTriangle(tid);
                Index3i used = prepared[m].Input.GetTriangle(tid);
                inputFlipped = orig.a != used.a || orig.b != used.b || orig.c != used.c;
            }
            return new TriangleProvenance { MeshIndex = m, SourceTriangle = tid, Reversed = isFlipped ^ inputFlipped };
        }

        // ResultProvenance after SafeRounding: untouched triangles keep their exact pre-rounding provenance directly
        // (and restore their group if try_zip rolled back without a group id); triangles edited or created by
        // MeshRoundingRepair pick the candidate pre-rounding provenance at their vertices whose input triangle is
        // nearest to the edited triangle's centroid (computed per-candidate in a local frame shifted to tv.a and scaled
        // by an exact power of two, preferring consistently oriented candidates on near-coincident opposite-facing faces).
        internal void rederive_provenance(PreparedInput[] prepared, Index3i[] beforeTris, TriangleProvenance[] beforeProv)
        {
            var sources = new DMesh3[prepared.Length];
            for (int i = 0; i < prepared.Length; ++i)
                sources[i] = prepared[i].Source;
            ResultProvenance = RederiveProvenance(Result, sources, beforeTris, beforeProv,
                Rounding != null ? Rounding.MaxLength : 0.0, PreserveTriangleGroups, GroupOffsets);
        }

        static int rederive_group_of(IReadOnlyList<DMesh3> sources, int[] groupOffsets, int meshIndex, int tid)
        {
            int offset = (groupOffsets != null && meshIndex < groupOffsets.Length) ? groupOffsets[meshIndex] : 0;
            DMesh3 src = sources[meshIndex];
            int raw = src.HasTriangleGroups ? src.GetTriangleGroup(tid) : 0;
            return offset + raw;
        }

        // Shared static provenance re-derivation after rounding (used by ExactMeshBoolean and ExactMeshPartition).
        internal static TriangleProvenance[] RederiveProvenance(DMesh3 mesh, IReadOnlyList<DMesh3> sources,
            Index3i[] beforeTris, TriangleProvenance[] beforeProv, double roundingMaxLength,
            bool preserveTriangleGroups = false, int[] groupOffsets = null)
        {
            int maxT = mesh.MaxTriangleID;
            int nBefore = beforeTris.Length < beforeProv.Length ? beforeTris.Length : beforeProv.Length;
            var prov = new TriangleProvenance[maxT];
            for (int i = 0; i < maxT; ++i)
                prov[i] = TriangleProvenance.None;
            Dictionary<int, List<TriangleProvenance>> atVertex = null;
            List<TriangleProvenance> allUniqueBefore = null;
            TriangleBoxTree allTree = null;
            var allCorners = new List<Vector3d>();
            var hits = new List<int>();
            var cands = new List<TriangleProvenance>();
            for (int tid = 0; tid < maxT; ++tid) {
                if (mesh.IsTriangle(tid) == false)
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                if (tid < nBefore && beforeProv[tid].IsValid) {
                    Index3i bt = beforeTris[tid];
                    if (bt.a == tv.a && bt.b == tv.b && bt.c == tv.c) {
                        prov[tid] = beforeProv[tid];
                        if (preserveTriangleGroups)
                            mesh.SetTriangleGroup(tid, rederive_group_of(sources, groupOffsets, beforeProv[tid].MeshIndex, beforeProv[tid].SourceTriangle));
                        continue;
                    }
                }
                if (atVertex == null) {
                    atVertex = new Dictionary<int, List<TriangleProvenance>>();
                    for (int b = 0; b < nBefore; ++b) {
                        TriangleProvenance bp = beforeProv[b];
                        if (bp.IsValid == false || beforeTris[b].a < 0)
                            continue;
                        Index3i bt = beforeTris[b];
                        for (int k = 0; k < 3; ++k) {
                            int v = k == 0 ? bt.a : (k == 1 ? bt.b : bt.c);
                            List<TriangleProvenance> list;
                            if (atVertex.TryGetValue(v, out list) == false)
                                atVertex[v] = list = new List<TriangleProvenance>();
                            add_unique_prov(list, bp);
                        }
                    }
                }
                cands.Clear();
                for (int k = 0; k < 3; ++k) {
                    int v = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    List<TriangleProvenance> list;
                    if (atVertex.TryGetValue(v, out list))
                        for (int j = 0; j < list.Count; ++j)
                            add_unique_prov(cands, list[j]);
                }
                Vector3d p0 = mesh.GetVertex(tv.a), p1 = mesh.GetVertex(tv.b), p2 = mesh.GetVertex(tv.c);
                Vector3d e1 = new Vector3d(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
                Vector3d e2 = new Vector3d(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);
                Vector3d cRel = new Vector3d((e1.x + e2.x) / 3.0, (e1.y + e2.y) / 3.0, (e1.z + e2.z) / 3.0);
                double triScale = max_abs_vec(e1);
                double e2Scale = max_abs_vec(e2);
                if (e2Scale > triScale) triScale = e2Scale;
                Vector3d rn = scaled_cross(e1, e2);
                double orientTol = label_tolerance(roundingMaxLength, triScale);

                double[] dists = null;
                bool[] aligned = null;
                double minDist = double.PositiveInfinity;
                // (#3699: first the triangles that were at the vertices. Where none of them, facing the same way, is within the
                // rounding drift, the rounding has removed the vertices of the triangle this one stands for, eg a thin layer beside a cut:
                // then all old triangles near it)
                for (bool wide = cands.Count == 0; ; wide = true) {
                    if (wide) {
                        if (allUniqueBefore == null) {
                            allUniqueBefore = new List<TriangleProvenance>();
                            var seen = new HashSet<TriangleProvenance>();
                            var boxes = new List<AxisAlignedBox3d>();
                            for (int b = 0; b < beforeProv.Length; ++b)
                                if (beforeProv[b].IsValid && seen.Add(beforeProv[b])) {
                                    allUniqueBefore.Add(beforeProv[b]);
                                    Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
                                    sources[beforeProv[b].MeshIndex].GetTriVertices(beforeProv[b].SourceTriangle, ref va, ref vb, ref vc);
                                    boxes.Add(label_box(va, vb, vc));
                                    allCorners.Add(va);
                                    allCorners.Add(vb);
                                    allCorners.Add(vc);
                                }
                            allTree = new TriangleBoxTree(boxes);
                        }
                        if (allUniqueBefore.Count == 0)
                            break;
                        double atMost = double.PositiveInfinity;
                        for (int i = 0; i < cands.Count; ++i) {
                            double d = prov_dist(sources, cands[i], p0, cRel);
                            if (d < atMost)
                                atMost = d;
                        }
                        near_old(allTree, allCorners, p0, cRel, orientTol, atMost, hits);
                        cands.Clear();
                        for (int i = 0; i < hits.Count; ++i)
                            cands.Add(allUniqueBefore[hits[i]]);
                    }
                    if (cands.Count == 0)
                        break;
                    dists = new double[cands.Count];
                    aligned = new bool[cands.Count];
                    minDist = double.PositiveInfinity;
                    bool found = false;
                    for (int i = 0; i < cands.Count; ++i) {
                        Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
                        sources[cands[i].MeshIndex].GetTriVertices(cands[i].SourceTriangle, ref va, ref vb, ref vc);
                        double d = prov_dist(sources, cands[i], p0, cRel);
                        dists[i] = d;
                        if (d < minDist)
                            minDist = d;
                        Vector3d sn = scaled_cross(new Vector3d(vb.x - va.x, vb.y - va.y, vb.z - va.z), new Vector3d(vc.x - va.x, vc.y - va.y, vc.z - va.z));
                        if (cands[i].Reversed)
                            sn = new Vector3d(-sn.x, -sn.y, -sn.z);
                        aligned[i] = faces_the_same_way(rn, sn);
                        found |= aligned[i] && d <= orientTol;
                    }
                    if (wide || found)
                        break;
                }
                if (cands.Count == 0)
                    continue;

                // Prefer candidates with matching orientation when near-coincident opposite-facing faces tie within rounding drift.
                double alignCeiling = double.IsInfinity(minDist) ? double.PositiveInfinity : minDist + orientTol;
                bool hasAlignedNear = false;
                for (int i = 0; i < cands.Count; ++i)
                    if (aligned[i] && double.IsNaN(dists[i]) == false && dists[i] <= alignCeiling) {
                        hasAlignedNear = true;
                        break;
                    }

                // (#2709: candidates within the rounding drift of the nearest one all contain the triangle's centroid: a
                // coplanar same-orientation overlap. The exact path gives that overlap to the lowest input, so the lowest
                // input among them wins here too; the distance only decides inside that input.)
                int lowestMesh = int.MaxValue;
                for (int i = 0; i < cands.Count; ++i) {
                    if ((hasAlignedNear && aligned[i] == false) || double.IsNaN(dists[i]) || dists[i] > alignCeiling)
                        continue;
                    if (cands[i].MeshIndex < lowestMesh)
                        lowestMesh = cands[i].MeshIndex;
                }
                TriangleProvenance best = TriangleProvenance.None;
                double bestD = double.PositiveInfinity;
                for (int i = 0; i < cands.Count; ++i) {
                    if (hasAlignedNear && aligned[i] == false)
                        continue;
                    if (lowestMesh != int.MaxValue && cands[i].MeshIndex != lowestMesh)
                        continue;
                    double d = dists[i];
                    if (double.IsNaN(d))
                        continue;
                    if (best.IsValid == false || d < bestD || (d == bestD && compare_prov(cands[i], best) < 0)) {
                        bestD = d;
                        best = cands[i];
                    }
                }
                if (best.IsValid == false)
                    best = cands[0];
                prov[tid] = best;
                if (preserveTriangleGroups)
                    mesh.SetTriangleGroup(tid, rederive_group_of(sources, groupOffsets, best.MeshIndex, best.SourceTriangle));
            }
            return prov;
        }

        // TriangleGroups after SafeRounding when PreserveTriangleGroups is true and TrackFaceProvenance is false:
        // restores exact groups for any triangle edited or zipped by MeshRoundingRepair (for example try_zip appends
        // without a group id). Untouched triangles keep their pre-rounding group in O(1).
        internal void rederive_groups(Index3i[] beforeTris, Vector3d[] beforeVerts, int[] beforeGroup)
        {
            int maxT = Result.MaxTriangleID;
            Dictionary<int, List<int>> atVertex = null;
            var cands = new List<int>();
            List<int> allOld = null;
            TriangleBoxTree allTree = null;
            var allCorners = new List<Vector3d>();
            var hits = new List<int>();
            for (int tid = 0; tid < maxT; ++tid) {
                if (Result.IsTriangle(tid) == false)
                    continue;
                Index3i tv = Result.GetTriangle(tid);
                if (tid < beforeTris.Length) {
                    Index3i bt = beforeTris[tid];
                    if (bt.a == tv.a && bt.b == tv.b && bt.c == tv.c) {
                        Result.SetTriangleGroup(tid, beforeGroup[tid]);
                        continue;
                    }
                }
                if (atVertex == null) {
                    atVertex = new Dictionary<int, List<int>>();
                    for (int b = 0; b < beforeTris.Length; ++b) {
                        Index3i bt = beforeTris[b];
                        if (bt.a < 0)
                            continue;
                        for (int k = 0; k < 3; ++k) {
                            int v = k == 0 ? bt.a : (k == 1 ? bt.b : bt.c);
                            List<int> list;
                            if (atVertex.TryGetValue(v, out list) == false)
                                atVertex[v] = list = new List<int>();
                            list.Add(b);
                        }
                    }
                }
                cands.Clear();
                for (int k = 0; k < 3; ++k) {
                    int v = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    List<int> list;
                    if (atVertex.TryGetValue(v, out list))
                        for (int j = 0; j < list.Count; ++j)
                            add_unique_int(cands, list[j]);
                }
                Vector3d p0 = Result.GetVertex(tv.a), p1 = Result.GetVertex(tv.b), p2 = Result.GetVertex(tv.c);
                Vector3d cRel = new Vector3d(((p1.x - p0.x) + (p2.x - p0.x)) / 3.0, ((p1.y - p0.y) + (p2.y - p0.y)) / 3.0, ((p1.z - p0.z) + (p2.z - p0.z)) / 3.0);
                double scale1 = max_abs_vec(new Vector3d(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z));
                double scale2 = max_abs_vec(new Vector3d(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z));
                double tol = label_tolerance(Rounding != null ? Rounding.MaxLength : 0.0, scale2 > scale1 ? scale2 : scale1);
                Vector3d rn = scaled_cross(new Vector3d(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z), new Vector3d(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z));
                int bestIdx = -1;
                double minDist = double.PositiveInfinity;
                // (#3699: as in RederiveProvenance, all old triangles near it where none at its vertices that faces the same way is within
                // the rounding drift, and among those within the drift of the nearest, the ones that face the same way go first)
                for (bool wide = cands.Count == 0; ; wide = true) {
                    if (wide) {
                        if (allOld == null) {
                            allOld = new List<int>();
                            var boxes = new List<AxisAlignedBox3d>();
                            for (int b = 0; b < beforeTris.Length; ++b)
                                if (beforeTris[b].a >= 0) {
                                    allOld.Add(b);
                                    Vector3d va = beforeVerts[beforeTris[b].a], vb = beforeVerts[beforeTris[b].b], vc = beforeVerts[beforeTris[b].c];
                                    boxes.Add(label_box(va, vb, vc));
                                    allCorners.Add(va);
                                    allCorners.Add(vb);
                                    allCorners.Add(vc);
                                }
                            allTree = new TriangleBoxTree(boxes);
                        }
                        if (allOld.Count == 0)
                            break;
                        near_old(allTree, allCorners, p0, cRel, tol, minDist, hits);
                        cands.Clear();
                        for (int i = 0; i < hits.Count; ++i)
                            cands.Add(allOld[hits[i]]);
                    }
                    if (cands.Count == 0)
                        break;
                    var dists = new double[cands.Count];
                    var aligned = new bool[cands.Count];
                    minDist = double.PositiveInfinity;
                    bool found = false;
                    for (int i = 0; i < cands.Count; ++i) {
                        Index3i bt = beforeTris[cands[i]];
                        double d = before_dist(bt, beforeVerts, p0, cRel);
                        dists[i] = d;
                        if (d < minDist)
                            minDist = d;
                        Vector3d va = beforeVerts[bt.a], vb = beforeVerts[bt.b], vc = beforeVerts[bt.c];
                        aligned[i] = faces_the_same_way(rn, scaled_cross(new Vector3d(vb.x - va.x, vb.y - va.y, vb.z - va.z), new Vector3d(vc.x - va.x, vc.y - va.y, vc.z - va.z)));
                        found |= aligned[i] && d <= tol;
                    }
                    if (!wide && !found)
                        continue;
                    bool alignedNear = false;
                    for (int i = 0; i < cands.Count; ++i)
                        alignedNear |= aligned[i] && dists[i] <= minDist + tol;
                    bestIdx = -1;
                    double bestD = double.PositiveInfinity;
                    for (int i = 0; i < cands.Count; ++i) {
                        double d = dists[i];
                        if (double.IsNaN(d) || (alignedNear && (aligned[i] == false || d > minDist + tol)))
                            continue;
                        if (bestIdx < 0 || d < bestD || (d == bestD && (beforeGroup[cands[i]] < beforeGroup[bestIdx] || (beforeGroup[cands[i]] == beforeGroup[bestIdx] && cands[i] < bestIdx)))) {
                            bestD = d;
                            bestIdx = cands[i];
                        }
                    }
                    break;
                }
                if (cands.Count == 0)
                    continue;
                if (bestIdx < 0)
                    bestIdx = cands[0];
                Result.SetTriangleGroup(tid, beforeGroup[bestIdx]);
            }
        }

        // the distance by which a triangle's centroid may lie off the old triangle it stands for: the rounding's bound, or 2^-40 of its size
        static double label_tolerance(double roundingMaxLength, double triScale)
        {
            double scaleTol = (triScale > 0 && double.IsInfinity(triScale) == false) ? ldexp_exact(triScale, -40) : 0.0;
            return scaleTol > roundingMaxLength ? scaleTol : roundingMaxLength;
        }

        // whether two normals (of scaled_cross: of moderate size, or zero) are at most 60 degrees apart. A wall at right angles does not
        // face the same way, whatever the sign of its rounding noise; a triangle without a normal faces every way
        static bool faces_the_same_way(Vector3d a, Vector3d b)
        {
            double dot = a.x * b.x + a.y * b.y + a.z * b.z;
            double aa = a.x * a.x + a.y * a.y + a.z * a.z, bb = b.x * b.x + b.y * b.y + b.z * b.z;
            return dot >= 0 && dot * dot >= 0.25 * aa * bb;
        }

        static AxisAlignedBox3d label_box(Vector3d a, Vector3d b, Vector3d c)
        {
            var box = new AxisAlignedBox3d(a);
            box.Contain(b);
            box.Contain(c);
            return box;
        }

        // the distance from p0 + cRel to the triangle (va, vb, vc), in coordinates relative to p0
        static double relative_dist(Vector3d va, Vector3d vb, Vector3d vc, Vector3d p0, Vector3d cRel)
        {
            return cand_point_triangle_dist(cRel, new Vector3d(va.x - p0.x, va.y - p0.y, va.z - p0.z),
                new Vector3d(vb.x - p0.x, vb.y - p0.y, vb.z - p0.z), new Vector3d(vc.x - p0.x, vc.y - p0.y, vc.z - p0.z));
        }

        static double prov_dist(IReadOnlyList<DMesh3> sources, TriangleProvenance p, Vector3d p0, Vector3d cRel)
        {
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            sources[p.MeshIndex].GetTriVertices(p.SourceTriangle, ref va, ref vb, ref vc);
            return relative_dist(va, vb, vc, p0, cRel);
        }

        static double before_dist(Index3i t, Vector3d[] verts, Vector3d p0, Vector3d cRel)
        {
            return relative_dist(verts[t.a], verts[t.b], verts[t.c], p0, cRel);
        }

        // into hits: the old triangles (indices of the tree's boxes, three corners each) that include all within tol of the nearest to
        // p0 + cRel, where the nearest is at most atMost away: those whose box is within r of the point, r growing until one of them is
        // within r - tol
        static void near_old(TriangleBoxTree tree, List<Vector3d> corners, Vector3d p0, Vector3d cRel, double tol, double atMost, List<int> hits)
        {
            Vector3d p = new Vector3d(p0.x + cRel.x, p0.y + cRel.y, p0.z + cRel.z);
            // (p and the box of a query are rounded sums of coordinates)
            double slack = ldexp_exact(max_abs_vec(p), -48);
            for (double r = 2 * tol; ; r *= 16) {
                bool last = (r > 0 && r < atMost + tol) == false;
                if (last)
                    r = atMost + tol;
                double w = r + slack;
                hits.Clear();
                tree.Query(new AxisAlignedBox3d(p.x - w, p.y - w, p.z - w, p.x + w, p.y + w, p.z + w), hits);
                if (last)
                    return;
                for (int i = 0; i < hits.Count; ++i)
                    if (relative_dist(corners[3 * hits[i]], corners[3 * hits[i] + 1], corners[3 * hits[i] + 2], p0, cRel) <= r - tol)
                        return;
            }
        }

        static void add_unique_prov(List<TriangleProvenance> list, TriangleProvenance p)
        {
            for (int i = 0; i < list.Count; ++i)
                if (list[i].Equals(p))
                    return;
            list.Add(p);
        }

        static void add_unique_int(List<int> list, int x)
        {
            for (int i = 0; i < list.Count; ++i)
                if (list[i] == x)
                    return;
            list.Add(x);
        }

        internal static int compare_prov(TriangleProvenance a, TriangleProvenance b)
        {
            if (a.MeshIndex != b.MeshIndex) return a.MeshIndex < b.MeshIndex ? -1 : 1;
            if (a.SourceTriangle != b.SourceTriangle) return a.SourceTriangle < b.SourceTriangle ? -1 : 1;
            if (a.Reversed != b.Reversed) return a.Reversed ? 1 : -1;
            return 0;
        }

        static double max_abs_vec(Vector3d v)
        {
            if (double.IsNaN(v.x) || double.IsNaN(v.y) || double.IsNaN(v.z))
                return double.NaN;
            double ax = v.x < 0 ? -v.x : v.x;
            double ay = v.y < 0 ? -v.y : v.y;
            double az = v.z < 0 ? -v.z : v.z;
            double m = ax > ay ? ax : ay;
            return az > m ? az : m;
        }

        // Exact unbiased binary exponent e so that 2^e <= m < 2^(e+1) for positive finite m (including subnormals).
        internal static int ilogb_pos(double m)
        {
            long bits = BitConverter.DoubleToInt64Bits(m);
            int exp = (int)((bits >> 52) & 0x7FFL);
            if (exp == 0) {
                bits = BitConverter.DoubleToInt64Bits(m * 18014398509481984.0); // 2^54
                exp = (int)((bits >> 52) & 0x7FFL);
                return exp - 1023 - 54;
            }
            return exp - 1023;
        }

        // Exact power-of-two scaling across the full double exponent range (including subnormals).
        internal static double ldexp_exact(double x, int shift)
        {
            if (x == 0 || shift == 0)
                return x;
            while (shift > 512) {
                x *= BitConverter.Int64BitsToDouble((long)(1023 + 512) << 52);
                shift -= 512;
            }
            while (shift < -512) {
                x *= BitConverter.Int64BitsToDouble((long)(1023 - 512) << 52);
                shift += 512;
            }
            return x * BitConverter.Int64BitsToDouble((long)(shift + 1023) << 52);
        }

        static Vector3d scale_vec_pow2(Vector3d v, int shift)
        {
            return new Vector3d(ldexp_exact(v.x, shift), ldexp_exact(v.y, shift), ldexp_exact(v.z, shift));
        }

        // Power-of-two scaled cross product (immune to overflow/underflow across full double range).
        internal static Vector3d scaled_cross(Vector3d u, Vector3d v)
        {
            double mu = max_abs_vec(u), mv = max_abs_vec(v);
            if (mu <= 0 || mv <= 0 || double.IsNaN(mu) || double.IsNaN(mv) || double.IsInfinity(mu) || double.IsInfinity(mv))
                return Vector3d.Zero;
            Vector3d su = scale_vec_pow2(u, -ilogb_pos(mu));
            Vector3d sv = scale_vec_pow2(v, -ilogb_pos(mv));
            return new Vector3d(su.y * sv.z - su.z * sv.y, su.z * sv.x - su.x * sv.z, su.x * sv.y - su.y * sv.x);
        }

        // Euclidean distance from p to closed triangle (a, b, c) with per-candidate exact power-of-two scaling
        // (exact under 2^k scaling, immune to subnormal/mixed-scale underflow and overflow).
        internal static double cand_point_triangle_dist(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            double m = max_abs_vec(p);
            double ma = max_abs_vec(a); if (ma > m) m = ma;
            double mb = max_abs_vec(b); if (mb > m) m = mb;
            double mc = max_abs_vec(c); if (mc > m) m = mc;
            if (double.IsNaN(m + ma + mb + mc) || double.IsInfinity(m))
                return double.PositiveInfinity;
            if (m == 0)
                return 0.0;
            int e = ilogb_pos(m);
            p = scale_vec_pow2(p, -e);
            a = scale_vec_pow2(a, -e);
            b = scale_vec_pow2(b, -e);
            c = scale_vec_pow2(c, -e);
            double dsq;
            if (is_thin(a, b, c)) {
                // (Ericson's formulas lose digits beside a thin triangle, about eps / sin^2 of its angles; the library's query does not)
                var triangle = new Triangle3d(a, b, c);
                dsq = DistPoint3Triangle3.DistanceSqr(ref p, ref triangle, out _, out _);
            } else
                dsq = point_triangle_dist_sq(p, a, b, c);
            if (double.IsNaN(dsq))
                return double.PositiveInfinity;
            return dsq <= 0 ? 0.0 : ldexp_exact(Math.Sqrt(dsq), e);
        }

        // whether the height on the longest edge is at most about a thirtieth of it (the library's query switches at the same bound)
        static bool is_thin(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a;
            double longest = ab.LengthSquared, other = ac.LengthSquared, third = (c - b).LengthSquared;
            if (other > longest)
                longest = other;
            if (third > longest)
                longest = third;
            return ab.Cross(ac).LengthSquared <= 1e-3 * longest * longest;
        }

        internal static double min_vertex_dist_sq(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            double dax = p.x - a.x, day = p.y - a.y, daz = p.z - a.z;
            double da = dax * dax + day * day + daz * daz;
            double dbx = p.x - b.x, dby = p.y - b.y, dbz = p.z - b.z;
            double db = dbx * dbx + dby * dby + dbz * dbz;
            double dcx = p.x - c.x, dcy = p.y - c.y, dcz = p.z - c.z;
            double dc = dcx * dcx + dcy * dcy + dcz * dcz;
            double m = da < db ? da : db;
            return dc < m ? dc : m;
        }

        // squared distance from point p to closed triangle (a, b, c) (Ericson, Real-Time Collision Detection §5.1.5)
        // with every denominator guarded so degenerate/coincident/collinear triangles never divide 0/0.
        internal static double point_triangle_dist_sq(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            double abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
            double acx = c.x - a.x, acy = c.y - a.y, acz = c.z - a.z;
            double apx = p.x - a.x, apy = p.y - a.y, apz = p.z - a.z;
            double d1 = abx * apx + aby * apy + abz * apz;
            double d2 = acx * apx + acy * apy + acz * apz;
            if (d1 <= 0 && d2 <= 0)
                return apx * apx + apy * apy + apz * apz;

            double bpx = p.x - b.x, bpy = p.y - b.y, bpz = p.z - b.z;
            double d3 = abx * bpx + aby * bpy + abz * bpz;
            double d4 = acx * bpx + acy * bpy + acz * bpz;
            if (d3 >= 0 && d4 <= d3)
                return bpx * bpx + bpy * bpy + bpz * bpz;

            double vc = d1 * d4 - d3 * d2;
            double denom1 = d1 - d3;
            if (vc <= 0 && d1 >= 0 && d3 <= 0 && denom1 > 0) {
                double v = d1 / denom1;
                double dx = apx - v * abx, dy = apy - v * aby, dz = apz - v * abz;
                return dx * dx + dy * dy + dz * dz;
            }

            double cpx = p.x - c.x, cpy = p.y - c.y, cpz = p.z - c.z;
            double d5 = abx * cpx + aby * cpy + abz * cpz;
            double d6 = acx * cpx + acy * cpy + acz * cpz;
            if (d6 >= 0 && d5 <= d6)
                return cpx * cpx + cpy * cpy + cpz * cpz;

            double vb = d5 * d2 - d1 * d6;
            // (denom2 = |ac|^2 and denom3 = |bc|^2 in exact arithmetic, so a guard that fails means c == a or c == b: for c == a, ac is exactly the zero vector,
            // d2 = d4 = d6 = 0 and the vertex a / b regions and the edge ab region above have returned; for c == b, ac equals ab bit for bit, so d2 == d1, d4 == d3, d6 == d5 and vc == 0 and the same regions return: the guards only keep the
            // division safe and removing them changes no result)
            double denom2 = d2 - d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0 && denom2 > 0) {
                double w = d2 / denom2;
                double dx = apx - w * acx, dy = apy - w * acy, dz = apz - w * acz;
                return dx * dx + dy * dy + dz * dz;
            }

            double va = d3 * d6 - d5 * d4;
            double denom3 = (d4 - d3) + (d5 - d6);
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0 && denom3 > 0) {
                double w = (d4 - d3) / denom3;
                double dx = bpx - w * (c.x - b.x), dy = bpy - w * (c.y - b.y), dz = bpz - w * (c.z - b.z);
                return dx * dx + dy * dy + dz * dz;
            }

            double sum = va + vb + vc;
            if (sum <= 0)
                return min_vertex_dist_sq(p, a, b, c);
            double denom = 1.0 / sum;
            double fv = vb * denom;
            double fw = vc * denom;
            double fx = apx - fv * abx - fw * acx;
            double fy = apy - fv * aby - fw * acy;
            double fz = apz - fv * abz - fw * acz;
            return fx * fx + fy * fy + fz * fz;
        }

        // (append_triangle) the copy that takes the triangles of a full vertex of the result being built, per vertex; reset by Compute
        Dictionary<int, int> fullVertexCopies;
        DMesh3 fullVertexCopiesOf;
    }
}
