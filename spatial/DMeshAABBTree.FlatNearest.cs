using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Threading;

// Box tree: opt-in flat-array layout for FindNearestTriangle (#3369 experiment, off by default)
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// Experiment switch (#3369): default value for <see cref="UseFlatNearest"/> on newly constructed trees.
        /// Off by default.
        /// </summary>
        internal static bool UseFlatNearestDefault;

        /// <summary>
        /// Experiment switch (#3369): when true, <see cref="FindNearestTriangle(Vector3d, double)"/> and
        /// <see cref="FindNearestTriangle(Vector3d, out double, double)"/> build and query flat box and
        /// leaf-ordered triangle corner arrays once enough queries have run to amortize the copy. Off by default.
        /// </summary>
        internal bool UseFlatNearest = UseFlatNearestDefault;

        // Flat bounding box entry (56 bytes), patterned on FWFlatBox in DMeshAABBTree.FastWinding.cs.
        // Bounds are pre-padded by box_eps using the exact same operations as get_boxd / box_distance_sqr.
        // Children of a 2-child internal node sit at adjacent slots [First] and [First + 1].
        //   Count >= 0 : leaf node; triangles are flat_nearest_tris[First .. First + Count - 1]
        //   Count == -1: 1-child internal node; single child is flat_nearest_boxes[First]
        //   Count == -2: 2-child internal node; children are flat_nearest_boxes[First] and flat_nearest_boxes[First + 1]
        struct FlatNearestBox
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public int First;
            public int Count;
        }

        // Triangle corners in leaf order alongside their mesh triangle ID (80 bytes).
        struct FlatNearestTri
        {
            public Vector3d V0, V1, V2;
            public int TriID;
        }

        FlatNearestBox[] flat_nearest_boxes;
        FlatNearestTri[] flat_nearest_tris;
        int flat_nearest_build_gen;
        volatile int flat_nearest_built_gen = -1;
        int flat_nearest_queries;
        int flat_nearest_build_count;
        readonly object flat_nearest_lock = new object();

        // Query-count threshold before building the flat arrays on demand.
        // Scales linearly with triangle count (flat copy is O(N), per-query savings are O(log N)):
        // 256 + N / 32 gives ~580 queries at 10k tris, ~1,981 at 55k tris, ~4,096 at 123k tris,
        // and ~12,877 at 404k tris — matching the measured break-even query counts (~330–15,168)
        // so short and early-refused runs allocate 0 bytes and pay no copy time while heavy callers
        // trigger the flat arrays promptly.
        internal static int FlatNearestThreshold(int triangleCount)
        {
            return 256 + (triangleCount >> 5);
        }

        internal int FlatNearestBuildThreshold => FlatNearestThreshold(mesh.TriangleCount);
        internal int FlatNearestQueryCount => Volatile.Read(ref flat_nearest_queries);
        internal int FlatNearestBuildCount => Volatile.Read(ref flat_nearest_build_count);

        // Invalidate flat nearest cache and reset query threshold counter on Build().
        void drop_flat_nearest()
        {
            lock (flat_nearest_lock) {
                flat_nearest_build_gen++;
                flat_nearest_built_gen = -1;
                flat_nearest_queries = 0;
                flat_nearest_boxes = null;
                flat_nearest_tris = null;
            }
        }

        /// <summary>
        /// Explicitly build (or rebuild if stale) the flat nearest arrays for the current built tree,
        /// bypassing the lazy query-count threshold. Used by benchmarks and tests.
        /// </summary>
        internal void EnsureFlatNearestBuilt()
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.EnsureFlatNearestBuilt: mesh has been modified since tree construction");
            int gen = flat_nearest_build_gen;
            if (flat_nearest_built_gen != gen) {
                lock (flat_nearest_lock) {
                    if (flat_nearest_build_gen == gen && flat_nearest_built_gen != gen) {
                        build_flat_nearest();
                        flat_nearest_built_gen = gen;
                    }
                }
            }
        }

        /// <summary> Exact byte size of the flat box + triangle arrays currently allocated on this tree (0 if not built). </summary>
        internal long FlatNearestMemoryBytes {
            get {
                FlatNearestBox[] boxes = flat_nearest_boxes;
                FlatNearestTri[] tris = flat_nearest_tris;
                if (boxes == null || tris == null) return 0;
                unsafe {
                    return (long)boxes.Length * sizeof(FlatNearestBox) + (long)tris.Length * sizeof(FlatNearestTri);
                }
            }
        }

        internal int FlatNearestBoxCount => flat_nearest_boxes?.Length ?? 0;
        internal int FlatNearestTriCount => flat_nearest_tris?.Length ?? 0;

        void build_flat_nearest()
        {
            int nOrig = box_centers.size;
            if (mesh.TriangleCount == 0 || nOrig == 0 || root_index < 0) {
                flat_nearest_boxes = null;
                flat_nearest_tris = null;
                return;
            }

            int totalTris = 0;
            for (int i = 0; i < nOrig; ++i) {
                int idx = box_to_index[i];
                if (idx < triangles_end)
                    totalTris += index_list[idx];
            }

            var boxes = new FlatNearestBox[nOrig];
            var tris = new FlatNearestTri[totalTris];
            int maxBoxes = Math.Max(4 * nOrig, nOrig + 16);

            var stack = new Stack<(int origBox, int dstSlot)>(128);
            int nextBox = 1;
            int nextTri = 0;
            stack.Push((root_index, 0));

            while (stack.Count > 0) {
                var (orig, slot) = stack.Pop();

                Vector3d c = box_centers[orig];
                Vector3d e = box_extents[orig];
                double ex = e.x + box_eps;
                double ey = e.y + box_eps;
                double ez = e.z + box_eps;
                boxes[slot].MinX = c.x - ex;
                boxes[slot].MinY = c.y - ey;
                boxes[slot].MinZ = c.z - ez;
                boxes[slot].MaxX = c.x + ex;
                boxes[slot].MaxY = c.y + ey;
                boxes[slot].MaxZ = c.z + ez;

                int idx = box_to_index[orig];
                if (idx < triangles_end) {
                    int n = index_list[idx];
                    if (nextTri + n > tris.Length) {
                        if (nextTri + n > Math.Max(4 * Math.Max(totalTris, 1), totalTris + 16)) {
                            flat_nearest_boxes = null;
                            flat_nearest_tris = null;
                            return;
                        }
                        Array.Resize(ref tris, Math.Max(tris.Length * 2, nextTri + n));
                    }
                    boxes[slot].First = nextTri;
                    boxes[slot].Count = n;
                    for (int i = 1; i <= n; ++i) {
                        int ti = index_list[idx + i];
                        ref FlatNearestTri ft = ref tris[nextTri++];
                        mesh.GetTriVertices(ti, ref ft.V0, ref ft.V1, ref ft.V2);
                        ft.TriID = ti;
                    }
                } else {
                    int iChild1 = index_list[idx];
                    if (iChild1 < 0) {
                        int c1 = (-iChild1) - 1;
                        if (nextBox + 1 > boxes.Length) {
                            if (nextBox + 1 > maxBoxes) {
                                flat_nearest_boxes = null;
                                flat_nearest_tris = null;
                                return;
                            }
                            Array.Resize(ref boxes, Math.Max(boxes.Length * 2, nextBox + 1));
                        }
                        int s1 = nextBox++;
                        boxes[slot].First = s1;
                        boxes[slot].Count = -1;
                        stack.Push((c1, s1));
                    } else {
                        int c1 = iChild1 - 1;
                        int c2 = index_list[idx + 1] - 1;
                        if (nextBox + 2 > boxes.Length) {
                            if (nextBox + 2 > maxBoxes) {
                                flat_nearest_boxes = null;
                                flat_nearest_tris = null;
                                return;
                            }
                            Array.Resize(ref boxes, Math.Max(boxes.Length * 2, nextBox + 2));
                        }
                        int s1 = nextBox;
                        nextBox += 2;
                        boxes[slot].First = s1;
                        boxes[slot].Count = -2;
                        // Push second child first so child 1's subtree and leaves are laid out contiguously first.
                        stack.Push((c2, s1 + 1));
                        stack.Push((c1, s1));
                    }
                }
            }

            if (nextBox != boxes.Length)
                Array.Resize(ref boxes, nextBox);
            if (nextTri != tris.Length)
                Array.Resize(ref tris, nextTri);

            flat_nearest_tris = tris;
            flat_nearest_boxes = boxes;
            Interlocked.Increment(ref flat_nearest_build_count);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double flat_box_distance_sqr(ref FlatNearestBox b, ref Vector3d p)
        {
            double dx = (p.x < b.MinX) ? b.MinX - p.x : (p.x > b.MaxX ? p.x - b.MaxX : 0);
            double dy = (p.y < b.MinY) ? b.MinY - p.y : (p.y > b.MaxY ? p.y - b.MaxY : 0);
            double dz = (p.z < b.MinZ) ? b.MinZ - p.z : (p.z > b.MaxZ ? p.z - b.MaxZ : 0);
            return dx * dx + dy * dy + dz * dz;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool try_get_flat_nearest(out FlatNearestBox[] boxes, out FlatNearestTri[] tris)
        {
            // Volatile read of flat_nearest_built_gen establishes acquire ordering before reading arrays.
            int gen = flat_nearest_build_gen;
            if (flat_nearest_built_gen == gen) {
                boxes = flat_nearest_boxes;
                tris = flat_nearest_tris;
                return boxes != null;
            }
            return try_build_flat_nearest_slow(gen, out boxes, out tris);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        bool try_build_flat_nearest_slow(int gen, out FlatNearestBox[] boxes, out FlatNearestTri[] tris)
        {
            boxes = null;
            tris = null;
            if (mesh.TriangleCount == 0 || root_index < 0 || box_centers.size == 0)
                return false;

            int threshold = FlatNearestThreshold(mesh.TriangleCount);
            int count = Volatile.Read(ref flat_nearest_queries);
            if (count < threshold)
                count = Interlocked.Increment(ref flat_nearest_queries);
            if (count < threshold)
                return false;

            // Non-blocking try-lock: one thread builds the flat arrays while concurrent callers
            // answer immediately via the bit-identical reference traversal without stalling.
            if (Monitor.TryEnter(flat_nearest_lock)) {
                try {
                    if (flat_nearest_build_gen != gen)
                        return false;
                    if (flat_nearest_built_gen != gen) {
                        build_flat_nearest();
                        flat_nearest_built_gen = gen;
                    }
                } finally {
                    Monitor.Exit(flat_nearest_lock);
                }
                boxes = flat_nearest_boxes;
                tris = flat_nearest_tris;
                return boxes != null;
            }
            return false;
        }

        int find_nearest_tri_flat_entry(Vector3d p, ref double fNearestSqr)
        {
            int tNearID = DMesh3.InvalidID;
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out FlatNearestTri[] tris)) {
                find_nearest_tri(root_index, p, ref fNearestSqr, ref tNearID);
                return tNearID;
            }

            Func<int, bool> filter = TriangleFilterF;
            if (filter == null)
                find_nearest_flat(boxes, tris, 0, ref p, ref fNearestSqr, ref tNearID);
            else
                find_nearest_flat_filtered(boxes, tris, 0, ref p, ref fNearestSqr, ref tNearID, filter);
            return tNearID;
        }

        // Exact iterative mirror of find_nearest_tri (unfiltered) with stackalloc LIFO stack.
        // Visits boxes and leaf triangles in the identical order and applies identical comparisons
        // (<= for 1-child, < for 2-child, d1 < d2 -> child 1 first else child 2 first).
        static unsafe void find_nearest_flat(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int tID)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int nearID = tID;
            int slot = startSlot;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri tri = ref tris[i];
                        double dSqr = MeshQueries.TriDistanceSqr(ref tri.V0, ref tri.V1, ref tri.V2, ref p);
                        if (dSqr < nearSqr) {
                            nearSqr = dSqr;
                            nearID = tri.TriID;
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    if (d1 < d2) {
                        if (d1 < nearSqr) {
                            if (d2 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackDist[sp] = d2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_nearest_flat(boxes, tris, c1, ref p, ref nearSqr, ref nearID);
                                if (d2 < nearSqr) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (d2 < nearSqr) {
                            if (d1 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackDist[sp] = d1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_nearest_flat(boxes, tris, c2, ref p, ref nearSqr, ref nearID);
                                if (d1 < nearSqr) {
                                    slot = c1;
                                    continue;
                                }
                            } else {
                                slot = c2;
                                continue;
                            }
                        }
                    }
                } else {
                    // 1-child node (Count == -1): matches find_nearest_tri's <= check
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                // Pop next deferred sibling still within current nearSqr.
                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] < nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestSqr = nearSqr;
            tID = nearID;
        }

        static unsafe void find_nearest_flat_filtered(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int tID, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int nearID = tID;
            int slot = startSlot;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri tri = ref tris[i];
                        if (filter(tri.TriID) == false)
                            continue;
                        double dSqr = MeshQueries.TriDistanceSqr(ref tri.V0, ref tri.V1, ref tri.V2, ref p);
                        if (dSqr < nearSqr) {
                            nearSqr = dSqr;
                            nearID = tri.TriID;
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    if (d1 < d2) {
                        if (d1 < nearSqr) {
                            if (d2 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackDist[sp] = d2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_nearest_flat_filtered(boxes, tris, c1, ref p, ref nearSqr, ref nearID, filter);
                                if (d2 < nearSqr) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (d2 < nearSqr) {
                            if (d1 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackDist[sp] = d1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_nearest_flat_filtered(boxes, tris, c2, ref p, ref nearSqr, ref nearID, filter);
                                if (d1 < nearSqr) {
                                    slot = c1;
                                    continue;
                                }
                            } else {
                                slot = c2;
                                continue;
                            }
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] < nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestSqr = nearSqr;
            tID = nearID;
        }

        // ---- Step 3 (#3369): FindTriangleWithin, FindNearestTriangleByClosestPoint, FindNearestVertex ----

        bool find_tri_within_flat_entry(Vector3d p, double stopDistance, ref double nearestSqr, out int tID)
        {
            tID = DMesh3.InvalidID;
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out FlatNearestTri[] tris))
                return find_tri_within(root_index, p, stopDistance, ref nearestSqr, ref tID);
            return find_tri_within_flat(boxes, tris, 0, ref p, stopDistance, ref nearestSqr, ref tID);
        }

        // Exact iterative mirror of find_tri_within (TriangleFilterF is not asked, matching FindTriangleWithin).
        static unsafe bool find_tri_within_flat(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, double stopDistance, ref double nearestSqr, ref int tID)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = nearestSqr;
            int nearID = tID;
            int slot = startSlot;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri tri = ref tris[i];
                        double dSqr = MeshQueries.TriDistanceSqr(ref tri.V0, ref tri.V1, ref tri.V2, ref p);
                        if (dSqr < nearSqr) {
                            nearSqr = dSqr;
                            nearID = tri.TriID;
                            if (Math.Sqrt(Math.Max(0.0, dSqr)) <= stopDistance) {
                                nearestSqr = nearSqr;
                                tID = nearID;
                                return true;
                            }
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    if (d1 < d2) {
                        if (d1 < nearSqr) {
                            if (d2 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackDist[sp] = d2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                if (find_tri_within_flat(boxes, tris, c1, ref p, stopDistance, ref nearSqr, ref nearID)) {
                                    nearestSqr = nearSqr;
                                    tID = nearID;
                                    return true;
                                }
                                if (d2 < nearSqr) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (d2 < nearSqr) {
                            if (d1 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackDist[sp] = d1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                if (find_tri_within_flat(boxes, tris, c2, ref p, stopDistance, ref nearSqr, ref nearID)) {
                                    nearestSqr = nearSqr;
                                    tID = nearID;
                                    return true;
                                }
                                if (d1 < nearSqr) {
                                    slot = c1;
                                    continue;
                                }
                            } else {
                                slot = c2;
                                continue;
                            }
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] < nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            nearestSqr = nearSqr;
            tID = nearID;
            return false;
        }

        int find_nearest_tri_closest_flat_entry(ref Vector3d p, ref double nearest, ref double nearestSqr)
        {
            int tNearID = DMesh3.InvalidID;
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out FlatNearestTri[] tris)) {
                find_nearest_tri_closest(root_index, ref p, ref nearest, ref nearestSqr, ref tNearID);
                return tNearID;
            }
            Func<int, bool> filter = TriangleFilterF;
            if (filter == null)
                find_nearest_tri_closest_flat(boxes, tris, 0, ref p, ref nearest, ref nearestSqr, ref tNearID);
            else
                find_nearest_tri_closest_flat_filtered(boxes, tris, 0, ref p, ref nearest, ref nearestSqr, ref tNearID, filter);
            return tNearID;
        }

        // Exact iterative mirror of find_nearest_tri_closest (<= for both 1-child and 2-child, non-finite first-tri fallback).
        static unsafe void find_nearest_tri_closest_flat(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double nearest, ref double nearestSqr, ref int tID)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double near = nearest;
            double nearSqr = nearestSqr;
            int nearID = tID;
            int slot = startSlot;
            Triangle3d tri = new Triangle3d();

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri ft = ref tris[i];
                        tri.V0 = ft.V0;
                        tri.V1 = ft.V1;
                        tri.V2 = ft.V2;
                        DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out Vector3d closest, out _);
                        double d = p.Distance(closest);
                        if (d < near) {
                            near = d;
                            nearSqr = d * d;
                            nearID = ft.TriID;
                        } else if (nearID == DMesh3.InvalidID) {
                            nearID = ft.TriID;
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    int firstChild = (d1 < d2) ? c1 : c2;
                    int secondChild = (d1 < d2) ? c2 : c1;
                    double df = Math.Min(d1, d2);
                    double ds = (d1 < d2) ? d2 : d1;
                    if (df <= nearSqr) {
                        if (ds <= nearSqr) {
                            if (sp < StackCap) {
                                stackSlot[sp] = secondChild;
                                stackDist[sp] = ds;
                                sp++;
                                slot = firstChild;
                                continue;
                            }
                            find_nearest_tri_closest_flat(boxes, tris, firstChild, ref p, ref near, ref nearSqr, ref nearID);
                            if (ds <= nearSqr) {
                                slot = secondChild;
                                continue;
                            }
                        } else {
                            slot = firstChild;
                            continue;
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] <= nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            nearest = near;
            nearestSqr = nearSqr;
            tID = nearID;
        }

        static unsafe void find_nearest_tri_closest_flat_filtered(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double nearest, ref double nearestSqr, ref int tID, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double near = nearest;
            double nearSqr = nearestSqr;
            int nearID = tID;
            int slot = startSlot;
            Triangle3d tri = new Triangle3d();

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri ft = ref tris[i];
                        if (filter(ft.TriID) == false)
                            continue;
                        tri.V0 = ft.V0;
                        tri.V1 = ft.V1;
                        tri.V2 = ft.V2;
                        DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out Vector3d closest, out _);
                        double d = p.Distance(closest);
                        if (d < near) {
                            near = d;
                            nearSqr = d * d;
                            nearID = ft.TriID;
                        } else if (nearID == DMesh3.InvalidID) {
                            nearID = ft.TriID;
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    int firstChild = (d1 < d2) ? c1 : c2;
                    int secondChild = (d1 < d2) ? c2 : c1;
                    double df = Math.Min(d1, d2);
                    double ds = (d1 < d2) ? d2 : d1;
                    if (df <= nearSqr) {
                        if (ds <= nearSqr) {
                            if (sp < StackCap) {
                                stackSlot[sp] = secondChild;
                                stackDist[sp] = ds;
                                sp++;
                                slot = firstChild;
                                continue;
                            }
                            find_nearest_tri_closest_flat_filtered(boxes, tris, firstChild, ref p, ref near, ref nearSqr, ref nearID, filter);
                            if (ds <= nearSqr) {
                                slot = secondChild;
                                continue;
                            }
                        } else {
                            slot = firstChild;
                            continue;
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] <= nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            nearest = near;
            nearestSqr = nearSqr;
            tID = nearID;
        }

        int find_nearest_vtx_flat_entry(Vector3d p, ref double fNearestSqr)
        {
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out FlatNearestTri[] tris)) {
                int vNearID = DMesh3.InvalidID;
                find_nearest_vtx(root_index, p, ref fNearestSqr, ref vNearID);
                return vNearID;
            }
            int nearTriID = DMesh3.InvalidID;
            int nearCorner = 0;
            Func<int, bool> filter = TriangleFilterF;
            if (filter == null)
                find_nearest_vtx_flat(boxes, tris, 0, ref p, ref fNearestSqr, ref nearTriID, ref nearCorner);
            else
                find_nearest_vtx_flat_filtered(boxes, tris, 0, ref p, ref fNearestSqr, ref nearTriID, ref nearCorner, filter);
            return (nearTriID == DMesh3.InvalidID) ? DMesh3.InvalidID : mesh.GetTriangle(nearTriID)[nearCorner];
        }

        // Exact iterative mirror of find_nearest_vtx. Tracks winning (TriID, corner) in FlatNearestTri
        // without adding any vertex-ID fields to FlatNearestTri, resolving mesh.GetTriangle once at the end.
        static unsafe void find_nearest_vtx_flat(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int nearTriID, ref int nearCorner)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int bestTri = nearTriID;
            int bestCorner = nearCorner;
            int slot = startSlot;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri tri = ref tris[i];
                        double d0 = tri.V0.DistanceSquared(ref p);
                        if (d0 < nearSqr) { nearSqr = d0; bestTri = tri.TriID; bestCorner = 0; }
                        double d1 = tri.V1.DistanceSquared(ref p);
                        if (d1 < nearSqr) { nearSqr = d1; bestTri = tri.TriID; bestCorner = 1; }
                        double d2 = tri.V2.DistanceSquared(ref p);
                        if (d2 < nearSqr) { nearSqr = d2; bestTri = tri.TriID; bestCorner = 2; }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    if (d1 < d2) {
                        if (d1 < nearSqr) {
                            if (d2 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackDist[sp] = d2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_nearest_vtx_flat(boxes, tris, c1, ref p, ref nearSqr, ref bestTri, ref bestCorner);
                                if (d2 < nearSqr) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (d2 < nearSqr) {
                            if (d1 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackDist[sp] = d1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_nearest_vtx_flat(boxes, tris, c2, ref p, ref nearSqr, ref bestTri, ref bestCorner);
                                if (d1 < nearSqr) {
                                    slot = c1;
                                    continue;
                                }
                            } else {
                                slot = c2;
                                continue;
                            }
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] < nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestSqr = nearSqr;
            nearTriID = bestTri;
            nearCorner = bestCorner;
        }

        static unsafe void find_nearest_vtx_flat_filtered(FlatNearestBox[] boxes, FlatNearestTri[] tris, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int nearTriID, ref int nearCorner, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int bestTri = nearTriID;
            int bestCorner = nearCorner;
            int slot = startSlot;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        ref FlatNearestTri tri = ref tris[i];
                        if (filter(tri.TriID) == false)
                            continue;
                        double d0 = tri.V0.DistanceSquared(ref p);
                        if (d0 < nearSqr) { nearSqr = d0; bestTri = tri.TriID; bestCorner = 0; }
                        double d1 = tri.V1.DistanceSquared(ref p);
                        if (d1 < nearSqr) { nearSqr = d1; bestTri = tri.TriID; bestCorner = 1; }
                        double d2 = tri.V2.DistanceSquared(ref p);
                        if (d2 < nearSqr) { nearSqr = d2; bestTri = tri.TriID; bestCorner = 2; }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double d1 = flat_box_distance_sqr(ref boxes[c1], ref p);
                    double d2 = flat_box_distance_sqr(ref boxes[c2], ref p);
                    if (d1 < d2) {
                        if (d1 < nearSqr) {
                            if (d2 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackDist[sp] = d2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_nearest_vtx_flat_filtered(boxes, tris, c1, ref p, ref nearSqr, ref bestTri, ref bestCorner, filter);
                                if (d2 < nearSqr) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (d2 < nearSqr) {
                            if (d1 < nearSqr) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackDist[sp] = d1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_nearest_vtx_flat_filtered(boxes, tris, c2, ref p, ref nearSqr, ref bestTri, ref bestCorner, filter);
                                if (d1 < nearSqr) {
                                    slot = c1;
                                    continue;
                                }
                            } else {
                                slot = c2;
                                continue;
                            }
                        }
                    }
                } else {
                    double d1 = flat_box_distance_sqr(ref boxes[first], ref p);
                    if (d1 <= nearSqr) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                while (sp > 0) {
                    sp--;
                    if (stackDist[sp] < nearSqr) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestSqr = nearSqr;
            nearTriID = bestTri;
            nearCorner = bestCorner;
        }
    }
}
