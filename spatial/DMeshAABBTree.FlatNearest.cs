using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Threading;

// Box tree: opt-in flat-box layout for FindNearestTriangle (#3369 experiment, off by default)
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
        /// <see cref="FindNearestTriangle(Vector3d, out double, double)"/> build and query a flat contiguous
        /// box array plus leaf-ordered triangle ID array once enough queries have run to amortize the copy
        /// without exceeding 5% worst-case overhead on runs stopping right after the copy. Off by default.
        /// </summary>
        internal bool UseFlatNearest = UseFlatNearestDefault;

        // Flat bounding box entry (56 bytes), patterned on FWFlatBox in DMeshAABBTree.FastWinding.cs.
        // Bounds are pre-padded by box_eps using the exact same operations as get_boxd / box_distance_sqr.
        // Children of a 2-child internal node sit at adjacent slots [First] and [First + 1].
        //   Count >= 0 : leaf node; triangle IDs are flat_nearest_tri_ids[First .. First + Count - 1]
        //   Count == -1: 1-child internal node; single child is flat_nearest_boxes[First]
        //   Count == -2: 2-child internal node; children are flat_nearest_boxes[First] and flat_nearest_boxes[First + 1]
        struct FlatNearestBox
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public int First;
            public int Count;
        }

        FlatNearestBox[] flat_nearest_boxes;
        int[] flat_nearest_tri_ids;
        int flat_nearest_build_gen;
        volatile int flat_nearest_built_gen = -1;
        int flat_nearest_queries;
        int flat_nearest_build_count;
        readonly object flat_nearest_lock = new object();

        // Query-count threshold before building the flat box arrays on demand: 256 + N / 2.
        // Chosen so that runs stopping immediately after the copy stay below 5% whole-run overhead
        // across all 10 Thingi10K models while keeping > 70% of MeshOffset's speedup.
        internal static int FlatNearestThreshold(int triangleCount)
        {
            return 256 + (triangleCount >> 1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static T[] alloc_uninit<T>(int length) where T : unmanaged
        {
#if NET5_0_OR_GREATER
            return GC.AllocateUninitializedArray<T>(length);
#else
            return new T[length];
#endif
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
                flat_nearest_tri_ids = null;
            }
        }

        /// <summary>
        /// Explicitly build (or rebuild if stale) the flat box arrays for the current built tree,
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

        /// <summary> Exact byte size of the flat box + triangle-ID arrays currently allocated on this tree (0 if not built). </summary>
        internal long FlatNearestMemoryBytes {
            get {
                FlatNearestBox[] boxes = flat_nearest_boxes;
                int[] triIds = flat_nearest_tri_ids;
                if (boxes == null || triIds == null)
                    return 0;
                unsafe {
                    return (long)boxes.Length * sizeof(FlatNearestBox)
                         + (long)triIds.Length * sizeof(int);
                }
            }
        }

        internal int FlatNearestBoxCount => flat_nearest_boxes?.Length ?? 0;
        internal int FlatNearestTriCount => flat_nearest_tri_ids?.Length ?? 0;

        unsafe void build_flat_nearest()
        {
            int nOrig = box_centers.size;
            int meshTris = mesh.TriangleCount;
            if (meshTris == 0 || nOrig == 0 || root_index < 0) {
                flat_nearest_boxes = null;
                flat_nearest_tri_ids = null;
                return;
            }

            var boxes = alloc_uninit<FlatNearestBox>(nOrig);
            var triIds = alloc_uninit<int>(meshTris);
            int maxBoxes = Math.Max(4 * nOrig, nOrig + 16);
            int maxTris = Math.Max(4 * Math.Max(meshTris, 1), meshTris + 16);

            const int StackCap = 256;
            int* stOrig = stackalloc int[StackCap];
            int* stSlot = stackalloc int[StackCap];
            Stack<(int origBox, int dstSlot)> overflow = null;

            int sp = 0;
            stOrig[sp] = root_index;
            stSlot[sp] = 0;
            sp++;
            int nextBox = 1;
            int nextTri = 0;
            double eps = box_eps;

            while (sp > 0 || (overflow != null && overflow.Count > 0)) {
                int orig, slot;
                if (overflow != null && overflow.Count > 0) {
                    (orig, slot) = overflow.Pop();
                } else {
                    sp--;
                    orig = stOrig[sp];
                    slot = stSlot[sp];
                }

                Vector3d c = box_centers[orig];
                Vector3d e = box_extents[orig];
                double ex = e.x + eps;
                double ey = e.y + eps;
                double ez = e.z + eps;
                ref FlatNearestBox b = ref boxes[slot];
                b.MinX = c.x - ex;
                b.MinY = c.y - ey;
                b.MinZ = c.z - ez;
                b.MaxX = c.x + ex;
                b.MaxY = c.y + ey;
                b.MaxZ = c.z + ez;

                int idx = box_to_index[orig];
                if (idx < triangles_end) {
                    int n = index_list[idx];
                    if (nextTri + n > triIds.Length) {
                        if (nextTri + n > maxTris) {
                            flat_nearest_boxes = null;
                            flat_nearest_tri_ids = null;
                            return;
                        }
                        Array.Resize(ref triIds, Math.Max(triIds.Length * 2, nextTri + n));
                    }
                    b.First = nextTri;
                    b.Count = n;
                    for (int i = 1; i <= n; ++i)
                        triIds[nextTri++] = index_list[idx + i];
                } else {
                    int iChild1 = index_list[idx];
                    if (iChild1 < 0) {
                        int c1 = (-iChild1) - 1;
                        if (nextBox + 1 > boxes.Length) {
                            if (nextBox + 1 > maxBoxes) {
                                flat_nearest_boxes = null;
                                flat_nearest_tri_ids = null;
                                return;
                            }
                            Array.Resize(ref boxes, Math.Max(boxes.Length * 2, nextBox + 1));
                            b = ref boxes[slot];
                        }
                        int s1 = nextBox++;
                        b.First = s1;
                        b.Count = -1;
                        if (sp < StackCap) {
                            stOrig[sp] = c1; stSlot[sp] = s1; sp++;
                        } else {
                            if (overflow == null) overflow = new Stack<(int, int)>(64);
                            overflow.Push((c1, s1));
                        }
                    } else {
                        int c1 = iChild1 - 1;
                        int c2 = index_list[idx + 1] - 1;
                        if (nextBox + 2 > boxes.Length) {
                            if (nextBox + 2 > maxBoxes) {
                                flat_nearest_boxes = null;
                                flat_nearest_tri_ids = null;
                                return;
                            }
                            Array.Resize(ref boxes, Math.Max(boxes.Length * 2, nextBox + 2));
                            b = ref boxes[slot];
                        }
                        int s1 = nextBox;
                        nextBox += 2;
                        b.First = s1;
                        b.Count = -2;
                        if (sp + 2 <= StackCap) {
                            stOrig[sp] = c2; stSlot[sp] = s1 + 1; sp++;
                            stOrig[sp] = c1; stSlot[sp] = s1; sp++;
                        } else {
                            if (overflow == null) overflow = new Stack<(int, int)>(64);
                            overflow.Push((c2, s1 + 1));
                            overflow.Push((c1, s1));
                        }
                    }
                }
            }

            if (nextBox != boxes.Length)
                Array.Resize(ref boxes, nextBox);
            if (nextTri != triIds.Length)
                Array.Resize(ref triIds, nextTri);

            flat_nearest_tri_ids = triIds;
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
        bool try_get_flat_nearest(out FlatNearestBox[] boxes, out int[] triIds)
        {
            // Volatile read of flat_nearest_built_gen establishes acquire ordering before reading arrays.
            int gen = flat_nearest_build_gen;
            if (flat_nearest_built_gen == gen) {
                boxes = flat_nearest_boxes;
                triIds = flat_nearest_tri_ids;
                return boxes != null;
            }
            return try_build_flat_nearest_slow(gen, out boxes, out triIds);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        bool try_build_flat_nearest_slow(int gen, out FlatNearestBox[] boxes, out int[] triIds)
        {
            boxes = null;
            triIds = null;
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
                triIds = flat_nearest_tri_ids;
                return boxes != null;
            }
            return false;
        }

        int find_nearest_tri_flat_entry(Vector3d p, ref double fNearestSqr)
        {
            int tNearID = DMesh3.InvalidID;
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out int[] triIds)) {
                find_nearest_tri(root_index, p, ref fNearestSqr, ref tNearID);
                return tNearID;
            }

            Func<int, bool> filter = TriangleFilterF;
            if (filter == null)
                find_nearest_flat(mesh, boxes, triIds, 0, ref p, ref fNearestSqr, ref tNearID);
            else
                find_nearest_flat_filtered(mesh, boxes, triIds, 0, ref p, ref fNearestSqr, ref tNearID, filter);
            return tNearID;
        }

        // Exact iterative mirror of find_nearest_tri (unfiltered) with stackalloc LIFO stack.
        // Visits boxes and leaf triangles in the identical order and applies identical comparisons
        // (<= for 1-child, < for 2-child, d1 < d2 -> child 1 first else child 2 first).
        static unsafe void find_nearest_flat(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int tID)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int nearID = tID;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        int ti = triIds[i];
                        mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                        double dSqr = MeshQueries.TriDistanceSqr(ref v0, ref v1, ref v2, ref p);
                        if (dSqr < nearSqr) {
                            nearSqr = dSqr;
                            nearID = ti;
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
                                find_nearest_flat(mesh, boxes, triIds, c1, ref p, ref nearSqr, ref nearID);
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
                                find_nearest_flat(mesh, boxes, triIds, c2, ref p, ref nearSqr, ref nearID);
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

        static unsafe void find_nearest_flat_filtered(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            ref Vector3d p, ref double fNearestSqr, ref int tID, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackDist = stackalloc double[StackCap];
            int sp = 0;

            double nearSqr = fNearestSqr;
            int nearID = tID;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        int ti = triIds[i];
                        if (filter(ti) == false)
                            continue;
                        mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                        double dSqr = MeshQueries.TriDistanceSqr(ref v0, ref v1, ref v2, ref p);
                        if (dSqr < nearSqr) {
                            nearSqr = dSqr;
                            nearID = ti;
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
                                find_nearest_flat_filtered(mesh, boxes, triIds, c1, ref p, ref nearSqr, ref nearID, filter);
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
                                find_nearest_flat_filtered(mesh, boxes, triIds, c2, ref p, ref nearSqr, ref nearID, filter);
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

        // ---- Step 4 (#3369): FindNearestHitTriangle, FindAllHitTriangles, CountCrossings, SegmentParity ----

        // Exact unrolled mirror of IntrExactBox3.RayAabbMay(ex = 0) directly on FlatNearestBox fields,
        // avoiding temporary AxisAlignedBox3d construction and per-axis Vector3d[i] switch indexers.
        // Uses identical IEEE-754 operations (/ d, IntrExactBox3.U, IntrExactBox3.AbsErr).
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double flat_box_ray_intersect_t(ref FlatNearestBox b, ref Ray3d ray)
        {
            double tn = 0, tf = double.PositiveInfinity;
            double d = ray.Direction.x, o = ray.Origin.x;
            if (d > 0) {
                if (o > b.MaxX) return double.PositiveInfinity;
                if (o < b.MinX) { double lt = (b.MinX - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MaxX - o) / d; if (ht < tf) tf = ht;
            } else if (d < 0) {
                if (o < b.MinX) return double.PositiveInfinity;
                if (o > b.MaxX) { double lt = (b.MaxX - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MinX - o) / d; if (ht < tf) tf = ht;
            } else if (o < b.MinX || o > b.MaxX) {
                return double.PositiveInfinity;
            }

            d = ray.Direction.y; o = ray.Origin.y;
            if (d > 0) {
                if (o > b.MaxY) return double.PositiveInfinity;
                if (o < b.MinY) { double lt = (b.MinY - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MaxY - o) / d; if (ht < tf) tf = ht;
            } else if (d < 0) {
                if (o < b.MinY) return double.PositiveInfinity;
                if (o > b.MaxY) { double lt = (b.MaxY - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MinY - o) / d; if (ht < tf) tf = ht;
            } else if (o < b.MinY || o > b.MaxY) {
                return double.PositiveInfinity;
            }

            d = ray.Direction.z; o = ray.Origin.z;
            if (d > 0) {
                if (o > b.MaxZ) return double.PositiveInfinity;
                if (o < b.MinZ) { double lt = (b.MinZ - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MaxZ - o) / d; if (ht < tf) tf = ht;
            } else if (d < 0) {
                if (o < b.MinZ) return double.PositiveInfinity;
                if (o > b.MaxZ) { double lt = (b.MaxZ - o) / d; if (lt > tn) tn = lt; }
                double ht = (b.MinZ - o) / d; if (ht < tf) tf = ht;
            } else if (o < b.MinZ || o > b.MaxZ) {
                return double.PositiveInfinity;
            }

            double m = 3 * IntrExactBox3.U * (Math.Abs(tn) + Math.Abs(tf)) + IntrExactBox3.AbsErr;
            if (tn > tf + m)
                return double.PositiveInfinity;
            double t = tn - 3 * IntrExactBox3.U * tn - IntrExactBox3.AbsErr;
            return (t >= 0) ? t : 0;
        }

        int find_hit_triangle_flat_entry(ref Ray3d ray, ref Vector3d lineDirection, ref double fNearestT)
        {
            int tNearID = DMesh3.InvalidID;
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out int[] triIds)) {
                find_hit_triangle(root_index, ref ray, ref lineDirection, ref fNearestT, ref tNearID);
                return tNearID;
            }
            Func<int, bool> filter = TriangleFilterF;
            if (filter == null)
                find_hit_triangle_flat(mesh, boxes, triIds, 0, ref ray, ref lineDirection, ref fNearestT, ref tNearID);
            else
                find_hit_triangle_flat_filtered(mesh, boxes, triIds, 0, ref ray, ref lineDirection, ref fNearestT, ref tNearID, filter);
            return tNearID;
        }

        static unsafe void find_hit_triangle_flat(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            ref Ray3d ray, ref Vector3d lineDirection, ref double fNearestT, ref int tID)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackT = stackalloc double[StackCap];
            int sp = 0;

            const double e = MathUtil.ZeroTolerancef;
            double nearT = fNearestT;
            int nearID = tID;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        int ti = triIds[i];
                        mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                        if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref v0, ref v1, ref v2, out double rayt)) {
                            if (rayt < nearT || (rayt == nearT && ti < nearID)) {
                                nearT = rayt;
                                nearID = ti;
                            }
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double t1 = flat_box_ray_intersect_t(ref boxes[c1], ref ray);
                    double t2 = flat_box_ray_intersect_t(ref boxes[c2], ref ray);
                    double lim = nearT + e;
                    if (t1 < t2) {
                        if (t1 <= lim) {
                            if (t2 <= lim) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackT[sp] = t2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_hit_triangle_flat(mesh, boxes, triIds, c1, ref ray, ref lineDirection, ref nearT, ref nearID);
                                if (t2 <= nearT + e) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (t2 <= lim) {
                            if (t1 <= lim) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackT[sp] = t1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_hit_triangle_flat(mesh, boxes, triIds, c2, ref ray, ref lineDirection, ref nearT, ref nearID);
                                if (t1 <= nearT + e) {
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
                    double t1 = flat_box_ray_intersect_t(ref boxes[first], ref ray);
                    if (t1 <= nearT + e) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                double popLim = nearT + e;
                while (sp > 0) {
                    sp--;
                    if (stackT[sp] <= popLim) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestT = nearT;
            tID = nearID;
        }

        static unsafe void find_hit_triangle_flat_filtered(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            ref Ray3d ray, ref Vector3d lineDirection, ref double fNearestT, ref int tID, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            double* stackT = stackalloc double[StackCap];
            int sp = 0;

            const double e = MathUtil.ZeroTolerancef;
            double nearT = fNearestT;
            int nearID = tID;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        int ti = triIds[i];
                        if (filter(ti) == false)
                            continue;
                        mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                        if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref v0, ref v1, ref v2, out double rayt)) {
                            if (rayt < nearT || (rayt == nearT && ti < nearID)) {
                                nearT = rayt;
                                nearID = ti;
                            }
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    double t1 = flat_box_ray_intersect_t(ref boxes[c1], ref ray);
                    double t2 = flat_box_ray_intersect_t(ref boxes[c2], ref ray);
                    double lim = nearT + e;
                    if (t1 < t2) {
                        if (t1 <= lim) {
                            if (t2 <= lim) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c2;
                                    stackT[sp] = t2;
                                    sp++;
                                    slot = c1;
                                    continue;
                                }
                                find_hit_triangle_flat_filtered(mesh, boxes, triIds, c1, ref ray, ref lineDirection, ref nearT, ref nearID, filter);
                                if (t2 <= nearT + e) {
                                    slot = c2;
                                    continue;
                                }
                            } else {
                                slot = c1;
                                continue;
                            }
                        }
                    } else {
                        if (t2 <= lim) {
                            if (t1 <= lim) {
                                if (sp < StackCap) {
                                    stackSlot[sp] = c1;
                                    stackT[sp] = t1;
                                    sp++;
                                    slot = c2;
                                    continue;
                                }
                                find_hit_triangle_flat_filtered(mesh, boxes, triIds, c2, ref ray, ref lineDirection, ref nearT, ref nearID, filter);
                                if (t1 <= nearT + e) {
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
                    double t1 = flat_box_ray_intersect_t(ref boxes[first], ref ray);
                    if (t1 <= nearT + e) {
                        slot = first;
                        continue;
                    }
                }

                bool found = false;
                double popLim = nearT + e;
                while (sp > 0) {
                    sp--;
                    if (stackT[sp] <= popLim) {
                        slot = stackSlot[sp];
                        found = true;
                        break;
                    }
                }
                if (!found)
                    break;
            }

            fNearestT = nearT;
            tID = nearID;
        }

        int find_all_hit_triangles_flat_entry(List<int> hitTriangles, ref Ray3d ray, ref Vector3d lineDirection, double fMaxDist, bool perturbed)
        {
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out int[] triIds))
                return find_all_hit_triangles(root_index, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed);
            return find_all_hit_triangles_flat(mesh, boxes, triIds, 0, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed, TriangleFilterF);
        }

        // Exact iterative DFS mirror of find_all_hit_triangles (preserves child1-before-child2 hitTriangles list order).
        static unsafe int find_all_hit_triangles_flat(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            List<int> hitTriangles, ref Ray3d ray, ref Vector3d lineDirection, double fMaxDist, bool perturbed, Func<int, bool> filter)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            int sp = 0;

            double lim = fMaxDist + MathUtil.ZeroTolerancef;
            int hitCount = 0;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    if (perturbed) {
                        for (int i = first; i < end; ++i) {
                            int ti = triIds[i];
                            if (filter != null && filter(ti) == false)
                                continue;
                            mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                            if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, lineDirection, v0, v1, v2) != ExactRayTriangle.Miss) {
                                if (hitTriangles != null)
                                    hitTriangles.Add(ti);
                                hitCount++;
                            }
                        }
                    } else {
                        for (int i = first; i < end; ++i) {
                            int ti = triIds[i];
                            if (filter != null && filter(ti) == false)
                                continue;
                            mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                            if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref v0, ref v1, ref v2, out double rayt)) {
                                if (rayt < fMaxDist) {
                                    if (hitTriangles != null)
                                        hitTriangles.Add(ti);
                                    hitCount++;
                                }
                            }
                        }
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    bool h1 = flat_box_ray_intersect_t(ref boxes[c1], ref ray) <= lim;
                    bool h2 = flat_box_ray_intersect_t(ref boxes[c2], ref ray) <= lim;
                    if (h1) {
                        if (h2) {
                            if (sp < StackCap) {
                                stackSlot[sp++] = c2;
                                slot = c1;
                                continue;
                            }
                            hitCount += find_all_hit_triangles_flat(mesh, boxes, triIds, c1, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed, filter);
                            slot = c2;
                            continue;
                        }
                        slot = c1;
                        continue;
                    }
                    if (h2) {
                        slot = c2;
                        continue;
                    }
                } else {
                    if (flat_box_ray_intersect_t(ref boxes[first], ref ray) <= lim) {
                        slot = first;
                        continue;
                    }
                }

                if (sp == 0)
                    break;
                slot = stackSlot[--sp];
            }

            return hitCount;
        }

        int segment_parity_flat_entry(ref Ray3d ray, ref Vector3d lineDirection, double length)
        {
            if (!try_get_flat_nearest(out FlatNearestBox[] boxes, out int[] triIds)) {
                int refHits = segment_crossings(root_index, ref ray, ref lineDirection, length);
                return refHits < 0 ? -1 : refHits & 1;
            }
            int hits = segment_crossings_flat(mesh, boxes, triIds, 0, ref ray, ref lineDirection, length);
            return hits < 0 ? -1 : hits & 1;
        }

        // Exact iterative DFS mirror of segment_crossings (TriangleFilterF is not asked, matching SegmentParity).
        static unsafe int segment_crossings_flat(DMesh3 mesh, FlatNearestBox[] boxes, int[] triIds, int startSlot,
            ref Ray3d ray, ref Vector3d lineDirection, double length)
        {
            const int StackCap = 128;
            int* stackSlot = stackalloc int[StackCap];
            int sp = 0;

            double reach = length + MathUtil.ZeroTolerancef;
            int totalHits = 0;
            int slot = startSlot;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            while (true) {
                ref FlatNearestBox node = ref boxes[slot];
                int count = node.Count;
                int first = node.First;

                if (count >= 0) {
                    int end = first + count;
                    for (int i = first; i < end; ++i) {
                        mesh.GetTriVertices(triIds[i], ref v0, ref v1, ref v2);
                        if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, lineDirection, v0, v1, v2) == ExactRayTriangle.Miss)
                            continue;
                        Vector3d n = (v1 - v0).Cross(v2 - v0);
                        double along = n.Dot(ray.Direction);
                        if (!(Math.Abs(along) > 1e-4 * n.Length))
                            return -1;
                        if (n.Dot(v0 - ray.Origin) / along < length)
                            totalHits++;
                    }
                } else if (count == -2) {
                    int c1 = first;
                    int c2 = first + 1;
                    bool h1 = flat_box_ray_intersect_t(ref boxes[c1], ref ray) <= reach;
                    bool h2 = flat_box_ray_intersect_t(ref boxes[c2], ref ray) <= reach;
                    if (h1) {
                        if (h2) {
                            if (sp < StackCap) {
                                stackSlot[sp++] = c2;
                                slot = c1;
                                continue;
                            }
                            int sub = segment_crossings_flat(mesh, boxes, triIds, c1, ref ray, ref lineDirection, length);
                            if (sub < 0)
                                return -1;
                            totalHits += sub;
                            slot = c2;
                            continue;
                        }
                        slot = c1;
                        continue;
                    }
                    if (h2) {
                        slot = c2;
                        continue;
                    }
                } else {
                    if (flat_box_ray_intersect_t(ref boxes[first], ref ray) <= reach) {
                        slot = first;
                        continue;
                    }
                }

                if (sp == 0)
                    break;
                slot = stackSlot[--sp];
            }

            return totalHits;
        }
    }
}
