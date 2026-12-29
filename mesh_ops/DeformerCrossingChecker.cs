// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using gs;

namespace g3
{
    /// <summary>
    /// Reusable, exact self-intersection checker for mesh deformers (<see cref="ArapMeshDeformer"/> and
    /// <see cref="BiharmonicMeshDeformer"/>). Keeps a <see cref="TriangleBoxTree"/> bound to a specific
    /// <c>(restMesh, ShapeTimestamp, Timestamp)</c>, refits it in O(N) on subsequent poses, skips unmoved pairs
    /// only once the rest pose is known clean, falls back to <see cref="MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>
    /// immediately (in the same call) on hub-heavy or outlier-heavy meshes, and caches whether the rest pose itself intersects.
    /// Produces the exact same clean / intersects / input-intersects verdict as
    /// <see cref="MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>.
    /// </summary>
    internal sealed class DeformerCrossingChecker
    {
        internal enum Verdict
        {
            Clean,
            Intersects,
            InputIntersects
        }

        const int ParallelBoxFillFrom = 8192;
        internal const long WorkLimitFactor = 24;
        const int WorkFlushMask = 255;
        const int WorkFlushStep = WorkFlushMask + 1;

        // Read by benchmarks via reflection so exact check-only time is measured without InternalsVisibleTo or API changes.
        [ThreadStatic]
        internal static long LastCheckTicks;

        readonly DMesh3 restMesh;
        readonly int shapeTimestamp;
        readonly int timestamp;
        readonly int[] tids;
        readonly Index3i[] triVerts;
        readonly List<AxisAlignedBox3d> boxes;
        readonly bool[] movedVert;
        readonly bool[] movedTri;
        readonly int[] movedTriIndices;
        readonly Vector3d[] restVerts;
        readonly Vector3d[] currVerts;
        bool useFallback;
        TriangleBoxTree tree;
        int restState; // 0 = unknown, 1 = clean, 2 = intersects
        int checkCalls;

        internal bool UsingFallback => useFallback;
        internal long LastJoinWork { get; private set; }

        public DeformerCrossingChecker(DMesh3 restMesh)
        {
            this.restMesh = restMesh;
            shapeTimestamp = restMesh.ShapeTimestamp;
            timestamp = restMesh.Timestamp;
            int nt = restMesh.TriangleCount;
            tids = new int[nt];
            triVerts = new Index3i[nt];
            boxes = new List<AxisAlignedBox3d>(nt);
            for (int i = 0; i < nt; ++i)
                boxes.Add(AxisAlignedBox3d.Empty);
            movedTri = new bool[nt];
            movedTriIndices = new int[nt];
            int maxVid = restMesh.MaxVertexID;
            movedVert = new bool[maxVid];
            restVerts = new Vector3d[maxVid];
            currVerts = new Vector3d[maxVid];
            foreach (int vid in restMesh.VertexIndices())
                restVerts[vid] = restMesh.GetVertex(vid);

            int hubDegree = Math.Max(2, MeshRepairMetrics.HubDegree);
            var degree = new int[maxVid];
            int k = 0;
            foreach (int tid in restMesh.TriangleIndices()) {
                Index3i tv = restMesh.GetTriangle(tid);
                tids[k] = tid;
                triVerts[k] = tv;
                degree[tv.a]++;
                degree[tv.b]++;
                degree[tv.c]++;
                k++;
            }
            for (int v = 0; v < degree.Length; ++v) {
                if (degree[v] >= hubDegree) {
                    useFallback = true;
                    break;
                }
            }
        }

        public bool Matches(DMesh3 mesh)
        {
            return ReferenceEquals(restMesh, mesh) && restMesh.ShapeTimestamp == shapeTimestamp && restMesh.Timestamp == timestamp;
        }

        public bool RestIntersects()
        {
            int s = Volatile.Read(ref restState);
            if (s == 0) {
                s = MeshRepairMetrics.HasSelfIntersections(restMesh) ? 2 : 1;
                Interlocked.CompareExchange(ref restState, s, 0);
            }
            return s == 2;
        }

        public Verdict Check(DMesh3 deformed)
        {
            long t0 = Stopwatch.GetTimestamp();
            try {
                return CheckCore(deformed);
            } finally {
                LastCheckTicks = Stopwatch.GetTimestamp() - t0;
            }
        }

        Verdict FallbackCheck(DMesh3 deformed)
        {
            if (!MeshRepairMetrics.HasSelfIntersections(deformed))
                return Verdict.Clean;
            return RestIntersects() ? Verdict.InputIntersects : Verdict.Intersects;
        }

        Verdict CheckCore(DMesh3 deformed)
        {
            LastJoinWork = 0;
            if (useFallback)
                return FallbackCheck(deformed);

            int n = tids.Length;
            if (n < 2) {
                Interlocked.CompareExchange(ref restState, 1, 0);
                return Verdict.Clean;
            }

            bool isRepeatedCall = checkCalls > 0;
            checkCalls++;

            int rs = Volatile.Read(ref restState);
            bool anyMoved = false;
            foreach (int vid in deformed.VertexIndices()) {
                Vector3d p = restVerts[vid];
                Vector3d q = deformed.GetVertex(vid);
                currVerts[vid] = q;
                bool m = p.x != q.x || p.y != q.y || p.z != q.z;
                movedVert[vid] = m;
                anyMoved |= m;
            }
            if (!anyMoved) {
                if (rs == 1)
                    return Verdict.Clean;
                if (rs == 2)
                    return Verdict.InputIntersects;
                return RestIntersects() ? Verdict.InputIntersects : Verdict.Clean;
            }

            bool trackMoved = rs == 1 || (isRepeatedCall && rs == 0);
            int movedCount = 0;
            if (n >= ParallelBoxFillFrom) {
                gParallel.ForRange(n, () => 0, (i, unused) => {
                    Index3i tv = triVerts[i];
                    if (trackMoved)
                        movedTri[i] = movedVert[tv.a] || movedVert[tv.b] || movedVert[tv.c];
                    Vector3d a = currVerts[tv.a];
                    Vector3d b = currVerts[tv.b];
                    Vector3d c = currVerts[tv.c];
                    Triangle3d t3 = new Triangle3d(a, b, c);
                    if (ExactTriangleIntersection.IsDegenerate(ref t3)) {
                        boxes[i] = AxisAlignedBox3d.Empty;
                    } else {
                        AxisAlignedBox3d box = new AxisAlignedBox3d(a);
                        box.Contain(b);
                        box.Contain(c);
                        boxes[i] = box;
                    }
                });
                if (trackMoved) {
                    for (int i = 0; i < n; ++i)
                        if (movedTri[i])
                            movedTriIndices[movedCount++] = i;
                }
            } else {
                for (int i = 0; i < n; ++i) {
                    Index3i tv = triVerts[i];
                    if (trackMoved) {
                        bool m = movedVert[tv.a] || movedVert[tv.b] || movedVert[tv.c];
                        movedTri[i] = m;
                        if (m)
                            movedTriIndices[movedCount++] = i;
                    }
                    Vector3d a = currVerts[tv.a];
                    Vector3d b = currVerts[tv.b];
                    Vector3d c = currVerts[tv.c];
                    Triangle3d t3 = new Triangle3d(a, b, c);
                    if (ExactTriangleIntersection.IsDegenerate(ref t3)) {
                        boxes[i] = AxisAlignedBox3d.Empty;
                    } else {
                        AxisAlignedBox3d box = new AxisAlignedBox3d(a);
                        box.Contain(b);
                        box.Contain(c);
                        boxes[i] = box;
                    }
                }
            }

            // On repeated local drags where fewer than 25% of triangles moved, check the rest pose once so this call
            // and all subsequent drag steps can skip unmoved pairs.
            if (isRepeatedCall && rs == 0 && movedCount < n / 4)
                rs = RestIntersects() ? 2 : 1;
            bool restKnownClean = rs == 1;

            if (tree == null) {
                tree = new TriangleBoxTree(boxes);
            } else {
                tree.Refit(boxes);
            }

            long workLimit = Math.Max(4096L, WorkLimitFactor * n);
            int hit = 0;
            int aborted = 0;
            long totalWork = 0;
            if (restKnownClean && movedCount < n / 4) {
                if (movedCount > 0) {
                    gParallel.ForRange(movedCount, () => new List<int>(32), (mi, hits) => {
                        if (Volatile.Read(ref hit) != 0 || Volatile.Read(ref aborted) != 0)
                            return;
                        int i = movedTriIndices[mi];
                        AxisAlignedBox3d bi = boxes[i];
                        if (bi.Min.x > bi.Max.x)
                            return;
                        hits.Clear();
                        tree.Query(bi, hits);
                        Index3i tva = triVerts[i];
                        Triangle3d ta = new Triangle3d(currVerts[tva.a], currVerts[tva.b], currVerts[tva.c]);
                        long w = 0;
                        for (int h = 0; h < hits.Count; ++h) {
                            if (Volatile.Read(ref hit) != 0 || Volatile.Read(ref aborted) != 0)
                                break;
                            int j = hits[h];
                            if (j == i || (movedTri[j] && j < i))
                                continue;
                            w++;
                            if ((w & WorkFlushMask) == 0 && Interlocked.Add(ref totalWork, WorkFlushStep) > workLimit) {
                                Interlocked.Exchange(ref aborted, 1);
                                w &= ~WorkFlushMask;
                                break;
                            }
                            Index3i tvb = triVerts[j];
                            Triangle3d tb = new Triangle3d(currVerts[tvb.a], currVerts[tvb.b], currVerts[tvb.c]);
                            if (Remesher.pair_intersects(tva, ref ta, tvb, ref tb)) {
                                Interlocked.Exchange(ref hit, 1);
                                break;
                            }
                        }
                        long rem = w & WorkFlushMask;
                        if (rem != 0)
                            Interlocked.Add(ref totalWork, rem);
                    });
                }
            } else {
                List<Index2i> tasks = tree.SelfPairTasks(256);
                gParallel.ForRange(tasks.Count, () => 0, (k, unused) => {
                    if (Volatile.Read(ref hit) != 0 || Volatile.Read(ref aborted) != 0)
                        return;
                    long w = 0;
                    tree.SelfPairs(tasks[k], (i, j) => {
                        if (Volatile.Read(ref hit) != 0 || Volatile.Read(ref aborted) != 0)
                            return false;
                        if (restKnownClean && !movedTri[i] && !movedTri[j])
                            return true;
                        w++;
                        if ((w & WorkFlushMask) == 0 && Interlocked.Add(ref totalWork, WorkFlushStep) > workLimit) {
                            Interlocked.Exchange(ref aborted, 1);
                            w = 0;
                            return false;
                        }
                        Index3i tva = triVerts[i];
                        Index3i tvb = triVerts[j];
                        Triangle3d ta = new Triangle3d(currVerts[tva.a], currVerts[tva.b], currVerts[tva.c]);
                        Triangle3d tb = new Triangle3d(currVerts[tvb.a], currVerts[tvb.b], currVerts[tvb.c]);
                        if (Remesher.pair_intersects(tva, ref ta, tvb, ref tb)) {
                            Interlocked.Exchange(ref hit, 1);
                            return false;
                        }
                        return true;
                    });
                    long rem = w & WorkFlushMask;
                    if (rem != 0)
                        Interlocked.Add(ref totalWork, rem);
                });
            }

            long finalWork = Volatile.Read(ref totalWork);
            LastJoinWork = finalWork;

            // Quality safeguard: on outlier-heavy or tilted long-triangle meshes where the plain tree join blows up,
            // abort early, switch this checker permanently to MeshRepairMetrics.HasSelfIntersections (which applies
            // OutlierBoxPartition / ExactMeshAlignedBoxes), and finish this call on that fast path immediately.
            if (Volatile.Read(ref aborted) != 0 || finalWork > workLimit) {
                useFallback = true;
                tree = null;
                if (Volatile.Read(ref hit) == 0)
                    return FallbackCheck(deformed);
            }

            if (Volatile.Read(ref hit) == 0)
                return Verdict.Clean;
            return RestIntersects() ? Verdict.InputIntersects : Verdict.Intersects;
        }
    }
}
