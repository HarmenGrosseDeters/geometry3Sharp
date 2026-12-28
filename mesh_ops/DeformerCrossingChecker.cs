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
    /// on hub-heavy or outlier-heavy meshes, and caches whether the rest pose itself intersects.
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
        bool useFallback;
        TriangleBoxTree tree;
        bool? restHasSelfIntersections;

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
            if (!restHasSelfIntersections.HasValue)
                restHasSelfIntersections = MeshRepairMetrics.HasSelfIntersections(restMesh);
            return restHasSelfIntersections.Value;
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

        Verdict CheckCore(DMesh3 deformed)
        {
            if (useFallback) {
                if (!MeshRepairMetrics.HasSelfIntersections(deformed))
                    return Verdict.Clean;
                return RestIntersects() ? Verdict.InputIntersects : Verdict.Intersects;
            }

            int n = tids.Length;
            if (n < 2) {
                restHasSelfIntersections = false;
                return Verdict.Clean;
            }

            bool restKnownClean = restHasSelfIntersections.HasValue && !restHasSelfIntersections.Value;
            bool anyMoved = true;
            int movedCount = 0;
            if (restKnownClean) {
                anyMoved = false;
                foreach (int vid in deformed.VertexIndices()) {
                    Vector3d p = restVerts[vid];
                    Vector3d q = deformed.GetVertex(vid);
                    bool m = p.x != q.x || p.y != q.y || p.z != q.z;
                    movedVert[vid] = m;
                    anyMoved |= m;
                }
                if (!anyMoved)
                    return Verdict.Clean;
            } else if (restHasSelfIntersections.HasValue) {
                // Rest pose is already known to intersect; fast-return only if nothing moved at all.
                bool moved = false;
                foreach (int vid in deformed.VertexIndices()) {
                    Vector3d p = restVerts[vid];
                    Vector3d q = deformed.GetVertex(vid);
                    if (p.x != q.x || p.y != q.y || p.z != q.z) {
                        moved = true;
                        break;
                    }
                }
                if (!moved)
                    return Verdict.InputIntersects;
            }

            if (n >= ParallelBoxFillFrom) {
                gParallel.ForRange(n, () => 0, (i, unused) => {
                    Index3i tv = triVerts[i];
                    if (restKnownClean)
                        movedTri[i] = movedVert[tv.a] || movedVert[tv.b] || movedVert[tv.c];
                    Vector3d a = deformed.GetVertex(tv.a);
                    Vector3d b = deformed.GetVertex(tv.b);
                    Vector3d c = deformed.GetVertex(tv.c);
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
                if (restKnownClean) {
                    for (int i = 0; i < n; ++i)
                        if (movedTri[i])
                            movedTriIndices[movedCount++] = i;
                }
            } else {
                for (int i = 0; i < n; ++i) {
                    Index3i tv = triVerts[i];
                    if (restKnownClean) {
                        bool m = movedVert[tv.a] || movedVert[tv.b] || movedVert[tv.c];
                        movedTri[i] = m;
                        if (m)
                            movedTriIndices[movedCount++] = i;
                    }
                    Vector3d a = deformed.GetVertex(tv.a);
                    Vector3d b = deformed.GetVertex(tv.b);
                    Vector3d c = deformed.GetVertex(tv.c);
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

            if (tree == null) {
                tree = new TriangleBoxTree(boxes);
            } else {
                tree.Refit(boxes);
            }

            int hit = 0;
            long work = 0;
            if (restKnownClean && movedCount < n / 4) {
                if (movedCount > 0) {
                    gParallel.ForRange(movedCount, () => new List<int>(32), (mi, hits) => {
                        if (Volatile.Read(ref hit) != 0)
                            return;
                        int i = movedTriIndices[mi];
                        AxisAlignedBox3d bi = boxes[i];
                        if (bi.Min.x > bi.Max.x)
                            return;
                        hits.Clear();
                        tree.Query(bi, hits);
                        Index3i tva = triVerts[i];
                        Triangle3d ta = new Triangle3d(deformed.GetVertex(tva.a), deformed.GetVertex(tva.b), deformed.GetVertex(tva.c));
                        long w = 0;
                        for (int h = 0; h < hits.Count; ++h) {
                            if (Volatile.Read(ref hit) != 0)
                                break;
                            int j = hits[h];
                            if (j == i || (movedTri[j] && j < i))
                                continue;
                            w++;
                            Index3i tvb = triVerts[j];
                            Triangle3d tb = new Triangle3d(deformed.GetVertex(tvb.a), deformed.GetVertex(tvb.b), deformed.GetVertex(tvb.c));
                            if (Remesher.pair_intersects(tva, ref ta, tvb, ref tb)) {
                                Interlocked.Exchange(ref hit, 1);
                                break;
                            }
                        }
                        Interlocked.Add(ref work, w);
                    });
                }
            } else {
                List<Index2i> tasks = tree.SelfPairTasks(256);
                gParallel.ForRange(tasks.Count, () => 0, (k, unused) => {
                    if (Volatile.Read(ref hit) != 0)
                        return;
                    long w = 0;
                    tree.SelfPairs(tasks[k], (i, j) => {
                        if (Volatile.Read(ref hit) != 0)
                            return false;
                        if (restKnownClean && !movedTri[i] && !movedTri[j])
                            return true;
                        w++;
                        Index3i tva = triVerts[i];
                        Index3i tvb = triVerts[j];
                        Triangle3d ta = new Triangle3d(deformed.GetVertex(tva.a), deformed.GetVertex(tva.b), deformed.GetVertex(tva.c));
                        Triangle3d tb = new Triangle3d(deformed.GetVertex(tvb.a), deformed.GetVertex(tvb.b), deformed.GetVertex(tvb.c));
                        if (Remesher.pair_intersects(tva, ref ta, tvb, ref tb)) {
                            Interlocked.Exchange(ref hit, 1);
                            return false;
                        }
                        return true;
                    });
                    Interlocked.Add(ref work, w);
                });
            }

            // Quality safeguard: on outlier-heavy meshes where the plain tree join blows up, switch future calls
            // to MeshRepairMetrics.HasSelfIntersections (which applies OutlierBoxPartition / ExactMeshAlignedBoxes).
            if (work > 24L * n) {
                useFallback = true;
                tree = null;
            }

            if (hit == 0)
                return Verdict.Clean;
            return RestIntersects() ? Verdict.InputIntersects : Verdict.Intersects;
        }
    }
}
