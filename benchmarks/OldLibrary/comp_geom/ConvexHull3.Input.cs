// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Convex hull: collecting, deduplicating and mapping the input points, building the output mesh, and helper types
namespace g3
{
    public partial class ConvexHull3
    {
        // Small point sets (<= 64) keep the exact pre-sorted path so small hulls and pinned Orient3d call counts
        // are preserved verbatim; larger inputs skip full O(N log N) sorting and canonicalize only the R hull vertices.
        const int SmallPreSortLimit = 64;

        sealed class HullScratch
        {
            const int MaxKeptPoints = 1 << 15;
            [ThreadStatic] static HullScratch kept;

            public Vector3d[] Pts = new Vector3d[64];
            public int[] OrigIdx = new int[64];
            public Vector3d[] Scaled = new Vector3d[64];
            public bool[] Used = new bool[64];
            public int[] Table = new int[256];
            public readonly IndexedPoint[] SmallItems = new IndexedPoint[SmallPreSortLimit];
            public readonly double[] SmallXs = new double[SmallPreSortLimit];

            public static HullScratch Take()
            {
                HullScratch s = kept ?? new HullScratch();
                kept = null;
                return s;
            }

            public void Return()
            {
                if (Pts.Length <= MaxKeptPoints && OrigIdx.Length <= MaxKeptPoints &&
                    Scaled.Length <= MaxKeptPoints && Used.Length <= MaxKeptPoints)
                    kept = this;
            }

            public Vector3d[] EnsurePts(int n)
            {
                if (Pts.Length < n)
                    Pts = new Vector3d[growSize(Pts.Length, n)];
                return Pts;
            }

            public int[] EnsureOrigIdx(int n)
            {
                if (OrigIdx.Length < n)
                    OrigIdx = new int[growSize(OrigIdx.Length, n)];
                return OrigIdx;
            }

            public Vector3d[] EnsureScaled(int n)
            {
                if (Scaled.Length < n)
                    Scaled = new Vector3d[growSize(Scaled.Length, n)];
                return Scaled;
            }

            public bool[] EnsureUsed(int n)
            {
                if (Used.Length < n)
                    Used = new bool[growSize(Used.Length, n)];
                else if (n > 0)
                    Array.Clear(Used, 0, n);
                return Used;
            }

            // Zeroed hash table of a power of two size, at least twice n; not kept above 4 MaxKeptPoints.
            public int[] TakeTable(int n)
            {
                int size = 256;
                while (size < 2L * n && size < (1 << 30))
                    size <<= 1;
                if (size > 4 * MaxKeptPoints)
                    return new int[size];
                if (Table.Length < size)
                    Table = new int[size];
                else
                    Array.Clear(Table, 0, size);
                return Table;
            }

            static int growSize(int current, int needed)
            {
                int cap = current < 64 ? 64 : current;
                while (cap < needed && cap < (1 << 29))
                    cap <<= 1;
                return cap < needed ? needed : cap;
            }
        }

        bool collectFromPoints(IReadOnlyList<Vector3d> pts, HullScratch scratch, out int rawCount, out int eScale, out HullStatus errStatus, out string errMsg)
        {
            rawCount = 0;
            eScale = int.MinValue;
            errStatus = HullStatus.InvalidInput;
            errMsg = string.Empty;

            int count = pts.Count;
            if (count == 0) {
                errMsg = "Points is empty";
                return false;
            }
            if (MaxInputPoints > 0 && count > MaxInputPoints) {
                errStatus = HullStatus.BudgetExceeded;
                errMsg = "input point count " + count + " exceeds MaxInputPoints " + MaxInputPoints;
                return false;
            }

            Vector3d[] dst = scratch.EnsurePts(count);
            double maxAbs = 0.0;
            double finCheck = 0.0;
            if (pts is Vector3d[] arr) {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = arr[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            } else if (pts is List<Vector3d> list) {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = list[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            } else {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = pts[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            }

            if (double.IsNaN(finCheck)) {
                for (int i = 0; i < count; ++i) {
                    Vector3d v = pts[i];
                    if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                        errMsg = "point " + i + " contains non-finite coordinates";
                        return false;
                    }
                }
            }

            int maxExp = int.MinValue;
            updateMaxTopExp(maxAbs, ref maxExp);
            rawCount = count;
            eScale = maxExp == int.MinValue ? 0 : maxExp;
            return true;
        }

        bool collectFromMesh(DMesh3 mesh, HullScratch scratch, out int rawCount, out int eScale, out HullStatus errStatus, out string errMsg)
        {
            rawCount = 0;
            eScale = int.MinValue;
            errStatus = HullStatus.InvalidInput;
            errMsg = string.Empty;

            // Validate finiteness on ALL vertices of the mesh (including unreferenced ones).
            double finCheck = 0.0;
            int vi = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if ((vi++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Vector3d v = mesh.GetVertex(vid);
                finCheck += (v.x - v.x) + (v.y - v.y) + (v.z - v.z);
            }
            if (double.IsNaN(finCheck)) {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                        errMsg = "mesh vertex " + vid + " contains non-finite coordinates";
                        return false;
                    }
                }
            }

            if (mesh.TriangleCount == 0) {
                errMsg = "SourceMesh has no triangles";
                return false;
            }

            // Collect ONLY triangle-referenced vertices.
            bool[] used = scratch.EnsureUsed(mesh.MaxVertexID);
            Vector3d[] dst = scratch.EnsurePts(mesh.VertexCount);
            int[] origIdx = scratch.EnsureOrigIdx(mesh.VertexCount);
            int count = 0;
            double maxAbs = 0.0;
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((ti++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Index3i f = mesh.GetTriangle(tid);
                int a = f.a, b = f.b, c = f.c;
                if (!used[a]) {
                    used[a] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(a));
                    dst[count] = nv;
                    origIdx[count++] = a;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                if (!used[b]) {
                    used[b] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(b));
                    dst[count] = nv;
                    origIdx[count++] = b;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                if (!used[c]) {
                    used[c] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(c));
                    dst[count] = nv;
                    origIdx[count++] = c;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
            }

            if (MaxInputPoints > 0 && count > MaxInputPoints) {
                errStatus = HullStatus.BudgetExceeded;
                errMsg = "referenced vertex count " + count + " exceeds MaxInputPoints " + MaxInputPoints;
                return false;
            }

            int maxExp = int.MinValue;
            updateMaxTopExp(maxAbs, ref maxExp);
            rawCount = count;
            eScale = maxExp == int.MinValue ? 0 : maxExp;
            return true;
        }

        // Removes repeated points in place and keeps the smallest original index of each, so that they cost no orientation tests.
        // The order of the others stays. Returns the number of points left.
        // The steps through the table are limited: on points made to collide the rest is kept as it is. A repeated point that
        // stays costs orientation tests (which MaxOrient3dCalls and Cancellation bound) but changes no result.
        static int removeRepeated(HullScratch scratch, int n, ref bool hasOrigIdx)
        {
            Vector3d[] pts = scratch.Pts;
            int[] idx = scratch.OrigIdx;
            int[] table = scratch.TakeTable(n);     // position + 1 of the point, 0: free
            int mask = 255;
            while (mask + 1 < 2L * n && mask + 1 < (1 << 30))
                mask = 2 * mask + 1;
            bool given = hasOrigIdx;
            long stepsLeft = 1024 + 16L * n;
            int u = 0;
            for (int i = 0; i < n; ++i) {
                Vector3d p = pts[i];
                ulong h, zBits = (ulong)BitConverter.DoubleToInt64Bits(p.z);
                unchecked {
                    h = (ulong)BitConverter.DoubleToInt64Bits(p.x) * 0x9E3779B97F4A7C15UL;
                    h = (h ^ (h >> 32) ^ (ulong)BitConverter.DoubleToInt64Bits(p.y)) * 0xC2B2AE3D27D4EB4FUL;
                    h = (h ^ (h >> 32) ^ zBits ^ (zBits >> 32)) * 0x9E3779B97F4A7C15UL;     // (short z values have only high bits)
                }
                int slot = (int)(h >> 33) & mask;
                int q = 0;
                while (stepsLeft > 0 && (q = table[slot]) != 0) {
                    Vector3d o = pts[q - 1];
                    if (o.x == p.x && o.y == p.y && o.z == p.z)
                        break;
                    slot = (slot + 1) & mask;
                    if (--stepsLeft == 0)
                        q = 0;
                }
                if (q != 0) {
                    if (!hasOrigIdx) {
                        idx = scratch.EnsureOrigIdx(n);
                        for (int k = 0; k < u; ++k)
                            idx[k] = k;
                        hasOrigIdx = true;
                    }
                    if (given && idx[i] < idx[q - 1])
                        idx[q - 1] = idx[i];
                    continue;
                }
                if (stepsLeft > 0)
                    table[slot] = u + 1;
                if (u != i)
                    pts[u] = p;
                if (hasOrigIdx)
                    idx[u] = given ? idx[i] : i;
                u++;
            }
            return u;
        }

        static void deduplicateAndSortSmall(
            HullScratch scratch,
            int n,
            bool hasOrigIdx,
            out Vector3d[] uniquePts,
            out int[] uniqueOrigIdx,
            out int uniqueCount)
        {
            Vector3d[] pts = scratch.Pts;
            int[] origIdx = scratch.EnsureOrigIdx(n);
            if (n <= 1) {
                if (n == 1 && !hasOrigIdx)
                    origIdx[0] = 0;
                uniquePts = pts;
                uniqueOrigIdx = origIdx;
                uniqueCount = n;
                return;
            }

            IndexedPoint[] items = scratch.SmallItems;
            double[] xs = scratch.SmallXs;
            if (hasOrigIdx) {
                for (int i = 0; i < n; ++i) {
                    Vector3d p = pts[i];
                    items[i] = new IndexedPoint(p, origIdx[i]);
                    xs[i] = p.x;
                }
            } else {
                for (int i = 0; i < n; ++i) {
                    Vector3d p = pts[i];
                    items[i] = new IndexedPoint(p, i);
                    xs[i] = p.x;
                }
            }

            Array.Sort(xs, items, 0, n);
            for (int i = 0; i < n; ) {
                int end = i + 1;
                while (end < n && xs[end] == xs[i])
                    end++;
                int runLen = end - i;
                if (runLen == 2) {
                    if (compareIndexedPoint(items[i], items[i + 1]) > 0) {
                        IndexedPoint tmp = items[i];
                        items[i] = items[i + 1];
                        items[i + 1] = tmp;
                    }
                } else if (runLen > 2) {
                    Array.Sort(items, i, runLen, default(IndexedPointComparer));
                }
                i = end;
            }

            pts[0] = items[0].P;
            origIdx[0] = items[0].OrigIndex;
            int u = 1;
            for (int i = 1; i < n; ++i) {
                Vector3d cur = items[i].P;
                Vector3d prev = pts[u - 1];
                if (cur.x != prev.x || cur.y != prev.y || cur.z != prev.z) {
                    pts[u] = cur;
                    origIdx[u++] = items[i].OrigIndex;
                }
            }
            uniquePts = pts;
            uniqueOrigIdx = origIdx;
            uniqueCount = u;
        }

        readonly struct IndexedPointComparer : IComparer<IndexedPoint>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(IndexedPoint a, IndexedPoint b) => compareIndexedPoint(a, b);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int compareIndexedPoint(IndexedPoint a, IndexedPoint b)
        {
            int c = compareVectorExact(a.P, b.P);
            if (c != 0) return c;
            return a.OrigIndex.CompareTo(b.OrigIndex);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int compareVectorExact(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool isFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector3d normalizeVector(Vector3d v)
        {
            return new Vector3d(v.x == 0.0 ? 0.0 : v.x, v.y == 0.0 ? 0.0 : v.y, v.z == 0.0 ? 0.0 : v.z);
        }

        static int mapOrAddLocal(
            DMesh3 mesh,
            int vid,
            bool[] usedVid,
            int[] vidToLocal,
            Dictionary<Vector3dExactKey, int> coordToLocal,
            List<Vector3d> uniquePts)
        {
            if (usedVid[vid])
                return vidToLocal[vid];
            usedVid[vid] = true;
            Vector3d v = normalizeVector(mesh.GetVertex(vid));
            var key = new Vector3dExactKey(v);
            if (!coordToLocal.TryGetValue(key, out int localId)) {
                localId = uniquePts.Count;
                coordToLocal[key] = localId;
                uniquePts.Add(v);
            }
            vidToLocal[vid] = localId;
            return localId;
        }

        static bool recordDihedralEdge(Dictionary<long, DihedralEdge> adj, int u, int v, int opp, int triIdx)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            if (!adj.TryGetValue(key, out DihedralEdge e))
                e = new DihedralEdge(-1, -1, -1, -1, 0);
            if (e.Count >= 2)
                return false;
            if (u < v) {
                if (e.FwdOpp >= 0) return false;
                e.FwdOpp = opp;
                e.FwdTri = triIdx;
            } else {
                if (e.RevOpp >= 0) return false;
                e.RevOpp = opp;
                e.RevTri = triIdx;
            }
            e.Count++;
            adj[key] = e;
            return true;
        }

        static void enqueueTwinTri(Dictionary<long, DihedralEdge> adj, int u, int v, int curTri, bool[] visited, Queue<int> queue)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            DihedralEdge e = adj[key];
            int twin = (e.FwdTri == curTri) ? e.RevTri : e.FwdTri;
            if (twin >= 0 && !visited[twin]) {
                visited[twin] = true;
                queue.Enqueue(twin);
            }
        }

        static DMesh3 buildMeshFromArrays(Vector3d[] verts, Index3i[] tris)
        {
            var mesh = DMesh3.WithoutNormals();
            for (int i = 0; i < verts.Length; ++i)
                mesh.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                int tid = mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0)
                    throw new InvalidOperationException("ConvexHull3: failed to append hull triangle " + i + " (code " + tid + ")");
            }
            return mesh;
        }

        readonly struct IndexedPoint
        {
            public readonly Vector3d P;
            public readonly int OrigIndex;

            public IndexedPoint(Vector3d p, int origIndex)
            {
                P = p;
                OrigIndex = origIndex;
            }
        }

        readonly struct Vector3dExactKey : IEquatable<Vector3dExactKey>
        {
            readonly long bx, by, bz;

            public Vector3dExactKey(Vector3d v)
            {
                bx = BitConverter.DoubleToInt64Bits(v.x);
                by = BitConverter.DoubleToInt64Bits(v.y);
                bz = BitConverter.DoubleToInt64Bits(v.z);
            }

            public bool Equals(Vector3dExactKey other) => bx == other.bx && by == other.by && bz == other.bz;
            public override bool Equals(object obj) => obj is Vector3dExactKey && Equals((Vector3dExactKey)obj);

            public override int GetHashCode()
            {
                unchecked {
                    int h = bx.GetHashCode();
                    h = h * 31 + by.GetHashCode();
                    return h * 31 + bz.GetHashCode();
                }
            }
        }

        struct DihedralEdge
        {
            public int FwdOpp;
            public int RevOpp;
            public int FwdTri;
            public int RevTri;
            public int Count;

            public DihedralEdge(int fwdOpp, int revOpp, int fwdTri, int revTri, int count)
            {
                FwdOpp = fwdOpp;
                RevOpp = revOpp;
                FwdTri = fwdTri;
                RevTri = revTri;
                Count = count;
            }
        }
    }
}
