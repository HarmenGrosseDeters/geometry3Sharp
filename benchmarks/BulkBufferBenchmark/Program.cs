using System;
using System.Diagnostics;
using g3;

static class Program
{
    static void MeasureInterleaved(
        int rounds,
        params (string variant, Func<long> action)[] variants)
    {
        int n = variants.Length;
        double[][] times = new double[n][];
        long[][] allocs = new long[n][];
        long[] checks = new long[n];
        for (int i = 0; i < n; ++i) {
            times[i] = new double[rounds];
            allocs[i] = new long[rounds];
            checks[i] = variants[i].action(); // warmup
        }

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();

        for (int r = 0; r < rounds; ++r) {
            for (int k = 0; k < n; ++k) {
                int idx = (r + k) % n;
                long b0 = GC.GetAllocatedBytesForCurrentThread();
                var sw = Stopwatch.StartNew();
                long c = variants[idx].action();
                sw.Stop();
                long b1 = GC.GetAllocatedBytesForCurrentThread();
                times[idx][r] = sw.Elapsed.TotalMilliseconds;
                allocs[idx][r] = b1 - b0;
                checks[idx] = c;
            }
        }

        for (int i = 0; i < n; ++i) {
            Array.Sort(times[i]);
            Array.Sort(allocs[i]);
            Console.WriteLine($"{variants[i].variant},{times[i][rounds / 2]:F3},{allocs[i][rounds / 2]},{checks[i]}");
        }
    }

    static DMesh3 ImportBaselineLoop(double[] positions, int[] indices, float[] normals, int[] groups)
    {
        var mesh = new DMesh3(MeshComponents.VertexNormals | MeshComponents.FaceGroups);
        int nv = positions.Length / 3;
        var info = new NewVertexInfo { bHaveN = true };
        for (int v = 0; v < nv; ++v) {
            int vi = 3 * v;
            info.v.Set(positions[vi], positions[vi + 1], positions[vi + 2]);
            info.n.Set(normals[vi], normals[vi + 1], normals[vi + 2]);
            mesh.AppendVertex(ref info);
        }
        int nt = indices.Length / 3;
        for (int t = 0; t < nt; ++t) {
            int ti = 3 * t;
            mesh.AppendTriangle(indices[ti], indices[ti + 1], indices[ti + 2], groups[t]);
        }
        return mesh;
    }

    static (double[] pos, int[] idx, float[] nrm, int[] grp) ExportBaselineLoopDouble(DMesh3 mesh)
    {
        int nv = mesh.VertexCount;
        int nt = mesh.TriangleCount;
        double[] pos = new double[3 * nv];
        float[] nrm = new float[3 * nv];
        int[] map = new int[mesh.MaxVertexID];
        int cv = 0;
        foreach (int vid in mesh.VertexIndices()) {
            map[vid] = cv;
            Vector3d p = mesh.GetVertex(vid);
            Vector3f n = mesh.GetVertexNormal(vid);
            int di = 3 * cv++;
            pos[di] = p.x; pos[di + 1] = p.y; pos[di + 2] = p.z;
            nrm[di] = n.x; nrm[di + 1] = n.y; nrm[di + 2] = n.z;
        }
        int[] idx = new int[3 * nt];
        int[] grp = new int[nt];
        int ct = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            int di = 3 * ct;
            idx[di] = map[t.a]; idx[di + 1] = map[t.b]; idx[di + 2] = map[t.c];
            grp[ct++] = mesh.GetTriangleGroup(tid);
        }
        return (pos, idx, nrm, grp);
    }

    static (float[] pos, int[] idx, float[] nrm, int[] grp) ExportBaselineLoopFloat(DMesh3 mesh, Vector3d offset)
    {
        int nv = mesh.VertexCount;
        int nt = mesh.TriangleCount;
        float[] pos = new float[3 * nv];
        float[] nrm = new float[3 * nv];
        int[] map = new int[mesh.MaxVertexID];
        int cv = 0;
        foreach (int vid in mesh.VertexIndices()) {
            map[vid] = cv;
            Vector3d p = mesh.GetVertex(vid) - offset;
            Vector3f n = mesh.GetVertexNormal(vid);
            int di = 3 * cv++;
            pos[di] = (float)p.x; pos[di + 1] = (float)p.y; pos[di + 2] = (float)p.z;
            nrm[di] = n.x; nrm[di + 1] = n.y; nrm[di + 2] = n.z;
        }
        int[] idx = new int[3 * nt];
        int[] grp = new int[nt];
        int ct = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            int di = 3 * ct;
            idx[di] = map[t.a]; idx[di + 1] = map[t.b]; idx[di + 2] = map[t.c];
            grp[ct++] = mesh.GetTriangleGroup(tid);
        }
        return (pos, idx, nrm, grp);
    }

    static float[] ExportBaselineSoupFloat(DMesh3 mesh, Vector3d offset)
    {
        float[] soup = new float[9 * mesh.TriangleCount];
        int di = 0;
        Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
        foreach (int tid in mesh.TriangleIndices()) {
            mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
            soup[di++] = (float)(v0.x - offset.x); soup[di++] = (float)(v0.y - offset.y); soup[di++] = (float)(v0.z - offset.z);
            soup[di++] = (float)(v1.x - offset.x); soup[di++] = (float)(v1.y - offset.y); soup[di++] = (float)(v1.z - offset.z);
            soup[di++] = (float)(v2.x - offset.x); soup[di++] = (float)(v2.y - offset.y); soup[di++] = (float)(v2.z - offset.z);
        }
        return soup;
    }

    static void Main(string[] args)
    {
        int rounds = (args.Length > 0 && int.TryParse(args[0], out int parsedRounds) && parsedRounds > 0) ? parsedRounds : 7;
        // GridBox3Generator EdgeVertices=92 -> 6 * 91 * 91 * 2 = 99,372 triangles, 49,688 vertices
        DMesh3 src = new GridBox3Generator { EdgeVertices = 92, NoSharedVertices = false }.Generate().MakeDMesh();
        src.EnableVertexNormals(Vector3f.AxisY);
        src.EnableTriangleGroups(0);
        int g = 0;
        foreach (int tid in src.TriangleIndices())
            src.SetTriangleGroup(tid, g++ % 4);
        var utm = new Vector3d(500000, 5600000, 0);
        MeshTransforms.Translate(src, utm);

        CompactMeshBuffersDouble packed = DMesh3Buffers.ToCompactBuffersDouble(src);
        double[] positions = packed.Positions;
        int[] indices = packed.Indices;
        float[] normals = packed.Normals!;
        int[] groups = packed.FaceGroups!;

        Console.WriteLine($"Mesh: {src.VertexCount} vertices, {src.TriangleCount} triangles, median of {rounds} interleaved rounds");
        Console.WriteLine("operation,variant,ms,alloc_bytes,check");

        MeasureInterleaved(
            rounds,
            ("import,baseline_append", () => {
                DMesh3 m = ImportBaselineLoop(positions, indices, normals, groups);
                return m.VertexCount + m.TriangleCount;
            }),
            ("import,DMesh3Buffers_array", () => {
                MeshBufferImportResult r = DMesh3Buffers.FromIndexedTriangles(positions, indices, null, normals, null, null, groups);
                return r.Mesh!.VertexCount + r.Mesh.TriangleCount;
            }),
            ("import,DMesh3Buffers_span", () => {
                MeshBufferImportResult r = DMesh3Buffers.FromIndexedTriangles(
                    positions.AsSpan(), indices.AsSpan(), null, normals.AsSpan(), default, default, groups.AsSpan());
                return r.Mesh!.VertexCount + r.Mesh.TriangleCount;
            }));

        double[] scratchPosD = new double[3 * src.VertexCount];
        int[] scratchIdx = new int[3 * src.TriangleCount];
        MeasureInterleaved(
            rounds,
            ("export_double,baseline_loop", () => {
                var (p, i, n, grp) = ExportBaselineLoopDouble(src);
                return p.Length + i.Length + n.Length + grp.Length;
            }),
            ("export_double,DMesh3Buffers_compact", () => {
                CompactMeshBuffersDouble b = DMesh3Buffers.ToCompactBuffersDouble(src);
                return b.Positions.Length + b.Indices.Length + b.Normals!.Length + b.FaceGroups!.Length;
            }),
            ("export_double,DMesh3Buffers_span_copy", () => {
                DMesh3Buffers.CopyCompactBuffers(src, scratchPosD.AsSpan(), scratchIdx.AsSpan());
                return scratchPosD.Length + scratchIdx.Length;
            }));

        float[] scratchPosF = new float[3 * src.VertexCount];
        var expOptsF = new MeshBufferExportOptions { OriginOffset = utm };
        MeasureInterleaved(
            rounds,
            ("export_float_utm,baseline_loop", () => {
                var (p, i, n, grp) = ExportBaselineLoopFloat(src, utm);
                return p.Length + i.Length + n.Length + grp.Length;
            }),
            ("export_float_utm,DMesh3Buffers_compact", () => {
                CompactMeshBuffersFloat b = DMesh3Buffers.ToCompactBuffersFloat(src, expOptsF);
                return b.Positions.Length + b.Indices.Length + b.Normals!.Length + b.FaceGroups!.Length;
            }),
            ("export_float_utm,DMesh3Buffers_span_copy", () => {
                DMesh3Buffers.CopyCompactBuffers(src, scratchPosF.AsSpan(), scratchIdx.AsSpan(), originOffset: utm);
                return scratchPosF.Length + scratchIdx.Length;
            }));

        float[] scratchSoupF = new float[9 * src.TriangleCount];
        MeasureInterleaved(
            rounds,
            ("soup_float_utm,baseline_loop", () => ExportBaselineSoupFloat(src, utm).Length),
            ("soup_float_utm,DMesh3Buffers_array", () => DMesh3Buffers.ToTriangleSoupFloat(src, originOffset: utm).Length),
            ("soup_float_utm,DMesh3Buffers_span_copy", () => {
                DMesh3Buffers.CopyTriangleSoup(src, scratchSoupF.AsSpan(), originOffset: utm);
                return scratchSoupF.Length;
            }));
    }
}
