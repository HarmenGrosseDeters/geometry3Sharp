using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

class Program
{
    static int Main(string[] args)
    {
        if (args.Length < 2) {
            Console.Error.WriteLine("usage: quad_tmesh_eval <baseline|tmesh|canary> <mesh_path_or_79241> [edge_rel=0.04] [check_scale=1]");
            return 2;
        }
        string mode = args[0];
        string path = args[1];
        double edgeRel = args.Length >= 3 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 0.04;
        bool checkScale = args.Length < 4 || args[3] == "1";

        if (mode == "canary")
            return RunCanaries(path, edgeRel);

        var row = new Dictionary<string, object> {
            ["file"] = Path.GetFileName(path),
            ["id"] = Path.GetFileNameWithoutExtension(path),
            ["tool"] = mode == "tmesh" ? "tmesh" : "ours",
            ["edge_rel"] = edgeRel
        };

        var swTotal = Stopwatch.StartNew();
        try {
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0) {
                row["q_status"] = "ReadFailed";
                row["oracle_ok"] = false;
                Emit(row);
                return 0;
            }
            double diag = mesh.GetBounds().DiagonalLength;
            double edge = edgeRel * diag;
            double area = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).y;
            double targetFaces = edge > 0 ? area / (edge * edge) : 0;

            row["in_tris"] = mesh.TriangleCount;
            row["in_verts"] = mesh.VertexCount;
            row["in_closed"] = mesh.IsClosed();
            row["target_faces"] = Math.Round(targetFaces, 1);

            ComputeMeshTopo(mesh, out int inComps, out int inEuler, out int[] inCompEulers);
            row["in_comps"] = inComps;
            row["in_euler"] = inEuler;

            var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
            if (mode == "tmesh") qr.TMeshBiMdf = TMeshBiMdfMode.Only;

            var sw = Stopwatch.StartNew();
            QuadRemeshStatus st = qr.Compute();
            sw.Stop();

            row["q_status"] = st.ToString();
            row["t_total_ms"] = (long)Math.Round(sw.Elapsed.TotalMilliseconds);
            row["tmesh_used"] = qr.TMeshUsed;
            row["tmesh_path"] = qr.TMeshLayoutPath ?? "";
            row["tmesh_reason"] = qr.TMeshFailureReason ?? "";
            row["tmesh_patches"] = qr.TMeshPatchCount;
            row["tmesh_arcs"] = qr.TMeshArcCount;
            row["uv_folded_pre_round"] = qr.TMeshUvFoldedBeforeRounding;
            row["field_idx_eq_chi"] = qr.TMeshFieldIndexMatchesChi;
            row["t_trace_ms"] = Math.Round(qr.TMeshTraceSeconds * 1000.0, 2);
            row["t_quant_ms"] = Math.Round(qr.TMeshQuantizeSeconds * 1000.0, 2);
            row["t_quad_ms"] = Math.Round(qr.TMeshQuadSeconds * 1000.0, 2);
            row["tmesh_flipped"] = qr.TMeshFlippedQuads;
            row["tmesh_degen"] = qr.TMeshDegenerateQuads;
            row["q_error"] = qr.Error == null ? "" : (qr.Error.Length > 180 ? qr.Error.Substring(0, 180) : qr.Error);

            bool oracleOk = false;
            if (qr.Result != null && qr.Result.FaceCount > 0) {
                PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
                row["faces"] = pm.Faces;
                row["verts"] = pm.Vertices;
                row["quads"] = pm.Quads;
                row["quad_frac"] = Sanitize(Math.Round(pm.QuadFraction, 6));
                row["manifold"] = pm.IsManifold;
                row["boundary_v"] = pm.BoundaryVertices;
                row["irregular"] = pm.IrregularVertices;
                row["corner_p95"] = pm.CornerDeviations.Length > 0 ? Sanitize(Math.Round(PolyMeshMetrics.Percentile(pm.CornerDeviations, 0.95), 2)) : -1;
                row["aspect_p95"] = pm.Aspects.Length > 0 ? Sanitize(Math.Round(PolyMeshMetrics.Percentile(pm.Aspects, 0.95), 3)) : -1;
                row["euler"] = pm.EulerCharacteristic;

                var skipped = new List<int>();
                DMesh3 rm = qr.Result.ToDMesh3(out int[] _, skipped);
                bool triClosed = skipped.Count == 0 && rm.IsClosed();
                row["tri_closed"] = triClosed;
                row["skipped_faces"] = skipped.Count;

                int outComps = 0;
                int[] outCompEulers = new int[0];
                if (rm.TriangleCount > 0) ComputeMeshTopo(rm, out outComps, out _, out outCompEulers);
                row["comps"] = outComps;
                bool multisetMatch = inCompEulers.Length == outCompEulers.Length && inCompEulers.SequenceEqual(outCompEulers);
                row["topo_ok"] = (pm.EulerCharacteristic == inEuler && outComps == inComps && multisetMatch);

                bool finiteOk = true;
                for (int v = 0; v < qr.Result.VertexCount; ++v)
                    if (!qr.Result.GetVertex(v).IsFinite) { finiteOk = false; break; }
                row["finite_ok"] = finiteOk;

                double hMax = -1, hRms = -1;
                if (st == QuadRemeshStatus.Success && rm.TriangleCount > 0) {
                    var d1 = new MeshDeviation(rm, mesh) { Sign = MeshDeviation.Signs.Unsigned }; d1.Compute();
                    var d2 = new MeshDeviation(mesh, rm) { Sign = MeshDeviation.Signs.Unsigned }; d2.Compute();
                    hMax = Math.Max(d1.VertexStatistics.MaxAbsolute, d2.VertexStatistics.MaxAbsolute) / edge;
                    hRms = Math.Max(d1.VertexStatistics.RMS, d2.VertexStatistics.RMS) / edge;
                }
                row["hausdorff_max_s"] = Sanitize(Math.Round(hMax, 4));
                row["hausdorff_rms_s"] = Sanitize(Math.Round(hRms, 4));

                int flips = qr.TMeshUsed ? qr.TMeshFlippedQuads : 0;
                int degen = qr.TMeshUsed ? qr.TMeshDegenerateQuads : 0;
                oracleOk = (
                    st == QuadRemeshStatus.Success &&
                    pm.QuadFraction == 1.0 &&
                    pm.IsManifold &&
                    pm.BoundaryVertices == 0 &&
                    triClosed &&
                    finiteOk &&
                    pm.EulerCharacteristic == inEuler &&
                    outComps == inComps &&
                    multisetMatch &&
                    flips == 0 &&
                    degen == 0 &&
                    hMax >= 0 && hMax <= 1.0
                );
            }
            row["oracle_ok"] = oracleOk;

            if (checkScale && qr.Result != null && st == QuadRemeshStatus.Success) {
                var scaled = new DMesh3(mesh);
                foreach (int vid in mesh.VertexIndices())
                    scaled.SetVertex(vid, mesh.GetVertex(vid) * 8.0);
                var qr2 = new QuadRemesher(scaled) {
                    TargetEdgeLength = edge * 8.0,
                    TMeshBiMdf = qr.TMeshBiMdf
                };
                QuadRemeshStatus st2 = qr2.Compute();
                bool match = st2 == st && qr2.Result != null && qr2.Result.FaceCount == qr.Result.FaceCount && qr2.Result.VertexCount == qr.Result.VertexCount;
                if (match) {
                    for (int f = 0; f < qr.Result.FaceCount; ++f) {
                        if (!qr.Result.GetFace(f).SequenceEqual(qr2.Result.GetFace(f))) { match = false; break; }
                    }
                }
                if (match) {
                    for (int v = 0; v < qr.Result.VertexCount; ++v) {
                        Vector3d p1 = qr.Result.GetVertex(v) * 8.0;
                        Vector3d p2 = qr2.Result.GetVertex(v);
                        if (p1.x != p2.x || p1.y != p2.y || p1.z != p2.z) { match = false; break; }
                    }
                }
                row["scale_2k_exact"] = match;
            }
        } catch (Exception ex) {
            row["q_status"] = "Exception";
            row["q_error"] = ex.GetType().Name + ": " + ex.Message;
            row["oracle_ok"] = false;
        }
        row["wall_ms"] = Math.Round(swTotal.Elapsed.TotalMilliseconds, 2);
        Emit(row);
        return 0;
    }

    static int RunCanaries(string path79241, double edgeRel)
    {
        bool ok = true;

        // 1. Procedural genus-2 body must succeed pure-quad with chi=-2, C=1, flips=0, degen=0
        DMesh3 g2 = MakeGenus2Block();
        double g2Edge = 0.08 * g2.GetBounds().DiagonalLength;
        var qrG2 = new QuadRemesher(g2) { TargetEdgeLength = g2Edge, TMeshBiMdf = TMeshBiMdfMode.Only };
        QuadRemeshStatus stG2 = qrG2.Compute();
        PolyMeshMetrics pmG2 = qrG2.Result != null ? PolyMeshMetrics.Compute(qrG2.Result) : null;
        bool g2Ok = stG2 == QuadRemeshStatus.Success && pmG2 != null && pmG2.QuadFraction == 1.0 &&
                    pmG2.IsManifold && pmG2.BoundaryVertices == 0 && pmG2.EulerCharacteristic == -2 &&
                    qrG2.TMeshFlippedQuads == 0 && qrG2.TMeshDegenerateQuads == 0;
        Console.WriteLine($"CANARY genus-2 (tmesh): status={stG2} F={pmG2?.Faces} Q={pmG2?.QuadFraction} man={pmG2?.IsManifold} b={pmG2?.BoundaryVertices} chi={pmG2?.EulerCharacteristic} flips={qrG2.TMeshFlippedQuads} degen={qrG2.TMeshDegenerateQuads} ok={g2Ok}");
        if (!g2Ok) ok = false;

        // 2. Real-data 79241 (if present): baseline must refuse wrong genus; tmesh must never emit wrong-genus Success
        if (File.Exists(path79241)) {
            DMesh3 m79 = StandardMeshReader.ReadMesh(path79241);
            ComputeMeshTopo(m79, out int inC, out int inChi, out _);
            double e79 = edgeRel * m79.GetBounds().DiagonalLength;

            var qrB = new QuadRemesher(m79) { TargetEdgeLength = e79 };
            var stB = qrB.Compute();
            bool bOk = stB != QuadRemeshStatus.Success;
            Console.WriteLine($"CANARY 79241 (baseline): in=(C={inC}, chi={inChi}) status={stB} err={qrB.Error} ok={bOk}");
            if (!bOk) ok = false;

            var qrT = new QuadRemesher(m79) { TargetEdgeLength = e79, TMeshBiMdf = TMeshBiMdfMode.Only };
            var stT = qrT.Compute();
            PolyMeshMetrics pmT = qrT.Result != null ? PolyMeshMetrics.Compute(qrT.Result) : null;
            bool tOk = stT != QuadRemeshStatus.Success || (pmT != null && pmT.EulerCharacteristic == inChi && pmT.QuadFraction == 1.0 && pmT.IsManifold && pmT.BoundaryVertices == 0 && qrT.TMeshFlippedQuads == 0 && qrT.TMeshDegenerateQuads == 0);
            Console.WriteLine($"CANARY 79241 (tmesh): status={stT} F={pmT?.Faces} Q={pmT?.QuadFraction} man={pmT?.IsManifold} b={pmT?.BoundaryVertices} chi={pmT?.EulerCharacteristic} flips={qrT.TMeshFlippedQuads} degen={qrT.TMeshDegenerateQuads} ok={tOk}");
            if (!tOk) ok = false;
        } else {
            Console.WriteLine($"CANARY 79241: file not found at {path79241}");
            ok = false;
        }

        return ok ? 0 : 1;
    }

    static DMesh3 MakeGenus2Block()
    {
        const int nx = 5, ny = 3, nz = 2;
        var solid = new bool[nx, ny, nz];
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z)
                    solid[x, y, z] = true;
        for (int z = 0; z < nz; ++z) { solid[1, 1, z] = false; solid[3, 1, z] = false; }

        var m = new DMesh3();
        var vid = new Dictionary<(int, int, int), int>();
        int V(int x, int y, int z)
        {
            if (!vid.TryGetValue((x, y, z), out int id)) { id = m.AppendVertex(new Vector3d(x, y, z)); vid[(x, y, z)] = id; }
            return id;
        }
        void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
        bool S(int x, int y, int z) => x >= 0 && x < nx && y >= 0 && y < ny && z >= 0 && z < nz && solid[x, y, z];

        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z) {
                    if (!solid[x, y, z]) continue;
                    if (!S(x - 1, y, z)) Quad(V(x, y, z), V(x, y, z + 1), V(x, y + 1, z + 1), V(x, y + 1, z));
                    if (!S(x + 1, y, z)) Quad(V(x + 1, y, z), V(x + 1, y + 1, z), V(x + 1, y + 1, z + 1), V(x + 1, y, z + 1));
                    if (!S(x, y - 1, z)) Quad(V(x, y, z), V(x + 1, y, z), V(x + 1, y, z + 1), V(x, y, z + 1));
                    if (!S(x, y + 1, z)) Quad(V(x, y + 1, z), V(x, y + 1, z + 1), V(x + 1, y + 1, z + 1), V(x + 1, y + 1, z));
                    if (!S(x, y, z - 1)) Quad(V(x, y, z), V(x, y + 1, z), V(x + 1, y + 1, z), V(x + 1, y, z));
                    if (!S(x, y, z + 1)) Quad(V(x, y, z + 1), V(x + 1, y, z + 1), V(x + 1, y + 1, z + 1), V(x, y + 1, z + 1));
                }
        return m;
    }

    static void ComputeMeshTopo(DMesh3 m, out int components, out int totalEuler, out int[] compEulers)
    {
        var visited = new bool[m.MaxTriangleID];
        var seenV = new int[m.MaxVertexID];
        var seenE = new int[m.MaxEdgeID];
        int stamp = 0;
        var q = new List<int>();
        var eulers = new List<int>();
        totalEuler = 0;
        for (int tid = 0; tid < m.MaxTriangleID; ++tid) {
            if (!m.IsTriangle(tid) || visited[tid]) continue;
            stamp++; q.Clear(); visited[tid] = true; q.Add(tid);
            int vc = 0, ec = 0, tc = 0;
            for (int h = 0; h < q.Count; ++h) {
                int t = q[h]; tc++;
                Index3i tv = m.GetTriangle(t);
                if (seenV[tv.a] != stamp) { seenV[tv.a] = stamp; vc++; }
                if (seenV[tv.b] != stamp) { seenV[tv.b] = stamp; vc++; }
                if (seenV[tv.c] != stamp) { seenV[tv.c] = stamp; vc++; }
                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int e = te[k];
                    if (seenE[e] != stamp) { seenE[e] = stamp; ec++; }
                    Index2i et = m.GetEdgeT(e);
                    int o = et.a == t ? et.b : et.a;
                    if (o >= 0 && !visited[o]) { visited[o] = true; q.Add(o); }
                }
            }
            int chi = vc - ec + tc;
            eulers.Add(chi); totalEuler += chi;
        }
        eulers.Sort();
        components = eulers.Count;
        compEulers = eulers.ToArray();
    }

    static double Sanitize(double x) => double.IsFinite(x) ? x : -1;
    static void Emit(Dictionary<string, object> row) => Console.WriteLine(JsonSerializer.Serialize(row));
}
