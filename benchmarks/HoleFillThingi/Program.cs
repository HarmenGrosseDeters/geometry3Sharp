// C# driver for Hole Filling real-data benchmark (#3423, G2).
// ONLY loads meshes to raw IEEE-754 float64/int32 binary ("G3HF"), invokes a single
// requested hole filler on a fresh DMesh3 copy, and exports the raw output mesh + status/timing.
// Zero judging or oracle logic lives here; all topology, exact self-intersection, and shape
// checks run in the independent C++17/Python judge.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using g3;
using gs;

static class Program
{
    static readonly HashSet<string> ValidFillers = new HashSet<string>
    {
        "minimal", "liepa", "smoothed", "smoothed_rf", "biharmonic", "auto"
    };

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

        if (args.Length < 1) {
            Console.Error.WriteLine("usage: load <meshPath> <out.g3hf> | fill <holed.g3hf> <loop.txt> <filler> <out.g3hf>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "load":
                    return RunLoad(args);
                case "fill":
                    return RunFill(args);
                default:
                    Console.Error.WriteLine("unknown command: " + args[0]);
                    return 2;
            }
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("crash", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message)))
            }));
            return 1;
        }
    }

    static int RunLoad(string[] args)
    {
        if (args.Length != 3) {
            Console.Error.WriteLine("usage: load <meshPath> <out.g3hf>");
            return 2;
        }
        string inputPath = args[1];
        string outPath = args[2];
        var sw = Stopwatch.StartNew();
        DMesh3 mesh;
        try {
            mesh = StandardMeshReader.ReadMergedMesh(inputPath);
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message))),
                ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        sw.Stop();
        if (mesh == null) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr("ReadMergedMesh returned null")),
                ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        WriteG3hf(outPath, mesh);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("load_ok", "true"),
            ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static int RunFill(string[] args)
    {
        if (args.Length != 5) {
            Console.Error.WriteLine("usage: fill <holed.g3hf> <loop.txt> <filler> <out.g3hf>");
            return 2;
        }
        string holedPath = args[1];
        string loopPath = args[2];
        string fillerName = args[3];
        string outPath = args[4];
        if (!ValidFillers.Contains(fillerName)) {
            Console.Error.WriteLine("invalid filler: " + fillerName);
            return 2;
        }

        DMesh3 mesh = ReadG3hf(holedPath);
        int[] targetVerts = ReadLoopVerts(loopPath);
        if (targetVerts.Length < 3) {
            Console.Error.WriteLine("loop must have at least 3 vertices");
            return 2;
        }

        // Warm up JIT on a tiny procedural 4-vertex hole so timing reflects warm library speed.
        WarmUpFiller(fillerName);

        // Locate the exact matching EdgeLoop via MeshBoundaryLoops (standard library usage).
        var bLoops = new MeshBoundaryLoops(mesh, true);
        EdgeLoop loop = FindMatchingLoop(bLoops, targetVerts);
        if (loop == null) {
            // Fallback: try direct EdgeLoop construction from targetVerts if MeshBoundaryLoops
            // failed to trace it (still record loop_found=false so judge knows).
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("loop_found", "false"),
                ("ok", "false"),
                ("filler", JsonStr(fillerName)),
                ("elapsed_ms", "0.0"),
                ("failure_reason", JsonStr("MeshBoundaryLoops did not find matching target loop")),
                ("out_verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
                ("out_tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
            }));
            WriteG3hf(outPath, mesh);
            return 0;
        }

        double meanLoopEdge = ComputeMeanLoopEdge(mesh, loop);
        bool ok = false;
        string failureReason = "";
        string usedFill = "";
        bool surroundingsRemeshed = false;
        bool refinedAndFaired = false;
        bool avoidanceStopped = false;
        int flatTriangleCount = 0;
        int fillTriCount = 0;
        int fillVertCount = 0;

        var sw = Stopwatch.StartNew();
        switch (fillerName) {
            case "minimal": {
                var f = new MinimalHoleFill(mesh, loop);
                ok = f.Apply();
                failureReason = f.FailureReason ?? "";
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                fillVertCount = f.FillVertices != null ? f.FillVertices.Length : 0;
                break;
            }
            case "liepa": {
                var f = new LiepaHoleFill(mesh, loop);
                ok = f.Apply();
                failureReason = f.FailureReason ?? "";
                avoidanceStopped = f.AvoidanceStopped;
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                break;
            }
            case "smoothed": {
                var f = new SmoothedHoleFill(mesh, loop) {
                    TargetEdgeLength = meanLoopEdge
                };
                ok = f.Apply();
                surroundingsRemeshed = f.SurroundingsRemeshed;
                refinedAndFaired = f.RefinedAndFaired;
                flatTriangleCount = f.FlatTriangleCount;
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                fillVertCount = f.FillVertices != null ? f.FillVertices.Length : 0;
                break;
            }
            case "smoothed_rf": {
                var f = new SmoothedHoleFill(mesh, loop) {
                    TargetEdgeLength = meanLoopEdge,
                    ConstrainToHoleInterior = true,
                    RefineAndFair = true
                };
                ok = f.Apply();
                surroundingsRemeshed = f.SurroundingsRemeshed;
                refinedAndFaired = f.RefinedAndFaired;
                flatTriangleCount = f.FlatTriangleCount;
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                fillVertCount = f.FillVertices != null ? f.FillVertices.Length : 0;
                break;
            }
            case "biharmonic": {
                var f = new BiharmonicHoleFill(mesh, loop);
                ok = f.Apply();
                failureReason = f.FailureReason ?? "";
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                fillVertCount = f.FillVertices != null ? f.FillVertices.Length : 0;
                break;
            }
            case "auto": {
                var f = new AutoHoleFill(mesh, loop) {
                    TargetEdgeLength = meanLoopEdge
                };
                ok = f.Apply();
                usedFill = f.UsedFill ?? "";
                fillTriCount = f.FillTriangles != null ? f.FillTriangles.Length : 0;
                break;
            }
        }
        sw.Stop();

        WriteG3hf(outPath, mesh);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("loop_found", "true"),
            ("ok", ok ? "true" : "false"),
            ("filler", JsonStr(fillerName)),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("mean_loop_edge", FmtDouble(meanLoopEdge)),
            ("loop_verts", loop.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("failure_reason", JsonStr(Sanitize(failureReason))),
            ("used_fill", JsonStr(Sanitize(usedFill))),
            ("surroundings_remeshed", surroundingsRemeshed ? "true" : "false"),
            ("refined_and_faired", refinedAndFaired ? "true" : "false"),
            ("avoidance_stopped", avoidanceStopped ? "true" : "false"),
            ("flat_triangle_count", flatTriangleCount.ToString(CultureInfo.InvariantCulture)),
            ("fill_tri_count", fillTriCount.ToString(CultureInfo.InvariantCulture)),
            ("fill_vert_count", fillVertCount.ToString(CultureInfo.InvariantCulture)),
            ("out_verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("out_tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static void WarmUpFiller(string fillerName)
    {
        // Unit cube minus one face (+z) -> 4-vertex hole.
        var m = new DMesh3();
        int[] v = new int[8];
        v[0] = m.AppendVertex(new Vector3d(0, 0, 0));
        v[1] = m.AppendVertex(new Vector3d(1, 0, 0));
        v[2] = m.AppendVertex(new Vector3d(1, 1, 0));
        v[3] = m.AppendVertex(new Vector3d(0, 1, 0));
        v[4] = m.AppendVertex(new Vector3d(0, 0, 1));
        v[5] = m.AppendVertex(new Vector3d(1, 0, 1));
        v[6] = m.AppendVertex(new Vector3d(1, 1, 1));
        v[7] = m.AppendVertex(new Vector3d(0, 1, 1));
        // bottom (-z)
        m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[3], v[2]);
        // -y
        m.AppendTriangle(v[0], v[1], v[5]); m.AppendTriangle(v[0], v[5], v[4]);
        // +x
        m.AppendTriangle(v[1], v[2], v[6]); m.AppendTriangle(v[1], v[6], v[5]);
        // +y
        m.AppendTriangle(v[2], v[3], v[7]); m.AppendTriangle(v[2], v[7], v[6]);
        // -x
        m.AppendTriangle(v[3], v[0], v[4]); m.AppendTriangle(v[3], v[4], v[7]);
        var bl = new MeshBoundaryLoops(m, true);
        if (bl.Count != 1) return;
        EdgeLoop loop = bl[0];
        switch (fillerName) {
            case "minimal": new MinimalHoleFill(m, loop).Apply(); break;
            case "liepa": new LiepaHoleFill(m, loop).Apply(); break;
            case "smoothed": new SmoothedHoleFill(m, loop) { TargetEdgeLength = 1.0 }.Apply(); break;
            case "smoothed_rf": new SmoothedHoleFill(m, loop) { TargetEdgeLength = 1.0, ConstrainToHoleInterior = true, RefineAndFair = true }.Apply(); break;
            case "biharmonic": new BiharmonicHoleFill(m, loop).Apply(); break;
            case "auto": new AutoHoleFill(m, loop) { TargetEdgeLength = 1.0 }.Apply(); break;
        }
    }

    static EdgeLoop FindMatchingLoop(MeshBoundaryLoops loops, int[] targetVerts)
    {
        var targetSet = new HashSet<int>(targetVerts);
        foreach (EdgeLoop l in loops.Loops) {
            if (l.VertexCount != targetVerts.Length) continue;
            bool allMatch = true;
            for (int i = 0; i < l.Vertices.Length; ++i) {
                if (!targetSet.Contains(l.Vertices[i])) {
                    allMatch = false;
                    break;
                }
            }
            if (allMatch) return l;
        }
        return null;
    }

    static double ComputeMeanLoopEdge(DMesh3 mesh, EdgeLoop loop)
    {
        double sum = 0.0;
        int n = loop.EdgeCount;
        for (int i = 0; i < n; ++i) {
            Index2i ev = mesh.GetEdgeV(loop.Edges[i]);
            sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
        }
        return n > 0 ? sum / n : 1.0;
    }

    static int[] ReadLoopVerts(string path)
    {
        string text = File.ReadAllText(path, Encoding.UTF8).Trim();
        if (string.IsNullOrEmpty(text)) return new int[0];
        string[] parts = text.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        var arr = new int[parts.Length];
        for (int i = 0; i < parts.Length; ++i)
            arr[i] = int.Parse(parts[i], CultureInfo.InvariantCulture);
        return arr;
    }

    static DMesh3 ReadG3hf(string path)
    {
        using (var fs = File.OpenRead(path))
        using (var br = new BinaryReader(fs)) {
            byte[] magic = br.ReadBytes(4);
            if (magic.Length != 4 || magic[0] != (byte)'G' || magic[1] != (byte)'3' || magic[2] != (byte)'H' || magic[3] != (byte)'F')
                throw new InvalidDataException("Invalid G3HF magic");
            uint ver = br.ReadUInt32();
            if (ver != 1u)
                throw new InvalidDataException("Unsupported G3HF version: " + ver);
            int nV = br.ReadInt32();
            int nT = br.ReadInt32();
            if (nV < 0 || nT < 0)
                throw new InvalidDataException("Negative mesh counts");
            var mesh = new DMesh3();
            for (int i = 0; i < nV; ++i) {
                double x = br.ReadDouble();
                double y = br.ReadDouble();
                double z = br.ReadDouble();
                mesh.AppendVertex(new Vector3d(x, y, z));
            }
            for (int i = 0; i < nT; ++i) {
                int a = br.ReadInt32();
                int b = br.ReadInt32();
                int c = br.ReadInt32();
                if (a < 0 || a >= nV || b < 0 || b >= nV || c < 0 || c >= nV)
                    throw new InvalidDataException("Triangle vertex index out of range");
                mesh.AppendTriangle(a, b, c);
            }
            return mesh;
        }
    }

    static void WriteG3hf(string path, DMesh3 mesh)
    {
        var vMap = new Dictionary<int, int>(mesh.VertexCount);
        var verts = new List<Vector3d>(mesh.VertexCount);
        foreach (int vid in mesh.VertexIndices()) {
            vMap[vid] = verts.Count;
            verts.Add(mesh.GetVertex(vid));
        }
        var tris = new List<Index3i>(mesh.TriangleCount);
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            tris.Add(new Index3i(vMap[t.a], vMap[t.b], vMap[t.c]));
        }
        using (var fs = File.Create(path))
        using (var bw = new BinaryWriter(fs)) {
            bw.Write((byte)'G');
            bw.Write((byte)'3');
            bw.Write((byte)'H');
            bw.Write((byte)'F');
            bw.Write(1u);
            bw.Write(verts.Count);
            bw.Write(tris.Count);
            for (int i = 0; i < verts.Count; ++i) {
                bw.Write(verts[i].x);
                bw.Write(verts[i].y);
                bw.Write(verts[i].z);
            }
            for (int i = 0; i < tris.Count; ++i) {
                bw.Write(tris[i].a);
                bw.Write(tris[i].b);
                bw.Write(tris[i].c);
            }
        }
    }

    static string Sanitize(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        string t = Regex.Replace(s, @"[A-Za-z]:\\[^\s'""]+", "<path>");
        t = Regex.Replace(t, @"(/(?:home|tmp|var|usr|opt|etc|Users|mnt|private)[^\s'""]*)", "<path>");
        return t.Replace("\r", " ").Replace("\n", " ");
    }

    static string FmtDouble(double v)
    {
        if (double.IsNaN(v) || double.IsInfinity(v)) return "null";
        return v.ToString("R", CultureInfo.InvariantCulture);
    }

    static string JsonStr(string s)
    {
        if (s == null) return "null";
        var sb = new StringBuilder(s.Length + 2);
        sb.Append('"');
        foreach (char ch in s) {
            switch (ch) {
                case '"': sb.Append("\\\""); break;
                case '\\': sb.Append("\\\\"); break;
                case '\b': sb.Append("\\b"); break;
                case '\f': sb.Append("\\f"); break;
                case '\n': sb.Append("\\n"); break;
                case '\r': sb.Append("\\r"); break;
                case '\t': sb.Append("\\t"); break;
                default:
                    if (ch < 0x20) sb.AppendFormat(CultureInfo.InvariantCulture, "\\u{0:x4}", (int)ch);
                    else sb.Append(ch);
                    break;
            }
        }
        sb.Append('"');
        return sb.ToString();
    }

    static string JsonObj((string, string)[] fields)
    {
        var sb = new StringBuilder();
        sb.Append('{');
        for (int i = 0; i < fields.Length; ++i) {
            if (i > 0) sb.Append(',');
            sb.Append(JsonStr(fields[i].Item1));
            sb.Append(':');
            sb.Append(fields[i].Item2);
        }
        sb.Append('}');
        return sb.ToString();
    }
}
