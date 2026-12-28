using System.Linq;
// C# driver for MeshAutoRepair real-data benchmark (#3423, G2).
// ONLY loads meshes to raw IEEE-754 float64/int32 binary ("G3AR"), optionally applies a
// deterministic coordinate/scale transform (utm or tiny), invokes gs.MeshAutoRepair in the
// requested mode on a fresh DMesh3 copy, and exports the raw output mesh + status/timing.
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
    static readonly HashSet<string> ValidModes = new HashSet<string>
    {
        "default", "cleanup", "cleanup_liepa", "robust"
    };

    static readonly HashSet<string> ValidTransforms = new HashSet<string>
    {
        "none", "utm", "tiny"
    };

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

        if (args.Length < 1) {
            Console.Error.WriteLine("usage: load <meshPath> <transform> <out.g3ar> | repair <in.g3ar> <mode> <out.g3ar>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "load":
                    return RunLoad(args);
                case "repair":
                    return RunRepair(args);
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
        if (args.Length != 4) {
            Console.Error.WriteLine("usage: load <meshPath> <transform> <out.g3ar>");
            return 2;
        }
        string inputPath = args[1];
        string transformName = args[2];
        string outPath = args[3];
        if (!ValidTransforms.Contains(transformName)) {
            Console.Error.WriteLine("invalid transform: " + transformName);
            return 2;
        }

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

        if (transformName == "utm") {
            Vector3d shift = new Vector3d(500000.0, 5712043.5, 0.0);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) + shift);
        } else if (transformName == "tiny") {
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) * 1e-4);
        }

        WriteG3ar(outPath, mesh);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("load_ok", "true"),
            ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("transform", JsonStr(transformName)),
            ("verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static int RunRepair(string[] args)
    {
        if (args.Length != 4) {
            Console.Error.WriteLine("usage: repair <in.g3ar> <mode> <out.g3ar>");
            return 2;
        }
        string inPath = args[1];
        string modeName = args[2];
        string outPath = args[3];
        if (!ValidModes.Contains(modeName)) {
            Console.Error.WriteLine("invalid mode: " + modeName);
            return 2;
        }

        int rejectedTris;
        DMesh3 mesh = ReadG3ar(inPath, out rejectedTris);
        int inVerts = mesh.VertexCount;
        int inTris = mesh.TriangleCount;

        bool applyOk = false;
        string exceptionStr = null;
        string path = null, marks = null, reason = null;   // (robust only)
        double effRepairTol = 0.0;
        var signals = new List<(string, string)>();   // (what the caller can read after Apply(); MeshAutoRepair only)
        double effMinEdge = 0.0;
        bool outIsClosed = false;

        var given = new DMesh3(mesh, true);     // (branch run: for the largest distances)
        var sw = Stopwatch.StartNew();
        try {
            if (modeName == "robust") {
                var robust = new MeshRobustRepair(mesh);   // (library defaults)
                applyOk = robust.Apply();
                mesh = robust.Mesh;
                path = robust.ResultPath.ToString();
                marks = robust.ResultLosses.ToString();
                reason = Sanitize(robust.ResultReason);
                if (mesh != null)
                    outIsClosed = mesh.IsClosed();
            } else {
                var repair = new MeshAutoRepair(mesh);
                if (modeName == "off") {
                    repair.PostRepairCleanup = false;
                } else if (modeName == "default") {
                    // Library defaults: ToleranceMode = Relative, PostRepairCleanup = true,
                    // HoleFillMode = Minimal, CutOrientationSeams = true, ErosionIterations = 5, RemoveMode = None.
                } else if (modeName == "cleanup") {
                    repair.PostRepairCleanup = true;
                    repair.HoleFillMode = MeshAutoRepair.HoleFillModes.Minimal;
                } else if (modeName == "cleanup_liepa") {
                    repair.PostRepairCleanup = true;
                    repair.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa;
                }
                repair.CheckSelfIntersections = true;     // (report only: neither changes the result nor the return value)
                repair.ResultVolumeSamples = 100000;
                applyOk = repair.Apply();
                signals.Add(("sig_errors", repair.Errors.Count.ToString(CultureInfo.InvariantCulture)));
                signals.Add(("sig_unsmoothed", repair.UnsmoothedFillCount.ToString(CultureInfo.InvariantCulture)));
                signals.Add(("sig_kept_hollow", repair.KeptHollowSpaces.ToString(CultureInfo.InvariantCulture)));
                signals.Add(("sig_doubtful_hollow", repair.DoubtfulHollowSpaces.ToString(CultureInfo.InvariantCulture)));
                signals.Add(("sig_unclear_hollow", repair.UnclearHollowSpaces.ToString(CultureInfo.InvariantCulture)));
                signals.Add(("sig_self_intersects", JsonStr(repair.ResultSelfIntersects?.ToString() ?? "null")));
                signals.Add(("sig_vol_missing", JsonStr(repair.ResultVolumeMissing.ToString("R", CultureInfo.InvariantCulture))));
                signals.Add(("sig_vol_extra", JsonStr(repair.ResultVolumeExtra.ToString("R", CultureInfo.InvariantCulture))));
                effRepairTol = repair.EffectiveRepairTolerance;
                effMinEdge = repair.EffectiveMinEdgeLength;
                mesh = repair.Mesh;
                if (mesh != null)
                    outIsClosed = mesh.IsClosed();
            }
        } catch (Exception e) {
            exceptionStr = e.GetType().Name + ": " + Sanitize(e.Message);
        }
        sw.Stop();

        if (mesh != null)
            WriteG3ar(outPath, mesh);

        if (mesh != null && mesh.TriangleCount > 0 && given.TriangleCount > 0) {
            signals.Add(("sig_far_out", FmtDouble(LargestDistance(mesh, given))));
            signals.Add(("sig_far_in", FmtDouble(LargestDistance(given, mesh))));
        }

        Console.WriteLine(JsonObj(signals.Concat(new (string, string)[] {
            ("mode", JsonStr(modeName)),
            ("apply_ok", applyOk ? "true" : "false"),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("in_verts", inVerts.ToString(CultureInfo.InvariantCulture)),
            ("in_tris", inTris.ToString(CultureInfo.InvariantCulture)),
            ("rejected_in_tris", rejectedTris.ToString(CultureInfo.InvariantCulture)),
            ("out_verts", (mesh != null ? mesh.VertexCount : 0).ToString(CultureInfo.InvariantCulture)),
            ("out_tris", (mesh != null ? mesh.TriangleCount : 0).ToString(CultureInfo.InvariantCulture)),
            ("out_is_closed", outIsClosed ? "true" : "false"),
            ("eff_repair_tol", FmtDouble(effRepairTol)),
            ("eff_min_edge", FmtDouble(effMinEdge)),
            ("path", JsonStr(path)),
            ("marks", JsonStr(marks)),
            ("reason", JsonStr(reason)),
            ("exception", exceptionStr == null ? "null" : JsonStr(exceptionStr))
        }).ToArray()));
        return exceptionStr == null ? 0 : 1;
    }

    // the largest distance of the corners, edge midpoints and centres of 'from' to the surface 'to', relative to the diagonal of 'to'
    static double LargestDistance(DMesh3 from, DMesh3 to)
    {
        var tree = new DMeshAABBTree3(to, true);
        double far = 0;
        void Ask(Vector3d p) {
            if (p.IsFinite == false) return;
            int near = tree.FindNearestTriangle(p);
            if (near != DMesh3.InvalidID)
                far = Math.Max(far, MeshQueries.TriangleDistance(to, near, p).DistanceSquared);
        }
        foreach (int t in from.TriangleIndices()) {
            var T = new Triangle3d();
            from.GetTriVertices(t, ref T.V0, ref T.V1, ref T.V2);
            Ask(T.V0); Ask(T.V1); Ask(T.V2);
            Ask((T.V0 + T.V1) / 2); Ask((T.V1 + T.V2) / 2); Ask((T.V2 + T.V0) / 2);
            Ask((T.V0 + T.V1 + T.V2) / 3);
        }
        return Math.Sqrt(far) / to.CachedBounds.DiagonalLength;
    }

    static void WriteG3ar(string path, DMesh3 mesh)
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

        using (var fs = new FileStream(path, FileMode.Create, FileAccess.Write))
        using (var bw = new BinaryWriter(fs)) {
            bw.Write((byte)'G');
            bw.Write((byte)'3');
            bw.Write((byte)'A');
            bw.Write((byte)'R');
            bw.Write(1); // format version
            bw.Write(verts.Count);
            bw.Write(tris.Count);
            foreach (var v in verts) {
                bw.Write(v.x);
                bw.Write(v.y);
                bw.Write(v.z);
            }
            foreach (var t in tris) {
                bw.Write(t.a);
                bw.Write(t.b);
                bw.Write(t.c);
            }
        }
    }

    static DMesh3 ReadG3ar(string path, out int rejectedTris)
    {
        rejectedTris = 0;
        using (var fs = new FileStream(path, FileMode.Open, FileAccess.Read))
        using (var br = new BinaryReader(fs)) {
            byte[] magic = br.ReadBytes(4);
            if (magic.Length != 4 || magic[0] != 'G' || magic[1] != '3' || magic[2] != 'A' || magic[3] != 'R')
                throw new InvalidDataException("Invalid G3AR magic");
            int version = br.ReadInt32();
            if (version != 1)
                throw new InvalidDataException("Unsupported G3AR version: " + version);
            int nv = br.ReadInt32();
            int nt = br.ReadInt32();
            if (nv < 0 || nt < 0)
                throw new InvalidDataException($"Negative G3AR counts: nv={nv}, nt={nt}");
            var mesh = new DMesh3();
            for (int i = 0; i < nv; ++i) {
                double x = br.ReadDouble();
                double y = br.ReadDouble();
                double z = br.ReadDouble();
                mesh.AppendVertex(new Vector3d(x, y, z));
            }
            for (int i = 0; i < nt; ++i) {
                int a = br.ReadInt32();
                int b = br.ReadInt32();
                int c = br.ReadInt32();
                int res = mesh.AppendTriangle(a, b, c);
                if (res < 0)
                    rejectedTris++;
            }
            return mesh;
        }
    }

    static string FmtDouble(double v)
    {
        if (double.IsNaN(v) || double.IsInfinity(v))
            return "null";
        return v.ToString("R", CultureInfo.InvariantCulture);
    }

    static string Sanitize(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        s = Regex.Replace(s, @"/home/[^\s""']+", "<path>");
        s = Regex.Replace(s, @"[A-Za-z]:\\[^\s""']+", "<path>");
        return s.Replace("\r", " ").Replace("\n", " ");
    }

    static string JsonStr(string s)
    {
        if (s == null) return "null";
        var sb = new StringBuilder(s.Length + 2);
        sb.Append('"');
        foreach (char c in s) {
            switch (c) {
                case '"': sb.Append("\\\""); break;
                case '\\': sb.Append("\\\\"); break;
                case '\b': sb.Append("\\b"); break;
                case '\f': sb.Append("\\f"); break;
                case '\n': sb.Append("\\n"); break;
                case '\r': sb.Append("\\r"); break;
                case '\t': sb.Append("\\t"); break;
                default:
                    if (c < 0x20) sb.AppendFormat(CultureInfo.InvariantCulture, "\\u{0:x4}", (int)c);
                    else sb.Append(c);
                    break;
            }
        }
        sb.Append('"');
        return sb.ToString();
    }

    static string JsonObj((string k, string v)[] fields)
    {
        var sb = new StringBuilder();
        sb.Append('{');
        for (int i = 0; i < fields.Length; ++i) {
            if (i > 0) sb.Append(',');
            sb.Append(JsonStr(fields[i].k));
            sb.Append(':');
            sb.Append(fields[i].v);
        }
        sb.Append('}');
        return sb.ToString();
    }
}
