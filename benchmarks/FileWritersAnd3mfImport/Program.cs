// C# driver for Group A real-data verification: StandardMeshWriter across all mesh formats and ThreeMFReader import (#3423).
// Dumps raw IEEE-754 float64 vertices and int32 triangle indices (magic "G3RF") directly from DMesh3 without using any
// library mesh writer, so the independent Python judge compares ground truth with zero shared code.
// Output JSON never includes local paths.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using g3;

static class Program
{
    static readonly string[] AllFormats = new[]
    {
        "obj", "stl_ascii", "stl_bin", "off", "ply_ascii", "ply_bin", "3mf", "gltf", "glb"
    };

    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;
        if (args.Length < 1) {
            Console.Error.WriteLine("usage: load-ref <mesh> <outDir> [--regime ...] | write <mesh> <outDir> [--regime ...] [--formats a,b] | write-raw <ref.bin> <outDir> [--formats a,b] [--skip-ref] | read-3mf <file.3mf> <outDir> | read <file> <out.bin>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "load-ref":
                    return RunLoadRef(args);
                case "write":
                    return RunWrite(args, fromRaw: false);
                case "write-raw":
                    return RunWrite(args, fromRaw: true);
                case "read-3mf":
                    return RunRead3mf(args);
                case "read":
                    return RunRead(args);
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

    static int RunLoadRef(string[] args)
    {
        if (args.Length < 3) {
            Console.Error.WriteLine("missing input or outDir");
            return 2;
        }
        string inputPath = args[1];
        string outDir = args[2];
        string regime = "none";
        for (int i = 3; i < args.Length; ++i) {
            if (args[i] == "--regime" && i + 1 < args.Length)
                regime = args[++i];
        }
        Directory.CreateDirectory(outDir);
        DMesh3 mesh;
        var swLoad = Stopwatch.StartNew();
        try {
            mesh = StandardMeshReader.ReadMergedMesh(inputPath);
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message))),
                ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        swLoad.Stop();
        if (mesh == null) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr("ReadMergedMesh returned null")),
                ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        ApplyRegime(mesh, regime);
        WriteRawBin(Path.Combine(outDir, "ref.bin"), mesh);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("load_ok", "true"),
            ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds)),
            ("regime", JsonStr(regime)),
            ("verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static int RunWrite(string[] args, bool fromRaw)
    {
        if (args.Length < 3) {
            Console.Error.WriteLine("missing input or outDir");
            return 2;
        }
        string inputPath = args[1];
        string outDir = args[2];
        string regime = "none";
        string[] formats = AllFormats;
        bool skipRef = false;

        for (int i = 3; i < args.Length; ++i) {
            if (args[i] == "--regime" && i + 1 < args.Length)
                regime = args[++i];
            else if (args[i] == "--formats" && i + 1 < args.Length)
                formats = args[++i].Split(',', StringSplitOptions.RemoveEmptyEntries);
            else if (args[i] == "--skip-ref")
                skipRef = true;
        }

        Directory.CreateDirectory(outDir);

        DMesh3 mesh;
        var swLoad = Stopwatch.StartNew();
        try {
            mesh = fromRaw ? ReadRawBin(inputPath) : StandardMeshReader.ReadMergedMesh(inputPath);
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message))),
                ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        swLoad.Stop();
        if (mesh == null) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr("ReadMergedMesh returned null")),
                ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }

        ApplyRegime(mesh, regime);

        // Dump bit-exact float64 vertices and int32 triangles before invoking any writer
        if (!skipRef)
            WriteRawBin(Path.Combine(outDir, "ref.bin"), mesh);

        var fmtResults = new List<string>();
        foreach (string fmt in formats) {
            string fileName = FileNameForFormat(fmt);
            string outFile = Path.Combine(outDir, fileName);
            WriteOptions opts = WriteOptions.Defaults;
            if (fmt == "stl_bin" || fmt == "ply_bin")
                opts.bWriteBinary = true;

            var sw = Stopwatch.StartNew();
            IOWriteResult res;
            string exc = null;
            try {
                res = StandardMeshWriter.WriteMesh(outFile, mesh, opts);
            } catch (Exception e) {
                res = new IOWriteResult(IOCode.WriterError, e.GetType().Name);
                exc = e.GetType().Name + ": " + Sanitize(e.Message);
            }
            sw.Stop();
            long bytes = File.Exists(outFile) ? new FileInfo(outFile).Length : 0;

            var fields = new List<(string, string)> {
                ("code", JsonStr(res.code.ToString())),
                ("ok", res.code == IOCode.Ok ? "true" : "false"),
                ("file", JsonStr(fileName)),
                ("write_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
                ("bytes", bytes.ToString(CultureInfo.InvariantCulture))
            };
            if (res.code != IOCode.Ok)
                fields.Add(("message", JsonStr(Sanitize(res.message))));
            if (exc != null)
                fields.Add(("exception", JsonStr(exc)));
            fmtResults.Add(JsonStr(fmt) + ":" + JsonObj(fields));
        }

        Console.WriteLine(JsonObj(new (string, string)[] {
            ("load_ok", "true"),
            ("load_ms", FmtDouble(swLoad.Elapsed.TotalMilliseconds)),
            ("regime", JsonStr(regime)),
            ("verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture)),
            ("formats", "{" + string.Join(",", fmtResults) + "}")
        }));
        return 0;
    }

    static int RunRead3mf(string[] args)
    {
        if (args.Length < 3) {
            Console.Error.WriteLine("missing input 3mf or outDir");
            return 2;
        }
        string inputPath = args[1];
        string outDir = args[2];
        Directory.CreateDirectory(outDir);

        var warnings = new List<string>();
        var builder = new DMesh3Builder();
        var reader = new ThreeMFReader();
        reader.warningEvent += (msg, _) => warnings.Add(Sanitize(msg));

        var sw = Stopwatch.StartNew();
        IOReadResult res;
        string exc = null;
        try {
            using (var fs = File.Open(inputPath, FileMode.Open, FileAccess.Read, FileShare.Read)) {
                res = reader.Read(fs, ReadOptions.Defaults, builder);
            }
        } catch (Exception e) {
            res = new IOReadResult(IOCode.GenericReaderError, e.GetType().Name);
            exc = e.GetType().Name + ": " + Sanitize(e.Message);
        }
        sw.Stop();

        var partTris = new List<string>();
        var partFiles = new List<string>();
        if (res.code == IOCode.Ok) {
            for (int i = 0; i < builder.Meshes.Count; ++i) {
                DMesh3 part = builder.Meshes[i];
                string name = string.Format(CultureInfo.InvariantCulture, "part_{0}.bin", i);
                WriteRawBin(Path.Combine(outDir, name), part);
                partTris.Add(part.TriangleCount.ToString(CultureInfo.InvariantCulture));
                partFiles.Add(JsonStr(name));
            }
        }

        var fields = new List<(string, string)> {
            ("code", JsonStr(res.code.ToString())),
            ("ok", res.code == IOCode.Ok ? "true" : "false"),
            ("unit", JsonStr(reader.FileUnit ?? "")),
            ("parts", builder.Meshes.Count.ToString(CultureInfo.InvariantCulture)),
            ("part_tris", "[" + string.Join(",", partTris) + "]"),
            ("part_files", "[" + string.Join(",", partFiles) + "]"),
            ("warnings", "[" + string.Join(",", warnings.ConvertAll(JsonStr)) + "]"),
            ("read_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
        };
        if (res.code != IOCode.Ok)
            fields.Add(("message", JsonStr(Sanitize(res.message))));
        if (exc != null)
            fields.Add(("exception", JsonStr(exc)));

        Console.WriteLine(JsonObj(fields));
        return 0;
    }

    // any format, as a user reads a whole file: StandardMeshReader with its defaults, all parts as one mesh. What the reader said beside Ok (a warning, a message in the
    // result) is only counted: its text can quote the file
    static int RunRead(string[] args)
    {
        if (args.Length != 3) {
            Console.Error.WriteLine("usage: read <file> <out.bin>");
            return 2;
        }
        int warnings = 0;
        var builder = new DMesh3Builder();
        var reader = new StandardMeshReader { MeshBuilder = builder };
        reader.warningEvent += (_, _) => warnings++;
        var sw = Stopwatch.StartNew();
        IOReadResult res = reader.Read(args[1], ReadOptions.Defaults);
        sw.Stop();
        DMesh3 merged = res.code == IOCode.Ok ? StandardMeshReader.ReadMergedMesh(args[1]) : null;
        if (merged != null)
            WriteRawBin(args[2], merged);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("code", JsonStr(res.code.ToString())),
            ("said", (warnings > 0 || res.message != "(no message)") ? "true" : "false"),
            ("warnings", warnings.ToString(CultureInfo.InvariantCulture)),
            ("refused_tris", builder.RefusedTriangles.ToString(CultureInfo.InvariantCulture)),
            ("parts", builder.Meshes.Count.ToString(CultureInfo.InvariantCulture)),
            ("tris", (merged?.TriangleCount ?? 0).ToString(CultureInfo.InvariantCulture)),
            ("read_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
        }));
        return 0;
    }

    static string FileNameForFormat(string fmt)
    {
        switch (fmt) {
            case "obj": return "out.obj";
            case "stl_ascii": return "out_ascii.stl";
            case "stl_bin": return "out_bin.stl";
            case "off": return "out.off";
            case "ply_ascii": return "out_ascii.ply";
            case "ply_bin": return "out_bin.ply";
            case "3mf": return "out.3mf";
            case "gltf": return "out.gltf";
            case "glb": return "out.glb";
            default: throw new ArgumentException("unknown format: " + fmt);
        }
    }

    static void ApplyRegime(DMesh3 mesh, string regime)
    {
        if (string.IsNullOrEmpty(regime) || regime == "none" || mesh.VertexCount == 0)
            return;

        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
        if (mesh.TriangleCount > 0) {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                box.Contain(mesh.GetVertex(t.a));
                box.Contain(mesh.GetVertex(t.b));
                box.Contain(mesh.GetVertex(t.c));
            }
        } else {
            box = mesh.CachedBounds;
        }
        Vector3d center = box.Center;
        double diag = box.DiagonalLength;

        if (regime == "far_utm") {
            Vector3d shift = new Vector3d(500000.0, 5600000.0, 350.0);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) + shift);
        } else if (regime == "far_1e7") {
            Vector3d shift = new Vector3d(1e7, -1e7, 1e7);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) + shift);
        } else if (regime == "small_1e-6" || regime == "small_1e-12") {
            double target = regime == "small_1e-6" ? 1e-6 : 1e-12;
            if (!double.IsFinite(diag) || !(diag > 0.0))
                throw new InvalidDataException("cannot rescale mesh with non-finite or zero bounding-box diagonal");
            double scale = target / diag;
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, (mesh.GetVertex(vid) - center) * scale);
        } else {
            throw new ArgumentException("unknown regime: " + regime);
        }
    }

    static void WriteRawBin(string path, DMesh3 mesh)
    {
        int nv = mesh.VertexCount;
        int nt = mesh.TriangleCount;
        int[] vmap = new int[mesh.MaxVertexID];
        using (var fs = File.Open(path, FileMode.Create, FileAccess.Write))
        using (var bw = new BinaryWriter(fs)) {
            bw.Write((byte)'G'); bw.Write((byte)'3'); bw.Write((byte)'R'); bw.Write((byte)'F');
            bw.Write(nv);
            bw.Write(nt);
            int idx = 0;
            foreach (int vid in mesh.VertexIndices()) {
                vmap[vid] = idx++;
                Vector3d v = mesh.GetVertex(vid);
                bw.Write(v.x);
                bw.Write(v.y);
                bw.Write(v.z);
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                bw.Write(vmap[t.a]);
                bw.Write(vmap[t.b]);
                bw.Write(vmap[t.c]);
            }
        }
    }

    static DMesh3 ReadRawBin(string path)
    {
        var builder = new DMesh3Builder();
        builder.AppendNewMesh(false, false, false, false);
        using (var fs = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.Read))
        using (var br = new BinaryReader(fs)) {
            if (fs.Length < 12)
                throw new InvalidDataException("raw bin truncated in header");
            byte[] magic = br.ReadBytes(4);
            if (magic.Length != 4 || magic[0] != 'G' || magic[1] != '3' || magic[2] != 'R' || magic[3] != 'F')
                throw new InvalidDataException("invalid raw bin magic");
            int nv = br.ReadInt32();
            int nt = br.ReadInt32();
            if (nv < 0 || nt < 0)
                throw new InvalidDataException("negative vertex or triangle count in raw bin");
            long expectedBytes = 12L + 24L * nv + 12L * nt;
            if (fs.Length != expectedBytes)
                throw new InvalidDataException($"raw bin length mismatch: expected {expectedBytes}, got {fs.Length}");
            for (int i = 0; i < nv; ++i) {
                double x = br.ReadDouble();
                double y = br.ReadDouble();
                double z = br.ReadDouble();
                builder.AppendVertex(x, y, z);
            }
            for (int i = 0; i < nt; ++i) {
                int a = br.ReadInt32();
                int b = br.ReadInt32();
                int c = br.ReadInt32();
                if (a < 0 || a >= nv || b < 0 || b >= nv || c < 0 || c >= nv)
                    throw new InvalidDataException($"raw bin triangle {i} index out of range");
                int tid = builder.AppendTriangle(a, b, c);
                if (tid < 0)
                    throw new InvalidDataException($"raw bin triangle {i} rejected by DMesh3Builder (code {tid})");
            }
        }
        return builder.Meshes[0];
    }

    static string Sanitize(string s)
    {
        if (string.IsNullOrEmpty(s))
            return "";
        // Strip absolute Unix or Windows file paths from error messages without mangling ratios like 10/18
        string cleaned = Regex.Replace(s, @"(?<![A-Za-z0-9_])/(?:[^\s""':;/]+/)+[^\s""':;/]+", "<path>");
        cleaned = Regex.Replace(cleaned, @"[A-Za-z]:\\[^\s""':;]+", "<path>");
        if (cleaned.Length > 240)
            cleaned = cleaned.Substring(0, 240);
        return cleaned;
    }

    static string FmtDouble(double v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    static string JsonObj(IEnumerable<(string, string)> pairs)
    {
        var sb = new StringBuilder();
        sb.Append('{');
        bool first = true;
        foreach (var (k, v) in pairs) {
            if (!first) sb.Append(',');
            first = false;
            sb.Append(JsonStr(k)).Append(':').Append(v);
        }
        sb.Append('}');
        return sb.ToString();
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
}
