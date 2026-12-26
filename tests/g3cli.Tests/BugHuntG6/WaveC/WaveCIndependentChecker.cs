using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using g3;

namespace g3cli.Tests.BugHuntG6.WaveC
{
    /// <summary>
    /// 100% independent checker for Wave C (g3cli end-to-end verification).
    /// Shares ZERO mesh I/O readers/writers, predicates, or geometry metrics with geometry3Sharp or g3cli:
    /// includes its own OBJ, ASCII/binary STL, OFF, and ASCII PLY parsers/writers, independent signed-volume /
    /// area / edge-topology evaluator, child-process g3cli runner, and exit-code / warning / option / help checks.
    /// </summary>
    public static class WaveCIndependentChecker
    {
        public sealed class TempWorkDir : IDisposable
        {
            public string Root { get; }
            public TempWorkDir(string prefix = "g6_wavec_")
            {
                Root = System.IO.Path.Combine(System.IO.Path.GetTempPath(), prefix + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(Root);
            }
            public string FilePath(string relativeName) => System.IO.Path.Combine(Root, relativeName);
            public void Dispose()
            {
                try { if (Directory.Exists(Root)) Directory.Delete(Root, true); } catch { }
            }
        }

        public readonly struct V3
        {
            public readonly double X, Y, Z;
            public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static V3 operator -(V3 a, V3 b) => new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static double Dot(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static V3 Cross(V3 a, V3 b) => new V3(
                a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);
            public double Len => Math.Sqrt(X * X + Y * Y + Z * Z);
            public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
        }

        public sealed class ParsedMesh
        {
            public int VertexCount;
            public int TriangleCount;
            public int UVCount;
            public int NormalCount;
            public int GroupCount;
            public int ColorCount;
            public bool AllFinite = true;
            public bool ValidIndices = true;
            public int BoundaryEdges;
            public int NonManifoldEdges;
            public int InconsistentEdges;
            public double SignedVolume;
            public double TotalArea;
            public V3 MinBounds;
            public V3 MaxBounds;
            public ulong GeometryHash;
        }

        public sealed class CliRunResult
        {
            public int ExitCode;
            public string Stdout = "";
            public string Stderr = "";
            public bool TimedOut;
            public double ElapsedSeconds;
            public bool ValidJson;
            public string JsonError = "";
            public string Status = "";
            public string Code = "";
            public string ErrorMessage = "";
            public List<string> Warnings = new List<string>();
            public bool HasWarningsField;
            public JsonElement RootJson;
            public JsonDocument OwnedDoc;

            public void DisposeDoc() => OwnedDoc?.Dispose();
        }

        // =========================================================================
        // Real child-process g3cli runner ("as a user would use it")
        // =========================================================================
        public static CliRunResult RunCliProcess(string[] args, int timeoutMs = 30000, string workingDirectory = null)
        {
            string dll = typeof(g3cli.Program).Assembly.Location;
            string dotnet = Environment.GetEnvironmentVariable("DOTNET_HOST_PATH");
            if (string.IsNullOrEmpty(dotnet) || !File.Exists(dotnet))
                dotnet = "dotnet";

            var psi = new ProcessStartInfo(dotnet)
            {
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                UseShellExecute = false,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            if (!string.IsNullOrEmpty(workingDirectory))
                psi.WorkingDirectory = workingDirectory;
            psi.ArgumentList.Add(dll);
            foreach (string a in args) psi.ArgumentList.Add(a);

            var sw = Stopwatch.StartNew();
            using var proc = Process.Start(psi);
            var stdoutTask = proc.StandardOutput.ReadToEndAsync();
            var stderrTask = proc.StandardError.ReadToEndAsync();
            bool exited = proc.WaitForExit(timeoutMs);
            if (!exited)
            {
                try { proc.Kill(true); } catch { }
                return new CliRunResult
                {
                    ExitCode = -1,
                    TimedOut = true,
                    ElapsedSeconds = sw.Elapsed.TotalSeconds
                };
            }
            string stdout = stdoutTask.GetAwaiter().GetResult();
            string stderr = stderrTask.GetAwaiter().GetResult();
            sw.Stop();
            return ParseCliOutput(proc.ExitCode, stdout, stderr, sw.Elapsed.TotalSeconds);
        }

        /// <summary>
        /// In-process invocation using the exact same Cli.Run entrypoint (fast for high-volume option sweeps;
        /// real child-process RunCliProcess is used for verification and every confirmed RED test).
        /// </summary>
        public static CliRunResult RunCliFast(string[] args)
        {
            var sw = Stopwatch.StartNew();
            using var swOut = new StringWriter();
            TextWriter origOut = Console.Out;
            using var swErr = new StringWriter();
            Console.SetOut(swErr);
            int exit;
            try
            {
                exit = Cli.Run(args, swOut, TextReader.Null);
            }
            finally
            {
                Console.SetOut(origOut);
            }
            sw.Stop();
            return ParseCliOutput(exit, swOut.ToString(), swErr.ToString(), sw.Elapsed.TotalSeconds);
        }

        static CliRunResult ParseCliOutput(int exitCode, string stdout, string stderr, double elapsedSec)
        {
            var res = new CliRunResult
            {
                ExitCode = exitCode,
                Stdout = stdout ?? "",
                Stderr = stderr ?? "",
                ElapsedSeconds = elapsedSec
            };
            string trimmed = res.Stdout.Trim();
            if (string.IsNullOrEmpty(trimmed))
            {
                res.ValidJson = false;
                res.JsonError = "empty stdout";
                return res;
            }
            try
            {
                res.OwnedDoc = JsonDocument.Parse(trimmed);
                res.RootJson = res.OwnedDoc.RootElement;
                res.ValidJson = true;
                if (res.RootJson.ValueKind == JsonValueKind.Object)
                {
                    if (res.RootJson.TryGetProperty("status", out var sProp) && sProp.ValueKind == JsonValueKind.String)
                        res.Status = sProp.GetString() ?? "";
                    if (res.RootJson.TryGetProperty("code", out var cProp) && cProp.ValueKind == JsonValueKind.String)
                        res.Code = cProp.GetString() ?? "";
                    if (res.RootJson.TryGetProperty("error", out var eProp) && eProp.ValueKind == JsonValueKind.String)
                        res.ErrorMessage = eProp.GetString() ?? "";
                    if (res.RootJson.TryGetProperty("warnings", out var wProp) && wProp.ValueKind == JsonValueKind.Array)
                    {
                        res.HasWarningsField = true;
                        foreach (var item in wProp.EnumerateArray())
                            if (item.ValueKind == JsonValueKind.String)
                                res.Warnings.Add(item.GetString() ?? "");
                    }
                }
            }
            catch (Exception ex)
            {
                res.ValidJson = false;
                res.JsonError = ex.Message;
            }
            return res;
        }

        // =========================================================================
        // Independent Mesh Parsers (OBJ, STL binary/ASCII, OFF, PLY ASCII)
        // =========================================================================
        public static ParsedMesh ParseMeshFile(string path)
        {
            if (!File.Exists(path))
                throw new FileNotFoundException("Output file does not exist", path);
            string ext = System.IO.Path.GetExtension(path).ToLowerInvariant();
            return ext switch
            {
                ".obj" => ParseObj(path),
                ".stl" => ParseStl(path),
                ".off" => ParseOff(path),
                ".ply" => ParsePly(path),
                _ => throw new NotSupportedException($"Independent parser does not support extension '{ext}'")
            };
        }

        public static ParsedMesh ParseObj(string path)
        {
            var verts = new List<V3>();
            var tris = new List<(int, int, int)>();
            int uvCount = 0, normCount = 0;
            var groups = new HashSet<string>();

            foreach (string rawLine in File.ReadLines(path))
            {
                string line = rawLine.Trim();
                if (line.Length == 0 || line[0] == '#') continue;
                int hash = line.IndexOf('#');
                if (hash >= 0) line = line.Substring(0, hash).Trim();
                string[] tok = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (tok.Length == 0) continue;

                if (tok[0] == "v" && tok.Length >= 4)
                {
                    verts.Add(new V3(ParseD(tok[1]), ParseD(tok[2]), ParseD(tok[3])));
                }
                else if (tok[0] == "vt")
                {
                    uvCount++;
                }
                else if (tok[0] == "vn")
                {
                    normCount++;
                }
                else if (tok[0] == "g" && tok.Length >= 2)
                {
                    groups.Add(string.Join(" ", tok.Skip(1)));
                }
                else if (tok[0] == "f" && tok.Length >= 4)
                {
                    var idx = new int[tok.Length - 1];
                    for (int i = 1; i < tok.Length; ++i)
                    {
                        string part = tok[i];
                        int slash = part.IndexOf('/');
                        string vStr = slash >= 0 ? part.Substring(0, slash) : part;
                        int vi = int.Parse(vStr, CultureInfo.InvariantCulture);
                        idx[i - 1] = vi < 0 ? verts.Count + vi : vi - 1;
                    }
                    for (int k = 1; k + 1 < idx.Length; ++k)
                        tris.Add((idx[0], idx[k], idx[k + 1]));
                }
            }
            var pm = Evaluate(verts, tris);
            pm.UVCount = uvCount;
            pm.NormalCount = normCount;
            pm.GroupCount = groups.Count;
            return pm;
        }

        public static ParsedMesh ParseStl(string path)
        {
            byte[] bytes = File.ReadAllBytes(path);
            bool isBinary = false;
            if (bytes.Length >= 84)
            {
                uint count = BitConverter.ToUInt32(bytes, 80);
                long expected = 84L + 50L * count;
                if (expected == bytes.Length)
                    isBinary = true;
            }
            var verts = new List<V3>();
            var vertMap = new Dictionary<(long, long, long), int>();
            var tris = new List<(int, int, int)>();

            int AddV(double x, double y, double z)
            {
                var key = (BitConverter.DoubleToInt64Bits(x), BitConverter.DoubleToInt64Bits(y), BitConverter.DoubleToInt64Bits(z));
                if (vertMap.TryGetValue(key, out int id)) return id;
                id = verts.Count;
                verts.Add(new V3(x, y, z));
                vertMap[key] = id;
                return id;
            }

            if (isBinary)
            {
                uint count = BitConverter.ToUInt32(bytes, 80);
                int off = 84;
                for (uint i = 0; i < count; ++i)
                {
                    // skip 12-byte normal
                    int a = AddV(BitConverter.ToSingle(bytes, off + 12), BitConverter.ToSingle(bytes, off + 16), BitConverter.ToSingle(bytes, off + 20));
                    int b = AddV(BitConverter.ToSingle(bytes, off + 24), BitConverter.ToSingle(bytes, off + 28), BitConverter.ToSingle(bytes, off + 32));
                    int c = AddV(BitConverter.ToSingle(bytes, off + 36), BitConverter.ToSingle(bytes, off + 40), BitConverter.ToSingle(bytes, off + 44));
                    tris.Add((a, b, c));
                    off += 50;
                }
            }
            else
            {
                var cur = new List<int>(3);
                foreach (string rawLine in File.ReadLines(path))
                {
                    string line = rawLine.Trim();
                    if (line.StartsWith("vertex ", StringComparison.OrdinalIgnoreCase))
                    {
                        string[] tok = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                        if (tok.Length >= 4)
                            cur.Add(AddV(ParseD(tok[1]), ParseD(tok[2]), ParseD(tok[3])));
                        if (cur.Count == 3)
                        {
                            tris.Add((cur[0], cur[1], cur[2]));
                            cur.Clear();
                        }
                    }
                }
            }
            return Evaluate(verts, tris);
        }

        public static ParsedMesh ParseOff(string path)
        {
            var lines = File.ReadLines(path)
                .Select(l => { int h = l.IndexOf('#'); return (h >= 0 ? l.Substring(0, h) : l).Trim(); })
                .Where(l => l.Length > 0)
                .ToList();
            int pos = 0;
            if (lines.Count == 0) return Evaluate(new List<V3>(), new List<(int, int, int)>());
            string first = lines[0];
            string[] countsTok;
            if (first.StartsWith("OFF", StringComparison.Ordinal) || first.StartsWith("COFF", StringComparison.Ordinal) || first.StartsWith("NOFF", StringComparison.Ordinal))
            {
                string rest = first.Length > 3 && first.StartsWith("OFF", StringComparison.Ordinal) ? first.Substring(3).Trim() : "";
                if (rest.Length > 0) { countsTok = rest.Split((char[])null, StringSplitOptions.RemoveEmptyEntries); pos = 1; }
                else { countsTok = lines[1].Split((char[])null, StringSplitOptions.RemoveEmptyEntries); pos = 2; }
            }
            else
            {
                countsTok = lines[0].Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                pos = 1;
            }
            int nv = int.Parse(countsTok[0], CultureInfo.InvariantCulture);
            int nf = int.Parse(countsTok[1], CultureInfo.InvariantCulture);
            var verts = new List<V3>(nv);
            for (int i = 0; i < nv && pos < lines.Count; ++i, ++pos)
            {
                string[] tok = lines[pos].Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                verts.Add(new V3(ParseD(tok[0]), ParseD(tok[1]), ParseD(tok[2])));
            }
            var tris = new List<(int, int, int)>(nf);
            for (int i = 0; i < nf && pos < lines.Count; ++i, ++pos)
            {
                string[] tok = lines[pos].Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                int n = int.Parse(tok[0], CultureInfo.InvariantCulture);
                int v0 = int.Parse(tok[1], CultureInfo.InvariantCulture);
                for (int k = 1; k + 1 < n; ++k)
                    tris.Add((v0, int.Parse(tok[1 + k], CultureInfo.InvariantCulture), int.Parse(tok[2 + k], CultureInfo.InvariantCulture)));
            }
            return Evaluate(verts, tris);
        }

        public static ParsedMesh ParsePly(string path)
        {
            byte[] raw = File.ReadAllBytes(path);
            string marker = "end_header";
            int headerEnd = -1;
            string headerText = "";
            for (int i = 0; i < Math.Min(raw.Length, 8192); ++i)
            {
                if (raw[i] == (byte)'\n')
                {
                    string h = Encoding.ASCII.GetString(raw, 0, i + 1);
                    if (h.Contains(marker, StringComparison.Ordinal))
                    {
                        headerEnd = i + 1;
                        headerText = h;
                        break;
                    }
                }
            }
            if (headerEnd < 0) return Evaluate(new List<V3>(), new List<(int, int, int)>());
            bool isAscii = headerText.Contains("format ascii", StringComparison.Ordinal);
            bool isLittleEndian = headerText.Contains("format binary_little_endian", StringComparison.Ordinal);

            int nv = 0, nf = 0;
            string curElem = "";
            var vProps = new List<(string type, string name)>();
            int xIdx = -1, yIdx = -1, zIdx = -1;
            bool hasColor = false, hasNormal = false, hasUV = false;
            string faceCountType = "uchar", faceIdxType = "int";

            foreach (string rawLine in headerText.Split('\n'))
            {
                string l = rawLine.Trim();
                string[] tok = l.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (tok.Length == 0) continue;
                if (tok[0] == "element" && tok.Length >= 3)
                {
                    curElem = tok[1];
                    if (curElem == "vertex") nv = int.Parse(tok[2], CultureInfo.InvariantCulture);
                    else if (curElem == "face") nf = int.Parse(tok[2], CultureInfo.InvariantCulture);
                }
                else if (tok[0] == "property" && curElem == "vertex" && tok.Length >= 3)
                {
                    string name = tok[2];
                    if (name == "x") xIdx = vProps.Count;
                    else if (name == "y") yIdx = vProps.Count;
                    else if (name == "z") zIdx = vProps.Count;
                    else if (name == "red" || name == "r") hasColor = true;
                    else if (name == "nx") hasNormal = true;
                    else if (name == "s" || name == "u" || name == "texture_u") hasUV = true;
                    vProps.Add((tok[1], name));
                }
                else if (tok[0] == "property" && curElem == "face" && tok.Length >= 5 && tok[1] == "list")
                {
                    faceCountType = tok[2];
                    faceIdxType = tok[3];
                }
            }

            var verts = new List<V3>(nv);
            var tris = new List<(int, int, int)>(nf);
            if (isAscii)
            {
                string body = Encoding.UTF8.GetString(raw, headerEnd, raw.Length - headerEnd);
                var bodyLines = body.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
                int idx = 0;
                for (int i = 0; i < nv && idx < bodyLines.Length; ++i, ++idx)
                {
                    string[] tok = bodyLines[idx].Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    verts.Add(new V3(ParseD(tok[xIdx]), ParseD(tok[yIdx]), ParseD(tok[zIdx])));
                }
                for (int i = 0; i < nf && idx < bodyLines.Length; ++i, ++idx)
                {
                    string[] tok = bodyLines[idx].Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    int n = int.Parse(tok[0], CultureInfo.InvariantCulture);
                    int v0 = int.Parse(tok[1], CultureInfo.InvariantCulture);
                    for (int k = 1; k + 1 < n; ++k)
                        tris.Add((v0, int.Parse(tok[1 + k], CultureInfo.InvariantCulture), int.Parse(tok[2 + k], CultureInfo.InvariantCulture)));
                }
            }
            else if (isLittleEndian)
            {
                int off = headerEnd;
                double ReadNum(string t)
                {
                    switch (t)
                    {
                        case "float": case "float32": { double v = BitConverter.ToSingle(raw, off); off += 4; return v; }
                        case "double": case "float64": { double v = BitConverter.ToDouble(raw, off); off += 8; return v; }
                        case "uchar": case "uint8": { double v = raw[off]; off += 1; return v; }
                        case "char": case "int8": { double v = (sbyte)raw[off]; off += 1; return v; }
                        case "ushort": case "uint16": { double v = BitConverter.ToUInt16(raw, off); off += 2; return v; }
                        case "short": case "int16": { double v = BitConverter.ToInt16(raw, off); off += 2; return v; }
                        case "uint": case "uint32": { double v = BitConverter.ToUInt32(raw, off); off += 4; return v; }
                        case "int": case "int32": { double v = BitConverter.ToInt32(raw, off); off += 4; return v; }
                        default: throw new NotSupportedException($"PLY type {t}");
                    }
                }
                for (int i = 0; i < nv; ++i)
                {
                    double x = 0, y = 0, z = 0;
                    for (int p = 0; p < vProps.Count; ++p)
                    {
                        double val = ReadNum(vProps[p].type);
                        if (p == xIdx) x = val; else if (p == yIdx) y = val; else if (p == zIdx) z = val;
                    }
                    verts.Add(new V3(x, y, z));
                }
                for (int i = 0; i < nf; ++i)
                {
                    int n = (int)ReadNum(faceCountType);
                    int[] fv = new int[n];
                    for (int k = 0; k < n; ++k) fv[k] = (int)ReadNum(faceIdxType);
                    for (int k = 1; k + 1 < n; ++k) tris.Add((fv[0], fv[k], fv[k + 1]));
                }
            }
            var pm = Evaluate(verts, tris);
            if (hasColor) pm.ColorCount = nv;
            if (hasNormal) pm.NormalCount = nv;
            if (hasUV) pm.UVCount = nv;
            return pm;
        }

        public static ParsedMesh CaptureDMesh(DMesh3 mesh)
        {
            if (mesh == null) return new ParsedMesh();
            var verts = new List<V3>(mesh.VertexCount);
            var idMap = new Dictionary<int, int>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices())
            {
                Vector3d p = mesh.GetVertex(vid);
                idMap[vid] = verts.Count;
                verts.Add(new V3(p.x, p.y, p.z));
            }
            var tris = new List<(int, int, int)>(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                int a = idMap.TryGetValue(t.a, out int ia) ? ia : -1;
                int b = idMap.TryGetValue(t.b, out int ib) ? ib : -1;
                int c = idMap.TryGetValue(t.c, out int ic) ? ic : -1;
                tris.Add((a, b, c));
            }
            var pm = Evaluate(verts, tris);
            if (mesh.HasVertexUVs) pm.UVCount = mesh.VertexCount;
            if (mesh.HasVertexNormals) pm.NormalCount = mesh.VertexCount;
            if (mesh.HasVertexColors) pm.ColorCount = mesh.VertexCount;
            return pm;
        }

        static ParsedMesh Evaluate(List<V3> verts, List<(int A, int B, int C)> tris)
        {
            var pm = new ParsedMesh { VertexCount = verts.Count, TriangleCount = tris.Count };
            double mnX = double.PositiveInfinity, mnY = double.PositiveInfinity, mnZ = double.PositiveInfinity;
            double mxX = double.NegativeInfinity, mxY = double.NegativeInfinity, mxZ = double.NegativeInfinity;
            foreach (var v in verts)
            {
                if (!v.IsFinite) { pm.AllFinite = false; continue; }
                if (v.X < mnX) mnX = v.X; if (v.X > mxX) mxX = v.X;
                if (v.Y < mnY) mnY = v.Y; if (v.Y > mxY) mxY = v.Y;
                if (v.Z < mnZ) mnZ = v.Z; if (v.Z > mxZ) mxZ = v.Z;
            }
            pm.MinBounds = verts.Count > 0 ? new V3(mnX, mnY, mnZ) : new V3(0, 0, 0);
            pm.MaxBounds = verts.Count > 0 ? new V3(mxX, mxY, mxZ) : new V3(0, 0, 0);
            V3 center = (verts.Count > 0 && pm.AllFinite)
                ? new V3(0.5 * (mnX + mxX), 0.5 * (mnY + mxY), 0.5 * (mnZ + mxZ))
                : new V3(0, 0, 0);

            var dirEdges = new Dictionary<(int, int), int>(tris.Count * 3);
            var undirCount = new Dictionary<(int, int), int>(tris.Count * 2);
            double volSum = 0, areaSum = 0;

            void AddEdge(int u, int v)
            {
                dirEdges.TryGetValue((u, v), out int dc); dirEdges[(u, v)] = dc + 1;
                var key = u < v ? (u, v) : (v, u);
                undirCount.TryGetValue(key, out int uc); undirCount[key] = uc + 1;
            }

            foreach (var t in tris)
            {
                if (t.A < 0 || t.A >= verts.Count || t.B < 0 || t.B >= verts.Count || t.C < 0 || t.C >= verts.Count)
                {
                    pm.ValidIndices = false;
                    continue;
                }
                AddEdge(t.A, t.B); AddEdge(t.B, t.C); AddEdge(t.C, t.A);
                if (pm.AllFinite)
                {
                    V3 va = verts[t.A], vb = verts[t.B], vc = verts[t.C];
                    volSum += V3.Dot(va - center, V3.Cross(vb - center, vc - center));
                    areaSum += 0.5 * V3.Cross(vb - va, vc - va).Len;
                }
            }
            foreach (var kv in undirCount)
            {
                if (kv.Value == 1) pm.BoundaryEdges++;
                else if (kv.Value > 2) pm.NonManifoldEdges++;
                else
                {
                    dirEdges.TryGetValue((kv.Key.Item1, kv.Key.Item2), out int fwd);
                    dirEdges.TryGetValue((kv.Key.Item2, kv.Key.Item1), out int rev);
                    if (fwd != 1 || rev != 1) pm.InconsistentEdges++;
                }
            }
            pm.SignedVolume = volSum / 6.0;
            pm.TotalArea = areaSum;

            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)pm.VertexCount);
            Mix((ulong)pm.TriangleCount);
            Mix((ulong)pm.BoundaryEdges);
            Mix((ulong)pm.NonManifoldEdges);
            Mix((ulong)pm.InconsistentEdges);
            Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(pm.SignedVolume, 6)));
            Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(pm.TotalArea, 6)));
            Mix((ulong)pm.UVCount);
            Mix((ulong)pm.NormalCount);
            Mix((ulong)pm.GroupCount);
            pm.GeometryHash = h;
            return pm;
        }

        // =========================================================================
        // Independent Checkers (Exit Code, Output-vs-Library, Warnings, Options)
        // =========================================================================
        public static string CheckCliSuccess(CliRunResult res, string expectedOutputPath = null)
        {
            var errs = new List<string>();
            if (res.TimedOut) return "CLI timed out";
            if (!res.ValidJson) errs.Add($"invalid JSON on stdout: {res.JsonError}");
            if (res.ExitCode != 0) errs.Add($"expected exit 0, got {res.ExitCode} (code='{res.Code}', err='{res.ErrorMessage}')");
            if (res.ValidJson && res.Status != "" && res.Status != "ok") errs.Add($"exit 0 but status='{res.Status}'");
            if (expectedOutputPath != null && !File.Exists(expectedOutputPath))
                errs.Add($"exit 0 but output file missing: {System.IO.Path.GetFileName(expectedOutputPath)}");
            return string.Join("; ", errs);
        }

        public static string CheckCliFailure(CliRunResult res, int expectedExitCode, string expectedCode = null)
        {
            var errs = new List<string>();
            if (res.TimedOut) return "CLI timed out";
            if (!res.ValidJson) errs.Add($"invalid JSON on stdout: {res.JsonError}");
            if (res.ExitCode == 0) errs.Add($"expected failure exit {expectedExitCode}, got exit 0 (status='{res.Status}')");
            else if (expectedExitCode > 0 && res.ExitCode != expectedExitCode)
                errs.Add($"expected exit {expectedExitCode}, got {res.ExitCode} (code='{res.Code}')");
            if (expectedCode != null && !string.Equals(res.Code, expectedCode, StringComparison.Ordinal))
                errs.Add($"expected code '{expectedCode}', got '{res.Code}'");
            return string.Join("; ", errs);
        }

        public static string CompareOutputFileVsLibrary(
            string outputPath,
            DMesh3 libraryMesh,
            double relVolTol = 0.0005,
            double relAreaTol = 0.0005,
            int maxTriDiff = 0,
            bool checkClosedManifold = true)
        {
            if (!File.Exists(outputPath))
                return $"output file missing ({System.IO.Path.GetFileName(outputPath)})";
            ParsedMesh actual = ParseMeshFile(outputPath);
            ParsedMesh expected = CaptureDMesh(libraryMesh);
            return CompareParsedMeshes(actual, expected, relVolTol, relAreaTol, maxTriDiff, checkClosedManifold);
        }

        public static string CompareParsedMeshes(
            ParsedMesh actual,
            ParsedMesh expected,
            double relVolTol = 0.0005,
            double relAreaTol = 0.0005,
            int maxTriDiff = 0,
            bool checkClosedManifold = true)
        {
            var errs = new List<string>();
            if (!actual.AllFinite) errs.Add("output file has non-finite vertices");
            if (!actual.ValidIndices) errs.Add("output file has invalid triangle indices");
            if (Math.Abs(actual.TriangleCount - expected.TriangleCount) > maxTriDiff)
                errs.Add($"triangle count differs: cli={actual.TriangleCount} vs lib={expected.TriangleCount}");
            if (checkClosedManifold)
            {
                if (expected.BoundaryEdges == 0 && actual.BoundaryEdges > 0)
                    errs.Add($"expected closed mesh, cli output has {actual.BoundaryEdges} boundary edges");
                if (expected.NonManifoldEdges == 0 && actual.NonManifoldEdges > 0)
                    errs.Add($"expected manifold mesh, cli output has {actual.NonManifoldEdges} non-manifold edges");
            }
            double vDenom = Math.Max(Math.Abs(expected.SignedVolume), 1e-12);
            double relV = Math.Abs(actual.SignedVolume - expected.SignedVolume) / vDenom;
            if (relV > relVolTol)
                errs.Add($"volume differs by {100.0 * relV:F3}%: cli={actual.SignedVolume:G8} vs lib={expected.SignedVolume:G8}");
            double aDenom = Math.Max(Math.Abs(expected.TotalArea), 1e-12);
            double relA = Math.Abs(actual.TotalArea - expected.TotalArea) / aDenom;
            if (relA > relAreaTol)
                errs.Add($"area differs by {100.0 * relA:F3}%: cli={actual.TotalArea:G8} vs lib={expected.TotalArea:G8}");
            return string.Join("; ", errs);
        }

        public static string CheckWarningSurfaced(CliRunResult res, string requiredSubstring, string label)
        {
            if (res.Warnings.Any(w => w.Contains(requiredSubstring, StringComparison.OrdinalIgnoreCase)))
                return "";
            return $"library warning '{label}' (expected substring '{requiredSubstring}') missing from CLI warnings [{string.Join(" | ", res.Warnings)}]";
        }

        // =========================================================================
        // Independent Procedural Mesh Writers (ZERO geometry3Sharp I/O shared!)
        // =========================================================================
        public static void WriteObjIndependent(string path, DMesh3 mesh, bool writeUVs = false, bool writeNormals = false, bool writeGroups = false)
        {
            var sb = new StringBuilder();
            var idMap = new Dictionary<int, int>(mesh.VertexCount);
            int idx = 1;
            foreach (int vid in mesh.VertexIndices())
            {
                Vector3d p = mesh.GetVertex(vid);
                sb.AppendFormat(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R}\n", p.x, p.y, p.z);
                if (writeUVs)
                {
                    Vector2f uv = mesh.HasVertexUVs ? mesh.GetVertexUV(vid) : new Vector2f((float)(p.x * 0.5), (float)(p.y * 0.5));
                    sb.AppendFormat(CultureInfo.InvariantCulture, "vt {0:R} {1:R}\n", uv.x, uv.y);
                }
                if (writeNormals)
                {
                    Vector3f n = mesh.HasVertexNormals ? mesh.GetVertexNormal(vid) : Vector3f.AxisZ;
                    sb.AppendFormat(CultureInfo.InvariantCulture, "vn {0:R} {1:R} {2:R}\n", n.x, n.y, n.z);
                }
                idMap[vid] = idx++;
            }
            int lastGroup = int.MinValue;
            foreach (int tid in mesh.TriangleIndices())
            {
                if (writeGroups)
                {
                    int g = mesh.HasTriangleGroups ? mesh.GetTriangleGroup(tid) : (tid % 2) + 1;
                    if (g != lastGroup) { sb.AppendFormat(CultureInfo.InvariantCulture, "g grp_{0}\n", g); lastGroup = g; }
                }
                Index3i t = mesh.GetTriangle(tid);
                int a = idMap[t.a], b = idMap[t.b], c = idMap[t.c];
                if (writeUVs && writeNormals)
                    sb.AppendFormat(CultureInfo.InvariantCulture, "f {0}/{0}/{0} {1}/{1}/{1} {2}/{2}/{2}\n", a, b, c);
                else if (writeUVs)
                    sb.AppendFormat(CultureInfo.InvariantCulture, "f {0}/{0} {1}/{1} {2}/{2}\n", a, b, c);
                else if (writeNormals)
                    sb.AppendFormat(CultureInfo.InvariantCulture, "f {0}//{0} {1}//{1} {2}//{2}\n", a, b, c);
                else
                    sb.AppendFormat(CultureInfo.InvariantCulture, "f {0} {1} {2}\n", a, b, c);
            }
            File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
        }

        // Procedural clean everyday meshes
        public static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int n = 3)
        {
            var m = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int V(int ix, int iy, int iz)
            {
                if (vmap.TryGetValue((ix, iy, iz), out int id)) return id;
                id = m.AppendVertex(new Vector3d(
                    x0 + (x1 - x0) * ix / n,
                    y0 + (y1 - y0) * iy / n,
                    z0 + (z1 - z0) * iz / n));
                vmap[(ix, iy, iz)] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                {
                    Quad(V(0, i, j), V(0, i, j + 1), V(0, i + 1, j + 1), V(0, i + 1, j));
                    Quad(V(n, i, j), V(n, i + 1, j), V(n, i + 1, j + 1), V(n, i, j + 1));
                    Quad(V(i, 0, j), V(i + 1, 0, j), V(i + 1, 0, j + 1), V(i, 0, j + 1));
                    Quad(V(i, n, j), V(i, n, j + 1), V(i + 1, n, j + 1), V(i + 1, n, j));
                    Quad(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                    Quad(V(i, j, n), V(i + 1, j, n), V(i + 1, j + 1, n), V(i, j + 1, n));
                }
            return m;
        }

        public static DMesh3 MakeLShape(double s = 1.0, int n = 2)
        {
            int nx = 2 * n, ny = 2 * n, nz = n;
            bool[,,] occ = new bool[nx, ny, nz];
            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                        occ[ix, iy, iz] = (ix < n || iy < n);
            var m = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int V(int ix, int iy, int iz)
            {
                if (vmap.TryGetValue((ix, iy, iz), out int id)) return id;
                id = m.AppendVertex(new Vector3d(ix * s / n, iy * s / n, iz * s / n));
                vmap[(ix, iy, iz)] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            bool In(int ix, int iy, int iz) => ix >= 0 && ix < nx && iy >= 0 && iy < ny && iz >= 0 && iz < nz && occ[ix, iy, iz];
            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                    {
                        if (!occ[ix, iy, iz]) continue;
                        if (!In(ix - 1, iy, iz)) Quad(V(ix, iy, iz), V(ix, iy, iz + 1), V(ix, iy + 1, iz + 1), V(ix, iy + 1, iz));
                        if (!In(ix + 1, iy, iz)) Quad(V(ix + 1, iy, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy, iz + 1));
                        if (!In(ix, iy - 1, iz)) Quad(V(ix, iy, iz), V(ix + 1, iy, iz), V(ix + 1, iy, iz + 1), V(ix, iy, iz + 1));
                        if (!In(ix, iy + 1, iz)) Quad(V(ix, iy + 1, iz), V(ix, iy + 1, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy + 1, iz));
                        if (!In(ix, iy, iz - 1)) Quad(V(ix, iy, iz), V(ix, iy + 1, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy, iz));
                        if (!In(ix, iy, iz + 1)) Quad(V(ix, iy, iz + 1), V(ix + 1, iy, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix, iy + 1, iz + 1));
                    }
            return m;
        }

        public static DMesh3 MakeBoxWithHole(double s = 2.0, int n = 3)
        {
            var m = MakeBox(0, 0, 0, s, s, s, n);
            var toDel = new List<int>();
            foreach (int tid in m.TriangleIndices())
            {
                Index3i t = m.GetTriangle(tid);
                Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                if (c.z > s - 1e-6 && c.x > s / n && c.x < 2 * s / n && c.y > s / n && c.y < 2 * s / n)
                    toDel.Add(tid);
            }
            foreach (int tid in toDel) m.RemoveTriangle(tid, false, false);
            return new DMesh3(m, true);
        }

        public static DMesh3 MakeTiltedBox(double size = 2.0, int n = 2)
        {
            var m = MakeBox(-size / 2, -size / 2, -size / 2, size / 2, size / 2, size / 2, n);
            var rot = Quaterniond.AxisAngleD(new Vector3d(1, 0.7, 0.3).Normalized, 33.0);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid));
            return m;
        }

        static double ParseD(string s) => double.Parse(s, CultureInfo.InvariantCulture);
    }
}
