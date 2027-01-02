using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using g3;

static partial class Program
{
    static string[] FetchWeb(string dir, int first, int count)
    {
        string root = Environment.CurrentDirectory;
        while (root != null && !File.Exists(Path.Combine(root, "demos", "PrintPrep", "data", "web_random_order.csv"))) root = Path.GetDirectoryName(root);
        if (root == null) throw new Exception("model list not found");
        var list = File.ReadAllLines(Path.Combine(root, "demos", "PrintPrep", "data", "web_random_order.csv")).Skip(1 + first);
        using var http = new HttpClient { Timeout = TimeSpan.FromSeconds(60) };
        http.DefaultRequestHeaders.UserAgent.ParseAdd("real-sample/1.0");
        var got = new List<string>();
        int seen = 0, textureless = 0, failed = 0, large = 0;
        var clock = Stopwatch.StartNew();
        foreach (string line in list) {
            if (got.Count >= count || clock.Elapsed.TotalMinutes > 8) break;
            var s = line.Split(',');
            if (s.Length < 3 || !s[2].StartsWith("web") || !s[1].EndsWith(".glb")) continue;
            seen++;
            try {
                using var resp = http.GetAsync("https://huggingface.co/datasets/allenai/objaverse/resolve/main/" + s[1], HttpCompletionOption.ResponseHeadersRead).Result;
                resp.EnsureSuccessStatusCode();
                if (resp.Content.Headers.ContentLength > 20_000_000) { large++; continue; }
                byte[] bytes = resp.Content.ReadAsByteArrayAsync().Result;
                Glb g;
                try { g = new Glb(bytes); } catch (Exception) { failed++; continue; }
                if (!g.HasTexture) { textureless++; continue; }
                string path = Path.Combine(dir, s[0].Substring(0, 8) + ".glb");
                File.WriteAllBytes(path, bytes);
                got.Add(path);
            } catch (Exception) { failed++; }
        }
        Console.WriteLine($"web models: {got.Count} textured of {seen} from row {first} ({textureless} without texture, {large} over 20 MB, {failed} not fetched or not parsed)");
        return got.ToArray();
    }

    /// <summary>A small glb reader of its own (the judge of GLTFReader and GLTFWriter).</summary>
    sealed class Glb
    {
        readonly JsonElement root;
        readonly byte[] bin;
        public Glb(byte[] b)
        {
            if (b.Length < 20 || BitConverter.ToUInt32(b, 0) != 0x46546C67) throw new Exception("not a glb");
            int jl = BitConverter.ToInt32(b, 12);
            root = JsonDocument.Parse(Encoding.UTF8.GetString(b, 20, jl)).RootElement.Clone();
            int at = 20 + jl;
            bin = at + 8 <= b.Length ? b.AsSpan(at + 8, BitConverter.ToInt32(b, at)).ToArray() : Array.Empty<byte>();
        }
        public static Glb Load(string path) => new Glb(File.ReadAllBytes(path));

        public bool HasTexture => A(root, "images").Any();
        static IEnumerable<JsonElement> A(JsonElement e, string name) => e.ValueKind == JsonValueKind.Object && e.TryGetProperty(name, out var v) ? v.EnumerateArray().ToList() : new List<JsonElement>();
        static JsonElement? P(JsonElement e, string name) => e.ValueKind == JsonValueKind.Object && e.TryGetProperty(name, out var v) ? v : (JsonElement?)null;
        static int I(JsonElement e, string name, int def) => P(e, name) is JsonElement v ? v.GetInt32() : def;
        static double D(JsonElement? e, string name, double def) => e is JsonElement o && P(o, name) is JsonElement v ? v.GetDouble() : def;

        public IEnumerable<string> ExtensionsUsed => A(root, "extensionsUsed").Select(x => x.GetString());

        double[] Read(int accessor, int width)
        {
            var a = A(root, "accessors").ElementAt(accessor);
            int count = a.GetProperty("count").GetInt32(), type = a.GetProperty("componentType").GetInt32();
            bool norm = P(a, "normalized") is JsonElement nz && nz.GetBoolean();
            if (P(a, "sparse") != null || P(a, "bufferView") == null) throw new NotSupportedException("sparse accessor");
            var view = A(root, "bufferViews").ElementAt(a.GetProperty("bufferView").GetInt32());
            int size = type == 5126 || type == 5125 ? 4 : type == 5123 || type == 5122 ? 2 : 1;
            int stride = I(view, "byteStride", size * width), off = I(view, "byteOffset", 0) + I(a, "byteOffset", 0);
            var r = new double[count * width];
            for (int i = 0; i < count; i++)
                for (int k = 0; k < width; k++) {
                    int p = off + i * stride + k * size;
                    r[i * width + k] = type switch {
                        5126 => BitConverter.ToSingle(bin, p),
                        5125 => BitConverter.ToUInt32(bin, p),
                        5123 => BitConverter.ToUInt16(bin, p) / (norm ? 65535.0 : 1),
                        5121 => bin[p] / (norm ? 255.0 : 1),
                        5122 => norm ? Math.Max(BitConverter.ToInt16(bin, p) / 32767.0, -1) : BitConverter.ToInt16(bin, p),
                        5120 => norm ? Math.Max((sbyte)bin[p] / 127.0, -1) : (sbyte)bin[p],
                        _ => throw new NotSupportedException("component type"),
                    };
                }
            return r;
        }

        public sealed class Prim
        {
            public int[] Idx;
            public double[] Pos, Nrm, Uv, Tan;
            public int Material;
        }

        /// <summary>Triangle primitives, once for each mesh (node transforms left out).</summary>
        public List<Prim> Primitives()
        {
            var r = new List<Prim>();
            foreach (var mesh in A(root, "meshes"))
                foreach (var p in A(mesh, "primitives")) {
                    if (I(p, "mode", 4) != 4) continue;
                    var at = p.GetProperty("attributes");
                    var x = new Prim { Pos = Read(at.GetProperty("POSITION").GetInt32(), 3), Material = I(p, "material", -1) };
                    if (I(at, "NORMAL", -1) >= 0) x.Nrm = Read(I(at, "NORMAL", -1), 3);
                    if (I(at, "TEXCOORD_0", -1) >= 0) x.Uv = Read(I(at, "TEXCOORD_0", -1), 2);
                    if (I(at, "TANGENT", -1) >= 0) x.Tan = Read(I(at, "TANGENT", -1), 4);
                    x.Idx = I(p, "indices", -1) >= 0 ? Read(I(p, "indices", -1), 1).Select(d => (int)d).ToArray() : Enumerable.Range(0, x.Pos.Length / 3).ToArray();
                    r.Add(x);
                }
            return r;
        }

        /// <summary>Everything a material says that changes the picture, as one string with images by hash.</summary>
        public string Signature(int material)
        {
            if (material < 0) return "default";
            var m = A(root, "materials").ElementAt(material);
            var pbr = P(m, "pbrMetallicRoughness");
            string Vec(JsonElement? o, string name, string def) => o is JsonElement e && P(e, name) is JsonElement v ? string.Join(",", v.EnumerateArray().Select(x => x.GetDouble().ToString("0.####"))) : def;
            var s = new StringBuilder();
            s.Append("base ").Append(Vec(pbr, "baseColorFactor", "1,1,1,1")).Append("; metal ").Append(D(pbr, "metallicFactor", 1).ToString("0.####"))
             .Append("; rough ").Append(D(pbr, "roughnessFactor", 1).ToString("0.####")).Append("; emissive ").Append(Vec(m, "emissiveFactor", "0,0,0"))
             .Append("; alpha ").Append(P(m, "alphaMode")?.GetString() ?? "OPAQUE");
            if (P(m, "alphaMode")?.GetString() == "MASK") s.Append(' ').Append(D(m, "alphaCutoff", 0.5).ToString("0.####"));
            s.Append("; two-sided ").Append(P(m, "doubleSided")?.GetBoolean() ?? false);
            if (P(m, "extensions") is JsonElement extensions)
                foreach (var e in extensions.EnumerateObject().Select(e => e.Name).OrderBy(n => n, StringComparer.Ordinal)) s.Append("; ").Append(e);
            foreach (var (owner, slot, extra) in new[] { (pbr, "baseColorTexture", ""), (pbr, "metallicRoughnessTexture", ""), ((JsonElement?)m, "normalTexture", "scale"), ((JsonElement?)m, "occlusionTexture", "strength"), ((JsonElement?)m, "emissiveTexture", "") }) {
                if (owner is not JsonElement o || P(o, slot) is not JsonElement t) continue;
                var tex = A(root, "textures").ElementAt(t.GetProperty("index").GetInt32());
                s.Append("; ").Append(slot).Append(' ').Append(Image(I(tex, "source", -1)));
                if (I(t, "texCoord", 0) != 0) s.Append(" uvset ").Append(I(t, "texCoord", 0));
                if (P(t, "extensions") is JsonElement ext && P(ext, "KHR_texture_transform") != null) s.Append(" transformed");
                if (extra != "" && D(t, extra, 1) != 1) s.Append(' ').Append(extra).Append(' ').Append(D(t, extra, 1).ToString("0.###"));
                if (I(tex, "sampler", -1) >= 0) {
                    var sm = A(root, "samplers").ElementAt(I(tex, "sampler", -1));
                    if (I(sm, "wrapS", 10497) != 10497 || I(sm, "wrapT", 10497) != 10497) s.Append(" wrap ").Append(I(sm, "wrapS", 10497)).Append('/').Append(I(sm, "wrapT", 10497));
                }
            }
            return s.ToString();
        }

        string Image(int i)
        {
            if (i < 0) return "none";
            var im = A(root, "images").ElementAt(i);
            if (P(im, "bufferView") is JsonElement bv) {
                var view = A(root, "bufferViews").ElementAt(bv.GetInt32());
                return Convert.ToHexString(SHA256.HashData(bin.AsSpan(I(view, "byteOffset", 0), view.GetProperty("byteLength").GetInt32()))).Substring(0, 12);
            }
            return P(im, "uri")?.GetString() ?? "none";
        }

        /// <summary>Triangles with three different positions, per material signature.</summary>
        public Dictionary<string, int> TrianglesByMaterial()
        {
            var r = new Dictionary<string, int>();
            foreach (var p in Primitives()) {
                string s = Signature(p.Material);
                int n = 0;
                (double, double, double) Q(int i) => (p.Pos[3 * i], p.Pos[3 * i + 1], p.Pos[3 * i + 2]);
                for (int k = 0; k + 2 < p.Idx.Length; k += 3) {
                    var (a, b, c) = (Q(p.Idx[k]), Q(p.Idx[k + 1]), Q(p.Idx[k + 2]));
                    if (a != b && b != c && a != c) n++;
                }
                r[s] = r.GetValueOrDefault(s) + n;
            }
            return r;
        }

        /// <summary>The texture coordinates that the corners of each material's triangles use.</summary>
        public Dictionary<string, HashSet<(double, double)>> UvsByMaterial()
        {
            var r = new Dictionary<string, HashSet<(double, double)>>();
            foreach (var p in Primitives()) {
                if (p.Uv == null) continue;
                string s = Signature(p.Material);
                if (!r.TryGetValue(s, out var set)) r[s] = set = new HashSet<(double, double)>();
                (double, double, double) Q(int i) => (p.Pos[3 * i], p.Pos[3 * i + 1], p.Pos[3 * i + 2]);
                for (int k = 0; k + 2 < p.Idx.Length; k += 3) {
                    var (a, b, c) = (Q(p.Idx[k]), Q(p.Idx[k + 1]), Q(p.Idx[k + 2]));
                    if (a == b || b == c || a == c) continue;
                    for (int j = 0; j < 3; j++) set.Add((Math.Round(p.Uv[2 * p.Idx[k + j]], 4), Math.Round(p.Uv[2 * p.Idx[k + j] + 1], 4)));
                }
            }
            return r;
        }

        /// <summary>The same file with a material extension on every material (a planted loss).</summary>
        public static byte[] WithMaterialExtension(byte[] b)
        {
            int jl = BitConverter.ToInt32(b, 12);
            var json = System.Text.Json.Nodes.JsonNode.Parse(Encoding.UTF8.GetString(b, 20, jl));
            foreach (var m in json["materials"].AsArray())
                m["extensions"] = System.Text.Json.Nodes.JsonNode.Parse("{\"KHR_materials_emissive_strength\":{\"emissiveStrength\":3}}");
            var text = Encoding.UTF8.GetBytes(json.ToJsonString()).ToList();
            while (text.Count % 4 != 0) text.Add((byte)' ');
            var r = new MemoryStream();
            var w = new BinaryWriter(r);
            w.Write(0x46546C67); w.Write(2); w.Write(20 + text.Count + b.Length - 20 - jl);
            w.Write(text.Count); w.Write(0x4E4F534A); w.Write(text.ToArray()); w.Write(b, 20 + jl, b.Length - 20 - jl);
            return r.ToArray();
        }

        /// <summary>Meshes used by several nodes count once per node for a writer that applies the transforms.</summary>
        public bool Instanced => A(root, "nodes").Where(n => P(n, "mesh") != null).GroupBy(n => I(n, "mesh", -1)).Any(g => g.Count() > 1)
                                 || A(root, "nodes").Count(n => P(n, "mesh") != null) != A(root, "meshes").Count();
    }

    // ---------------- materials round trip

    static Verdict Materials(string path, int plant)
    {
        byte[] input = File.ReadAllBytes(path);
        if (plant == 3) input = Glb.WithMaterialExtension(input);
        var source = new Glb(input);
        var warnings = new List<string>();
        var builder = new DMesh3Builder();
        var reader = new GLTFReader { ReadMaterials = true };
        reader.warningEvent += (msg, _) => warnings.Add(msg);
        var sw = Stopwatch.StartNew();
        var rr = reader.Read(new MemoryStream(input), ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok) return Verdict.Refused(sw.ElapsedMilliseconds, "read: " + rr.code + " " + rr.message);
        var meshes = new List<WriteMesh>();
        for (int i = 0; i < builder.Meshes.Count; i++) {
            var w = new WriteMesh(builder.Meshes[i], "m" + i);
            int mat = builder.MaterialAssignment[i];
            if (mat >= 0) w.Materials = new List<GenericMaterial> { builder.Materials[mat] };
            if (plant == 1 && mat >= 0) w.Materials = null;
            if (plant == 2)
                foreach (int v in builder.Meshes[i].VertexIndices()) builder.Meshes[i].SetVertexUV(v, Vector2f.Zero);
            if (builder.Meshes[i].TriangleCount > 0) meshes.Add(w);
        }
        var options = WriteOptions.Defaults;
        options.bWriteMaterials = true;
        options.bPerVertexNormals = options.bPerVertexUVs = options.bPerVertexColors = true;
        var ms = new MemoryStream();
        var wr = new GLTFWriter().WriteGLB(ms, meshes, options);
        long time = sw.ElapsedMilliseconds;
        string warn = warnings.Count > 0 ? $"{warnings.Count} warnings, first: {warnings[0]}" : "";
        if (wr.code != IOCode.Ok) return Verdict.Refused(time, "write: " + wr.code + " " + wr.message);
        var written = new Glb(ms.ToArray());
        var a = source.TrianglesByMaterial();
        var b = written.TrianglesByMaterial();
        var lost = a.Keys.Except(b.Keys).ToList();
        var made = b.Keys.Except(a.Keys).ToList();
        string problem = null;
        if (lost.Count > 0 || made.Count > 0) {
            string first = lost.Count > 0 ? lost[0] : "(none)", other = made.Count > 0 ? made[0] : "(none)";
            var x = first.Split("; "); var y = other.Split("; ");
            problem = $"{lost.Count} of {a.Count} materials changed; was [{string.Join("; ", x.Except(y))}] is [{string.Join("; ", y.Except(x))}]";
        } else if (!source.Instanced && a.Sum(k => Math.Abs(k.Value - b[k.Key])) > 0.01 * a.Values.Sum())
            problem = "triangles moved between materials or were lost";
        if (problem == null && !source.Instanced) {
            var ua = source.UvsByMaterial();
            var ub = written.UvsByMaterial();
            foreach (var (key, set) in ua)
                if (!ub.TryGetValue(key, out var other) || !set.SetEquals(other)) { problem = $"texture coordinates of a material changed ({set.Count} distinct in, {(ub.TryGetValue(key, out var o) ? o.Count : 0)} out)"; break; }
        }
        if (problem == null) return Verdict.Right(time, $"{a.Count} materials" + (warn == "" ? "" : ", " + warn));
        return warn != "" ? Verdict.Refused(time, problem + "; warned: " + warn) : Verdict.Wrong(time, problem);
    }

    // ---------------- tangents

    static Verdict Tangents(Glb glb, int plant)
    {
        var prims = glb.Primitives().Where(p => p.Uv != null && p.Nrm != null).ToList();
        if (prims.Count == 0) return Verdict.Skip("no primitive with texture coordinates and normals");
        long ms = 0;
        int corners = 0, bad = 0, degenerate = 0, withRef = 0, agreeRef = 0, refDir = 0, refSign = 0, badFlipped = 0, total = 0;
        string worst = "";
        foreach (var p in prims) {
            if ((total += p.Idx.Length / 3) > 200_000) break;
            var mesh = new DMesh3(MeshComponents.None);
            var uvs = new List<Vector2d>();
            var nrm = new List<Vector3d>();
            var src = new List<int>();
            for (int k = 0; k + 2 < p.Idx.Length; k += 3) {
                Vector3d Q(int i) => new Vector3d(p.Pos[3 * i], p.Pos[3 * i + 1], p.Pos[3 * i + 2]);
                int a = p.Idx[k], b = p.Idx[k + 1], c = p.Idx[k + 2];
                int va = mesh.AppendVertex(Q(a)), vb = mesh.AppendVertex(Q(b)), vc = mesh.AppendVertex(Q(c));
                if (mesh.AppendTriangle(va, vb, vc) < 0) continue;
                foreach (int i in new[] { a, b, c }) {
                    src.Add(i);
                    uvs.Add(new Vector2d(p.Uv[2 * i], p.Uv[2 * i + 1]));
                    nrm.Add(new Vector3d(p.Nrm[3 * i], p.Nrm[3 * i + 1], p.Nrm[3 * i + 2]).Normalized);
                }
            }
            if (mesh.TriangleCount == 0) continue;
            var sw = Stopwatch.StartNew();
            var t = new MeshTangents(mesh) { UvOrigin = UvOrigin.TopLeft, CornerUVs = uvs.ToArray(), CornerNormals = nrm.ToArray() };
            bool ok = t.Compute();
            ms += sw.ElapsedMilliseconds;
            if (!ok) return Verdict.Refused(ms, t.Status + " " + t.Error);
            var got = t.CornerTangents.ToArray();
            if (plant == 1) for (int i = 0; i < got.Length; i++) got[i] = new Vector4f(got[i].x, got[i].y, got[i].z, -got[i].w);
            for (int tri = 0; tri < mesh.TriangleCount; tri++) {
                var v = mesh.GetTriangle(tri);
                Vector3d e1 = mesh.GetVertex(v.b) - mesh.GetVertex(v.a), e2 = mesh.GetVertex(v.c) - mesh.GetVertex(v.a);
                Vector2d d1 = uvs[3 * tri + 1] - uvs[3 * tri], d2 = uvs[3 * tri + 2] - uvs[3 * tri];
                double det = d1.x * d2.y - d2.x * d1.y;
                bool flat = Math.Abs(det) <= 1e-10 || e1.Cross(e2).Length <= 1e-12 * Math.Max(e1.LengthSquared, e2.LengthSquared);
                for (int k = 0; k < 3; k++) {
                    var g = got[3 * tri + k];
                    var tg = new Vector3d(g.x, g.y, g.z);
                    var n = nrm[3 * tri + k];
                    if (Math.Abs(tg.Length - 1) > 1e-3 || Math.Abs(tg.Dot(n)) > 1e-2 || Math.Abs(Math.Abs(g.w) - 1) > 1e-6 || double.IsNaN(tg.x))
                        return Verdict.Wrong(ms, $"a tangent is not a unit vector in the surface (length {tg.Length:g4}, along normal {tg.Dot(n):g3}, sign {g.w})");
                    if (flat) { degenerate++; continue; }
                    // direction of growing u on the surface; texture "up" is falling v (origin top left)
                    Vector3d du = (e1 * d2.y - e2 * d1.y) / det, dv = (e2 * d1.x - e1 * d2.x) / det;
                    Vector3d pu = du - n * du.Dot(n), up = -dv + n * dv.Dot(n);
                    if (pu.Length <= 1e-6 * du.Length) continue;
                    corners++;
                    double sign = n.Cross(pu).Dot(up) >= 0 ? 1 : -1;
                    if (pu.Dot(tg) <= 0 || sign != g.w) {
                        bad++; worst = pu.Dot(tg) <= 0 ? "points against growing u" : "handedness reversed";
                        if (e1.Cross(e2).Normalized.Dot(n) < 0) badFlipped++;
                    }
                    if (p.Tan != null) {
                        int i = src[3 * tri + k];
                        var r = new Vector3d(p.Tan[4 * i], p.Tan[4 * i + 1], p.Tan[4 * i + 2]);
                        if (r.Length > 0.5) { withRef++; if (r.Normalized.Dot(tg) > Math.Cos(10 * Math.PI / 180)) refDir++; if (Math.Sign(p.Tan[4 * i + 3]) == Math.Sign(g.w)) refSign++; if (r.Normalized.Dot(tg) > Math.Cos(10 * Math.PI / 180) && Math.Sign(p.Tan[4 * i + 3]) == Math.Sign(g.w)) agreeRef++; }
                    }
                }
            }
        }
        if (corners == 0) return Verdict.Skip("no corner with usable texture coordinates");
        string d = $"{corners} corners, {bad} against the texture direction, {degenerate} on degenerate triangles" + (withRef > 0 ? $", {100.0 * agreeRef / withRef:f1} % within 10 degrees of the file's tangents (direction {100.0 * refDir / withRef:f1} %, sign {100.0 * refSign / withRef:f1} %)" : "");
        if (bad > 0) d += $", of the corners against it {badFlipped} have a normal pointing away from the face";
        // vertex averaging can turn a few corners; more than 1 in 100 is a visible fault
        return bad > 0.01 * corners ? Verdict.Wrong(ms, d + " (" + worst + ")") : Verdict.Right(ms, d);
    }
}
