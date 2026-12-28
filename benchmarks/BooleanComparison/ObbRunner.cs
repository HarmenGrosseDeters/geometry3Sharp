// Runner for the Open Boolean Benchmark protocol (https://github.com/Open-Boolean-Benchmark/boolean-benchmark-runners,
// docs/Runner IO Contract.md): reads request.json, runs the SSA operation lists of all runs with
// ExactMeshBoolean, writes result.json (flushed every 10 s through a temporary file and a rename).
//   obb --request <request.json> --result <result.json> [--write-last-only] [--nary]
// --nary runs a request that is a plain union chain (every operation is a load or the union of the operation before, or the first load, with a
// load) as ONE n-ary ExactMeshBoolean union of all loaded meshes (one arrangement; compare.py method ours_nary). The set is the same as the
// chain's; the time of the one pass is reported on the last operation, the earlier ones report 0 ms.
// --write-last-only writes only the result of the last operation of each run (the protocol writes all of them),
// for long sequences. Timings: io_ms = file to DMesh3 (StandardMeshReader, which builds the native mesh
// directly, so import_ms = 0); operation_ms = ExactMeshBoolean.Compute(), whose result is a DMesh3 already
// (export_ms = 0); the OBJ write is only in debug_total_ms.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using g3;

static class ObbRunner
{
    public static int Run(string[] args)
    {
        string request = null, result = null;
        bool lastOnly = false, nary = false;
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--request") request = args[++i];
            else if (args[i] == "--result") result = args[++i];
            else if (args[i] == "--write-last-only") lastOnly = true;
            else if (args[i] == "--nary") nary = true;
        }
        if (request == null || result == null) {
            Console.Error.WriteLine("usage: obb --request <request.json> --result <result.json> [--write-last-only] [--nary]");
            return 2;
        }
        JsonElement req = JsonDocument.Parse(File.ReadAllText(request)).RootElement;
        Warmup(nary);
        var runs = new List<Dictionary<string, object>>();
        var output = new Dictionary<string, object> {
            ["kind"] = req.GetProperty("kind").GetString(), ["version"] = req.GetProperty("version").GetInt32(),
            ["id"] = req.GetProperty("id").GetString(), ["runs"] = runs };
        bool allOk = true;
        var sinceFlush = Stopwatch.StartNew();
        foreach (JsonElement run in req.GetProperty("runs").EnumerateArray()) {
            var r = RunOne(run, lastOnly, nary, () => {
                if (sinceFlush.ElapsedMilliseconds > 10000) { Flush(output, result); sinceFlush.Restart(); }
            }, runs);
            allOk &= (string)r["status"] == "success";
        }
        Flush(output, result);
        return allOk ? 0 : 1;
    }

    // a request that is a plain union chain: loads and unions, each union of the operation before it (of the first load for the first union) with
    // a load, the last operation a union
    internal static bool IsUnionChain(JsonElement[] ops)
    {
        int loads = 0, current = -1;
        var used = new HashSet<int>();
        for (int i = 0; i < ops.Length; ++i) {
            if (ops[i].TryGetProperty("op", out JsonElement opName) == false)
                return false;
            string op = opName.GetString();
            if (op == "load-mesh") {
                ++loads;
            } else if (op == "boolean-union") {
                if (ops[i].TryGetProperty("args", out JsonElement args) == false || args.ValueKind != JsonValueKind.Array)
                    return false;
                int[] a = args.EnumerateArray().Where(x => x.ValueKind == JsonValueKind.Number && x.TryGetInt32(out _)).Select(x => x.GetInt32()).ToArray();
                if (a.Length != 2 || args.GetArrayLength() != 2 || a[0] < 0 || a[0] >= i || a[1] < 0 || a[1] >= i)
                    return false;
                if (ops[a[1]].GetProperty("op").GetString() != "load-mesh" || used.Add(a[1]) == false)
                    return false;
                if (current < 0) {
                    if (ops[a[0]].GetProperty("op").GetString() != "load-mesh" || used.Add(a[0]) == false)
                        return false;
                } else if (a[0] != current)
                    return false;   // not a chain: the first operand is not the previous union
                current = i;
            } else
                return false;
        }
        return current == ops.Length - 1 && loads >= 2 && used.Count == loads;   // every load is an operand of the chain
    }

    static Dictionary<string, object> RunNary(JsonElement[] ops, string outDir, Stopwatch sw, Dictionary<string, object> r, List<Dictionary<string, object>> results)
    {
        string status = "success";
        var meshes = new List<DMesh3>();
        for (int i = 0; i < ops.Length && status == "success"; ++i) {
            var o = new Dictionary<string, object>();
            results.Add(o);
            if (ops[i].GetProperty("op").GetString() == "load-mesh") {
                var t = Stopwatch.StartNew();
                DMesh3 m = StandardMeshReader.ReadMergedMesh(ops[i].GetProperty("path").GetString());
                o["io_ms"] = t.Elapsed.TotalMilliseconds;
                o["import_ms"] = 0.0;
                if (m == null) { status = "invalid_input"; o["error"] = "could not read the mesh"; }
                meshes.Add(m);
            } else {
                o["operation_ms"] = 0.0; o["export_ms"] = 0.0;
            }
            o["status"] = status;
        }
        if (status == "success") {
            var last = results[results.Count - 1];
            var t = Stopwatch.StartNew();
            var b = Program.Configure(new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true });
            bool ok = false;
            try { ok = b.Compute(); } catch (Exception ex) { status = "crash"; last["error"] = ex.GetType().Name + ": " + ex.Message; }
            last["operation_ms"] = t.Elapsed.TotalMilliseconds;
            if (ok) {
                if (string.IsNullOrEmpty(outDir) == false) {
                    string file = Path.Combine(outDir, $"op_{ops.Length - 1}.obj");
                    WriteOBJ(b.Result, file);
                    last["file"] = file;
                }
            } else if (status == "success") {
                status = b.Error != null && b.Error.Contains("input") ? "invalid_input" : "crash"; last["error"] = b.Error;
            }
            last["status"] = status;
        }
        r["status"] = status;
        r["duration_ms"] = sw.Elapsed.TotalMilliseconds;
        return r;
    }

    // the result of one run; it is added to runs before the operations execute, so that a flush during a long
    // run already contains the operations done so far
    static Dictionary<string, object> RunOne(JsonElement run, bool lastOnly, bool nary, Action flush, List<Dictionary<string, object>> runs)
    {
        var sw = Stopwatch.StartNew();
        string outDir = run.TryGetProperty("out_dir", out JsonElement od) ? od.GetString() : null;
        JsonElement[] ops = run.GetProperty("operations").EnumerateArray().ToArray();
        var results = new List<Dictionary<string, object>>();
        var r = new Dictionary<string, object> { ["case_id"] = run.GetProperty("case_id").GetString(), ["status"] = "crash", ["duration_ms"] = 0.0, ["ops"] = results };
        lock (runs) runs.Add(r);
        // free each slot after its last use: long sequences keep only the meshes that are still needed
        var lastUse = new int[ops.Length];
        for (int i = 0; i < ops.Length; ++i) {
            lastUse[i] = i;
            if (ops[i].TryGetProperty("args", out JsonElement a))
                foreach (JsonElement x in a.EnumerateArray())
                    lastUse[x.GetInt32()] = i;
        }
        var slots = new DMesh3[ops.Length];
        string status = "success";
        if (nary) {
            if (IsUnionChain(ops))
                return RunNary(ops, outDir, sw, r, results);
            r["status"] = "unsupported";
            results.Add(new Dictionary<string, object> { ["status"] = "unsupported", ["error"] = "--nary: the request is not a plain union chain of loaded meshes" });
            return r;
        }
        for (int i = 0; i < ops.Length && status == "success"; ++i) {
            var o = new Dictionary<string, object>();
            results.Add(o);
            var total = Stopwatch.StartNew();
            string op = ops[i].GetProperty("op").GetString();
            try {
                if (op == "load-mesh") {
                    var t = Stopwatch.StartNew();
                    DMesh3 m = StandardMeshReader.ReadMergedMesh(ops[i].GetProperty("path").GetString());
                    o["io_ms"] = t.Elapsed.TotalMilliseconds;
                    o["import_ms"] = 0.0;
                    if (m == null) { status = "invalid_input"; o["error"] = "could not read the mesh"; }
                    slots[i] = m;
                } else if (op.StartsWith("boolean-")) {
                    int[] a = ops[i].GetProperty("args").EnumerateArray().Select(x => x.GetInt32()).ToArray();
                    var kind = op == "boolean-union" ? ExactMeshBoolean.Operations.Union
                        : op == "boolean-intersection" ? ExactMeshBoolean.Operations.Intersection
                        : op == "boolean-difference" ? ExactMeshBoolean.Operations.Difference : (ExactMeshBoolean.Operations)(-1);
                    if ((int)kind < 0 || a.Length < 1 || a.Length > 2) {
                        status = "unsupported"; o["error"] = a.Length > 2 ? "variadic booleans are not supported" : "unknown operation " + op;
                    } else {
                        // one argument: the self-operation (regularization), with an empty second mesh
                        DMesh3 second = a.Length == 2 ? slots[a[1]] : (kind == ExactMeshBoolean.Operations.Difference ? slots[a[0]] : new DMesh3());
                        var t = Stopwatch.StartNew();
                        var b = Program.Configure(new ExactMeshBoolean(slots[a[0]], second, kind) { AllowOpenMeshes = true });
                        bool ok = b.Compute();
                        o["operation_ms"] = t.Elapsed.TotalMilliseconds;
                        o["export_ms"] = 0.0;
                        if (ok) slots[i] = b.Result;
                        else { status = b.Error != null && b.Error.Contains("input") ? "invalid_input" : "crash"; o["error"] = b.Error; }
                    }
                } else {
                    status = "unsupported"; o["error"] = "unknown operation " + op;
                }
            } catch (Exception ex) {
                status = "crash"; o["error"] = ex.GetType().Name + ": " + ex.Message;
            }
            if (status == "success" && string.IsNullOrEmpty(outDir) == false && (lastOnly == false || i == ops.Length - 1)) {
                string file = Path.Combine(outDir, $"op_{i}.obj");
                WriteOBJ(slots[i], file);
                o["file"] = file;
            }
            o["status"] = status;
            o["debug_total_ms"] = total.Elapsed.TotalMilliseconds;
            if (ops[i].TryGetProperty("args", out JsonElement used))
                foreach (JsonElement x in used.EnumerateArray())
                    if (lastUse[x.GetInt32()] == i) slots[x.GetInt32()] = null;
            flush();
        }
        r["status"] = status;
        r["duration_ms"] = sw.Elapsed.TotalMilliseconds;
        return r;
    }

    // a small problem first, so that the times do not include the JIT compilation
    static void Warmup(bool nary = false)
    {
        DMesh3 w1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 6 }.Generate().MakeDMesh();
        DMesh3 w2 = new DMesh3(w1);
        MeshTransforms.Translate(w2, new Vector3d(0.3, 0.2, 0.1));
        foreach (ExactMeshBoolean.Operations o in Enum.GetValues(typeof(ExactMeshBoolean.Operations)))
            Program.Configure(new ExactMeshBoolean(w1, w2, o) { AllowOpenMeshes = true }).Compute();
        if (nary) {   // (the n-ary entry of the one-pass union, so that its first use is not the JIT of the timed run)
            DMesh3 w3 = new DMesh3(w1);
            MeshTransforms.Translate(w3, new Vector3d(-0.2, 0.1, 0.25));
            Program.Configure(new ExactMeshBoolean(new List<DMesh3> { w1, w2, w3 }, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true }).Compute();
        }
    }

    static void Flush(Dictionary<string, object> output, string path)
    {
        string json;
        lock (output["runs"]) json = JsonSerializer.Serialize(output);
        File.WriteAllText(path + ".tmp", json);
        NetCompat.MoveOverwrite(path + ".tmp", path);
    }

    static void WriteOBJ(DMesh3 mesh, string path)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        var map = new Dictionary<int, int>();
        foreach (int vid in mesh.VertexIndices()) {
            map[vid] = map.Count + 1;
            Vector3d v = mesh.GetVertex(vid);
            sb.Append("v ").Append(v.x.ToString("R", ci)).Append(' ').Append(v.y.ToString("R", ci)).Append(' ').Append(v.z.ToString("R", ci)).Append('\n');
        }
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            sb.Append("f ").Append(map[t.a]).Append(' ').Append(map[t.b]).Append(' ').Append(map[t.c]).Append('\n');
        }
        File.WriteAllText(path, sb.ToString());
    }
}
