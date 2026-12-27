// End-to-end boolean on models as they are in the file (open, self-intersecting, inside-out, ...): import, repair, boolean. README.md.
//   EndToEndBoolean prepare <A> <B> <outdir> <pose> qx qy qz qw tx ty tz    reads both files (all their meshes), writes A.off / B.off as every path gets them
//   EndToEndBoolean read <A> <out.off>                                     the file as it is read, unscaled, for the import check
//   EndToEndBoolean run <outdir> <path>                                    path: exact | pipeline | pipeline_repair | repair; writes <path>_<op>.off and prints a json row
//   EndToEndBoolean check <mesh.off>...                                    one json line per mesh: every failed check of MeshRobustRepair
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static readonly ExactMeshBoolean.Operations[] Ops = { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference };

    static int Main(string[] a)
    {
        switch (a[0]) {
            case "prepare": return Prepare(a);
            case "run": return Run(a[1], a[2]);
            case "read":
                DMesh3 all = ReadAll(a[1], out int meshes);
                if (all != null) WriteOff(all, a[2]);
                Console.WriteLine(all == null ? "{\"meshes\":0}" : "{\"meshes\":" + meshes + ",\"tris\":" + all.TriangleCount + "}");
                return 0;
            case "repairone": return RepairOne(a[1], a[2]);
            case "compare": return Compare(a[1], a[2], a[3]);
            case "trace": return Trace(a[1], a[2]);
            case "check": foreach (string f in a.Skip(1)) Check(f); return 0;
        }
        return 2;
    }

    // one model alone (centred, the longest side 1), its components, and MeshRobustRepair in some settings with everything it reports: why a result is wrong
    static int Trace(string file, string dir)
    {
        DMesh3 m = ReadAll(file, out int meshes);
        AxisAlignedBox3d b = m.GetBounds();
        double s = 1.0 / b.MaxDim;
        foreach (int v in m.VertexIndices()) m.SetVertex(v, (m.GetVertex(v) - b.Center) * s);
        WriteOff(m, Path.Combine(dir, "in.off"));
        var parts = MeshConnectedComponents.Separate(m);
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["trace"] = "input", ["meshes"] = meshes, ["tris"] = m.TriangleCount, ["defects"] = MeshRobustRepair.NotCleanReasons(m),
            ["parts"] = parts.Select(c => new { t = c.TriangleCount, closed = c.IsClosed(), vol = Math.Round(MeshMeasurements.VolumeArea(c, c.TriangleIndices(), c.GetVertex).x, 5) }).Take(40) }));
        foreach (string name in new[] { "default", "raw_reference", "check_inside_out", "no_pass_through", "no_exact" }) {
            var r = new MeshRobustRepair(new DMesh3(m)) { MeasureResultVolumeIoU = true };
            if (name == "raw_reference") r.RawInputReference = true;
            if (name == "check_inside_out") r.CheckInsideOut = true;
            if (name == "no_pass_through") r.PassThroughCleanParts = false;
            if (name == "no_exact") r.ExactResolve = false;
            var o = new Dictionary<string, object> { ["trace"] = name, ["ok"] = r.Apply() };
            foreach (var p in typeof(MeshRobustRepair).GetProperties()) if (p.PropertyType.IsPrimitive || p.PropertyType == typeof(string) || p.PropertyType.IsEnum) o[p.Name] = "" + p.GetValue(r);
            foreach (var f in typeof(MeshRobustRepair).GetFields()) if (!f.IsStatic && (f.FieldType == typeof(string) || f.Name.Contains("IoU") || f.Name.StartsWith("Used"))) o[f.Name] = "" + f.GetValue(r);
            if (r.Mesh != null) {
                o["tris"] = r.Mesh.TriangleCount;
                o["vol"] = Math.Round(MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x, 5);
                WriteOff(r.Mesh, Path.Combine(dir, name + ".off"));
            }
            Console.WriteLine(JsonSerializer.Serialize(o));
        }
        return 0;
    }

    // every mesh of the file in one (StandardMeshReader.ReadMesh returns only the first: of a glb with 41 parts that is one part)
    static DMesh3 ReadAll(string file, out int meshes)
    {
        var builder = new DMesh3Builder();
        meshes = 0;
        if (StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder).code != IOCode.Ok) return null;
        meshes = builder.Meshes.Count;
        if (meshes == 1) return builder.Meshes[0];
        var all = new DMesh3();
        foreach (DMesh3 m in builder.Meshes) MeshEditor.Append(all, m);
        return all;
    }

    static double D(string s) { return double.Parse(s, System.Globalization.CultureInfo.InvariantCulture); }

    // both models centred, the longest side 1 (the protocol of BooleanComparison's thingi-pairs), then B is posed:
    //   random: rotated by q, moved by t
    //   flush:  no rotation, lowest points in one plane (two parts on one build plate), moved by t in x and y
    //   near:   as flush, then tilted by 1e-7 rad about x and y: nearly coplanar faces
    static int Prepare(string[] a)
    {
        string pose = a[4];
        var info = new Dictionary<string, object>();
        DMesh3[] m = new DMesh3[2];
        for (int i = 0; i < 2; ++i) {
            try { m[i] = ReadAll(a[1 + i], out int meshes); info["meshes_" + "AB"[i]] = meshes; } catch (Exception e) { info["read_error"] = e.GetType().Name; }
            if (m[i] == null || m[i].TriangleCount == 0) {
                info["read"] = i == 0 ? "A" : "B";
                Console.WriteLine(JsonSerializer.Serialize(info));
                return 0;
            }
            AxisAlignedBox3d b = m[i].GetBounds();
            double s = 1.0 / b.MaxDim;
            foreach (int v in m[i].VertexIndices()) m[i].SetVertex(v, (m[i].GetVertex(v) - b.Center) * s);
        }
        Vector3d t = new Vector3d(D(a[9]), D(a[10]), D(a[11]));
        if (pose == "random") {
            Quaterniond q = new Quaterniond(D(a[5]), D(a[6]), D(a[7]), D(a[8]));
            foreach (int v in m[1].VertexIndices()) m[1].SetVertex(v, q * m[1].GetVertex(v) + t);
        } else {
            double za = m[0].GetBounds().Min.z;
            double zb = m[1].GetBounds().Min.z;
            const double e = 1e-7;
            foreach (int v in m[1].VertexIndices()) {
                Vector3d p = m[1].GetVertex(v);
                p.z = p.z == zb ? za : p.z - zb + za;       // exactly coplanar: the lowest vertices get A's plane
                if (pose == "near") p.z += e * p.x + 0.5 * e * p.y;
                p.x += t.x; p.y += t.y;
                m[1].SetVertex(v, p);
            }
        }
        for (int i = 0; i < 2; ++i) {
            string n = i == 0 ? "A" : "B";
            WriteOff(m[i], Path.Combine(a[3], n + ".off"));
            info["tris_" + n] = m[i].TriangleCount;
            info["defects_" + n] = MeshRobustRepair.NotCleanReasons(m[i]);
        }
        Console.WriteLine(JsonSerializer.Serialize(info));
        return 0;
    }

    // (run branch only) the default repair of one file, as a row. Built against two versions of the library, so only fields that both have, the others by name
    static DMesh3 Sized(string file)
    {
        DMesh3 m = ReadAll(file, out int meshes); if (m == null) return null;
        double size = m.GetBounds().MaxDim; if (!(size > 0)) return null;
        MeshTransforms.Translate(m, -m.GetBounds().Center); MeshTransforms.Scale(m, 1 / size); return m;
    }
    static double? N(double x, int d) => double.IsNaN(x) || double.IsInfinity(x) ? null : Math.Round(x, d);
    static int RepairOne(string file, string to)
    {
        DMesh3 m = Sized(file); if (m == null) { Console.WriteLine("{\"none\":1}"); return 0; }
        double limit = double.Parse(Environment.GetEnvironmentVariable("REPAIR_S") ?? "120");
        var w = Stopwatch.StartNew(); var r = new MeshRobustRepair(new DMesh3(m)) { MeasureResultVolumeIoU = true, CancelF = () => w.Elapsed.TotalSeconds > limit };
        bool ok = r.Apply(); if (w.Elapsed.TotalSeconds > limit) { Console.WriteLine("{\"slow\":1}"); return 0; }
        // (planted, for the canary: one corner moved by the last bits)
        if (Environment.GetEnvironmentVariable("PLANT") == "1") { int v = r.Mesh.VertexIndices().First(); Vector3d p = r.Mesh.GetVertex(v); r.Mesh.SetVertex(v, new Vector3d(Math.BitIncrement(p.x), p.y, p.z)); }
        // (the set of triangles by their corners' bits, in any order)
        ulong hash = 0; foreach (int t in r.Mesh.TriangleIndices()) { Vector3d A = Vector3d.Zero, B = A, C = A; r.Mesh.GetTriVertices(t, ref A, ref B, ref C); ulong h = Bits(A) * 3 + Bits(B) * 3 + Bits(C) * 3 + (ulong)BitConverter.DoubleToInt64Bits((B - A).Cross(C - A).Dot(new Vector3d(1, 2.5, 7.25))) ; hash += Mix(h); }
        WriteOff(r.Mesh, to);
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["ok"] = ok, ["reason"] = r.ResultReason, ["losses"] = r.ResultLosses.ToString(), ["lost"] = N(r.LostSurfaceShare, 5), ["iou"] = N(r.ResultVolumeIoU, 5), ["path"] = r.ResultPath.ToString(),
            ["tris"] = r.Mesh.TriangleCount, ["hash"] = hash.ToString("x"), ["across"] = typeof(MeshRobustRepair).GetProperty("WallsAcrossBodies")?.GetValue(r), ["under"] = typeof(MeshRobustRepair).GetProperty("WallsUnderAHole")?.GetValue(r), ["ms"] = w.ElapsedMilliseconds }));
        return 0;
    }
    static ulong Mix(ulong x) { x ^= x >> 31; x *= 0x9E3779B97F4A7C15UL; x ^= x >> 29; x *= 0xBF58476D1CE4E5B9UL; return x ^ (x >> 32); }
    static ulong Bits(Vector3d v) => Mix((ulong)BitConverter.DoubleToInt64Bits(v.x) + Mix((ulong)BitConverter.DoubleToInt64Bits(v.y) + Mix((ulong)BitConverter.DoubleToInt64Bits(v.z))));

    // (run branch only) where two repairs of a file differ: at how many of 40,000 points of its box, and which of the two is as the file's own winding number there (above 1/2 = solid)
    static int Compare(string file, string a, string b)
    {
        DMesh3 m = Sized(file); DMesh3 A = ReadAll(a, out int na), B = ReadAll(b, out int nb);
        DMeshAABBTree3 tm = new DMeshAABBTree3(m, true), ta = A == null || A.TriangleCount == 0 ? null : new DMeshAABBTree3(A, true), tb = B == null || B.TriangleCount == 0 ? null : new DMeshAABBTree3(B, true);
        var box = m.GetBounds(); var rnd = new Random(7); int solid = 0, inA = 0, inB = 0, differ = 0, aRight = 0, bRight = 0, unclear = 0; double sum = 0;
        for (int i = 0; i < 40000; ++i) {
            var p = new Vector3d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height, box.Min.z + rnd.NextDouble() * box.Depth);
            bool ia = ta != null && ta.FastWindingNumber(p) > 0.5, ib = tb != null && tb.FastWindingNumber(p) > 0.5; if (ia) ++inA; if (ib) ++inB;
            double w = tm.FastWindingNumber(p); if (w > 0.5) ++solid;
            if (ia == ib) continue;
            ++differ; sum += w; if (Math.Abs(w - 0.5) < 0.2) ++unclear; else if ((w > 0.5) == ia) ++aRight; else ++bRight;
        }
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["solid"] = solid, ["in_new"] = inA, ["in_base"] = inB, ["differ"] = differ, ["new_as_file"] = aRight, ["base_as_file"] = bRight, ["unclear"] = unclear, ["mean_winding"] = N(differ > 0 ? sum / differ : 0, 3) }));
        return 0;
    }

    static int Run(string dir, string path)
    {
        // (the JIT of a cold process is part of the time of the first operation only: one small boolean first)
        var c1 = new TrivialBox3Generator().Generate().MakeDMesh();
        var c2 = new DMesh3(c1); MeshTransforms.Translate(c2, 0.3, 0.2, 0.1);
        new ExactMeshBoolean(c1, c2, ExactMeshBoolean.Operations.Union).Compute();

        DMesh3 A = StandardMeshReader.ReadMesh(Path.Combine(dir, "A.off")), B = StandardMeshReader.ReadMesh(Path.Combine(dir, "B.off"));
        var row = new Dictionary<string, object> { ["path"] = path };
        var sw = Stopwatch.StartNew();
        if (path == "repair" || path == "repair_raw") {
            DMesh3[] r = new DMesh3[2];
            for (int i = 0; i < 2; ++i) {
                var rep = new MeshRobustRepair(new DMesh3(i == 0 ? A : B)) { RawInputReference = path == "repair_raw", MeasureResultVolumeIoU = true };
                bool ok = false;
                try { ok = rep.Apply(); } catch (Exception e) { row["exception"] = e.GetType().Name; }
                row["repair_" + "AB"[i]] = ok ? rep.ResultPath.ToString() : "refused: " + rep.ResultReason;
                if (ok) r[i] = rep.Mesh;
                if (rep.ResultLosses != MeshRobustRepair.Losses.None) row["losses_" + "AB"[i]] = rep.ResultLosses.ToString();      // (what the repair says it lost)
                if (ok && !double.IsNaN(rep.ResultVolumeIoU)) row["iou_" + "AB"[i]] = Math.Round(rep.ResultVolumeIoU, 5);      // (what the repair itself could say about its result)
            }
            row["repair_ms"] = sw.ElapsedMilliseconds;
            if (r[0] == null || r[1] == null) {
                foreach (var op in Ops) row[op.ToString()] = new Dictionary<string, object> { ["status"] = "refused", ["why"] = "repair" };
                Console.WriteLine(JsonSerializer.Serialize(row));
                return 0;
            }
            A = r[0]; B = r[1];
            if (path == "repair") WriteOff(A, Path.Combine(dir, "A_repaired.off"));
            if (path == "repair") WriteOff(B, Path.Combine(dir, "B_repaired.off"));   // (for the path repair_manifold)
            sw.Restart();
        }
        foreach (var op in Ops) {
            var o = new Dictionary<string, object>();
            row[op.ToString()] = o;
            sw.Restart();
            DMesh3 result = null; bool ok = false; string status = "";
            try {
                if (path.StartsWith("pipeline")) {
                    var p = new SolidBooleanPipeline(A, B, op);
                    if (path == "pipeline_repair") {
                        p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                        p.Orientation = ExactMeshBoolean.OrientationModes.ByNesting;
                    }
                    ok = p.Compute(); result = p.Result; status = p.Status + " " + p.Report.ResultKind;
                    o["clean"] = p.Report.Clean || p.Report.OnlyContacts || p.Report.ResultKind == SolidBooleanResultKind.EmptyExact;
                } else {
                    var b = new ExactMeshBoolean(A, B, op);
                    ok = b.Compute(); result = b.Result; status = b.Status.ToString();
                    o["clean"] = b.RoundingClean;
                }
            } catch (Exception e) { status = "exception " + e.GetType().Name; ok = false; }
            o["ms"] = sw.ElapsedMilliseconds;
            o["status"] = ok ? "ok" : "refused";
            o["why"] = status;
            if (ok && result != null) WriteOff(result, Path.Combine(dir, path + "_" + op + ".off"));
        }
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    static void Check(string f)
    {
        var o = new Dictionary<string, object> { ["file"] = Path.GetFileNameWithoutExtension(f) };
        DMesh3 m = File.ReadLines(f).Skip(1).First().StartsWith("0 0") ? new DMesh3() : StandardMeshReader.ReadMesh(f);
        o["tris"] = m.TriangleCount;
        string d = m.TriangleCount == 0 ? "empty" : MeshRobustRepair.NotCleanReasons(m);
        o["defects"] = d;
        // a solid that touches itself along an edge or at a vertex counts as self-intersecting in NotCleanReasons; the triangles that cross beyond what they
        // share by position (the count of the pipeline's final check, internal) tell a touch from a crossing, for every tool alike
        if (d.Contains("self-intersections"))
            o["crossing"] = MeshRepairMetrics.SelfIntersectionsAtMost(m, 2000000) > 2000000 ? -1
                : ((HashSet<int>)typeof(SolidBooleanPipeline).GetMethod("CrossingTrianglesOfAll", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static)
                    .Invoke(null, new object[] { m })).Count;
        Console.WriteLine(JsonSerializer.Serialize(o));
    }

    // round-trip precision; every triangle with the vertex ids of the mesh (contacts keep their duplicated vertices)
    static void WriteOff(DMesh3 m, string f)
    {
        var c = System.Globalization.CultureInfo.InvariantCulture;
        using (var w = new StreamWriter(f)) {
            w.WriteLine("OFF");
            w.WriteLine(m.VertexCount + " " + m.TriangleCount + " 0");
            var id = new int[m.MaxVertexID]; int n = 0;
            foreach (int v in m.VertexIndices()) {
                id[v] = n++;
                Vector3d p = m.GetVertex(v);
                w.WriteLine(p.x.ToString("R", c) + " " + p.y.ToString("R", c) + " " + p.z.ToString("R", c));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i k = m.GetTriangle(t);
                w.WriteLine("3 " + id[k.a] + " " + id[k.b] + " " + id[k.c]);
            }
        }
    }
}
