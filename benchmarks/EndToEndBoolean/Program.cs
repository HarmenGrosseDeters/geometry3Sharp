// End-to-end boolean on models as they are in the file (open, self-intersecting, inside-out, ...): import, repair, boolean. README.md.
//   EndToEndBoolean prepare <A> <B> <outdir> <pose> qx qy qz qw tx ty tz    reads both files (all their meshes), writes A.off / B.off as every path gets them
//   EndToEndBoolean read <A> <out.off>                                     the file as it is read, unscaled, for the import check
//   EndToEndBoolean run <outdir> <path>                                    path: exact | pipeline | pipeline_repair | pipeline_refusal | repair; writes <path>_<op>.off and prints a json row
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

    // every mesh of the file in one (StandardMeshReader.ReadMesh refuses 3MF, glTF, GLB and multi-mesh files)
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
    // (run branch only) what the library reads in a file: parts with both sides, parts that are turned. By reflection, because both classes are internal
    static string Reads(DMesh3 m)
    {
        const System.Reflection.BindingFlags all = System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.Instance;
        Type P = typeof(SolidBooleanPipeline), D = P.GetNestedType("DoubledParts", all) ?? P.Assembly.GetType("gs.DoubledParts"), T = P.GetNestedType("TurnedParts", all);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        object d = D.GetMethod("Find", all).Invoke(null, new object[] { m, 0.45 });
        string text = "";
        if (d != null)
            foreach (string f in new[] { "Parts", "Open", "Nested", "Unclear", "Volume" })
                text += f + " " + (D.GetField(f, all)?.GetValue(d) ?? D.GetProperty(f, all)?.GetValue(d)) + " ";
        var args = new object[] { d == null ? m : D.GetMethod("OneSide", all).Invoke(d, new object[] { m }), 0.0, 0, 0 };
        if (T.GetMethods(all).First(x => x.Name == "Find" && x.GetParameters().Length == 4).Invoke(null, args) is List<List<int>> t)
            text += "turned " + t.Count + " triangles " + t.Sum(x => x.Count) + " volume " + ((double)args[1]).ToString("G4") + " ";
        if ((int)args[2] > 0)
            text += "blocked " + args[2] + " between " + args[3] + " ";
        return text + watch.ElapsedMilliseconds + " ms";
    }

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
            info["open_share_" + n] = Math.Round(SolidBooleanPipeline.OpenShare(m[i]), 5);
            DMesh3 once = Once(m[i], out int more);
            info["repeats_" + n] = more;      // (run branch: triangles whose three corners are there already, and what is open with one copy of each)
            if (more > 0) { info["open_once_" + n] = Math.Round(SolidBooleanPipeline.OpenShare(once), 5); info["once_closed_" + n] = ExactMeshBoolean.IsWindingClosed(once); }
            info["tris_" + n] = m[i].TriangleCount;
            info["defects_" + n] = MeshRobustRepair.NotCleanReasons(m[i]);
        }
        for (int i = 0; i < 2; ++i) info["reads_" + "AB"[i]] = Reads(m[i]);
        Console.WriteLine(JsonSerializer.Serialize(info));
        return 0;
    }

    static DMesh3 Once(DMesh3 mesh, out int more)
    {
        var m = new DMesh3(mesh);
        var seen = new HashSet<string>();
        more = 0;
        foreach (int t in mesh.TriangleIndices()) {
            Index3i i = mesh.GetTriangle(t);
            var c = new[] { mesh.GetVertex(i.a), mesh.GetVertex(i.b), mesh.GetVertex(i.c) }.Select(p => (p.x + 0.0).ToString("R") + " " + (p.y + 0.0).ToString("R") + " " + (p.z + 0.0).ToString("R")).ToArray();
            Array.Sort(c, StringComparer.Ordinal);
            if (seen.Add(string.Join("|", c)) == false) { m.RemoveTriangle(t); more++; }
        }
        return m;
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
                row["repair_" + "AB"[i]] = ok ? rep.ResultPath + (rep.AcceptedAsGiven ? " as given" : "") : "refused: " + rep.ResultReason;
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
        var repaired = new SolidBooleanRepairCache();
        foreach (var op in Ops) {
            var o = new Dictionary<string, object>();
            row[op.ToString()] = o;
            sw.Restart();
            DMesh3 result = null; bool ok = false; string status = "";
            try {
                if (path == "two_readings") {
                    ok = TwoReadings(A, B, op, o, out result, out status);
                } else if (path.StartsWith("pipeline")) {
                    var p = new SolidBooleanPipeline(A, B, op);
                    if (path == "pipeline_repair") {
                        p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                        p.Orientation = ExactMeshBoolean.OrientationModes.ByNesting;
                    }
                    bool strict = path == "pipeline_strict" || path == "pipeline_unconfirmed", exact = strict || path == "pipeline_exactmarked", onRefusal = exact || path == "pipeline_refusal";      // (strict: the exact repair only, no result that is not confirmed)
                    if (!strict) {      // (strict: the defaults of the library, nothing is set)
                        p.RepairOnRefusal = onRefusal;
                        p.RepairOnRefusalNewSurface = !exact;
                        p.RepairOnRefusalRefuseNotConfirmed = false;
                    }
                    if (path == "pipeline_given") p.DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Report;     // (solids stored with both sides are nothing, #3729)
                    if (!strict) p.RepairOnRefusalCache = repaired;     // (the three operations repair each input once; strict: the pipeline does so by itself, RepairOnRefusalRemember)
                    ok = p.Compute(); result = p.Result; status = p.Status + " " + p.Report.ResultKind;
                    if (path == "pipeline_unconfirmed" && !ok && p.Report.UnconfirmedResult != null) { ok = true; result = p.Report.UnconfirmedResult; o["handed_over"] = true; }     // (what the refusal hands over, for the judge)
                    o["clean"] = p.Report.Clean || p.Report.OnlyContacts || p.Report.ResultKind == SolidBooleanResultKind.EmptyExact;
                    o["not_confirmed"] = p.Report.RepairVolumeNotConfirmed;
                    o["left_out"] = new object[] { p.Report.LeftOutParts.Count, Math.Round(p.Report.LeftOutParts.Sum(x => x.AreaShare), 5), Finite(p.Report.LeftOutVolumeShare) };
                    o["openings"] = new object[] { p.Report.RepairedInputs.Select(r => Finite(r.AddedSurfaceShare)).ToArray(), Finite(p.Report.ClosedOpeningVolumeShare), p.Report.ClosedOpeningNotConfirmed };
                    if (!onRefusal) o["one_side"] = p.Report.DoubledInputs.Count(d => d.ReadOneSide);
                    if (onRefusal) {
                        o["result_refused"] = p.Report.RepairResultRefused;
                        o["repaired"] = p.Report.RepairedInputs.Select(r => "AB"[r.Index] + " " + r.RepairPath + " iou " + r.VolumeIoU.ToString("G4") + " " + r.TrianglesBefore + ">" + r.TrianglesAfter + " v " + r.VolumeBefore.ToString("G5") + ">" + r.VolumeAfter.ToString("G5") + " a " + r.AreaBefore.ToString("G5") + ">" + r.AreaAfter.ToString("G5")).ToArray();
                        var step = p.Report.Route.LastOrDefault(r => r.Name == "RepairOnRefusal");
                        if (step != null) { o["step"] = step.Reason.Split(':')[0]; if (!ok) { string sf = NoCoordinates(step.Change); o["step_failed"] = sf.Length > 1200 ? sf.Substring(0, 1200) : sf; } }
                        o["steps"] = p.Report.Route.Select(r => r.Name);
                        o["doubled"] = p.Report.DoubledInputs.Select(d => "AB"[d.Index] + " parts " + d.Parts + " open " + d.OpenParts + " nested " + d.NestedParts + " triangles " + d.Triangles + " v " + d.Volume.ToString("G4") + (d.UnclearSides ? " unclear" : ""));
                        o["turned"] = p.Report.TurnedInputs.Select(d => "AB"[d.Index] + " parts " + d.Parts + " blocked " + d.UnclearParts + " triangles " + d.Triangles + " v " + d.Volume.ToString("G4"));
                        o["lost_parts"] = p.Report.RepairLostParts;
                        o["open_lost"] = p.Report.RepairedInputs.Select(r => r.OpenPartsLost).ToArray();
                        o["result_error"] = p.Report.RepairResultError is double re && double.IsFinite(re) ? Math.Round(re, 5) : null;
                        // (registration on #1786, U2: a refusal names the input and the reason)
                        if (!ok) { string er = NoCoordinates(p.Error ?? ""); o["error"] = er.Length > 200 ? er.Substring(0, 200) : er; }
                        o["repair_ms"] = p.Report.RepairMilliseconds;
                        o["reused"] = p.Report.RepairedInputs.Count(r => r.Reused);
                        // (what the rule before PR 4203 marks and the default refuses: a shell taken for solid in an input whose winding number has both signs anywhere)
                        o["shells"] = p.Report.RepairedInputs.Select(r => "AB"[r.Index] + " " + r.UnclearShellsFilled).ToArray();
                        o["old_mark"] = p.Report.RepairedInputs.Any(r => r.UnclearShellsFilled > 0 && BothSigns(r.Index == 0 ? A : B));
                        o["check_ms"] = sw.ElapsedMilliseconds - p.Report.RepairMilliseconds - p.Report.BooleanMilliseconds;     // (an upper bound: all but repair and boolean)
                    }
                } else {
                    var b = new ExactMeshBoolean(A, B, op);
                    ok = b.Compute(); result = b.Result; status = b.Status.ToString();
                    o["clean"] = b.RoundingClean;
                }
            } catch (Exception e) { status = "exception " + e.GetType().Name; ok = false; }
            o["ms"] = sw.ElapsedMilliseconds;
            o["status"] = ok ? "ok" : "refused";
            o["why"] = status;
            if (ok && result != null) {
                string f = Path.Combine(dir, path + "_" + op + ".off");
                WriteOff(result, f);
                o["hash"] = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(File.ReadAllBytes(f))).Substring(0, 16);
            }
        }
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    // #1786: a part of a file that can be read in two ways. The answer of reading 1, with what is needed to see whether reading 2 agrees (nothing is decided here)
    static bool TwoReadings(DMesh3 A, DMesh3 B, ExactMeshBoolean.Operations op, Dictionary<string, object> o, out DMesh3 result, out string status)
    {
        var flag = typeof(SolidBooleanPipeline).GetField("ReadingForMeasurement", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static);
        var r = new DMesh3[2]; var runs = new object[2]; bool ok = false; status = ""; bool named = false;
        for (int k = 0; k < 2; ++k) {
            var clock = Stopwatch.StartNew();
            var p = new SolidBooleanPipeline(new DMesh3(A), new DMesh3(B), op) { RepairOnRefusalRefuseNotConfirmed = false };
            if (k == 1) p.DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Report;
            flag.SetValue(null, k + 1);
            bool done; try { done = p.Compute(); } finally { flag.SetValue(null, 0); }
            r[k] = done ? p.Result ?? new DMesh3() : null;
            var step = p.Report.Route.LastOrDefault(x => x.Name == "RepairOnRefusal");
            bool clean = p.Report.Clean || p.Report.OnlyContacts || p.Report.ResultKind == SolidBooleanResultKind.EmptyExact;
            runs[k] = new { ok = done, clean, status = p.Status + " " + p.Report.ResultKind, marked = p.Report.RepairVolumeNotConfirmed, error = Finite(p.Report.RepairResultError), lost = p.Report.RepairLostParts,
                left_out = Finite(p.Report.LeftOutVolumeShare), filled = p.Report.InputsWithFilledHollows.Count, open = p.Report.RepairedInputs.Select(x => Finite(x.OpenShare)), iou = p.Report.RepairedInputs.Select(x => Finite(x.VolumeIoU)), open_lost = p.Report.RepairedInputs.Sum(x => x.OpenPartsLost),
                shells = p.Report.RepairedInputs.Sum(x => x.UnclearShellsFilled), step = step == null ? null : NoCoordinates(step.Change), ms = clock.ElapsedMilliseconds };
            if (k == 0) { ok = done && clean; status = p.Status + " " + p.Report.ResultKind; }
            else if (!(done && clean)) r[1] = null;
        }
        result = ok ? r[0] : null;
        o["readings"] = runs;
        if (ok && r[1] != null) {
            double v0 = Math.Abs(MeshMeasurements.VolumeArea(r[0], r[0].TriangleIndices(), r[0].GetVertex).x), v1 = Math.Abs(MeshMeasurements.VolumeArea(r[1], r[1].TriangleIndices(), r[1].GetVertex).x);
            o["volumes"] = new[] { v0, v1 };
            double diff = 0;
            if (r[0].TriangleCount == 0 || r[1].TriangleCount == 0) diff = v0 + v1;
            else for (int k = 0; k < 2; ++k) {
                var d = new ExactMeshBoolean(r[k], r[1 - k], ExactMeshBoolean.Operations.Difference);
                bool can = d.Compute();
                if (!can && d.Result == null) { diff = double.NaN; o["diff_failed"] = d.Status.ToString(); break; }
                diff += d.Result.TriangleCount == 0 ? 0 : Math.Abs(MeshMeasurements.VolumeArea(d.Result, d.Result.TriangleIndices(), d.Result.GetVertex).x);
            }
            o["differ"] = double.IsNaN(diff) ? null : (object)(Math.Max(v0, v1) > 0 ? diff / Math.Max(v0, v1) : 0);
        }
        return ok;
    }

    static readonly Dictionary<DMesh3, bool> bothSigns = new Dictionary<DMesh3, bool>();
    static bool BothSigns(DMesh3 mesh)
    {
        if (bothSigns.TryGetValue(mesh, out bool both)) return both;
        var type = typeof(SolidBooleanPipeline).Assembly.GetTypes().First(t => t.Name == "WindingNumber" && t.DeclaringType != null && t.DeclaringType.Name == "ResultCheck");
        const System.Reflection.BindingFlags any = System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
        var make = type.GetConstructors(any).First(c => c.GetParameters().Length >= 1 && c.GetParameters()[0].ParameterType == typeof(DMesh3));
        object winding = make.Invoke(make.GetParameters().Select((q, i) => i == 0 ? mesh : q.HasDefaultValue ? q.DefaultValue : null).ToArray());
        var ask = (Func<Vector3d, bool, double>)Delegate.CreateDelegate(typeof(Func<Vector3d, bool, double>), winding, type.GetMethod("At", any, null, new[] { typeof(Vector3d), typeof(bool) }, null));
        Func<Vector3d, double> at = x => ask(x, false);
        double step = 1e-5 * MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        int negative = 0, positive = 0;
        System.Threading.Tasks.Parallel.ForEach(mesh.TriangleIndices().ToArray(), t => {
            Vector3d c = mesh.GetTriCentroid(t), n = step * mesh.GetTriNormal(t);
            if (negative == 0 && at(c + n) < -0.75) negative = 1;
            if (positive == 0 && at(c - n) > 0.75) positive = 1;
        });
        return bothSigns[mesh] = negative + positive == 2;
    }

    static double? Finite(double d) => double.IsFinite(d) ? Math.Round(d, 5) : double.IsPositiveInfinity(d) ? 1e9 : null;

    // rows hold no geometry: the points that the messages name are left out
    static string NoCoordinates(string s)
    {
        const string n = @"-?\d+(\.\d+)?([eE][-+]?\d+)?";
        return System.Text.RegularExpressions.Regex.Replace(s, "\\(?" + n + "[ ,]+" + n + "[ ,]+" + n + "\\)?", "(point)");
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
