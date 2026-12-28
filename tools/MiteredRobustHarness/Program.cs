using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Threading;
using g3;
using gs;

namespace MiteredRobustHarness
{
    static class Program
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = ci;
            CultureInfo.CurrentCulture = ci;

            if (args.Length == 0) {
                Console.Error.WriteLine("usage: --gate | --worker | --generated-search <out.jsonl> [--slice-dir <dir>] | --slice-case <mesh> <mode> <fraction> <out.json> [miter_limit]");
                return 1;
            }
            if (args[0] == "--gate") return RunGate();
            if (args[0] == "--gate-tight") return TightGate.Run();
            if (args[0] == "--worker") return RunWorker();
            if (args[0] == "--generated-search" && args.Length >= 2) {
                string sliceDir = Opt(args, "--slice-dir");
                return GeneratedShapeSearch.Run(args[1], sliceDir);
            }
            if (args[0] == "--generated-search-v2" && args.Length >= 2) {
                string sliceDir = Opt(args, "--slice-dir");
                return GeneratedShapeSearchV2.Run(args[1], sliceDir);
            }
            if (args[0] == "--slice-case" && args.Length >= 5) {
                double ml = args.Length >= 6 ? double.Parse(args[5], ci) : 4.0;
                return RunSliceCase(args[1], args[2], double.Parse(args[3], ci), args[4], ml);
            }
            Console.Error.WriteLine("unknown args");
            return 1;
        }

        static string Opt(string[] args, string key)
        {
            int i = Array.IndexOf(args, key);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }

        internal static string Head(string s, int max = 160)
        {
            if (string.IsNullOrEmpty(s)) return "";
            int nl = s.IndexOfAny(new[] { '\r', '\n' });
            if (nl >= 0) s = s.Substring(0, nl);
            return s.Length > max ? s.Substring(0, max) : s;
        }

        static DMesh3 LoadMesh(string path)
        {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            DMesh3 a = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; i++) MeshEditor.Append(a, builder.Meshes[i]);
            return a;
        }

        static List<string> NotchDiagnostics(DMesh3 input, DMesh3 result, double d, double below = 0.98)
        {
            var tree = new DMeshAABBTree3(input, autoBuild: true);
            var found = new List<(double dist, int vid)>();
            foreach (int vid in result.VertexIndices()) {
                tree.FindNearestTriangle(result.GetVertex(vid), out double distSq);
                double dist = Math.Sqrt(Math.Max(0.0, distSq));
                if (dist < below * d) found.Add((dist, vid));
            }
            found.Sort((a, b) => a.dist.CompareTo(b.dist));
            var lines = new List<string>();
            foreach (var (dist, vid) in found) {
                if (lines.Count >= 8) break;
                Vector3d p = result.GetVertex(vid);
                int tid = tree.FindNearestTriangle(p);
                if (tid == DMesh3.InvalidID) continue;
                Triangle3d tri = new Triangle3d();
                input.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
                var dp = new DistPoint3Triangle3(p, tri).Compute();
                Vector3d b = dp.TriangleBaryCoords;
                double eps = 1e-7;
                int zeros = (b.x < eps ? 1 : 0) + (b.y < eps ? 1 : 0) + (b.z < eps ? 1 : 0);
                string kind = zeros == 0 ? "F" : (zeros == 1 ? "E" : "V");
                lines.Add(string.Format(ci, "deficit={0:F4} {1} res_val={2}", 1.0 - dist / d, kind, result.GetVtxEdgeCount(vid)));
            }
            return lines;
        }

        static Dictionary<string, object> ExecuteCase(string meshPath, string modeStr, double frac, double miterLimit, int timeoutMs, string sliceOut, out DMesh3 loadedInput, out DMesh3 outResult)
        {
            loadedInput = null;
            outResult = null;
            var row = new Dictionary<string, object> {
                ["mode"] = modeStr,
                ["fraction"] = frac,
                ["miter_limit"] = miterLimit,
            };
            if (!Enum.TryParse(modeStr, out MeshMiteredOffset.OffsetModes mode) || !Enum.IsDefined(typeof(MeshMiteredOffset.OffsetModes), mode)) {
                row["verdict"] = "error";
                row["error"] = "invalid mode";
                return row;
            }
            DMesh3 mesh = LoadMesh(meshPath);
            if (mesh == null || mesh.TriangleCount == 0) {
                row["verdict"] = "load-failed";
                return row;
            }
            loadedInput = mesh;
            double diag = mesh.CachedBounds.DiagonalLength;
            double d = frac * diag;
            row["tris"] = mesh.TriangleCount;
            row["distance"] = d;

            try {
                using var cts = new CancellationTokenSource(timeoutMs);
                var sw = Stopwatch.StartNew();
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = d,
                    MiterLimit = miterLimit,
                    SafeRounding = true,
                    SimplifyFlatRegions = true,
                    RepairRetryOrders = 0,
                    MaxPieces = 0,
                    Cancellation = cts.Token,
                };
                bool ok = op.Compute();
                long opMs = sw.ElapsedMilliseconds;
                row["ms"] = opMs;
                row["status"] = op.Status.ToString();
                row["contacts"] = op.Contacts;
                row["rounding_clean"] = op.RoundingClean;
                row["polyhedra"] = op.PolyhedraCount;
                row["slit_to_sheet"] = op.SlitToSheet;
                row["accepted_removed_vol"] = op.AcceptedRemovedVolume;
                row["accepted_removed_comps"] = op.AcceptedRemovedComponents;
                row["peak_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 / (1024 * 1024);

                bool expectedOk = op.Status == MeshMiteredOffset.OffsetStatus.Success || op.Status == MeshMiteredOffset.OffsetStatus.Empty;
                if (ok != expectedOk) {
                    row["verdict"] = "silent-wrong";
                    row["judge_reasons"] = $"status-contract: Compute()={ok} Status={op.Status}";
                    return row;
                }
                if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) {
                    var jsw = Stopwatch.StartNew();
                    var j = MiteredIndependentJudge.VerifyEmpty(mesh, mode, d, miterLimit, op.Result);
                    row["judge_ms"] = jsw.ElapsedMilliseconds;
                    row["max_interior_depth_d"] = j.MaxInteriorDepthOverD;
                    if (j.Passed) {
                        row["verdict"] = "empty-ok";
                    } else {
                        row["verdict"] = "silent-wrong";
                        row["judge_reasons"] = j.Summary;
                    }
                    return row;
                }
                if (op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                    if (op.Result == null || op.Result.TriangleCount == 0) {
                        row["verdict"] = "silent-wrong";
                        row["judge_reasons"] = "status-contract: Success with null/empty result";
                        return row;
                    }
                    outResult = op.Result;
                    row["res_tris"] = op.Result.TriangleCount;
                    var jsw = Stopwatch.StartNew();
                    var j = MiteredIndependentJudge.VerifySuccess(mesh, op.Result, mode, d, miterLimit);
                    row["judge_ms"] = jsw.ElapsedMilliseconds;
                    row["res_comps"] = j.ResultComponents;
                    row["signed_vol"] = j.TotalSignedVolume;
                    row["min_surf_d"] = double.IsFinite(j.MinSurfDistOverD) ? j.MinSurfDistOverD : -1.0;
                    row["max_surf_d"] = j.MaxSurfDistOverD;
                    row["below_cnt"] = j.BelowBoundCount;
                    row["above_cnt"] = j.AboveBoundCount;
                    row["spike"] = j.IsSpike;
                    row["zone_viol"] = j.ZoneViolations;
                    row["max_zone_fail_d"] = j.MaxZoneFailDistOverD;
                    if (!string.IsNullOrEmpty(j.WorstZoneFeature)) row["worst_zone_feat"] = j.WorstZoneFeature;
                    row["inside_viol"] = j.InsideViolations;
                    row["outside_viol"] = j.OutsideViolations;
                    row["crossings"] = j.CrossingPairs;
                    row["coplanar_overlaps"] = j.CoplanarOverlapPairs;
                    row["degen_tris"] = j.DegenerateTris;
                    row["g3_not_clean"] = MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true);

                    string verdict = j.Passed ? "ok" : "silent-wrong";
                    row["verdict"] = verdict;
                    if (!j.Passed) {
                        row["judge_reasons"] = j.Summary;
                        if (j.BelowBoundCount > 0) {
                            var notches = NotchDiagnostics(mesh, op.Result, d);
                            if (notches.Count > 0) row["notches"] = notches;
                        }
                    }
                    if (!string.IsNullOrEmpty(sliceOut)) {
                        string id = Path.GetFileNameWithoutExtension(meshPath);
                        ExportSliceJson(mesh, op.Result, d, modeStr, id, verdict, j, sliceOut);
                    }
                    return row;
                }
                if (op.Status == MeshMiteredOffset.OffsetStatus.Cancelled) {
                    row["verdict"] = "timeout";
                    row["error"] = Head(op.Error);
                    return row;
                }
                row["verdict"] = "refused";
                row["error"] = Head(op.Error, 320);
                return row;
            } catch (Exception e) {
                row["verdict"] = "error";
                row["error"] = Head(e.GetType().Name + ": " + e.Message, 320);
                if (e.InnerException != null)
                    row["inner"] = Head(e.InnerException.GetType().Name + ": " + e.InnerException.Message, 200);
                return row;
            }
        }

        static int RunWorker()
        {
            string line;
            while ((line = Console.In.ReadLine()) != null) {
                line = line.Trim();
                if (line.Length == 0) continue;
                try {
                    using var doc = JsonDocument.Parse(line);
                    var root = doc.RootElement;
                    string caseId = root.GetProperty("case").GetString();
                    string meshPath = root.GetProperty("mesh").GetString();
                    string mode = root.GetProperty("mode").GetString();
                    double frac = root.GetProperty("fraction").GetDouble();
                    double ml = root.TryGetProperty("miter_limit", out var mlEl) ? mlEl.GetDouble() : 4.0;
                    int timeoutMs = root.TryGetProperty("timeout_ms", out var tEl) ? tEl.GetInt32() : 180000;
                    string sliceOut = root.TryGetProperty("slice_out", out var sEl) ? sEl.GetString() : "";
                    string id = root.TryGetProperty("id", out var idEl) ? idEl.GetString() : Path.GetFileNameWithoutExtension(meshPath);

                    var row = ExecuteCase(meshPath, mode, frac, ml, timeoutMs, sliceOut, out _, out _);
                    row["case"] = caseId;
                    row["id"] = id;
                    Console.WriteLine(JsonSerializer.Serialize(row));
                    Console.Out.Flush();
                } catch (Exception e) {
                    Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> {
                        ["verdict"] = "error",
                        ["error"] = Head("worker: " + e.GetType().Name + ": " + e.Message)
                    }));
                    Console.Out.Flush();
                }
            }
            return 0;
        }

        static int RunSliceCase(string meshPath, string modeStr, double frac, string outJson, double ml)
        {
            var row = ExecuteCase(meshPath, modeStr, frac, ml, 180000, outJson, out _, out _);
            Console.WriteLine(JsonSerializer.Serialize(row));
            return 0;
        }

        // Intersect triangle mesh with axis-aligned plane (axis 0=X, 1=Y, 2=Z) at coord = val.
        static List<double[]> SliceMesh(DMesh3 m, int axis, double val)
        {
            var segs = new List<double[]>();
            double Coord(Vector3d p, int a) => a == 0 ? p.x : (a == 1 ? p.y : p.z);
            int uAxis = axis == 0 ? 1 : 0;
            int vAxis = axis == 2 ? 1 : 2;
            const double eps = 1e-12;

            foreach (int t in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(t);
                Vector3d[] p = { m.GetVertex(f.a), m.GetVertex(f.b), m.GetVertex(f.c) };
                double[] d = { Coord(p[0], axis) - val, Coord(p[1], axis) - val, Coord(p[2], axis) - val };
                if (d[0] > eps && d[1] > eps && d[2] > eps) continue;
                if (d[0] < -eps && d[1] < -eps && d[2] < -eps) continue;
                var pts = new List<(double u, double v)>(3);
                for (int i = 0; i < 3; i++) {
                    if (Math.Abs(d[i]) <= eps) {
                        pts.Add((Coord(p[i], uAxis), Coord(p[i], vAxis)));
                    }
                    int j = (i + 1) % 3;
                    if ((d[i] > eps && d[j] < -eps) || (d[i] < -eps && d[j] > eps)) {
                        double s = d[i] / (d[i] - d[j]);
                        double u = Coord(p[i], uAxis) + s * (Coord(p[j], uAxis) - Coord(p[i], uAxis));
                        double v = Coord(p[i], vAxis) + s * (Coord(p[j], vAxis) - Coord(p[i], vAxis));
                        pts.Add((u, v));
                    }
                }
                if (pts.Count >= 2) {
                    double dx = pts[0].u - pts[1].u, dy = pts[0].v - pts[1].v;
                    if (dx * dx + dy * dy > 1e-24)
                        segs.Add(new[] { pts[0].u, pts[0].v, pts[1].u, pts[1].v });
                }
            }
            return segs;
        }

        internal static void ExportSliceJson(DMesh3 input, DMesh3 result, double d, string mode, string id, string verdict, MiteredIndependentJudge.JudgeReport j, string outPath)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath)));
            AxisAlignedBox3d ib = input.CachedBounds;
            AxisAlignedBox3d rb = result.CachedBounds;
            AxisAlignedBox3d all = ib; all.Contain(rb);
            Vector3d ctr = ib.Center;

            // Choose zoom center: worst-dist vertex if failure, else a sharp input corner region inside center slice
            double zx = ctr.x, zy = ctr.y, zz = ctr.z;
            if (j != null && j.HasWorstDist) {
                zx = j.WorstDistX; zy = j.WorstDistY; zz = j.WorstDistZ;
            } else {
                // Find an input vertex near z = ctr.z with maximal distance from ctr (likely outer corner/feature)
                double bestScore = -1.0;
                foreach (int vid in input.VertexIndices()) {
                    Vector3d p = input.GetVertex(vid);
                    double dz = Math.Abs(p.z - ctr.z);
                    double score = (p - ctr).Length - 2.0 * dz;
                    if (score > bestScore) { bestScore = score; zx = p.x; zy = p.y; }
                }
            }

            var payload = new Dictionary<string, object> {
                ["id"] = id,
                ["mode"] = mode,
                ["verdict"] = verdict,
                ["d"] = d,
                ["min_surf_d"] = j != null && double.IsFinite(j.MinSurfDistOverD) ? j.MinSurfDistOverD : -1.0,
                ["max_surf_d"] = j != null ? j.MaxSurfDistOverD : -1.0,
                ["res_comps"] = j != null ? j.ResultComponents : 0,
                ["judge_reasons"] = j != null ? j.Summary : "",
                ["bounds"] = new[] { all.Min.x, all.Min.y, all.Min.z, all.Max.x, all.Max.y, all.Max.z },
                ["center"] = new[] { ctr.x, ctr.y, ctr.z },
                ["zoom_center"] = new[] { zx, zy, zz },
                ["slices"] = new object[] {
                    new Dictionary<string, object> {
                        ["name"] = "XY (z=cz)", ["u_label"] = "X", ["v_label"] = "Y",
                        ["in_segs"] = SliceMesh(input, 2, ctr.z),
                        ["res_segs"] = SliceMesh(result, 2, ctr.z),
                        ["zoom"] = false,
                    },
                    new Dictionary<string, object> {
                        ["name"] = "XZ (y=cy)", ["u_label"] = "X", ["v_label"] = "Z",
                        ["in_segs"] = SliceMesh(input, 1, ctr.y),
                        ["res_segs"] = SliceMesh(result, 1, ctr.y),
                        ["zoom"] = false,
                    },
                    new Dictionary<string, object> {
                        ["name"] = "YZ (x=cx)", ["u_label"] = "Y", ["v_label"] = "Z",
                        ["in_segs"] = SliceMesh(input, 0, ctr.x),
                        ["res_segs"] = SliceMesh(result, 0, ctr.x),
                        ["zoom"] = false,
                    },
                    new Dictionary<string, object> {
                        ["name"] = j != null && j.HasWorstDist ? "XY zoom (worst)" : "XY zoom (feature)",
                        ["u_label"] = "X", ["v_label"] = "Y",
                        ["in_segs"] = SliceMesh(input, 2, zz),
                        ["res_segs"] = SliceMesh(result, 2, zz),
                        ["zoom"] = true,
                        ["zu"] = zx, ["zv"] = zy,
                    },
                }
            };
            File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        }

        // ---------- GATE: known-answer analytic checks + 13 planted wrong results ----------
        static int RunGate()
        {
            int pass = 0, fail = 0;
            void Check(string name, bool ok, string detail)
            {
                if (ok) { pass++; Console.WriteLine($"[PASS] {name}: {detail}"); }
                else { fail++; Console.WriteLine($"[FAIL] {name}: {detail}"); }
            }

            // A. Known-answer analytic cases
            DMesh3 cube = GeneratedShapeSearch.MakeBox(0, 0, 0, 100, 100, 100);
            double cubeD = 0.02 * cube.CachedBounds.DiagonalLength;

            DMesh3 RunOp(DMesh3 inp, MeshMiteredOffset.OffsetModes mode, double d, double ml, out MeshMiteredOffset op)
            {
                op = new MeshMiteredOffset { Mesh = new DMesh3(inp), Mode = mode, Distance = d, MiterLimit = ml, SafeRounding = true, SimplifyFlatRegions = true };
                op.Compute();
                return op.Result;
            }

            // 1. Cube Outward (ML=4)
            var cubeOut = RunOp(cube, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0, out var op1);
            var j1 = MiteredIndependentJudge.VerifySuccess(cube, cubeOut, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0);
            double expOutVol = Math.Pow(100 + 2 * cubeD, 3);
            Check("known_cube_outward", op1.Status == MeshMiteredOffset.OffsetStatus.Success && j1.Passed && Math.Abs(j1.TotalSignedVolume - expOutVol) / expOutVol < 1e-6,
                $"status={op1.Status} volErr={Math.Abs(j1.TotalSignedVolume - expOutVol) / expOutVol:G3} minD={j1.MinSurfDistOverD:F3} maxD={j1.MaxSurfDistOverD:F3} {j1.Summary}");

            // 2. Cube Inward (ML=4)
            var cubeIn = RunOp(cube, MeshMiteredOffset.OffsetModes.Inward, cubeD, 4.0, out var op2);
            var j2 = MiteredIndependentJudge.VerifySuccess(cube, cubeIn, MeshMiteredOffset.OffsetModes.Inward, cubeD, 4.0);
            double expInVol = Math.Pow(100 - 2 * cubeD, 3);
            Check("known_cube_inward", op2.Status == MeshMiteredOffset.OffsetStatus.Success && j2.Passed && Math.Abs(j2.TotalSignedVolume - expInVol) / expInVol < 1e-6,
                $"status={op2.Status} volErr={Math.Abs(j2.TotalSignedVolume - expInVol) / expInVol:G3} {j2.Summary}");

            // 3. Cube DoubleSided (ML=4, hollow 2 components)
            var cubeDS = RunOp(cube, MeshMiteredOffset.OffsetModes.DoubleSided, cubeD, 4.0, out var op3);
            var j3 = MiteredIndependentJudge.VerifySuccess(cube, cubeDS, MeshMiteredOffset.OffsetModes.DoubleSided, cubeD, 4.0);
            double expDSVol = expOutVol - expInVol;
            Check("known_cube_doublesided", op3.Status == MeshMiteredOffset.OffsetStatus.Success && j3.Passed && j3.ResultComponents == 2 && Math.Abs(j3.TotalSignedVolume - expDSVol) / expDSVol < 1e-6,
                $"status={op3.Status} comps={j3.ResultComponents} volErr={Math.Abs(j3.TotalSignedVolume - expDSVol) / expDSVol:G3} {j3.Summary}");

            // 4. Thin plate Inward -> Empty
            var plate = GeneratedShapeSearch.MakeBox(0, 0, 0, 100, 100, 1);
            double plateD = 0.02 * plate.CachedBounds.DiagonalLength;
            var plateRes = RunOp(plate, MeshMiteredOffset.OffsetModes.Inward, plateD, 4.0, out var op4);
            var j4 = MiteredIndependentJudge.VerifyEmpty(plate, MeshMiteredOffset.OffsetModes.Inward, plateD, 4.0, plateRes);
            Check("known_thin_plate_empty", op4.Status == MeshMiteredOffset.OffsetStatus.Empty && j4.Passed,
                $"status={op4.Status} maxDepthD={j4.MaxInteriorDepthOverD:F3} {j4.Summary}");

            // 5. Open flat sheet DoubleSided
            var sheet = GeneratedShapeSearch.MakeFlatSheet(4, 4, 100, 100, 0);
            double sheetD = 0.02 * sheet.CachedBounds.DiagonalLength;
            var sheetDS = RunOp(sheet, MeshMiteredOffset.OffsetModes.DoubleSided, sheetD, 4.0, out var op5);
            var j5 = MiteredIndependentJudge.VerifySuccess(sheet, sheetDS, MeshMiteredOffset.OffsetModes.DoubleSided, sheetD, 4.0);
            double expSheetVol = 100 * 100 * (2 * sheetD);
            Check("known_flat_sheet_ds", op5.Status == MeshMiteredOffset.OffsetStatus.Success && j5.Passed && Math.Abs(j5.TotalSignedVolume - expSheetVol) / expSheetVol < 1e-6,
                $"status={op5.Status} volErr={Math.Abs(j5.TotalSignedVolume - expSheetVol) / expSheetVol:G3} {j5.Summary}");

            // 6. Cube Outward beveled at ML=1.2 and un-beveled at ML=2.0
            var cubeML12 = RunOp(cube, MeshMiteredOffset.OffsetModes.Outward, cubeD, 1.2, out var op6a);
            var j6a = MiteredIndependentJudge.VerifySuccess(cube, cubeML12, MeshMiteredOffset.OffsetModes.Outward, cubeD, 1.2);
            var cubeML20 = RunOp(cube, MeshMiteredOffset.OffsetModes.Outward, cubeD, 2.0, out var op6b);
            var j6b = MiteredIndependentJudge.VerifySuccess(cube, cubeML20, MeshMiteredOffset.OffsetModes.Outward, cubeD, 2.0);
            Check("known_cube_miter_1.2_and_2.0",
                op6a.Status == MeshMiteredOffset.OffsetStatus.Success && j6a.Passed && j6a.TotalSignedVolume < expOutVol * 0.9999 &&
                op6b.Status == MeshMiteredOffset.OffsetStatus.Success && j6b.Passed && Math.Abs(j6b.TotalSignedVolume - expOutVol) / expOutVol < 1e-6,
                $"ML1.2 vol={j6a.TotalSignedVolume:G6} maxD={j6a.MaxSurfDistOverD:F3} ({j6a.Summary}); ML2.0 volErr={Math.Abs(j6b.TotalSignedVolume - expOutVol) / expOutVol:G3} ({j6b.Summary})");

            // 7. Pure-contact touching boxes (must NOT false-alarm!)
            var touchRes = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10);
            MeshEditor.Append(touchRes, GeneratedShapeSearch.MakeBox(10, 10, 0, 20, 20, 10)); // edge-touching boxes (pure contact)
            var touchInp = GeneratedShapeSearch.MakeBox(1, 1, 1, 9, 9, 9);
            MeshEditor.Append(touchInp, GeneratedShapeSearch.MakeBox(11, 11, 1, 19, 19, 9));
            var j7 = MiteredIndependentJudge.VerifySuccess(touchInp, touchRes, MeshMiteredOffset.OffsetModes.Outward, 1.0, 4.0);
            Check("known_pure_contact_edge_boxes", j7.Passed, $"comps={j7.ResultComponents} cross={j7.CrossingPairs} cop={j7.CoplanarOverlapPairs} {j7.Summary}");

            // B. 13 Planted wrong results (MUST ALL be caught!)
            void ExpectCaught(string name, MiteredIndependentJudge.JudgeReport rep, string expectedTag)
            {
                bool caught = !rep.Passed && rep.Summary.Contains(expectedTag);
                Check(name, caught, $"caught={!rep.Passed} expected={expectedTag} got=[{rep.Summary}]");
            }

            // 1. planted_face_notch: pull interior vertex of top face inward to 0.85*d
            var subCubeOut = SubdivideFlatFace(cubeOut);
            int topInterior = -1;
            foreach (int vid in subCubeOut.VertexIndices()) {
                Vector3d p = subCubeOut.GetVertex(vid);
                if (Math.Abs(p.z - (100 + cubeD)) < 1e-6 && p.x > 10 && p.x < 90 && p.y > 10 && p.y < 90) { topInterior = vid; break; }
            }
            if (topInterior >= 0) subCubeOut.SetVertex(topInterior, new Vector3d(subCubeOut.GetVertex(topInterior).x, subCubeOut.GetVertex(topInterior).y, 100 + 0.85 * cubeD));
            ExpectCaught("planted_face_notch", MiteredIndependentJudge.VerifySuccess(cube, subCubeOut, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "dist-below-bound");

            // 2. planted_face_centroid_dip: input has a small bump on top face, plain offset box has ALL vertices >= d from input+bump, but face centroid dips through bump!
            var bumpCube = GeneratedShapeSearch.MakeBox(0, 0, 0, 100, 100, 100);
            MeshEditor.Append(bumpCube, GeneratedShapeSearch.MakeBox(48, 48, 100, 52, 52, 100 + 0.9 * cubeD));
            ExpectCaught("planted_face_centroid_dip", MiteredIndependentJudge.VerifySuccess(bumpCube, new DMesh3(cubeOut), MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "dist-below-bound");

            // 3. planted_miter_spike: push one corner to 1.04 * sqrt(3) * ML * d (inside internal 1.05 slack, caught by judge 1.02)
            var spike = new DMesh3(cubeOut);
            double mlSpike = 4.0;
            double spikeLen = 1.04 * Math.Sqrt(3.0) * mlSpike * cubeD;
            double sc = spikeLen / Math.Sqrt(3.0);
            foreach (int vid in spike.VertexIndices()) {
                Vector3d p = spike.GetVertex(vid);
                if (p.x > 99 && p.y > 99 && p.z > 99) {
                    spike.SetVertex(vid, new Vector3d(100 + sc, 100 + sc, 100 + sc));
                    break;
                }
            }
            ExpectCaught("planted_miter_spike_1.04", MiteredIndependentJudge.VerifySuccess(cube, spike, MeshMiteredOffset.OffsetModes.Outward, cubeD, mlSpike), "zone-above-bound");

            // 4. planted_missing_body: drop one cube from 2-cube Outward
            var twoIn = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10);
            MeshEditor.Append(twoIn, GeneratedShapeSearch.MakeBox(30, 0, 0, 40, 10, 10));
            var oneOut = GeneratedShapeSearch.MakeBox(-0.5, -0.5, -0.5, 10.5, 10.5, 10.5);
            ExpectCaught("planted_missing_body", MiteredIndependentJudge.VerifySuccess(twoIn, oneOut, MeshMiteredOffset.OffsetModes.Outward, 0.5, 4.0), "containment-missing");

            // 5. planted_wrong_side: pass Inward result as Outward result
            ExpectCaught("planted_wrong_side", MiteredIndependentJudge.VerifySuccess(cube, new DMesh3(cubeIn), MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "containment-missing");

            // 6. planted_false_empty: report Empty on [0,100]^3 Inward at d = 2
            ExpectCaught("planted_false_empty", MiteredIndependentJudge.VerifyEmpty(cube, MeshMiteredOffset.OffsetModes.Inward, 2.0, 4.0, new DMesh3()), "false-empty-interior");

            // 7. planted_open_hole: delete one triangle from cubeOut
            var holed = new DMesh3(cubeOut);
            foreach (int tid in holed.TriangleIndices()) { holed.RemoveTriangle(tid); break; }
            ExpectCaught("planted_open_hole", MiteredIndependentJudge.VerifySuccess(cube, holed, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "not-closed");

            // 8. planted_crossing_selfint: inject crossing fin/wedge piercing cubeOut
            var crossed = new DMesh3(cubeOut);
            MeshEditor.Append(crossed, GeneratedShapeSearch.MakeBox(40, 40, 50, 60, 60, 100 + 2 * cubeD));
            ExpectCaught("planted_crossing_selfint", MiteredIndependentJudge.VerifySuccess(cube, crossed, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "self-intersection-crossing");

            // 9. planted_coplanar_overlap: overlap a flat coplanar face patch onto top face of cubeOut
            var cop = new DMesh3(cubeOut);
            double zTop = cubeOut.CachedBounds.Max.z;
            int cv0 = cop.AppendVertex(new Vector3d(20, 20, zTop));
            int cv1 = cop.AppendVertex(new Vector3d(80, 20, zTop));
            int cv2 = cop.AppendVertex(new Vector3d(50, 80, zTop));
            cop.AppendTriangle(cv0, cv1, cv2);
            ExpectCaught("planted_coplanar_overlap", MiteredIndependentJudge.VerifySuccess(cube, cop, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "self-intersection-coplanar");

            // 10. planted_inside_out: flip all orientations of cubeOut
            var flipped = new DMesh3(cubeOut);
            flipped.ReverseOrientation();
            ExpectCaught("planted_inside_out", MiteredIndependentJudge.VerifySuccess(cube, flipped, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "inverted-orientation");

            // 11. planted_degenerate_sliver: add a tiny sliver triangle on a vertex pair (1e-15 * diag^2)
            var sliver = new DMesh3(cubeOut);
            int sv0 = sliver.AppendVertex(new Vector3d(10, 10, zTop + 1e-10));
            int sv1 = sliver.AppendVertex(new Vector3d(11, 10, zTop + 1e-10));
            int sv2 = sliver.AppendVertex(new Vector3d(10.5, 10 + 1e-13, zTop + 1e-10));
            sliver.AppendTriangle(sv0, sv1, sv2);
            ExpectCaught("planted_degenerate_sliver", MiteredIndependentJudge.VerifySuccess(cube, sliver, MeshMiteredOffset.OffsetModes.Outward, cubeD, 4.0), "degenerate-tri");

            // 12. planted_filled_doublesided: pass Outward solid (no inner cavity) as DoubleSided of thick cube
            ExpectCaught("planted_filled_doublesided", MiteredIndependentJudge.VerifySuccess(cube, new DMesh3(cubeOut), MeshMiteredOffset.OffsetModes.DoubleSided, cubeD, 4.0), "containment-extra");

            // 13. planted_open_sheet_notch: indent interior of thickened flat sheet away from open rim to 0.70*d
            var subSheetDS = SubdivideFlatFace(sheetDS);
            int shInt = -1;
            foreach (int vid in subSheetDS.VertexIndices()) {
                Vector3d p = subSheetDS.GetVertex(vid);
                if (Math.Abs(p.z - sheetD) < 1e-6 && p.x > 20 && p.x < 80 && p.y > 20 && p.y < 80) { shInt = vid; break; }
            }
            if (shInt >= 0) subSheetDS.SetVertex(shInt, new Vector3d(subSheetDS.GetVertex(shInt).x, subSheetDS.GetVertex(shInt).y, 0.70 * sheetD));
            ExpectCaught("planted_open_sheet_notch", MiteredIndependentJudge.VerifySuccess(sheet, subSheetDS, MeshMiteredOffset.OffsetModes.DoubleSided, sheetD, 4.0), "dist-below-bound");

            Console.WriteLine($"GATE SUMMARY: {pass} passed, {fail} failed (expected: 7 known-answer + 13 planted = 20 passed, 0 failed)");
            return fail == 0 ? 0 : 1;
        }

        // Insert a center vertex into the largest top (+Z) face pair so we can plant an interior notch while keeping a closed manifold mesh.
        static DMesh3 SubdivideFlatFace(DMesh3 src)
        {
            var m = new DMesh3(src);
            double zMax = m.CachedBounds.Max.z;
            var topTris = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(f.a), b = m.GetVertex(f.b), c = m.GetVertex(f.c);
                if (Math.Abs(a.z - zMax) < 1e-6 && Math.Abs(b.z - zMax) < 1e-6 && Math.Abs(c.z - zMax) < 1e-6)
                    topTris.Add(tid);
            }
            if (topTris.Count == 0) return m;
            // Collect boundary loop of top patch
            var dir = new Dictionary<(int, int), int>();
            var verts = new HashSet<int>();
            foreach (int tid in topTris) {
                Index3i f = m.GetTriangle(tid);
                verts.Add(f.a); verts.Add(f.b); verts.Add(f.c);
                void Add(int u, int v) { dir[(u, v)] = dir.GetValueOrDefault((u, v)) + 1; }
                Add(f.a, f.b); Add(f.b, f.c); Add(f.c, f.a);
                m.RemoveTriangle(tid);
            }
            Vector3d ctr = Vector3d.Zero;
            int cnt = 0;
            foreach (int v in verts) { ctr += m.GetVertex(v); cnt++; }
            ctr /= Math.Max(1, cnt);
            int cv = m.AppendVertex(ctr);
            foreach (var kv in dir) {
                var (u, v) = kv.Key;
                if (dir.GetValueOrDefault((v, u)) == 0)
                    m.AppendTriangle(u, v, cv);
            }
            return m;
        }
    }
}
