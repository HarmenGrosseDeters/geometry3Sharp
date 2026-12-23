// Real-data check for ExactMeshSweptVolume (PR 1: exact translational swept volumes, issue #3083).
// One process per case, one JSON row on stdout (no geometry or local paths).
//   - id == "canary-cube": unit cube [0,1]^3 swept by (2,0,0) -> exact volume 3.0 and bit-identical determinism.
//   - id == "lignite-bucket-wheel": Bagger 288 wheel solid along the slewing+pitching boom hub polyline
//     matching ExcavatorWheelKinematics dimensions/formula (demos/LigniteDesktop stays untouched), verifying
//     both standalone ExactMeshSweptVolume.Compute() and direct unrounded terrain-block subtraction via ToExactMesh().
//   - numeric Thingi10K ids: deterministic seeded 3-segment self-overlapping U-turn path scaled to 0.25 * diag.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Threading;
using g3;
using gs;

static partial class Program
{
    const long SweepMaxCycleEntries = 2_000_000;

    static DMesh3 LoadSweepProcedural(string arg, string id, string module)
    {
        if ((module != "sweep" && module != "sweep_planes") || File.Exists(arg))
            return null;
        if (id == "canary-cube")
            return MakeClosedBox(0, 0, 0, 1, 1, 1);
        if (id == "lignite-bucket-wheel")
            return MakeBagger288WheelSolid(10.8, 1.7, 16);
        return null;
    }

    static DMesh3 MakeClosedBox(double x0, double y0, double z0, double x1, double y1, double z1)
    {
        var m = new DMesh3();
        int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
        int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
        int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
        int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
        int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
        int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
        int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
        int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
        m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
        m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
        m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
        m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
        m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);
        m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
        return m;
    }

    static DMesh3 MakeBagger288WheelSolid(double radius, double halfWidth, int segments)
    {
        // Closed 2-manifold wheel cylinder in hub-local coordinates (axis along Y, wheel plane XZ).
        var m = new DMesh3();
        int[] left = new int[segments];
        int[] right = new int[segments];
        for (int i = 0; i < segments; ++i) {
            double ang = 2.0 * Math.PI * i / segments;
            double x = radius * Math.Cos(ang);
            double z = radius * Math.Sin(ang);
            left[i] = m.AppendVertex(new Vector3d(x, -halfWidth, z));
            right[i] = m.AppendVertex(new Vector3d(x, +halfWidth, z));
        }
        int cL = m.AppendVertex(new Vector3d(0.0, -halfWidth, 0.0));
        int cR = m.AppendVertex(new Vector3d(0.0, +halfWidth, 0.0));
        for (int i = 0; i < segments; ++i) {
            int j = (i + 1) % segments;
            m.AppendTriangle(left[i], right[j], right[i]);
            m.AppendTriangle(left[i], left[j], right[j]);
            m.AppendTriangle(cL, left[j], left[i]);
            m.AppendTriangle(cR, right[i], right[j]);
        }
        double vol = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        if (vol < 0.0)
            m.ReverseOrientation();
        return m;
    }

    static Vector3d Bagger288HubCenter(double baseX, double baseY, double baseZ, double boomSlewRad, double boomPitchRad)
    {
        // Exact double-precision hub center from ExcavatorWheelKinematics.ComputeDoubleWheelBasis
        // for Bagger 288 (Reach = 85 m, Wheel = 21.6 m, BoomPivotLocal = (4, 0, 30)).
        const double reach = 85.0;
        const double wheel = 21.6;
        const double pivotX = 4.0, pivotZ = 30.0;
        double relX = reach - pivotX;
        double relZ = wheel * 0.5 + 1.0 - pivotZ;

        double cp = Math.Cos(boomPitchRad), sp = Math.Sin(boomPitchRad);
        double px = relX * cp + relZ * sp + pivotX;
        double py = 0.0;
        double pz = -relX * sp + relZ * cp + pivotZ;

        double cs = Math.Cos(boomSlewRad), ss = Math.Sin(boomSlewRad);
        double sx = px * cs - py * ss;
        double sy = px * ss + py * cs;
        return new Vector3d(baseX + sx, baseY + sy, baseZ + pz);
    }

    static Vector3d[] BuildLigniteHubPath()
    {
        // Realistic mine coordinates (5000, 10000, 200): slewing -25..+25 deg at +5 deg pitch,
        // stepping down to -5 deg pitch, and returning +25..-25 deg (23 segments, self-overlapping terrace cut).
        const double baseX = 5000.0, baseY = 10000.0, baseZ = 200.0;
        var path = new List<Vector3d>(24);
        double deg = Math.PI / 180.0;
        for (int i = 0; i < 12; ++i) {
            double slew = (-25.0 + 50.0 * i / 11.0) * deg;
            path.Add(Bagger288HubCenter(baseX, baseY, baseZ, slew, 5.0 * deg));
        }
        for (int i = 0; i < 12; ++i) {
            double slew = (25.0 - 50.0 * i / 11.0) * deg;
            path.Add(Bagger288HubCenter(baseX, baseY, baseZ, slew, -5.0 * deg));
        }
        return path.ToArray();
    }

    static void Sweep(DMesh3 mesh, double diag, ulong seed, string id)
    {
        double volIn = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        row["vol_in"] = volIn;

        if (id == "canary-cube") {
            RunSweepCanary(mesh, diag);
            return;
        }
        if (id == "lignite-bucket-wheel") {
            RunLigniteBucketWheelCheck(mesh, diag, seed, volIn);
            return;
        }
        if (volIn <= 0.0) {
            skipped = true;
            refused = "non-positive input volume";
            return;
        }

        var rng = new Rng(seed);
        Vector3d uDir = rng.Unit();
        Vector3d vDir = rng.Unit();
        int guard = 0;
        while (Math.Abs(uDir.Dot(vDir)) > 0.85 && ++guard < 32)
            vDir = rng.Unit();
        double step = 0.25 * diag;
        Vector3d u = uDir * step;
        Vector3d v = vDir * step;
        var path = new[] { Vector3d.Zero, u, u + 0.4 * v, 0.2 * u + 0.4 * v };

        RunSweepAndVerify(mesh, path, diag, seed, volIn, 48, checkDeterminism: true);

        // Queue the 4 self-touching variants so the primary row stays first and each variant emits its own row.
        pendingTouchRows = BuildTouchVariantRows(mesh, diag, seed, id, volIn);
    }

    static List<Dictionary<string, object>> pendingTouchRows = null;

    static void FlushPendingSweepRows()
    {
        if (pendingTouchRows == null) return;
        foreach (var r in pendingTouchRows) {
            Console.WriteLine(System.Text.Json.JsonSerializer.Serialize(r));
            Console.Out.Flush();
        }
        pendingTouchRows = null;
    }

    static List<Dictionary<string, object>> BuildTouchVariantRows(DMesh3 mesh, double diag, ulong seed, string id, double volIn)
    {
        var list = new List<Dictionary<string, object>>(4);
        AxisAlignedBox3d bb = mesh.GetBounds();
        Vector3d vMinX = Vector3d.Zero, vMaxX = Vector3d.Zero;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(vid);
            if (p.x < minX) { minX = p.x; vMinX = p; }
            if (p.x > maxX) { maxX = p.x; vMaxX = p; }
        }
        Vector3d dVert = vMaxX - vMinX;
        bool exactCoinc = (vMinX + dVert) == vMaxX;
        double h = 1.5 * Math.Max(bb.Depth, 0.1 * diag);

        if (dVert.Length > 1e-6 * diag && exactCoinc) {
            list.Add(RunTouchVariantRow(id, "touch-cbridge-vert", mesh, new[] {
                Vector3d.Zero,
                new Vector3d(0, 0, h),
                new Vector3d(dVert.x, dVert.y, h),
                dVert
            }, diag, volIn, seed ^ 1UL));

            var twin = new DMesh3(mesh);
            var shifted = new DMesh3(mesh);
            MeshTransforms.Translate(shifted, dVert);
            MeshEditor.Append(twin, shifted);
            double volTwin = MeshMeasurements.VolumeArea(twin, twin.TriangleIndices(), twin.GetVertex).x;
            double dz = 0.5 * Math.Max(bb.Depth, 0.1 * diag);
            list.Add(RunTouchVariantRow(id, "touch-twin-extrude", twin, new[] {
                Vector3d.Zero,
                new Vector3d(0, 0, dz)
            }, diag, volTwin, seed ^ 2UL));
        }

        if (bb.Width > 1e-6 * diag) {
            list.Add(RunTouchVariantRow(id, "touch-cbridge-aabb", mesh, new[] {
                Vector3d.Zero,
                new Vector3d(0, 0, h),
                new Vector3d(bb.Width, 0, h),
                new Vector3d(bb.Width, 0, 0)
            }, diag, volIn, seed ^ 3UL));
        }

        if (bb.Width > 1e-6 * diag && bb.Height > 1e-6 * diag) {
            var twinBox = new DMesh3(mesh);
            var sBox = new DMesh3(mesh);
            MeshTransforms.Translate(sBox, new Vector3d(bb.Width, 0, 0));
            MeshEditor.Append(twinBox, sBox);
            double volTwinBox = MeshMeasurements.VolumeArea(twinBox, twinBox.TriangleIndices(), twinBox.GetVertex).x;
            list.Add(RunTouchVariantRow(id, "touch-twin-aabb-slide", twinBox, new[] {
                Vector3d.Zero,
                new Vector3d(0, 0.35 * bb.Height, 0)
            }, diag, volTwinBox, seed ^ 4UL));
            // Control for #3085: the same twin along a direction that is parallel to no axis.
            list.Add(RunTouchVariantRow(id, "touch-twin-aabb-generic", twinBox, new[] {
                Vector3d.Zero,
                new Vector3d(0.11, 0.31, 0.17) * bb.Height
            }, diag, volTwinBox, seed ^ 4UL));
        }

        int touchGt0 = 0, touchPure = 0, touchOk = 0;
        foreach (var tr in list) {
            if (tr.TryGetValue("verdict", out object vo) && (string)vo == "ok") touchOk++;
            if (tr.TryGetValue("contacts_gt0", out object cg) && cg is bool b && b) touchGt0++;
            if (tr.TryGetValue("pure_touch", out object pt) && pt is bool bp && bp) touchPure++;
        }
        row["touch_variants_run"] = list.Count;
        row["touch_variants_ok"] = touchOk;
        row["touch_contacts_gt0"] = touchGt0;
        row["touch_pure_contacts"] = touchPure;
        return list;
    }

    static Dictionary<string, object> RunTouchVariantRow(string id, string variant, DMesh3 mesh, Vector3d[] path, double diag, double volIn, ulong seed)
    {
        var r = new Dictionary<string, object> {
            ["id"] = id,
            ["module"] = sweepPlanes ? "sweep_planes" : "sweep",
            ["row_kind"] = "touch",
            ["variant"] = variant,
            ["tris_in"] = mesh.TriangleCount,
            ["verts_in"] = mesh.VertexCount,
            ["diag"] = diag,
            ["vol_in"] = volIn
        };
        var defs = new Dictionary<string, double>();
        try {
            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(1.0, budgetS)));
            var sw = Stopwatch.StartNew();
            var op = new ExactMeshSweptVolume(mesh, path) {
                SafeRounding = true,
                SimplifyFlatRegions = true,
                BatchSegments = 16,
                MaxCycleEntries = SweepMaxCycleEntries,
                Cancellation = cts.Token
            };
            SweepArm(op);
            List<ExactMeshBoolean> booleans = CollectSweepBooleans(op);
            bool ok = op.Compute();
            long ms = sw.ElapsedMilliseconds;
            r["sweep_ms"] = ms;
            r["phases"] = SweepPhases(booleans);
            NetCounts(op, r);
            r["sweep_status"] = op.Status.ToString();
            if (ms > 20000) defs["sweep_over_20s"] = ms / 1000.0;

            if (!ok) {
                r["sweep_error"] = Head(op.Error);
                bool isRefusal = op.Status == SweepStatus.BudgetExceeded || op.Status == SweepStatus.Cancelled
                    || op.Status == SweepStatus.NotClosed || op.Status == SweepStatus.InsideOut
                    || op.Status == SweepStatus.InvalidInput;
                if (!isRefusal) defs["sweep_failed"] = 1;
                r["defects"] = defs;
                r["verdict"] = defs.Count > 0 ? "defects" : "refused";
                if (isRefusal) r["refused"] = Head(op.Status + ": " + (op.Error ?? ""));
                return r;
            }

            DMesh3 res = op.Result;
            double volOut = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
            r["tris_out"] = res.TriangleCount;
            r["verts_out"] = res.VertexCount;
            r["cancelled_pairs"] = op.CancelledTrianglePairs;
            r["contacts"] = op.Contacts;
            r["contacts_gt0"] = op.Contacts > 0;
            r["rounding_clean"] = op.RoundingClean;
            r["vol_out"] = volOut;
            r["vol_ratio"] = volOut / Math.Max(1e-300, volIn);

            string notClean = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
            r["not_clean"] = Head(notClean);
            int crossings = -1;
            bool pureTouch = false;
            if (!string.IsNullOrEmpty(notClean)) {
                if (notClean == "self-intersections" || notClean.Contains("self-intersection")) {
                    crossings = SolidBooleanPipeline.CrossingTrianglesOfAll(res).Count;
                    pureTouch = op.RoundingClean && op.Contacts > 0 && ExactMeshBoolean.IsWindingClosed(res) && crossings == 0;
                }
                if (!pureTouch) defs["not_clean"] = 1;
            }
            r["crossings"] = crossings;
            r["pure_touch"] = pureTouch;
            if (volOut < volIn * (1.0 - 1e-6)) defs["volume_decreased"] = (volIn - volOut) / volIn;

            int mismatches = CheckInversePolylineOracle(mesh, path, res, diag, seed ^ 0x51A7BEEFUL, 48, out int checkedCount);
            r["oracle_checked"] = checkedCount;
            r["oracle_mismatches"] = mismatches;
            if (mismatches > 0) defs["oracle_mismatch"] = mismatches;

            if (ms < 2000) {
                var op2 = new ExactMeshSweptVolume(mesh, path) {
                    SafeRounding = true,
                    SimplifyFlatRegions = true,
                    BatchSegments = 16,
                    MaxCycleEntries = SweepMaxCycleEntries
                };
                SweepArm(op2);
                if (!op2.Compute() || res.TriangleCount != op2.Result.TriangleCount || !SamePositions(res, op2.Result))
                    defs["not_deterministic"] = 1;
            }
            r["defects"] = defs;
            r["verdict"] = defs.Count > 0 ? "defects" : "ok";
            return r;
        } catch (Exception e) {
            r["error"] = Head(e.GetType().Name + ": " + e.Message);
            r["defects"] = defs;
            r["verdict"] = "exception";
            return r;
        }
    }

    // module sweep_planes: the nets of the axis-parallel planes (the default of the library), module sweep: the same models and paths without them, whatever
    // the default is (internal, set by reflection)
    static void SweepArm(ExactMeshSweptVolume op)
    {
        var field = typeof(ExactMeshSweptVolume).GetField("MergePlanes", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        if (field == null && sweepPlanes) throw new InvalidOperationException("this library has no MergePlanes");
        field?.SetValue(op, sweepPlanes);
    }
    static bool sweepPlanes = false;

    // module sweep_planes: "planes looked at / replaced / failed / too oblique: triangles before>after, slivers"
    static void NetCounts(ExactMeshSweptVolume op, Dictionary<string, object> r)
    {
        const System.Reflection.BindingFlags all = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public;
        object net = sweepPlanes ? typeof(ExactMeshSweptVolume).GetField("LastPlaneNet", all)?.GetValue(op) : null;
        if (net == null) return;
        object N(string f) => net.GetType().GetField(f, all)?.GetValue(net);
        r["nets"] = $"{N("Planes")}/{N("PlanesReplaced")}/{N("PlanesFailed")}/{N("PlanesTooOblique")}: {N("TrianglesBefore")}>{N("TrianglesAfter")}, {N("Slivers")}";
    }

    // The hook is internal; reflection keeps the benchmark out of InternalsVisibleTo.
    static List<ExactMeshBoolean> CollectSweepBooleans(ExactMeshSweptVolume op)
    {
        var list = new List<ExactMeshBoolean>();
        var field = typeof(ExactMeshSweptVolume).GetField("BooleanCreatedHook", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        field.SetValue(op, new Action<ExactMeshBoolean>(list.Add));
        return list;
    }

    // "call/phase=ms" of every boolean phase of at least 100 ms; no geometry. sweep_ms minus the calls is work outside the boolean.
    static string SweepPhases(List<ExactMeshBoolean> booleans)
    {
        var parts = new List<string>();
        for (int i = 0; i < booleans.Count; ++i)
            foreach (var kv in booleans[i].PhaseMilliseconds) {
                double msValue = kv.Key.EndsWith("_us", StringComparison.Ordinal) ? kv.Value / 1000.0 : kv.Value;
                if (msValue >= 100.0)
                    parts.Add(i + "/" + kv.Key + "=" + msValue.ToString("F0", System.Globalization.CultureInfo.InvariantCulture));
            }
        return "calls=" + booleans.Count + " " + string.Join(" ", parts);
    }

    static void RunSweepCanary(DMesh3 cube, double diag)
    {
        var path = new[] { Vector3d.Zero, new Vector3d(2.0, 0.0, 0.0) };
        var sw = Stopwatch.StartNew();
        var op = new ExactMeshSweptVolume(cube, path) {
            SafeRounding = true,
            SimplifyFlatRegions = true,
            BatchSegments = 16,
            MaxCycleEntries = SweepMaxCycleEntries
        };
        SweepArm(op);
        bool ok = op.Compute();
        row["sweep_ms"] = sw.ElapsedMilliseconds;
        row["sweep_status"] = op.Status.ToString();
        if (!ok) { Defect("canary_failed", 1); return; }

        DMesh3 res = op.Result;
        double volOut = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
        row["tris_out"] = res.TriangleCount;
        row["verts_out"] = res.VertexCount;
        row["cancelled_pairs"] = op.CancelledTrianglePairs;
        row["contacts"] = op.Contacts;
        row["rounding_clean"] = op.RoundingClean;
        row["vol_out"] = volOut;
        row["vol_ratio"] = volOut;

        string notClean = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
        if (!string.IsNullOrEmpty(notClean) || !op.RoundingClean) {
            row["not_clean"] = Head(notClean);
            Defect("not_clean", 1);
        }
        double err = Math.Abs(volOut - 3.0);
        if (err > 1e-12)
            Defect("canary_volume_mismatch", err);

        var op2 = new ExactMeshSweptVolume(cube, path) {
            SafeRounding = true,
            SimplifyFlatRegions = true,
            BatchSegments = 16,
            MaxCycleEntries = SweepMaxCycleEntries
        };
        SweepArm(op2);
        if (!op2.Compute() || res.TriangleCount != op2.Result.TriangleCount || !SamePositions(res, op2.Result))
            Defect("not_deterministic", 1);
    }

    static void RunLigniteBucketWheelCheck(DMesh3 wheel, double diag, ulong seed, double volIn)
    {
        Vector3d[] path = BuildLigniteHubPath();
        row["segments"] = path.Length - 1;
        DMesh3 sweepRes = RunSweepAndVerify(wheel, path, diag, seed, volIn, 64, checkDeterminism: true);
        if (sweepRes == null)
            return;

        // Direct unrounded terrain-block subtraction via ToExactMesh() + ExactMeshBoolean(Difference).
        AxisAlignedBox3d sb = sweepRes.GetBounds();
        double pad = 5.0;
        DMesh3 terrain = MakeClosedBox(sb.Min.x - pad, sb.Min.y - pad, sb.Min.z - pad, sb.Max.x + pad, sb.Max.y + pad, sb.Center.z + 2.0);
        double volTerrainBefore = MeshMeasurements.VolumeArea(terrain, terrain.TriangleIndices(), terrain.GetVertex).x;
        row["terrain_vol_before"] = volTerrainBefore;

        var sw = Stopwatch.StartNew();
        var sweepOp = new ExactMeshSweptVolume(wheel, path) {
            SafeRounding = true,
            SimplifyFlatRegions = true,
            BatchSegments = 16,
            MaxCycleEntries = SweepMaxCycleEntries
        };
        SweepArm(sweepOp);
        ExactMesh exactSweep = sweepOp.ToExactMesh(out SweepStatus cycleSt, out string cycleErr);
        if (exactSweep == null) {
            row["subtract_status"] = cycleSt.ToString();
            row["subtract_error"] = Head(cycleErr);
            Defect("subtract_cycle_failed", 1);
            return;
        }
        ExactMeshBoolean lastDiff = null;
        DMesh3 cut = null;
        try {
            cut = ExactMesh.FromDMesh(terrain).Difference(exactSweep).Round(b => {
                b.SafeRounding = true;
                b.StrictRounding = true;
                b.SimplifyFlatRegions = true;
                lastDiff = b;
            });
        } catch (Exception e) {
            row["subtract_ms"] = sw.ElapsedMilliseconds;
            row["subtract_status"] = lastDiff != null ? lastDiff.Status.ToString() : "Exception";
            row["subtract_error"] = Head(e.Message);
            Defect("subtract_failed", 1);
            return;
        }
        row["subtract_ms"] = sw.ElapsedMilliseconds;
        row["subtract_status"] = lastDiff != null ? lastDiff.Status.ToString() : "Success";
        if (cut == null || (lastDiff != null && lastDiff.Status != ExactMeshBoolean.BooleanStatus.Success)) {
            row["subtract_error"] = Head(lastDiff?.Error);
            Defect("subtract_failed", 1);
            return;
        }

        double volTerrainAfter = MeshMeasurements.VolumeArea(cut, cut.TriangleIndices(), cut.GetVertex).x;
        double volRemoved = volTerrainBefore - volTerrainAfter;
        row["subtract_tris"] = cut.TriangleCount;
        row["terrain_vol_after"] = volTerrainAfter;
        row["vol_removed"] = volRemoved;
        string cutClean = MeshRobustRepair.NotCleanReason(cut, checkSelfIntersections: true);
        if (!string.IsNullOrEmpty(cutClean)) {
            bool pureTouch = lastDiff != null && lastDiff.RoundingClean && lastDiff.Contacts > 0 && ExactMeshBoolean.IsWindingClosed(cut) && !cutClean.Contains("self-intersection");
            if (!pureTouch) {
                row["subtract_not_clean"] = Head(cutClean);
                Defect("subtract_not_clean", 1);
            }
        }
        if (!(volRemoved > 0.0 && volTerrainAfter < volTerrainBefore))
            Defect("subtract_volume_invalid", volRemoved);
    }

    static DMesh3 RunSweepAndVerify(DMesh3 mesh, Vector3d[] path, double diag, ulong seed, double volIn, int probeCount, bool checkDeterminism)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(1.0, budgetS)));
        var sw = Stopwatch.StartNew();
        var op = new ExactMeshSweptVolume(mesh, path) {
            SafeRounding = true,
            SimplifyFlatRegions = true,
            BatchSegments = 16,
            MaxCycleEntries = SweepMaxCycleEntries,
            Cancellation = cts.Token
        };
        SweepArm(op);
        bool ok = op.Compute();
        long ms = sw.ElapsedMilliseconds;
        row["sweep_ms"] = ms;
        row["sweep_status"] = op.Status.ToString();
        if (ms > 20000)
            Defect("sweep_over_20s", ms / 1000.0);

        if (!ok) {
            if (op.Status == SweepStatus.BudgetExceeded || op.Status == SweepStatus.Cancelled
                || op.Status == SweepStatus.NotClosed || op.Status == SweepStatus.InsideOut
                || op.Status == SweepStatus.InvalidInput) {
                refused = op.Status + ": " + (op.Error ?? "");
                return null;
            }
            row["sweep_error"] = Head(op.Error);
            Defect("sweep_failed", 1);
            return null;
        }

        DMesh3 res = op.Result;
        double volOut = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
        row["tris_out"] = res.TriangleCount;
        row["verts_out"] = res.VertexCount;
        row["cancelled_pairs"] = op.CancelledTrianglePairs;
        row["contacts"] = op.Contacts;
        row["rounding_clean"] = op.RoundingClean;
        row["vol_out"] = volOut;
        row["vol_ratio"] = volOut / Math.Max(1e-300, volIn);

        string notClean = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
        if (!string.IsNullOrEmpty(notClean)) {
            bool pureTouch = op.RoundingClean && op.Contacts > 0 && ExactMeshBoolean.IsWindingClosed(res) && !notClean.Contains("self-intersection");
            if (!pureTouch) {
                row["not_clean"] = Head(notClean);
                Defect("not_clean", 1);
            }
        }
        if (volOut < volIn * (1.0 - 1e-6))
            Defect("volume_decreased", (volIn - volOut) / volIn);

        // Independent inverse-polyline point oracle (DMeshAABBTree3 + FastMeshWindingNumber).
        int mismatches = CheckInversePolylineOracle(mesh, path, res, diag, seed ^ 0x51A7BEEFUL, probeCount, out int checkedCount);
        row["oracle_checked"] = checkedCount;
        row["oracle_mismatches"] = mismatches;
        if (mismatches > 0)
            Defect("oracle_mismatch", mismatches);

        if (checkDeterminism && ms < 2000) {
            var op2 = new ExactMeshSweptVolume(mesh, path) {
                SafeRounding = true,
                SimplifyFlatRegions = true,
                BatchSegments = 16,
                MaxCycleEntries = SweepMaxCycleEntries
            };
            SweepArm(op2);
            if (!op2.Compute() || res.TriangleCount != op2.Result.TriangleCount || !SamePositions(res, op2.Result))
                Defect("not_deterministic", 1);
        }
        return res;
    }

    static int CheckInversePolylineOracle(DMesh3 tool, Vector3d[] path, DMesh3 result, double diag, ulong seed, int targetProbes, out int checkedCount)
    {
        var toolTree = new DMeshAABBTree3(tool, true);
        toolTree.FastWindingNumber(Vector3d.Zero);
        var resTree = new DMeshAABBTree3(result, true);
        resTree.FastWindingNumber(Vector3d.Zero);

        AxisAlignedBox3d rb = result.GetBounds();
        double margin = 2e-3 * diag;
        var rng = new Rng(seed);
        int mismatches = 0;
        checkedCount = 0;

        int tries = 0;
        while (checkedCount < targetProbes && tries < targetProbes * 20) {
            tries++;
            Vector3d x;
            if (tries % 2 == 0) {
                // Bias half the probes inside the result bounding box to cover interiors & cavities.
                x = new Vector3d(
                    rb.Min.x + rng.Uniform() * rb.Width,
                    rb.Min.y + rng.Uniform() * rb.Height,
                    rb.Min.z + rng.Uniform() * rb.Depth);
            } else {
                // Bias half near random path segment offsets.
                int seg = rng.Below(Math.Max(1, path.Length - 1));
                double t = rng.Uniform();
                Vector3d p = (path.Length > 1) ? (path[seg] * (1.0 - t) + path[seg + 1] * t) : path[0];
                AxisAlignedBox3d tb = tool.GetBounds();
                x = p + new Vector3d(
                    tb.Min.x + rng.Uniform() * tb.Width,
                    tb.Min.y + rng.Uniform() * tb.Height,
                    tb.Min.z + rng.Uniform() * tb.Depth);
            }

            // Skip probes close to the result boundary where 1-ULP rounding could disagree.
            double dRes = Math.Sqrt(resTree.FindNearestTriangle(x, out double dSq) >= 0 ? dSq : double.MaxValue);
            if (dRes < margin)
                continue;

            bool nearToolBoundary = false;
            bool expected = false;
            for (int k = 0; k < path.Length; ++k) {
                Vector3d q = x - path[k];
                int tid = toolTree.FindNearestTriangle(q, out double tdSq);
                if (tid >= 0 && Math.Sqrt(tdSq) < margin) { nearToolBoundary = true; break; }
                if (toolTree.FastWindingNumber(q) > 0.5)
                    expected = true;
            }
            if (nearToolBoundary)
                continue;

            // If not inside any endpoint pose, sample along each inverse segment against toolTree.
            if (!expected) {
                for (int k = 0; k < path.Length - 1 && !nearToolBoundary && !expected; ++k) {
                    Vector3d a = x - path[k];
                    Vector3d b = x - path[k + 1];
                    Vector3d dir = b - a;
                    double len = dir.Length;
                    if (len == 0.0) continue;
                    // Ray-hit check against tool surface + fine samples for deep interior safety.
                    var ray = new Ray3d(a, dir / len);
                    int hit = toolTree.FindNearestHitTriangle(ray, len);
                    if (hit >= 0) {
                        expected = true;
                        break;
                    }
                    // Skip segment near-miss grazing rays close to tool boundary.
                    int samples = Math.Max(4, Math.Min(16, (int)Math.Ceiling(len / Math.Max(margin, 1e-12))));
                    for (int s = 1; s < samples; ++s) {
                        Vector3d q = a + dir * (s / (double)samples);
                        int tid = toolTree.FindNearestTriangle(q, out double tdSq);
                        if (tid >= 0 && Math.Sqrt(tdSq) < margin) { nearToolBoundary = true; break; }
                    }
                }
            }
            if (nearToolBoundary)
                continue;

            bool actual = resTree.FastWindingNumber(x) > 0.5;
            checkedCount++;
            if (expected != actual)
                mismatches++;
        }
        return mismatches;
    }
}
