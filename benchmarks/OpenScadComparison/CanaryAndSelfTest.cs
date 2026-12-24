// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace OpenScadComparison
{
    public static class CanaryAndSelfTest
    {
        public static int RunCanary()
        {
            int[] fns = { 16, 32, 64, 128 };
            double cubeSide = 20.0, cylR = 5.0;
            double continuousExact = cubeSide * cubeSide * cubeSide - Math.PI * cylR * cylR * cubeSide;
            Console.WriteLine($"Canary: cube([20,20,20], center=true) - cylinder(h=30, r=5, center=true, $fn=N)");
            Console.WriteLine($"Continuous analytic limit: {continuousExact.ToString("F7", CultureInfo.InvariantCulture)}");
            Console.WriteLine("| $fn | Volume (g3) | Analytic V_N | Rel diff | Clean | Time (ms) |");
            Console.WriteLine("|---:|---:|---:|---:|:---:|---:|");

            bool allOk = true;
            foreach (int fn in fns) {
                string csg = $@"
difference() {{
    cube([20, 20, 20], center = true);
    cylinder(h = 30, r = 5, center = true, $fn = {fn});
}}";
                var eval = new CsgEvaluator { DefaultFn = fn };
                EvalResult r = eval.Evaluate(CsgParser.ParseAll(csg));
                double polyCylArea = 0.5 * fn * cylR * cylR * Math.Sin(2.0 * Math.PI / fn);
                double analyticVN = cubeSide * cubeSide * cubeSide - polyCylArea * cubeSide;
                double relDiff = double.IsFinite(r.Volume) ? Math.Abs(r.Volume - analyticVN) / analyticVN : double.NaN;
                bool ok = r.Status == EvalStatus.Ok && r.Clean && double.IsFinite(relDiff) && relDiff <= 1e-6;
                allOk &= ok;
                Console.WriteLine($"| {fn} | {r.Volume.ToString("F7", CultureInfo.InvariantCulture)} | {analyticVN.ToString("F7", CultureInfo.InvariantCulture)} | {relDiff.ToString("E3", CultureInfo.InvariantCulture)} | {(r.Clean ? "yes" : "NO (" + r.NotCleanReason + ")")} | {r.ElapsedMs} |");
            }
            Console.WriteLine($"CANARY OVERALL: {(allOk ? "PASS" : "FAIL")}");
            return allOk ? 0 : 1;
        }

        public static int RunSelfTest()
        {
            var failures = new List<string>();
            void Check(string name, bool cond, string detail = "")
            {
                Console.WriteLine($"[{(cond ? "PASS" : "FAIL")}] {name}{(detail == "" ? "" : " -- " + detail)}");
                if (!cond) failures.Add($"{name}: {detail}");
            }

            // 1. union + multmatrix translation
            {
                string csg = "union() { cube([2, 2, 2], center = true); multmatrix([[1,0,0,1],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { cube([2, 2, 2], center = true); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("union+multmatrix", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 12.0) < 1e-9, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 2. intersection
            {
                string csg = "intersection() { cube([2, 2, 2], center = true); multmatrix([[1,0,0,1],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { cube([2, 2, 2], center = true); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("intersection", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 4.0) < 1e-9, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 3. reflection multmatrix (det < 0) reverses winding properly
            {
                string csg = "multmatrix([[-1,0,0,5],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { cube([2, 3, 4], center = false); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("reflection_det_neg", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 24.0) < 1e-9, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 4. hull of two separated unit cubes -> volume 1 + 1 + 4 = 6
            {
                string csg = "hull() { cube([1, 1, 1], center = false); multmatrix([[1,0,0,5],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { cube([1, 1, 1], center = false); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("hull", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 6.0) < 1e-9, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 5. convex minkowski of [0,2]^3 and [0,1]^3 -> [0,3]^3 = volume 27
            {
                string csg = "minkowski() { cube([2, 2, 2], center = false); cube([1, 1, 1], center = false); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("minkowski_convex", r.Status == EvalStatus.Ok && r.Clean && r.MinkowskiOps == 1 && Math.Abs(r.Volume - 27.0) < 1e-9, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 6. non-convex minkowski -> explicitly unsupported (never approximated or silently dropped!)
            {
                string csg = "minkowski() { difference() { cube([4, 4, 4]); multmatrix([[1,0,0,1],[0,1,0,1],[0,0,1,-1],[0,0,0,1]]) { cube([2, 2, 6]); } } cube([1, 1, 1]); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("minkowski_non_convex_unsupported", r.Status == EvalStatus.Unsupported && r.UnsupportedCounts.ContainsKey("minkowski_non_convex"), $"status={r.Status} msg={r.Message}");
            }

            // 7. genuinely unsupported nodes (text, surface, projection) counted strictly, never dropped silently
            {
                string csg = "union() { cube([2,2,2]); surface(file=\"h.dat\"); projection() { cube([1,1,1]); } linear_extrude(height=5) { text(\"hi\"); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("unsupported_counted_strictly",
                    r.Status == EvalStatus.Unsupported
                    && r.UnsupportedCounts.GetValueOrDefault("surface") == 1
                    && r.UnsupportedCounts.GetValueOrDefault("projection") == 1
                    && r.UnsupportedCounts.GetValueOrDefault("text") == 1,
                    $"status={r.Status} counts={string.Join(",", r.UnsupportedCounts.Select(kv => $"{kv.Key}:{kv.Value}"))}");
            }

            // 8. modifiers (* disable, % background, # debug)
            {
                string csg = "union() { cube([2, 2, 2]); *text(\"skip\"); %sphere(r=5); #cube([1,1,1]); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("modifiers",
                    r.Status == EvalStatus.Ok && r.DisabledCount == 1 && r.BackgroundCount == 1 && r.DebugCount == 1 && Math.Abs(r.Volume - 8.0) < 1e-9,
                    $"status={r.Status} dis={r.DisabledCount} bg={r.BackgroundCount} dbg={r.DebugCount} vol={r.Volume}");
            }

            // 9. leaf mesh loading (identical tessellation path)
            {
                string tmpDir = Path.Combine(Path.GetTempPath(), "g3_csg_leaf_selftest_" + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(tmpDir);
                try {
                    DMesh3 leafBox = CsgEvaluator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 4, 5));
                    StandardMeshWriter.WriteMesh(Path.Combine(tmpDir, "leaf_0.g3mesh"), leafBox, WriteOptions.Defaults);
                    string csg = "cube([1, 1, 1]);"; // overridden by leaf_0.g3mesh (3x4x5 = 60)
                    EvalResult r = new CsgEvaluator { LeafDirectory = tmpDir }.Evaluate(CsgParser.ParseAll(csg));
                    Check("leaf_override_identical_tessellation", r.Status == EvalStatus.Ok && r.LeafCount == 1 && r.MissingLeaves == 0 && Math.Abs(r.Volume - 60.0) < 1e-9, $"vol={r.Volume}");
                } finally {
                    Directory.Delete(tmpDir, recursive: true);
                }
            }

            // 10. polyhedron (tetrahedron with OpenSCAD CW outward face order)
            {
                string csg = "polyhedron(points=[[0,0,0],[1,0,0],[0,1,0],[0,0,1]], faces=[[0,1,2],[0,3,1],[1,3,2],[2,3,0]]);";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("polyhedron_tetrahedron", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - (1.0 / 6.0)) < 1e-12, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 11. singular multmatrix rejected
            {
                string csg = "multmatrix([[0,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { cube([1,1,1]); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("singular_multmatrix_rejected", r.Status == EvalStatus.Failed, $"status={r.Status} msg={r.Message}");
            }

            // 12. 2^k scale invariance across difference, minkowski, offset, linear_extrude, and rotate_extrude
            {
                string[] templates = {
                    "difference() { cube([{s},{s},{s}], center=true); cylinder(h={h2}, r={r}, center=true, $fn=32); }",
                    "minkowski() { cube([{s},{s},{s}], center=false); cube([{r},{r},{r}], center=false); }",
                    "linear_extrude(height={s}) { offset(delta={r}) { square([{s},{s}], center=true); } }",
                    "rotate_extrude($fn=24) { multmatrix([[1,0,0,{s}],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { square([{r},{s}]); } }",
                };
                bool invOk = true;
                string invDetail = "";
                for (int ti = 0; ti < templates.Length && invOk; ++ti) {
                    double baseRelVol = double.NaN;
                    int baseTris = -1;
                    foreach (int k in new[] { -10, -3, 0, 3, 10 }) {
                        double s = Math.Pow(2.0, k);
                        string sStr = s.ToString("R", CultureInfo.InvariantCulture);
                        string hStr = (2.0 * s).ToString("R", CultureInfo.InvariantCulture);
                        string rStr = (0.25 * s).ToString("R", CultureInfo.InvariantCulture);
                        string csg = templates[ti].Replace("{s}", sStr).Replace("{h2}", hStr).Replace("{r}", rStr);
                        EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                        double normVol = r.Volume / (s * s * s);
                        if (double.IsNaN(baseRelVol)) { baseRelVol = normVol; baseTris = r.Triangles; }
                        else if (r.Status != EvalStatus.Ok || !r.Clean || r.Triangles != baseTris || Math.Abs(normVol - baseRelVol) / Math.Abs(baseRelVol) > 1e-6) {
                            invOk = false;
                            invDetail = $"tpl={ti} k={k} status={r.Status} clean={r.Clean} tris={r.Triangles}/{baseTris} normVol={normVol}/{baseRelVol}";
                            break;
                        }
                    }
                }
                Check("scale_invariance_2k", invOk, invDetail == "" ? "4 ops x 5 scales" : invDetail);
            }

            // 13. Determinism (exact vertex and triangle equality)
            {
                string csg = "difference() { cube([20,20,20], center=true); cylinder(h=30, r=5, center=true, $fn=48); }";
                EvalResult r1 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                EvalResult r2 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                bool exactEq = r1.Status == r2.Status && r1.Triangles == r2.Triangles && r1.Vertices == r2.Vertices && r1.Volume == r2.Volume;
                if (exactEq && r1.Mesh != null && r2.Mesh != null) {
                    foreach (int vid in r1.Mesh.VertexIndices()) {
                        if (r1.Mesh.GetVertex(vid) != r2.Mesh.GetVertex(vid)) { exactEq = false; break; }
                    }
                    foreach (int tid in r1.Mesh.TriangleIndices()) {
                        if (r1.Mesh.GetTriangle(tid) != r2.Mesh.GetTriangle(tid)) { exactEq = false; break; }
                    }
                }
                Check("determinism", exactEq, $"tris={r1.Triangles} vol={r1.Volume}");
            }

            // 14. linear_extrude straight square
            {
                string csg = "linear_extrude(height=10) { square([4, 3], center=true); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("linear_extrude_square", r.Status == EvalStatus.Ok && r.Clean && r.ExtrudeOps == 1 && Math.Abs(r.Volume - 120.0) < 1e-6, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume}");
            }

            // 15. linear_extrude center + 2D difference (ring with hole via Clipper2Polygons)
            {
                int fn = 32;
                double outerA = 0.5 * fn * 16.0 * Math.Sin(2.0 * Math.PI / fn);
                double innerA = 0.5 * fn * 4.0 * Math.Sin(2.0 * Math.PI / fn);
                double expected = (outerA - innerA) * 5.0;
                string csg = $"linear_extrude(height=5, center=true) {{ difference() {{ circle(r=4, $fn={fn}); circle(r=2, $fn={fn}); }} }}";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("linear_extrude_2d_difference_hole", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - expected) / expected < 1e-6, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume} exp={expected}");
            }

            // 16. linear_extrude with 2D offset(delta=...)
            {
                string csg = "linear_extrude(height=2) { offset(delta=1) { square([4, 4], center=true); } }"; // -> 6x6x2 = 72
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("linear_extrude_2d_offset", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 72.0) < 1e-6, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 17. linear_extrude with polygon(points, paths) hole
            {
                string csg = "linear_extrude(height=3) { polygon(points=[[0,0],[10,0],[10,10],[0,10],[3,3],[7,3],[7,7],[3,7]], paths=[[0,1,2,3],[4,5,6,7]]); }"; // (100 - 16) * 3 = 252
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("linear_extrude_polygon_hole", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 252.0) < 1e-6, $"status={r.Status} clean={r.Clean} vol={r.Volume}");
            }

            // 18. linear_extrude with twist (ContourLoftStack; MinimumArea diagonal converges to Cavalieri volume 40.0 as slices grows)
            {
                string csg16 = "linear_extrude(height=10, twist=90, slices=16) { square([2, 2], center=true); }";
                string csg32 = "linear_extrude(height=10, twist=90, slices=32) { square([2, 2], center=true); }";
                EvalResult r16 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg16));
                EvalResult r32 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg32));
                Check("linear_extrude_twist",
                    r16.Status == EvalStatus.Ok && r16.Clean && r32.Status == EvalStatus.Ok && r32.Clean
                    && Math.Abs(r32.Volume - 40.0) < Math.Abs(r16.Volume - 40.0)
                    && Math.Abs(r32.Volume - 40.0) < 1.0,
                    $"v16={r16.Volume:F4} v32={r32.Volume:F4}");
            }

            // 19. linear_extrude with scale (ContourLoftStack frustum)
            {
                double expected = (16.0 + 4.0 + Math.Sqrt(16.0 * 4.0)) * 10.0 / 3.0; // 93.333333
                string csg = "linear_extrude(height=10, scale=[0.5, 0.5]) { square([4, 4], center=true); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("linear_extrude_scale", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - expected) / expected < 1e-6, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume} exp={expected} msg={r.Message}");
            }

            // 20. rotate_extrude off-axis pipe (Curve3Axis3RevolveGenerator)
            {
                int fn = 32;
                double outerA = 0.5 * fn * 49.0 * Math.Sin(2.0 * Math.PI / fn);
                double innerA = 0.5 * fn * 25.0 * Math.Sin(2.0 * Math.PI / fn);
                double expected = (outerA - innerA) * 4.0;
                string csg = $"rotate_extrude($fn={fn}) {{ multmatrix([[1,0,0,5],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) {{ square([2, 4]); }} }}";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("rotate_extrude_off_axis_pipe", r.Status == EvalStatus.Ok && r.Clean && r.RevolveOps == 1 && Math.Abs(r.Volume - expected) / expected < 1e-5, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume} exp={expected} msg={r.Message}");
            }

            // 21. rotate_extrude touching Z-axis (x == 0 pole welding)
            {
                int fn = 32;
                double expected = 0.5 * fn * 9.0 * Math.Sin(2.0 * Math.PI / fn) * 5.0;
                string csg = $"rotate_extrude($fn={fn}) {{ square([3, 5]); }}";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("rotate_extrude_axis_touching", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - expected) / expected < 1e-6, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume} exp={expected} msg={r.Message}");
            }

            // 22. rotate_extrude negative X -> explicitly unsupported
            {
                string csg = "rotate_extrude($fn=16) { square([4, 2], center=true); }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("rotate_extrude_negative_x_unsupported", r.Status == EvalStatus.Unsupported && r.UnsupportedCounts.ContainsKey("rotate_extrude_negative_x"), $"status={r.Status} msg={r.Message}");
            }

            // 23. F1: translated minkowski applies translation once (not k times)
            {
                string csg = "multmatrix([[1,0,0,10],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) { minkowski() { cube([2, 2, 2], center = false); cube([1, 1, 1], center = false); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                AxisAlignedBox3d bb = r.Mesh != null ? MeshRepairMetrics.TriangleBounds(r.Mesh) : AxisAlignedBox3d.Zero;
                Check("minkowski_translated_bounds",
                    r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 27.0) < 1e-9
                    && Math.Abs(bb.Min.x - 10.0) < 1e-9 && Math.Abs(bb.Max.x - 13.0) < 1e-9,
                    $"status={r.Status} vol={r.Volume} minX={bb.Min.x} maxX={bb.Max.x}");
            }

            // 24. F2.1: offset(r = undef, delta = 2, chamfer = false) still offsets square(4) to 8x8
            {
                string csg = "linear_extrude(height=1) { offset(r = undef, delta = 2, chamfer = false) { square([4, 4], center=true); } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("offset_r_undef_uses_delta", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 64.0) < 1e-6, $"status={r.Status} vol={r.Volume}");
            }

            // 25. F2.2: scale([2,2,1]) offset(delta=1) square(10) -> offset local 12x12 then scale -> 24x24x1 = 576 (not 22x22 = 484)
            {
                string csg = "linear_extrude(height=1) { multmatrix([[2,0,0,0],[0,2,0,0],[0,0,1,0],[0,0,0,1]]) { offset(delta = 1) { square([10, 10], center=true); } } }";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("offset_local_before_multmatrix", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 576.0) < 1e-4, $"status={r.Status} vol={r.Volume}");
            }

            // 26. F2.1: cylinder(d=undef, r=2) and polyhedron(faces=undef, triangles=...) work cleanly
            {
                string csgCyl = "cylinder(h=5, d=undef, r=2, $fn=32);";
                double expected = 0.5 * 32 * 4.0 * Math.Sin(2.0 * Math.PI / 32) * 5.0;
                EvalResult rc = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csgCyl));
                string csgPoly = "polyhedron(points=[[0,0,0],[1,0,0],[0,1,0],[0,0,1]], faces=undef, triangles=[[0,1,2],[0,3,1],[1,3,2],[2,3,0]]);";
                EvalResult rp = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csgPoly));
                Check("undef_fallback_cylinder_polyhedron",
                    rc.Status == EvalStatus.Ok && Math.Abs(rc.Volume - expected) / expected < 1e-6
                    && rp.Status == EvalStatus.Ok && Math.Abs(rp.Volume - (1.0 / 6.0)) < 1e-12,
                    $"cyl={rc.Status}/{rc.Volume} poly={rp.Status}/{rp.Volume}");
            }

            // 27. F3.1 & F3.4: short-circuited intersection does not desync leaf IDs, and missing leaf fails closed
            {
                string tmpDir = Path.Combine(Path.GetTempPath(), "g3_csg_leaf_sync_" + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(tmpDir);
                try {
                    // Pre-order leaves: leaf_0=1x1x1, leaf_1=1x1x1 (difference is empty -> intersection short-circuits leaf_2!),
                    // leaf_2=9x9x9 (decoy if desynced), leaf_3=3x4x5 (volume 60).
                    StandardMeshWriter.WriteMesh(Path.Combine(tmpDir, "leaf_0.g3mesh"), CsgEvaluator.MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)), WriteOptions.Defaults);
                    StandardMeshWriter.WriteMesh(Path.Combine(tmpDir, "leaf_1.g3mesh"), CsgEvaluator.MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)), WriteOptions.Defaults);
                    StandardMeshWriter.WriteMesh(Path.Combine(tmpDir, "leaf_2.g3mesh"), CsgEvaluator.MakeBox(Vector3d.Zero, new Vector3d(9, 9, 9)), WriteOptions.Defaults);
                    StandardMeshWriter.WriteMesh(Path.Combine(tmpDir, "leaf_3.g3mesh"), CsgEvaluator.MakeBox(Vector3d.Zero, new Vector3d(3, 4, 5)), WriteOptions.Defaults);
                    string csg = "union() { intersection() { difference() { cube([1,1,1]); cube([1,1,1]); } cube([1,1,1]); } cube([2,2,2]); }";
                    EvalResult r = new CsgEvaluator { LeafDirectory = tmpDir }.Evaluate(CsgParser.ParseAll(csg));
                    bool okSync = r.Status == EvalStatus.Ok && Math.Abs(r.Volume - 60.0) < 1e-9;

                    // Remove leaf_3 -> must fail closed (never silently fall back to procedural cube([2,2,2])!)
                    File.Delete(Path.Combine(tmpDir, "leaf_3.g3mesh"));
                    EvalResult rMiss = new CsgEvaluator { LeafDirectory = tmpDir }.Evaluate(CsgParser.ParseAll(csg));
                    Check("leaf_sync_and_missing_fail_closed",
                        okSync && rMiss.Status == EvalStatus.Failed && rMiss.MissingLeaves == 1,
                        $"sync={r.Status}/{r.Volume} miss={rMiss.Status}/{rMiss.MissingLeaves}");
                } finally {
                    Directory.Delete(tmpDir, recursive: true);
                }
            }

            // 28. F5.1: small-scale rotate_extrude (2^-45) does not collapse onto Z-axis
            {
                double s = Math.Pow(2.0, -45);
                string sStr = s.ToString("R", CultureInfo.InvariantCulture);
                string csg = $"rotate_extrude($fn=24) {{ multmatrix([[1,0,0,{sStr}],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) {{ square([{sStr},{sStr}]); }} }}";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("rotate_extrude_tiny_scale_2m45", r.Status == EvalStatus.Ok && r.Clean && r.Volume > 0.0, $"status={r.Status} clean={r.Clean} vol={r.Volume:E3}");
            }

            // 29. F5.2 & F5.3: non-finite dimensions and excessive $fn rejected cleanly
            {
                EvalResult rFn = new CsgEvaluator().Evaluate(CsgParser.ParseAll("sphere(r=1, $fn=1000000000);"));
                DMesh3 rNan = CsgEvaluator.MakeCylinderZ(double.NaN, 1, 1, 16, false);
                Check("bounds_and_fn_cap_guards", rFn.Status == EvalStatus.Failed && rNan == null, $"fnStatus={rFn.Status} nanCylNull={rNan == null}");
            }

            // 30. F5.4: concave L-shaped polyhedron prism (ear clipping gives exact volume 3.0)
            {
                string csg = "polyhedron(" +
                    "points=[[0,0,0],[2,0,0],[2,1,0],[1,1,0],[1,2,0],[0,2,0],[0,0,1],[2,0,1],[2,1,1],[1,1,1],[1,2,1],[0,2,1]]," +
                    "faces=[[0,1,2,3,4,5],[11,10,9,8,7,6],[0,6,7,1],[1,7,8,2],[2,8,9,3],[3,9,10,4],[4,10,11,5],[5,11,6,0]]);";
                EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("polyhedron_concave_l_prism", r.Status == EvalStatus.Ok && r.Clean && Math.Abs(r.Volume - 3.0) < 1e-9, $"status={r.Status} clean={r.Clean} reason={r.NotCleanReason} vol={r.Volume} msg={r.Message}");
            }

            // 31. Parser node depth cap (MaxDepth succeeds, MaxDepth + 1 throws FormatException)
            {
                static string NestGroups(int depth)
                {
                    var sb = new System.Text.StringBuilder(depth * 10 + 16);
                    for (int i = 0; i < depth; ++i) sb.Append("group(){");
                    sb.Append("cube();");
                    for (int i = 0; i < depth; ++i) sb.Append('}');
                    return sb.ToString();
                }
                bool atCapOk = CsgParser.ParseAll(NestGroups(CsgParser.MaxDepth)).Count == 1;
                bool overCapThrows = false;
                try { CsgParser.ParseAll(NestGroups(CsgParser.MaxDepth + 1)); }
                catch (FormatException) { overCapThrows = true; }
                Check("parser_node_depth_cap", atCapOk && overCapThrows, $"atCapOk={atCapOk} overCapThrows={overCapThrows}");
            }

            // 32. Parser array value depth cap and token count cap
            {
                static string NestArray(int depth)
                {
                    var sb = new System.Text.StringBuilder(depth * 2 + 16);
                    sb.Append("x(a=");
                    for (int i = 0; i < depth; ++i) sb.Append('[');
                    sb.Append('1');
                    for (int i = 0; i < depth; ++i) sb.Append(']');
                    sb.Append(");");
                    return sb.ToString();
                }
                bool arrAtCapOk = CsgParser.ParseAll(NestArray(CsgParser.MaxDepth - 1)).Count == 1;
                bool arrOverCapThrows = false;
                try { CsgParser.ParseAll(NestArray(CsgParser.MaxDepth)); }
                catch (FormatException) { arrOverCapThrows = true; }

                bool tokenOverCapThrows = false;
                try { CsgParser.ParseAll(new string(';', CsgParser.MaxTokens + 1)); }
                catch (FormatException) { tokenOverCapThrows = true; }
                Check("parser_array_depth_and_token_cap",
                    arrAtCapOk && arrOverCapThrows && tokenOverCapThrows,
                    $"arrAtCapOk={arrAtCapOk} arrOverCapThrows={arrOverCapThrows} tokenOverCapThrows={tokenOverCapThrows}");
            }

            // 33. CLI --eval file-size cap (Program.MaxCsgFileBytes)
            {
                string tmpFile = Path.Combine(Path.GetTempPath(), "g3_csg_oversize_" + Guid.NewGuid().ToString("N") + ".csg");
                try {
                    using (var fs = new FileStream(tmpFile, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                        fs.SetLength(Program.MaxCsgFileBytes + 1);
                    int rc = Program.Main(new[] { "--eval", tmpFile });
                    Check("eval_file_size_cap", rc == 2, $"rc={rc}");
                } finally {
                    if (File.Exists(tmpFile)) File.Delete(tmpFile);
                }
            }

            // 34. #3155: UV spheres for $fn = 8..64 are exactly convex and match the hull Minkowski path bit-for-bit
            {
                static bool MeshesBitEqual(DMesh3 a, DMesh3 b, double invScale = 1.0)
                {
                    if (a == null || b == null || a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount ||
                        a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID)
                        return false;
                    foreach (int vid in a.VertexIndices()) {
                        if (!b.IsVertex(vid))
                            return false;
                        Vector3d p = a.GetVertex(vid);
                        Vector3d q = b.GetVertex(vid) * invScale;
                        if (BitConverter.DoubleToInt64Bits(p.x) != BitConverter.DoubleToInt64Bits(q.x) ||
                            BitConverter.DoubleToInt64Bits(p.y) != BitConverter.DoubleToInt64Bits(q.y) ||
                            BitConverter.DoubleToInt64Bits(p.z) != BitConverter.DoubleToInt64Bits(q.z))
                            return false;
                    }
                    foreach (int tid in a.TriangleIndices()) {
                        if (!b.IsTriangle(tid) || a.GetTriangle(tid) != b.GetTriangle(tid))
                            return false;
                    }
                    return true;
                }

                bool allConvex = true, allCsgBitEq = true, allExactBitEq = true;
                string failDetail = "";
                DMesh3 unitBox = CsgEvaluator.MakeBox(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5));
                var exactSampleFns = new HashSet<int> { 8, 12, 15, 16, 20, 24, 32, 48, 64 };
                for (int fn = 8; fn <= 64; ++fn) {
                    EvalResult rSphere = new CsgEvaluator().Evaluate(CsgParser.ParseAll($"sphere(r=3, $fn={fn});"));
                    if (rSphere.Status != EvalStatus.Ok || !rSphere.Clean || !ConvexHull3.IsClosedMeshConvex(rSphere.Mesh, out _)) {
                        allConvex = false;
                        if (failDetail == "") failDetail = $"non-convex at fn={fn}";
                        break;
                    }
                    if (!exactSampleFns.Contains(fn))
                        continue;

                    EvalResult rDirect = new CsgEvaluator().Evaluate(CsgParser.ParseAll($"minkowski() {{ sphere(r=3, $fn={fn}); cube([1, 1, 1], center=true); }}"));
                    EvalResult rHull = new CsgEvaluator().Evaluate(CsgParser.ParseAll($"minkowski() {{ hull() {{ sphere(r=3, $fn={fn}); }} cube([1, 1, 1], center=true); }}"));
                    if (rDirect.Status != EvalStatus.Ok || rHull.Status != EvalStatus.Ok || !rDirect.Clean || !rHull.Clean ||
                        rDirect.MinkowskiOps != 1 || rHull.MinkowskiOps != 1 || !MeshesBitEqual(rDirect.Mesh, rHull.Mesh)) {
                        allCsgBitEq = false;
                        if (failDetail == "") failDetail = $"csg minkowski mismatch at fn={fn} ({rDirect.Status}/{rHull.Status})";
                        break;
                    }

                    var pts = rSphere.Mesh.VertexIndices().Select(vid => rSphere.Mesh.GetVertex(vid)).ToList();
                    DMesh3 hullMesh = ConvexHull3.Compute(pts);
                    var opDirect = new ExactMeshMinkowskiSum(rSphere.Mesh, unitBox);
                    var opHull = new ExactMeshMinkowskiSum(hullMesh, unitBox);
                    if (!opDirect.Compute() || !opHull.Compute() ||
                        opDirect.ExecutionPath != ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex ||
                        opHull.ExecutionPath != ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex ||
                        !opDirect.RoundingClean || !opHull.RoundingClean ||
                        opDirect.ExactVolumeNumerator != opHull.ExactVolumeNumerator ||
                        opDirect.ExactVolumeDenominator != opHull.ExactVolumeDenominator ||
                        !MeshesBitEqual(opDirect.Result, opHull.Result)) {
                        allExactBitEq = false;
                        if (failDetail == "") failDetail = $"exact minkowski mismatch at fn={fn}";
                        break;
                    }
                }

                // 2^k scaling bit-identity at fn=16 (vertices and triangle split invariant under exact power-of-2 radius scaling).
                bool pow2Ok = true;
                DMesh3 sBase = new CsgEvaluator().Evaluate(CsgParser.ParseAll("sphere(r=3, $fn=16);")).Mesh;
                foreach (int k in new[] { -6, 6 }) {
                    double rScaled = 3.0 * ExactPoint3.ScaleB(1.0, k);
                    double inv = ExactPoint3.ScaleB(1.0, -k);
                    EvalResult rs = new CsgEvaluator().Evaluate(CsgParser.ParseAll($"sphere(r={rScaled.ToString("R", CultureInfo.InvariantCulture)}, $fn=16);"));
                    if (rs.Status != EvalStatus.Ok || !rs.Clean || !ConvexHull3.IsClosedMeshConvex(rs.Mesh, out _) || !MeshesBitEqual(sBase, rs.Mesh, inv)) {
                        pow2Ok = false;
                        if (failDetail == "") failDetail = $"pow2 mismatch at k={k}";
                        break;
                    }
                }

                Check("uv_sphere_convex_diagonals_fn8_64",
                    allConvex && allCsgBitEq && allExactBitEq && pow2Ok,
                    failDetail == "" ? "fn=8..64 convex, 9 sample fns Csg+Exact bit-identical, pow2 k=-6/6 ok" : failDetail);
            }

            Console.WriteLine($"SELFTEST OVERALL: {(failures.Count == 0 ? "PASS" : $"FAIL ({failures.Count})")}");
            return failures.Count == 0 ? 0 : 1;
        }
    }
}
