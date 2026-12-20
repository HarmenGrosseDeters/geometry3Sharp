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

            // 12. 2^k scale invariance on difference
            {
                double baseRelVol = double.NaN;
                int baseTris = -1;
                bool invOk = true;
                foreach (int k in new[] { -10, -3, 0, 3, 10 }) {
                    double s = Math.Pow(2.0, k);
                    string sStr = s.ToString("R", CultureInfo.InvariantCulture);
                    string hStr = (2.0 * s).ToString("R", CultureInfo.InvariantCulture);
                    string rStr = (0.25 * s).ToString("R", CultureInfo.InvariantCulture);
                    string csg = $"difference() {{ cube([{sStr},{sStr},{sStr}], center=true); cylinder(h={hStr}, r={rStr}, center=true, $fn=32); }}";
                    EvalResult r = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                    double normVol = r.Volume / (s * s * s);
                    if (double.IsNaN(baseRelVol)) { baseRelVol = normVol; baseTris = r.Triangles; }
                    else if (r.Status != EvalStatus.Ok || !r.Clean || r.Triangles != baseTris || Math.Abs(normVol - baseRelVol) > 1e-12) {
                        invOk = false;
                        break;
                    }
                }
                Check("scale_invariance_2k", invOk, $"baseTris={baseTris} normVol={baseRelVol}");
            }

            // 13. Determinism
            {
                string csg = "difference() { cube([20,20,20], center=true); cylinder(h=30, r=5, center=true, $fn=48); }";
                EvalResult r1 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                EvalResult r2 = new CsgEvaluator().Evaluate(CsgParser.ParseAll(csg));
                Check("determinism", r1.Status == r2.Status && r1.Triangles == r2.Triangles && r1.Vertices == r2.Vertices && r1.Volume == r2.Volume, $"tris={r1.Triangles} vol={r1.Volume}");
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

            Console.WriteLine($"SELFTEST OVERALL: {(failures.Count == 0 ? "PASS" : $"FAIL ({failures.Count})")}");
            return failures.Count == 0 ? 0 : 1;
        }
    }
}
