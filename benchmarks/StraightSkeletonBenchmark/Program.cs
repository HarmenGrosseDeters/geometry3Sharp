// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using g3;
using g3.Clipper2;
using geometry3Sharp.Tests;

namespace StraightSkeletonBenchmark
{
    static class Program
    {
        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            if (args.Length == 0) {
                Console.Error.WriteLine("Usage:");
                Console.Error.WriteLine("  canary");
                Console.Error.WriteLine("  slice-run <meshPath> <modelId> <maxSectionsPerModel> <checkPow2Mod>");
                return 2;
            }

            if (args[0] == "canary")
                return RunCanary();

            if (args[0] == "slice-run" && args.Length >= 5) {
                string meshPath = args[1];
                string modelId = args[2];
                int maxSections = int.Parse(args[3], CultureInfo.InvariantCulture);
                int pow2MaxVerts = int.Parse(args[4], CultureInfo.InvariantCulture);
                return RunMeshSlices(meshPath, modelId, maxSections, pow2MaxVerts);
            }

            Console.Error.WriteLine($"Unknown arguments: {string.Join(" ", args)}");
            return 2;
        }

        static DMesh3 BuildSteppedHollowTower()
        {
            var mesh = new DMesh3();
            int[] AddRing(double s, double z) => new[] {
                mesh.AppendVertex(new Vector3d(-s, -s, z)),
                mesh.AppendVertex(new Vector3d( s, -s, z)),
                mesh.AppendVertex(new Vector3d( s,  s, z)),
                mesh.AppendVertex(new Vector3d(-s,  s, z))
            };
            void AddStrip(int[] rA, int[] rB) {
                for (int k = 0; k < 4; ++k) {
                    int kn = (k + 1) & 3;
                    mesh.AppendTriangle(rA[k], rA[kn], rB[kn]);
                    mesh.AppendTriangle(rA[k], rB[kn], rB[k]);
                }
            }
            int[] r0 = AddRing(10.0, 0.0);
            int[] r1 = AddRing(10.0, 10.0);
            int[] r2 = AddRing(6.0, 10.0);
            int[] r3 = AddRing(6.0, 20.0);
            int[] r4 = AddRing(4.0, 20.0);
            int[] r5 = AddRing(4.0, 0.0);
            AddStrip(r0, r1); AddStrip(r1, r2); AddStrip(r2, r3);
            AddStrip(r3, r4); AddStrip(r4, r5); AddStrip(r5, r0);
            return mesh;
        }

        static int RunCanary()
        {
            DMesh3 tower = BuildSteppedHollowTower();
            double[] zs = { 5.0, 15.0 };
            int checkedCount = 0;
            foreach (double z in zs) {
                List<GeneralPolygon2d> polys = ExtractCleanSlicePolygons(tower, z);
                if (polys.Count != 1 || polys[0].Holes.Count != 1) {
                    Console.Error.WriteLine($"Canary failed: expected 1 polygon with 1 hole at z={z}, got {polys.Count} polys.");
                    return 1;
                }
                GeneralPolygon2d p = polys[0];
                PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(p);
                if (!full.Ok) {
                    Console.Error.WriteLine($"Canary FullRoof refused at z={z}: {full.Status} {full.FailureReason}");
                    return 1;
                }
                StraightSkeletonJudge.Verdict vf = StraightSkeletonJudge.JudgeRoof(p, full, PolygonRoofMode.FullRoof);
                if (!vf.Passed) {
                    Console.Error.WriteLine($"Canary FullRoof WRONG at z={z}: {vf.Summary()}");
                    return 1;
                }
                double bw = full.Skeleton.MaxSkeletonTime * 0.4;
                PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(p, bw);
                if (!bevel.Ok) {
                    Console.Error.WriteLine($"Canary Bevel refused at z={z}: {bevel.Status} {bevel.FailureReason}");
                    return 1;
                }
                StraightSkeletonJudge.Verdict vb = StraightSkeletonJudge.JudgeRoof(p, bevel, PolygonRoofMode.Bevel, bw);
                if (!vb.Passed) {
                    Console.Error.WriteLine($"Canary Bevel WRONG at z={z}: {vb.Summary()}");
                    return 1;
                }
                StraightSkeletonJudge.Verdict vp = StraightSkeletonJudge.JudgeScalePow2BitIdentical(p, PolygonRoofMode.FullRoof);
                if (!vp.Passed) {
                    Console.Error.WriteLine($"Canary 2^k failed at z={z}: {vp.Summary()}");
                    return 1;
                }
                checkedCount++;
            }
            Console.WriteLine($"CANARY PASS ({checkedCount} stepped hollow tower sections verified with FullRoof, Bevel, and 2^k bit-identity).");
            return 0;
        }

        static DMesh3 LoadCompactMesh(string path, out string error)
        {
            error = null;
            var builder = new DMesh3Builder();
            IOReadResult res;
            try {
                res = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
            } catch (Exception ex) {
                error = $"{ex.GetType().Name}: {ex.Message}";
                return null;
            }
            if (res.code != IOCode.Ok || builder.Meshes == null || builder.Meshes.Count == 0) {
                error = $"ReadFile failed ({res.code}): {res.message}";
                return null;
            }
            DMesh3 merged;
            if (builder.Meshes.Count == 1) {
                merged = new DMesh3(builder.Meshes[0], true, false, false, false);
            } else {
                merged = new DMesh3();
                var editor = new MeshEditor(merged);
                foreach (DMesh3 sub in builder.Meshes) {
                    if (sub == null || sub.TriangleCount == 0) continue;
                    editor.AppendMesh(sub);
                }
                merged = new DMesh3(merged, true, false, false, false);
            }
            if (merged.TriangleCount == 0) {
                error = "empty mesh";
                return null;
            }
            foreach (int vid in merged.VertexIndices()) {
                Vector3d v = merged.GetVertex(vid);
                if (!MathUtil.IsFinite(v.x) || !MathUtil.IsFinite(v.y) || !MathUtil.IsFinite(v.z)) {
                    error = "non-finite mesh coordinates";
                    return null;
                }
            }
            return merged;
        }

        static List<GeneralPolygon2d> ExtractCleanSlicePolygons(DMesh3 mesh, double z)
        {
            var result = new List<GeneralPolygon2d>();
            var iso = new MeshIsoCurves(mesh, p => p.z - z);
            iso.Compute();
            DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(iso.Graph);

            var rawLoops = new List<Polygon2d>();
            foreach (DCurve3 loop in curves.Loops) {
                var pts = new List<Vector2d>(loop.VertexCount);
                for (int i = 0; i < loop.VertexCount; ++i) {
                    Vector3d v = loop.GetVertex(i);
                    Vector2d p = new Vector2d(v.x == 0.0 ? 0.0 : v.x, v.y == 0.0 ? 0.0 : v.y);
                    if (pts.Count == 0 || pts[pts.Count - 1].x != p.x || pts[pts.Count - 1].y != p.y)
                        pts.Add(p);
                }
                while (pts.Count > 1 && pts[0].x == pts[pts.Count - 1].x && pts[0].y == pts[pts.Count - 1].y)
                    pts.RemoveAt(pts.Count - 1);
                if (pts.Count < 3) continue;
                var poly = new Polygon2d(pts.ToArray());
                if (Math.Abs(poly.SignedArea) == 0.0) continue;
                rawLoops.Add(poly);
            }
            if (rawLoops.Count == 0) return result;

            // Resolve raw loops via Clipper2 Union(EvenOdd) into clean, non-overlapping nested GeneralPolygon2d outlines
            Clipper2Result resolved = Clipper2Polygons.BooleanPaths(
                ClipType.Union,
                rawLoops,
                Array.Empty<Polygon2d>(),
                new Clipper2Options { FillRule = FillRule.EvenOdd });

            if (!resolved.Ok || resolved.Polygons == null)
                return result;

            // Remove any exact duplicate consecutive points or 180-degree foldbacks from Clipper2 output
            for (int i = 0; i < resolved.Polygons.Count; ++i) {
                GeneralPolygon2d cleaned = CleanGeneralPolygon(resolved.Polygons[i]);
                if (cleaned != null)
                    result.Add(cleaned);
            }
            return result;
        }

        static GeneralPolygon2d CleanGeneralPolygon(GeneralPolygon2d src)
        {
            if (src == null || src.Outer == null) return null;
            Polygon2d outer = CleanRing(src.Outer);
            if (outer == null) return null;
            var gp = new GeneralPolygon2d(outer);
            if (src.Holes != null) {
                for (int h = 0; h < src.Holes.Count; ++h) {
                    Polygon2d hole = CleanRing(src.Holes[h]);
                    if (hole != null)
                        gp.AddHole(hole, bCheckContainment: false, bCheckOrientation: false);
                }
            }
            return gp;
        }

        static Polygon2d CleanRing(Polygon2d ring)
        {
            if (ring == null || ring.VertexCount < 3) return null;
            var pts = new List<Vector2d>(ring.VertexCount);
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d p = ring[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y)) return null;
                p = new Vector2d(p.x == 0.0 ? 0.0 : p.x, p.y == 0.0 ? 0.0 : p.y);
                if (pts.Count == 0 || pts[pts.Count - 1].x != p.x || pts[pts.Count - 1].y != p.y)
                    pts.Add(p);
            }
            while (pts.Count > 1 && pts[0].x == pts[pts.Count - 1].x && pts[0].y == pts[pts.Count - 1].y)
                pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3) return null;
            return new Polygon2d(pts.ToArray());
        }

        static int CountReflexVertices(GeneralPolygon2d poly)
        {
            int count = 0;
            void CountRing(Polygon2d r, bool expectCCW) {
                int m = r.VertexCount;
                double area = r.SignedArea;
                bool isCCW = area > 0.0;
                int wantSign = (isCCW == expectCCW) ? 1 : -1;
                for (int i = 0; i < m; ++i) {
                    Vector2d a = r[(i - 1 + m) % m], b = r[i], c = r[(i + 1) % m];
                    int o = ExactPredicates.Orient2d(a, b, c) * wantSign;
                    if (o < 0) count++;
                }
            }
            CountRing(poly.Outer, true);
            if (poly.Holes != null) {
                for (int h = 0; h < poly.Holes.Count; ++h)
                    CountRing(poly.Holes[h], false);
            }
            return count;
        }

        static int RunMeshSlices(string meshPath, string modelId, int maxSections, int pow2MaxVerts)
        {
            DMesh3 mesh = LoadCompactMesh(meshPath, out string loadErr);
            if (mesh == null) {
                Console.Error.WriteLine($"LOAD_ERROR {modelId}: {loadErr}");
                return 0;
            }

            AxisAlignedBox3d bounds = mesh.GetBounds();
            double zSpan = bounds.Max.z - bounds.Min.z;
            if (!(zSpan > 0.0) || !MathUtil.IsFinite(zSpan))
                return 0;

            // Deterministic slice fractions spanning the height of the 3D model
            double[] fracs = { 0.23, 0.50, 0.77, 0.35, 0.65 };
            int emitted = 0;

            for (int fi = 0; fi < fracs.Length && emitted < maxSections; ++fi) {
                double z = bounds.Min.z + fracs[fi] * zSpan;
                List<GeneralPolygon2d> polys = ExtractCleanSlicePolygons(mesh, z);
                if (polys.Count == 0) continue;

                // Pick the polygon with the largest absolute area (deterministic tie-break by vertex count then index)
                int bestIdx = 0;
                double bestArea = Math.Abs(polys[0].Area);
                for (int i = 1; i < polys.Count; ++i) {
                    double a = Math.Abs(polys[i].Area);
                    if (a > bestArea) { bestArea = a; bestIdx = i; }
                }

                GeneralPolygon2d poly = polys[bestIdx];
                int vCount = poly.VertexCount;
                int holes = poly.Holes != null ? poly.Holes.Count : 0;
                int reflex = CountReflexVertices(poly);
                string sliceTag = $"z{fracs[fi]:0.00}_p{bestIdx}";

                // Evaluate FullRoof
                var swFull = Stopwatch.StartNew();
                PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(poly);
                swFull.Stop();
                double fullMs = swFull.Elapsed.TotalMilliseconds;

                string fullOutcome;
                string fullStatus = full.Status.ToString();
                string fullReason = full.FailureReason ?? "";
                string skelStatus = full.Skeleton != null ? full.Skeleton.Status.ToString() : "None";
                string skelReason = full.Skeleton != null ? (full.Skeleton.FailureReason ?? "") : "";
                long workSteps = full.Skeleton != null ? full.Skeleton.WorkSteps : 0;

                if (full.Ok) {
                    StraightSkeletonJudge.Verdict vf = StraightSkeletonJudge.JudgeRoof(poly, full, PolygonRoofMode.FullRoof);
                    if (vf.Passed) {
                        fullOutcome = "right";
                    } else {
                        fullOutcome = "wrong";
                        fullReason = vf.Summary();
                    }
                } else {
                    // Even if roof refused, verify skeleton wasn't wrong if skeleton claimed Success
                    if (full.Skeleton != null && full.Skeleton.Ok) {
                        StraightSkeletonJudge.Verdict sv = StraightSkeletonJudge.JudgeSkeleton(poly, full.Skeleton);
                        if (!sv.Passed) {
                            fullOutcome = "wrong";
                            fullReason = "SkeletonClaimedSuccessButWrong: " + sv.Summary();
                        } else {
                            fullOutcome = "refused";
                        }
                    } else {
                        fullOutcome = "refused";
                    }
                }

                // Evaluate Bevel (35% of max skeleton time if available, else 5% of min bbox extent)
                double bevelW;
                if (full.Skeleton != null && full.Skeleton.Ok && full.Skeleton.MaxSkeletonTime > 0.0) {
                    bevelW = full.Skeleton.MaxSkeletonTime * 0.35;
                } else {
                    AxisAlignedBox2d pb = poly.Bounds;
                    bevelW = 0.05 * Math.Min(pb.Width, pb.Height);
                }

                var swBevel = Stopwatch.StartNew();
                PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(poly, bevelW);
                swBevel.Stop();
                double bevelMs = swBevel.Elapsed.TotalMilliseconds;

                string bevelOutcome;
                string bevelStatus = bevel.Status.ToString();
                string bevelReason = bevel.FailureReason ?? "";
                if (bevel.Ok) {
                    StraightSkeletonJudge.Verdict vb = StraightSkeletonJudge.JudgeRoof(poly, bevel, PolygonRoofMode.Bevel, bevelW);
                    if (vb.Passed) {
                        bevelOutcome = "right";
                    } else {
                        bevelOutcome = "wrong";
                        bevelReason = vb.Summary();
                    }
                } else {
                    if (bevel.Skeleton != null && bevel.Skeleton.Ok) {
                        StraightSkeletonJudge.Verdict svb = StraightSkeletonJudge.JudgeSkeleton(poly, bevel.Skeleton, bevelW);
                        if (!svb.Passed) {
                            bevelOutcome = "wrong";
                            bevelReason = "BevelSkeletonWrong: " + svb.Summary();
                        } else {
                            bevelOutcome = "refused";
                        }
                    } else {
                        bevelOutcome = "refused";
                    }
                }

                // Check 2^k bit-identity when within vertex cap and FullRoof succeeded
                bool pow2Checked = false;
                bool pow2Passed = true;
                string pow2Err = "";
                if (fullOutcome == "right" && vCount <= pow2MaxVerts) {
                    pow2Checked = true;
                    StraightSkeletonJudge.Verdict vp = StraightSkeletonJudge.JudgeScalePow2BitIdentical(
                        poly, PolygonRoofMode.FullRoof, 0.0, 1.0, new[] { -10, 10 });
                    pow2Passed = vp.Passed;
                    if (!pow2Passed) {
                        pow2Err = vp.Summary();
                        fullOutcome = "wrong";
                        fullReason = "Pow2Mismatch: " + pow2Err;
                    }
                }

                var row = new Dictionary<string, object> {
                    ["model_id"] = modelId,
                    ["mesh_tris"] = mesh.TriangleCount,
                    ["slice_tag"] = sliceTag,
                    ["vertex_count"] = vCount,
                    ["hole_count"] = holes,
                    ["reflex_count"] = reflex,
                    ["work_steps"] = workSteps,
                    ["full_outcome"] = fullOutcome,
                    ["full_status"] = fullStatus,
                    ["full_reason"] = fullReason,
                    ["skel_status"] = skelStatus,
                    ["skel_reason"] = skelReason,
                    ["full_ms"] = Math.Round(fullMs, 3),
                    ["bevel_outcome"] = bevelOutcome,
                    ["bevel_status"] = bevelStatus,
                    ["bevel_reason"] = bevelReason,
                    ["bevel_ms"] = Math.Round(bevelMs, 3),
                    ["pow2_checked"] = pow2Checked,
                    ["pow2_passed"] = pow2Passed
                };
                Console.WriteLine(JsonSerializer.Serialize(row));
                emitted++;
            }

            return 0;
        }
    }
}
