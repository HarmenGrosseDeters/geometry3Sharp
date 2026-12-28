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
    internal static class GeneratedShapeSearchV2
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        static DMesh3 RotateEuler(DMesh3 src, double degX, double degY, double degZ)
        {
            double rx = degX * Math.PI / 180.0, ry = degY * Math.PI / 180.0, rz = degZ * Math.PI / 180.0;
            var q = Quaterniond.AxisAngleR(Vector3d.AxisZ, rz) *
                    Quaterniond.AxisAngleR(Vector3d.AxisY, ry) *
                    Quaterniond.AxisAngleR(Vector3d.AxisX, rx);
            return GeneratedShapeSearch.Transform(src, p => q * p);
        }

        static DMesh3 PermuteTris(DMesh3 src, int seed)
        {
            var dst = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>();
            foreach (int v in src.VertexIndices()) map[v] = dst.AppendVertex(src.GetVertex(v));
            var list = new List<Index3i>();
            foreach (int t in src.TriangleIndices()) { Index3i f = src.GetTriangle(t); list.Add(new Index3i(map[f.a], map[f.b], map[f.c])); }
            var rng = new Random(seed * 7919 + 31);
            for (int i = list.Count - 1; i > 0; i--) { int j = rng.Next(i + 1); (list[i], list[j]) = (list[j], list[i]); }
            foreach (var f in list) dst.AppendTriangle(f);
            return dst;
        }

        // Single convex edge among coplanar faces (specifically stresses append_flat_vertex_cells).
        static DMesh3 MakeSingleConvexEdgeCoplanarTop(double angleDeg, double size = 10.0)
        {
            // Box [0,size]^3 with top split into 4 quads sharing center vertex (hx, hy, size),
            // where only the front half of the center line is lifted by a small angleDeg.
            double hx = 0.5 * size, hy = 0.5 * size;
            double dz = hy * Math.Tan(angleDeg * Math.PI / 180.0);
            var m = new DMesh3(false, false, false, false);
            var vb = new int[3, 3];
            var vt = new int[3, 3];
            double[] xs = { 0, hx, size };
            double[] ys = { 0, hy, size };
            for (int ix = 0; ix < 3; ix++) {
                for (int iy = 0; iy < 3; iy++) {
                    double z = (ix == 1 && iy == 0) ? size + dz : size;
                    vb[ix, iy] = m.AppendVertex(new Vector3d(xs[ix], ys[iy], 0));
                    vt[ix, iy] = m.AppendVertex(new Vector3d(xs[ix], ys[iy], z));
                }
            }
            for (int ix = 0; ix < 2; ix++) {
                for (int iy = 0; iy < 2; iy++) {
                    m.AppendTriangle(vt[ix, iy], vt[ix + 1, iy], vt[ix + 1, iy + 1]);
                    m.AppendTriangle(vt[ix, iy], vt[ix + 1, iy + 1], vt[ix, iy + 1]);
                    m.AppendTriangle(vb[ix, iy], vb[ix + 1, iy + 1], vb[ix + 1, iy]);
                    m.AppendTriangle(vb[ix, iy], vb[ix, iy + 1], vb[ix + 1, iy + 1]);
                }
            }
            for (int i = 0; i < 2; i++) {
                m.AppendTriangle(vb[i, 0], vb[i + 1, 0], vt[i + 1, 0]); m.AppendTriangle(vb[i, 0], vt[i + 1, 0], vt[i, 0]);
                m.AppendTriangle(vb[i + 1, 2], vb[i, 2], vt[i, 2]); m.AppendTriangle(vb[i + 1, 2], vt[i, 2], vt[i + 1, 2]);
                m.AppendTriangle(vb[0, i + 1], vb[0, i], vt[0, i]); m.AppendTriangle(vb[0, i + 1], vt[0, i], vt[0, i + 1]);
                m.AppendTriangle(vb[2, i], vb[2, i + 1], vt[2, i + 1]); m.AppendTriangle(vb[2, i], vt[2, i + 1], vt[2, i]);
            }
            return m;
        }

        // Standard closed Möbius strip with `twists` half-twists (odd = non-orientable one-sided sheet).
        static DMesh3 MakeMobiusTwists(int segs, int twists, double R = 6.0, double w = 1.6)
        {
            var m = new DMesh3(false, false, false, false);
            int[] lo = new int[segs], hi = new int[segs];
            for (int i = 0; i < segs; i++) {
                double u = 2.0 * Math.PI * i / segs;
                double half = 0.5 * twists * u;
                double cu = Math.Cos(u), su = Math.Sin(u);
                double ch = Math.Cos(half), sh = Math.Sin(half);
                lo[i] = m.AppendVertex(new Vector3d((R - w * ch) * cu, (R - w * ch) * su, -w * sh));
                hi[i] = m.AppendVertex(new Vector3d((R + w * ch) * cu, (R + w * ch) * su, w * sh));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                bool flip = (i == segs - 1) && ((twists & 1) == 1);
                int jb = flip ? hi[0] : lo[j];
                int jt = flip ? lo[0] : hi[j];
                m.AppendTriangle(lo[i], jb, jt);
                m.AppendTriangle(lo[i], jt, hi[i]);
            }
            return m;
        }

        static DMesh3 MakeSpikyStarSheet(int points = 6, double rOut = 8.0, double rIn = 1.5)
        {
            var m = new DMesh3(false, false, false, false);
            int ctr = m.AppendVertex(new Vector3d(0, 0, 0));
            int n = 2 * points;
            int[] ring = new int[n];
            for (int i = 0; i < n; i++) {
                double ang = Math.PI * i / points;
                double r = (i % 2 == 0) ? rOut : rIn;
                ring[i] = m.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), 0));
            }
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(ctr, ring[i], ring[j]);
            }
            return m;
        }

        static DMesh3 MakeFourFinCrossSheet()
        {
            var m = new DMesh3(false, false, false, false);
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(0, 10, 0));
            Vector3d[] dirs = { new Vector3d(-5, 0, 0), new Vector3d(5, 0, 0), new Vector3d(0, 0, 5), new Vector3d(0, 0, -5) };
            foreach (var d in dirs) {
                int p0 = m.AppendVertex(d);
                int p1 = m.AppendVertex(d + new Vector3d(0, 10, 0));
                m.AppendTriangle(a, b, p1);
                m.AppendTriangle(a, p1, p0);
            }
            return m;
        }

        static DMesh3 MakeDoubleCavityBox()
        {
            var m = GeneratedShapeSearch.MakeBox(0, 0, 0, 12, 12, 12);
            var c1 = GeneratedShapeSearch.MakeBox(2, 2, 2, 10, 10, 10); c1.ReverseOrientation();
            var c2 = GeneratedShapeSearch.MakeBox(4, 4, 4, 8, 8, 8);
            MeshEditor.Append(m, c1);
            MeshEditor.Append(m, c2);
            return m;
        }

        public static int Run(string outJsonl, string sliceDir)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outJsonl)));
            if (!string.IsNullOrEmpty(sliceDir)) Directory.CreateDirectory(sliceDir);

            var counts = new Dictionary<string, int>();
            int total = 0, silentWrong = 0, refused = 0, timeouts = 0, errors = 0, invDiffs = 0, slitCount = 0, contactCases = 0;

            using var writer = new StreamWriter(outJsonl, append: false);

            (string verdict, double vol, MeshMiteredOffset.OffsetStatus status) RunAbs(
                string category, string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode,
                double absDist, double miterLimit, double scaleFactor = 1.0,
                (string bv, double bvol, MeshMiteredOffset.OffsetStatus bst)? compareTo = null,
                bool exportSliceIfNotable = true)
            {
                total++;
                var row = new Dictionary<string, object> {
                    ["category"] = category,
                    ["case"] = name,
                    ["mode"] = mode.ToString(),
                    ["distance"] = absDist,
                    ["miter_limit"] = miterLimit,
                    ["tris"] = mesh.TriangleCount,
                };
                string verdict;
                double vol = 0.0;
                var status = MeshMiteredOffset.OffsetStatus.InvalidInput;
                try {
                    using var cts = new CancellationTokenSource(45000);
                    var sw = Stopwatch.StartNew();
                    var op = new MeshMiteredOffset {
                        Mesh = new DMesh3(mesh),
                        Mode = mode,
                        Distance = absDist,
                        MiterLimit = miterLimit,
                        SafeRounding = true,
                        SimplifyFlatRegions = true,
                        Cancellation = cts.Token,
                    };
                    bool ok = op.Compute();
                    row["ms"] = sw.ElapsedMilliseconds;
                    status = op.Status;
                    row["status"] = status.ToString();
                    row["contacts"] = op.Contacts;
                    row["rounding_clean"] = op.RoundingClean;
                    row["slit_to_sheet"] = op.SlitToSheet;
                    if (op.Contacts > 0) contactCases++;
                    if (op.SlitToSheet) slitCount++;

                    bool expectedOk = status == MeshMiteredOffset.OffsetStatus.Success || status == MeshMiteredOffset.OffsetStatus.Empty;
                    if (ok != expectedOk) {
                        verdict = "silent-wrong";
                        row["judge_reasons"] = $"status-contract: Compute()={ok} Status={status}";
                    } else if (status == MeshMiteredOffset.OffsetStatus.Empty) {
                        var j = MiteredIndependentJudge.VerifyEmpty(mesh, mode, absDist, miterLimit, op.Result);
                        row["max_interior_depth_d"] = j.MaxInteriorDepthOverD;
                        verdict = j.Passed ? "empty-ok" : "silent-wrong";
                        if (!j.Passed) row["judge_reasons"] = j.Summary;
                    } else if (status == MeshMiteredOffset.OffsetStatus.Success) {
                        if (op.Result == null || op.Result.TriangleCount == 0) {
                            verdict = "silent-wrong";
                            row["judge_reasons"] = "status-contract: Success with null/empty result";
                        } else {
                            row["res_tris"] = op.Result.TriangleCount;
                            var j = MiteredIndependentJudge.VerifySuccess(mesh, op.Result, mode, absDist, miterLimit);
                            vol = j.TotalSignedVolume;
                            row["signed_vol"] = vol;
                            row["res_comps"] = j.ResultComponents;
                            row["min_surf_d"] = double.IsFinite(j.MinSurfDistOverD) ? j.MinSurfDistOverD : -1.0;
                            row["max_surf_d"] = j.MaxSurfDistOverD;
                            row["crossings"] = j.CrossingPairs;
                            row["coplanar_overlaps"] = j.CoplanarOverlapPairs;
                            row["g3_not_clean"] = MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true);
                            if (!j.Passed) {
                                verdict = "silent-wrong";
                                row["judge_reasons"] = j.Summary;
                                if (exportSliceIfNotable && !string.IsNullOrEmpty(sliceDir)) {
                                    string safe = name.Replace('/', '_').Replace(' ', '_').Replace('=', '-');
                                    Program.ExportSliceJson(mesh, op.Result, absDist, mode.ToString(), name, "silent-wrong", j, Path.Combine(sliceDir, $"{safe}.json"));
                                }
                            } else {
                                verdict = "ok";
                                if (op.SlitToSheet && exportSliceIfNotable && !string.IsNullOrEmpty(sliceDir)) {
                                    string safe = name.Replace('/', '_').Replace(' ', '_').Replace('=', '-');
                                    Program.ExportSliceJson(mesh, op.Result, absDist, mode.ToString(), name, "slit-to-sheet", j, Path.Combine(sliceDir, $"{safe}.json"));
                                }
                            }
                        }
                    } else if (status == MeshMiteredOffset.OffsetStatus.Cancelled) {
                        verdict = "timeout";
                        row["error"] = Program.Head(op.Error);
                    } else {
                        verdict = "refused";
                        row["error"] = Program.Head(op.Error, 280);
                    }

                    if (compareTo.HasValue && verdict != "silent-wrong") {
                        var (bv, bvol, bst) = compareTo.Value;
                        bool baseOk = bv == "ok" || bv == "empty-ok";
                        bool curOk = verdict == "ok" || verdict == "empty-ok";
                        if (baseOk != curOk) {
                            row["invariance_diff"] = $"status {bv}({bst}) vs {verdict}({status})";
                            invDiffs++;
                        } else if (bv == "ok" && verdict == "ok" && bvol > 0 && vol > 0) {
                            double expVol = bvol * scaleFactor * scaleFactor * scaleFactor;
                            double relDiff = Math.Abs(vol - expVol) / Math.Max(1e-300, expVol);
                            row["invariance_vol_rel_diff"] = relDiff;
                            if (relDiff > 1e-3) {
                                row["invariance_diff"] = string.Format(ci, "volume rel diff {0:G4} > 1e-3", relDiff);
                                invDiffs++;
                            }
                        }
                    }
                } catch (Exception e) {
                    verdict = "error";
                    row["error"] = Program.Head(e.GetType().Name + ": " + e.Message, 280);
                }
                row["verdict"] = verdict;
                counts[verdict] = counts.GetValueOrDefault(verdict) + 1;
                if (verdict == "silent-wrong") silentWrong++;
                else if (verdict == "refused") refused++;
                else if (verdict == "timeout") timeouts++;
                else if (verdict == "error") errors++;
                writer.WriteLine(JsonSerializer.Serialize(row));
                writer.Flush();
                if (verdict == "silent-wrong" || verdict == "error" || verdict == "refused" || row.ContainsKey("invariance_diff"))
                    Console.WriteLine($"[GEN2 {verdict}] {category}/{name}: {row.GetValueOrDefault("judge_reasons", row.GetValueOrDefault("invariance_diff", row.GetValueOrDefault("error", "")))}");
                return (verdict, vol, status);
            }

            // 1. Turned copies at IDENTICAL absolute d
            var turnBase = new (string name, DMesh3 mesh, bool open)[] {
                ("cube", GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10), false),
                ("lblock", GeneratedShapeSearch.MakeLBlock(), false),
                ("wedge20", GeneratedShapeSearch.MakeAcuteWedge(20), false),
                ("star5", GeneratedShapeSearch.MakeStarPrism(5, 10, 4, 8), false),
                ("hub6_0.5", GeneratedShapeSearch.MakeHubBox(6, 0.5, alternating: true), false),
                ("closed_tube", GeneratedShapeSearch.MakeClosedTube(16, 6, 3.5, 10), false),
                ("bent_sheet", GeneratedShapeSearch.MakeBentStripSheet(new List<Vector2d> { new Vector2d(0, 0), new Vector2d(6, 0), new Vector2d(10, 5) }, 8), true),
            };
            var xforms = new (string tag, Func<DMesh3, DMesh3> fn, double scale)[] {
                ("rot17_31_53", m => RotateEuler(m, 17, 31, 53), 1.0),
                ("rot37_71.9_113", m => RotateEuler(m, 37, 71.9, 113), 1.0),
                ("mirror_x", m => GeneratedShapeSearch.Transform(m, p => new Vector3d(-p.x, p.y, p.z), flipWinding: true), 1.0),
                ("scale_2m10", m => GeneratedShapeSearch.Transform(m, p => p * Math.ScaleB(1.0, -10)), Math.ScaleB(1.0, -10)),
                ("scale_2p10", m => GeneratedShapeSearch.Transform(m, p => p * Math.ScaleB(1.0, 10)), Math.ScaleB(1.0, 10)),
                ("scale_0.37", m => GeneratedShapeSearch.Transform(m, p => p * 0.37), 0.37),
                ("utm_shift", m => GeneratedShapeSearch.Transform(m, p => p + new Vector3d(5e5, 5.6e6, 300)), 1.0),
                ("perm1", m => PermuteTris(m, 1), 1.0),
                ("perm2", m => PermuteTris(m, 2), 1.0),
            };
            foreach (var (sname, smesh, isOpen) in turnBase) {
                double baseD = 0.02 * smesh.CachedBounds.DiagonalLength;
                var modes = isOpen ? new[] { MeshMiteredOffset.OffsetModes.DoubleSided }
                    : new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided };
                foreach (var mode in modes) {
                    foreach (double ml in new[] { 1.2, 2.0, 4.0 }) {
                        var b = RunAbs("turned_abs_d", $"{sname}_orig_{mode}_ml{ml}", smesh, mode, baseD, ml);
                        foreach (var (tag, fn, sc) in xforms)
                            RunAbs("turned_abs_d", $"{sname}_{tag}_{mode}_ml{ml}", fn(smesh), mode, baseD * sc, ml, scaleFactor: sc, compareTo: b);
                    }
                }
            }

            // 2. True exact touching contacts (gap == 2*d and thickness == 2*d using exact d = 0.5)
            double cd = 0.5;
            var twoTouch = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10);
            MeshEditor.Append(twoTouch, GeneratedShapeSearch.MakeBox(10 + 2 * cd, 0, 0, 20 + 2 * cd, 10, 10));
            var twoEdgeTouch = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10);
            MeshEditor.Append(twoEdgeTouch, GeneratedShapeSearch.MakeBox(10 + 2 * cd, 10 + 2 * cd, 0, 20 + 2 * cd, 20 + 2 * cd, 10));
            var twoVertTouch = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 10);
            MeshEditor.Append(twoVertTouch, GeneratedShapeSearch.MakeBox(10 + 2 * cd, 10 + 2 * cd, 10 + 2 * cd, 20 + 2 * cd, 20 + 2 * cd, 20 + 2 * cd));
            var plateExact = GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 2 * cd);
            foreach (var (cname, cmesh) in new[] { ("two_face_2d", twoTouch), ("two_edge_2d", twoEdgeTouch), ("two_vert_2d", twoVertTouch), ("plate_2d", plateExact) }) {
                foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                    RunAbs("exact_contacts", $"{cname}_{mode}", cmesh, mode, cd, 4.0);
                    RunAbs("exact_contacts", $"{cname}_rot_{mode}", RotateEuler(cmesh, 23, 41, 67), mode, cd, 4.0);
                }
            }

            // 3. Adversarial MiterLimit 1.2 & 2.0 (rotated acute wedges/blades/pyramids/saddles)
            var advMiter = new (string name, DMesh3 mesh)[] {
                ("wedge3_rot", RotateEuler(GeneratedShapeSearch.MakeAcuteWedge(3), 37, 71.9, 113)),
                ("wedge5_rot", RotateEuler(GeneratedShapeSearch.MakeAcuteWedge(5), 37, 71.9, 113)),
                ("wedge10_rot", RotateEuler(GeneratedShapeSearch.MakeAcuteWedge(10), 37, 71.9, 113)),
                ("wedge15_rot", RotateEuler(GeneratedShapeSearch.MakeAcuteWedge(15), 37, 71.9, 113)),
                ("pyr8_rot", RotateEuler(GeneratedShapeSearch.MakePyramid(8, 3, 25), 37, 71.9, 113)),
                ("star10_rot", RotateEuler(GeneratedShapeSearch.MakeStarPrism(10, 10, 2.5, 8), 37, 71.9, 113)),
                ("saddle_rot", RotateEuler(GeneratedShapeSearch.MakeSaddleBlock(), 37, 71.9, 113)),
                ("blade0.1_rot", RotateEuler(GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, 0.1), 37, 71.9, 113)),
            };
            foreach (var (sname, smesh) in advMiter) {
                double diag = smesh.CachedBounds.DiagonalLength;
                foreach (double ml in new[] { 1.2, 2.0 }) {
                    foreach (double f in new[] { 0.0005, 0.005, 0.02, 0.08 }) {
                        foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                            RunAbs("adv_miter", $"{sname}_{mode}_f{f}_ml{ml}", smesh, mode, f * diag, ml);
                        }
                    }
                }
            }

            // 4. Adversarial nearly flat corners (single convex edge among coplanar faces + tiny dihedral rotated)
            foreach (double ang in new[] { 0.0005, 0.002, 0.01, 0.05, 0.2, 1.0 }) {
                var sc = MakeSingleConvexEdgeCoplanarTop(ang);
                var cr = GeneratedShapeSearch.MakeFlatCreaseBox(ang, concave: false);
                var hb = GeneratedShapeSearch.MakeHubBox(6, ang, alternating: true);
                foreach (var (sname, smesh) in new[] {
                    ($"single_conv_edge_{ang}", sc),
                    ($"single_conv_edge_{ang}_rot", RotateEuler(sc, 37, 71.9, 113)),
                    ($"crease_{ang}_rot", RotateEuler(cr, 37, 71.9, 113)),
                    ($"hub6_alt_{ang}_rot", RotateEuler(hb, 37, 71.9, 113)),
                }) {
                    double diag = smesh.CachedBounds.DiagonalLength;
                    foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                        RunAbs("adv_nearly_flat", $"{sname}_{mode}_f0.02", smesh, mode, 0.02 * diag, 4.0);
                    }
                }
            }

            // 5. Adversarial open rims (DoubleSided)
            var advOpen = new List<(string name, DMesh3 mesh)> {
                ("vfold_5", GeneratedShapeSearch.MakeBentStripSheet(new List<Vector2d> { new Vector2d(-6 * Math.Sin(2.5 * Math.PI / 180), 6 * Math.Cos(2.5 * Math.PI / 180)), new Vector2d(0, 0), new Vector2d(6 * Math.Sin(2.5 * Math.PI / 180), 6 * Math.Cos(2.5 * Math.PI / 180)) }, 8)),
                ("vfold_10", GeneratedShapeSearch.MakeBentStripSheet(new List<Vector2d> { new Vector2d(-6 * Math.Sin(5 * Math.PI / 180), 6 * Math.Cos(5 * Math.PI / 180)), new Vector2d(0, 0), new Vector2d(6 * Math.Sin(5 * Math.PI / 180), 6 * Math.Cos(5 * Math.PI / 180)) }, 8)),
                ("spiky_star_sheet", MakeSpikyStarSheet(6, 8, 1.5)),
                ("mobius_1twist", MakeMobiusTwists(24, 1, 6, 1.6)),
                ("mobius_3twist", MakeMobiusTwists(36, 3, 6, 1.4)),
                ("four_fin_cross", MakeFourFinCrossSheet()),
            };
            foreach (var (sname, smesh) in advOpen) {
                double diag = smesh.CachedBounds.DiagonalLength;
                foreach (double f in new[] { 0.005, 0.02, 0.06 }) {
                    foreach (double ml in new[] { 1.2, 4.0 }) {
                        RunAbs("adv_open_rims", $"{sname}_DS_f{f}_ml{ml}", smesh, MeshMiteredOffset.OffsetModes.DoubleSided, f * diag, ml);
                    }
                }
            }
            // Slits around exact 2*d
            double slitD = 0.25;
            foreach (double mult in new[] { 0.1, 0.5, 1.0, 1.9, 2.0, 2.1 }) {
                var sm = GeneratedShapeSearch.MakeSlitSheet(mult * slitD);
                RunAbs("adv_open_rims", $"slit_{mult}d_DS", sm, MeshMiteredOffset.OffsetModes.DoubleSided, slitD, 4.0);
            }

            // 6. Adversarial DoubleSided closed/mixed
            double dsD = 0.3;
            RunAbs("adv_doublesided", "double_cavity_box_DS", MakeDoubleCavityBox(), MeshMiteredOffset.OffsetModes.DoubleSided, dsD, 4.0);
            foreach (double mult in new[] { 0.2, 1.95, 2.0, 2.05 }) {
                RunAbs("adv_doublesided", $"plate_{mult}d_DS", GeneratedShapeSearch.MakeBox(0, 0, 0, 10, 10, mult * dsD), MeshMiteredOffset.OffsetModes.DoubleSided, dsD, 4.0);
            }
            foreach (double mult in new[] { 0.5, 1.9, 2.0 }) {
                var mixed = GeneratedShapeSearch.MakeBox(0, 0, 0, 6, 6, 6);
                var sh = GeneratedShapeSearch.Transform(GeneratedShapeSearch.MakeFlatSheet(3, 3, 6, 6, 0.0), p => p + new Vector3d(6 + mult * dsD, 0, 3));
                MeshEditor.Append(mixed, sh);
                RunAbs("adv_doublesided", $"mixed_gap_{mult}d_DS", mixed, MeshMiteredOffset.OffsetModes.DoubleSided, dsD, 4.0);
            }

            Console.WriteLine($"GEN2 DONE: total={total} silent_wrong={silentWrong} refused={refused} timeouts={timeouts} errors={errors} inv_diffs={invDiffs} contacts={contactCases} slit_to_sheet={slitCount}");
            foreach (var kv in counts) Console.WriteLine($"  {kv.Key}: {kv.Value}");
            return 0;
        }
    }
}
