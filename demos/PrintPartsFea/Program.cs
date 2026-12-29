using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;

namespace PrintPartsFea
{
    static class Program
    {
        static int Main(string[] args)
        {
            string outDir = Path.Combine(Path.GetTempPath(), "print_parts_fea");
            string partArg = "all";
            for (int i = 0; i < args.Length; ++i) {
                switch (args[i]) {
                    case "--out" when i + 1 < args.Length:
                        outDir = args[++i];
                        break;
                    case "--part" when i + 1 < args.Length:
                        partArg = args[++i].ToLowerInvariant();
                        break;
                    default:
                        Console.Error.WriteLine("Usage: print-parts-fea [--out <dir>] [--part all|cantilever|rod|heatsink|bracket]");
                        return 2;
                }
            }

            Directory.CreateDirectory(outDir);

            var parts = new List<(string Name, Func<DMesh3> Build)>();
            if (partArg == "all" || partArg == "cantilever") parts.Add(("cantilever", MakeCantilever));
            if (partArg == "all" || partArg == "rod") parts.Add(("rod", MakeCantilever));
            if (partArg == "all" || partArg == "heatsink") parts.Add(("heat_sink", MakeHeatSink));
            if (partArg == "all" || partArg == "bracket") parts.Add(("wall_bracket", MakeWallBracket));
            if (parts.Count == 0) {
                Console.Error.WriteLine($"Unknown --part value: {partArg}");
                return 2;
            }

            var meta = new List<Dictionary<string, object>>();
            int exitCode = 0;

            Console.WriteLine("| Part | Status | No-Wrap | Verts | Tets | Min Dihedral (deg) | Max Dihedral (deg) | In Vol (mm³) | Tet Vol (mm³) | Vol Err (%) | Mesh (ms) | EnvelopeRefusal |");
            Console.WriteLine("| --- | --- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |");

            foreach (var (name, build) in parts) {
                DMesh3 surface = build();
                double inVol = MeshMeasurements.VolumeArea(surface, surface.TriangleIndices(), surface.GetVertex).x;

                var sw = Stopwatch.StartNew();
                // Plain defaults only: no target size or wrap settings so closed inputs stay wrap-free.
                var tetGen = new MeshTetrahedralization(surface);
                bool ok = tetGen.Compute();
                sw.Stop();

                long envCount = 0;
                tetGen.Counts?.TryGetValue("envelope", out envCount);
                bool noWrap = envCount == 1
                    && tetGen.Wrap == null
                    && tetGen.UsedAlpha == 0.0
                    && tetGen.UsedOffset == 0.0
                    && tetGen.UsedFloor == 0.0;

                if (!ok || tetGen.Result == null) {
                    Console.Error.WriteLine($"FAIL meshing {name}: status={tetGen.Status} error={tetGen.Error} refusal={tetGen.EnvelopeRefusal}");
                    exitCode = 1;
                    continue;
                }

                TetMesh3 tm = tetGen.Result;
                var qual = TetMeshQuality.Measure(tm);
                string notValid = TetMeshQuality.NotValidReason(tm);
                if (!string.IsNullOrEmpty(notValid)) {
                    Console.Error.WriteLine($"INVALID tet mesh {name}: {notValid}");
                    exitCode = 1;
                }

                double tetVol = 0.0;
                int nonPos = 0;
                double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
                double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
                foreach (Vector3d v in tm.Vertices) {
                    if (v.x < minX) minX = v.x; if (v.x > maxX) maxX = v.x;
                    if (v.y < minY) minY = v.y; if (v.y > maxY) maxY = v.y;
                    if (v.z < minZ) minZ = v.z; if (v.z > maxZ) maxZ = v.z;
                }
                foreach (Index4i t in tm.Tets) {
                    Vector3d a = tm.Vertices[t.a], b = tm.Vertices[t.b], c = tm.Vertices[t.c], d = tm.Vertices[t.d];
                    double v6 = (b - a).Dot((c - a).Cross(d - a));
                    if (v6 <= 0) nonPos++;
                    tetVol += Math.Abs(v6) / 6.0;
                }
                double volErrPct = 100.0 * (tetVol - inVol) / inVol;
                if (Math.Abs(volErrPct) < 1e-12) volErrPct = 0.0;

                string binName = name + ".tetbin";
                WriteTetBin(Path.Combine(outDir, binName), tm);

                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| {0} | {1} | {2} | {3} | {4} | {5:F2} | {6:F2} | {7:F2} | {8:F2} | {9:+0.0000;-0.0000;0.0000} | {10} | {11} |",
                    name, tetGen.Status, noWrap ? "yes" : "NO", tm.Vertices.Count, tm.Tets.Count,
                    qual.MinDihedral.Worst, qual.MaxDihedral.Worst, inVol, tetVol, volErrPct,
                    sw.ElapsedMilliseconds, tetGen.EnvelopeRefusal ?? "(none)"));
                if (nonPos > 0)
                    Console.Error.WriteLine($"  WARNING: {name} has {nonPos} non-positive oriented tets");
                if (tetGen.Fidelity != null) {
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  [{0}] fidelity: vol_err={1:P4} max_in_to_tet={2:F4}mm max_tet_to_in={3:F4}mm small_parts_kept={4}",
                        name, tetGen.Fidelity.VolumeError, tetGen.Fidelity.MaxInputVertexToBoundary, tetGen.Fidelity.MaxBoundaryVertexToInput,
                        tetGen.SmallPartsKept?.ToString() ?? "null"));
                }

                meta.Add(new Dictionary<string, object> {
                    ["name"] = name,
                    ["file"] = binName,
                    ["status"] = tetGen.Status.ToString(),
                    ["no_wrap"] = noWrap,
                    ["envelope_count"] = envCount,
                    ["wrap_null"] = tetGen.Wrap == null,
                    ["used_alpha"] = tetGen.UsedAlpha,
                    ["used_offset"] = tetGen.UsedOffset,
                    ["used_floor"] = tetGen.UsedFloor,
                    ["envelope_refusal"] = tetGen.EnvelopeRefusal ?? "",
                    ["vertices"] = tm.Vertices.Count,
                    ["tets"] = tm.Tets.Count,
                    ["non_positive_tets"] = nonPos,
                    ["min_dihedral_deg"] = qual.MinDihedral.Worst,
                    ["max_dihedral_deg"] = qual.MaxDihedral.Worst,
                    ["input_vol_mm3"] = inVol,
                    ["tet_vol_mm3"] = tetVol,
                    ["vol_err_pct"] = volErrPct,
                    ["mesh_ms"] = sw.ElapsedMilliseconds,
                    ["bbox_min"] = new[] { minX, minY, minZ },
                    ["bbox_max"] = new[] { maxX, maxY, maxZ },
                    ["not_valid_reason"] = notValid ?? ""
                });
            }

            string metaPath = Path.Combine(outDir, "meta.json");
            File.WriteAllText(metaPath, JsonSerializer.Serialize(meta, new JsonSerializerOptions { WriteIndented = true }));
            return exitCode;
        }

        static void WriteTetBin(string path, TetMesh3 tm)
        {
            using var bw = new BinaryWriter(File.Create(path));
            bw.Write(tm.Vertices.Count);
            bw.Write(tm.Tets.Count);
            foreach (Vector3d v in tm.Vertices) {
                bw.Write(v.x);
                bw.Write(v.y);
                bw.Write(v.z);
            }
            foreach (Index4i t in tm.Tets) {
                bw.Write(t.a);
                bw.Write(t.b);
                bw.Write(t.c);
                bw.Write(t.d);
            }
        }

        // ---- Shared CAD geometries (millimeters, Z-up) ----

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            return new TrivialBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeCylinderX(double x0, double x1, double cy, double cz, double radius, int slices)
        {
            var m = new DMesh3();
            int c0 = m.AppendVertex(new Vector3d(x0, cy, cz));
            int c1 = m.AppendVertex(new Vector3d(x1, cy, cz));
            int[] r0 = new int[slices];
            int[] r1 = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                double y = cy + radius * Math.Cos(a);
                double z = cz + radius * Math.Sin(a);
                r0[i] = m.AppendVertex(new Vector3d(x0, y, z));
                r1[i] = m.AppendVertex(new Vector3d(x1, y, z));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(r0[i], r1[j], r1[i]);
                m.AppendTriangle(r0[i], r0[j], r1[j]);
                m.AppendTriangle(c0, r0[j], r0[i]);
                m.AppendTriangle(c1, r1[i], r1[j]);
            }
            return m;
        }

        static DMesh3 MakeGussetRib(double y0, double y1, double x0, double z0, double leg)
        {
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int a1 = m.AppendVertex(new Vector3d(x0 + leg, y0, z0));
            int a2 = m.AppendVertex(new Vector3d(x0, y0, z0 + leg));
            int b0 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int b1 = m.AppendVertex(new Vector3d(x0 + leg, y1, z0));
            int b2 = m.AppendVertex(new Vector3d(x0, y1, z0 + leg));
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(a0, b0, b1);
            m.AppendTriangle(a0, b1, a1);
            m.AppendTriangle(a1, b1, b2);
            m.AppendTriangle(a1, b2, a2);
            m.AppendTriangle(a2, b2, b0);
            m.AppendTriangle(a2, b0, a0);
            return m;
        }

        static DMesh3 RequireOk(GeometryResult<DMesh3> res, string step)
        {
            if (!res.IsSuccess || res.Value == null)
                throw new InvalidOperationException($"{step} failed ({res.Status}): {res.Error}");
            return res.Value;
        }

        static DMesh3 MakeCantilever() => MakeBox(0, 0, 0, 100, 10, 10);

        static DMesh3 MakeHeatSink()
        {
            DMesh3 m = MakeBox(0, 0, 0, 60, 50, 6);
            for (int i = 0; i < 7; ++i) {
                double x0 = 1.5 + i * 9.0;
                m = RequireOk(SolidOps.Union(m, MakeBox(x0, 0, 5, x0 + 3.0, 50, 34)), $"heatsink fin{i}");
            }
            return m;
        }

        static DMesh3 MakeWallBracket()
        {
            DMesh3 m = RequireOk(SolidOps.Union(MakeBox(0, 0, 0, 6, 50, 45), MakeBox(0, 0, 0, 42, 50, 6)), "bracket L");
            m = RequireOk(SolidOps.Union(m, MakeGussetRib(2, 6, 6, 6, 26)), "bracket ribL");
            m = RequireOk(SolidOps.Union(m, MakeGussetRib(44, 48, 6, 6, 26)), "bracket ribR");
            m = RequireOk(SolidOps.Difference(m, MakeCylinderX(-2, 8, 15, 32, 3.2, 32)), "bracket hole1");
            m = RequireOk(SolidOps.Difference(m, MakeCylinderX(-2, 8, 35, 32, 3.2, 32)), "bracket hole2");
            return m;
        }
    }
}
