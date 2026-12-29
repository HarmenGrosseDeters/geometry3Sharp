using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace PrintPartsShowcase
{
    sealed class PartReport
    {
        public string Name;
        public int Triangles;
        public bool Closed;
        public string Defects;
        public int Parts;
        public int LooseParts;
        public bool SelfCrossings;
        public double MinWallMm = double.NaN;
        public double WallP1Mm = double.NaN;
        public double WallUnder04Pct = double.NaN;
        public string WallMethodName = "";
        public int WallNanCount;
        public double OverhangAreaMm2;
        public double OverhangFrac;
        public int UnsupportedMinima;
        public double VolumeMm3;
        public bool ReadBackOk;
        public string ReadBackStatus = "skipped";
        public long BuildMs;
        public long LatticeMs;
        public long CheckTopoMs;
        public long CheckCrossMs;
        public long CheckWallMs;
        public long CheckOverhangMs;
        public long WriteMs;
        public long ReadBackMs;
        public string ThreeMFPath;
        public string Notes = "";
    }

    static class Program
    {
        static void PrintUsage()
        {
            Console.Error.WriteLine("Usage: print-parts-showcase [--part all|lamp|bracket|heatsink] [--out <dir>] [--lattice-div N] [--cell-size MM] [--vf F] [--wall-method inscribed|ray|sdf] [--skip-wall]");
        }

        static int Main(string[] args)
        {
            string partArg = "all";
            string outDir = Path.Combine(Path.GetTempPath(), "print_parts_showcase");
            int latticeDiv = 20;
            double cellSize = 20.0;
            double vf = 0.34;
            bool skipWall = false;
            var wallMethod = MeshWallThickness.Methods.InscribedSphere;
            string wallMethodName = "inscribed";

            for (int i = 0; i < args.Length; ++i) {
                switch (args[i]) {
                    case "--part" when i + 1 < args.Length:
                        partArg = args[++i].ToLowerInvariant();
                        break;
                    case "--out" when i + 1 < args.Length:
                        outDir = args[++i];
                        break;
                    case "--lattice-div" when i + 1 < args.Length:
                        string divStr = args[++i];
                        if (!int.TryParse(divStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out latticeDiv) || latticeDiv < 4) {
                            Console.Error.WriteLine($"Invalid --lattice-div value '{divStr}' (expected integer >= 4).");
                            PrintUsage();
                            return 2;
                        }
                        break;
                    case "--cell-size" when i + 1 < args.Length:
                        string csStr = args[++i];
                        if (!double.TryParse(csStr, NumberStyles.Float, CultureInfo.InvariantCulture, out cellSize) || !(cellSize > 0)) {
                            Console.Error.WriteLine($"Invalid --cell-size value '{csStr}' (expected number > 0).");
                            PrintUsage();
                            return 2;
                        }
                        break;
                    case "--vf" when i + 1 < args.Length:
                        string vfStr = args[++i];
                        if (!double.TryParse(vfStr, NumberStyles.Float, CultureInfo.InvariantCulture, out vf) || !(vf > 0 && vf < 1)) {
                            Console.Error.WriteLine($"Invalid --vf value '{vfStr}' (expected 0 < vf < 1).");
                            PrintUsage();
                            return 2;
                        }
                        break;
                    case "--wall-method" when i + 1 < args.Length:
                        wallMethodName = args[++i].ToLowerInvariant();
                        if (wallMethodName == "inscribed")
                            wallMethod = MeshWallThickness.Methods.InscribedSphere;
                        else if (wallMethodName == "ray")
                            wallMethod = MeshWallThickness.Methods.Ray;
                        else if (wallMethodName == "sdf")
                            wallMethod = MeshWallThickness.Methods.ShapeDiameter;
                        else {
                            Console.Error.WriteLine($"Invalid --wall-method value '{wallMethodName}' (expected inscribed|ray|sdf).");
                            PrintUsage();
                            return 2;
                        }
                        break;
                    case "--skip-wall":
                        skipWall = true;
                        break;
                    default:
                        Console.Error.WriteLine($"Unknown argument: {args[i]}");
                        PrintUsage();
                        return 2;
                }
            }

            Directory.CreateDirectory(outDir);

            var builders = new List<(string Name, Func<(DMesh3 Mesh, long LatticeMs, string Note)> Build)>();
            if (partArg == "all" || partArg == "lamp")
                builders.Add(("lamp_shade", () => BuildLampShade(cellSize, latticeDiv, vf)));
            if (partArg == "all" || partArg == "bracket")
                builders.Add(("wall_bracket", BuildWallBracket));
            if (partArg == "all" || partArg == "heatsink")
                builders.Add(("heat_sink", BuildHeatSink));

            if (builders.Count == 0) {
                Console.Error.WriteLine($"Unknown --part value: {partArg}");
                PrintUsage();
                return 2;
            }

            var reports = new List<PartReport>();
            int exitCode = 0;

            foreach (var (name, build) in builders) {
                Console.WriteLine($"--- Building {name} ---");
                var swBuild = Stopwatch.StartNew();
                DMesh3 mesh;
                long latticeMs;
                string note;
                try {
                    (mesh, latticeMs, note) = build();
                } catch (Exception ex) {
                    swBuild.Stop();
                    Console.Error.WriteLine($"ERROR building {name}: {ex.Message}");
                    reports.Add(new PartReport {
                        Name = name,
                        BuildMs = swBuild.ElapsedMilliseconds,
                        Defects = "BUILD_FAILED",
                        ReadBackStatus = "not written",
                        Notes = ex.Message
                    });
                    exitCode = 1;
                    continue;
                }
                swBuild.Stop();

                var r = CheckAndWrite(name, mesh, outDir, swBuild.ElapsedMilliseconds, latticeMs, note, wallMethod, wallMethodName, skipWall);
                reports.Add(r);
                if (!r.Closed || r.Defects != "none" || r.LooseParts > 0 || r.SelfCrossings || !r.ReadBackOk)
                    exitCode = 1;
            }

            Console.WriteLine();
            PrintTable(reports, skipWall ? "skipped" : wallMethodName);
            if (!skipWall && wallMethod == MeshWallThickness.Methods.InscribedSphere) {
                Console.WriteLine("Note: InscribedSphere under-reports thickness near convex 90-degree edges (#4647); pass --wall-method ray for edge-to-edge thickness.");
            }
            return exitCode;
        }

        // ---- Geometry helpers (millimeters, Z-up, watertight outward CCW) ----

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            var gen = new TrivialBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 MakeAnnulusZ(double innerR, double outerR, double z0, double z1, int slices)
        {
            var m = new DMesh3();
            int[] bo = new int[slices];
            int[] to = new int[slices];
            int[] bi = new int[slices];
            int[] ti = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                bo[i] = m.AppendVertex(new Vector3d(outerR * ca, outerR * sa, z0));
                to[i] = m.AppendVertex(new Vector3d(outerR * ca, outerR * sa, z1));
                bi[i] = m.AppendVertex(new Vector3d(innerR * ca, innerR * sa, z0));
                ti[i] = m.AppendVertex(new Vector3d(innerR * ca, innerR * sa, z1));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                // Outer wall (+r)
                m.AppendTriangle(bo[i], bo[j], to[j]);
                m.AppendTriangle(bo[i], to[j], to[i]);
                // Inner wall (-r)
                m.AppendTriangle(bi[j], bi[i], ti[i]);
                m.AppendTriangle(bi[j], ti[i], ti[j]);
                // Bottom cap (-Z)
                m.AppendTriangle(bo[j], bo[i], bi[i]);
                m.AppendTriangle(bo[j], bi[i], bi[j]);
                // Top cap (+Z)
                m.AppendTriangle(to[i], to[j], ti[j]);
                m.AppendTriangle(to[i], ti[j], ti[i]);
            }
            return m;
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
                // Side wall: normal points radially outward in (Y, Z)
                m.AppendTriangle(r0[i], r1[j], r1[i]);
                m.AppendTriangle(r0[i], r0[j], r1[j]);
                // x0 cap faces -X
                m.AppendTriangle(c0, r0[j], r0[i]);
                // x1 cap faces +X
                m.AppendTriangle(c1, r1[i], r1[j]);
            }
            return m;
        }

        static DMesh3 MakeGussetRib(double y0, double y1, double x0, double z0, double leg)
        {
            // Right triangle in (x, z): (x0, z0), (x0 + leg, z0), (x0, z0 + leg), extruded in Y from y0 to y1.
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int a1 = m.AppendVertex(new Vector3d(x0 + leg, y0, z0));
            int a2 = m.AppendVertex(new Vector3d(x0, y0, z0 + leg));
            int b0 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int b1 = m.AppendVertex(new Vector3d(x0 + leg, y1, z0));
            int b2 = m.AppendVertex(new Vector3d(x0, y1, z0 + leg));
            // y0 face (-Y), y1 face (+Y)
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(b0, b2, b1);
            // Bottom face (-Z): a0-a1-b1-b0
            m.AppendTriangle(a0, b0, b1);
            m.AppendTriangle(a0, b1, a1);
            // Hypotenuse (+X, +Z): a1-a2-b2-b1
            m.AppendTriangle(a1, b1, b2);
            m.AppendTriangle(a1, b2, a2);
            // Back face (-X): a2-a0-b0-b2
            m.AppendTriangle(a2, b2, b0);
            m.AppendTriangle(a2, b0, a0);
            return m;
        }

        static DMesh3 RequireOk(GeometryResult<DMesh3> res, string step)
        {
            if (!res.IsSuccess || res.Value == null)
                throw new InvalidOperationException($"{step} failed ({res.Status}): {res.Error}");
            if (res.Warnings != null) {
                foreach (string w in res.Warnings)
                    Console.WriteLine($"  [{step} WARNING] {w}");
            }
            return res.Value;
        }

        // ---- Parts ----

        static (DMesh3, long, string) BuildLampShade(double cellSize, int divisions, double vf)
        {
            const double innerR = 35.0;
            const double outerR = 45.0;
            const double height = 70.0;
            const double ringH = 6.0;
            const int slices = 48;

            DMesh3 bottomRing = MakeAnnulusZ(innerR, outerR, 0.0, ringH, slices);
            DMesh3 topRing = MakeAnnulusZ(innerR, outerR, height - ringH, height, slices);
            DMesh3 latticeDomain = MakeAnnulusZ(innerR, outerR, ringH - 1.0, height - ringH + 1.0, slices);

            var swLat = Stopwatch.StartNew();
            var tpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.Sheet,
                CellSize = cellSize,
                Divisions = divisions,
                VolumeFraction = vf,
                DomainMesh = latticeDomain,
                VerifySelfIntersections = true,
                ParallelCompute = true
            };
            tpms.Compute();
            swLat.Stop();

            string note = string.Format(CultureInfo.InvariantCulture,
                "tpms={0} div={1} cell={2:F1} vf_req={3:F2} vf_real={4:F3} mean_w={5:F2}mm cells={6} shifts={7}",
                tpms.Status, divisions, cellSize, vf, tpms.RealizedVolumeFraction, tpms.MeanWallThickness, tpms.CellsEvaluated, tpms.GridShiftsUsed);
            Console.WriteLine($"  [TpmsLattice] {note} ({swLat.ElapsedMilliseconds} ms)");
            if (!string.IsNullOrWhiteSpace(tpms.Message))
                Console.WriteLine($"  [TpmsLattice Message] {tpms.Message}");
            if (tpms.Status != TpmsStatus.Ok || tpms.Mesh == null)
                throw new InvalidOperationException($"TpmsLattice failed ({tpms.Status}): {tpms.Message}");

            var rawLatCc = new MeshConnectedComponents(tpms.Mesh);
            rawLatCc.FindConnectedT();
            int latLoose = Math.Max(0, rawLatCc.Count - 1);
            Console.WriteLine($"  [TpmsLattice Components] parts={rawLatCc.Count} loose_parts={latLoose} tris={tpms.Mesh.TriangleCount}");
            if (latLoose > 0)
                note += $" raw_lat_loose={latLoose}";

            // Union rings and lattice as-is; never silently remove loose parts.
            DMesh3 withBottom = RequireOk(SolidOps.Union(bottomRing, tpms.Mesh), "lamp Union bottomRing");
            DMesh3 shade = RequireOk(SolidOps.Union(withBottom, topRing), "lamp Union topRing");
            return (shade, swLat.ElapsedMilliseconds, note);
        }

        static (DMesh3, long, string) BuildWallBracket()
        {
            DMesh3 backPlate = MakeBox(0, 0, 0, 6, 50, 45);
            DMesh3 shelf = MakeBox(0, 0, 0, 42, 50, 6);
            DMesh3 ribL = MakeGussetRib(2, 6, 6, 6, 26);
            DMesh3 ribR = MakeGussetRib(44, 48, 6, 6, 26);
            DMesh3 hole1 = MakeCylinderX(-2, 8, 15, 32, 3.2, 32);
            DMesh3 hole2 = MakeCylinderX(-2, 8, 35, 32, 3.2, 32);

            DMesh3 m = RequireOk(SolidOps.Union(backPlate, shelf), "bracket Union shelf");
            m = RequireOk(SolidOps.Union(m, ribL), "bracket Union ribL");
            m = RequireOk(SolidOps.Union(m, ribR), "bracket Union ribR");
            m = RequireOk(SolidOps.Difference(m, hole1), "bracket Difference hole1");
            m = RequireOk(SolidOps.Difference(m, hole2), "bracket Difference hole2");
            return (m, 0, "back=6mm shelf=6mm holes=2xD6.4mm ribs=2");
        }

        static (DMesh3, long, string) BuildHeatSink()
        {
            DMesh3 basePlate = MakeBox(0, 0, 0, 60, 50, 6);
            DMesh3 m = basePlate;
            const int finCount = 7;
            const double finWidth = 3.0;
            const double pitch = 9.0;
            const double startX = 1.5;
            for (int i = 0; i < finCount; ++i) {
                double x0 = startX + i * pitch;
                DMesh3 fin = MakeBox(x0, 0, 5, x0 + finWidth, 50, 34);
                m = RequireOk(SolidOps.Union(m, fin), $"heatsink Union fin{i}");
            }
            return (m, 0, $"base=60x50x6mm fins={finCount} w={finWidth}mm gap=6mm h=28mm");
        }

        // ---- Checks & 3MF export ----

        static PartReport CheckAndWrite(
            string name, DMesh3 mesh, string outDir,
            long buildMs, long latticeMs, string note,
            MeshWallThickness.Methods wallMethod, string wallMethodName, bool skipWall)
        {
            var r = new PartReport {
                Name = name,
                Triangles = mesh.TriangleCount,
                WallMethodName = skipWall ? "skipped" : wallMethodName,
                BuildMs = buildMs,
                LatticeMs = latticeMs,
                Notes = note
            };

            // Topology, defects, connected components (no silent cleanup), volume.
            var sw = Stopwatch.StartNew();
            r.Closed = mesh.IsClosed();
            var defects = MeshRobustRepair.FindDefects(mesh, checkSelfIntersections: false);
            r.Defects = defects == MeshRobustRepair.Defects.None ? "none" : MeshRobustRepair.DescribeDefects(defects);
            var cc = new MeshConnectedComponents(mesh);
            cc.FindConnectedT();
            r.Parts = cc.Count;
            r.LooseParts = Math.Max(0, cc.Count - 1);
            if (r.LooseParts > 0) {
                var sizes = cc.Components.Select(c => c.Indices.Length).OrderByDescending(x => x).ToList();
                Console.WriteLine($"  [{name}] {r.Parts} components (largest {sizes[0]} tris, {r.LooseParts} loose: {string.Join(", ", sizes.Skip(1).Take(10))}{(sizes.Count > 11 ? ", ..." : "")})");
            }
            r.VolumeMm3 = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
            sw.Stop();
            r.CheckTopoMs = sw.ElapsedMilliseconds;

            // Exact self-intersections.
            sw.Restart();
            r.SelfCrossings = MeshRepairMetrics.HasSelfIntersections(mesh);
            sw.Stop();
            r.CheckCrossMs = sw.ElapsedMilliseconds;

            // Wall thickness (minimum, area-weighted 1st percentile, and share of area below 0.4 mm).
            if (!skipWall) {
                sw.Restart();
                var wt = new MeshWallThickness(mesh) {
                    Method = wallMethod,
                    ComputeVertices = false,
                    ComputeTriangles = true
                };
                if (wt.Compute() && wt.TriangleThickness != null) {
                    double minW = double.PositiveInfinity;
                    double totalArea = 0.0;
                    double thinArea = 0.0;
                    int nans = 0;
                    var samples = new List<(double Thick, double Area)>(mesh.TriangleCount);
                    foreach (int tid in mesh.TriangleIndices()) {
                        double t = wt.TriangleThickness[tid];
                        if (double.IsNaN(t) || double.IsInfinity(t) || t <= 0) {
                            nans++;
                            continue;
                        }
                        double area = mesh.GetTriArea(tid);
                        if (t < minW) minW = t;
                        totalArea += area;
                        if (t < 0.4) thinArea += area;
                        samples.Add((t, area));
                    }
                    r.MinWallMm = double.IsPositiveInfinity(minW) ? double.NaN : minW;
                    r.WallNanCount = nans;
                    if (totalArea > 0 && samples.Count > 0) {
                        samples.Sort((a, b) => a.Thick.CompareTo(b.Thick));
                        double target = 0.01 * totalArea;
                        double acc = 0.0;
                        r.WallP1Mm = samples[samples.Count - 1].Thick;
                        foreach (var s in samples) {
                            acc += s.Area;
                            if (acc >= target) {
                                r.WallP1Mm = s.Thick;
                                break;
                            }
                        }
                        r.WallUnder04Pct = 100.0 * thinArea / totalArea;
                    }
                }
                sw.Stop();
                r.CheckWallMs = sw.ElapsedMilliseconds;
            }

            // Overhangs (build plate z = 0, excluded).
            sw.Restart();
            var oa = new OverhangAnalysis(mesh) {
                BuildDirection = Vector3d.AxisZ,
                MaxOverhangDegrees = 45.0,
                BuildPlateHeight = 0.0,
                ExcludeBuildPlate = true
            };
            oa.Compute();
            r.OverhangAreaMm2 = oa.OverhangArea;
            r.OverhangFrac = oa.OverhangFraction;
            r.UnsupportedMinima = oa.UnsupportedMinima.Count;
            sw.Stop();
            r.CheckOverhangMs = sw.ElapsedMilliseconds;
            if (oa.UnsupportedMinima.Count > 0) {
                var sample = oa.UnsupportedMinima.Take(5).Select(m => string.Format(CultureInfo.InvariantCulture, "z={0:F2} area={1:F2}", m.Height, m.PlateauArea));
                Console.WriteLine($"  [{name}] unsupported minima ({oa.UnsupportedMinima.Count}): {string.Join("; ", sample)}");
            }

            // Write 3MF.
            sw.Restart();
            string path = Path.Combine(outDir, name + ".3mf");
            var writer = new ThreeMFWriter { Unit = "millimeter" };
            using (var fs = File.Create(path)) {
                var wr = writer.Write(fs, new List<WriteMesh> { new WriteMesh(mesh, name) }, WriteOptions.Defaults);
                if (wr.code != IOCode.Ok)
                    throw new InvalidOperationException($"ThreeMFWriter failed ({wr.code}): {wr.message}");
            }
            sw.Stop();
            r.WriteMs = sw.ElapsedMilliseconds;
            r.ThreeMFPath = path;

            // Read back the written 3MF and verify it matches the in-memory checks.
            sw.Restart();
            var rbIssues = new List<string>();
            List<DMesh3> rbMeshes = StandardMeshReader.ReadMeshes(path);
            if (rbMeshes == null || rbMeshes.Count != 1 || rbMeshes[0] == null || rbMeshes[0].TriangleCount == 0) {
                rbIssues.Add(rbMeshes == null ? "read failed" : $"objects={rbMeshes.Count}");
            } else {
                DMesh3 rbMesh = rbMeshes[0];
                if (!rbMesh.IsClosed()) rbIssues.Add("open");
                var rbDefects = MeshRobustRepair.FindDefects(rbMesh, checkSelfIntersections: false);
                if (rbDefects != MeshRobustRepair.Defects.None)
                    rbIssues.Add(MeshRobustRepair.DescribeDefects(rbDefects));
                var rbCc = new MeshConnectedComponents(rbMesh);
                rbCc.FindConnectedT();
                if (rbCc.Count != 1) rbIssues.Add($"parts={rbCc.Count}");
                if (MeshRepairMetrics.HasSelfIntersections(rbMesh)) rbIssues.Add("self-cross");
                double rbVol = MeshMeasurements.VolumeArea(rbMesh, rbMesh.TriangleIndices(), rbMesh.GetVertex).x;
                double volRel = Math.Abs(rbVol - r.VolumeMm3) / Math.Max(Math.Abs(r.VolumeMm3), 1e-12);
                if (volRel > 1e-4) rbIssues.Add(string.Format(CultureInfo.InvariantCulture, "dvol={0:E2}", volRel));
            }
            sw.Stop();
            r.ReadBackMs = sw.ElapsedMilliseconds;
            r.ReadBackOk = rbIssues.Count == 0;
            r.ReadBackStatus = r.ReadBackOk ? "ok" : string.Join(",", rbIssues);

            return r;
        }

        static void PrintTable(List<PartReport> reports, string wallLabel)
        {
            Console.WriteLine($"| Part | Tris | Closed | Defects | Parts (Loose) | Self-Cross | ReadBack | Wall[{wallLabel}] min/p1/<0.4mm | Overhang (mm² / %) | Unsup. Min | Volume (cm³) | Build / Lat / Topo / Cross / Wall / OH / Write / RB (ms) | Notes |");
            Console.WriteLine("| --- | ---: | :---: | --- | ---: | :---: | :---: | ---: | ---: | ---: | ---: | --- | --- |");
            foreach (var r in reports) {
                string wall = double.IsNaN(r.MinWallMm)
                    ? "n/a"
                    : string.Format(CultureInfo.InvariantCulture, "{0:F2}/{1:F2}/{2:F2}% (nan:{3})", r.MinWallMm, r.WallP1Mm, r.WallUnder04Pct, r.WallNanCount);
                string oh = string.Format(CultureInfo.InvariantCulture, "{0:F1} ({1:F1}%)", r.OverhangAreaMm2, r.OverhangFrac * 100.0);
                string vol = string.Format(CultureInfo.InvariantCulture, "{0:F2}", r.VolumeMm3 / 1000.0);
                string times = $"{r.BuildMs} / {r.LatticeMs} / {r.CheckTopoMs} / {r.CheckCrossMs} / {r.CheckWallMs} / {r.CheckOverhangMs} / {r.WriteMs} / {r.ReadBackMs}";
                Console.WriteLine($"| {r.Name} | {r.Triangles} | {(r.Closed ? "yes" : "NO")} | {r.Defects} | {r.Parts} ({r.LooseParts}) | {(r.SelfCrossings ? "YES" : "no")} | {r.ReadBackStatus} | {wall} | {oh} | {r.UnsupportedMinima} | {vol} | {times} | {r.Notes} |");
            }
        }
    }
}
