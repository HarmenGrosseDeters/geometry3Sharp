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
        public int WallNanCount;
        public double OverhangAreaMm2;
        public double OverhangFrac;
        public int UnsupportedMinima;
        public double VolumeMm3;
        public long BuildMs;
        public long LatticeMs;
        public long CheckTopoMs;
        public long CheckCrossMs;
        public long CheckWallMs;
        public long CheckOverhangMs;
        public long WriteMs;
        public string ThreeMFPath;
        public string Notes = "";
    }

    static class Program
    {
        static int Main(string[] args)
        {
            string partArg = "all";
            string outDir = "out";
            int latticeDiv = 16;
            double cellSize = 20.0;
            double vf = 0.34;
            bool skipWall = false;
            var wallMethod = MeshWallThickness.Methods.InscribedSphere;

            for (int i = 0; i < args.Length; ++i) {
                switch (args[i]) {
                    case "--part" when i + 1 < args.Length:
                        partArg = args[++i].ToLowerInvariant();
                        break;
                    case "--out" when i + 1 < args.Length:
                        outDir = args[++i];
                        break;
                    case "--lattice-div" when i + 1 < args.Length:
                        latticeDiv = int.Parse(args[++i], CultureInfo.InvariantCulture);
                        break;
                    case "--cell-size" when i + 1 < args.Length:
                        cellSize = double.Parse(args[++i], CultureInfo.InvariantCulture);
                        break;
                    case "--vf" when i + 1 < args.Length:
                        vf = double.Parse(args[++i], CultureInfo.InvariantCulture);
                        break;
                    case "--wall-method" when i + 1 < args.Length:
                        string wm = args[++i].ToLowerInvariant();
                        wallMethod = wm == "ray" ? MeshWallThickness.Methods.Ray
                            : wm == "sdf" ? MeshWallThickness.Methods.ShapeDiameter
                            : MeshWallThickness.Methods.InscribedSphere;
                        break;
                    case "--skip-wall":
                        skipWall = true;
                        break;
                    default:
                        Console.Error.WriteLine($"Unknown argument: {args[i]}");
                        Console.Error.WriteLine("Usage: print-parts-showcase [--part all|lamp|bracket|heatsink] [--out <dir>] [--lattice-div N] [--cell-size MM] [--vf F] [--wall-method inscribed|ray|sdf] [--skip-wall]");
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
                        Notes = ex.Message
                    });
                    exitCode = 1;
                    continue;
                }
                swBuild.Stop();

                var r = CheckAndWrite(name, mesh, outDir, swBuild.ElapsedMilliseconds, latticeMs, note, wallMethod, skipWall);
                reports.Add(r);
            }

            Console.WriteLine();
            PrintTable(reports);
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
            MeshWallThickness.Methods wallMethod, bool skipWall)
        {
            var r = new PartReport {
                Name = name,
                Triangles = mesh.TriangleCount,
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

            // Wall thickness.
            if (!skipWall) {
                sw.Restart();
                var wt = new MeshWallThickness(mesh) {
                    Method = wallMethod,
                    ComputeVertices = false,
                    ComputeTriangles = true
                };
                if (wt.Compute() && wt.TriangleThickness != null) {
                    double minW = double.PositiveInfinity;
                    int nans = 0;
                    foreach (int tid in mesh.TriangleIndices()) {
                        double t = wt.TriangleThickness[tid];
                        if (double.IsNaN(t) || double.IsInfinity(t) || t <= 0)
                            nans++;
                        else if (t < minW)
                            minW = t;
                    }
                    r.MinWallMm = double.IsPositiveInfinity(minW) ? double.NaN : minW;
                    r.WallNanCount = nans;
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

            return r;
        }

        static void PrintTable(List<PartReport> reports)
        {
            Console.WriteLine("| Part | Tris | Closed | Defects | Parts (Loose) | Self-Cross | Min Wall (mm) | Overhang (mm² / %) | Unsup. Min | Volume (cm³) | Build / Lat / Topo / Cross / Wall / OH / Write (ms) | Notes |");
            Console.WriteLine("| --- | ---: | :---: | --- | ---: | :---: | ---: | ---: | ---: | ---: | --- | --- |");
            foreach (var r in reports) {
                string minWall = double.IsNaN(r.MinWallMm) ? "n/a" : string.Format(CultureInfo.InvariantCulture, "{0:F2} (nan:{1})", r.MinWallMm, r.WallNanCount);
                string oh = string.Format(CultureInfo.InvariantCulture, "{0:F1} ({1:F1}%)", r.OverhangAreaMm2, r.OverhangFrac * 100.0);
                string vol = string.Format(CultureInfo.InvariantCulture, "{0:F2}", r.VolumeMm3 / 1000.0);
                string times = $"{r.BuildMs} / {r.LatticeMs} / {r.CheckTopoMs} / {r.CheckCrossMs} / {r.CheckWallMs} / {r.CheckOverhangMs} / {r.WriteMs}";
                Console.WriteLine($"| {r.Name} | {r.Triangles} | {(r.Closed ? "yes" : "NO")} | {r.Defects} | {r.Parts} ({r.LooseParts}) | {(r.SelfCrossings ? "YES" : "no")} | {minWall} | {oh} | {r.UnsupportedMinima} | {vol} | {times} | {r.Notes} |");
            }
        }
    }
}
