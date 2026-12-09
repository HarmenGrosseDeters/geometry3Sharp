using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;
using geometry3Sharp.Tests;

namespace MeshMiteredOffsetProvenance
{
    internal static class Program
    {
        sealed class CaseSpec
        {
            public string Group;
            public string Name;
            public Func<DMesh3> BuildMesh;
            public MeshMiteredOffset.OffsetModes Mode;
            public double Distance;
            public double MiterLimit;
            public bool IsConvex;
            public int SeededDistanceSeed;
        }

        static DMesh3 MakeBox(double sx, double sy, double sz) =>
            new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5))
            }.Generate().MakeDMesh();

        static DMesh3 RotateMesh(DMesh3 src, double ax, double ay, double az, double deg)
        {
            Vector3d axis = new Vector3d(ax, ay, az).Normalized;
            double halfRad = (deg * Math.PI / 180.0) * 0.5;
            double s = Math.Sin(halfRad), c = Math.Cos(halfRad);
            var q = new Quaterniond(axis.x * s, axis.y * s, axis.z * s, c);
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, q * m.GetVertex(vid));
            return m;
        }

        static DMesh3 MakeCubeSphere(int edgeVerts) =>
            new Sphere3Generator_NormalizedCube {
                Radius = 1.0,
                EdgeVertices = edgeVerts
            }.Generate().MakeDMesh();

        static DMesh3 MakeOpenWaveSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * Math.Sin(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            return m;
        }

        static DMesh3 MakeFlangedCone(int slices)
        {
            var m = new DMesh3();
            double[] radii = { 1.4, 1.4, 1.0, 0.05 };
            double[] zs = { -0.4, 0.0, 0.0, 2.0 };
            var ring = new int[4, slices];
            for (int r = 0; r < 4; ++r)
                for (int i = 0; i < slices; ++i) {
                    double a = 2.0 * Math.PI * i / slices;
                    ring[r, i] = m.AppendVertex(new Vector3d(
                        radii[r] * Math.Cos(a),
                        radii[r] * Math.Sin(a),
                        zs[r]));
                }
            int botC = m.AppendVertex(new Vector3d(0, 0, zs[0]));
            int topC = m.AppendVertex(new Vector3d(0, 0, zs[3]));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(botC, ring[0, j], ring[0, i]);
                m.AppendTriangle(topC, ring[3, i], ring[3, j]);
                for (int r = 0; r < 3; ++r) {
                    m.AppendTriangle(ring[r, i], ring[r, j], ring[r + 1, j]);
                    m.AppendTriangle(ring[r, i], ring[r + 1, j], ring[r + 1, i]);
                }
            }
            return m;
        }

        static DMesh3 MakeBoredCone(int slices)
        {
            // Cone (r=1.0 at z=0 to r=0.05 at z=2.0) with a cylindrical bore (r=0.4) at z in [0, 0.6].
            var m = new DMesh3();
            double[] radii = { 0.4, 0.4, 1.0, 0.05 };
            double[] zs = { 0.6, 0.0, 0.0, 2.0 };
            var ring = new int[4, slices];
            for (int r = 0; r < 4; ++r)
                for (int i = 0; i < slices; ++i) {
                    double a = 2.0 * Math.PI * i / slices;
                    ring[r, i] = m.AppendVertex(new Vector3d(
                        radii[r] * Math.Cos(a),
                        radii[r] * Math.Sin(a),
                        zs[r]));
                }
            int boreTopC = m.AppendVertex(new Vector3d(0, 0, zs[0]));
            int tipC = m.AppendVertex(new Vector3d(0, 0, zs[3]));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(boreTopC, ring[0, j], ring[0, i]);
                m.AppendTriangle(tipC, ring[3, i], ring[3, j]);
                for (int r = 0; r < 3; ++r) {
                    m.AppendTriangle(ring[r, i], ring[r, j], ring[r + 1, j]);
                    m.AppendTriangle(ring[r, i], ring[r + 1, j], ring[r + 1, i]);
                }
            }
            return m;
        }

        static List<CaseSpec> BuildCatalogue()
        {
            var list = new List<CaseSpec> {
                // Quick smoke cases
                new CaseSpec { Group = "quick", Name = "Box_Out", BuildMesh = () => MakeBox(1.2, 0.9, 1.5), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "quick", Name = "RotBox_Out", BuildMesh = () => RotateMesh(MakeBox(1.2, 0.9, 1.5), 1, 2, 3, 37.0), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "quick", Name = "FlangedCone8_In", BuildMesh = () => MakeFlangedCone(8), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "quick", Name = "WaveSheet8x8_DS", BuildMesh = () => MakeOpenWaveSheet(8, 8), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05, MiterLimit = 4.0 },

                // WaveSheet (#2464 open-sheet cliff)
                new CaseSpec { Group = "wavesheet", Name = "WaveSheet8x8_DS", BuildMesh = () => MakeOpenWaveSheet(8, 8), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "wavesheet", Name = "WaveSheet16x16_DS", BuildMesh = () => MakeOpenWaveSheet(16, 16), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "wavesheet", Name = "WaveSheet24x24_DS", BuildMesh = () => MakeOpenWaveSheet(24, 24), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05, MiterLimit = 4.0 },

                // Sharp tips (#1806)
                new CaseSpec { Group = "cones", Name = "FlangedCone8_In", BuildMesh = () => MakeFlangedCone(8), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "cones", Name = "FlangedCone16_In", BuildMesh = () => MakeFlangedCone(16), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "cones", Name = "FlangedCone24_In", BuildMesh = () => MakeFlangedCone(24), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "cones", Name = "BoredCone8_In", BuildMesh = () => MakeBoredCone(8), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "cones", Name = "BoredCone16_In", BuildMesh = () => MakeBoredCone(16), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },
                new CaseSpec { Group = "cones", Name = "BoredCone24_In", BuildMesh = () => MakeBoredCone(24), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MiterLimit = 4.0 },

                // Smooth spheres (#2040, #2299)
                new CaseSpec { Group = "sphere", Name = "CubeSphere8_Out", BuildMesh = () => MakeCubeSphere(8), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere8_In", BuildMesh = () => MakeCubeSphere(8), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere8_DS", BuildMesh = () => MakeCubeSphere(8), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere12_Out", BuildMesh = () => MakeCubeSphere(12), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere12_In", BuildMesh = () => MakeCubeSphere(12), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere12_DS", BuildMesh = () => MakeCubeSphere(12), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere16_Out", BuildMesh = () => MakeCubeSphere(16), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },
                new CaseSpec { Group = "sphere", Name = "CubeSphere16_In", BuildMesh = () => MakeCubeSphere(16), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.10, MiterLimit = 4.0, IsConvex = true },

                // Seeded non-convex solids (#2114)
                new CaseSpec { Group = "seeded", Name = "N2114_1030101_Out", Mode = MeshMiteredOffset.OffsetModes.Outward, MiterLimit = 1.5, SeededDistanceSeed = 1030101 },
                new CaseSpec { Group = "seeded", Name = "N2114_1030113_Out", Mode = MeshMiteredOffset.OffsetModes.Outward, MiterLimit = 1.5, SeededDistanceSeed = 1030113 }
            };
            return list;
        }

        static int Main(string[] args)
        {
            var selectedGroups = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            string onlyCase = null;
            bool runOracle = false;
            bool noConvexFastPath = false;
            int reps = 1;

            for (int i = 0; i < args.Length; ++i) {
                string a = args[i];
                if (a == "--quick") selectedGroups.Add("quick");
                else if (a == "--wavesheet") selectedGroups.Add("wavesheet");
                else if (a == "--cones") selectedGroups.Add("cones");
                else if (a == "--sphere") selectedGroups.Add("sphere");
                else if (a == "--seeded") selectedGroups.Add("seeded");
                else if (a == "--all") {
                    selectedGroups.Add("wavesheet");
                    selectedGroups.Add("cones");
                    selectedGroups.Add("sphere");
                    selectedGroups.Add("seeded");
                } else if (a == "--oracle") runOracle = true;
                else if (a == "--no-convex-fast-path") noConvexFastPath = true;
                else if (a == "--case" && i + 1 < args.Length) onlyCase = args[++i];
                else if (a == "--reps" && i + 1 < args.Length && int.TryParse(args[++i], out int r) && r >= 1) reps = r;
                else if (a == "--help" || a == "-h") {
                    Console.WriteLine("Usage: MeshMiteredOffsetProvenance [--quick|--wavesheet|--cones|--sphere|--seeded|--all] [--case <name>] [--oracle] [--no-convex-fast-path] [--reps N]");
                    return 0;
                }
            }
            if (selectedGroups.Count == 0 && onlyCase == null)
                selectedGroups.Add("quick");

            var catalogue = BuildCatalogue();
            var toRun = new List<CaseSpec>();
            var seenNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            foreach (var c in catalogue) {
                if (onlyCase != null) {
                    if (string.Equals(c.Name, onlyCase, StringComparison.OrdinalIgnoreCase) && seenNames.Add(c.Name))
                        toRun.Add(c);
                } else if (selectedGroups.Contains(c.Group) && seenNames.Add(c.Name)) {
                    toRun.Add(c);
                }
            }
            if (toRun.Count == 0) {
                Console.Error.WriteLine($"No matching cases found (case={onlyCase ?? "<none>"}).");
                return 2;
            }

            bool anyOracleFail = false;
            foreach (var spec in toRun) {
                DMesh3 input;
                double d;
                if (spec.SeededDistanceSeed != 0) {
                    input = MiteredOffsetProvenance.BuildSeededSolid(spec.SeededDistanceSeed, out d);
                } else {
                    input = spec.BuildMesh();
                    d = spec.Distance;
                }

                var timesMs = new List<double>(reps);
                MeshMiteredOffset lastOp = null;
                MiteredOffsetProvenance.ProvenanceReport lastProv = null;
                bool lastOk = false;

                for (int r = 0; r < reps; ++r) {
                    var op = new MeshMiteredOffset {
                        Mesh = new DMesh3(input),
                        Mode = spec.Mode,
                        Distance = d,
                        MiterLimit = spec.MiterLimit,
                        SafeRounding = true,
                        SimplifyFlatRegions = true
                    };
                    MiteredOffsetProvenance.ProvenanceReport prov = MiteredOffsetProvenance.ComputeWithProvenance(
                        op, out bool ok, disableConvexFastPath: noConvexFastPath);
                    timesMs.Add(prov.TotalMs);
                    lastOp = op;
                    lastProv = prov;
                    lastOk = ok;
                }

                timesMs.Sort();
                double medianMs = timesMs[timesMs.Count / 2];
                string clean = (lastOk && lastOp.Result != null)
                    ? MeshRobustRepair.NotCleanReason(lastOp.Result, checkSelfIntersections: true)
                    : lastOp.Status.ToString();
                string cleanTag = string.IsNullOrEmpty(clean) ? "CLEAN" : $"DIRTY({clean})";

                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "CASE {0} | mode={1} inT={2} d={3:G5} ml={4:G3} | status={5} {6} outT={7} rem={8} rev={9} ret={10} | ms={11:F1} (preClean={12:F1} postBool={13:F1})",
                    spec.Name, spec.Mode, input.TriangleCount, d, spec.MiterLimit,
                    lastOp.Status, cleanTag,
                    lastOp.Result?.TriangleCount ?? 0,
                    lastProv.SimplifyVerticesRemoved, lastProv.SimplifyReverted ? "T" : "F", lastProv.SimplifySelfIntersectionRetries,
                    medianMs, lastProv.ConstructUnionRoundMs, lastProv.CleanupVerifyMs));

                Console.Write(lastProv.FormatSummary());

                if (runOracle) {
                    if (!lastOk || lastOp.Result == null || lastOp.Result.TriangleCount == 0 || !string.IsNullOrEmpty(clean)) {
                        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                            "  oracle.clean:       FAIL (status={0} clean={1} outT={2})",
                            lastOp.Status, cleanTag, lastOp.Result?.TriangleCount ?? 0));
                        anyOracleFail = true;
                        continue;
                    }
                    var cont = MiteredOffsetOracle.CheckSampledContainment(
                        input, lastOp.Result, spec.Mode, d, spec.MiterLimit,
                        isConvexInput: spec.IsConvex, volumeSamples: 1000);
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  oracle.containment: {0} (samples={1} surf={2} rimSkip={3}/{4} minD={5:G5} maxD={6:G5}){7}",
                        cont.Passed ? "PASS" : "FAIL",
                        cont.SamplesChecked, cont.SurfaceSamplesChecked,
                        cont.RimExemptedSamples, cont.RimExemptedSurfaceSamples,
                        cont.MinObservedSurfaceDist, cont.MaxObservedSurfaceDist,
                        cont.Passed ? "" : " :: " + cont.FailureSummary));
                    if (!cont.Passed)
                        anyOracleFail = true;

                    if (spec.IsConvex && (spec.Mode == MeshMiteredOffset.OffsetModes.Outward || spec.Mode == MeshMiteredOffset.OffsetModes.Inward)) {
                        var cref = MiteredOffsetOracle.CheckConvexReference(input, lastOp.Result, spec.Mode, d);
                        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                            "  oracle.convexRef:   {0} (refV={1:G6} resV={2:G6} maxResToRef={3:G4} maxRefToRes={4:G4}){5}",
                            cref.Passed ? "PASS" : "FAIL",
                            cref.RefVolume, cref.ResVolume, cref.MaxResToRefDist, cref.MaxRefToResDist,
                            cref.Passed ? "" : " :: " + cref.FailureSummary));
                        if (!cref.Passed)
                            anyOracleFail = true;
                    }
                }
            }

            return anyOracleFail ? 1 : 0;
        }
    }
}
