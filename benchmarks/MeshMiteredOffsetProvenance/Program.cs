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
                } else if (a == "--spike-c1") return RunC1Spike(args, runPv: true, runMixed: true, runSaddle: true, runDrift: true, reps);
                else if (a == "--spike-pv") return RunC1Spike(args, runPv: true, runMixed: false, runSaddle: false, runDrift: false, reps);
                else if (a == "--spike-mixed") return RunC1Spike(args, runPv: false, runMixed: true, runSaddle: false, runDrift: false, reps);
                else if (a == "--spike-saddle") return RunC1Spike(args, runPv: false, runMixed: false, runSaddle: true, runDrift: false, reps);
                else if (a == "--spike-drift") return RunC1Spike(args, runPv: false, runMixed: false, runSaddle: false, runDrift: true, reps);
                else if (a == "--spike-aw") return RunAurenhammerSpike(args, runFills: true, runMixed: true, run2424: true);
                else if (a == "--spike-aw-fills") return RunAurenhammerSpike(args, runFills: true, runMixed: false, run2424: false);
                else if (a == "--spike-aw-mixed") return RunAurenhammerSpike(args, runFills: false, runMixed: true, run2424: false);
                else if (a == "--spike-aw-2424") return RunAurenhammerSpike(args, runFills: false, runMixed: false, run2424: true);
                else if (a == "--oracle") runOracle = true;
                else if (a == "--no-convex-fast-path") noConvexFastPath = true;
                else if (a == "--case" && i + 1 < args.Length) onlyCase = args[++i];
                else if (a == "--reps" && i + 1 < args.Length && int.TryParse(args[++i], out int r) && r >= 1) reps = r;
                else if (a == "--help" || a == "-h") {
                    Console.WriteLine("Usage: MeshMiteredOffsetProvenance [--quick|--wavesheet|--cones|--sphere|--seeded|--all|--spike-c1|--spike-pv|--spike-mixed|--spike-saddle|--spike-drift|--spike-aw|--spike-aw-fills|--spike-aw-mixed|--spike-aw-2424] [--case <name>] [--count N] [--oracle] [--no-convex-fast-path] [--reps N]");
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

        static int RunC1Spike(string[] args, bool runPv, bool runMixed, bool runSaddle, bool runDrift, int defaultReps)
        {
            int reps = 3;
            bool explicitReps = false;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--reps" && i + 1 < args.Length && int.TryParse(args[++i], out int r) && r >= 1) {
                    reps = r;
                    explicitReps = true;
                }
            }
            if (!explicitReps && defaultReps > 1) reps = defaultReps;

            if (runPv) {
                Console.WriteLine("=== SPIKE 1: Exact BigInteger Voronoi Cone P_v = {0} Classification (Zero Tolerance) ===");
                var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)[] {
                    ("WaveSheet8x8_DS", MakeOpenWaveSheet(8, 8), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("WaveSheet16x16_DS", MakeOpenWaveSheet(16, 16), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("WaveSheet24x24_DS", MakeOpenWaveSheet(24, 24), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0),
                };
                foreach (var c in cases) {
                    var row = MiteredOffsetC1BenchSpike.RunExactVoronoiOnCase(c.name, c.mesh, c.mode, c.d, c.ml);
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "PV {0,-20} | emitted={1,4} saddle={2,3} | saddlePvZero(exactDiff)={3,3} ({4,5:F1}%) farkasCert={5,3} saddlePvZero(dblNorm)={6,3} diffAgreeDisagree={7} | saddlePvNonZero: int={8} bnd={9} posSide={10} oppSideOnly={11} | mixed={12} mixedPvZero={13} mixedPosSide={14}",
                        row.Name, row.EmittedCorners, row.SaddleCorners,
                        row.SaddlePvZeroExactDiff,
                        row.SaddleCorners > 0 ? 100.0 * row.SaddlePvZeroExactDiff / row.SaddleCorners : 0.0,
                        row.SaddleFarkasCertified, row.SaddlePvZeroDoubleNorm, row.ExactDiffVsDoubleNormDisagreements,
                        row.SaddlePvNonZeroStrictInterior, row.SaddlePvNonZeroBoundaryOnly,
                        row.SaddlePvNonZeroPositiveSide, row.SaddlePvNonZeroOppositeSideOnly,
                        row.MixedConvexLikeCorners, row.MixedConvexLikePvZero, row.MixedConvexLikePvPositiveSide));
                }
                // Also run on N2114_1030101_Out
                {
                    DMesh3 m = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d);
                    var row = MiteredOffsetC1BenchSpike.RunExactVoronoiOnCase("N2114_1030101_Out", m, MeshMiteredOffset.OffsetModes.Outward, d, 1.5);
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "PV {0,-20} | emitted={1,4} saddle={2,3} | saddlePvZero(exactDiff)={3,3} farkasCert={4,3} diffAgreeDisagree={5} | mixed={6} mixedPvZero={7} mixedPosSide={8}",
                        row.Name, row.EmittedCorners, row.SaddleCorners,
                        row.SaddlePvZeroExactDiff, row.SaddleFarkasCertified, row.ExactDiffVsDoubleNormDisagreements,
                        row.MixedConvexLikeCorners, row.MixedConvexLikePvZero, row.MixedConvexLikePvPositiveSide));
                }
            }

            if (runMixed) {
                string filterCase = null;
                for (int i = 0; i < args.Length; ++i)
                    if (args[i] == "--case" && i + 1 < args.Length) filterCase = args[++i];

                Console.WriteLine("=== SPIKE 2: Scratch C1 Prototype at Mixed Vertices (Pieces, Interleaved Runtime vs Master, Exact SymDiff) ===");
                var mixedCases = new List<(string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> {
                    ("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0)
                };
                {
                    DMesh3 m1 = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d1);
                    mixedCases.Add(("N2114_1030101_Out", m1, MeshMiteredOffset.OffsetModes.Outward, d1, 1.5));
                    DMesh3 m2 = MiteredOffsetProvenance.BuildSeededSolid(1030113, out double d2);
                    mixedCases.Add(("N2114_1030113_Out", m2, MeshMiteredOffset.OffsetModes.Outward, d2, 1.5));
                }
                if (filterCase != null)
                    mixedCases.RemoveAll(c => !string.Equals(c.name, filterCase, StringComparison.OrdinalIgnoreCase));

                var modes = new[] {
                    MiteredOffsetC1BenchSpike.CornerPrototypeMode.C1Tier1Only,
                    MiteredOffsetC1BenchSpike.CornerPrototypeMode.C1MixedOnly,
                    MiteredOffsetC1BenchSpike.CornerPrototypeMode.C1Tier1AndMixed
                };

                foreach (var c in mixedCases) {
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "\n--- CASE {0} (inT={1} d={2:G5} ml={3:G3}, interleaved reps={4}) ---",
                        c.name, c.mesh.TriangleCount, c.d, c.ml, reps));

                    // Baseline: run Legacy harness once for work-frame reference + provenance.
                    var legacyRun = MiteredOffsetC1BenchSpike.RunPrototypePipeline(c.name, c.mesh, c.mode, c.d, c.ml,
                        MiteredOffsetC1BenchSpike.CornerPrototypeMode.Legacy, collectProvenance: true);

                    // Reference master MeshMiteredOffset (both SimplifyFlatRegions=false and true) for exact parity check.
                    var masterRefOp = new MeshMiteredOffset {
                        Mesh = new DMesh3(c.mesh),
                        Mode = c.mode,
                        Distance = c.d,
                        MiterLimit = c.ml,
                        SafeRounding = true,
                        SimplifyFlatRegions = true
                    };
                    var masterRefProv = MiteredOffsetProvenance.ComputeWithProvenance(masterRefOp, out bool masterRefOk);
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  MASTER_PARITY ok={0} masterPcs={1} legacyHarnessPcs={2} delta={3} (nonPos={4} cancel={5}/{6}) | masterFullMs={7:F1} (preClean={8:F1} postBool={9:F1})",
                        masterRefOk, masterRefProv.TotalPieces, legacyRun.TotalPieces,
                        legacyRun.TotalPieces - masterRefProv.TotalPieces,
                        legacyRun.NonPositivePolyhedron, legacyRun.CancelledPairs, masterRefProv.CancelledPairs,
                        masterRefProv.TotalMs, masterRefProv.ConstructUnionRoundMs, masterRefProv.CleanupVerifyMs));

                    foreach (var pm in modes) {
                        var masterTimes = new List<double>(reps);
                        var protoTimes = new List<double>(reps);
                        MiteredOffsetC1BenchSpike.C1PrototypeRunResult protoFirst = null;

                        for (int r = 0; r < reps; ++r) {
                            // Master with SimplifyFlatRegions = false (Stage 1+2 plus post-boolean distance/cleanliness verify)
                            var swM = Stopwatch.StartNew();
                            var opM = new MeshMiteredOffset {
                                Mesh = new DMesh3(c.mesh),
                                Mode = c.mode,
                                Distance = c.d,
                                MiterLimit = c.ml,
                                SafeRounding = true,
                                SimplifyFlatRegions = false
                            };
                            opM.Compute();
                            swM.Stop();
                            masterTimes.Add(swM.Elapsed.TotalMilliseconds);

                            var pr = MiteredOffsetC1BenchSpike.RunPrototypePipeline(c.name, c.mesh, c.mode, c.d, c.ml,
                                pm, collectProvenance: r == 0);
                            protoTimes.Add(pr.ElapsedMs);
                            if (r == 0) protoFirst = pr;
                        }
                        masterTimes.Sort();
                        protoTimes.Sort();
                        double medM = masterTimes[masterTimes.Count / 2];
                        double medP = protoTimes[protoTimes.Count / 2];
                        double speedup = medP > 0 ? medM / medP : 0.0;

                        long totDelta = legacyRun.TotalPieces - protoFirst.TotalPieces;
                        long slabDelta = legacyRun.CornerSlabPieces - protoFirst.CornerSlabPieces;
                        long outerDelta = legacyRun.CornerOuterPieces - protoFirst.CornerOuterPieces;

                        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                            "  MODE {0,-16} | ok={1} ({2}) clean={3} nonPos={4} | C1={5}/{6} (fb={7} maxSnap={8:G3} unsnapSlab={9} unsnapOut={10}) | totPcs={11,7} (d={12,7:+0;-0;0} {13,5:F1}%) slab={14,7} (d={15,7:+0;-0;0} {16,5:F1}%) outer={17,7} (d={18,7:+0;-0;0} {19,5:F1}%) cancel={20} | ms: master={21:F1} proto={22:F1} ({23:F2}x)",
                            pm, protoFirst.BooleanOk, protoFirst.BooleanStatus, protoFirst.RoundingClean, protoFirst.NonPositivePolyhedron,
                            protoFirst.C1Succeeded, protoFirst.C1Attempted, protoFirst.C1FailedClosed, protoFirst.MaxSnapDriftNorm,
                            protoFirst.C1UnsnappedSlabVerts, protoFirst.C1UnsnappedOuterOnlyVerts,
                            protoFirst.TotalPieces, -totDelta, legacyRun.TotalPieces > 0 ? 100.0 * totDelta / legacyRun.TotalPieces : 0.0,
                            protoFirst.CornerSlabPieces, -slabDelta, legacyRun.TotalPieces > 0 ? 100.0 * slabDelta / legacyRun.TotalPieces : 0.0,
                            protoFirst.CornerOuterPieces, -outerDelta, legacyRun.TotalPieces > 0 ? 100.0 * outerDelta / legacyRun.TotalPieces : 0.0,
                            protoFirst.CancelledPairs, medM, medP, speedup));
                        if (!protoFirst.BooleanOk && !string.IsNullOrEmpty(protoFirst.BooleanError))
                            Console.WriteLine("    boolError: " + protoFirst.BooleanError);

                        if (protoFirst.FallbackReasons.Count > 0) {
                            var parts = new List<string>();
                            foreach (var kv in protoFirst.FallbackReasons) parts.Add(kv.Key + "=" + kv.Value);
                            parts.Sort();
                            Console.WriteLine("    fallbacks: " + string.Join(", ", parts));
                        }

                        if (pm != MiteredOffsetC1BenchSpike.CornerPrototypeMode.Legacy && protoFirst.BooleanOk && protoFirst.WorkResultMesh != null) {
                            var sd = MiteredOffsetC1BenchSpike.MeasureSymDiffAndOracle(
                                legacyRun.WorkResultMesh, protoFirst.WorkResultMesh, legacyRun.WorkInputMesh,
                                legacyRun.DWork, legacyRun.ScaleExp, c.mode, c.ml, isOpenInput: false);
                            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                                "    SYMDIFF oldV={0:G9} newV={1:G9} relV={2:G3} | old\\new(ok={3} T={4} V={5:G4} maxD={6:G3}) | new\\old(ok={7} T={8} V={9:G4} maxD={10:G3}) | symV={11:G4} | minVtxD/d={12:G6} below0.999d={13} | oracle={14}",
                                sd.OldVolume, sd.NewVolume, sd.RelVolDiff,
                                sd.OldMinusNewOk, sd.OldMinusNewTris, sd.OldMinusNewVolume, sd.OldMinusNewMaxDistToNew,
                                sd.NewMinusOldOk, sd.NewMinusOldTris, sd.NewMinusOldVolume, sd.NewMinusOldMaxDistToOld,
                                sd.SymDiffVolume, sd.MinResultVertexDistOverD, sd.ResultVertsBelow0999D, sd.OracleSummary));
                        }
                    }
                }
            }

            if (runSaddle) {
                Console.WriteLine("\n=== SPIKE 3: WaveSheet Lost Saddle Miter Fill (Volume, Max Distance, Entirely Above d?) ===");
                var wsCases = new (string name, DMesh3 mesh, MiteredOffsetC1BenchSpike.CornerPrototypeMode mode)[] {
                    ("WaveSheet8x8_DS[PvZero]", MakeOpenWaveSheet(8, 8), MiteredOffsetC1BenchSpike.CornerPrototypeMode.OmitPvZeroSaddleCorners),
                    ("WaveSheet16x16_DS[PvZero]", MakeOpenWaveSheet(16, 16), MiteredOffsetC1BenchSpike.CornerPrototypeMode.OmitPvZeroSaddleCorners),
                    ("WaveSheet24x24_DS[PvZero]", MakeOpenWaveSheet(24, 24), MiteredOffsetC1BenchSpike.CornerPrototypeMode.OmitPvZeroSaddleCorners),
                    ("WaveSheet24x24_DS[NoPosPv]", MakeOpenWaveSheet(24, 24), MiteredOffsetC1BenchSpike.CornerPrototypeMode.OmitNoPositiveSidePvSaddleCorners),
                    ("WaveSheet24x24_DS[AllSaddle]", MakeOpenWaveSheet(24, 24), MiteredOffsetC1BenchSpike.CornerPrototypeMode.OmitAllSaddleCorners),
                };
                foreach (var c in wsCases) {
                    var sm = MiteredOffsetC1BenchSpike.MeasureWaveSheetSaddleFill(c.name, c.mesh, 0.05, 4.0, timingReps: reps, omitMode: c.mode);
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "SADDLE {0,-28} | omitted={1,3} | pcs: {2}->{3} (-{4:F1}%) | ms: {5:F1}->{6:F1} ({7:F2}x) | oldV={8:G8} newV={9:G8}",
                        sm.CaseName, sm.SaddleCornersOmitted, sm.OldPieces, sm.NewPieces, sm.PieceReductionPct,
                        sm.OldMedianMs, sm.NewMedianMs, sm.Speedup, sm.OldVolume, sm.NewVolume));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  LOST(old\\new): ok={0} T={1} comps={2} V={3:G6} ({4:F4}% of old, {5:G4}/saddle) | dist/d: min={6:G7} p01={7:G6} med={8:G6} max={9:G7} | belowD={10}/{11} (<0.9999d={12}, <0.999d={13}) entirelyAboveD={14}",
                        sm.LostBoolOk, sm.LostTris, sm.LostComponents, sm.LostVolume, sm.LostVolumePctOfOld, sm.LostVolumePerSaddle,
                        sm.LostMinDistOverD, sm.LostP01DistOverD, sm.LostMedianDistOverD, sm.LostMaxDistOverD,
                        sm.LostSamplesBelowD, sm.LostSamplesTotal, sm.LostSamplesBelow09999D, sm.LostSamplesBelow0999D, sm.EntirelyAboveD));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  GAINED(new\\old): ok={0} T={1} V={2:G4} | noSaddleMinVtxD/d={3:G7} below0.999d={4} | oracle={5}",
                        sm.GainedBoolOk, sm.GainedTris, sm.GainedVolume,
                        sm.NoSaddleMinVertexDistOverD, sm.NoSaddleVertsBelow0999D, sm.NoSaddleOracleSummary));
                }
            }

            if (runDrift) {
                Console.WriteLine("\n=== SPIKE 4: Drift |n_f . dir_e| and d * |n_f . dir_e| vs clipEps (Raw vs Canonicalized Normals) ===");
                var driftCases = new List<(string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> {
                    ("WaveSheet24x24_DS", MakeOpenWaveSheet(24, 24), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0),
                    ("FlangedCone24_In", MakeFlangedCone(24), MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0),
                    ("BoredCone24_In", MakeBoredCone(24), MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0),
                };
                {
                    DMesh3 m1 = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d1);
                    driftCases.Add(("N2114_1030101_Out", m1, MeshMiteredOffset.OffsetModes.Outward, d1, 1.5));
                    DMesh3 m2 = MiteredOffsetProvenance.BuildSeededSolid(1030113, out double d2);
                    driftCases.Add(("N2114_1030113_Out", m2, MeshMiteredOffset.OffsetModes.Outward, d2, 1.5));
                }
                double[] sliverRatios = { 1e-2, 1e-4, 1e-6, 1e-8 };
                foreach (double sr in sliverRatios)
                    driftCases.Add(($"SliverBox_{sr:E0}", MiteredOffsetC1BenchSpike.MakeSliverFaceBox(sr), MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0));

                foreach (var c in driftCases) {
                    var dr = MiteredOffsetC1BenchSpike.MeasureSliverDrift(c.name, c.mesh, c.mode, c.d, c.ml);
                    PrintDriftRow(dr);
                }

                // Sweep 20 SeededSolid meshes with allowSlivers: true!
                int totCorners = 0, totPairs = 0;
                int rawCExceed = 0, rawPExceed = 0, canonCExceed = 0, canonPExceed = 0;
                int rawP1e9 = 0, canonP1e9 = 0, rawWork1e11 = 0, canonWork1e11 = 0;
                double maxRaw = 0, maxCanon = 0, maxRawWork = 0, maxCanonWork = 0;
                for (int seed = 1030101; seed < 1030121; ++seed) {
                    DMesh3 sm = MiteredOffsetC1BenchSpike.BuildSeededSolidWithSlivers(seed, out double sd);
                    var dr = MiteredOffsetC1BenchSpike.MeasureSliverDrift($"SliverSeed_{seed}", sm, MeshMiteredOffset.OffsetModes.Outward, sd, 1.5);
                    totCorners += dr.CornersEvaluated;
                    totPairs += dr.FaceEdgePairs;
                    rawCExceed += dr.RawCornersExceedClipEpsNorm;
                    rawPExceed += dr.RawPairsExceedClipEpsNorm;
                    rawP1e9 += dr.RawPairsExceed1e9;
                    rawWork1e11 += dr.RawPairsExceedRawWork1e11;
                    canonCExceed += dr.CanonCornersExceedClipEpsNorm;
                    canonPExceed += dr.CanonPairsExceedClipEpsNorm;
                    canonP1e9 += dr.CanonPairsExceed1e9;
                    canonWork1e11 += dr.CanonPairsExceedRawWork1e11;
                    if (dr.MaxRawDot > maxRaw) maxRaw = dr.MaxRawDot;
                    if (dr.MaxCanonDot > maxCanon) maxCanon = dr.MaxCanonDot;
                    if (dr.MaxRawWorkDrift > maxRawWork) maxRawWork = dr.MaxRawWorkDrift;
                    if (dr.MaxCanonWorkDrift > maxCanonWork) maxCanonWork = dr.MaxCanonWorkDrift;
                }
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "DRIFT SeededSlivers(20) | corners={0} pairs={1} | RAW: maxDot={2:G3} maxWork={3:G3} >clipEpsNorm: {4} pairs / {5} corners ({6:F2}%), >1e-9: {7} pairs, work>1e-11: {8} | CANON: maxDot={9:G3} maxWork={10:G3} >clipEpsNorm: {11} pairs / {12} corners ({13:F2}%), >1e-9: {14} pairs, work>1e-11: {15}",
                    totCorners, totPairs, maxRaw, maxRawWork, rawPExceed, rawCExceed,
                    totCorners > 0 ? 100.0 * rawCExceed / totCorners : 0.0, rawP1e9, rawWork1e11,
                    maxCanon, maxCanonWork, canonPExceed, canonCExceed,
                    totCorners > 0 ? 100.0 * canonCExceed / totCorners : 0.0, canonP1e9, canonWork1e11));
            }

            return 0;
        }

        static void PrintDriftRow(MiteredOffsetC1BenchSpike.SliverDriftRow dr)
        {
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "DRIFT {0,-20} | dW={1:G4} epsN={2:G2} corners={3,4} pairs={4,6} | RAW: maxDot={5:G3} p99={6:G3} maxW={7:G3} >epsN={8}/{9}c ({10:F2}%) >1e-9={11} w>1e-11={12} | CANON: maxDot={13:G3} p99={14:G3} maxW={15:G3} >epsN={16}/{17}c ({18:F2}%) >1e-9={19} w>1e-11={20}",
                dr.Name, dr.DWork, dr.ClipEpsNorm, dr.CornersEvaluated, dr.FaceEdgePairs,
                dr.MaxRawDot, dr.P99RawDot, dr.MaxRawWorkDrift,
                dr.RawPairsExceedClipEpsNorm, dr.RawCornersExceedClipEpsNorm,
                dr.CornersEvaluated > 0 ? 100.0 * dr.RawCornersExceedClipEpsNorm / dr.CornersEvaluated : 0.0,
                dr.RawPairsExceed1e9, dr.RawPairsExceedRawWork1e11,
                dr.MaxCanonDot, dr.P99CanonDot, dr.MaxCanonWorkDrift,
                dr.CanonPairsExceedClipEpsNorm, dr.CanonCornersExceedClipEpsNorm,
                dr.CornersEvaluated > 0 ? 100.0 * dr.CanonCornersExceedClipEpsNorm / dr.CornersEvaluated : 0.0,
                dr.CanonPairsExceed1e9, dr.CanonPairsExceedRawWork1e11));
        }

        static int RunAurenhammerSpike(string[] args, bool runFills, bool runMixed, bool run2424)
        {
            int count = 10;
            int maxVerts = -1;
            bool verbose = false;
            string filterCase = null;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--count" && i + 1 < args.Length && int.TryParse(args[++i], out int c) && c >= 1)
                    count = c;
                else if (args[i] == "--max-verts" && i + 1 < args.Length && int.TryParse(args[++i], out int mv) && mv >= 1)
                    maxVerts = mv;
                else if (args[i] == "--verbose")
                    verbose = true;
                else if (args[i] == "--case" && i + 1 < args.Length)
                    filterCase = args[++i];
            }

            if (runFills) {
                Console.WriteLine("=== AW-1: Exact Rational Volumes of Four Fills on WaveSheet24 Saddle Vertices (Aurenhammer & Walzl 2016) ===");
                DMesh3 ws24 = MakeOpenWaveSheet(24, 24);
                var rows = MiteredOffsetC1Spike.RunWaveSheet24FourFillExperiment(ws24, count);
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "Evaluated {0} WaveSheet24 saddle corners in exact BigRat arithmetic (volumes in normalized q^3 units; multiply by dWork^3 for work units):",
                    rows.Count));
                foreach (var r in rows) {
                    double d3 = r.DWork * r.DWork * r.DWork;
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "AW1 v={0,4} side={1,2:+0;-0;0} pv={2,-11} pat={3,-8} (R={4} cells={5} min={6} max={7}) inv={8} rad={9} diffBoxInd={10} allBoxInd={11} max==CNF:{12} min==DNF:{13}",
                        r.VertexId, (int)r.Side, r.ExactPvClass, r.EdgeSignPattern, r.BoxR, r.ArrCellCount, r.SigmaMinCells, r.SigmaMaxCells,
                        r.InvariantsOk, r.RadialVisOk, r.DiffBoxIndependent, r.BoxIndependent, r.SigmaMaxEqualsCnf, r.SigmaMinEqualsDnf));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    FillVol(q^3): C1=0 | SigmaMin\\C1={0:E6} (C1\\SigmaMin={1:E6}, Prisms\\Min={2:E6}, Wedges\\Min={3:E6}, ClipWedges\\Min={4:E6}) | SigmaMax\\C1={5:E6} | SigmaMax\\SigmaMin={6:E6}",
                        r.VolSigmaMinAboveC1.ToDouble(), r.VolC1OutsideSigmaMin.ToDouble(),
                        r.VolPrismsOutsideSigmaMin.ToDouble(), r.VolWedgesOutsideSigmaMin.ToDouble(), r.VolClippedWedgesOutsideSigmaMin.ToDouble(),
                        r.VolSigmaMaxAboveC1.ToDouble(), r.VolSigmaMaxMinusSigmaMin.ToDouble()));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    Cap#2424: ok={0} eqMin={1} eqMax={2} | #2424\\C1={3:E6} (C1\\#2424={4:E6}) | #2424\\Min={5:E6} Min\\#2424={6:E6} | Max\\#2424={7:E6} | fltRes={8:E2} distWelds={9}",
                        r.Cap2424Succeeded, r.Cap2424EqualsSigmaMin, r.Cap2424EqualsSigmaMax,
                        r.VolCap2424AboveC1.ToDouble(), r.VolC1OutsideCap2424.ToDouble(),
                        r.VolCap2424MinusSigmaMin.ToDouble(), r.VolSigmaMinMinusCap2424.ToDouble(),
                        r.VolSigmaMaxMinusCap2424.ToDouble(), r.Cap2424FloatMaxVertDiff, r.Cap2424DistinctWeldMerges));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    d-band: dBallInMin={0} allPWInMin={1} | Legacy: em={2} leg\\C1={3:E6} old\\Min={4:E6} Min\\old={5:E6} | dWork^3={6:E4}",
                        r.SigmaMinContainsDBall, r.SigmaMinContainsAllPrismsAndWedges,
                        r.LegacyEmitted, r.VolLegacyAboveC1.ToDouble(),
                        r.VolOldMinusSigmaMin.ToDouble(), r.VolSigmaMinMinusOld.ToDouble(), d3));
                }
            }

            if (runMixed) {
                Console.WriteLine("\n=== AW-2: Mixed Vertices of CubeSphere16 & N2114 — Does Old Fill Equal Sigma^-? ===");
                var mixedCases = new List<(string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> {
                    ("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0)
                };
                {
                    DMesh3 m1 = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d1);
                    mixedCases.Add(("N2114_1030101_Out", m1, MeshMiteredOffset.OffsetModes.Outward, d1, 1.5));
                    DMesh3 m2 = MiteredOffsetProvenance.BuildSeededSolid(1030113, out double d2);
                    mixedCases.Add(("N2114_1030113_Out", m2, MeshMiteredOffset.OffsetModes.Outward, d2, 1.5));
                }
                if (filterCase != null)
                    mixedCases.RemoveAll(c => !string.Equals(c.name, filterCase, StringComparison.OrdinalIgnoreCase));

                foreach (var c in mixedCases) {
                    var s = MiteredOffsetC1BenchSpike.RunMixedVsSigmaMinusExperiment(c.name, c.mesh, c.mode, c.d, c.ml, maxVerts, verbose);
                    string allPats = "";
                    foreach (var kv in s.AllPatternCounts) allPats += $"{kv.Key}:{kv.Value} ";
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "AW2 {0,-18} | mixed={1} (r1={2}, r>=2={3}) | exactSample={4} (r1={5}, r>=2={6}, skip={7}) | Min==Max:{8}/{4} r1(Min==Max==CNF):{9}/{5} max==CNF:{10}/{4} min==DNF:{11}/{4}",
                        s.CaseName, s.MixedCornersTotal, s.MixedR1Total, s.MixedRGe2Total,
                        s.AnalyzedExact, s.AnalyzedExactR1, s.AnalyzedExactRGe2, s.SkippedExact,
                        s.SigmaMinEqualsSigmaMax, s.R1MinEqMaxEqCnfCount, s.SigmaMaxEqualsCnfCount, s.SigmaMinEqualsDnfCount));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    EXACT_AUDIT: Old==Min:{0}/{1} Old>Min:{2} Old<Min:{3} Both:{4} | invFail={5} radFail={6} allPWInMin={7}/{1} | max(Old\\Min)={8:E4} max(Min\\Old)={9:E4} | exactMs={10:F0} symMs={11:F0}",
                        s.ExactOldEqualsSigmaMin, s.AnalyzedExact, s.OldLargerThanSigmaMin, s.OldSmallerThanSigmaMin, s.OldBothDiffFromSigmaMin,
                        s.InvariantsFailed, s.RadialVisFailed, s.SigmaMinContainsAllPW,
                        s.MaxVolOldMinusSigmaMinNorm, s.MaxVolSigmaMinMinusOldNorm, s.ExactAuditMs, s.SymDiffMs));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    ALL_PATTERNS: {0}", allPats.Trim()));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    FULL_MESH_SYMDIFF: boolOk={0} old\\new={1:E4} new\\old={2:E4} symDiff={3:E4} relV={4:E4} oracle={5} <0.999d={6} ({7})",
                        s.FullMeshBoolOk, s.FullMeshOldMinusNew, s.FullMeshNewMinusOld, s.FullMeshSymDiff,
                        s.FullMeshRelVolDiff, s.FullMeshOraclePass ? "PASS" : "FAIL", s.FullMeshSamplesBelow0999d, s.FullMeshNote));
                }
            }

            if (run2424) {
                Console.WriteLine("\n=== AW-3: #2424 build_vertex_distributive_cap Saddle Firing & Exact Rational Weld Audit (weldTolSq=1e-12) ===");
                var auditCases = new List<(string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> {
                    ("WaveSheet8x8_DS", MakeOpenWaveSheet(8, 8), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("WaveSheet16x16_DS", MakeOpenWaveSheet(16, 16), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("WaveSheet24x24_DS", MakeOpenWaveSheet(24, 24), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0),
                    ("CubeSphere8_DS", MakeCubeSphere(8), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("CubeSphere12_DS", MakeCubeSphere(12), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                    ("CubeSphere16_DS", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
                };
                {
                    DMesh3 m1 = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d1);
                    auditCases.Add(("N2114_1030101_Out", m1, MeshMiteredOffset.OffsetModes.Outward, d1, 1.5));
                    DMesh3 m2 = MiteredOffsetProvenance.BuildSeededSolid(1030113, out double d2);
                    auditCases.Add(("N2114_1030113_Out", m2, MeshMiteredOffset.OffsetModes.Outward, d2, 1.5));
                }
                if (filterCase != null)
                    auditCases.RemoveAll(c => !string.Equals(c.name, filterCase, StringComparison.OrdinalIgnoreCase));

                foreach (var c in auditCases) {
                    var a = MiteredOffsetC1Spike.RunBisectorCapAuditOnCase(c.name, c.mesh, c.mode, c.d, c.ml);
                    string failStr = "";
                    foreach (var kv in a.SaddleFailReasons)
                        failStr += $"{kv.Key}={kv.Value} ";
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "AW3 {0,-18} | closed={1} 2424Gate={2} (coreV={3}) | intV={4} | directOK={5}/{6} | SADDLE ok={7}/{8} (preFilt={9}, pre&ok={10}) | MIXED ok={11}/{12} | TIER1 ok={13}/{14}",
                        a.CaseName, a.IsClosed, a.Mesh2424Engaged, a.Mesh2424InteriorCoreVerts, a.InteriorVerts,
                        a.DirectSucceededTotal, a.DirectCallsTotal,
                        a.DirectSaddleSucceeded, a.DirectSaddleCalls, a.DirectSaddlePassedPreFilter, a.DirectSaddlePreFilterAndSucceeded,
                        a.DirectMixedSucceeded, a.DirectMixedCalls, a.DirectTier1Succeeded, a.DirectTier1Calls));
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "    WELD_AUDIT: PhA calls={0} merges={1} (exactSame={2} DISTINCT={3} [saddle={4}] dist=[{5:E3}..{6:E3}]) | PhB welds={7} DISTINCT={8} maxD={9:E3} | capsWithDist={10} (saddle={11}) | degCut={12} maxFltErr={13:E2} | sadFails: {14}",
                        a.PhaseAWeldCalls, a.PhaseATotalMerges, a.PhaseAExactSameMerges, a.PhaseADistinctMerges, a.PhaseADistinctMergesSaddle,
                        double.IsPositiveInfinity(a.PhaseAMinDistinctDist) ? 0.0 : a.PhaseAMinDistinctDist, a.PhaseAMaxDistinctDist,
                        a.PhaseBSplitWelds, a.PhaseBDistinctMerges, a.PhaseBMaxDistinctDist,
                        a.CapsWithDistinctMergeAll, a.CapsWithDistinctMergeSaddle,
                        a.ExactDegenerateCuts, a.MaxFloatToExactVertErr, failStr.Trim()));
                }
            }

            return 0;
        }
    }
}
