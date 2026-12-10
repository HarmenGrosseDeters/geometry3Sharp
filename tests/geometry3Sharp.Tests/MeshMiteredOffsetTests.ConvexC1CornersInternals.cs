// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal-hook tests for C1 strictly-convex Voronoi-cone corners:
    /// exact unrounded SymDiff bounds in units of ulp(M) * area, SafeRounding film comparison,
    /// ConvexC1CornerCount coverage, non-C1 zero-C1 bit-identity, reuse reset, and PairKeys.Comparer audit.
    /// </summary>
    public class MeshMiteredOffsetTests_ConvexC1CornersInternals
    {
        readonly ITestOutputHelper output;
        public MeshMiteredOffsetTests_ConvexC1CornersInternals(ITestOutputHelper output) { this.output = output; }

        static DMesh3 MakeBox(double sx, double sy, double sz) =>
            new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5))
            }.Generate().MakeDMesh();

        static DMesh3 MakeHollowBox(double outer = 2.0, double inner = 1.0)
        {
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(outer, outer, outer))
            }.Generate().MakeDMesh();
            DMesh3 cav = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(inner, inner, inner))
            }.Generate().MakeDMesh();
            cav.ReverseOrientation();
            var vmap = new Dictionary<int, int>();
            foreach (int vid in cav.VertexIndices())
                vmap[vid] = m.AppendVertex(cav.GetVertex(vid));
            foreach (int tid in cav.TriangleIndices()) {
                Index3i t = cav.GetTriangle(tid);
                m.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c]);
            }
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
                    double z = 0.25 * PortableMath.Sin(Math.PI * x) * PortableMath.Cos(Math.PI * y);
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

        static DMesh3 MakeLSheet()
        {
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0)), a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(1, 1, 0)), a3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int b2 = m.AppendVertex(new Vector3d(0, 1, 1)), b3 = m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(a0, a1, a2); m.AppendTriangle(a0, a2, a3);
            m.AppendTriangle(a0, a3, b2); m.AppendTriangle(a0, b2, b3);
            return m;
        }

        static double Ulp(double x)
        {
            double a = Math.Abs(x);
            if (a == 0.0) return double.Epsilon;
            return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(a) + 1) - a;
        }

        static double MaxCoord(DMesh3 m)
        {
            double maxC = 0.0;
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                maxC = Math.Max(maxC, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
            }
            return maxC;
        }

        static double OneSidedDiffVol(DMesh3 a, DMesh3 b, bool safeRounding, string label)
        {
            var diff = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Difference) {
                SafeRounding = safeRounding,
                AllowOpenMeshes = false
            };
            Assert.True(diff.Compute(), $"{label}: ExactMeshBoolean Difference failed: {diff.Status} {diff.Error}");
            if (diff.Result == null || diff.Result.TriangleCount == 0)
                return 0.0;
            return Math.Abs(MeshMeasurements.VolumeArea(diff.Result, diff.Result.TriangleIndices(), diff.Result.GetVertex).x);
        }

        static (double v1, double v2) SymmetricDiffVolumes(DMesh3 c1, DMesh3 leg, bool safeRounding, string label)
        {
            double v1 = OneSidedDiffVol(c1, leg, safeRounding, label + " (C1\\Leg)");
            double v2 = OneSidedDiffVol(leg, c1, safeRounding, label + " (Leg\\C1)");
            return (v1, v2);
        }

        void MeasureC1Unrounded(string name, DMesh3 input, MeshMiteredOffset.OffsetModes mode, double d, double ml,
            int expectedMinC1, int expectedExactC1 = -1)
        {
            // Empirical regression bound in units of ulp(M) * area (not a derived clip-error bound: C1 clips with
            // clipEps = max(1e-11, 1e-13 * B) and snaps unpooled outer vertices in double precision; measured max: 0.812).
            const double ExactSymDiffKBound = 8.0;

            var legRaw = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = false,
                SimplifyFlatRegions = false,
                ConvexC1CornersEnabled = false
            };
            var c1Raw = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = false,
                SimplifyFlatRegions = false,
                ConvexC1CornersEnabled = true
            };
            Assert.True(legRaw.Compute() && legRaw.Status == MeshMiteredOffset.OffsetStatus.Success, $"{name} legRaw: {legRaw.Error}");
            Assert.True(c1Raw.Compute() && c1Raw.Status == MeshMiteredOffset.OffsetStatus.Success, $"{name} c1Raw: {c1Raw.Error}");
            Assert.False(c1Raw.UsedConvexInset, $"{name}: should test general arrangement");

            Assert.True(c1Raw.ConvexC1CornerCount >= expectedMinC1,
                $"{name} raw: expected >= {expectedMinC1} C1 corners, got {c1Raw.ConvexC1CornerCount}");
            if (expectedExactC1 >= 0)
                Assert.Equal(expectedExactC1, c1Raw.ConvexC1CornerCount);
            Assert.Equal(0, c1Raw.ConvexC1FallbackCount);

            double M = Math.Max(1.0, MaxCoord(legRaw.Result));
            double ulpM = Ulp(M);
            double area = MeshMeasurements.VolumeArea(legRaw.Result, legRaw.Result.TriangleIndices(), legRaw.Result.GetVertex).y;
            var (exactV1, exactV2) = SymmetricDiffVolumes(c1Raw.Result, legRaw.Result, safeRounding: false, label: name + " unrounded");
            double exactSym = exactV1 + exactV2;
            double kVol = exactSym / (ulpM * area);
            Assert.True(kVol <= ExactSymDiffKBound,
                $"{name}: unrounded SymDiff {exactSym:E3} exceeded {ExactSymDiffKBound}*ulp*area (kVol={kVol:F3})");

            output.WriteLine($"{name} (raw): c1={c1Raw.ConvexC1CornerCount} fb={c1Raw.ConvexC1FallbackCount} "
                + $"pcs {legRaw.BooleanPatches}->{c1Raw.BooleanPatches} rawT={legRaw.Result.TriangleCount}->{c1Raw.Result.TriangleCount} | "
                + $"unrounded kVol={kVol:F3} (ulp={ulpM:E2} area={area:F3})");
        }

        void MeasureC1Default(string name, DMesh3 input, MeshMiteredOffset.OffsetModes mode, double d, double ml,
            bool isConvex, int expectedMinC1, int expectedExactC1 = -1)
        {
            const double DefaultFilmRatioBound = 1e-9; // measured max defSym/area: 2.412e-11 (<< RoundingMaxDisplacement)

            var legDef = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true,
                ConvexC1CornersEnabled = false
            };
            var c1Def = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true,
                ConvexC1CornersEnabled = true
            };
            Assert.True(legDef.Compute() && legDef.Status == MeshMiteredOffset.OffsetStatus.Success, $"{name} legDef: {legDef.Error}");
            Assert.True(c1Def.Compute() && c1Def.Status == MeshMiteredOffset.OffsetStatus.Success, $"{name} c1Def: {c1Def.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(c1Def.Result, checkSelfIntersections: true));
            Assert.True(c1Def.Result.IsClosed(), $"{name} not closed");

            Assert.True(c1Def.ConvexC1CornerCount >= expectedMinC1,
                $"{name}: expected >= {expectedMinC1} C1 corners, got {c1Def.ConvexC1CornerCount}");
            if (expectedExactC1 >= 0)
                Assert.Equal(expectedExactC1, c1Def.ConvexC1CornerCount);
            Assert.Equal(0, c1Def.ConvexC1FallbackCount);

            var cont = MiteredOffsetOracle.CheckSampledContainment(
                input, c1Def.Result, mode, d, ml, isConvexInput: isConvex, volumeSamples: 800);
            Assert.True(cont.Passed, $"{name}: oracle failed: {cont.FailureSummary}");

            if (isConvex && (mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.Inward) && ml >= 10.0) {
                var cref = MiteredOffsetOracle.CheckConvexReference(input, c1Def.Result, mode, d);
                Assert.True(cref.Passed, $"{name}: convexRef failed: {cref.FailureSummary}");
            }

            var (defV1, defV2) = SymmetricDiffVolumes(c1Def.Result, legDef.Result, safeRounding: true, label: name + " default");
            double defSym = defV1 + defV2;
            double defArea = MeshMeasurements.VolumeArea(legDef.Result, legDef.Result.TriangleIndices(), legDef.Result.GetVertex).y;
            Assert.True(defSym <= DefaultFilmRatioBound * defArea,
                $"{name}: default SafeRounding film {defSym / defArea:E3} exceeded {DefaultFilmRatioBound:E1}");

            output.WriteLine($"{name} (def): c1={c1Def.ConvexC1CornerCount} fb={c1Def.ConvexC1FallbackCount} "
                + $"pcs {legDef.BooleanPatches}->{c1Def.BooleanPatches} | default sym/area={defSym / defArea:E3}");
        }

        void MeasureC1Case(string name, DMesh3 input, MeshMiteredOffset.OffsetModes mode, double d, double ml,
            bool isConvex, int expectedMinC1, int expectedExactC1 = -1)
        {
            MeasureC1Unrounded(name, input, mode, d, ml, expectedMinC1, expectedExactC1);
            MeasureC1Default(name, input, mode, d, ml, isConvex, expectedMinC1, expectedExactC1);
        }

        [Fact]
        public void FastCorpus_ExactUnroundedSymDiffAndCounts_MatchContract()
        {
            MeasureC1Case("Box_Out", MakeBox(1.2, 0.9, 1.5), MeshMiteredOffset.OffsetModes.Outward, 0.1, 4.0,
                isConvex: true, expectedMinC1: 8, expectedExactC1: 8);

            MeasureC1Case("Wedge_Out", QuadBooleanScenarioShapes.Shape("wedge"), MeshMiteredOffset.OffsetModes.Outward, 0.05, 1.5,
                isConvex: true, expectedMinC1: 6, expectedExactC1: 8);

            DMesh3 cyl16 = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            MeasureC1Case("Cyl16_Out", cyl16, MeshMiteredOffset.OffsetModes.Outward, 0.08, 1.5,
                isConvex: true, expectedMinC1: 32, expectedExactC1: 32);

            MeasureC1Case("HollowBox_In", MakeHollowBox(2.0, 1.0), MeshMiteredOffset.OffsetModes.Inward, 0.25, 4.0,
                isConvex: false, expectedMinC1: 8, expectedExactC1: 8);

            DMesh3 star = MeshMiteredOffsetSmallDistanceTests.Star(5, 0.6, 3, 6);
            MeasureC1Case("Star_Out", star, MeshMiteredOffset.OffsetModes.Outward, 0.01 * star.CachedBounds.DiagonalLength, 4.0,
                isConvex: false, expectedMinC1: 10, expectedExactC1: 10);
        }

        [Fact]
        public void CubeSphere4_UnroundedExactSymDiff_MatchesEmpiricalBound()
        {
            MeasureC1Unrounded("CubeSphere4_Out", MakeCubeSphere(4), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0,
                expectedMinC1: 25, expectedExactC1: 25);
        }

        [Fact]
        public void CubeSphere4_DefaultSafeRounding_FilmAndOracle_MatchContract()
        {
            MeasureC1Default("CubeSphere4_Out", MakeCubeSphere(4), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0,
                isConvex: true, expectedMinC1: 25, expectedExactC1: 25);
        }

        [Fact]
        public void WaveSheet4x4_DS_UnroundedExactSymDiff_MatchesEmpiricalBound()
        {
            MeasureC1Unrounded("WaveSheet4x4_DS", MakeOpenWaveSheet(4, 4), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0,
                expectedMinC1: 2, expectedExactC1: 2);
        }

        [Fact]
        public void WaveSheet4x4_DS_DefaultSafeRounding_PassesOracleAndMatchesBound()
        {
            MeasureC1Default("WaveSheet4x4_DS", MakeOpenWaveSheet(4, 4), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0,
                isConvex: false, expectedMinC1: 2, expectedExactC1: 2);
        }

        // Tagged Nightly because unrounded SymDiff booleans on ~460k-piece meshes run >10 s total.
        [Fact, Trait("Category", "Nightly")]
        public void NightlyCorpus_CubeSphere16AndN2114_UnroundedSymDiffAndC1Counts()
        {
            MeasureC1Case("CubeSphere16_Out", MakeCubeSphere(16), MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0,
                isConvex: true, expectedMinC1: 636, expectedExactC1: 636);

            DMesh3 n101 = MiteredOffsetProvenance.BuildSeededSolid(1030101, out double d101);
            MeasureC1Case("N2114_1030101_Out", n101, MeshMiteredOffset.OffsetModes.Outward, d101, 1.5,
                isConvex: false, expectedMinC1: 516, expectedExactC1: 516);

            DMesh3 n113 = MiteredOffsetProvenance.BuildSeededSolid(1030113, out double d113);
            MeasureC1Case("N2114_1030113_Out", n113, MeshMiteredOffset.OffsetModes.Outward, d113, 1.5,
                isConvex: false, expectedMinC1: 424, expectedExactC1: 424);
        }

        static DMesh3 MakeSaddleSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * (x * x - y * y);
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

        [Fact]
        public void NonC1Paths_ZeroC1Corners_BitIdenticalToLegacy()
        {
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 cyl16 = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            DMesh3 wedge = QuadBooleanScenarioShapes.Shape("wedge");
            DMesh3 star = MeshMiteredOffsetSmallDistanceTests.Star(5, 0.6, 3, 6);
            DMesh3 lSheet = MakeLSheet();
            DMesh3 cs8 = MakeCubeSphere(8);
            DMesh3 saddle = MakeSaddleSheet(4, 4);

            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)[] {
                ("Box_In", box, MeshMiteredOffset.OffsetModes.Inward, 0.1, 4.0),
                ("Cyl16_In", cyl16, MeshMiteredOffset.OffsetModes.Inward, 0.06, 1.5),
                ("Wedge_In", wedge, MeshMiteredOffset.OffsetModes.Inward, 0.04, 1.5),
                ("Star_In", star, MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0),
                ("LSheet_DS", lSheet, MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 4.0),
                ("CubeSphere8_DS", cs8, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, 4.0),
                ("Saddle4x4_DS", saddle, MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0),
            };

            foreach (var c in cases) {
                var off = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh),
                    Mode = c.mode,
                    Distance = c.d,
                    MiterLimit = c.ml,
                    ConvexC1CornersEnabled = false
                };
                var on = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh),
                    Mode = c.mode,
                    Distance = c.d,
                    MiterLimit = c.ml,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(off.Compute() && off.Status == MeshMiteredOffset.OffsetStatus.Success, $"{c.name} off: {off.Error}");
                Assert.True(on.Compute() && on.Status == MeshMiteredOffset.OffsetStatus.Success, $"{c.name} on: {on.Error}");
                output.WriteLine($"{c.name}: c1={on.ConvexC1CornerCount} fb={on.ConvexC1FallbackCount} tris={on.Result.TriangleCount} diff={Invariance.Difference(off.Result, on.Result)}");
                Assert.Equal(0, on.ConvexC1CornerCount);
                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            }
        }

        [Fact]
        public void Reuse_C1AndFallbackCountersResetCleanlyBetweenRuns()
        {
            var op = new MeshMiteredOffset {
                Mesh = MakeBox(1.2, 0.9, 1.5),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(8, op.ConvexC1CornerCount);
            Assert.Equal(0, op.ConvexC1FallbackCount);
            DMesh3 boxFirst = new DMesh3(op.Result);

            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(0, op.ConvexC1CornerCount);
            Assert.Equal(0, op.ConvexC1FallbackCount);

            op.Mode = MeshMiteredOffset.OffsetModes.Outward;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(8, op.ConvexC1CornerCount);
            Assert.Equal("", Invariance.Difference(boxFirst, op.Result));
        }

        [Fact]
        public void ConvexCornersFile_EveryLongKeyedSetHasAComparer()
        {
            string dir = AppContext.BaseDirectory;
            string root = null;
            while (!string.IsNullOrEmpty(dir)) {
                if (File.Exists(Path.Combine(dir, "geometry3Sharp_netstandard.csproj"))) {
                    root = dir;
                    break;
                }
                dir = Path.GetDirectoryName(dir);
            }
            Assert.NotNull(root);
            string path = Path.Combine(root, "mesh_ops", "MeshMiteredOffset.ConvexCorners.cs");
            Assert.True(File.Exists(path));
            string text = File.ReadAllText(path);

            var missing = new List<string>();
            int total = 0;
            foreach (Match m in Regex.Matches(text, @"new\s+(?:HashSet|Dictionary)<long(?=[,>])")) {
                int i = text.IndexOf('<', m.Index);
                int depth = 0;
                while (i < text.Length) {
                    if (text[i] == '<') depth++;
                    else if (text[i] == '>' && --depth == 0) { i++; break; }
                    i++;
                }
                while (i < text.Length && char.IsWhiteSpace(text[i])) i++;
                if (i >= text.Length) continue;
                if (text[i] == '{') {
                    total++;
                    missing.Add(text.Substring(m.Index, i - m.Index + 1));
                    continue;
                }
                if (text[i] != '(') continue;
                int argStart = i + 1;
                int pDepth = 1;
                i = argStart;
                while (i < text.Length && pDepth > 0) {
                    if (text[i] == '(') pDepth++;
                    else if (text[i] == ')') pDepth--;
                    i++;
                }
                string args = text.Substring(argStart, i - argStart - 1);
                total++;
                if (!args.Contains("PairKeys.Comparer") && !args.Contains("EdgeKeyComparer.Instance"))
                    missing.Add(text.Substring(m.Index, i - m.Index));
            }
            Assert.True(total >= 1, "expected at least 1 long-keyed collection in MeshMiteredOffset.ConvexCorners.cs, found " + total);
            Assert.True(missing.Count == 0, "default-hashed long collections in MeshMiteredOffset.ConvexCorners.cs: " + string.Join("; ", missing));
        }

        [Fact]
        public void HybridBoxSphere_DoubleSided_ActiveBisectorCaps_ZeroC1AndBitIdenticalToLegacy()
        {
            DMesh3 box = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.95, 0.0, 0.0), new Vector3d(0.25, 0.25, 0.25))
            }.Generate().MakeDMesh();
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var unionOp = new ExactMeshBoolean(sphere, box, ExactMeshBoolean.Operations.Union);
            Assert.True(unionOp.Compute() && unionOp.Status == ExactMeshBoolean.BooleanStatus.Success, unionOp.Error);

            var off = new MeshMiteredOffset {
                Mesh = new DMesh3(unionOp.Result),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                ConvexC1CornersEnabled = false
            };
            var on = new MeshMiteredOffset {
                Mesh = new DMesh3(unionOp.Result),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                ConvexC1CornersEnabled = true
            };
            Assert.True(off.Compute() && off.Status == MeshMiteredOffset.OffsetStatus.Success, off.Error);
            Assert.True(on.Compute() && on.Status == MeshMiteredOffset.OffsetStatus.Success, on.Error);

            Assert.True(on.BisectorCapVertexCount > 0, "expected active bisector caps on HybridBoxSphere");
            Assert.Equal(0, on.ConvexC1CornerCount);
            Assert.Equal(0, on.ConvexC1FallbackCount);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void AsymmetricEndpointClippedHipRoof_FallsBackCleanlyAndPassesOracle()
        {
            // Steep side slopes + shallow end hips force W(e) ridge endpoint clipping (wasEndpointClipped == true),
            // exercising the fail-closed C1 fallback guard and verifying ConvexC1FallbackCount > 0 + clean oracle pass.
            var hip = new DMesh3();
            int a = hip.AppendVertex(new Vector3d(-2.0, -0.35, 0.0));
            int b = hip.AppendVertex(new Vector3d(2.0, -0.35, 0.0));
            int c = hip.AppendVertex(new Vector3d(2.0, 0.35, 0.0));
            int d = hip.AppendVertex(new Vector3d(-2.0, 0.35, 0.0));
            int e = hip.AppendVertex(new Vector3d(-0.5, 0.0, 1.0));
            int f = hip.AppendVertex(new Vector3d(0.5, 0.0, 1.0));
            hip.AppendTriangle(a, d, c);
            hip.AppendTriangle(a, c, b);
            hip.AppendTriangle(a, b, f);
            hip.AppendTriangle(a, f, e);
            hip.AppendTriangle(c, d, e);
            hip.AppendTriangle(c, e, f);
            hip.AppendTriangle(d, a, e);
            hip.AppendTriangle(b, c, f);

            foreach (double ml in new[] { 6.0, 10.0 }) {
                double dOff = 0.05;
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(hip),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = dOff,
                    MiterLimit = ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"ml={ml}: {op.Error}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
                Assert.True(op.Result.IsClosed(), $"ml={ml}: not closed");
                Assert.True(op.ConvexC1FallbackCount > 0, $"ml={ml}: expected endpoint-clipped C1 fallback > 0");
                Assert.True(op.ConvexC1CornerCount > 0, $"ml={ml}: expected remaining base corners to take C1");

                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    hip, op.Result, MeshMiteredOffset.OffsetModes.Outward, dOff, ml, isConvexInput: true, volumeSamples: 600);
                Assert.True(cont.Passed, $"ml={ml}: {cont.FailureSummary}");

                if (ml >= 10.0) {
                    var cref = MiteredOffsetOracle.CheckConvexReference(hip, op.Result, MeshMiteredOffset.OffsetModes.Outward, dOff);
                    Assert.True(cref.Passed, $"ml={ml} convexRef: {cref.FailureSummary}");
                }
            }
        }

        static DMesh3 MakeDentBox(double eps)
        {
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(-0.5, -0.5, -0.5));
            int b1 = m.AppendVertex(new Vector3d(0.5, -0.5, -0.5));
            int b2 = m.AppendVertex(new Vector3d(0.5, 0.5, -0.5));
            int b3 = m.AppendVertex(new Vector3d(-0.5, 0.5, -0.5));
            int t0 = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.5));
            int t1 = m.AppendVertex(new Vector3d(0.5, -0.5, 0.5));
            int t2 = m.AppendVertex(new Vector3d(0.5, 0.5, 0.5));
            int t3 = m.AppendVertex(new Vector3d(-0.5, 0.5, 0.5));
            int tc = m.AppendVertex(new Vector3d(0.0, 0.0, 0.5 - eps));

            // Bottom z = -0.5
            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(b0, b3, b2);
            // 4 side walls
            m.AppendTriangle(b0, b1, t1);
            m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2);
            m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b3, t3);
            m.AppendTriangle(b2, t3, t2);
            m.AppendTriangle(b3, b0, t0);
            m.AppendTriangle(b3, t0, t3);
            // Top z = +0.5 fan around dented/bumped center (0, 0, 0.5 - eps)
            m.AppendTriangle(tc, t0, t1);
            m.AppendTriangle(tc, t1, t2);
            m.AppendTriangle(tc, t2, t3);
            m.AppendTriangle(tc, t3, t0);
            return m;
        }

        [Fact]
        public void DentBox_InwardDentInsideCoplanarPatch_SkipsTopCornersAndMatchesLegacy()
        {
            // F1 regression test (kills N1/N2 even with G1 patch-planarity check active):
            // - At eps = 1e-6, G1 skips the non-planar top patch directly.
            // - At eps = 2e-15 (< 64 * ulp(0.5) ~ 7.1e-15), G1 allows the top patch, so Stage 2a's intra-patch
            //   Orient3d check must catch the 4 reflex diagonals and keep C1 only at the 4 bottom corners.
            const double d = 0.3;
            const double ml = 4.0;
            foreach (double eps in new[] { 1e-6, 2e-15 }) {
                DMesh3 dentBox = MakeDentBox(eps);
                var legRaw = new MeshMiteredOffset {
                    Mesh = new DMesh3(dentBox),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = false
                };
                var c1Raw = new MeshMiteredOffset {
                    Mesh = new DMesh3(dentBox),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(legRaw.Compute() && legRaw.Status == MeshMiteredOffset.OffsetStatus.Success, legRaw.Error);
                Assert.True(c1Raw.Compute() && c1Raw.Status == MeshMiteredOffset.OffsetStatus.Success, c1Raw.Error);
                Assert.Equal(4, c1Raw.ConvexC1CornerCount);
                Assert.Equal(0, c1Raw.ConvexC1FallbackCount);

                var (v1, v2) = SymmetricDiffVolumes(c1Raw.Result, legRaw.Result, safeRounding: false, label: $"DentBox_InwardDent eps={eps:E1} unrounded");
                Assert.Equal(0.0, v1 + v2);

                var c1Def = new MeshMiteredOffset {
                    Mesh = new DMesh3(dentBox),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(c1Def.Compute() && c1Def.Status == MeshMiteredOffset.OffsetStatus.Success, c1Def.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c1Def.Result, checkSelfIntersections: true));
                Assert.True(c1Def.Result.IsClosed());
                Assert.Equal(4, c1Def.ConvexC1CornerCount);
                Assert.Equal(0, c1Def.ConvexC1FallbackCount);

                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    dentBox, c1Def.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 600);
                Assert.True(cont.Passed, cont.FailureSummary);
            }
        }

        [Fact]
        public void DentBox_OutwardBumpInsideCoplanarPatch_SkipsNonPlanarTopViaG1()
        {
            // With G1, eps = -1e-6 exceeds 64 * ulp(0.5), so the top patch is excluded before Stage 3 (0 fallbacks).
            DMesh3 bumpBox = MakeDentBox(-1e-6);
            const double d = 0.3;
            const double ml = 4.0;

            var legRaw = new MeshMiteredOffset {
                Mesh = new DMesh3(bumpBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = false,
                SimplifyFlatRegions = false,
                ConvexC1CornersEnabled = false
            };
            var c1Raw = new MeshMiteredOffset {
                Mesh = new DMesh3(bumpBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = false,
                SimplifyFlatRegions = false,
                ConvexC1CornersEnabled = true
            };
            Assert.True(legRaw.Compute() && legRaw.Status == MeshMiteredOffset.OffsetStatus.Success, legRaw.Error);
            Assert.True(c1Raw.Compute() && c1Raw.Status == MeshMiteredOffset.OffsetStatus.Success, c1Raw.Error);
            Assert.Equal(4, c1Raw.ConvexC1CornerCount);
            Assert.Equal(0, c1Raw.ConvexC1FallbackCount);

            var (v1, v2) = SymmetricDiffVolumes(c1Raw.Result, legRaw.Result, safeRounding: false, label: "DentBox_OutwardBump unrounded");
            double M = Math.Max(1.0, MaxCoord(legRaw.Result));
            double area = MeshMeasurements.VolumeArea(legRaw.Result, legRaw.Result.TriangleIndices(), legRaw.Result.GetVertex).y;
            Assert.True(v1 + v2 <= 8.0 * Ulp(M) * area, $"DentBox bump SymDiff exceeded bound: {v1 + v2:E3}");

            var c1Def = new MeshMiteredOffset {
                Mesh = new DMesh3(bumpBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(c1Def.Compute() && c1Def.Status == MeshMiteredOffset.OffsetStatus.Success, c1Def.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(c1Def.Result, checkSelfIntersections: true));
            Assert.True(c1Def.Result.IsClosed());
            Assert.Equal(4, c1Def.ConvexC1CornerCount);
            Assert.Equal(0, c1Def.ConvexC1FallbackCount);

            var cont = MiteredOffsetOracle.CheckSampledContainment(
                bumpBox, c1Def.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 600);
            Assert.True(cont.Passed, cont.FailureSummary);
        }

        [Fact]
        public void MicroFlatEdgeProtrusion_WithinPatchPlanarityTol_FallsBackOnFlatProtrusionGuard()
        {
            // Kills M12 (loosening the 1e-6 internal-flat protrusion guard to 1e-2):
            // two symmetric interior vertices lifted by +6e-15 (within G1 64*ulp(0.5) ~ 7.1e-15) keep the canonical
            // normal (0,0,1) and pass Stage 2a, while sitting 2e-9 in XY from corners t0/t2 so the internal flat edge
            // has z-component ~2.12e-6 (> 1e-6, < 1e-2) and triggers the internalFlatDirs protrusion fallback at t0 & t2.
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(-0.5, -0.5, -0.5));
            int b1 = m.AppendVertex(new Vector3d(0.5, -0.5, -0.5));
            int b2 = m.AppendVertex(new Vector3d(0.5, 0.5, -0.5));
            int b3 = m.AppendVertex(new Vector3d(-0.5, 0.5, -0.5));
            int t0 = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.5));
            int t1 = m.AppendVertex(new Vector3d(0.5, -0.5, 0.5));
            int t2 = m.AppendVertex(new Vector3d(0.5, 0.5, 0.5));
            int t3 = m.AppendVertex(new Vector3d(-0.5, 0.5, 0.5));
            int w0 = m.AppendVertex(new Vector3d(-0.5 + 2e-9, -0.5 + 2e-9, 0.5 + 6e-15));
            int w2 = m.AppendVertex(new Vector3d(0.5 - 2e-9, 0.5 - 2e-9, 0.5 + 6e-15));

            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(b0, b3, b2);
            m.AppendTriangle(b0, b1, t1);
            m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2);
            m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b3, t3);
            m.AppendTriangle(b2, t3, t2);
            m.AppendTriangle(b3, b0, t0);
            m.AppendTriangle(b3, t0, t3);

            m.AppendTriangle(t0, t1, w0);
            m.AppendTriangle(t3, t0, w0);
            m.AppendTriangle(t1, t2, w2);
            m.AppendTriangle(t2, t3, w2);
            m.AppendTriangle(t1, w2, w0);
            m.AppendTriangle(t3, w0, w2);

            const double d = 2e-4;
            const double ml = 4.0;
            var op = new MeshMiteredOffset {
                Mesh = m,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = false,
                SimplifyFlatRegions = false
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(6, op.ConvexC1CornerCount);
            Assert.Equal(2, op.ConvexC1FallbackCount);
        }

        [Fact]
        public void BowtieTets_Outward_SkipsBowtieApexAndPinsSixBaseC1Corners()
        {
            // Kills M5 (removing umbrellas.Count == 1 gate in c1VertEligible):
            // two outward tetrahedra sharing only apex (0,0,0) have 2 umbrellas at the apex and 6 Tier-1 base corners.
            var bowtie = new DMesh3();
            int v0 = bowtie.AppendVertex(Vector3d.Zero);
            int a1 = bowtie.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = bowtie.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int a3 = bowtie.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            bowtie.AppendTriangle(v0, a2, a1);
            bowtie.AppendTriangle(v0, a3, a2);
            bowtie.AppendTriangle(v0, a1, a3);
            bowtie.AppendTriangle(a1, a2, a3);

            int b1 = bowtie.AppendVertex(new Vector3d(-1.0, 0.0, 0.0));
            int b2 = bowtie.AppendVertex(new Vector3d(0.0, -1.0, 0.0));
            int b3 = bowtie.AppendVertex(new Vector3d(0.0, 0.0, -1.0));
            bowtie.AppendTriangle(v0, b1, b2);
            bowtie.AppendTriangle(v0, b2, b3);
            bowtie.AppendTriangle(v0, b3, b1);
            bowtie.AppendTriangle(b1, b3, b2);

            const double d = 0.05;
            const double ml = 4.0;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(bowtie),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(op.Result.IsClosed());
            Assert.Equal(6, op.ConvexC1CornerCount);
            Assert.Equal(0, op.ConvexC1FallbackCount);

            var cont = MiteredOffsetOracle.CheckSampledContainment(
                bowtie, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 600);
            Assert.True(cont.Passed, cont.FailureSummary);
        }

        [Fact]
        public void DoubleSidedRazorFoldInteriorVertex_ZeroC1Fallbacks()
        {
            // Kills M7 (removing vertNegHasReflex marking on exact 180-degree razor folds when doPos && doNeg):
            // interior vertex v=(0,0,0) has 1 exact 180-deg razor fold along (v,p0) and 4 strictly -n-convex edges,
            // so omitting the razor-fold reflex flag sends v's -n corner into C1 only to fail cap matching (FallbackCount == 1).
            var sheet = new DMesh3();
            int v = sheet.AppendVertex(Vector3d.Zero);
            int p0 = sheet.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int p1 = sheet.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int p2 = sheet.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            int p2b = sheet.AppendVertex(new Vector3d(1.0, 0.0, -1.0));
            int p3 = sheet.AppendVertex(new Vector3d(0.5, 1.0, 0.0));
            sheet.AppendTriangle(v, p0, p1);
            sheet.AppendTriangle(v, p1, p2);
            sheet.AppendTriangle(v, p2, p2b);
            sheet.AppendTriangle(v, p2b, p3);
            sheet.AppendTriangle(v, p3, p0);

            const double d = 0.05;
            const double ml = 4.0;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(sheet),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(op.Result.IsClosed());
            Assert.Equal(0, op.ConvexC1CornerCount);
            Assert.Equal(0, op.ConvexC1FallbackCount);
        }

        [Fact]
        public void SelfOverlapReentry_ResetsC1CountersToSinglePass()
        {
            // Kills M15 (omitting ConvexC1CornerCount/FallbackCount reset at entry to compute_in_work_frame):
            // overlapping boxes trigger resolve_self_overlapping_work_mesh and re-enter compute_in_work_frame;
            // final C1 counts must reflect only the resolved single unioned box (8, 0), not 16 + 8.
            DMesh3 a = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1), 2);
            var overlap = new DMesh3(a);
            MeshEditor.Append(overlap, b);

            var opOv = new MeshMiteredOffset {
                Mesh = overlap,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(opOv.Compute() && opOv.Status == MeshMiteredOffset.OffsetStatus.Success, opOv.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opOv.Result, checkSelfIntersections: true));
            Assert.True(opOv.Result.IsClosed());
            Assert.True(opOv.OutwardDirectPreCheckExit);
            Assert.Equal(8, opOv.ConvexC1CornerCount);
            Assert.Equal(0, opOv.ConvexC1FallbackCount);

            DMesh3 singleBox = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(1.5, 1.0, 1.0), 2);
            var opSingle = new MeshMiteredOffset {
                Mesh = singleBox,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(opSingle.Compute() && opSingle.Status == MeshMiteredOffset.OffsetStatus.Success, opSingle.Error);
            Assert.Equal(opSingle.ConvexC1CornerCount, opOv.ConvexC1CornerCount);
            Assert.Equal(opSingle.ConvexC1FallbackCount, opOv.ConvexC1FallbackCount);
        }

        [Fact]
        public void C1CellGeometryGuard_RejectsInvertedFaceAndSubThresholdVolume()
        {
            // Unit coverage for Step 8 defence-in-depth guard (M8: Orient3d >= 0 check, M13: vol6 > 1e-12 * d^3 check).
            var coords = new List<Vector3d> {
                Vector3d.Zero,
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(0.0, 0.0, 1.0)
            };
            var validTris = new List<(int a, int b, int c, byte kind)> {
                (0, 2, 1, 0),
                (0, 3, 2, 0),
                (0, 1, 3, 0),
                (1, 2, 3, 0)
            };
            Assert.True(MeshMiteredOffset.is_valid_c1_cell_geometry(coords, validTris, 1.0));

            // M8: flip winding of first triangle so mid sits on non-negative Orient3d side.
            var invertedTris = new List<(int a, int b, int c, byte kind)>(validTris);
            invertedTris[0] = (0, 1, 2, 0);
            Assert.False(MeshMiteredOffset.is_valid_c1_cell_geometry(coords, invertedTris, 1.0));

            // M13: shrink all vertices by 1e-5 so vol6 = 1e-15 <= 1e-12 * d^3 while Orient3d remains strictly negative.
            var tinyCoords = new List<Vector3d>(coords.Count);
            for (int i = 0; i < coords.Count; ++i)
                tinyCoords.Add(1e-5 * coords[i]);
            Assert.False(MeshMiteredOffset.is_valid_c1_cell_geometry(tinyCoords, validTris, 1.0));

            // N5: 5-vertex closed mesh whose vertex centroid mid = (0,0,0) lies exactly on face (v0, v2, v1) at z = 0
            // (ExactPredicates.Orient3d == 0), while all other 5 faces have Orient3d < 0 and vol6 = 88 > 1e-12 * d^3.
            var coplanarMidCoords = new List<Vector3d> {
                new Vector3d(-2.0, 1.0, 0.0),
                new Vector3d(2.0, 1.0, 0.0),
                new Vector3d(0.0, 4.0, 0.0),
                new Vector3d(0.0, -4.0, 2.0),
                new Vector3d(0.0, -2.0, -2.0)
            };
            var coplanarMidTris = new List<(int a, int b, int c, byte kind)> {
                (0, 2, 1, 0),
                (2, 3, 1, 0),
                (0, 3, 2, 0),
                (0, 1, 4, 0),
                (1, 3, 4, 0),
                (3, 0, 4, 0)
            };
            Assert.False(MeshMiteredOffset.is_valid_c1_cell_geometry(coplanarMidCoords, coplanarMidTris, 1.0));
        }

        static DMesh3 MakeCornerLiftBox(double eps)
        {
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(-0.5, -0.5, -0.5));
            int b1 = m.AppendVertex(new Vector3d(0.5, -0.5, -0.5));
            int b2 = m.AppendVertex(new Vector3d(0.5, 0.5, -0.5));
            int b3 = m.AppendVertex(new Vector3d(-0.5, 0.5, -0.5));
            int t0 = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.5));
            int t1 = m.AppendVertex(new Vector3d(0.5, -0.5, 0.5 + eps));
            int t2 = m.AppendVertex(new Vector3d(0.5, 0.5, 0.5));
            int t3 = m.AppendVertex(new Vector3d(-0.5, 0.5, 0.5));
            int tc = m.AppendVertex(new Vector3d(0.0, 0.0, 0.5));

            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(b0, b3, b2);
            m.AppendTriangle(b0, b1, t1);
            m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2);
            m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b3, t3);
            m.AppendTriangle(b2, t3, t2);
            m.AppendTriangle(b3, b0, t0);
            m.AppendTriangle(b3, t0, t3);
            m.AppendTriangle(tc, t0, t1);
            m.AppendTriangle(tc, t1, t2);
            m.AppendTriangle(tc, t2, t3);
            m.AppendTriangle(tc, t3, t0);
            return m;
        }

        [Fact]
        public void CornerLift_NearCoplanarNonPlanarPatch_SkipsTopCornersAndMatchesBound()
        {
            // Kills G1 and M3 (loosening C1PatchPlanarityUlps to 1e6 or 1e8 ulp): 4-fan top box with corner
            // t1 = (0.5,-0.5,0.5) raised by eps merges all 4 top faces into one patch while keeping Orient3d == 0
            // on tc-t1. Without G1 (or at 1e8 ulp), eps = +-3e-9 gives k ~ 9.6 > 8 and +-4e-8 gives k ~ 127..129 > 8;
            // +-1e-12 (~9000 ulp) pins the 64*ulp(M) margin and kills loosening to 1e6 ulp.
            const double d = 0.3;
            const double ml = 4.0;
            var failures = new List<string>();
            foreach (double eps in new[] { 1e-12, -1e-12, 3e-9, -3e-9, 4e-8, -4e-8 }) {
                DMesh3 box = MakeCornerLiftBox(eps);
                var legRaw = new MeshMiteredOffset {
                    Mesh = new DMesh3(box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = false
                };
                var c1Raw = new MeshMiteredOffset {
                    Mesh = new DMesh3(box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(legRaw.Compute() && legRaw.Status == MeshMiteredOffset.OffsetStatus.Success, legRaw.Error);
                Assert.True(c1Raw.Compute() && c1Raw.Status == MeshMiteredOffset.OffsetStatus.Success, c1Raw.Error);

                var (v1, v2) = SymmetricDiffVolumes(c1Raw.Result, legRaw.Result, safeRounding: false, label: $"CornerLift eps={eps:E1}");
                double M = Math.Max(1.0, MaxCoord(legRaw.Result));
                double area = MeshMeasurements.VolumeArea(legRaw.Result, legRaw.Result.TriangleIndices(), legRaw.Result.GetVertex).y;
                double k = (v1 + v2) / (Ulp(M) * area);
                if (!(k <= 8.0))
                    failures.Add($"CornerLift eps={eps:E1}: SymDiff k={k:F2} > 8 (C1={c1Raw.ConvexC1CornerCount})");
                if (c1Raw.ConvexC1CornerCount != 4 || c1Raw.ConvexC1FallbackCount != 0)
                    failures.Add($"CornerLift eps={eps:E1}: C1={c1Raw.ConvexC1CornerCount}, Fallback={c1Raw.ConvexC1FallbackCount}");

                var c1Def = new MeshMiteredOffset {
                    Mesh = new DMesh3(box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(c1Def.Compute() && c1Def.Status == MeshMiteredOffset.OffsetStatus.Success, c1Def.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c1Def.Result, checkSelfIntersections: true));
                Assert.True(c1Def.Result.IsClosed());
                if (c1Def.ConvexC1CornerCount != 4)
                    failures.Add($"CornerLift eps={eps:E1}: def C1={c1Def.ConvexC1CornerCount} != 4");

                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    box, c1Def.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 600);
                Assert.True(cont.Passed, cont.FailureSummary);
            }
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        static Matrix3d DeterministicRotation(int seed)
        {
            var rng = new Random(seed);
            double u1 = rng.NextDouble();
            double u2 = 2.0 * Math.PI * rng.NextDouble();
            double u3 = 2.0 * Math.PI * rng.NextDouble();
            double sq1 = Math.Sqrt(Math.Max(0.0, 1.0 - u1));
            double sq2 = Math.Sqrt(u1);
            var q = new Quaterniond(sq1 * Math.Sin(u2), sq1 * Math.Cos(u2), sq2 * Math.Sin(u3), sq2 * Math.Cos(u3));
            q.Normalize();
            return q.ToRotationMatrix();
        }

        [Fact]
        public void Float32RotatedSubdividedBox_SkipsBentPatches_WhileDoubleKeepsC1()
        {
            // Kills G1 on float32-quantized rotated subdivided boxes (seeds 1 and 3): float32 quantization bends
            // multi-triangle coplanar patches well past 64*ulp(M), so G1 must skip them to keep k <= 8 while
            // unquantized double-precision rotated boxes remain planar within 64*ulp(M) and keep legitimate C1 corners
            // (exact Stage 2a Orient3d still filters corners whose rotated quad diagonal folds inward by 1 ulp).
            const double d = 0.1;
            const double ml = 4.0;
            DMesh3 unitSubdiv = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 3);
            var failures = new List<string>();

            foreach (int seed in new[] { 1, 3 }) {
                Matrix3d rot = DeterministicRotation(seed);
                var dblBox = new DMesh3(unitSubdiv);
                var f32Box = new DMesh3(unitSubdiv);
                foreach (int vid in dblBox.VertexIndices()) {
                    Vector3d p = rot * dblBox.GetVertex(vid);
                    dblBox.SetVertex(vid, p);
                    f32Box.SetVertex(vid, new Vector3d((double)(float)p.x, (double)(float)p.y, (double)(float)p.z));
                }

                // Double precision: G1 excludes zero patches, keeping C1 corners within k <= 8.
                var dblLeg = new MeshMiteredOffset {
                    Mesh = new DMesh3(dblBox),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = false
                };
                var dblC1 = new MeshMiteredOffset {
                    Mesh = new DMesh3(dblBox),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(dblLeg.Compute() && dblLeg.Status == MeshMiteredOffset.OffsetStatus.Success, dblLeg.Error);
                Assert.True(dblC1.Compute() && dblC1.Status == MeshMiteredOffset.OffsetStatus.Success, dblC1.Error);
                int expectedDblC1 = seed == 1 ? 7 : 3;
                Assert.Equal(expectedDblC1, dblC1.ConvexC1CornerCount);
                Assert.Equal(0, dblC1.ConvexC1FallbackCount);

                var (dv1, dv2) = SymmetricDiffVolumes(dblC1.Result, dblLeg.Result, safeRounding: false, label: $"RotBox dbl seed={seed}");
                double dM = Math.Max(1.0, MaxCoord(dblLeg.Result));
                double dArea = MeshMeasurements.VolumeArea(dblLeg.Result, dblLeg.Result.TriangleIndices(), dblLeg.Result.GetVertex).y;
                double dk = (dv1 + dv2) / (Ulp(dM) * dArea);
                Assert.True(dk <= 8.0, $"RotBox dbl seed={seed}: SymDiff k={dk:F2} > 8");

                // Float32 quantized: skips bent patches so C1 == 0, k <= 8, and oracle passes cleanly.
                var f32Leg = new MeshMiteredOffset {
                    Mesh = new DMesh3(f32Box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = false
                };
                var f32C1 = new MeshMiteredOffset {
                    Mesh = new DMesh3(f32Box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(f32Leg.Compute() && f32Leg.Status == MeshMiteredOffset.OffsetStatus.Success, f32Leg.Error);
                Assert.True(f32C1.Compute() && f32C1.Status == MeshMiteredOffset.OffsetStatus.Success, f32C1.Error);

                var (fv1, fv2) = SymmetricDiffVolumes(f32C1.Result, f32Leg.Result, safeRounding: false, label: $"RotBox f32 seed={seed}");
                double fM = Math.Max(1.0, MaxCoord(f32Leg.Result));
                double fArea = MeshMeasurements.VolumeArea(f32Leg.Result, f32Leg.Result.TriangleIndices(), f32Leg.Result.GetVertex).y;
                double fk = (fv1 + fv2) / (Ulp(fM) * fArea);
                if (!(fk <= 8.0))
                    failures.Add($"RotBox f32 seed={seed}: SymDiff k={fk:F2} > 8 (C1={f32C1.ConvexC1CornerCount})");
                if (f32C1.ConvexC1CornerCount != 0)
                    failures.Add($"RotBox f32 seed={seed}: C1={f32C1.ConvexC1CornerCount} != 0");

                var f32Def = new MeshMiteredOffset {
                    Mesh = new DMesh3(f32Box),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(f32Def.Compute() && f32Def.Status == MeshMiteredOffset.OffsetStatus.Success, f32Def.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(f32Def.Result, checkSelfIntersections: true));
                Assert.True(f32Def.Result.IsClosed());
                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    f32Box, f32Def.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 600);
                Assert.True(cont.Passed, cont.FailureSummary);
            }
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        static DMesh3 MakeHollowDentBox(double eps)
        {
            DMesh3 m = MakeBox(2.0, 2.0, 2.0);
            DMesh3 inner = MakeDentBox(eps);
            var map = new int[inner.MaxVertexID];
            foreach (int vid in inner.VertexIndices())
                map[vid] = m.AppendVertex(inner.GetVertex(vid));
            foreach (int tid in inner.TriangleIndices()) {
                Index3i t = inner.GetTriangle(tid);
                m.AppendTriangle(map[t.a], map[t.c], map[t.b]);
            }
            return m;
        }

        [Fact]
        public void ReversedDentBoxCavity_Inward_SkipsCavityTopCornersAndMatchesLegacy()
        {
            // Kills N2b and N3 (doNeg half of Stage 2a intra-patch Orient3d check):
            // 2x2x2 outer box with a reversed DentBox cavity at Inward d=0.1.
            // At eps = 2e-15 (< 64*ulp ~ 7.1e-15), G1 allows the cavity top patch, so Stage 2a (< 0)
            // must flag vertNegHasReflex at all 4 cavity top corners and emit C1 only at the 4 cavity bottom corners.
            const double d = 0.1;
            const double ml = 4.0;
            foreach (double eps in new[] { 1e-6, 2e-15 }) {
                DMesh3 hollow = MakeHollowDentBox(eps);
                var legRaw = new MeshMiteredOffset {
                    Mesh = new DMesh3(hollow),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = false
                };
                var c1Raw = new MeshMiteredOffset {
                    Mesh = new DMesh3(hollow),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = false,
                    SimplifyFlatRegions = false,
                    ConvexC1CornersEnabled = true
                };
                Assert.True(legRaw.Compute() && legRaw.Status == MeshMiteredOffset.OffsetStatus.Success, legRaw.Error);
                Assert.True(c1Raw.Compute() && c1Raw.Status == MeshMiteredOffset.OffsetStatus.Success, c1Raw.Error);
                Assert.Equal(4, c1Raw.ConvexC1CornerCount);
                Assert.Equal(0, c1Raw.ConvexC1FallbackCount);

                var (v1, v2) = SymmetricDiffVolumes(c1Raw.Result, legRaw.Result, safeRounding: false, label: $"HollowDentBox eps={eps:E1}");
                Assert.Equal(0.0, v1 + v2);

                var c1Def = new MeshMiteredOffset {
                    Mesh = new DMesh3(hollow),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(c1Def.Compute() && c1Def.Status == MeshMiteredOffset.OffsetStatus.Success, c1Def.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c1Def.Result, checkSelfIntersections: true));
                Assert.True(c1Def.Result.IsClosed());
                Assert.Equal(4, c1Def.ConvexC1CornerCount);
                Assert.Equal(0, c1Def.ConvexC1FallbackCount);

                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    hollow, c1Def.Result, MeshMiteredOffset.OffsetModes.Inward, d, ml, isConvexInput: false, volumeSamples: 600);
                Assert.True(cont.Passed, cont.FailureSummary);
            }
        }

        [Fact]
        public void MidRunCancellation_ViaOutwardPreCheckHook_CancelsDeterministically()
        {
            using (var cts = new CancellationTokenSource()) {
                var op = new MeshMiteredOffset {
                    Mesh = MakeBox(1.2, 0.9, 1.5),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.1,
                    MiterLimit = 4.0,
                    Cancellation = cts.Token,
                    OutwardPreCheckHook = _ => cts.Cancel()
                };
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
                Assert.Equal(8, op.ConvexC1CornerCount);
            }
        }
    }
}
