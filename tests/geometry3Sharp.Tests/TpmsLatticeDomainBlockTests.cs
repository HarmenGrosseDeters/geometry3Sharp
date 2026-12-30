using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Verifies that the three-level 1-Lipschitz coarse block filter for closed DomainMesh queries
    /// (#4639) produces bit-identical results across options, thread counts, and Similarity.All(),
    /// and actually skips domain/winding queries.
    /// </summary>
    [Collection("TpmsStaticHooks")]
    public class TpmsLatticeDomainBlockTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            return new TrivialBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeAnnulusZ(double innerR, double outerR, double z0, double z1, int slices, int zRings = 1)
        {
            var m = new DMesh3();
            int[,] bo = new int[zRings + 1, slices];
            int[,] bi = new int[zRings + 1, slices];
            for (int iz = 0; iz <= zRings; ++iz) {
                double z = z0 + (z1 - z0) * iz / zRings;
                for (int i = 0; i < slices; ++i) {
                    double a = 2.0 * Math.PI * i / slices;
                    double ca = Math.Cos(a), sa = Math.Sin(a);
                    bo[iz, i] = m.AppendVertex(new Vector3d(outerR * ca, outerR * sa, z));
                    bi[iz, i] = m.AppendVertex(new Vector3d(innerR * ca, innerR * sa, z));
                }
            }
            for (int iz = 0; iz < zRings; ++iz) {
                for (int i = 0; i < slices; ++i) {
                    int j = (i + 1) % slices;
                    m.AppendTriangle(bo[iz, i], bo[iz, j], bo[iz + 1, j]);
                    m.AppendTriangle(bo[iz, i], bo[iz + 1, j], bo[iz + 1, i]);
                    m.AppendTriangle(bi[iz, j], bi[iz, i], bi[iz + 1, i]);
                    m.AppendTriangle(bi[iz, j], bi[iz + 1, i], bi[iz + 1, j]);
                }
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bo[0, j], bo[0, i], bi[0, i]);
                m.AppendTriangle(bo[0, j], bi[0, i], bi[0, j]);
                m.AppendTriangle(bo[zRings, i], bo[zRings, j], bi[zRings, j]);
                m.AppendTriangle(bo[zRings, i], bi[zRings, j], bi[zRings, i]);
            }
            return m;
        }

        static DMesh3 MakeSphere(double r, int edgeVerts)
        {
            return new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
        }

        static DMesh3 MakeTwoBoxes()
        {
            DMesh3 m = MakeBox(-25, -12, -12, -5, 12, 12);
            DMesh3 b = MakeBox(5, -12, -12, 25, 12, 12);
            var editor = new MeshEditor(m);
            editor.AppendMesh(b);
            return m;
        }

        static DMesh3 TransformMesh(DMesh3 src, Similarity s)
        {
            var dst = new DMesh3(src, false, false, false, false);
            foreach (int vid in dst.VertexIndices())
                dst.SetVertex(vid, s.Apply(dst.GetVertex(vid)));
            return dst;
        }

        static string Hash(DMesh3 mesh, Func<Vector3d, Vector3d> map = null)
        {
            if (mesh == null) return "NULL";
            var bytes = new List<byte>(mesh.VertexCount * 28 + mesh.TriangleCount * 12);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = map != null ? map(mesh.GetVertex(vid)) : mesh.GetVertex(vid);
                bytes.AddRange(BitConverter.GetBytes(vid));
                for (int k = 0; k < 3; ++k) bytes.AddRange(BitConverter.GetBytes(v[k]));
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                bytes.AddRange(BitConverter.GetBytes(t.a));
                bytes.AddRange(BitConverter.GetBytes(t.b));
                bytes.AddRange(BitConverter.GetBytes(t.c));
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(bytes.ToArray())).Replace("-", "");
        }

        static long Bits(double d) => BitConverter.DoubleToInt64Bits(d);

        static TpmsLattice MakeCase(string name)
        {
            switch (name) {
                case "box":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 18.0, WallThickness = 2.0, Divisions = 10,
                        DomainMesh = MakeBox(0, 0, 0, 42, 42, 45),
                        VerifySelfIntersections = false
                    };
                case "tube_long":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 18.0, WallThickness = 2.0, Divisions = 10,
                        DomainMesh = MakeAnnulusZ(28, 40, 0, 54, 24, 1),
                        VerifySelfIntersections = false
                    };
                case "thin_tube":
                    return new TpmsLattice {
                        Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet,
                        CellSize = 16.0, WallThickness = 1.6, Divisions = 12,
                        DomainMesh = MakeAnnulusZ(36, 40, 0, 36, 24, 1),
                        VerifySelfIntersections = false
                    };
                case "sphere":
                    return new TpmsLattice {
                        Type = TpmsType.SchwarzD, Style = TpmsStyle.SkeletalLow,
                        CellSize = 18.0, VolumeFraction = 0.35, Divisions = 10,
                        DomainMesh = MakeSphere(32.0, 6),
                        VerifySelfIntersections = false
                    };
                case "two_bodies":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 14.0, WallThickness = 1.8, Divisions = 10,
                        DomainMesh = MakeTwoBoxes(),
                        VerifySelfIntersections = false
                    };
                case "two_level":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 18.0, WallThickness = 0.8, Divisions = 10,
                        TwoLevelSheet = true,
                        DomainMesh = MakeAnnulusZ(22, 34, 0, 40, 24, 1),
                        VerifySelfIntersections = false
                    };
                case "fraction_at":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 18.0, Divisions = 10,
                        VolumeFractionAt = p => 0.25 + 0.15 * Math.Max(0.0, Math.Min(1.0, p.z / 40.0)),
                        DomainMesh = MakeAnnulusZ(22, 34, 0, 40, 24, 1),
                        VerifySelfIntersections = false
                    };
                case "hybrid":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, SecondType = TpmsType.IWP,
                        Blend = TpmsLattice.SigmoidBlend(2, 20.0, 8.0),
                        Style = TpmsStyle.Sheet, CellSize = 18.0, VolumeFraction = 0.35, Divisions = 10,
                        DomainMesh = MakeAnnulusZ(22, 34, 0, 40, 24, 1),
                        VerifySelfIntersections = false
                    };
                case "graded":
                    return new TpmsLattice {
                        Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                        CellSize = 18.0, VolumeFraction = 0.35, Divisions = 10,
                        Grade = TpmsLattice.LinearGrade(2, 0, 18.0, 40.0, 32.0, 42.0),
                        DomainMesh = MakeAnnulusZ(22, 34, 0, 40, 24, 1),
                        VerifySelfIntersections = false
                    };
                default:
                    throw new ArgumentException(name);
            }
        }

        [Theory]
        [InlineData("box")]
        [InlineData("tube_long")]
        [InlineData("thin_tube")]
        [InlineData("sphere")]
        [InlineData("two_bodies")]
        [InlineData("two_level")]
        [InlineData("fraction_at")]
        [InlineData("hybrid")]
        [InlineData("graded")]
        public void DomainBlocks_MatchDirectPathBitForBit(string name)
        {
            TpmsLattice fast = MakeCase(name);
            fast.ParallelCompute = false;
            fast.Compute();

            TpmsLattice direct = MakeCase(name);
            direct.ParallelCompute = false;
            TpmsLattice.DisableDomainBlocks = true;
            try { direct.Compute(); } finally { TpmsLattice.DisableDomainBlocks = false; }

            Assert.Equal(TpmsStatus.Ok, fast.Status);
            Assert.Equal(direct.Status, fast.Status);
            Assert.Equal(direct.Message, fast.Message);
            Assert.Equal(direct.GridShiftsUsed, fast.GridShiftsUsed);
            Assert.Equal(Bits(direct.RealizedVolumeFraction), Bits(fast.RealizedVolumeFraction));
            Assert.Equal(Bits(direct.MeanWallThickness), Bits(fast.MeanWallThickness));
            Assert.Equal(Hash(direct.Mesh), Hash(fast.Mesh));
            Assert.NotNull(fast.Mesh);
            Assert.True(fast.Mesh.TriangleCount > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReasons(fast.Mesh));
        }

        [Fact]
        public void DomainBlocks_DiscontinuousVolumeFraction_MatchesDirectPathBitForBit()
        {
            // Kills mutant M6 (gIs1Lipschitz = true): VolumeFractionAt jumps across x = 17.3, so g is not 1-Lipschitz.
            TpmsLattice MakeDiscontinuous() => new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalHigh,
                CellSize = 18.0, Divisions = 8,
                VolumeFractionAt = p => p.x < 17.3 ? 0.1 : 0.95,
                DomainMesh = MakeBox(0, 0, 0, 40, 40, 40),
                VerifySelfIntersections = false,
                ParallelCompute = false
            };

            TpmsLattice fast = MakeDiscontinuous();
            fast.Compute();

            TpmsLattice direct = MakeDiscontinuous();
            TpmsLattice.DisableDomainBlocks = true;
            try { direct.Compute(); } finally { TpmsLattice.DisableDomainBlocks = false; }

            Assert.Equal(TpmsStatus.Ok, fast.Status);
            Assert.Equal(direct.Status, fast.Status);
            Assert.Equal(direct.Message, fast.Message);
            Assert.Equal(Hash(direct.Mesh), Hash(fast.Mesh));
            Assert.Equal(Bits(direct.RealizedVolumeFraction), Bits(fast.RealizedVolumeFraction));
        }

        [Theory]
        [InlineData("tube_long")]
        [InlineData("two_level")]
        public void DomainBlocks_ParallelMatchesSerialBitForBit(string name)
        {
            TpmsLattice ser = MakeCase(name);
            ser.ParallelCompute = false;
            ser.Compute();

            TpmsLattice par = MakeCase(name);
            par.ParallelCompute = true;
            par.Compute();

            Assert.Equal(TpmsStatus.Ok, ser.Status);
            Assert.Equal(ser.Status, par.Status);
            Assert.Equal(Hash(ser.Mesh), Hash(par.Mesh));
            Assert.Equal(Bits(ser.RealizedVolumeFraction), Bits(par.RealizedVolumeFraction));
        }

        [Fact]
        public void DomainBlocks_SkipAndSignOnlyCallsFireOnTubeLong()
        {
            // Fails on master (no block filter) or if skipping is disabled.
            TpmsLattice.CountTableLookups = true;
            TpmsLattice lat = MakeCase("tube_long");
            lat.ParallelCompute = false;
            try { lat.Compute(); } finally { TpmsLattice.CountTableLookups = false; }

            Assert.Equal(TpmsStatus.Ok, lat.Status);
            long skipped = lat.DomainSkippedCalls;
            long signOnly = lat.DomainSignOnlyCalls;
            long direct = lat.DomainDirectCalls;
            Assert.True(skipped > 0, $"expected skipped > 0, got skipped={skipped} signOnly={signOnly} direct={direct}");
            Assert.True(signOnly > 0, $"expected signOnly > 0, got skipped={skipped} signOnly={signOnly} direct={direct}");
            Assert.True(skipped + signOnly > direct, $"expected majority avoided FWN, got skipped={skipped} signOnly={signOnly} direct={direct}");
        }

        [Fact]
        public void DomainBlocks_ExactNodeValues_OnPositiveIsoValueAndHighOffset()
        {
            // Directly tests DomainBlockCache with a synthetic positive isoValue (with DomainMesh, TpmsLattice uses isoValue = 0 today; Enclosure requires a box domain).
            DMesh3 tube = MakeAnnulusZ(20, 32, 0, 36, 24, 1);
            AxisAlignedBox3d box = tube.GetBounds();
            var tree = new DMeshAABBTree3(tube, true);
            tree.FastWindingNumber(box.Center);
            double h = 1.5;
            double iso = 1.15 * h;
            int n = 40;
            var min = new Vector3d(box.Min.x - 2 * h, box.Min.y - 2 * h, box.Min.z - 2 * h);
            var cache = new TpmsLattice.DomainBlockCache(tree, box, min, h, n, n, n);
            double skipPad = 2.0 * h + Math.Abs(iso) + h / 256.0 + cache.UlpPad;

            double DirectDist(Vector3d p)
            {
                if (!box.Contains(p)) {
                    int tid0 = tree.FindNearestTriangle(p, out double d20);
                    return tid0 >= 0 ? Math.Sqrt(d20) : double.MaxValue;
                }
                int tid = tree.FindNearestTriangle(p, out double d2);
                double dist = tid >= 0 ? Math.Sqrt(d2) : double.MaxValue;
                return tree.FastWindingNumber(p) > 0.5 ? -dist : dist;
            }

            for (int k = 0; k < n; k += 2)
                for (int j = 0; j < n; j += 2)
                    for (int i = 0; i < n; i += 2) {
                        var p = new Vector3d(min.x + h * i, min.y + h * j, min.z + h * k);
                        double dExact = DirectDist(p);
                        double g = 0.25 * Math.Sin(0.2 * p.x) * Math.Cos(0.2 * p.y);
                        double fExact = MathUtil.MaxExact(g, dExact);
                        double fCached = cache.EvalMaxWithG(ref p, g, true, skipPad);
                        if (Math.Abs(dExact - iso) < 1.8 * h) {
                            Assert.Equal(Bits(fExact), Bits(fCached));
                        } else {
                            Assert.Equal(fExact > iso, fCached > iso);
                        }
                    }
        }

        static readonly Lazy<string> SimRefHash = new Lazy<string>(() => {
            DMesh3 baseDom = MakeAnnulusZ(22, 34, 0, 40, 24, 1);
            var refLat = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = 18.0, WallThickness = 2.0, Divisions = 8,
                DomainMesh = baseDom, VerifySelfIntersections = false, ParallelCompute = false
            };
            refLat.Compute();
            Assert.Equal(TpmsStatus.Ok, refLat.Status);
            return Hash(refLat.Mesh);
        });

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DomainBlocks_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 dom = TransformMesh(MakeAnnulusZ(22, 34, 0, 40, 24, 1), s);
            TpmsLattice fast = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = s.ApplyLength(18.0), WallThickness = s.ApplyLength(2.0), Divisions = 8,
                Origin = s.Translation, Rotation = s.Rotation,
                DomainMesh = dom, VerifySelfIntersections = false, ParallelCompute = false
            };
            fast.Compute();

            TpmsLattice direct = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet,
                CellSize = s.ApplyLength(18.0), WallThickness = s.ApplyLength(2.0), Divisions = 8,
                Origin = s.Translation, Rotation = s.Rotation,
                DomainMesh = dom, VerifySelfIntersections = false, ParallelCompute = false
            };
            TpmsLattice.DisableDomainBlocks = true;
            try { direct.Compute(); } finally { TpmsLattice.DisableDomainBlocks = false; }

            Assert.Equal(TpmsStatus.Ok, fast.Status);
            Assert.True(direct.Status == fast.Status, s.Name);
            Assert.True(Hash(direct.Mesh) == Hash(fast.Mesh), s.Name + " fast vs direct");
            if (s.IsExact) {
                Assert.Equal(SimRefHash.Value, Hash(fast.Mesh, s.Inverse));
            }
        }
    }
}
