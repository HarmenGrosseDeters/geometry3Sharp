using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, ordinary-input bit-identity, Similarity.All(), parallel determinism, reuse,
    /// and mutant-killing tests for R31 (MarchingCubesPro extreme field scales and overflow-safe find_iso).
    /// </summary>
    public class MarchingCubesProExtremeScaleTests
    {
        sealed class SafeSphereField : ImplicitFunction3d
        {
            public Vector3d Center;
            public double Radius;
            public double ValueScale = 1.0;

            public double Value(ref Vector3d p)
            {
                Vector3d d = p - Center;
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                double dist = m == 0.0
                    ? 0.0
                    : m * Math.Sqrt((d.x / m) * (d.x / m) + (d.y / m) * (d.y / m) + (d.z / m) * (d.z / m));
                double sdf = dist - Radius;
                return ValueScale == 1.0 ? sdf : sdf * ValueScale;
            }
        }

        sealed class SentinelAndInfField : ImplicitFunction3d
        {
            public double PositiveValue;
            public double NegativeValue;
            public double Radius = 1.0;

            public double Value(ref Vector3d p)
            {
                double r2 = p.LengthSquared;
                return r2 < Radius * Radius ? NegativeValue : PositiveValue;
            }
        }

        static ulong MeshBitHash(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            Action<ulong> mix = x => { unchecked { h ^= x; h *= 1099511628211UL; } };
            mix((ulong)m.VertexCount);
            mix((ulong)m.TriangleCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                mix((ulong)v);
                mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                mix((ulong)t);
                mix((ulong)tv.a);
                mix((ulong)tv.b);
                mix((ulong)tv.c);
            }
            return h;
        }

        static void AssertValidClosedSphere(DMesh3 m, Vector3d center, double radius, double relTol = 0.05)
        {
            Assert.NotNull(m);
            Assert.True(m.VertexCount > 0, "expected non-empty mesh");
            Assert.True(m.TriangleCount > 0, "expected triangles");
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z),
                    $"non-finite vertex {v}: {p}");
                Vector3d d = p - center;
                double mx = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                double r = mx == 0.0
                    ? 0.0
                    : mx * Math.Sqrt((d.x / mx) * (d.x / mx) + (d.y / mx) * (d.y / mx) + (d.z / mx) * (d.z / mx));
                double relErr = Math.Abs(r - radius) / radius;
                Assert.True(relErr <= relTol, $"vertex {v} relative radius error {relErr} > {relTol}");
            }
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly), "mesh failed CheckValidity");
            Assert.True(m.IsClosed(), "expected closed manifold sphere mesh");
        }

        static MarchingCubesPro MakeSphereMC(double scale, MarchingCubesPro.RootfindingModes mode,
                                             bool parallel = false, double cubeFrac = 0.25,
                                             Vector3d? center = null, double valueScale = 1.0)
        {
            Vector3d c = center ?? Vector3d.Zero;
            var iso = new SafeSphereField { Center = c, Radius = scale, ValueScale = valueScale };
            double r = scale * 1.2;
            var box = new AxisAlignedBox3d(c - new Vector3d(r, r, r), c + new Vector3d(r, r, r));
            return new MarchingCubesPro {
                Implicit = iso,
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = scale * cubeFrac,
                ParallelCompute = parallel,
                RootMode = mode,
            };
        }

        public static IEnumerable<object[]> ExtremeScaleCases()
        {
            double[] scales = { 1e-160, 1e-46, 1e40, 1e160, 1e300 };
            var modes = new[] {
                MarchingCubesPro.RootfindingModes.SingleLerp,
                MarchingCubesPro.RootfindingModes.LerpSteps,
                MarchingCubesPro.RootfindingModes.Bisection,
                MarchingCubesPro.RootfindingModes.LinearEdges,
            };
            foreach (var mode in modes)
                foreach (double s in scales)
                    yield return new object[] { mode, s };
        }

        // Regression for R31 (fails on master for SingleLerp/LerpSteps at 1e40/1e160/1e300 -> NaN vertices,
        // and for SingleLerp/LerpSteps/Bisection at 1e-46/1e-160 -> empty mesh V=0).
        [Theory]
        [MemberData(nameof(ExtremeScaleCases))]
        public void ExtremeScales_AllRootModes_ProduceFiniteClosedManifoldSphere(
            MarchingCubesPro.RootfindingModes mode, double scale)
        {
            var mc = MakeSphereMC(scale, mode, parallel: false);
            mc.Generate();
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, scale);
            Assert.Equal(312, mc.Mesh.VertexCount);
            Assert.Equal(620, mc.Mesh.TriangleCount);
        }

        // Exercises find_iso overflow paths directly:
        // 1. Field values ~ +-1e308 where fb - fa overflows double (all 4 modes).
        // 2. Coordinates centered at (9e307, 9e307, 9e307) where a + b overflows double in safe_mid (Bisection, SingleLerp, LerpSteps).
        // 3. Sentinel collision: exact float.MaxValue returned by field (must not re-enter or corrupt cache).
        // 4. Caller-supplied +-Infinity field values: SingleLerp/LerpSteps stay finite; LinearEdges throws ArgumentException.
        [Fact]
        public void FindIso_OverflowGuards_SentinelCollision_AndInfiniteField()
        {
            // 1. Field values where fb - fa overflows double (+1.0e308 - (-1.2e308) = +Inf): every mode stays finite and closed
            // (kills M6 and M7: without 0.25-scaled mu, SingleLerp/LerpSteps produce 0/wrong mu and LinearEdges throws).
            var bigGapIso = new SentinelAndInfField { PositiveValue = 1.0e308, NegativeValue = -1.2e308 };
            foreach (var mode in new[] {
                MarchingCubesPro.RootfindingModes.SingleLerp,
                MarchingCubesPro.RootfindingModes.LerpSteps,
                MarchingCubesPro.RootfindingModes.Bisection,
                MarchingCubesPro.RootfindingModes.LinearEdges
            }) {
                var mc = new MarchingCubesPro {
                    Implicit = bigGapIso,
                    IsoValue = 0.0,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                    CubeSize = 0.25,
                    ParallelCompute = false,
                    RootMode = mode,
                };
                mc.Generate();
                AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1.0, relTol: 0.35);
                Assert.Equal(312, mc.Mesh.VertexCount);
                Assert.Equal(620, mc.Mesh.TriangleCount);
                foreach (int v in mc.Mesh.VertexIndices()) {
                    Vector3d p = mc.Mesh.GetVertex(v);
                    bool onCorner = Math.Abs((p.x + 1.2) / 0.25 - Math.Round((p.x + 1.2) / 0.25)) < 1e-9
                                 && Math.Abs((p.y + 1.2) / 0.25 - Math.Round((p.y + 1.2) / 0.25)) < 1e-9
                                 && Math.Abs((p.z + 1.2) / 0.25 - Math.Round((p.z + 1.2) / 0.25)) < 1e-9;
                    Assert.False(onCorner, $"mode {mode}: vertex {v} snapped to a grid corner ({p}) instead of scaled mu");
                }
            }

            // Symmetric +-1e308 endpoints in SingleLerp: scaled safe_mu gives exact mu = 0.5, so every vertex sits at an exact edge midpoint (kills M7).
            var symBigGapIso = new SentinelAndInfField { PositiveValue = 1e308, NegativeValue = -1e308 };
            var mcSymGap = new MarchingCubesPro {
                Implicit = symBigGapIso,
                IsoValue = 0.0,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcSymGap.Generate();
            AssertValidClosedSphere(mcSymGap.Mesh, Vector3d.Zero, 1.0, relTol: 0.35);
            foreach (int v in mcSymGap.Mesh.VertexIndices()) {
                Vector3d p = mcSymGap.Mesh.GetVertex(v);
                int intCoords = 0, halfCoords = 0;
                foreach (double g in new[] { (p.x + 1.2) / 0.25, (p.y + 1.2) / 0.25, (p.z + 1.2) / 0.25 }) {
                    if (Math.Abs(g - Math.Round(g)) < 1e-12) intCoords++;
                    else if (Math.Abs(g - (Math.Floor(g) + 0.5)) < 1e-12) halfCoords++;
                }
                Assert.True(intCoords == 2 && halfCoords == 1,
                    $"vertex {v} ({p}) is not at a grid edge midpoint for +-1e308 endpoints (intCoords={intCoords}, halfCoords={halfCoords})");
            }

            // 2. Coordinates near +9e307 (a + b overflows double in midpoint): Bisection, SingleLerp, LerpSteps stay finite & closed.
            Vector3d farCenter = new Vector3d(9e307, 9e307, 9e307);
            double farRadius = 1e307;
            foreach (var mode in new[] {
                MarchingCubesPro.RootfindingModes.SingleLerp,
                MarchingCubesPro.RootfindingModes.LerpSteps,
                MarchingCubesPro.RootfindingModes.Bisection,
            }) {
                var mc = MakeSphereMC(farRadius, mode, parallel: false, center: farCenter);
                mc.Generate();
                AssertValidClosedSphere(mc.Mesh, farCenter, farRadius);
            }

            // 3. Exact float.MaxValue returned by field (sentinel collision): spilled to double, finite closed mesh, cached once per corner.
            int evals = 0;
            var sentinelIso = new SentinelAndInfField { PositiveValue = float.MaxValue, NegativeValue = -1.0 * float.MaxValue };
            var countingIso = new CountingImplicit(sentinelIso, () => evals++);
            var mcSentinel = new MarchingCubesPro {
                Implicit = countingIso,
                IsoValue = 0.0,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcSentinel.Generate();
            int expectedCorners = (mcSentinel.CellDimensions.x + 1) * (mcSentinel.CellDimensions.y + 1) * (mcSentinel.CellDimensions.z + 1);
            Assert.Equal(expectedCorners, evals);
            AssertValidClosedSphere(mcSentinel.Mesh, Vector3d.Zero, 1.0, relTol: 0.35);

            // 4. Caller-supplied +-Infinity values: SingleLerp/LerpSteps produce finite vertices (no NaN); LinearEdges throws ArgumentException.
            var infIso = new SentinelAndInfField { PositiveValue = double.PositiveInfinity, NegativeValue = double.NegativeInfinity };
            foreach (var mode in new[] { MarchingCubesPro.RootfindingModes.SingleLerp, MarchingCubesPro.RootfindingModes.LerpSteps }) {
                var mcInf = new MarchingCubesPro {
                    Implicit = infIso,
                    IsoValue = 0.0,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                    CubeSize = 0.25,
                    ParallelCompute = false,
                    RootMode = mode,
                };
                mcInf.Generate();
                AssertValidClosedSphere(mcInf.Mesh, Vector3d.Zero, 1.0, relTol: 0.35);
            }
            var mcLinInf = new MarchingCubesPro {
                Implicit = infIso,
                IsoValue = 0.0,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.LinearEdges,
            };
            Assert.Throws<ArgumentException>(() => mcLinInf.Generate());

            // 5. Finite IsoValue = 1e308 with valp1 = -1e308, valp2 = 1e308: d1 = |IsoValue - valp1| overflows double,
            // yet tol must remain positive so the endpoint nudge fires (no vertex sits on an exact grid corner).
            var isoOverflowField = new SentinelAndInfField { PositiveValue = 1e308, NegativeValue = -1e308 };
            var mcIsoOverflow = new MarchingCubesPro {
                Implicit = isoOverflowField,
                IsoValue = 1e308,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2)),
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcIsoOverflow.Generate();
            AssertValidClosedSphere(mcIsoOverflow.Mesh, Vector3d.Zero, 1.0, relTol: 0.35);
            foreach (int v in mcIsoOverflow.Mesh.VertexIndices()) {
                Vector3d p = mcIsoOverflow.Mesh.GetVertex(v);
                // Grid corners sit at -1.2 + 0.25 * k; with endpoint nudge active, every crossing stays strictly interior to its edge.
                bool onCorner = Math.Abs((p.x + 1.2) / 0.25 - Math.Round((p.x + 1.2) / 0.25)) < 1e-9
                             && Math.Abs((p.y + 1.2) / 0.25 - Math.Round((p.y + 1.2) / 0.25)) < 1e-9
                             && Math.Abs((p.z + 1.2) / 0.25 - Math.Round((p.z + 1.2) / 0.25)) < 1e-9;
                Assert.False(onCorner, $"vertex {v} landed on a grid corner ({p}): endpoint nudge was disabled by tol overflow");
            }
        }

        // Nonzero subnormal float range (2^-145 ~ 2.24e-44, ~4 mantissa bits in float):
        // kills mutating (Math.Abs(fval) < FloatMinNormal) to (fval == 0.0f).
        [Fact]
        public void SubnormalFloatScale_SpillsToDouble_PreservesExactPrecision()
        {
            double s = Math.Pow(2, -145);
            var mcSub = MakeSphereMC(s, MarchingCubesPro.RootfindingModes.SingleLerp, parallel: false);
            mcSub.Generate();
            AssertValidClosedSphere(mcSub.Mesh, Vector3d.Zero, s, relTol: 0.02);

            var mcUnitDouble = MakeSphereMC(1.0, MarchingCubesPro.RootfindingModes.LinearEdges, parallel: false);
            mcUnitDouble.Generate();
            Assert.Equal(mcUnitDouble.Mesh.VertexCount, mcSub.Mesh.VertexCount);
            Assert.Equal(mcUnitDouble.Mesh.TriangleCount, mcSub.Mesh.TriangleCount);
            double maxVertexDiff = 0;
            foreach (int v in mcSub.Mesh.VertexIndices())
                maxVertexDiff = Math.Max(maxVertexDiff, (mcSub.Mesh.GetVertex(v) / s).Distance(mcUnitDouble.Mesh.GetVertex(v)));
            Assert.True(maxVertexDiff < 1e-12, $"subnormal float scale lost double precision: max scaled vertex diff {maxVertexDiff}");
        }

        sealed class CountingImplicit : ImplicitFunction3d
        {
            readonly ImplicitFunction3d inner;
            readonly Action onCall;
            public CountingImplicit(ImplicitFunction3d inner, Action onCall) { this.inner = inner; this.onCall = onCall; }
            public double Value(ref Vector3d p) { onCall(); return inner.Value(ref p); }
        }

        // Ordinary inputs stay 100% bit-identical to upstream DenseGrid3f (float-rounded corner values)
        // across the normal float range, including near the float range limits (2^-100 and 2^120).
        // Kills any mutant that unconditionally switches to double or raises FloatMinNormal (M14).
        [Theory]
        [InlineData(0)]
        [InlineData(-100)]
        [InlineData(120)]
        public void OrdinaryInputs_PreservesFloatGridBits_IdenticalToMaster(int valueScaleExp)
        {
            double valueScale = Math.Pow(2.0, valueScaleExp);
            // Asymmetric non-dyadic center so corner values have non-zero bits past float's 24-bit mantissa.
            var center = new Vector3d(0.137, -0.219, 0.073);
            var mcFloat = MakeSphereMC(1.0, MarchingCubesPro.RootfindingModes.SingleLerp, parallel: false, cubeFrac: 0.25, center: center, valueScale: valueScale);
            mcFloat.Generate();
            AssertValidClosedSphere(mcFloat.Mesh, center, 1.0);

            // Compare against an explicit float-cast oracle field (exact upstream DenseGrid3f semantics):
            // on SingleLerp with normal floats, casting Implicit.Value to float before MarchingCubesPro must produce the exact same bits!
            var floatOracle = new FloatRoundedImplicit(mcFloat.Implicit);
            var mcOracle = new MarchingCubesPro {
                Implicit = floatOracle,
                IsoValue = 0.0,
                Bounds = mcFloat.Bounds,
                CubeSize = mcFloat.CubeSize,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcOracle.Generate();
            Assert.Equal("", Invariance.Difference(mcOracle.Mesh, mcFloat.Mesh));
            Assert.Equal(MeshBitHash(mcOracle.Mesh), MeshBitHash(mcFloat.Mesh));

            // Confirm that full double corner values (LinearEdges) differ in the lower bits on this input,
            // proving the assertion above actually detects switching ordinary inputs from float to double!
            var mcDouble = MakeSphereMC(1.0, MarchingCubesPro.RootfindingModes.LinearEdges, parallel: false, cubeFrac: 0.25, center: center, valueScale: valueScale);
            mcDouble.Generate();
            Assert.NotEqual(MeshBitHash(mcDouble.Mesh), MeshBitHash(mcFloat.Mesh));
        }

        // Field returning NaN in a region away from the isosurface (N2; kills M3, dropping float.IsNaN(fval) from the spill check,
        // which would store float.NaN without a spill-map entry and throw KeyNotFoundException on shared corner reads).
        sealed class NaNAwaySphereField : ImplicitFunction3d
        {
            public double Radius = 0.5;
            public double NaNMinX = 0.7;

            public double Value(ref Vector3d p)
            {
                if (p.x > NaNMinX)
                    return double.NaN;
                return p.Length - Radius;
            }
        }

        [Fact]
        public void FieldReturningNaN_AwayFromSurface_NoExceptionAndParallelMatchesSerial()
        {
            var box = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2));
            var serial = new MarchingCubesPro {
                Implicit = new NaNAwaySphereField(),
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            serial.Generate();
            AssertValidClosedSphere(serial.Mesh, Vector3d.Zero, 0.5, relTol: 0.10);

            var parallel = new MarchingCubesPro {
                Implicit = new NaNAwaySphereField(),
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = 0.25,
                ParallelCompute = true,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            parallel.Generate();
            AssertValidClosedSphere(parallel.Mesh, Vector3d.Zero, 0.5, relTol: 0.10);
            Assert.Equal("", Invariance.Difference(serial.Mesh, parallel.Mesh));
            Assert.Equal(MeshBitHash(serial.Mesh), MeshBitHash(parallel.Mesh));
        }

        // One-sided infinite endpoints in SingleLerp (O1; kills M13 and M15):
        // (-Inf, +1.0) snaps every crossing to the finite outside endpoint (r >= 1.0);
        // (-1.0, +Inf) snaps every crossing to the finite inside endpoint (r < 1.0).
        [Fact]
        public void FindIso_OneSidedInfiniteEndpoints_SnapToFiniteEndpoint()
        {
            var box = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2));

            // Case 1: fa = -Inf, fb = +1.0 -> safe_mu returns 1.0 -> vertex at finite outside grid corner (r >= 1.0).
            var negInfIso = new SentinelAndInfField { NegativeValue = double.NegativeInfinity, PositiveValue = 1.0, Radius = 1.0 };
            var mcNegInf = new MarchingCubesPro {
                Implicit = negInfIso,
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcNegInf.Generate();
            Assert.True(mcNegInf.Mesh.VertexCount > 0 && mcNegInf.Mesh.TriangleCount > 0);
            Assert.True(mcNegInf.Mesh.IsClosed());
            foreach (int v in mcNegInf.Mesh.VertexIndices()) {
                Vector3d p = mcNegInf.Mesh.GetVertex(v);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z), $"non-finite vertex {v}: {p}");
                Assert.True(Math.Abs((p.x + 1.2) / 0.25 - Math.Round((p.x + 1.2) / 0.25)) < 1e-12
                         && Math.Abs((p.y + 1.2) / 0.25 - Math.Round((p.y + 1.2) / 0.25)) < 1e-12
                         && Math.Abs((p.z + 1.2) / 0.25 - Math.Round((p.z + 1.2) / 0.25)) < 1e-12,
                    $"(-Inf, +1) vertex {v} ({p}) did not snap to the finite endpoint");
                Assert.True(p.LengthSquared >= 1.0 - 1e-12, $"(-Inf, +1) vertex {v} ({p}) snapped to the infinite inside corner instead of finite outside");
            }

            // Case 2: fa = -1.0, fb = +Inf -> safe_mu returns 0.0 -> vertex at finite inside grid corner (r < 1.0).
            var posInfIso = new SentinelAndInfField { NegativeValue = -1.0, PositiveValue = double.PositiveInfinity, Radius = 1.0 };
            var mcPosInf = new MarchingCubesPro {
                Implicit = posInfIso,
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            mcPosInf.Generate();
            Assert.True(mcPosInf.Mesh.VertexCount > 0 && mcPosInf.Mesh.TriangleCount > 0);
            Assert.True(mcPosInf.Mesh.IsClosed());
            foreach (int v in mcPosInf.Mesh.VertexIndices()) {
                Vector3d p = mcPosInf.Mesh.GetVertex(v);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z), $"non-finite vertex {v}: {p}");
                Assert.True(Math.Abs((p.x + 1.2) / 0.25 - Math.Round((p.x + 1.2) / 0.25)) < 1e-12
                         && Math.Abs((p.y + 1.2) / 0.25 - Math.Round((p.y + 1.2) / 0.25)) < 1e-12
                         && Math.Abs((p.z + 1.2) / 0.25 - Math.Round((p.z + 1.2) / 0.25)) < 1e-12,
                    $"(-1, +Inf) vertex {v} ({p}) did not snap to the finite endpoint");
                Assert.True(p.LengthSquared < 1.0 + 1e-12, $"(-1, +Inf) vertex {v} ({p}) snapped to the infinite outside corner instead of finite inside");
            }
        }

        sealed class FloatRoundedImplicit : ImplicitFunction3d
        {
            readonly ImplicitFunction3d inner;
            public FloatRoundedImplicit(ImplicitFunction3d inner) { this.inner = inner; }
            public double Value(ref Vector3d p) => (float)inner.Value(ref p);
        }

        // Parallel determinism: ParallelCompute = true matches ParallelCompute = false bit-for-bit
        // at ordinary and extreme scales (both overflow and underflow spill paths) across all 4 modes.
        [Theory]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1.0)]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1e-160)]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1e-46)]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1e40)]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1e160)]
        [InlineData(MarchingCubesPro.RootfindingModes.SingleLerp, 1e300)]
        [InlineData(MarchingCubesPro.RootfindingModes.LerpSteps, 1e160)]
        [InlineData(MarchingCubesPro.RootfindingModes.Bisection, 1e-160)]
        [InlineData(MarchingCubesPro.RootfindingModes.LinearEdges, 1e300)]
        public void Determinism_ParallelMatchesSerialBitForBit_AtExtremeScales(
            MarchingCubesPro.RootfindingModes mode, double scale)
        {
            var serial = MakeSphereMC(scale, mode, parallel: false);
            serial.Generate();
            var parallel = MakeSphereMC(scale, mode, parallel: true);
            parallel.Generate();

            AssertValidClosedSphere(parallel.Mesh, Vector3d.Zero, scale);
            Assert.Equal("", Invariance.Difference(serial.Mesh, parallel.Mesh));
            Assert.Equal(MeshBitHash(serial.Mesh), MeshBitHash(parallel.Mesh));
        }

        // Reuse: Generate() and GenerateContinuation() on one instance across ordinary and spilled scales
        // (including multi-seed parallel GenerateContinuation, Generate()->GenerateContinuation() on same Bounds,
        // same-GridBounds reuse, and changed-GridBounds reuse) leave no stale spilled double entries or NaN sentinels.
        [Fact]
        public void Reuse_GenerateAndGenerateContinuation_AcrossSpilledAndOrdinaryScales()
        {
            // 1. Generate() reuse: 1e160 twice (bit-identical), then 1e-160.
            var mc = MakeSphereMC(1e160, MarchingCubesPro.RootfindingModes.SingleLerp, parallel: true);
            mc.Generate();
            ulong h1 = MeshBitHash(mc.Mesh);
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1e160);

            mc.Generate();
            Assert.Equal(h1, MeshBitHash(mc.Mesh));

            mc.Implicit = new SafeSphereField { Center = Vector3d.Zero, Radius = 1e-160 };
            mc.Bounds = new AxisAlignedBox3d(new Vector3d(-1.2e-160, -1.2e-160, -1.2e-160), new Vector3d(1.2e-160, 1.2e-160, 1.2e-160));
            mc.CubeSize = 0.25e-160;
            mc.Generate();
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1e-160);

            // 2. Single-instance Generate() -> multi-seed parallel GenerateContinuation() (same Bounds/CubeSize, hits ni != nx+2 reallocation),
            // then same-GridBounds reuse with ordinary scale (hits Clear branch), then changed GridBounds reuse.
            var box = new AxisAlignedBox3d(new Vector3d(-1.2, -1.2, -1.2), new Vector3d(1.2, 1.2, 1.2));
            var seeds = new[] {
                new Vector3d(1.0, 0.0, 0.0), new Vector3d(-1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0), new Vector3d(0.0, -1.0, 0.0),
                new Vector3d(0.0, 0.0, 1.0), new Vector3d(0.0, 0.0, -1.0),
            };
            mc.Implicit = new SafeSphereField { Center = Vector3d.Zero, Radius = 1.0, ValueScale = 1e160 };
            mc.Bounds = box;
            mc.CubeSize = 0.25;
            mc.ParallelCompute = true;
            mc.Generate();
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1.0);

            // Multi-seed parallel GenerateContinuation at spilled scale on the same instance:
            mc.GenerateContinuation(seeds);
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1.0);
            Assert.Equal(312, mc.Mesh.VertexCount);
            Assert.Equal(620, mc.Mesh.TriangleCount);

            // Reuse same GridBounds with ordinary scale -> must match fresh instance bit-for-bit (no stale NaN sentinel).
            mc.Implicit = new SafeSphereField { Center = Vector3d.Zero, Radius = 1.0, ValueScale = 1.0 };
            mc.ParallelCompute = false;
            mc.GenerateContinuation(seeds);

            var freshCont = new MarchingCubesPro {
                Implicit = new SafeSphereField { Center = Vector3d.Zero, Radius = 1.0, ValueScale = 1.0 },
                IsoValue = 0.0,
                Bounds = box,
                CubeSize = 0.25,
                ParallelCompute = false,
                RootMode = MarchingCubesPro.RootfindingModes.SingleLerp,
            };
            freshCont.GenerateContinuation(seeds);
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1.0);
            Assert.Equal("", Invariance.Difference(freshCont.Mesh, mc.Mesh));
            Assert.Equal(MeshBitHash(freshCont.Mesh), MeshBitHash(mc.Mesh));

            // Reuse with changed GridBounds at spilled underflow scale:
            mc.Implicit = new SafeSphereField { Center = Vector3d.Zero, Radius = 1.0, ValueScale = 1e-160 };
            mc.CubeSize = 0.19;
            mc.ParallelCompute = true;
            mc.GenerateContinuation(seeds);
            AssertValidClosedSphere(mc.Mesh, Vector3d.Zero, 1.0);
        }

        // Similarity.All() invariance across all 4 RootfindingModes:
        // 2^k exact scales map back bit-for-bit; rotated/UTM/scaled frames produce valid closed manifold spheres.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SimilarityAll_AllRootModes_ValidSphereAndPow2Bitwise(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector3d movedCenter = s.Apply(Vector3d.Zero);

            foreach (var mode in new[] {
                MarchingCubesPro.RootfindingModes.SingleLerp,
                MarchingCubesPro.RootfindingModes.LerpSteps,
                MarchingCubesPro.RootfindingModes.Bisection,
                MarchingCubesPro.RootfindingModes.LinearEdges,
            }) {
                var refMc = MakeSphereMC(1.0, mode, parallel: false);
                refMc.Generate();

                var movedMc = MakeSphereMC(s.Scale, mode, parallel: false, center: movedCenter);
                movedMc.Generate();

                AssertValidClosedSphere(movedMc.Mesh, movedCenter, s.Scale);
                if (s.IsExact) {
                    Assert.Equal(refMc.Mesh.VertexCount, movedMc.Mesh.VertexCount);
                    Assert.Equal(refMc.Mesh.TriangleCount, movedMc.Mesh.TriangleCount);
                    Assert.Equal("", Invariance.Difference(refMc.Mesh, Invariance.MappedBack(movedMc.Mesh, s)));
                }
            }
        }
    }
}
