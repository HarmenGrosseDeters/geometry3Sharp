using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T4.Confirmed
{
    /// <summary>
    /// Minimal standalone red tests for Bug Hunt Wave T4 (MeshOffset &amp; MeshMiteredOffset).
    /// All 6 findings survived an independent adversarial doubter audit against the public docs and
    /// fail red on origin/master (one test per distinct cause, ordered by harm).
    /// </summary>
    public class T4ConfirmedFindingsTests
    {
        static DMesh3 MakeExactBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3(false, false, false, false);
            int v000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v011 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v000, v010, v110); m.AppendTriangle(v000, v110, v100);
            m.AppendTriangle(v001, v101, v111); m.AppendTriangle(v001, v111, v011);
            m.AppendTriangle(v000, v100, v101); m.AppendTriangle(v000, v101, v001);
            m.AppendTriangle(v010, v011, v111); m.AppendTriangle(v010, v111, v110);
            m.AppendTriangle(v000, v001, v011); m.AppendTriangle(v000, v011, v010);
            m.AppendTriangle(v100, v110, v111); m.AppendTriangle(v100, v111, v101);
            return m;
        }

        /// <summary>
        /// T4-01 (MeshMiteredOffset, found by reading):
        /// DoubleSided thickening of a kinked non-orientable open sheet (Mobius strip) omits the convex
        /// edge wedge on the orientation-flipping crease edge, leaving a full-length exact distance-0.000
        /// V-notch along the interior seam (5.61 * d from all open rims) while reporting Compute() == true,
        /// Status = OffsetStatus.Success, RoundingClean = true, Contacts = 0.
        /// </summary>
        [Fact]
        public void T4_01_MeshMiteredOffset_DoubleSided_MobiusSeam_OmitsWedgeLeavingZeroDistanceNotch()
        {
            var m = new DMesh3(false, false, false, false);
            int nSeg = 10;
            double R = 3.0, hw = 0.8;
            int[] bot = new int[nSeg], top = new int[nSeg];
            for (int i = 0; i < nSeg; ++i) {
                double u = 2.0 * Math.PI * i / nSeg;
                double cu = Math.Cos(u), su = Math.Sin(u);
                double hu = 0.5 * u;
                double chu = Math.Cos(hu), shu = Math.Sin(hu);
                bot[i] = m.AppendVertex(new Vector3d((R - hw * chu) * cu, (R - hw * chu) * su, -hw * shu));
                top[i] = m.AppendVertex(new Vector3d((R + hw * chu) * cu, (R + hw * chu) * su, +hw * shu));
            }
            // Pull segment 0 outward so the closing seam forms a sharp convex crease
            m.SetVertex(bot[0], m.GetVertex(bot[0]) + new Vector3d(1.5, 0, 0));
            m.SetVertex(top[0], m.GetVertex(top[0]) + new Vector3d(1.5, 0, 0));
            for (int i = 0; i < nSeg; ++i) {
                int j = (i + 1) % nSeg;
                if (j != 0) {
                    m.AppendTriangle(bot[i], bot[j], top[j]);
                    m.AppendTriangle(bot[i], top[j], top[i]);
                } else {
                    m.AppendTriangle(bot[i], top[0], bot[0]);
                    m.AppendTriangle(bot[i], bot[0], top[i]);
                }
            }

            var op = new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.1, MiterLimit = 4.0, SafeRounding = true
            };
            bool ok = op.Compute();

            if (ok && op.Status == MeshMiteredOffset.OffsetStatus.Success && op.RoundingClean) {
                Vector3d seamMid = 0.5 * (m.GetVertex(bot[0]) + m.GetVertex(top[0]));
                var inData = new T4IndependentOracle.TriMeshData(m, true, true);
                double rimDist = inData.MinDistToOpenBoundary(seamMid);
                Assert.True(rimDist > 0.5, $"Precondition: seam midpoint is far from open rims ({rimDist:F3}).");

                var resData = new T4IndependentOracle.TriMeshData(op.Result, false, true);
                double distToResult = resData.ExactMinDist(seamMid);
                Assert.True(distToResult >= 0.095,
                    $"DoubleSided returned Success + RoundingClean=true yet result passes through interior seam midpoint " +
                    $"({seamMid.x:F2},{seamMid.y:F2},{seamMid.z:F2}) at dist={distToResult:G6} (expected >= 0.1, rimDist={rimDist:F3}).");
            }
        }

        /// <summary>
        /// T4-02 (MeshMiteredOffset, found by reading):
        /// ConvexInset fast path runs before negative-winding validation and silently returns
        /// Compute() == true, Status = OffsetStatus.Empty, RoundingClean = true on a clean closed
        /// 16-triangle mesh containing a negative-winding (-1) region (which Outward refuses as InsideOut).
        /// </summary>
        [Fact]
        public void T4_02_MeshMiteredOffset_ConvexInset_BypassesInsideOutAndReturnsSilentEmpty()
        {
            var m = new DMesh3(false, false, false, false);
            int v0 = m.AppendVertex(new Vector3d(-1, -1, 0));
            int v1 = m.AppendVertex(new Vector3d(0, -1, 0));
            int v2 = m.AppendVertex(new Vector3d(1, -1, 0));
            int v3 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v5 = m.AppendVertex(new Vector3d(-1, 1, 0));
            int tL = m.AppendVertex(new Vector3d(-0.5, 0, +2e-8));
            int tR = m.AppendVertex(new Vector3d(+0.5, 0, -1e-8));
            int bL = m.AppendVertex(new Vector3d(-0.5, 0, -2e-8));
            int bR = m.AppendVertex(new Vector3d(+0.5, 0, +1e-8));
            m.AppendTriangle(v0, v1, tL); m.AppendTriangle(v1, tR, tL); m.AppendTriangle(tR, v4, tL); m.AppendTriangle(v4, v5, tL);
            m.AppendTriangle(v5, v0, tL); m.AppendTriangle(v1, v2, tR); m.AppendTriangle(v2, v3, tR); m.AppendTriangle(v3, v4, tR);
            m.AppendTriangle(v1, v0, bL); m.AppendTriangle(bR, v1, bL); m.AppendTriangle(v4, bR, bL); m.AppendTriangle(v5, v4, bL);
            m.AppendTriangle(v0, v5, bL); m.AppendTriangle(v2, v1, bR); m.AppendTriangle(v3, v2, bR); m.AppendTriangle(v4, v3, bR);

            var inData = new T4IndependentOracle.TriMeshData(m, false, false);
            Assert.True(T4IndependentOracle.SumOfSolidAngles(inData, new Vector3d(+0.5, 0, 0)) < -0.5);

            var op = new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.5, SafeRounding = true
            };
            bool ok = op.Compute();

            Assert.False(ok, $"Mesh with winding=-1 region returned Compute()==true, Status={op.Status}, RoundingClean={op.RoundingClean} instead of InsideOut.");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, op.Status);
        }

        /// <summary>
        /// T4-03 (MeshOffset, found by reading):
        /// Uncentered MeshMeasurements.VolumeArea rounds to exact 0.0 on a clean, closed, 2-manifold,
        /// consistently inside-out box [11+2*2^-49, 11+3*2^-49] x [0, 1e-4]^2 (exact signed volume -1.776e-23),
        /// bypassing Status.InsideOut and returning Status.Success + BandCertified = true.
        /// </summary>
        [Fact]
        public void T4_03_MeshOffset_CleanInsideOutBox_BypassesInsideOutViaUncenteredVolumeArea()
        {
            double eps = Math.Pow(2.0, -49);
            DMesh3 box = MakeExactBox(11.0 + 2.0 * eps, 0.0, 0.0, 11.0 + 3.0 * eps, 1e-4, 1e-4);
            box.ReverseOrientation();
            Assert.Equal("", T4IndependentOracle.ClosedManifold(box));
            Assert.True(T4IndependentOracle.SignedVolume(box) < 0.0);

            var op = new MeshOffset(box, +1.0);
            bool ok = op.Compute();

            Assert.False(ok, $"Clean inside-out box (exactVol={T4IndependentOracle.SignedVolume(box):G6}) was accepted as Status.{op.ResultStatus} (BandCertified={op.BandCertified}).");
            Assert.Equal(MeshOffset.Status.InsideOut, op.ResultStatus);
        }

        /// <summary>
        /// T4-04 (MeshOffset, found by reading):
        /// At small supported extent (2^-900, within documented [2^-900, 2^900]), finite BandTolerance * s
        /// overflows to +Infinity, returning Status.Success + BandCertified = true + SurfaceComplete = true
        /// while MissingBound == +Infinity > BandTolerance.
        /// </summary>
        [Fact]
        public void T4_04_MeshOffset_BandToleranceScaleOverflow_CertifiesInfiniteMissingBound()
        {
            double scale = Math.Pow(2.0, -900);
            DMesh3 box = MakeExactBox(0, 0, 0, scale, scale, scale);
            var op = new MeshOffset(box, 0.25 * scale) { BandTolerance = 1e40 };
            bool ok = op.Compute();

            if (ok && op.ResultStatus == MeshOffset.Status.Success && (op.BandCertified || op.SurfaceComplete)) {
                Assert.True(op.MissingBound <= op.BandTolerance,
                    $"BandCertified={op.BandCertified}, SurfaceComplete={op.SurfaceComplete}, yet MissingBound={op.MissingBound} > BandTolerance={op.BandTolerance:G5}.");
            }
        }

        /// <summary>
        /// T4-05 (MeshOffset, found by reading):
        /// Static MeshOffset.CertifyBand omits double.IsInfinity(tolerance) check and certifies a surface
        /// containing NaN vertices as true with uncertifiedTriangles == 0 and deviation == +Infinity.
        /// </summary>
        [Fact]
        public void T4_05_MeshOffset_CertifyBand_InfiniteTolerance_CertifiesNaNVertexSurface()
        {
            DMesh3 box = MakeExactBox(0, 0, 0, 1, 1, 1);
            var surf = new DMesh3();
            surf.AppendTriangle(
                surf.AppendVertex(new Vector3d(double.NaN, 0, 0)),
                surf.AppendVertex(Vector3d.Zero),
                surf.AppendVertex(Vector3d.AxisY));

            bool ok = MeshOffset.CertifyBand(box, surf, 0.1, double.PositiveInfinity, out double dev, out int unc);
            Assert.False(ok, $"CertifyBand returned true (dev={dev}, unc={unc}) on a NaN-vertex surface with +Infinity tolerance.");
        }

        /// <summary>
        /// T4-06 (MeshOffset, found by reading):
        /// FallbackToFinerCell promises to replace the first result ONLY if the finer run is BandCertified;
        /// finer_cell_fallback checks bandWithin instead of BandCertified, setting FinerCellUsed = true and
        /// replacing a SurfaceComplete = true (MissingBound = 0.015) result with a BandCertified = false,
        /// SurfaceComplete = false result (MissingBound = 4.695, thin plate dropped).
        /// </summary>
        [Fact]
        public void T4_06_MeshOffset_FallbackToFinerCell_ReplacesCompleteResultWithUncertifiedIncompleteResult()
        {
            var sg = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 5 };
            sg.Generate();
            DMesh3 m = sg.MakeDMesh();
            MeshEditor.Append(m, MakeExactBox(2.5, 0.0, 0.0, 5.5, 3.0, 0.62));

            var baseline = new MeshOffset(m, -0.3) {
                RelativeCellSize = 0.5, BandTolerance = 0.015, FallbackToFinerCell = false, MaxMissingRefineCells = 8000
            };
            Assert.True(baseline.Compute());
            Assert.True(baseline.SurfaceComplete);
            Assert.False(baseline.BandCertified);

            var withFallback = new MeshOffset(m, -0.3) {
                RelativeCellSize = 0.5, BandTolerance = 0.015, FallbackToFinerCell = true, MaxMissingRefineCells = 8000
            };
            Assert.True(withFallback.Compute());

            if (withFallback.FinerCellUsed) {
                Assert.True(withFallback.BandCertified,
                    $"FinerCellUsed=true replaced SurfaceComplete=true (MissingBound={baseline.MissingBound:G4}) " +
                    $"with BandCertified={withFallback.BandCertified}, SurfaceComplete={withFallback.SurfaceComplete} (MissingBound={withFallback.MissingBound:G4}).");
            }
        }
    }
}
