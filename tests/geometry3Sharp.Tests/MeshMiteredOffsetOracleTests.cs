using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Step 0 tests for <see cref="MiteredOffsetOracle"/> (sampled fast-winding + AABB distance containment and
    /// <see cref="MeshMiteredOffset.ConvexPolyhedron"/> exact convex references) and
    /// <see cref="MiteredOffsetProvenance"/> (primitive-pair piece provenance counters with zero behaviour change).
    /// </summary>
    public class MeshMiteredOffsetOracleTests
    {
        static DMesh3 MakeBox(double sx, double sy, double sz) =>
            new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5))
            }.Generate().MakeDMesh();

        static DMesh3 RotatePortable(DMesh3 src, double ax, double ay, double az, double deg)
        {
            Vector3d axis = new Vector3d(ax, ay, az).Normalized;
            double halfRad = (deg * Math.PI / 180.0) * 0.5;
            double s = PortableMath.Sin(halfRad), c = PortableMath.Cos(halfRad);
            var q = new Quaterniond(axis.x * s, axis.y * s, axis.z * s, c);
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, q * m.GetVertex(vid));
            return m;
        }

        static DMesh3 MakeRegularPrism(int sides, double radius, double height)
        {
            var m = new DMesh3();
            var bot = new int[sides];
            var top = new int[sides];
            for (int i = 0; i < sides; ++i) {
                double a = 2.0 * Math.PI * i / sides;
                double x = radius * PortableMath.Cos(a);
                double y = radius * PortableMath.Sin(a);
                bot[i] = m.AppendVertex(new Vector3d(x, y, -0.5 * height));
                top[i] = m.AppendVertex(new Vector3d(x, y, 0.5 * height));
            }
            int bc = m.AppendVertex(new Vector3d(0, 0, -0.5 * height));
            int tc = m.AppendVertex(new Vector3d(0, 0, 0.5 * height));
            for (int i = 0; i < sides; ++i) {
                int j = (i + 1) % sides;
                m.AppendTriangle(bc, bot[j], bot[i]);
                m.AppendTriangle(tc, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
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
                    ring[r, i] = m.AppendVertex(new Vector3d(radii[r] * PortableMath.Cos(a), radii[r] * PortableMath.Sin(a), zs[r]));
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

        static DMesh3 MakeStarPrism(int points, double rOut, double rIn, double h)
        {
            var m = new DMesh3();
            int n = 2 * points;
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double r = (i % 2 == 0) ? rOut : rIn;
                bot[i] = m.AppendVertex(new Vector3d(r * PortableMath.Cos(a), r * PortableMath.Sin(a), 0));
                top[i] = m.AppendVertex(new Vector3d(r * PortableMath.Cos(a), r * PortableMath.Sin(a), h));
            }
            int bc = m.AppendVertex(new Vector3d(0, 0, 0));
            int tc = m.AppendVertex(new Vector3d(0, 0, h));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bc, bot[j], bot[i]);
                m.AppendTriangle(tc, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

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

        static void AssertCleanSolid(DMesh3 mesh, string label)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, $"{label}: empty");
            Assert.True(mesh.IsClosed(), $"{label}: not closed");
            Assert.True(Invariance.AllFinite(mesh), $"{label}: non-finite");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        static void AssertProvenanceConservation(MeshMiteredOffset op, MiteredOffsetProvenance.ProvenanceReport prov, string label)
        {
            Assert.True(prov.Captured, $"{label}: provenance not captured");
            Assert.Equal(op.BooleanPieces, prov.TotalPieces);
            Assert.Equal(prov.TotalPieces, prov.PiecesByHostKind.Sum());
            Assert.Equal(prov.TotalPieces, prov.TotalUnsplitPieces + prov.TotalSplitPieces);
            Assert.Equal(prov.TotalUnsplitPieces, prov.UnsplitPiecesByKind.Sum());
            Assert.Equal(prov.TotalSplitPieces, prov.SplitPiecesByHostKind.Sum());

            long attrSum = 0;
            long pureSum = 0;
            for (int a = 0; a < MiteredOffsetProvenance.KindCount; ++a)
                for (int b = a; b < MiteredOffsetProvenance.KindCount; ++b) {
                    attrSum += prov.AttributedPiecesByPair[a, b];
                    pureSum += prov.PurePairPieces[a, b];
                }
            Assert.Equal(prov.TotalSplitPieces, attrSum);
            Assert.Equal(prov.TotalSplitPieces, pureSum + prov.MultiPartnerPiecesByHost.Sum());
            Assert.Equal(op.PolyhedraCount, prov.PrismPolyCount + prov.WedgePolyCount + prov.CornerPolyCount + prov.FillerPolyCount);
            if (prov.CornerPolyCount > 0) {
                Assert.True(prov.CornerMinTris >= 4, $"{label}: corner min tris {prov.CornerMinTris}");
                Assert.True(prov.CornerMinTris <= prov.CornerMeanTris && prov.CornerMeanTris <= prov.CornerMaxTris);
            }
        }

        [Theory]
        [InlineData("Box", 4, 0.0, 0.1, true)]
        [InlineData("RotBox", 4, 37.0, 0.1, true)]
        [InlineData("RotBoxInward", 4, 37.0, 0.1, false)]
        [InlineData("TriPrism", 3, 29.0, 0.08, true)]
        [InlineData("TriPrismInward", 3, 29.0, 0.08, false)]
        [InlineData("PentPrism", 5, 41.0, 0.08, true)]
        [InlineData("HexPrism", 6, 19.0, 0.08, true)]
        [InlineData("Cyl12Out", 12, 0.0, 0.06, true)]
        [InlineData("Cyl12RotOut", 12, 31.0, 0.06, true)]
        [InlineData("Cyl12RotIn", 12, 31.0, 0.06, false)]
        public void ConvexReferenceOracle_MatchesRotatedBoxesCylindersAndPrisms(
            string label, int sides, double rotDeg, double d, bool outward)
        {
            DMesh3 input = sides == 4 ? MakeBox(1.2, 0.9, 1.5) : MakeRegularPrism(sides, 1.0, 1.4);
            if (rotDeg != 0.0)
                input = RotatePortable(input, 1, 2, 3, rotDeg);

            var mode = outward ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward;
            // Use large MiterLimit so convex Outward is un-beveled and matches the exact shifted half-space polytope.
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = d,
                MiterLimit = 100.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {op.Error}");
            AssertCleanSolid(op.Result, label);

            var refReport = MiteredOffsetOracle.CheckConvexReference(input, op.Result, mode, d);
            Assert.True(refReport.Passed, $"{label}: convex reference mismatch: {refReport.FailureSummary}");

            var contReport = MiteredOffsetOracle.CheckSampledContainment(
                input, op.Result, mode, d, miterLimit: 100.0, isConvexInput: true, volumeSamples: 800);
            Assert.True(contReport.Passed, $"{label}: containment violation: {contReport.FailureSummary}");
        }

        [Fact]
        public void SampledContainmentOracle_PassesNonConvexAndOpenSheetFamilies()
        {
            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)[] {
                ("FlangedCone8_Out", MakeFlangedCone(8), MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0),
                ("FlangedCone8_In", MakeFlangedCone(8), MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0),
                ("StarPrism7_Out", MakeStarPrism(7, 0.9, 0.25, 0.6), MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0),
                ("StarPrism7_In", MakeStarPrism(7, 0.9, 0.25, 0.6), MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0),
                ("Box_DoubleSided", MakeBox(1.0, 1.0, 1.0), MeshMiteredOffset.OffsetModes.DoubleSided, 0.08, 4.0),
                ("WaveSheet4x4_DS", MakeOpenWaveSheet(4, 4), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0)
            };

            foreach (var (name, mesh, mode, d, ml) in cases) {
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = d,
                    MiterLimit = ml,
                    SafeRounding = true,
                    SimplifyFlatRegions = true
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{name}: {op.Error}");
                AssertCleanSolid(op.Result, name);

                var report = MiteredOffsetOracle.CheckSampledContainment(mesh, op.Result, mode, d, ml, volumeSamples: 1000);
                Assert.True(report.Passed, $"{name}: oracle failed: {report.FailureSummary}");
                Assert.True(report.SamplesChecked >= 1000);
                Assert.True(report.SurfaceSamplesChecked > 0);
            }
        }

        [Fact]
        public void SampledContainmentOracle_CatchesSubOneDNotchThatVertexBandMisses()
        {
            // Construct a clean Outward offset of the unit box [-0.5, 0.5]^3 at d = 0.1 -> [-0.6, 0.6]^3.
            // Subdivide the +Z face with a center vertex pushed inward to z = 0.5 + 0.95*d = 0.595:
            //   - Every vertex has dist >= 0.95*d (so MeshMiteredOffset's 0.95*d vertex check passes it, at the bound).
            //   - The Step 0 sampled containment oracle (innerMarginFraction = 0.02 -> 0.98*d) MUST catch it!
            DMesh3 box = MakeBox(1.0, 1.0, 1.0);
            const double d = 0.1;

            var notched = new DMesh3();
            int b00 = notched.AppendVertex(new Vector3d(-0.6, -0.6, -0.6));
            int b10 = notched.AppendVertex(new Vector3d(0.6, -0.6, -0.6));
            int b11 = notched.AppendVertex(new Vector3d(0.6, 0.6, -0.6));
            int b01 = notched.AppendVertex(new Vector3d(-0.6, 0.6, -0.6));
            int t00 = notched.AppendVertex(new Vector3d(-0.6, -0.6, 0.6));
            int t10 = notched.AppendVertex(new Vector3d(0.6, -0.6, 0.6));
            int t11 = notched.AppendVertex(new Vector3d(0.6, 0.6, 0.6));
            int t01 = notched.AppendVertex(new Vector3d(-0.6, 0.6, 0.6));
            int notch = notched.AppendVertex(new Vector3d(0.0, 0.0, 0.5 + 0.95 * d));

            notched.AppendTriangle(b00, b01, b11); notched.AppendTriangle(b00, b11, b10);
            notched.AppendTriangle(b00, b10, t10); notched.AppendTriangle(b00, t10, t00);
            notched.AppendTriangle(b10, b11, t11); notched.AppendTriangle(b10, t11, t10);
            notched.AppendTriangle(b11, b01, t01); notched.AppendTriangle(b11, t01, t11);
            notched.AppendTriangle(b01, b00, t00); notched.AppendTriangle(b01, t00, t01);
            notched.AppendTriangle(notch, t00, t10);
            notched.AppendTriangle(notch, t10, t11);
            notched.AppendTriangle(notch, t11, t01);
            notched.AppendTriangle(notch, t01, t00);
            AssertCleanSolid(notched, "synthetic 0.95d notch");

            var cont = MiteredOffsetOracle.CheckSampledContainment(
                box, notched, MeshMiteredOffset.OffsetModes.Outward, d, miterLimit: 4.0, isConvexInput: true);
            Assert.False(cont.Passed, "oracle must reject a 0.95*d notch");
            Assert.True(cont.SurfaceDistanceViolations > 0, "surface distance check must catch 0.95*d notch");
            Assert.True(cont.MustBeInsideViolations > 0, "normal-probe / volume containment check must catch 0.95*d notch");

            var conv = MiteredOffsetOracle.CheckConvexReference(box, notched, MeshMiteredOffset.OffsetModes.Outward, d);
            Assert.False(conv.Passed, "convex reference oracle must reject a 0.95*d notch and off-plane facets");
            Assert.True(conv.MaxOffPlaneDist > 0.04 * d);
        }

        [Fact]
        public void SampledContainmentOracle_CatchesFaceInteriorDipWithAllVerticesAtLeastD()
        {
            // Unit box [-0.5, 0.5]^3 outward offset by d = 0.1 -> [-0.6, 0.6]^3, then chamfer the (+,+,+) corner
            // by plane x + y + z <= 1.6 (passes through (0.6, 0.5, 0.5), (0.5, 0.6, 0.5), (0.5, 0.5, 0.6)).
            // Every single vertex has distance >= 1.0*d to the input box, yet the chamfer triangle's centroid
            // (0.5333, 0.5333, 0.5333) is at 0.577*d from (0.5, 0.5, 0.5). Only face-interior checks catch it.
            DMesh3 box = MakeBox(1.0, 1.0, 1.0);
            const double d = 0.1;

            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(0.6);
            Vector3d nCorner = new Vector3d(1, 1, 1).Normalized;
            Assert.True(poly.Clip(nCorner, 1.6 / Math.Sqrt(3.0), 1e-12));
            var chamfered = new DMesh3();
            bool nonPos = false;
            Assert.True(poly.EmitScaled(chamfered, Vector3d.Zero, 1.0, ref nonPos));
            AssertCleanSolid(chamfered, "chamfered box");

            // Confirm every vertex has dist >= 1.0*d so a vertex-only check would pass this defect.
            var inTree = new DMeshAABBTree3(box, autoBuild: true);
            foreach (int vid in chamfered.VertexIndices()) {
                inTree.FindNearestTriangleByClosestPoint(chamfered.GetVertex(vid), out double vDist);
                Assert.True(vDist >= d - 1e-12, $"vertex {vid} unexpectedly < d ({vDist / d:G4}*d)");
            }

            var cont = MiteredOffsetOracle.CheckSampledContainment(
                box, chamfered, MeshMiteredOffset.OffsetModes.Outward, d, miterLimit: 4.0, isConvexInput: true);
            Assert.False(cont.Passed, "oracle must reject a face-interior dip even when all vertices are >= d");
            Assert.True(cont.SurfaceDistanceViolations > 0, "centroid/midpoint check must catch face-interior dip");
        }

        [Fact]
        public void SampledContainmentOracle_CatchesInwardDoubleSidedAndSmallRelativeDistanceMutations()
        {
            DMesh3 box = MakeBox(1.0, 1.0, 1.0);
            const double d = 0.1;

            // 1. Inward under-offset (inset by 0.95*d instead of d -> half-extent 0.405 instead of 0.400).
            DMesh3 inwardUnder = MakeBox(1.0 - 2.0 * 0.95 * d, 1.0 - 2.0 * 0.95 * d, 1.0 - 2.0 * 0.95 * d);
            var rInUnder = MiteredOffsetOracle.CheckSampledContainment(
                box, inwardUnder, MeshMiteredOffset.OffsetModes.Inward, d, miterLimit: 4.0, isConvexInput: true);
            Assert.False(rInUnder.Passed, "Inward oracle must reject 0.95*d under-offset");
            Assert.True(rInUnder.SurfaceDistanceViolations > 0);
            Assert.True(rInUnder.MustBeOutsideViolations > 0);

            // 2. Inward over-offset (inset by 1.5*d instead of d -> missing inner core beyond 1.02*d).
            DMesh3 inwardOver = MakeBox(1.0 - 2.0 * 1.5 * d, 1.0 - 2.0 * 1.5 * d, 1.0 - 2.0 * 1.5 * d);
            var rInOver = MiteredOffsetOracle.CheckSampledContainment(
                box, inwardOver, MeshMiteredOffset.OffsetModes.Inward, d, miterLimit: 4.0, isConvexInput: true);
            Assert.False(rInOver.Passed, "Inward oracle must reject over-shrunk core");
            Assert.True(rInOver.MustBeInsideViolations > 0);

            // 3. Closed DoubleSided notch: pull one outer-shell vertex inward to 0.95*d from the box.
            var dsOp = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                MiterLimit = 4.0
            };
            Assert.True(dsOp.Compute() && dsOp.Status == MeshMiteredOffset.OffsetStatus.Success, dsOp.Error);
            var dsMut = new DMesh3(dsOp.Result);
            // Push an outer-box face vertex (z == +0.6) inward to z = 0.595 (0.95*d).
            int outerVid = dsMut.VertexIndices().First(v => dsMut.GetVertex(v).z > 0.55);
            dsMut.SetVertex(outerVid, new Vector3d(0.0, 0.0, 0.5 + 0.95 * d));
            var rDsClosed = MiteredOffsetOracle.CheckSampledContainment(
                box, dsMut, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit: 4.0);
            Assert.False(rDsClosed.Passed, "closed DoubleSided oracle must reject 0.95*d notch");
            Assert.True(rDsClosed.SurfaceDistanceViolations > 0);

            // 4. Open-sheet DoubleSided interior notch: flat [-1,1]^2 sheet at z=0 offset by d=0.05 (M=4.0),
            //    with center top vertex pushed to z = 0.95*d. Tight 1.10*d rim collar must NOT exempt the interior.
            var sheet = new DMesh3();
            int s00 = sheet.AppendVertex(new Vector3d(-1, -1, 0));
            int s10 = sheet.AppendVertex(new Vector3d(1, -1, 0));
            int s11 = sheet.AppendVertex(new Vector3d(1, 1, 0));
            int s01 = sheet.AppendVertex(new Vector3d(-1, 1, 0));
            sheet.AppendTriangle(s00, s10, s11);
            sheet.AppendTriangle(s00, s11, s01);
            const double ds = 0.05;
            var openSlab = new DMesh3();
            int ob00 = openSlab.AppendVertex(new Vector3d(-1, -1, -ds));
            int ob10 = openSlab.AppendVertex(new Vector3d(1, -1, -ds));
            int ob11 = openSlab.AppendVertex(new Vector3d(1, 1, -ds));
            int ob01 = openSlab.AppendVertex(new Vector3d(-1, 1, -ds));
            int ot00 = openSlab.AppendVertex(new Vector3d(-1, -1, ds));
            int ot10 = openSlab.AppendVertex(new Vector3d(1, -1, ds));
            int ot11 = openSlab.AppendVertex(new Vector3d(1, 1, ds));
            int ot01 = openSlab.AppendVertex(new Vector3d(-1, 1, ds));
            int otMid = openSlab.AppendVertex(new Vector3d(0, 0, 0.95 * ds));
            openSlab.AppendTriangle(ob00, ob01, ob11); openSlab.AppendTriangle(ob00, ob11, ob10);
            openSlab.AppendTriangle(ob00, ob10, ot10); openSlab.AppendTriangle(ob00, ot10, ot00);
            openSlab.AppendTriangle(ob10, ob11, ot11); openSlab.AppendTriangle(ob10, ot11, ot10);
            openSlab.AppendTriangle(ob11, ob01, ot01); openSlab.AppendTriangle(ob11, ot01, ot11);
            openSlab.AppendTriangle(ob01, ob00, ot00); openSlab.AppendTriangle(ob01, ot00, ot01);
            openSlab.AppendTriangle(otMid, ot00, ot10);
            openSlab.AppendTriangle(otMid, ot10, ot11);
            openSlab.AppendTriangle(otMid, ot11, ot01);
            openSlab.AppendTriangle(otMid, ot01, ot00);
            var rDsOpen = MiteredOffsetOracle.CheckSampledContainment(
                sheet, openSlab, MeshMiteredOffset.OffsetModes.DoubleSided, ds, miterLimit: 4.0);
            Assert.False(rDsOpen.Passed, "open-sheet DoubleSided oracle must catch interior 0.95*d notch");
            Assert.True(rDsOpen.SurfaceDistanceViolations > 0);
            Assert.True(rDsOpen.RimExemptedSurfaceSamples > 0, "rim wall samples should be counted in RimExemptedSurfaceSamples");

            // 5. Small relative distance (d = 1e-6 on unit box): ULP-scaled roundTol must NOT disable notch detection.
            const double smallD = 1e-6;
            DMesh3 smallNotch = MakeBox(1.0 + 2.0 * 0.95 * smallD, 1.0 + 2.0 * smallD, 1.0 + 2.0 * smallD);
            var rSmallCont = MiteredOffsetOracle.CheckSampledContainment(
                box, smallNotch, MeshMiteredOffset.OffsetModes.Outward, smallD, miterLimit: 4.0, isConvexInput: true, volumeSamples: 200);
            Assert.False(rSmallCont.Passed, "oracle must still catch 0.95*d notch at d = 1e-6 * diag");
            var rSmallRef = MiteredOffsetOracle.CheckConvexReference(
                box, smallNotch, MeshMiteredOffset.OffsetModes.Outward, smallD);
            Assert.False(rSmallRef.Passed, "convex reference must still catch 0.95*d notch at d = 1e-6 * diag");
        }

        [Fact]
        public void SampledContainmentOracle_CatchesOutwardBulgeAndConvexRefCatchesVertexNudge()
        {
            DMesh3 box = RotatePortable(MakeBox(1.0, 1.0, 1.0), 1, 2, 3, 25.0);
            const double d = 0.1;

            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 2.0
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);

            // 1. Nudge one vertex outward by 0.03*d: convex reference must catch it.
            var nudged = new DMesh3(op.Result);
            int v0 = nudged.VertexIndices().First();
            Vector3d p0 = nudged.GetVertex(v0);
            nudged.SetVertex(v0, p0 + 0.03 * d * p0.Normalized);
            var convNudged = MiteredOffsetOracle.CheckConvexReference(box, nudged, MeshMiteredOffset.OffsetModes.Outward, d);
            Assert.False(convNudged.Passed, "convex reference must reject a 0.03*d vertex nudge");

            // 2. Pull one vertex outside the sqrt(3)*M*d envelope: sampled containment must catch it.
            var bulged = new DMesh3(op.Result);
            bulged.SetVertex(v0, p0 + 5.0 * d * p0.Normalized);
            var contBulged = MiteredOffsetOracle.CheckSampledContainment(
                box, bulged, MeshMiteredOffset.OffsetModes.Outward, d, miterLimit: 2.0, isConvexInput: true);
            Assert.False(contBulged.Passed, "sampled containment must reject an outward envelope bulge");
            Assert.True(contBulged.SurfaceDistanceViolations > 0);
        }

        [Fact]
        public void ProvenanceHook_ZeroBehaviourChangeAndExactConservationAcrossModes()
        {
            var cases = new (string label, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, bool disableConvexFastPath)[] {
                ("Box_Out", MakeBox(1, 1, 1), MeshMiteredOffset.OffsetModes.Outward, 0.1, 4.0, false),
                ("Box_In_Gen", MakeBox(1, 1, 1), MeshMiteredOffset.OffsetModes.Inward, 0.1, 4.0, true),
                ("Box_DS", MakeBox(1, 1, 1), MeshMiteredOffset.OffsetModes.DoubleSided, 0.1, 4.0, false),
                ("WaveSheet4x4_DS", MakeOpenWaveSheet(4, 4), MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0, false)
            };

            foreach (var (label, mesh, mode, d, ml, noConvex) in cases) {
                var baseline = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = d,
                    MiterLimit = ml,
                    ConvexInsetEnabled = !noConvex,
                    CanonicalInputOrderEnabled = false     // (the provenance run keeps the input order of the caller, #2764: the baseline does too)
                };
                Assert.True(baseline.Compute() && baseline.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {baseline.Error}");

                var tracked = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = d,
                    MiterLimit = ml,
                    ConvexInsetEnabled = !noConvex
                };
                var prov = MiteredOffsetProvenance.ComputeWithProvenance(tracked, out bool ok);
                Assert.True(ok && tracked.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {tracked.Error}");

                // Zero behaviour change: bit-identical output mesh and identical counters.
                Assert.Equal("", Invariance.Difference(baseline.Result, tracked.Result));
                Assert.Equal(baseline.BooleanPieces, tracked.BooleanPieces);
                Assert.Equal(baseline.CancelledTrianglePairs, tracked.CancelledTrianglePairs);
                Assert.Equal(baseline.PolyhedraCount, tracked.PolyhedraCount);
                Assert.Null(tracked.ArrangementProvenanceHook); // hook restored cleanly

                AssertProvenanceConservation(tracked, prov, label);

                if (label == "Box_Out") {
                    Assert.True(prov.UsedSingleMeshOutward);
                    Assert.Equal(12, prov.PrismPolyCount);
                    Assert.Equal(12, prov.WedgePolyCount);
                    Assert.Equal(8, prov.CornerPolyCount);
                    Assert.Equal(0, prov.CornerOverlapSlabTris);
                } else if (label == "Box_DS") {
                    Assert.True(prov.TotalSplitPieces > 0, "Box_DS: expected split pieces > 0");
                } else if (label == "Box_In_Gen") {
                    Assert.Equal(12, prov.PrismPolyCount);
                    Assert.Equal(0, prov.WedgePolyCount);
                    Assert.Equal(0, prov.CornerPolyCount);
                    Assert.Equal(0, prov.PiecesByHostKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.Wedge]);
                    Assert.Equal(0, prov.PiecesByHostKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter]);
                    Assert.Equal(0, prov.PiecesByHostKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab]);
                    Assert.True(prov.PiecesByHostKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.Prism] > 0);
                    Assert.True(prov.TotalSplitPieces > 0, "Box_In_Gen: expected split pieces > 0");
                } else if (label == "WaveSheet4x4_DS") {
                    Assert.Equal(0, prov.PiecesByHostKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.WorkMesh]);
                    Assert.True(prov.CornerPolyCount > 0);
                    Assert.True(prov.CornerOverlapSlabTris > 0);
                    Assert.True(prov.TotalSplitPieces > 0, "WaveSheet4x4_DS: expected split pieces > 0");
                }
            }
        }

        [Fact]
        public void ProvenanceCounter_UnsplitCoplanarPointOnlySplitAndTwoMeshOutwardFallback()
        {
            // 1. Two coplanar triangles sharing only an edge (meets_only_at_shared) inside a single closed box:
            //    no intersection segments and no interior points -> every triangle must be classified as Unsplit.
            DMesh3 singleBox = MakeBox(1.0, 1.0, 1.0);
            var boolCoplanar = new ExactMeshBoolean(singleBox, new DMesh3(), ExactMeshBoolean.Operations.Union) { KeepArrangementTouch = true };
            Assert.True(boolCoplanar.Compute());
            var coplanarKinds = new byte[singleBox.MaxTriangleID];
            for (int i = 0; i < coplanarKinds.Length; ++i)
                coplanarKinds[i] = (byte)MeshMiteredOffset.OffsetPrimitiveKind.Prism;
            var repCoplanar = MiteredOffsetProvenance.Analyze(new MeshMiteredOffset.ArrangementProvenanceSnapshot {
                Boolean = boolCoplanar,
                Mesh0Kinds = coplanarKinds
            });
            Assert.True(repCoplanar.Captured);
            Assert.Equal(12, repCoplanar.TotalPieces);
            Assert.Equal(12, repCoplanar.TotalUnsplitPieces);
            Assert.Equal(0, repCoplanar.TotalSplitPieces);

            // 2. Point-only intersection: apex of a tetrahedron touching the interior of a box top face at a single point
            //    (segs.Count == 0, t.Points.Count > 0, pcs > 1) -> must be classified as Split, not Unsplit.
            var tet = new DMesh3();
            int tv0 = tet.AppendVertex(new Vector3d(0.0, 0.0, 0.5));  // touches center of box +Z face
            int tv1 = tet.AppendVertex(new Vector3d(-0.3, -0.3, 1.0));
            int tv2 = tet.AppendVertex(new Vector3d(0.3, -0.3, 1.0));
            int tv3 = tet.AppendVertex(new Vector3d(0.0, 0.3, 1.0));
            tet.AppendTriangle(tv0, tv2, tv1);
            tet.AppendTriangle(tv0, tv3, tv2);
            tet.AppendTriangle(tv0, tv1, tv3);
            tet.AppendTriangle(tv1, tv2, tv3);
            var boolPoint = new ExactMeshBoolean(MakeBox(1.0, 1.0, 1.0), tet, ExactMeshBoolean.Operations.Union) { KeepArrangementTouch = true };
            Assert.True(boolPoint.Compute());
            var boxKinds = new byte[12];
            var tetKinds = new byte[4];
            for (int i = 0; i < 12; ++i) boxKinds[i] = (byte)MeshMiteredOffset.OffsetPrimitiveKind.WorkMesh;
            for (int i = 0; i < 4; ++i) tetKinds[i] = (byte)MeshMiteredOffset.OffsetPrimitiveKind.Prism;
            var repPoint = MiteredOffsetProvenance.Analyze(new MeshMiteredOffset.ArrangementProvenanceSnapshot {
                Boolean = boolPoint,
                Mesh0Kinds = boxKinds,
                Mesh1Kinds = tetKinds
            });
            Assert.True(repPoint.Captured);
            Assert.True(repPoint.TotalPieces > 16, $"expected point-split pieces > 16, got {repPoint.TotalPieces}");
            Assert.True(repPoint.TotalSplitPieces > 0, "point-only split must be classified in TotalSplitPieces");
            Assert.Equal(repPoint.TotalPieces, repPoint.TotalUnsplitPieces + repPoint.TotalSplitPieces);

            // 3. Two-mesh Outward fallback (NonPositivePolyhedronFallback -> bypasses single-mesh Outward):
            //    verify UsedSingleMeshOutward == false, WorkMesh triangles tracked on Mesh 0, and exact conservation.
            //    3a. Exposed 2-ulp sliver: anchor boxes preserve [-0.5, 0.5]^3 bounds without burying the sliver's
            //        (0, +1, +1) prism, so OctreeCertifiedDrop does not apply and the two-mesh fallback must fire.
            double ulp = 5.5511151231257827e-17; // 2^-54
            Vector3d sa = new Vector3d(0.30, 0.35, 0.35);
            Vector3d sb = new Vector3d(0.30 + 1e-6, 0.35 + 3 * ulp, 0.35 - 3 * ulp);
            Vector3d sc = new Vector3d(0.30 + 5e-7, 0.35 + 2 * ulp, 0.35 - 2 * ulp);
            DMesh3 BuildFoldedBase()
            {
                var m = new DMesh3();
                int p0 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.25));
                int p1 = m.AppendVertex(new Vector3d(0.25, 0.45, 0.25));
                int p2 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.45));
                int q0 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.25));
                int q1 = m.AppendVertex(new Vector3d(0.45, 0.45, 0.25));
                int q2 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.45));
                int isa = m.AppendVertex(sa), isb = m.AppendVertex(sb), isc = m.AppendVertex(sc);
                m.AppendTriangle(p0, p2, p1);
                m.AppendTriangle(q0, q1, q2);
                m.AppendTriangle(p0, p1, q1); m.AppendTriangle(p0, q1, q0);
                m.AppendTriangle(p0, q0, q2); m.AppendTriangle(p0, q2, p2);
                m.AppendTriangle(isa, isb, isc);
                m.AppendTriangle(p2, q2, isb); m.AppendTriangle(p2, isb, isa);
                m.AppendTriangle(q2, q1, isb); m.AppendTriangle(q1, isc, isb);
                m.AppendTriangle(q1, p1, isc); m.AppendTriangle(p1, isa, isc);
                m.AppendTriangle(p1, p2, isa);
                return m;
            }

            DMesh3 foldedExposed = BuildFoldedBase();
            MeshEditor.Append(foldedExposed, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(-0.45, -0.45, -0.45), 1));
            MeshEditor.Append(foldedExposed, QuadBooleanScenarioShapes.Box(new Vector3d(0.45, -0.5, 0.45), new Vector3d(0.5, -0.45, 0.5), 1));
            MeshEditor.Append(foldedExposed, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, 0.45, -0.5), new Vector3d(-0.45, 0.5, -0.45), 1));

            var opFallback = new MeshMiteredOffset {
                Mesh = foldedExposed,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                MiterLimit = 1.5
            };
            var provFallback = MiteredOffsetProvenance.ComputeWithProvenance(opFallback, out bool okFallback);
            Assert.True(okFallback && opFallback.Status == MeshMiteredOffset.OffsetStatus.Success, opFallback.Error);
            Assert.True(opFallback.NonPositivePolyhedronFallback);
            Assert.True(opFallback.OutwardPreCheckFellBack);
            Assert.False(provFallback.UsedSingleMeshOutward);
            Assert.True(provFallback.InputTrisByKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.WorkMesh] > 0);
            Assert.True(provFallback.InputTrisByKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.Prism] > 0);
            AssertProvenanceConservation(opFallback, provFallback, "two-mesh Outward fallback");

            //    3b. Buried 2-ulp sliver (original anchor box at [0.45, 0.5]^3 buries the sliver prism inside
            //        certified octree cells): verify OctreeCertifiedDrop stays bit-identical to the un-dropped
            //        two-mesh fallback and preserves exact provenance conservation including OctreeFiller boxes.
            DMesh3 foldedBuried = BuildFoldedBase();
            MeshEditor.Append(foldedBuried, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(-0.45, -0.45, -0.45), 1));
            MeshEditor.Append(foldedBuried, QuadBooleanScenarioShapes.Box(new Vector3d(0.45, 0.45, 0.45), new Vector3d(0.5, 0.5, 0.5), 1));

            var opBuriedOff = new MeshMiteredOffset {
                Mesh = new DMesh3(foldedBuried),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                MiterLimit = 1.5,
                OctreeCertifiedDropEnabled = false
            };
            var provBuriedOff = MiteredOffsetProvenance.ComputeWithProvenance(opBuriedOff, out bool okBuriedOff);
            Assert.True(okBuriedOff && opBuriedOff.Status == MeshMiteredOffset.OffsetStatus.Success, opBuriedOff.Error);
            Assert.True(opBuriedOff.NonPositivePolyhedronFallback);
            AssertProvenanceConservation(opBuriedOff, provBuriedOff, "two-mesh Outward fallback (drop off)");

            var opBuriedOn = new MeshMiteredOffset {
                Mesh = new DMesh3(foldedBuried),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                MiterLimit = 1.5,
                OutwardOctreeDrop = true,
                OctreeMinDropsPerFiller = 0 // a lone buried sliver drops too few primitives per filler for the benefit rule
            };
            var provBuriedOn = MiteredOffsetProvenance.ComputeWithProvenance(opBuriedOn, out bool okBuriedOn);
            Assert.True(okBuriedOn && opBuriedOn.Status == MeshMiteredOffset.OffsetStatus.Success, opBuriedOn.Error);
            Assert.True(opBuriedOn.OctreeDroppedPrisms > 0 && opBuriedOn.OctreeFillerBoxes > 0);
            Assert.Equal(opBuriedOn.OctreeFillerBoxes, provBuriedOn.FillerPolyCount);
            Assert.Equal("", Invariance.Difference(opBuriedOff.Result, opBuriedOn.Result));
            AssertProvenanceConservation(opBuriedOn, provBuriedOn, "buried sliver octree drop");
        }

        [Fact]
        public void ProvenanceHook_DoubleSidedCoveredCutLines_SurfacesApart_KeepsSplitPieces()
        {
            double[] xyz = { 0, 0, 0, 5.51, 0, 0, 5.64, 6.63, -0, -11.52, 18.5, -0.01, -3.62, 0.02, 0, -2.33, -3.22, -0, 3.37, -8.14, -0, -0.54, 1.57, -3.58 };
            int[] triangles = { 1, 0, 2, 2, 7, 1, 2, 0, 3, 3, 7, 2, 3, 0, 4, 4, 7, 3, 4, 0, 5, 5, 7, 4, 5, 0, 6, 6, 7, 5, 6, 0, 1, 1, 7, 6 };
            var mesh = new DMesh3();
            for (int i = 0; i < xyz.Length; i += 3)
                mesh.AppendVertex(new Vector3d(xyz[i], xyz[i + 1], xyz[i + 2]));
            for (int i = 0; i < triangles.Length; i += 3)
                mesh.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]);

            var tracked = new MeshMiteredOffset {
                Mesh = mesh,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 1,
                MiterLimit = 1.2,
                MinBoxOverlaps = 0,
                MinCrossings = 0
            };
            var prov = MiteredOffsetProvenance.ComputeWithProvenance(tracked, out bool ok);
            Assert.True(ok && tracked.Status == MeshMiteredOffset.OffsetStatus.Success, tracked.Status + " " + tracked.Error);
            Assert.True(tracked.UsedCoveredLines, "expected UsedCoveredLines to be true so surfaces_apart() runs");
            Assert.True(prov.Captured);
            Assert.True(prov.TotalSplitPieces > 0, "CoveredLines_DS: expected split pieces > 0 after surfaces_apart()");
            // When surfaces_apart() fires, ArrangementProvenanceHook inspects outerOp before innerOp runs and adds its pieces to BooleanPieces.
            Assert.True(prov.TotalPieces > 0 && prov.TotalPieces <= tracked.BooleanPieces);
            Assert.Equal(prov.TotalPieces, prov.PiecesByHostKind.Sum());
            Assert.Equal(prov.TotalPieces, prov.TotalUnsplitPieces + prov.TotalSplitPieces);
            Assert.Equal(prov.TotalUnsplitPieces, prov.UnsplitPiecesByKind.Sum());
            Assert.Equal(prov.TotalSplitPieces, prov.SplitPiecesByHostKind.Sum());
            long attrSum = 0;
            long pureSum = 0;
            for (int a = 0; a < MiteredOffsetProvenance.KindCount; ++a)
                for (int b = a; b < MiteredOffsetProvenance.KindCount; ++b) {
                    attrSum += prov.AttributedPiecesByPair[a, b];
                    pureSum += prov.PurePairPieces[a, b];
                }
            Assert.Equal(prov.TotalSplitPieces, attrSum);
            Assert.Equal(prov.TotalSplitPieces, pureSum + prov.MultiPartnerPiecesByHost.Sum());
        }

        [Fact]
        public void ProvenanceCounter_DeterministicSerialEqualsParallelAndReuseSafe()
        {
            DMesh3 cone = MakeFlangedCone(8);
            var opPar = new MeshMiteredOffset {
                Mesh = new DMesh3(cone),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            var provPar = MiteredOffsetProvenance.ComputeWithProvenance(opPar, out bool okPar);
            Assert.True(okPar);
            AssertProvenanceConservation(opPar, provPar, "par");

            gParallel.SerialOnThisThread = true;
            MiteredOffsetProvenance.ProvenanceReport provSer;
            bool okSer;
            var opSer = new MeshMiteredOffset {
                Mesh = new DMesh3(cone),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            try {
                provSer = MiteredOffsetProvenance.ComputeWithProvenance(opSer, out okSer);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.True(okSer);
            Assert.Equal("", Invariance.Difference(opPar.Result, opSer.Result));
            Assert.Equal(provPar.TotalPieces, provSer.TotalPieces);
            for (int a = 0; a < MiteredOffsetProvenance.KindCount; ++a) {
                Assert.Equal(provPar.PiecesByHostKind[a], provSer.PiecesByHostKind[a]);
                for (int b = a; b < MiteredOffsetProvenance.KindCount; ++b) {
                    Assert.Equal(provPar.IntersectionPairsByPair[a, b], provSer.IntersectionPairsByPair[a, b]);
                    Assert.Equal(provPar.AttributedPiecesByPair[a, b], provSer.AttributedPiecesByPair[a, b]);
                }
            }

            // Reuse opPar on a different shape (convex Inward fast path -> bypasses arrangement) then back to cone.
            opPar.Mesh = MakeBox(1, 1, 1);
            opPar.Mode = MeshMiteredOffset.OffsetModes.Inward;
            var provFast = MiteredOffsetProvenance.ComputeWithProvenance(opPar, out bool okFast);
            Assert.True(okFast);
            Assert.False(provFast.Captured);
            Assert.True(provFast.UsedConvexInset);

            opPar.Mesh = new DMesh3(cone);
            opPar.Mode = MeshMiteredOffset.OffsetModes.Outward;
            var provReuse = MiteredOffsetProvenance.ComputeWithProvenance(opPar, out bool okReuse);
            Assert.True(okReuse);
            Assert.Equal(provPar.TotalPieces, provReuse.TotalPieces);
            Assert.Equal(provPar.FormatSummary("a"), provReuse.FormatSummary("a"));
        }

        [Fact]
        public void CornerClassification_ExactSnapshotMatchAndExactPieceConservation()
        {
            // MiteredOffsetCornerClassifier replays legacy emit_vertex_corner_clipped triangles 1-to-1 against snap.CornerTriCounts.
            // 1. Box_Out (legacy baseline): 100% Tier 1 (8/8 corners, 0 mismatches, exact piece conservation).
            var boxOp = new MeshMiteredOffset {
                Mesh = MakeBox(1.2, 0.9, 1.5),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                ConvexC1CornersEnabled = false
            };
            var boxProv = MiteredOffsetProvenance.ComputeWithProvenance(boxOp, out bool boxOk);
            Assert.True(boxOk && boxProv.Captured && boxProv.CornerClasses != null);
            var boxCls = boxProv.CornerClasses;
            Assert.True(boxCls.ExactSnapshotMatch);
            Assert.Equal(0, boxCls.PerCornerTriCountMismatches);
            Assert.Equal(8, boxCls.CornerCountByClass[(int)OffsetCornerClass.Tier1]);
            AssertCornerClassConservation(boxProv, "Box_Out");

            // 2. Cyl(16) Outward at tight MiterLimit = 1.1: VertexBevel truncates W(e) end-caps -> Tier1Blocked.
            DMesh3 cyl = new CappedCylinderGenerator {
                BaseRadius = 1.0f,
                TopRadius = 1.0f,
                Height = 2.0f,
                Slices = 16
            }.Generate().MakeDMesh();
            var cylOp = new MeshMiteredOffset {
                Mesh = cyl,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.1,
                ConvexC1CornersEnabled = false
            };
            var cylProv = MiteredOffsetProvenance.ComputeWithProvenance(cylOp, out bool cylOk);
            Assert.True(cylOk && cylProv.Captured && cylProv.CornerClasses != null);
            Assert.True(cylProv.CornerClasses.ExactSnapshotMatch);
            Assert.Equal(0, cylProv.CornerClasses.PerCornerTriCountMismatches);
            Assert.True(cylProv.CornerClasses.CornerCountByClass[(int)OffsetCornerClass.Tier1Blocked] > 0,
                "Cyl(16) Outward at ML=1.1 must classify bevel-truncated convex rim corners as Tier1Blocked");
            Assert.True(cylProv.CornerClasses.Tier1BlockedByBevelCut > 0);
            AssertCornerClassConservation(cylProv, "Cyl16_Out_ML1.1");

            // 3. WaveSheet4x4_DS (legacy baseline): exercises mixed/saddle/rim classes and saddle s_e feasibility stats.
            var waveOp = new MeshMiteredOffset {
                Mesh = MakeOpenWaveSheet(4, 4),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.05,
                MiterLimit = 4.0,
                ConvexC1CornersEnabled = false
            };
            var waveProv = MiteredOffsetProvenance.ComputeWithProvenance(waveOp, out bool waveOk);
            Assert.True(waveOk && waveProv.Captured && waveProv.CornerClasses != null);
            var wCls = waveProv.CornerClasses;
            Assert.True(wCls.ExactSnapshotMatch);
            Assert.Equal(0, wCls.PerCornerTriCountMismatches);
            Assert.True(wCls.CornerCountByClass[(int)OffsetCornerClass.Saddle] > 0);
            Assert.True(wCls.CornerCountByClass[(int)OffsetCornerClass.Rim] > 0);
            Assert.True(wCls.SaddleConvexEdgesTotal > 0);
            Assert.Equal(wCls.SaddleConvexEdgesTotal, wCls.SaddleConvexEdgesFeasible);
            AssertCornerClassConservation(waveProv, "WaveSheet4x4_DS");

            // 4. Default C1 Box_Out: eliminates all Tier-1 corner overlap slabs while conserving all pieces across the 8 Tier-1 corners.
            var boxC1Op = new MeshMiteredOffset {
                Mesh = MakeBox(1.2, 0.9, 1.5),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            var boxC1Prov = MiteredOffsetProvenance.ComputeWithProvenance(boxC1Op, out bool boxC1Ok);
            Assert.True(boxC1Ok && boxC1Prov.Captured && boxC1Prov.CornerClasses != null);
            Assert.Equal(0, boxC1Prov.CornerOverlapSlabTris);
            Assert.Equal(8, boxC1Prov.CornerClasses.CornerCountByClass[(int)OffsetCornerClass.Tier1]);
            AssertCornerClassConservation(boxC1Prov, "Box_Out_C1");
        }

        static void AssertCornerClassConservation(MiteredOffsetProvenance.ProvenanceReport prov, string label)
        {
            var cls = prov.CornerClasses;
            Assert.NotNull(cls);
            int sumCorners = 0;
            long sumSlab = 0;
            long sumAll = 0;
            for (int c = 0; c < CornerClassificationReport.ClassCount; ++c) {
                sumCorners += cls.CornerCountByClass[c];
                sumSlab += cls.CornerSlabPiecesByClass[c];
                sumAll += cls.AllCornerPiecesByClass[c];
            }
            Assert.Equal(prov.CornerPolyCount, sumCorners);
            Assert.Equal(cls.TotalCornerSlabPieces, sumSlab);
            Assert.Equal(cls.TotalAllCornerPieces, sumAll);

            const int kOuter = (int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter;
            const int kSlab = (int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab;
            long expectedSlab = prov.UnsplitPiecesByKind[kSlab];
            for (int k = 0; k < MiteredOffsetProvenance.KindCount; ++k)
                expectedSlab += prov.PairAttributedPieces(k, kSlab);
            Assert.Equal(expectedSlab, sumSlab);

            long expectedAll = prov.UnsplitPiecesByKind[kOuter] + prov.UnsplitPiecesByKind[kSlab];
            for (int a = 0; a < MiteredOffsetProvenance.KindCount; ++a) {
                for (int b = a; b < MiteredOffsetProvenance.KindCount; ++b) {
                    if (a == kOuter || b == kOuter || a == kSlab || b == kSlab)
                        expectedAll += prov.AttributedPiecesByPair[a, b];
                }
            }
            Assert.Equal(expectedAll, sumAll);
            Assert.Contains("cornerClasses", prov.FormatSummary(label));
        }

        [Fact]
        public void ExactVoronoiCone_ExactBigIntegerClassification_CertifiesSaddlesAndBoxCorners()
        {
            // 1. Smooth hyperbolic saddle z = 0.2*(x^2 - y^2) at (0,0,0): (+/-1, 0, +0.2) and (0, +/-1, -0.2).
            //    P_v = {q : u_i . q <= 0} must be exactly {0} with a verified Farkas dual certificate.
            var saddleVecs = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 0, 0.2)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, 0, 0.2)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 1, -0.2)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, -1, -0.2))
            };
            var saddleRes = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                saddleVecs, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.Equal(3, saddleRes.Rank);
            Assert.True(saddleRes.IsZeroOnly);
            Assert.True(saddleRes.FarkasCertified);
            Assert.False(saddleRes.HasStrictInterior);
            Assert.False(saddleRes.HasPositiveSideRay);

            // 2. Centrally-symmetric 3-antiparallel-pair saddle (size-6 minimal positive basis).
            var symSaddle = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 0, 0.1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, 0, -0.1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 1, -0.1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, -1, 0.1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 1, 0.3)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, -1, -0.3))
            };
            var symRes = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                symSaddle, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.True(symRes.IsZeroOnly);
            Assert.True(symRes.FarkasCertified);

            // 3. Convex box corner: incident edges along (-1,0,0), (0,-1,0), (0,0,-1); outward normal (+1,+1,+1).
            //    P_v = {q_x >= 0, q_y >= 0, q_z >= 0} has strict interior and positive-side rays.
            var boxVecs = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisX),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisY),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisZ)
            };
            var boxRes = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                boxVecs, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 1, 1)));
            Assert.Equal(3, boxRes.Rank);
            Assert.False(boxRes.IsZeroOnly);
            Assert.True(boxRes.HasStrictInterior);
            Assert.True(boxRes.HasPositiveSideRay);
            Assert.Equal(3, boxRes.ExtremeRayCount);

            // 4. Planar flat vertex: edges all in z=0 plane -> rank 2, subspace ray along +/-z.
            var flatVecs = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisX),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisX),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisY),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisY)
            };
            var flatRes = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                flatVecs, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.Equal(2, flatRes.Rank);
            Assert.False(flatRes.IsZeroOnly);
            Assert.False(flatRes.HasStrictInterior);
            Assert.True(flatRes.HasSubspaceRay);
            Assert.True(flatRes.HasPositiveSideRay);

            // 5. Farkas Case B (size-5 minimal positive basis: 3 coplanar + 2 straddling).
            var caseB = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 0, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, 1, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, -1, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0.25, 0.25, 1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-0.25, 0.25, -1))
            };
            var resB = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                caseB, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.True(resB.IsZeroOnly);
            Assert.True(resB.FarkasCertified);

            // 6. Farkas Case C (size-5: 1 antiparallel pair along z + 3 vectors projecting to a 2D simplex).
            var caseC = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 0, 1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 0, -1)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 0, 0.25)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, 1, 0.5)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, -1, -0.5))
            };
            var resC = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                caseC, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.True(resC.IsZeroOnly);
            Assert.True(resC.FarkasCertified);

            // 7. Boundary-only non-zero cone (rank 3, 1D ray along +z, no strict interior) and opposite-side-only cone.
            var bndOnly = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(1, 0, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, 0, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 1, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, -1, 0)),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(0, 0, -1))
            };
            var resBndPos = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                bndOnly, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisZ));
            Assert.False(resBndPos.IsZeroOnly);
            Assert.False(resBndPos.HasStrictInterior);
            Assert.True(resBndPos.HasPositiveSideRay);
            var resBndOpp = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                bndOnly, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisZ));
            Assert.False(resBndOpp.IsZeroOnly);
            Assert.False(resBndOpp.HasPositiveSideRay);

            // 8. Rank-2 cone with strict interior & in-plane sideNormal, and rank-1 antiparallel plane cone.
            var rank2Wedge = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisX),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisY)
            };
            var resR2InPlane = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                rank2Wedge, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(-1, -1, 0)));
            Assert.Equal(2, resR2InPlane.Rank);
            Assert.True(resR2InPlane.HasStrictInterior);
            Assert.True(resR2InPlane.HasPositiveSideRay);

            var rank1Line = new[] {
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisX),
                MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(-Vector3d.AxisX)
            };
            var resR1 = MiteredOffsetC1Spike.ClassifyVoronoiConeExact(
                rank1Line, MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(Vector3d.AxisX));
            Assert.Equal(1, resR1.Rank);
            Assert.False(resR1.HasStrictInterior);
            Assert.False(resR1.HasPositiveSideRay);

            Assert.Throws<ArgumentException>(() => MiteredOffsetC1Spike.ExactVec3.FromDoubleExact(new Vector3d(double.NaN, 0, 0)));
        }

        [Fact]
        public void ExactRationalPoly_ArithmeticAndExactVolume_MatchesAnalyticalValues()
        {
            var rHalf = MiteredOffsetC1Spike.BigRat.FromDouble(0.5);
            var rQuarter = MiteredOffsetC1Spike.BigRat.FromDouble(0.25);
            Assert.Equal(new MiteredOffsetC1Spike.BigRat(3, 4), rHalf + rQuarter);
            Assert.Equal(new MiteredOffsetC1Spike.BigRat(1, 4), rHalf - rQuarter);
            Assert.Equal(new MiteredOffsetC1Spike.BigRat(1, 8), rHalf * rQuarter);
            Assert.Equal(MiteredOffsetC1Spike.BigRat.FromInt(2), rHalf / rQuarter);
            Assert.Equal(0.75, (rHalf + rQuarter).ToDouble(), 15);
            Assert.Throws<DivideByZeroException>(() => rHalf / MiteredOffsetC1Spike.BigRat.Zero);
            Assert.Throws<ArgumentException>(() => MiteredOffsetC1Spike.BigRat.FromDouble(double.NaN));

            // [-1, 1]^3 has exact volume 8.
            var box = MiteredOffsetC1Spike.ExactRatPoly.CreateBox(MiteredOffsetC1Spike.BigRat.One);
            Assert.Equal(MiteredOffsetC1Spike.BigRat.FromInt(8), box.ExactVolume());

            // Clipping [-1, 1]^3 by x + y + z <= 0 cuts exact volume in half -> 4.
            var diagN = new MiteredOffsetC1Spike.RatVec3(
                MiteredOffsetC1Spike.BigRat.One,
                MiteredOffsetC1Spike.BigRat.One,
                MiteredOffsetC1Spike.BigRat.One);
            Assert.Equal(0, box.ClassifySide(diagN, MiteredOffsetC1Spike.BigRat.Zero));
            Assert.True(box.Clip(diagN, MiteredOffsetC1Spike.BigRat.Zero, 10));
            Assert.Equal(MiteredOffsetC1Spike.BigRat.FromInt(4), box.ExactVolume());
            Assert.Equal(-1, box.ClassifySide(diagN, MiteredOffsetC1Spike.BigRat.Zero));
            Assert.True(box.HasFaceWithTag(10));

            // Standard 3-simplex { x >= 0, y >= 0, z >= 0, x + y + z <= 1 } has exact volume 1/6.
            var simp = MiteredOffsetC1Spike.ExactRatPoly.CreateBox(MiteredOffsetC1Spike.BigRat.One);
            Assert.True(simp.Clip(new MiteredOffsetC1Spike.RatVec3(MiteredOffsetC1Spike.BigRat.MinusOne, MiteredOffsetC1Spike.BigRat.Zero, MiteredOffsetC1Spike.BigRat.Zero), MiteredOffsetC1Spike.BigRat.Zero, 1));
            Assert.True(simp.Clip(new MiteredOffsetC1Spike.RatVec3(MiteredOffsetC1Spike.BigRat.Zero, MiteredOffsetC1Spike.BigRat.MinusOne, MiteredOffsetC1Spike.BigRat.Zero), MiteredOffsetC1Spike.BigRat.Zero, 2));
            Assert.True(simp.Clip(new MiteredOffsetC1Spike.RatVec3(MiteredOffsetC1Spike.BigRat.Zero, MiteredOffsetC1Spike.BigRat.Zero, MiteredOffsetC1Spike.BigRat.MinusOne), MiteredOffsetC1Spike.BigRat.Zero, 3));
            Assert.True(simp.Clip(diagN, MiteredOffsetC1Spike.BigRat.One, 4));
            Assert.Equal(new MiteredOffsetC1Spike.BigRat(1, 6), simp.ExactVolume());
        }

        [Fact]
        public void AurenhammerWalzl_WaveSheetSaddles_SatisfiesExactLatticeInvariants()
        {
            // Fast 4-patch dyadic saddle checks full legacy comparison + exact Aurenhammer-Walzl invariants + determinism.
            var dyadicSaddle = new DMesh3();
            int vc = dyadicSaddle.AppendVertex(Vector3d.Zero);
            int p0 = dyadicSaddle.AppendVertex(new Vector3d(1.0, 0.0, 0.25));
            int p1 = dyadicSaddle.AppendVertex(new Vector3d(0.0, 1.0, -0.25));
            int p2 = dyadicSaddle.AppendVertex(new Vector3d(-1.0, 0.0, 0.25));
            int p3 = dyadicSaddle.AppendVertex(new Vector3d(0.0, -1.0, -0.25));
            dyadicSaddle.AppendTriangle(vc, p0, p1);
            dyadicSaddle.AppendTriangle(vc, p1, p2);
            dyadicSaddle.AppendTriangle(vc, p2, p3);
            dyadicSaddle.AppendTriangle(vc, p3, p0);

            var dyadicRows = MiteredOffsetC1Spike.RunWaveSheet24FourFillExperiment(
                dyadicSaddle, targetCount: 1, includeLegacyComparison: true, skipUnusedAboveC1: true);
            Assert.Single(dyadicRows);
            foreach (var r in dyadicRows) {
                Assert.True(r.InvariantsOk, $"Exact lattice invariants failed on dyadic v={r.VertexId} side={r.Side}");
                Assert.True(r.RadialVisOk, $"Exact radial visibility failed on dyadic v={r.VertexId} side={r.Side}");
                Assert.True(r.SigmaMinContainsDBall, $"d-ball must lie inside Sigma^- on dyadic v={r.VertexId} side={r.Side}");
                Assert.True(r.SigmaMinContainsAllPrismsAndWedges, $"Sigma^- missed prisms/wedges on dyadic v={r.VertexId}");
                Assert.True(r.VolSigmaMaxMinusSigmaMin.Sign >= 0);
                Assert.True(r.VolSigmaMinAboveC1.Sign >= 0);
                Assert.True(r.SigmaMinCells <= r.SigmaMaxCells);
                Assert.True(r.VolOldMinusSigmaMin.Sign >= 0);
                Assert.True(r.VolSigmaMinMinusOld.Sign >= 0);
            }

            // Determinism check: identical call returns identical exact rational volumes.
            var dyadicRows2 = MiteredOffsetC1Spike.RunWaveSheet24FourFillExperiment(
                dyadicSaddle, targetCount: 1, includeLegacyComparison: true, skipUnusedAboveC1: true);
            Assert.Equal(dyadicRows.Count, dyadicRows2.Count);
            for (int i = 0; i < dyadicRows.Count; ++i) {
                Assert.Equal(dyadicRows[i].VertexId, dyadicRows2[i].VertexId);
                Assert.Equal(dyadicRows[i].VolSigmaMaxMinusSigmaMin, dyadicRows2[i].VolSigmaMaxMinusSigmaMin);
                Assert.Equal(dyadicRows[i].VolC1OutsideSigmaMin, dyadicRows2[i].VolC1OutsideSigmaMin);
            }

            // Real curved WaveSheet(4,4) saddle verification (invariants + #2424 cap containment).
            DMesh3 ws4 = MakeOpenWaveSheet(4, 4);
            var rows = MiteredOffsetC1Spike.RunWaveSheet24FourFillExperiment(
                ws4, targetCount: 1, includeLegacyComparison: false, skipUnusedAboveC1: true);
            Assert.Single(rows);
            foreach (var r in rows) {
                Assert.True(r.InvariantsOk, $"Exact lattice invariants failed on v={r.VertexId} side={r.Side}");
                Assert.True(r.RadialVisOk, $"Exact radial visibility failed on v={r.VertexId} side={r.Side}");
                Assert.True(r.SigmaMinContainsDBall, $"d-ball must lie inside Sigma^- on v={r.VertexId} side={r.Side}");
                Assert.True(r.VolSigmaMaxMinusSigmaMin.Sign >= 0);
                Assert.True(r.VolSigmaMinAboveC1.Sign >= 0);
                Assert.True(r.SigmaMinCells <= r.SigmaMaxCells);
            }
        }

        [Fact]
        public void BisectorCap2424_ExactWeldAudit_MatchesProductionAndBoundsDistinctMerges()
        {
            DMesh3 ws8 = MakeOpenWaveSheet(8, 8);
            var audit = MiteredOffsetC1Spike.RunBisectorCapAuditOnCase(
                "WaveSheet8x8_DS", ws8, MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0);
            Assert.False(audit.IsClosed);
            Assert.False(audit.Mesh2424Engaged);
            Assert.Equal(0, audit.ExactDegenerateCuts);
            Assert.Equal(62, audit.DirectSaddleCalls);
            Assert.Equal(18, audit.DirectSaddleSucceeded);
            Assert.True(audit.PhaseAWeldCalls > 0);
            Assert.True(audit.PhaseATotalMerges > 0);
            Assert.True(audit.PhaseADistinctMerges > 0);
            Assert.True(audit.PhaseAMaxDistinctDist < 1e-12,
                $"Expected all distinct-point welds to be sub-1e-12 ULP splits, got {audit.PhaseAMaxDistinctDist:E3}");
        }
    }
}
