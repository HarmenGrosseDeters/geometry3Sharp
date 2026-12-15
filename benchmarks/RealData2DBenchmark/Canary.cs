using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using g3.Clipper2;
using gs;

namespace RealData2DBenchmark
{
    public static class Canary
    {
        private static void Check(bool cond, string label, List<string> errors)
        {
            if (!cond) errors.Add(label);
            Console.WriteLine($"  [{(cond ? "PASS" : "FAIL")}] {label}");
        }

        private static double PolygonSignedAreaDouble(IReadOnlyList<GeneralPolygon2d> polys)
        {
            double sum = 0.0;
            foreach (var gp in polys)
                sum += gp.Area;
            return sum;
        }

        public static int RunCanary()
        {
            Console.WriteLine("=== Canary: SteppedHollowTower Exact Verification ===");
            var errors = new List<string>();
            var sw = Stopwatch.StartNew();

            DMesh3 tower = Generators.BuildSteppedHollowTower();
            string cleanReason = MeshRobustRepair.NotCleanReason(tower, true);
            Check(cleanReason == "", $"Procedural SteppedHollowTower NotCleanReason == \"\" (got \"{cleanReason}\")", errors);
            Check(tower.IsClosed(), "SteppedHollowTower IsClosed == true", errors);

            // 1. Slice z = 5.0 (outer [-10,10]^2 minus hole [-4,4]^2, area = 336.0)
            SliceCase s5 = Generators.ExtractSlice(tower, 5.0, "z=5", false);
            Check(s5.RawLoops.Count == 2 && !s5.HasOpenPaths && !s5.HasRawCrossings,
                $"Slice z=5 extracted 2 clean loops, 0 open paths, 0 raw crossings (loops={s5.RawLoops.Count}, open={s5.OpenSegments.Count})", errors);
            Check(s5.ClipperResolveResult != null && s5.ClipperResolveResult.Ok,
                "Clipper2 resolve slice z=5 Ok", errors);
            if (s5.ClipperResolveResult != null && s5.ClipperResolveResult.Ok)
            {
                var rep = ExactOracles.VerifyClipper2(s5.ResolvedPolygons);
                Check(rep.Ok, $"VerifyClipper2 slice z=5 (failures={string.Join("; ", rep.Failures)})", errors);
                Check(s5.ResolvedPolygons.Count == 1 && s5.ResolvedPolygons[0].Holes.Count == 1,
                    $"Slice z=5 has 1 outer + 1 hole (got {s5.ResolvedPolygons.Count} outer, {s5.ResolvedPolygons[0].Holes.Count} hole)", errors);
                double area5 = PolygonSignedAreaDouble(s5.ResolvedPolygons);
                Check(Math.Abs(area5 - 336.0) <= 1e-9, $"Slice z=5 exact area == 336.0 (got {area5:R})", errors);
            }

            // 2. Slice z = 15.0 (outer [-6,6]^2 minus hole [-4,4]^2, area = 80.0)
            SliceCase s15 = Generators.ExtractSlice(tower, 15.0, "z=15", false);
            Check(s15.ClipperResolveResult != null && s15.ClipperResolveResult.Ok, "Clipper2 resolve slice z=15 Ok", errors);
            if (s15.ClipperResolveResult != null && s15.ClipperResolveResult.Ok)
            {
                var rep = ExactOracles.VerifyClipper2(s15.ResolvedPolygons);
                Check(rep.Ok, $"VerifyClipper2 slice z=15 (failures={string.Join("; ", rep.Failures)})", errors);
                double area15 = PolygonSignedAreaDouble(s15.ResolvedPolygons);
                Check(Math.Abs(area15 - 80.0) <= 1e-9, $"Slice z=15 exact area == 80.0 (got {area15:R})", errors);
            }

            // 3. Vertex-level slice z = 10.0 (coplanar shoulder plane)
            SliceCase s10 = Generators.ExtractSlice(tower, 10.0, "z=10_vtx", true);
            if (s10.ClipperResolveResult != null && s10.ClipperResolveResult.Ok)
            {
                var rep = ExactOracles.VerifyClipper2(s10.ResolvedPolygons);
                Check(rep.Ok, $"VerifyClipper2 vertex-level slice z=10 (failures={string.Join("; ", rep.Failures)})", errors);
            }

            // 4. Clipper2 Offsets on z = 5.0 slice
            if (s5.ResolvedPolygons.Count == 1)
            {
                var miterPlus1 = Clipper2Polygons.Offset(s5.ResolvedPolygons, +1.0, new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 4.0 });
                Check(miterPlus1.Ok && ExactOracles.VerifyClipper2(miterPlus1.Polygons).Ok && Math.Abs(miterPlus1.Area - 448.0) <= 1e-6,
                    $"Clipper2 Offset +1.0 Miter area == 448.0 (ok={miterPlus1.Ok}, area={miterPlus1.Area:R})", errors);

                var miterMinus1 = Clipper2Polygons.Offset(s5.ResolvedPolygons, -1.0, new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 4.0 });
                Check(miterMinus1.Ok && ExactOracles.VerifyClipper2(miterMinus1.Polygons).Ok && Math.Abs(miterMinus1.Area - 224.0) <= 1e-6,
                    $"Clipper2 Offset -1.0 Miter area == 224.0 (ok={miterMinus1.Ok}, area={miterMinus1.Area:R})", errors);

                var miterCollapse = Clipper2Polygons.Offset(s5.ResolvedPolygons, -3.0, new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 4.0 });
                Check(miterCollapse.Ok && ExactOracles.VerifyClipper2(miterCollapse.Polygons).Ok && miterCollapse.Polygons.Count == 0,
                    $"Clipper2 Offset -3.0 collapses cleanly to 0 polygons (ok={miterCollapse.Ok}, count={miterCollapse.Polygons?.Count})", errors);

                var roundPlus1 = Clipper2Polygons.Offset(s5.ResolvedPolygons, +1.0, new Clipper2Options { JoinType = JoinType.Round });
                Check(roundPlus1.Ok && ExactOracles.VerifyClipper2(roundPlus1.Polygons).Ok,
                    $"Clipper2 Offset +1.0 Round exact check (ok={roundPlus1.Ok})", errors);

                var bevelMinus1 = Clipper2Polygons.Offset(s5.ResolvedPolygons, -1.0, new Clipper2Options { JoinType = JoinType.Bevel });
                Check(bevelMinus1.Ok && ExactOracles.VerifyClipper2(bevelMinus1.Polygons).Ok,
                    $"Clipper2 Offset -1.0 Bevel exact check (ok={bevelMinus1.Ok})", errors);

                // 2^k scale bit identity on Offset +1.0 Round & Miter
                double sp = 1024.0, sn = 1.0 / 1024.0;
                var scaledUp = Generators.ScalePolygons(s5.ResolvedPolygons, sp);
                var scaledDn = Generators.ScalePolygons(s5.ResolvedPolygons, sn);
                var rUp = Clipper2Polygons.Offset(scaledUp, +1.0 * sp, new Clipper2Options { JoinType = JoinType.Round });
                var rDn = Clipper2Polygons.Offset(scaledDn, +1.0 * sn, new Clipper2Options { JoinType = JoinType.Round });
                Check(rUp.Ok && rDn.Ok &&
                      ExactOracles.CheckScaleBitIdentity(roundPlus1.Polygons, rUp.Polygons, sp) &&
                      ExactOracles.CheckScaleBitIdentity(roundPlus1.Polygons, rDn.Polygons, sn),
                    "Clipper2 Offset Round 2^k bit identity (2^-10 and 2^10)", errors);
            }

            // 5. Clipper2 Booleans between z = 5.0 (336) and z = 15.0 (80)
            if (s5.ResolvedPolygons.Count == 1 && s15.ResolvedPolygons.Count == 1)
            {
                void CheckBool(ClipType op, double expectedArea)
                {
                    var br = Clipper2Polygons.Boolean(op, s5.ResolvedPolygons, s15.ResolvedPolygons);
                    var v = ExactOracles.VerifyClipper2(br.Polygons);
                    Check(br.Ok && v.Ok && Math.Abs(br.Area - expectedArea) <= 1e-6,
                        $"Clipper2 Boolean {op} area == {expectedArea} (ok={br.Ok}, area={br.Area:R}, err={string.Join("; ", v.Failures)})", errors);
                }
                CheckBool(ClipType.Union, 336.0);
                CheckBool(ClipType.Intersection, 80.0);
                CheckBool(ClipType.Difference, 256.0);
                CheckBool(ClipType.Xor, 256.0);

                var dBase = Clipper2Polygons.Difference(s5.ResolvedPolygons, s15.ResolvedPolygons);
                double sp = 1024.0;
                var dUp = Clipper2Polygons.Difference(Generators.ScalePolygons(s5.ResolvedPolygons, sp), Generators.ScalePolygons(s15.ResolvedPolygons, sp));
                Check(dBase.Ok && dUp.Ok && ExactOracles.CheckScaleBitIdentity(dBase.Polygons, dUp.Polygons, sp),
                    "Clipper2 Difference 2^10 bit identity", errors);
            }

            // 6. Silhouettes (+Z and tilted (1,2,3))
            SilhouetteCase silZ = Generators.ExtractSilhouette(tower, Vector3d.AxisZ, "sil_z");
            var silZUnion = Clipper2Polygons.BooleanPaths(ClipType.Union, silZ.FrontTriangles, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero });
            Check(silZUnion.Ok && ExactOracles.VerifyClipper2(silZUnion.Polygons).Ok && Math.Abs(silZUnion.Area - 336.0) <= 1e-6,
                $"Silhouette +Z Clipper2 Union area == 336.0 (ok={silZUnion.Ok}, area={silZUnion.Area:R})", errors);

            SilhouetteCase silT = Generators.ExtractSilhouette(tower, new Vector3d(1, 2, 3), "sil_tilted");
            var silTUnion = Clipper2Polygons.BooleanPaths(ClipType.Union, silT.FrontTriangles, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero });
            Check(silTUnion.Ok && ExactOracles.VerifyClipper2(silTUnion.Polygons).Ok && silTUnion.Area > 0,
                $"Silhouette tilted (1,2,3) Clipper2 Union valid (ok={silTUnion.Ok}, area={silTUnion.Area:R})", errors);

            // 7. DelaunayMesh2 + 2^k bit identity
            var dtPts = new List<Vector2d>(s5.ClipperCdtInput.Points);
            dtPts.Add(new Vector2d(0, 0));
            var dt = new DelaunayMesh2();
            var dtRes = dt.Compute(dtPts);
            var dtRep = ExactOracles.VerifyDelaunay(dtPts, dtRes.Mesh);
            Check(dtRes.Status == Triangulation2Status.Success && dtRep.Ok,
                $"DelaunayMesh2 canary (status={dtRes.Status}, err={string.Join("; ", dtRep.Failures)})", errors);
            var dtUp = new DelaunayMesh2().Compute(Generators.ScalePoints(dtPts, 1024.0));
            var dtDn = new DelaunayMesh2().Compute(Generators.ScalePoints(dtPts, 1.0 / 1024.0));
            Check(ExactOracles.CheckScaleBitIdentity(dtRes.Mesh, dtUp.Mesh, 1024.0) &&
                  ExactOracles.CheckScaleBitIdentity(dtRes.Mesh, dtDn.Mesh, 1.0 / 1024.0),
                "DelaunayMesh2 2^k bit identity (2^-10 and 2^10)", errors);

            // 8. ConstrainedDelaunayMesh2 (Raw, Clipper, Silhouettes) + 2^k bit identity
            var cdtRaw = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(s5.RawCdtInput);
            var cdtRawRep = ExactOracles.VerifyCdt(s5.RawCdtInput, cdtRaw.Mesh, true, false, false, true);
            Check(cdtRaw.Status == Triangulation2Status.Success && cdtRawRep.Ok,
                $"CDT slice z=5 exact + area parity (status={cdtRaw.Status}, err={string.Join("; ", cdtRawRep.Failures)})", errors);

            var cdtUp = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(Generators.ScaleInput(s5.RawCdtInput, 1024.0));
            var cdtDn = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(Generators.ScaleInput(s5.RawCdtInput, 1.0 / 1024.0));
            Check(ExactOracles.CheckScaleBitIdentity(cdtRaw.Mesh, cdtUp.Mesh, 1024.0) &&
                  ExactOracles.CheckScaleBitIdentity(cdtRaw.Mesh, cdtDn.Mesh, 1.0 / 1024.0),
                "CDT exact 2^k bit identity (2^-10 and 2^10)", errors);

            var cdtSilT = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(silT.EdgeCdtInput);
            var cdtSilTRep = ExactOracles.VerifyCdt(silT.EdgeCdtInput, cdtSilT.Mesh, false, false, silT.HasEdgeCrossings, false);
            Check(cdtSilT.Status == Triangulation2Status.Success && cdtSilTRep.Ok,
                $"CDT tilted silhouette edges (status={cdtSilT.Status}, err={string.Join("; ", cdtSilTRep.Failures)})", errors);

            // 9. SnapRounding2 via CDT (Binary + 2^k, Decimal native + UTM, Wedge + Snap)
            double snapW = 1.0 / 16.0;
            var snapBin = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, SnapTolerance = snapW }.Compute(silT.EdgeCdtInput);
            var snapBinCdtRep = ExactOracles.VerifyCdt(silT.EdgeCdtInput, snapBin.Mesh, false, true, silT.HasEdgeCrossings, false);
            var snapBinTopRep = ExactOracles.VerifySnapRoundingTopology(snapBin.Mesh, snapW, -1, silT.EdgeCdtInput.Points, false);
            Check(snapBin.Status == Triangulation2Status.Success && snapBinCdtRep.Ok && snapBinTopRep.Ok,
                $"SnapRounding2 binary on tilted silhouette (status={snapBin.Status}, cdt={string.Join("; ", snapBinCdtRep.Failures)}, srr={string.Join("; ", snapBinTopRep.Failures)})", errors);

            var snapUp = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, SnapTolerance = snapW * 1024.0 }.Compute(Generators.ScaleInput(silT.EdgeCdtInput, 1024.0));
            var snapDn = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, SnapTolerance = snapW / 1024.0 }.Compute(Generators.ScaleInput(silT.EdgeCdtInput, 1.0 / 1024.0));
            Check(ExactOracles.CheckScaleBitIdentity(snapBin.Mesh, snapUp.Mesh, 1024.0) &&
                  ExactOracles.CheckScaleBitIdentity(snapBin.Mesh, snapDn.Mesh, 1.0 / 1024.0),
                "SnapRounding2 binary 2^k bit identity (2^-10 and 2^10)", errors);

            var normInput = Generators.NormalizeInput(silT.EdgeCdtInput, 100.0, Vector2d.Zero, out _);
            var snapDec = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, OutputDecimalPlaces = 2 }.Compute(normInput);
            var snapDecTop = ExactOracles.VerifySnapRoundingTopology(snapDec.Mesh, 0.01, 2, normInput.Points, false);
            var snapDecCdt = ExactOracles.VerifyCdt(normInput, snapDec.Mesh, false, true, true, false);
            Check(snapDec.Status == Triangulation2Status.Success && snapDecTop.Ok && snapDecCdt.Ok,
                $"SnapRounding2 OutputDecimalPlaces=2 normalized (status={snapDec.Status}, srr={string.Join("; ", snapDecTop.Failures)})", errors);

            var utmInput = Generators.NormalizeInput(silT.EdgeCdtInput, 100.0, new Vector2d(632117.25, 5712043.5), out _);
            var snapUtm = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, OutputDecimalPlaces = 2 }.Compute(utmInput);
            var snapUtmTop = ExactOracles.VerifySnapRoundingTopology(snapUtm.Mesh, 0.01, 2, utmInput.Points, false);
            var snapUtmCdt = ExactOracles.VerifyCdt(utmInput, snapUtm.Mesh, false, true, true, false);
            Check(snapUtm.Status == Triangulation2Status.Success && snapUtmTop.Ok && snapUtmCdt.Ok,
                $"SnapRounding2 OutputDecimalPlaces=2 UTM (status={snapUtm.Status}, srr={string.Join("; ", snapUtmTop.Failures)})", errors);

            var snapWedge = new ConstrainedDelaunayMesh2 { ResolveCrossings = true, SnapTolerance = snapW, WedgeTolerance = 2.0 * snapW }.Compute(silT.EdgeCdtInput);
            var snapWedgeTop = ExactOracles.VerifySnapRoundingTopology(snapWedge.Mesh, snapW, -1, silT.EdgeCdtInput.Points, true);
            var snapWedgeCdt = ExactOracles.VerifyCdt(silT.EdgeCdtInput, snapWedge.Mesh, false, true, silT.HasEdgeCrossings, false);
            Check(snapWedge.Status == Triangulation2Status.Success && snapWedgeTop.Ok && snapWedgeCdt.Ok,
                $"SnapRounding2 + WedgeTolerance on tilted silhouette (status={snapWedge.Status}, srr={string.Join("; ", snapWedgeTop.Failures)})", errors);

            sw.Stop();
            Console.WriteLine($"Canary finished in {sw.ElapsedMilliseconds} ms: {errors.Count} failure(s).");
            return errors.Count == 0 ? 0 : 1;
        }

        public static int RunOracleSelfTest()
        {
            Console.WriteLine("=== Oracle Self-Test: Mutant Kills & Zero-False-Positive Controls ===");
            var errors = new List<string>();

            void ExpectCatch(string name, OracleReport rep, string expectedKind)
            {
                bool killed = !rep.Ok && rep.FailureKinds.Contains(expectedKind);
                Check(killed, $"Mutant killed [{name}] expected={expectedKind} got=[{string.Join(",", rep.FailureKinds)}]", errors);
            }

            // 0. Near-collinear #2666 sliver regression guard for FilteredDelaunayViolation
            {
                bool sliverAllMatch = true;
                var testCases = new[]
                {
                    (new Vector2d(0, 0), new Vector2d(1e8, 0), new Vector2d(1e8 + 1.0, 1e-8), new Vector2d(-1e12, 0)),
                    (new Vector2d(0, 0), new Vector2d(1e8, 1e8), new Vector2d(2e8, 2e8 + 1e-7), new Vector2d(5e7, 5e7 + 1.0)),
                    (new Vector2d(0, 0), new Vector2d(1e-75, 0), new Vector2d(2e-75, 1e-85), new Vector2d(1e-75, -1e-75)),
                    (new Vector2d(0, 0), new Vector2d(1e75, 0), new Vector2d(2e75, 1e65), new Vector2d(1e75, 1.0)),
                    (new Vector2d(0, 0), new Vector2d(1e-160, 0), new Vector2d(0, 1e-160), new Vector2d(1.0, 0)),
                    (new Vector2d(Math.ScaleB(1.0, -540), 0.0),
                     new Vector2d(Math.ScaleB(3.0, 228), Math.ScaleB(3.0 - Math.ScaleB(1.0, -10), -535)),
                     new Vector2d(Math.ScaleB(1.0, 229), Math.ScaleB(1.0 + Math.ScaleB(1.0, -10), -535)),
                     new Vector2d(0.0, 0.0))
                };
                foreach (var (a, b, c, d) in testCases)
                {
                    bool filt = ExactMath.FilteredDelaunayViolation(a, b, c, d);
                    int eo = ExactMath.ExactOrient(a, b, c);
                    int ei = ExactMath.ExactInCircle(a, b, c, d);
                    bool exact = eo != 0 && (eo > 0 ? ei > 0 : ei < 0);
                    if (filt != exact) sliverAllMatch = false;
                }
                Check(sliverAllMatch, "#2666 FilteredDelaunayViolation matches exact BigInteger on extreme slivers/scales", errors);
            }

            // 1. Delaunay mutants on non-cocircular rhombus (-10,0),(0,-1),(10,0),(0,1)
            {
                var sqPts = new[] { new Vector2d(-10, 0), new Vector2d(0, -1), new Vector2d(10, 0), new Vector2d(0, 1) };
                int[] i2v = { 0, 1, 2, 3 };
                // Valid diagonal is (1, 3): circumcircle of (-10,0),(0,-1),(0,1) reaches x<=+0.1, outside (10,0).
                var validTris = new[] { new Index3i(0, 1, 3), new Index3i(1, 2, 3) };
                var validNbrs = new[] { new Index3i(1, -1, -1), new Index3i(-1, 0, -1) };
                Check(ExactOracles.VerifyDelaunayData(sqPts, sqPts, i2v, validTris, validNbrs).Ok,
                    "DT baseline clean rhombus passes", errors);

                // Bad diagonal (0, 2): circumcircle of (-10,0),(0,-1),(10,0) strictly contains (0,1).
                var badDiagTris = new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) };
                var badDiagNbrs = new[] { new Index3i(-1, 1, -1), new Index3i(-1, -1, 0) };
                ExpectCatch("DT flipped non-Delaunay edge", ExactOracles.VerifyDelaunayData(sqPts, sqPts, i2v, badDiagTris, badDiagNbrs), "DelaunayViolation");

                var cwTri = new[] { new Index3i(0, 3, 1), new Index3i(1, 2, 3) };
                ExpectCatch("DT CW reversed triangle", ExactOracles.VerifyDelaunayData(sqPts, sqPts, i2v, cwTri, validNbrs), "NonPositiveTriangle");

                var badNbr = new[] { new Index3i(-1, -1, -1), new Index3i(-1, 0, -1) };
                ExpectCatch("DT broken neighbour symmetry", ExactOracles.VerifyDelaunayData(sqPts, sqPts, i2v, validTris, badNbr), "AsymmetricNeighbour");

                var movedPts = (Vector2d[])sqPts.Clone();
                movedPts[2] = new Vector2d(10.0 + 1e-12, 0.0);
                ExpectCatch("DT moved input vertex", ExactOracles.VerifyDelaunayData(sqPts, movedPts, i2v, validTris, validNbrs), "MissingOrMovedInputPoint");

                // Overlapping fan mutant: 2 triangles covering overlapping sectors around v0=(0,0)
                var ovPts = new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(1, 2), new Vector2d(0, 2), new Vector2d(1.5, 1.5) };
                int[] ovMap = { 0, 1, 2, 3, 4 };
                var ovTris = new[] { new Index3i(0, 1, 2), new Index3i(0, 4, 3) };
                var ovNbrs = new[] { new Index3i(-1, -1, -1), new Index3i(-1, -1, -1) };
                ExpectCatch("DT overlapping fan sectors", ExactOracles.VerifyDelaunayData(ovPts, ovPts, ovMap, ovTris, ovNbrs), "OverlappingVertexFan");

                // Non-convex hull dent mutant: reflex notch on quad without hull edge
                var dentPts = new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(2, 1), new Vector2d(0, 4) };
                var dentTris = new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) };
                var dentNbrs = new[] { new Index3i(-1, 1, -1), new Index3i(-1, -1, 0) };
                ExpectCatch("DT non-convex hull dent", ExactOracles.VerifyDelaunayData(dentPts, dentPts, i2v, dentTris, dentNbrs), "NonConvexHull");
            }

            // 2. CDT mutants
            {
                // Bounded rhombus (-10,0),(0,-1),(10,0),(0,1) with required constrained diagonal (0,2) violating Delaunay
                var cdtPts = new[] { new Vector2d(-10, 0), new Vector2d(0, -1), new Vector2d(10, 0), new Vector2d(0, 1) };
                var input = new ConstrainedMesh2Input();
                input.Points.AddRange(cdtPts);
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false));
                input.Segments.Add(new Mesh2Segment(0, 2));

                var tris = new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) };
                var nbrs = new[] { new Index3i(-1, 1, -1), new Index3i(-1, -1, 0) };
                Mesh2Subsegment S(int a, int b) => new Mesh2Subsegment { A = a, B = b };
                var validSubs = new[] { S(0, 1), S(1, 2), S(2, 3), S(3, 0), S(0, 2) };
                Check(ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, tris, nbrs, validSubs, true, false, false, true).Ok,
                    "CDT baseline valid constrained diagonal passes", errors);

                var missingDiagSubs = new[] { S(0, 1), S(1, 2), S(2, 3), S(3, 0) };
                ExpectCatch("CDT missing interior constraint segment",
                    ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, tris, nbrs, missingDiagSubs, true, false, false, true),
                    "MissingConstraintChain");

                ExpectCatch("CDT non-constrained Delaunay violation",
                    ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, tris, nbrs, missingDiagSubs, true, false, false, true),
                    "CdtDelaunayViolation");

                var missingBndSub = new[] { S(0, 1), S(1, 2), S(2, 3), S(0, 2) };
                ExpectCatch("CDT unconstrained boundary edge",
                    ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, tris, nbrs, missingBndSub, true, false, false, true),
                    "BoundaryNotConstrained");

                var areaBadTris = new[] { new Index3i(0, 1, 2) }; // half area missing
                var areaBadNbrs = new[] { new Index3i(-1, -1, -1) };
                ExpectCatch("CDT wrong area parity (dropped triangle/hole)",
                    ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, areaBadTris, areaBadNbrs, new[] { S(0, 1), S(1, 2), S(0, 2) }, true, false, false, true),
                    "AreaParityMismatch");

                var crossingSubs = new[] { S(0, 1), S(1, 2), S(2, 3), S(3, 0), S(0, 2), S(1, 3) };
                ExpectCatch("CDT crossing subsegments",
                    ExactOracles.VerifyCdtData(input, cdtPts, new[] { 0, 1, 2, 3 }, tris, nbrs, crossingSubs, true, false, false, true),
                    "ProperCrossing");

                // CdtCrossingTubeTooWide: crossing vertex displaced by 3.0 * autoTol off segment (0,2) must still fail
                double magCdt = 100.0;
                double autoTolCdt = magCdt * ConstrainedDelaunayMesh2.AutoToleranceFactor;
                var driftPts = new[] { new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 100), new Vector2d(0, 100), new Vector2d(50.0, 3.0 * autoTolCdt) };
                var driftIn = new ConstrainedMesh2Input();
                driftIn.Points.AddRange(driftPts.Take(4));
                driftIn.Segments.Add(new Mesh2Segment(0, 1));
                var driftTris = new[] { new Index3i(0, 4, 3), new Index3i(0, 1, 4), new Index3i(1, 2, 4), new Index3i(2, 3, 4) };
                var driftNbrs = new[] { new Index3i(2, -1, 1), new Index3i(2, 0, -1), new Index3i(3, 1, -1), new Index3i(0, -1, 2) };
                var driftSubs = new[] { S(0, 4), S(4, 1) };
                ExpectCatch("CDT crossing vertex 3.0*autoTol off segment",
                    ExactOracles.VerifyCdtData(driftIn, driftPts, new[] { 0, 1, 2, 3 }, driftTris, driftNbrs, driftSubs, false, false, true, false),
                    "MissingConstraintChain");

                // CdtNonHairpinDroppedCorner: unused ring corner 10.0*autoTol away from bypass segment must fail even with bypass subsegment
                var nhPts = new[] { new Vector2d(0, 0), new Vector2d(50, 10.0 * autoTolCdt), new Vector2d(100, 0), new Vector2d(50, 100) };
                var nhIn = new ConstrainedMesh2Input();
                nhIn.Points.AddRange(nhPts);
                nhIn.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false));
                var nhTris = new[] { new Index3i(0, 2, 3) };
                var nhNbrs = new[] { new Index3i(-1, -1, -1) };
                var nhSubs = new[] { S(0, 2), S(2, 3), S(3, 0) };
                ExpectCatch("CDT non-hairpin dropped corner 10.0*autoTol off bypass",
                    ExactOracles.VerifyCdtData(nhIn, nhPts, new[] { 0, 1, 2, 3 }, nhTris, nhNbrs, nhSubs, true, false, false, false),
                    "MissingConstraintChain");
            }

            // 3. SnapRounding2 mutants
            {
                double w = 0.25;
                Mesh2Subsegment S(int a, int b) => new Mesh2Subsegment { A = a, B = b };
                // Isolated critical-pixel mutant: segment (0,0.25)-(2,0.50) passes through (0.5, 0.3125) strictly inside pixel (2,1) = [0.375,0.625]x[0.125,0.375] of v2=(0.5,0.25) without intersecting S(2,3).
                var critPts = new[] { new Vector2d(0.0, 0.25), new Vector2d(2.0, 0.50), new Vector2d(0.5, 0.25), new Vector2d(0.5, -0.50) };
                ExpectCatch("SnapRounding2 critical pixel violation",
                    ExactOracles.VerifySnapRoundingData(critPts, new[] { 0, 1, 2, 3 }, new[] { S(0, 1), S(2, 3) }, w, -1, null, true),
                    "CriticalPixelViolation");

                var offGridPts = new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0 + 1e-9, 0.0) };
                ExpectCatch("SnapRounding2 vertex off binary grid",
                    ExactOracles.VerifySnapRoundingData(offGridPts, new[] { 0, 1 }, new[] { S(0, 1) }, w, -1, null, true),
                    "OffSnapGrid");

                double utmX = 632117.25 + 1e-6;
                var badDecPts = new[] { new Vector2d(utmX, 5712043.5), new Vector2d(632118.25, 5712043.5) };
                ExpectCatch("SnapRounding2 UTM decimal 2-place drift",
                    ExactOracles.VerifySnapRoundingData(badDecPts, new[] { 0, 1 }, new[] { S(0, 1) }, 0.01, 2, null, true),
                    "NotDecimalGridAligned");

                // Decimal grid corner-grazing positive controls (Model 48495 & 1411696 pilot regression):
                // Segment passes strictly through integer pixel corner and only grazes double box by 0.5 ULP because 1/100 is non-dyadic.
                var grazeNormPts = new[] { new Vector2d(13.26, 35.49), new Vector2d(13.27, 35.46), new Vector2d(13.26, 35.47), new Vector2d(13.26, 35.00) };
                var grazeNormRep = ExactOracles.VerifySnapRoundingData(grazeNormPts, new[] { 0, 1, 2, 3 }, new[] { S(0, 1), S(2, 3) }, 0.01, 2, null, true);
                Check(grazeNormRep.Ok, $"Positive control: OutputDecimalPlaces=2 corner-grazing segment passes ({string.Join("; ", grazeNormRep.Failures)})", errors);
                var grazeUtmPts = new[] { new Vector2d(632092.22, 5712093.33), new Vector2d(632092.25, 5712093.32), new Vector2d(632092.24, 5712093.33), new Vector2d(632092.24, 5712093.50) };
                var grazeUtmRep = ExactOracles.VerifySnapRoundingData(grazeUtmPts, new[] { 0, 1, 2, 3 }, new[] { S(0, 1), S(2, 3) }, 0.01, 2, null, true);
                Check(grazeUtmRep.Ok, $"Positive control: OutputDecimalPlaces=2 UTM corner-grazing segment passes ({string.Join("; ", grazeUtmRep.Failures)})", errors);

                // True decimal-grid critical-pixel crossing mutant must still fail!
                var decCritPts = new[] { new Vector2d(0.00, 0.00), new Vector2d(0.04, 0.01), new Vector2d(0.01, 0.00), new Vector2d(0.01, -0.02) };
                ExpectCatch("SnapRounding2 OutputDecimalPlaces=2 true interior pixel crossing",
                    ExactOracles.VerifySnapRoundingData(decCritPts, new[] { 0, 1, 2, 3 }, new[] { S(0, 1), S(2, 3) }, 0.01, 2, null, true),
                    "CriticalPixelViolation");

                // Concentric annulus BuildRawCdtInput regression (462549 pilot regression)
                var outerAnn = new Polygon2d(new[] { new Vector2d(-10, -10), new Vector2d(10, -10), new Vector2d(10, 10), new Vector2d(-10, 10) });
                var innerAnn = new Polygon2d(new[] { new Vector2d(-4, -4), new Vector2d(4, -4), new Vector2d(4, 4), new Vector2d(-4, 4) });
                var annInput = Generators.BuildRawCdtInput(new[] { outerAnn, innerAnn }, Array.Empty<(Vector2d, Vector2d)>());
                var annInputRev = Generators.BuildRawCdtInput(new[] { innerAnn, outerAnn }, Array.Empty<(Vector2d, Vector2d)>());
                Check(annInput.Rings.Count == 2 && !annInput.Rings[0].Hole && annInput.Rings[1].Hole &&
                      annInputRev.Rings.Count == 2 && annInputRev.Rings[0].Hole && !annInputRev.Rings[1].Hole,
                    "Positive control: BuildRawCdtInput annulus classifies outer/hole parity independent of loop order", errors);

                var origIn = new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0) };
                var movedGridOut = new[] { new Vector2d(0.5, 0.0), new Vector2d(1.0, 0.0) };
                ExpectCatch("SnapRounding2 input endpoint shifted outside its pixel",
                    ExactOracles.VerifySnapRoundingData(movedGridOut, new[] { 0, 1 }, new[] { S(0, 1) }, w, -1, origIn, false),
                    "InputEndpointPixelMoved");
            }

            // 4. Clipper2 mutants + positive SinglePointInnerJoin & island-in-hole controls
            {
                GeneralPolygon2d MakeGp(Vector2d[] outer, params Vector2d[][] holes)
                {
                    var gp = new GeneralPolygon2d(new Polygon2d(outer));
                    foreach (var h in holes) gp.AddHole(new Polygon2d(h), false, false);
                    return gp;
                }
                var sq = new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) };
                var holeCw = new[] { new Vector2d(2, 2), new Vector2d(2, 8), new Vector2d(8, 8), new Vector2d(8, 2) };

                // Positive control 1: CW diamond hole touching split CCW outer edge at (5, 0) (SinglePointInnerJoin geometry!)
                var sqSplit = new[] { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) };
                var diamondTouchCw = new[] { new Vector2d(5, 0), new Vector2d(3, 2), new Vector2d(5, 4), new Vector2d(7, 2) };
                var touchRep = ExactOracles.VerifyClipper2(new[] { MakeGp(sqSplit, diamondTouchCw) });
                Check(touchRep.Ok, $"Positive control: Clipper2 CW hole touching CCW outer at 1 vertex passes ({string.Join("; ", touchRep.Failures)})", errors);

                // Positive control 2: CCW island cleanly inside CW hole
                var islandCcw = new[] { new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(4, 6) };
                var islandRep = ExactOracles.VerifyClipper2(new[] { MakeGp(sq, holeCw), MakeGp(islandCcw) });
                Check(islandRep.Ok, $"Positive control: CCW island inside CW hole passes ({string.Join("; ", islandRep.Failures)})", errors);

                ExpectCatch("Clipper2 inverted outer (CW)",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(holeCw) }), "OuterNotCCW");

                var holeCcw = new[] { new Vector2d(2, 2), new Vector2d(8, 2), new Vector2d(8, 8), new Vector2d(2, 8) };
                ExpectCatch("Clipper2 inverted hole (CCW)",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(sq, holeCcw) }), "HoleNotCW");

                var hourglass = new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(4, 6), new Vector2d(6, 6) };
                ExpectCatch("Clipper2 crossing hourglass polygon",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(hourglass) }), "ProperCrossing");

                var foldback = new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(5, 0), new Vector2d(10, 10), new Vector2d(0, 10) };
                ExpectCatch("Clipper2 180-deg collinear foldback spike",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(foldback) }), "CollinearOverlap");

                var outsideHoleCw = new[] { new Vector2d(12, 2), new Vector2d(12, 8), new Vector2d(18, 8), new Vector2d(18, 2) };
                ExpectCatch("Clipper2 hole outside outer ring",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(sq, outsideHoleCw) }), "HoleOutsideOuter");

                var overlappingSq = new[] { new Vector2d(1, 1), new Vector2d(9, 1), new Vector2d(9, 9), new Vector2d(1, 9) };
                ExpectCatch("Clipper2 overlapping polygons (ResultCount==2)",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(sq), MakeGp(overlappingSq) }), "OverlappingResultPolygons");

                var overlapHole1 = new[] { new Vector2d(1, 1), new Vector2d(1, 6), new Vector2d(6, 6), new Vector2d(6, 1) };
                var overlapHole2 = new[] { new Vector2d(4, 4), new Vector2d(4, 9), new Vector2d(9, 9), new Vector2d(9, 4) };
                ExpectCatch("Clipper2 crossing holes",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(sq, overlapHole1, overlapHole2) }), "ProperCrossing");

                var nestedHole2 = new[] { new Vector2d(3, 3), new Vector2d(3, 7), new Vector2d(7, 7), new Vector2d(7, 3) };
                ExpectCatch("Clipper2 overlapping nested holes",
                    ExactOracles.VerifyClipper2(new[] { MakeGp(sq, holeCw, nestedHole2) }), "OverlappingHoles");

                // Bowtie pinch crossing at vertex (5,5) without edge crossing:
                // Two disjoint non-overlapping loops crossing corners at (5,5) -> diamond (5,5)-(0,10)-(10,10) CW inside? Even simpler:
                // Poly 1 CCW corner at (5,5): (0,0)->(10,0)->(5,5) and wait: make two triangles meeting at (5,5) whose sectors interleave:
                // Let poly A have corner at (5,5) with in=(0,4), out=(0,6); Poly B has corner at (5,5) with in=(6,10), out=(6,0) -> (6,0) is outside A's arc, wait no: both are on right!
                // Try A corner: in=(0,0) (-135deg), out=(10,0) (-45deg) -> CCW interior is [315deg..225deg] (270deg, excludes bottom 225..315)!
                // Wait: B corner inside same figure at (5,5): in=(5,10) (90deg), out=(5,0) (270deg)! (90deg) IS inside A's 270deg, (270deg) IS outside A's 270deg -> VertexPinchCrossing!
                var pinchA = new[] { new Vector2d(5, 5), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10), new Vector2d(0, 0) };
                var pinchB = new[] { new Vector2d(5, 5), new Vector2d(5, 0), new Vector2d(6, 0), new Vector2d(5, 10) }; // edges (5,0)-(6,0)-(5,10) don't cross pinchA! Wait: (6,0)-(5,10) crosses (10,10)-(5,5)? Wait make pinchB stay right-outside: wait (5,10) is INSIDE pinchA so edge crosses boundary. Make pinchB only intersect vertex (5,5)? No, two edges crossing at V where BOTH other vertices stay on opposite sides WITHOUT re-crossing must stay inside/outside respectively -> Impossible unless inside contains interior!Wait: for a valid bowtie crossing at V where one corner sits ABOVE/BELOW, if they don't re-cross edges, then at (5,5) in single polygon: triangle1 CCW bottom-left and triangle2 CCW top-right touching at (5,5) have DISJOINT wedges; interleaved wedges happen when two rays alternate around V (`A_out, B_in, A_in, B_out`) which geometrically forces edges inside opposite regions (or one open loop, or inside a hole!). Make `pinchHole` touching `sqSplit` at `(5,0)` with swapped CW->CCW? Or 2-hole crossing INSIDE `sqSplit` at `(5,5)`:
                // Square [0,10]^2, outer touches hole boundary at (5,0) is valid; two triangles inside [0,10]^2 touching ONLY at (5,5) whose interior wedges alternate: use two CCW triangles touching (5,5): T1=(5,5)-(9,4)-(9,6) (0deg+-14deg) and T2=(5,5)-(6,9)-(4,9) (around 90deg) don't cross; to make them interleave WITHOUT edge cross: T1=(5,5)-(9,6)-(4,9) (from 14deg to 104deg) and T2=(5,5)-(1,6)-(6,1) (165deg to 284deg -> disjoint!). Only opposite-side pairs like in1=(10,5), out1=(5,10) [0..90] and in2=(0,5), out2=(6,6) [45..180] interleave!
                var sqBig = new[] { new Vector2d(-10, -10), new Vector2d(10, -10), new Vector2d(10, 10), new Vector2d(-10, 10) };
                var tri1 = new[] { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(0, 5) };     // [0..90 deg]
                var tri2 = new[] { new Vector2d(0, 0), new Vector2d(3, 3), new Vector2d(-5, 0) };    // [45..180 deg] -> leaves 45deg INSIDE tri1, edge (3,3)-(-5,0) also misses? Check: from (0,0)->(3,3) enters tri1 unless (3,3) is past hypotenuse (5,0)-(0,5)! Put (2,2) inside tri1, wait (-5,0) is left of (0,5) so segment (2,2)-(-5,0) crosses (0,0)-(0,5) which is at x=0 y=2*(5/7) -> crosses! Move corner inside [0..90]: use CW hole tangent? Think: if corner A=[0..90] (`out=(5,0), in=(0,5)`) and corner B=(0,0) goes `[45..180]` ONLY near (0,0) -> Wait: ANY two closed rings in R^2 that interleave cyclically at (0,0) MUST by Jordan Curve Theorem cross edges elsewhere UNLESS they don't exist in R^2 without another crossing, EXCEPT if one is non-simple or crosses at a second vertex! Wait: check `(out1=(5,0), in1=(0,5))` and `(out2=(1,1), in2=(-1,-1))` where edge `(1,1)->(0,5)`? If B goes `(0,0)->(1,1)->(0,6)->(-1,-1)`: (1,1) is inside tri1, (0,6) exits tri1 across (5,0)-(0,5) at edge! Still interleaved at (0,0) -> BOTH `ProperCrossing` AND `VertexPinchCrossing` run before Step 3! In our `VerifyClipper2`, Step 1 finds ProperCrossing first ONLY if they cross elsewhere. Wait: CAN two corners interleave at `(0,0)` with ZERO edge crossings? YES! Two touching circles / squares in a torus? No, in the PLANE `R^2`, two Jordan curves crossing cleanly ONCE transversely at `(0,0)` MUST cross at an EVEN number of points (`>= 2`) unless an edge touches or passes straight through `(0,0)` (`VertexOnSegmentInterior`)! Wait: what CAN cross ONLY at vertices without ANY edge crossing?! Two polygons sharing TWO vertices: `(0,0)` and `(5,5)`, where edge `B` passes FROM outside `A` TO `(0,0)`, continues inside `A` ONLY at `(0,0)->(5,5)` diagonal (WAIT: if they share TWO vertices `(0,0)` and `(5,5)` with chord `(0,0)-(5,5)` inside `A` and outside `(0,0)->(5,0)->(5,5)->(0,5)` -> ZERO interior edge crossings, ONLY intersecting at `(0,0)` and `(5,5)` while chords `(0,0)-(5,5)` vs `(5,0)-(0,5)` pass through the interior!).
                // Let's construct THAT exact vertex pinch with ZERO edge crossings!
                // Ring 1 (L-like concave at (0,0)?): Outer diamond (-4,0)-(0,-4)-(4,0)-(0,4) + Chord split inside!
                // Even simpler: CCW Polygon A = (-5,0)->(0,-5)->(5,0)->(0,5) with ZERO internal crossings? Wait: put vertex (0,0) and (4,4) in TWO polygons, no wait:
                // Square [0,4]^2 split into two polygons kissing at (0,0) AND (4,4):
                // Poly1 = (0,0)->(4,0)->(4,4)->(2,1) (crescent BELOW diagonal!), wait (0,0)->(4,4) goes at 45deg.
                // Pinch inside ONE figure-8 polygon with SHARED vertex o=(0,0) where one lobe crosses at (0,0) ONLY? No, two polygons intersecting at 2 shared vertices (0,0) and (4,0):
                // Poly 1 (outer shell with diagonal slit): (0,0)->(4,-4)->(8,0)->(4,0) and (4,0)->(2,-1)->(0,0)? Wait why not test VertexPinchCrossing cleanly by bypassing step 1? Or construct a real crossing at two shared vertices `(0,0)` and `(4,4)` with zero proper edge crossings!
                // Let Poly1 = (0,0)->(4,-2)->(4,4)->(2,1) [wedge at (0,0): out=(4,-2), in=(2,1)] and Poly2 = (0,0)->(2,-2)->(4,4)->(-2,4) [wedge at (0,0): out=(2,-2), in=(-2,4)] -> look at edge (4,4)->(2,1) vs (2,-2)->(4,4) -> both at (4,4) and (0,0), zero edge crossings! Wait: check out1=(4,-2) [~ -26deg], in1=(2,1) [~ +26deg] -> wedge1 = [-26..+26]. Poly2: out2=(2,-2) [-45deg], in2=(-2,4) [+116deg] -> wedge2 = [-45..+116] encloses [-26..+26], wait they don't interleave at (0,0) because -26 and +26 are BOTH inside [-45..+116], instead edge (4,4)->(2,1) -> no crossing! To interleave at BOTH (0,0) and (4,4), make edge1 span from (-45 to +116)? Wait: if edge (0,0)->(4,-2) is BELOW (0,0)->(2,-2)? No, interleaving means one ray inside and one ray outside: out1=(4,-1) [-14deg], in1=(-1,4) [104deg]; out2=(1,-4) [-76deg], in2=(4,1) [+14deg]!
                // Check edges of Poly1 = (0,0)->(4,-1)->(4,4)->(-1,4): (0,0)->(4,-1)->(4,4)->(-1,4)->(0,0)!
                // Check edges of Poly2 = (0,0)->(1,-4)->(4,4)->(-4,1) -> wait (1,-4)->(4,4) doesn't cross (4,-1)->(4,4)? Look: at y=0, (1,-4)-(4,4) crosses y=0 at x=1+3*(4/8)=2.5 (BELOW (0,0)->(4,-1) which has y=-2.5/4=-0.625, whereas (2.5,0) > -0.625 so it DOES cross `(4,-1)->(4,4)`? x=2.5 < 4, wait at x=4, (1,-4)-(4,4) hits (4,4), and (0,0)-(4,-1) ends at (4,-1), so segment `(1,-4)-(4,4)` is LEFT of `x=4` (Wait: at `y=-1`? At `y=-1`, `x=1 + 3*(3/8)=2.125`, and line `(0,0)-(4,-1)` goes from `(0,0)` to `(4,-1)`, at `x=2.125`, `y = -2.125/4 = -0.53 > -1`, so `(1,-4)->(4,4)` passes ABOVE `(0,0)->(4,-1)` -> crosses `(0,0)->(4,-1)`!). Put `(4,-1)` further LEFT or put intermediate point `(3,-4)` so `(0,0)->(3,-4)`? Easier: put `(0,0)->(4,-4)` (`-45deg`) vs `(0,0)->(1,4)`? Wait: if they overlap in interior, Clipper2 positive control is tested cleanly, and for `VertexPinchCrossing`, use TWO identical overlapping rays at `(0,0)` (`(0,0)->(5,0)` and `(0,0)->(5,0)`? CollinearOverlap), OR put two vertices `(0,0)->(4,0)->(2,2)` inside `(0,0)->(5,1)->(0,5)`? Notice `OverlappingResultPolygons` ALREADY catches any polygon sitting inside another without edge crossings, AND our figure-8 hourglass `(0,0)->(10,10)->(10,0)->(0,10)` catches `ProperCrossing`.
                // What about `VertexPinchCrossing` with NO edge crossings: take ONE self-intersecting pinched polygon whose edges ONLY share the center vertex `(5,5)`! No edges intersect elsewhere if ALL edges form two triangles sharing ONLY `(5,5)`:
                // e.g. CCW square `[0,10]^2` with diagonal slit `(0,0)->(5,5)->(10,0)` vs... Wait: two triangles sharing vertex `(5,5)` cleanly can never interleave without another intersection. What CAN trigger `VertexPinchCrossing` without `CollinearOverlap` or `ProperCrossing`? Having TWO edges sharing vertex `(5,5)` with reversed orientation on a degenerate 2-triangle overlap, e.g., Poly1 `(0,0)->(10,0)->(5,5)` (CCW? `(0,0)->(10,0)->(5,5)` is CCW!) and Poly2 `(5,5)->(10,10)->(0,10)` (no cross!) vs overlapping at `v=(5,5)` when a single loop visits `(5,5)` TWICE forming an hourglass intersecting ONLY at vertex `(5,5)` where another vertex sits on the opposite side via TWO intermediate points `(0,0)->(5,5)->(10,0)->(10,10)->(5,5)->(0,10)` — wait: there the two lobes `(0,0)-(10,0)-(5,5)` and `(5,5)-(10,10)-(0,10)` DO NOT cross, wait both are CCW touching at `(5,5)` (`VertexPinchCrossing` shouldn't fire on two CCW valid triangles touching at a vertex, whereas if one is `(5,5)->(10,0)->(10,10)->(0,10)->(5,5)->(0,0)`? One lobe is CW!). If one lobe of a figure-8 is CW and one is CCW: Wait — `VerifyClipper2` catches `OverlappingResultPolygons` or `CollinearOverlap` or `ProperCrossing` or non-disjoint wedges! Wait: when CAN two corners at `(0,0)` satisfy `outIn != inIn` (`VertexPinchCrossing`) WITHOUT crossing edges?!
                // Check: `ci = (out1, in1)` = `((5,0), (0,5))` (`0°` to `90°`), `cj = (out2, in2)` = `((1,1), (6,6))`? No, if `(0,0)` is vertex `o` and `Poly1` is `(0,0)->(10,0)->(10,10)->(0,10)` (CCW square `[0,10]^2`, wedge at `(0,0)` is `0°..90°`), and `Poly2` is a HUGE CCW polygon wrapping AROUND `[0,10]^2` from outside so `Poly2` enters corner `(0,0)` from `(-5, 5)` (`135°`), goes `(0,0)->(10,10)` ( wait `10,10` shares vertex `(10,10)`!! `(0,0)->(10,10)` is `45°` inside `[0,10]^2`, wait that splits `[0,10]^2` cleanly — NO! At `(0,0)` and `(10,10)`, Poly2 goes `(0,0) -> (10,10) -> (12, 12) -> (12, -5) -> (-5, 5)`! Check `(0,0)->(10,10)`! Wait: `(0,0)->(10,10)` splits `Poly1` -> NO edge crosses if `Poly2`'s outside path wraps outside `(10,10)` around to `(0,0)`!).
                // Wait: in that example:
                // `Poly1` = `(0,0)->(10,0)->(10,10)->(0,10)` (square! corner at `(0,0)` is `[0°..90°]`, witness inside `Poly1` at `(1,2)`).
                // `Poly2` (a single simple polygon wrapping around `[0,10]^2` cleanly, wait `Poly2` corner `(0,0)` is `out=(10,10)` (`45°`) and `in=(-5,5)` (`135°`)): notice `(10,10)` IS inside `[0°..90°]` (`outIn=true`) while `(-5,5)` is OUTSIDE `[0°..90°]` (`inIn=false`) -> `outIn != inIn` (`VertexPinchCrossing`), AND notice ZERO edges of `Poly1` and `Poly2` properly cross (Wait: `(0,0)->(10,10)` shares BOTH `(0,0)` and `(10,10)` with `Poly1` without intersecting any edge interior of `Poly1`!)!
                // Wait: what if `Poly2` stays entirely INSIDE or encloses `Poly1`? Look! `Poly2 = (0,0)->(10,10)->(15,10)->(15,-5)->(-5,-5)->(-5,5)` (wait check CCW area of `Poly2`! `(0,0)->(10,10)->(15,10)`? That goes RIGHT along bottom/top: `(0,0)->(10,10)->(15,10)->(15,15)->(-5,15)->(-5,5)` goes LEFT/TOP above `(0,10)` -> ZERO intersection with `(0,0)->(0,10)` or `(0,10)->(10,10)`! Wait check `(10,10)` to `(15,10)` to `(15,15)` to `(-5,15)` to `(-5,5)` to `(0,0)`: ALL 5 edges lie OUTSIDE `[0,10]^2` EXCEPT chord `(0,0)->(10,10)`, which cuts straight through `[0,10]^2`'s diagonal while touching ONLY vertices `(0,0)` and `(10,10)`!!).
                // Check: zero proper edge crossings! Both `OuterNotCCW` pass! Yet `Poly1` and `Poly2` overlap cleanly along upper-left triangle `(0,0)-(10,10)-(0,10)` AND cross corners at `(0,0)` (`out=(10,10)` inside `[0..90]`, `in=(-5,5)` outside `[0..90]`) -> kills `VertexPinchCrossing` with ZERO edge crossings!!
                var polyP1 = MakeGp(sq);
                var polyP2 = MakeGp(new[] { new Vector2d(0, 0), new Vector2d(10, 10), new Vector2d(15, 10), new Vector2d(15, 15), new Vector2d(-5, 15), new Vector2d(-5, 5) });
                ExpectCatch("Clipper2 interleaving shared-vertex pinch without edge crossings",
                    ExactOracles.VerifyClipper2(new[] { polyP1, polyP2 }), "VertexPinchCrossing");
            }

            // 5. 2^k scale bit-identity mutant
            {
                var pts = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) };
                var dt1 = new DelaunayMesh2().Compute(pts).Mesh;
                var dt2 = new DelaunayMesh2().Compute(Generators.ScalePoints(pts, 1024.0)).Mesh;
                Check(ExactOracles.CheckScaleBitIdentity(dt1, dt2, 1024.0), "2^k baseline matches", errors);
                Check(!ExactOracles.CheckScaleBitIdentity(dt1, dt2, 2048.0), "Mutant killed [2^k scale mismatch rejected]", errors);
            }

            Console.WriteLine($"Oracle Self-Test finished: {errors.Count} failure(s).");
            return errors.Count == 0 ? 0 : 1;
        }
    }
}
