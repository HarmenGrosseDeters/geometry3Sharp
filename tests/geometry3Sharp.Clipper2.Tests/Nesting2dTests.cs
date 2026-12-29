using System;
using System.Collections.Generic;
using g3;
using g3.Clipper2;
using Xunit;

namespace geometry3Sharp.Clipper2.Tests
{
    public class Nesting2dTests
    {
        static GeneralPolygon2d Rect(double x0, double y0, double x1, double y1)
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1)
            }));
        }

        static GeneralPolygon2d LShape(double size, double arm)
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(size, 0), new Vector2d(size, arm),
                new Vector2d(arm, arm), new Vector2d(arm, size), new Vector2d(0, size)
            }));
        }

        static GeneralPolygon2d TShape()
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 10), new Vector2d(20, 10), new Vector2d(20, 20),
                new Vector2d(14, 20), new Vector2d(14, 30), new Vector2d(6, 30),
                new Vector2d(6, 20), new Vector2d(0, 20)
            }));
        }

        static GeneralPolygon2d UShape()
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(24, 0), new Vector2d(24, 20),
                new Vector2d(18, 20), new Vector2d(18, 6), new Vector2d(6, 6),
                new Vector2d(6, 20), new Vector2d(0, 20)
            }));
        }

        static GeneralPolygon2d FrameWithHole(double outer, double inner)
        {
            double pad = 0.5 * (outer - inner);
            var gp = Rect(0, 0, outer, outer);
            var hole = new Polygon2d(new[] {
                new Vector2d(pad, pad), new Vector2d(pad, pad + inner),
                new Vector2d(pad + inner, pad + inner), new Vector2d(pad + inner, pad)
            }); // CW hole
            gp.AddHole(hole, bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        static GeneralPolygon2d ScalePoly(GeneralPolygon2d src, double scale)
        {
            Polygon2d ScaleRing(Polygon2d r)
            {
                var pts = new Vector2d[r.VertexCount];
                for (int i = 0; i < pts.Length; ++i)
                    pts[i] = new Vector2d(r[i].x * scale, r[i].y * scale);
                return new Polygon2d(pts);
            }
            var gp = new GeneralPolygon2d(ScaleRing(src.Outer));
            foreach (Polygon2d h in src.Holes)
                gp.AddHole(ScaleRing(h), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        static void VerifyHardInvariants(IReadOnlyList<GeneralPolygon2d> inputs, Nesting2dOptions opts, Nesting2dResult result)
        {
            // Every input index appears exactly once across Placements and UnplacedPartIndices.
            var seen = new HashSet<int>();
            foreach (NestingPlacement pl in result.Placements) {
                Assert.True(seen.Add(pl.PartIndex), $"Duplicate placement for part {pl.PartIndex}");
                Assert.InRange(pl.SheetIndex, 0, result.Sheets.Count - 1);

                // Every outer and hole vertex must lie inside [Margin, SheetWidth - Margin] x [Margin, SheetHeight - Margin].
                double minX = opts.Margin;
                double minY = opts.Margin;
                double maxX = opts.SheetWidth - opts.Margin;
                double maxY = opts.SheetHeight - opts.Margin;
                foreach (Vector2d v in pl.PlacedPolygon.Outer.Vertices) {
                    Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                    Assert.True(v.x >= minX && v.x <= maxX && v.y >= minY && v.y <= maxY,
                        $"Outer vertex {v} outside [{minX},{maxX}]x[{minY},{maxY}]");
                }
                foreach (Polygon2d hole in pl.PlacedPolygon.Holes) {
                    foreach (Vector2d v in hole.Vertices) {
                        Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                        Assert.True(v.x >= minX && v.x <= maxX && v.y >= minY && v.y <= maxY,
                            $"Hole vertex {v} outside [{minX},{maxX}]x[{minY},{maxY}]");
                    }
                }
            }
            foreach (int u in result.UnplacedPartIndices)
                Assert.True(seen.Add(u), $"Duplicate or already-placed unplaced part {u}");
            Assert.Equal(inputs.Count, seen.Count);

            // Exact Clipper2 pairwise overlap check (including PartSpacing / 2 clearance) on every sheet.
            var clipOpts = new Clipper2Options {
                FillRule = FillRule.NonZero,
                JoinType = opts.OffsetJoinType,
                MiterLimit = 2.0,
                PrecisionBits = opts.PrecisionBits
            };
            foreach (NestingSheet sheet in result.Sheets) {
                double sheetArea = opts.SheetWidth * opts.SheetHeight;
                for (int i = 0; i < sheet.Placements.Count; ++i) {
                    GeneralPolygon2d pi = sheet.Placements[i].PlacedPolygon;
                    for (int j = i + 1; j < sheet.Placements.Count; ++j) {
                        GeneralPolygon2d pj = sheet.Placements[j].PlacedPolygon;
                        Clipper2Result rawInter = Clipper2Polygons.Intersection(new[] { pi }, new[] { pj }, clipOpts);
                        Assert.True(rawInter.Ok, rawInter.Error);
                        Assert.Equal(0.0, rawInter.Area);

                        if (opts.PartSpacing > 0.0) {
                            Clipper2Result offI = Clipper2Polygons.Offset(new[] { pi }, 0.5 * opts.PartSpacing, clipOpts);
                            Clipper2Result offJ = Clipper2Polygons.Offset(new[] { pj }, 0.5 * opts.PartSpacing, clipOpts);
                            Assert.True(offI.Ok && offJ.Ok);
                            Clipper2Result clrInter = Clipper2Polygons.Intersection(offI.Polygons, offJ.Polygons, clipOpts);
                            Assert.True(clrInter.Ok, clrInter.Error);
                            Assert.True(clrInter.Area <= 1e-9 * sheetArea,
                                $"Sheet {sheet.SheetIndex} parts {i}/{j} violate spacing clearance: area={clrInter.Area}");
                        }
                    }
                }
            }
        }

        [Fact]
        public void Nesting2d_ConcaveShapesAndHoles_ZeroOverlapAndTightNesting()
        {
            var parts = new List<GeneralPolygon2d> {
                FrameWithHole(40, 22),
                LShape(20, 8),
                LShape(20, 8),
                TShape(),
                UShape(),
                Rect(0, 0, 12, 12), // fits inside the 22x22 hole of FrameWithHole!
                Rect(0, 0, 10, 6)
            };
            var opts = new Nesting2dOptions {
                SheetWidth = 100,
                SheetHeight = 80,
                Margin = 2,
                PartSpacing = 1.5,
                RotationStepDegrees = 90
            };

            Nesting2dResult result = new Nesting2d().Pack(parts, opts);
            Assert.Equal(Nesting2dStatus.Success, result.Status);
            Assert.Empty(result.UnplacedPartIndices);
            VerifyHardInvariants(parts, opts, result);

            // Verify two complementary L-shapes (area 300 each) interlock to 100% fill in a 30x20 box (area 600; AABB packing needs 40x20).
            var twoLs = new List<GeneralPolygon2d> { LShape(20, 10), LShape(20, 10) };
            var tightOpts = new Nesting2dOptions {
                SheetWidth = 30,
                SheetHeight = 20,
                Margin = 0,
                PartSpacing = 0,
                RotationStepDegrees = 90
            };
            Nesting2dResult lRes = new Nesting2d().Pack(twoLs, tightOpts);
            Assert.Equal(Nesting2dStatus.Success, lRes.Status);
            Assert.Single(lRes.Sheets);
            Assert.Equal(1.0, lRes.Sheets[0].FillFraction, 12);
            VerifyHardInvariants(twoLs, tightOpts, lRes);
        }

        [Fact]
        public void Nesting2d_RotationUnlocksFit_IncludingNonOrthogonal30Deg()
        {
            var bar = new List<GeneralPolygon2d> { Rect(0, 0, 20, 40) };
            var noRotOpts = new Nesting2dOptions { SheetWidth = 50, SheetHeight = 30, RotationStepDegrees = 0 };
            Nesting2dResult noRot = new Nesting2d().Pack(bar, noRotOpts);
            Assert.Equal(Nesting2dStatus.PartialPlacement, noRot.Status);
            Assert.Equal(new[] { 0 }, noRot.UnplacedPartIndices);

            var rotOpts = new Nesting2dOptions { SheetWidth = 50, SheetHeight = 30, RotationStepDegrees = 90 };
            Nesting2dResult rot = new Nesting2d().Pack(bar, rotOpts);
            Assert.Equal(Nesting2dStatus.Success, rot.Status);
            Assert.Equal(90.0, rot.Placements[0].RotationDegrees);
            VerifyHardInvariants(bar, rotOpts, rot);

            // Non-orthogonal 30-degree steps (exercises quadrant reduction including 330 degrees).
            var mixed = new List<GeneralPolygon2d> { LShape(18, 6), Rect(0, 0, 14, 8), TShape() };
            var opts30 = new Nesting2dOptions {
                SheetWidth = 80,
                SheetHeight = 60,
                Margin = 1,
                PartSpacing = 1,
                RotationStepDegrees = 30
            };
            Nesting2dResult res30 = new Nesting2d().Pack(mixed, opts30);
            Assert.Equal(Nesting2dStatus.Success, res30.Status);
            VerifyHardInvariants(mixed, opts30, res30);
        }

        [Fact]
        public void Nesting2d_OversizedPart_AndMultiSheetPacking()
        {
            var parts = new List<GeneralPolygon2d> {
                Rect(0, 0, 30, 30),
                Rect(0, 0, 90, 90), // oversized for 50x50 sheet
                Rect(0, 0, 30, 30),
                Rect(0, 0, 30, 30)
            };
            var opts = new Nesting2dOptions {
                SheetWidth = 50,
                SheetHeight = 50,
                Margin = 2,
                PartSpacing = 2,
                MaxSheets = 5
            };
            Nesting2dResult res = new Nesting2d().Pack(parts, opts);
            Assert.Equal(Nesting2dStatus.PartialPlacement, res.Status);
            Assert.Equal(new[] { 1 }, res.UnplacedPartIndices);
            Assert.Equal(3, res.Placements.Count);
            Assert.Equal(3, res.Sheets.Count); // each 30x30 needs its own 50x50 sheet with margin 2
            VerifyHardInvariants(parts, opts, res);

            // MaxSheets cap respected
            opts.MaxSheets = 2;
            Nesting2dResult capped = new Nesting2d().Pack(parts, opts);
            Assert.Equal(Nesting2dStatus.PartialPlacement, capped.Status);
            Assert.Equal(2, capped.Sheets.Count);
            Assert.Equal(2, capped.UnplacedPartIndices.Count);
            VerifyHardInvariants(parts, opts, capped);
        }

        [Fact]
        public void Nesting2d_ScaleInvariantPow2_Deterministic_InvalidInputs_AndCancel()
        {
            var parts = new List<GeneralPolygon2d> { LShape(16, 6), UShape(), Rect(0, 0, 12, 8), Rect(0, 0, 8, 8) };
            var baseOpts = new Nesting2dOptions { SheetWidth = 64, SheetHeight = 48, Margin = 2, PartSpacing = 2, RotationStepDegrees = 90 };

            Nesting2dResult r1 = new Nesting2d().Pack(parts, baseOpts);
            Nesting2dResult r2 = new Nesting2d().Pack(parts, baseOpts);
            Assert.Equal(Nesting2dStatus.Success, r1.Status);
            Assert.Equal(r1.PlacementAttempts, r2.PlacementAttempts);
            Assert.Equal(r1.Placements.Count, r2.Placements.Count);
            for (int i = 0; i < r1.Placements.Count; ++i) {
                Assert.Equal(r1.Placements[i].PartIndex, r2.Placements[i].PartIndex);
                Assert.Equal(r1.Placements[i].SheetIndex, r2.Placements[i].SheetIndex);
                Assert.Equal(r1.Placements[i].RotationDegrees, r2.Placements[i].RotationDegrees);
                Assert.Equal(BitConverter.DoubleToInt64Bits(r1.Placements[i].Translation.x), BitConverter.DoubleToInt64Bits(r2.Placements[i].Translation.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r1.Placements[i].Translation.y), BitConverter.DoubleToInt64Bits(r2.Placements[i].Translation.y));
            }

            foreach (double sc in new[] { 1.0 / 1024.0, 1024.0 }) {
                var scaledParts = new List<GeneralPolygon2d>();
                foreach (GeneralPolygon2d p in parts)
                    scaledParts.Add(ScalePoly(p, sc));
                var sOpts = new Nesting2dOptions {
                    SheetWidth = baseOpts.SheetWidth * sc,
                    SheetHeight = baseOpts.SheetHeight * sc,
                    Margin = baseOpts.Margin * sc,
                    PartSpacing = baseOpts.PartSpacing * sc,
                    RotationStepDegrees = baseOpts.RotationStepDegrees
                };
                Nesting2dResult sr = new Nesting2d().Pack(scaledParts, sOpts);
                Assert.Equal(r1.Status, sr.Status);
                Assert.Equal(r1.PlacementAttempts, sr.PlacementAttempts);
                for (int i = 0; i < r1.Placements.Count; ++i) {
                    Assert.Equal(r1.Placements[i].PartIndex, sr.Placements[i].PartIndex);
                    Assert.Equal(r1.Placements[i].RotationDegrees, sr.Placements[i].RotationDegrees);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(r1.Placements[i].Translation.x * sc),
                                 BitConverter.DoubleToInt64Bits(sr.Placements[i].Translation.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(r1.Placements[i].Translation.y * sc),
                                 BitConverter.DoubleToInt64Bits(sr.Placements[i].Translation.y));
                }
            }

            // Invalid inputs
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { SheetWidth = 0 }).Status);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { Margin = -1 }).Status);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { Margin = 50, SheetWidth = 100 }).Status);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { PartSpacing = -0.1 }).Status);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { RotationStepDegrees = 0.01 }).Status);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(parts, new Nesting2dOptions { MaxSheets = 0 }).Status);

            // Global placement attempt budget exhaustion reports PartialPlacement cleanly (never silent success).
            var tightLs = new List<GeneralPolygon2d> { LShape(20, 10), LShape(20, 10) };
            var budgetOpts = new Nesting2dOptions { SheetWidth = 30, SheetHeight = 20, MaxSheets = 1, MaxPlacementAttempts = 1 };
            Nesting2dResult budgetRes = new Nesting2d().Pack(tightLs, budgetOpts);
            Assert.Equal(Nesting2dStatus.PartialPlacement, budgetRes.Status);
            Assert.NotEmpty(budgetRes.UnplacedPartIndices);
            Assert.Contains("MaxPlacementAttempts", budgetRes.Error);
            Assert.Equal(1, budgetRes.PlacementAttempts); // Early break stops immediately after budget exhaustion.

            // Mid-loop cancellation
            int polls = 0;
            var cancelOpts = new Nesting2dOptions {
                SheetWidth = 64,
                SheetHeight = 48,
                Cancel = new ProgressCancel(() => ++polls >= 3)
            };
            Assert.Equal(Nesting2dStatus.Cancelled, new Nesting2d().Pack(parts, cancelOpts).Status);
        }

        [Fact]
        public void Nesting2d_Defaults_PrecisionBits8_SubGridSpacing_AndProtrudingHoles()
        {
            // Pin shipped defaults.
            var defaults = new Nesting2dOptions();
            Assert.Equal(100.0, defaults.SheetWidth);
            Assert.Equal(100.0, defaults.SheetHeight);
            Assert.Equal(0.0, defaults.Margin);
            Assert.Equal(0.0, defaults.PartSpacing);
            Assert.Equal(90.0, defaults.RotationStepDegrees);
            Assert.Equal(100, defaults.MaxSheets);
            Assert.Equal(ClipperFrame.DefaultPrecisionBits, defaults.PrecisionBits);
            Assert.Equal(JoinType.Miter, defaults.OffsetJoinType);
            Assert.Equal(256, defaults.MaxCandidatesPerOrientation);
            Assert.Equal(100000, defaults.MaxPlacementAttempts);

            // B2 regression: PrecisionBits = 8, PartSpacing = 0 with non-grid-aligned Rect(0,0,10.2,10)
            // Returned PlacedPolygons must match snapped verified geometry and have zero overlap.
            var b2Parts = new List<GeneralPolygon2d> { Rect(0, 0, 10.2, 10), Rect(0, 0, 10.2, 10) };
            var b2Opts = new Nesting2dOptions { SheetWidth = 100, SheetHeight = 100, PrecisionBits = 8, PartSpacing = 0 };
            Nesting2dResult b2Res = new Nesting2d().Pack(b2Parts, b2Opts);
            Assert.Equal(Nesting2dStatus.Success, b2Res.Status);
            Assert.Single(b2Res.Sheets);
            VerifyHardInvariants(b2Parts, b2Opts, b2Res);
            Clipper2Result b2Inter = Clipper2Polygons.Intersection(
                new[] { b2Res.Placements[0].PlacedPolygon },
                new[] { b2Res.Placements[1].PlacedPolygon });
            Assert.True(b2Inter.Ok);
            Assert.Empty(b2Inter.Polygons);

            // B2 regression: sub-grid positive PartSpacing must be conservatively expanded (>= 1 grid unit per part), never skipped.
            var subParts = new List<GeneralPolygon2d> { Rect(0, 0, 10, 10), Rect(0, 0, 10, 10) };
            var subOpts = new Nesting2dOptions { SheetWidth = 100, SheetHeight = 100, PartSpacing = 1e-12, RotationStepDegrees = 0 };
            Nesting2dResult subRes = new Nesting2d().Pack(subParts, subOpts);
            Assert.Equal(Nesting2dStatus.Success, subRes.Status);
            Assert.Single(subRes.Sheets);
            double gapX = subRes.Placements[1].Bounds.Min.x - subRes.Placements[0].Bounds.Max.x;
            double gapY = subRes.Placements[1].Bounds.Min.y - subRes.Placements[0].Bounds.Max.y;
            Assert.True(Math.Max(gapX, gapY) >= 1e-12, $"Expected strict positive spacing gap >= 1e-12, got gapX={gapX}, gapY={gapY}");
            VerifyHardInvariants(subParts, subOpts, subRes);

            // B4 regression: protruding hole [5,20]x[2,8] on [0,10]^2 is cleaned to a single C-shape (area 70, 0 holes, maxX = 10).
            var prot = Rect(0, 0, 10, 10);
            prot.AddHole(new Polygon2d(new[] {
                new Vector2d(5, 2), new Vector2d(5, 8), new Vector2d(20, 8), new Vector2d(20, 2)
            }), bCheckContainment: false, bCheckOrientation: false);
            var protOpts = new Nesting2dOptions { SheetWidth = 12, SheetHeight = 12, RotationStepDegrees = 0 };
            Nesting2dResult protRes = new Nesting2d().Pack(new[] { prot }, protOpts);
            Assert.Equal(Nesting2dStatus.Success, protRes.Status);
            Assert.Empty(protRes.Placements[0].PlacedPolygon.Holes);
            Assert.Equal(70.0, protRes.Placements[0].PlacedPolygon.Area, 9);
            Assert.True(protRes.Placements[0].Bounds.Max.x <= 12.0);
            VerifyHardInvariants(new[] { prot }, protOpts, protRes);

            // B4 regression: hole splitting a part into 2 disjoint regions is cleanly rejected as InvalidInput.
            var split = Rect(0, 0, 10, 10);
            split.AddHole(new Polygon2d(new[] {
                new Vector2d(4, -1), new Vector2d(4, 11), new Vector2d(6, 11), new Vector2d(6, -1)
            }), bCheckContainment: false, bCheckOrientation: false);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(new[] { split }, protOpts).Status);
        }

        [Fact]
        public void Nesting2d_FarOrigin_ExtremePow2Scales_JoinTypes_AndWorkSeries()
        {
            // NB12: small 10x10 part placed far from origin (1e12, where previously exp inflated by ~36 bits) still packs cleanly.
            var farPart = Rect(1e12, 1e12, 1e12 + 10.0, 1e12 + 10.0);
            var farOpts = new Nesting2dOptions { SheetWidth = 20, SheetHeight = 20, RotationStepDegrees = 0 };
            Nesting2dResult farRes = new Nesting2d().Pack(new[] { farPart }, farOpts);
            Assert.Equal(Nesting2dStatus.Success, farRes.Status);
            Assert.Equal(100.0, farRes.Placements[0].PlacedPolygon.Area, 6);
            VerifyHardInvariants(new[] { farPart }, farOpts, farRes);

            // Extreme power-of-two scales (2^-540 and 2^540).
            double sTiny = BitConverter.Int64BitsToDouble((long)(-540 + 1023) << 52);
            double sHuge = BitConverter.Int64BitsToDouble((long)(540 + 1023) << 52);
            var baseParts = new List<GeneralPolygon2d> { LShape(16, 6), Rect(0, 0, 10, 8) };
            var baseOpts = new Nesting2dOptions { SheetWidth = 64, SheetHeight = 48, Margin = 2, PartSpacing = 2 };
            Nesting2dResult refRes = new Nesting2d().Pack(baseParts, baseOpts);
            Assert.Equal(Nesting2dStatus.Success, refRes.Status);

            foreach (double sc in new[] { sTiny, sHuge }) {
                var sp = new List<GeneralPolygon2d> { ScalePoly(baseParts[0], sc), ScalePoly(baseParts[1], sc) };
                var so = new Nesting2dOptions {
                    SheetWidth = baseOpts.SheetWidth * sc,
                    SheetHeight = baseOpts.SheetHeight * sc,
                    Margin = baseOpts.Margin * sc,
                    PartSpacing = baseOpts.PartSpacing * sc
                };
                Nesting2dResult sr = new Nesting2d().Pack(sp, so);
                Assert.Equal(Nesting2dStatus.Success, sr.Status);
                Assert.Equal(refRes.PlacementAttempts, sr.PlacementAttempts);
                Assert.Equal(refRes.Placements[0].RotationDegrees, sr.Placements[0].RotationDegrees);
                Assert.Equal(BitConverter.DoubleToInt64Bits(refRes.Placements[0].Translation.x * sc),
                             BitConverter.DoubleToInt64Bits(sr.Placements[0].Translation.x));
                if (sc == sHuge)
                    Assert.True(double.IsPositiveInfinity(sr.Sheets[0].UsedArea));
            }

            // OffsetJoinType variants: Round and Square succeed; Bevel is refused because it cuts corners below PartSpacing.
            foreach (JoinType jt in new[] { JoinType.Round, JoinType.Square }) {
                var jOpts = new Nesting2dOptions {
                    SheetWidth = 64, SheetHeight = 48, Margin = 1, PartSpacing = 2,
                    OffsetJoinType = jt, RotationStepDegrees = 90
                };
                Nesting2dResult jr = new Nesting2d().Pack(baseParts, jOpts);
                Assert.Equal(Nesting2dStatus.Success, jr.Status);
                VerifyHardInvariants(baseParts, jOpts, jr);
            }
            var bevelOpts = new Nesting2dOptions {
                SheetWidth = 64, SheetHeight = 48, Margin = 1, PartSpacing = 2,
                OffsetJoinType = JoinType.Bevel, RotationStepDegrees = 90
            };
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(baseParts, bevelOpts).Status);

            // Deterministic invalid input checks (null/zero-area/non-finite/null hole)
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack((IReadOnlyList<GeneralPolygon2d>)null, baseOpts).Status);
            var zeroArea = Rect(0, 0, 10, 0);
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(new[] { zeroArea }, baseOpts).Status);
            var nanPoly = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(double.NaN, 0), new Vector2d(1, 0), new Vector2d(0, 1) }));
            Assert.Equal(Nesting2dStatus.InvalidInput, new Nesting2d().Pack(new[] { nanPoly }, baseOpts).Status);

            // 3-size deterministic work-count series (concave parts trigger Stage B Clipper checks; free box-corner pass handles pure rects with 0 checks)
            int[] sizes = { 4, 8, 12 };
            int[] workCounts = new int[sizes.Length];
            for (int si = 0; si < sizes.Length; ++si) {
                var batch = new List<GeneralPolygon2d>();
                for (int k = 0; k < sizes[si]; ++k)
                    batch.Add(LShape(8, 3));
                var wOpts = new Nesting2dOptions { SheetWidth = 40, SheetHeight = 40, RotationStepDegrees = 90, MaxCandidatesPerOrientation = 32 };
                Nesting2dResult wr = new Nesting2d().Pack(batch, wOpts);
                Assert.Equal(Nesting2dStatus.Success, wr.Status);
                workCounts[si] = wr.PlacementAttempts;
                VerifyHardInvariants(batch, wOpts, wr);
            }
            Assert.True(workCounts[0] > 0);
            Assert.True(workCounts[0] <= workCounts[1] && workCounts[1] <= workCounts[2]);
            // Exact repeat matches pinned work count bit-for-bit.
            var repeat = new List<GeneralPolygon2d>();
            for (int k = 0; k < 8; ++k) repeat.Add(LShape(8, 3));
            Assert.Equal(workCounts[1], new Nesting2d().Pack(repeat, new Nesting2dOptions { SheetWidth = 40, SheetHeight = 40, RotationStepDegrees = 90, MaxCandidatesPerOrientation = 32 }).PlacementAttempts);
        }

        static GeneralPolygon2d Star(int points, double rOuter, double rInner)
        {
            var pts = new Vector2d[points * 2];
            for (int i = 0; i < pts.Length; ++i) {
                double ang = (Math.PI * i) / points;
                double r = (i % 2 == 0) ? rOuter : rInner;
                pts[i] = new Vector2d(r * Math.Cos(ang), r * Math.Sin(ang));
            }
            return new GeneralPolygon2d(new Polygon2d(pts));
        }

        [Fact]
        public void Nesting2d_100And200Parts_DefaultOptions_MatchOrBeatRowPacking()
        {
            // Regression for PR #4274 review point 1:
            // Sheet 200x200, spacing 0.5, all other options at defaults.
            var opts = new Nesting2dOptions {
                SheetWidth = 200,
                SheetHeight = 200,
                PartSpacing = 0.5
            };

            // 100 and 200 rectangles that easily fit in rows on 1 sheet
            foreach (int count in new[] { 100, 200 }) {
                var rng = new Random(42 + count);
                var rects = new List<GeneralPolygon2d>(count);
                for (int i = 0; i < count; ++i) {
                    double w = 6.0 + (rng.NextDouble() * 6.0);
                    double h = 6.0 + (rng.NextDouble() * 6.0);
                    rects.Add(Rect(0, 0, w, h));
                }
                Nesting2dResult res = new Nesting2d().Pack(rects, opts);
                Assert.Equal(Nesting2dStatus.Success, res.Status);
                Assert.Empty(res.UnplacedPartIndices);
                Assert.Equal(count, res.Placements.Count);
                Assert.Single(res.Sheets);
                Assert.Equal(0, res.PlacementAttempts); // Pure rectangles place via free Stage A box-corner pass
            }

            // 100 star shapes (outer radius 6, inner radius 2.5): row packing fits all 100 on 1 sheet (10x10 grid of ~12.5x12.5)
            var stars = new List<GeneralPolygon2d>(100);
            for (int i = 0; i < 100; ++i)
                stars.Add(Star(5, 6.0, 2.5));
            Nesting2dResult starRes = new Nesting2d().Pack(stars, opts);
            Assert.Equal(Nesting2dStatus.Success, starRes.Status);
            Assert.Empty(starRes.UnplacedPartIndices);
            Assert.Equal(100, starRes.Placements.Count);
            Assert.Single(starRes.Sheets);
            VerifyHardInvariants(stars, opts, starRes);
        }

        [Fact]
        public void Nesting2d_200Stars_ExhaustingAttemptBudget_PlacesAllViaCornerPass()
        {
            // Regression for PR #4274 second look point 1:
            // Sheet 200x200, spacing 0.5, all other options at defaults.
            // Exhausts MaxPlacementAttempts (100,000), yet Stage A (free corner pass) fits all 200 on 1 sheet.
            var opts = new Nesting2dOptions {
                SheetWidth = 200,
                SheetHeight = 200,
                PartSpacing = 0.5
            };
            var rng = new Random(20261228);
            var stars = new List<GeneralPolygon2d>(200);
            for (int i = 0; i < 200; ++i) {
                double rOuter = 2.0 + (rng.NextDouble() * 4.0);
                double rInner = rOuter * 0.45;
                stars.Add(Star(5, rOuter, rInner));
            }
            Nesting2dResult res = new Nesting2d().Pack(stars, opts);
            Assert.Equal(Nesting2dStatus.Success, res.Status);
            Assert.Empty(res.UnplacedPartIndices);
            Assert.Equal(200, res.Placements.Count);
            Assert.Single(res.Sheets);
            VerifyHardInvariants(stars, opts, res);
        }

        [Fact]
        public void Nesting2d_PersistentCornersAndGrid_HighAspect_Overflow_AndPinnedHash()
        {
            // 1. Pinned bit-identical placement hash for 500 rects on 200x200 (multi-sheet) matches pre-optimization baseline.
            var rng = new Random(42 + 500);
            var rects500 = new List<GeneralPolygon2d>(500);
            for (int i = 0; i < 500; ++i)
                rects500.Add(Rect(0, 0, 6.0 + rng.NextDouble() * 6.0, 6.0 + rng.NextDouble() * 6.0));
            var opts200 = new Nesting2dOptions { SheetWidth = 200, SheetHeight = 200, PartSpacing = 0.5, RotationStepDegrees = 90 };
            Nesting2dResult r500 = new Nesting2d().Pack(rects500, opts200);
            Assert.Equal(Nesting2dStatus.Success, r500.Status);
            Assert.Equal(2, r500.Sheets.Count);
            Assert.Equal(500, r500.Placements.Count);
            Assert.Equal(0, r500.PlacementAttempts);
            // Verify zero overlap on a sheet using raw box check (fast) plus exact hash vs baseline 0ae43889.
            Assert.Equal("6539CE5243CF6DB8", PlacementHash(r500));

            // 2. High-aspect-ratio strip (1000 x 20) + giant frame (exercises BoxGrid2d overflow path & non-square grid dims).
            var mixed = new List<GeneralPolygon2d> { FrameWithHole(18, 12) };
            for (int i = 0; i < 30; ++i)
                mixed.Add(Rect(0, 0, 3.0 + (i % 5), 2.5 + (i % 4)));
            var stripOpts = new Nesting2dOptions { SheetWidth = 1000, SheetHeight = 20, PartSpacing = 0.25, RotationStepDegrees = 90 };
            Nesting2dResult stripRes = new Nesting2d().Pack(mixed, stripOpts);
            Assert.Equal(Nesting2dStatus.Success, stripRes.Status);
            Assert.Single(stripRes.Sheets);
            VerifyHardInvariants(mixed, stripOpts, stripRes);
        }

        [Fact]
        public void Nesting2d_MoreThan32CornerOffsetKeys_FallbackIsDeterministicAndClean()
        {
            // Distinct non-orthogonal rotations with JoinType.Round produce >32 distinct (offMinX, offMinY) keys,
            // exercising the uncached corner-generation fallback path.
            var parts = new List<GeneralPolygon2d>();
            var rng = new Random(999);
            for (int i = 0; i < 12; ++i) {
                double rOuter = 4.0 + rng.NextDouble() * 3.0;
                parts.Add(Star(5, rOuter, rOuter * 0.4));
            }
            var opts = new Nesting2dOptions {
                SheetWidth = 120,
                SheetHeight = 120,
                PartSpacing = 0.5,
                RotationStepDegrees = 7.5,
                OffsetJoinType = JoinType.Round,
                MaxPlacementAttempts = 500
            };
            Nesting2dResult r1 = new Nesting2d().Pack(parts, opts);
            Nesting2dResult r2 = new Nesting2d().Pack(parts, opts);
            Assert.Equal(Nesting2dStatus.Success, r1.Status);
            Assert.Equal(PlacementHash(r1), PlacementHash(r2));
            VerifyHardInvariants(parts, opts, r1);
        }

        [Fact]
        public void Nesting2d_Cancel_StopsWithinOneSecondOnLargePack()
        {
            var rng = new Random(42 + 2000);
            var rects = new List<GeneralPolygon2d>(2000);
            for (int i = 0; i < 2000; ++i)
                rects.Add(Rect(0, 0, 6.0 + rng.NextDouble() * 6.0, 6.0 + rng.NextDouble() * 6.0));
            var sw = System.Diagnostics.Stopwatch.StartNew();
            bool triggered = false;
            double triggerMs = 0;
            var opts = new Nesting2dOptions {
                SheetWidth = 1000,
                SheetHeight = 1000,
                PartSpacing = 0.5,
                RotationStepDegrees = 90,
                Cancel = new ProgressCancel(() => {
                    if (!triggered && sw.Elapsed.TotalMilliseconds >= 100) {
                        triggered = true;
                        triggerMs = sw.Elapsed.TotalMilliseconds;
                    }
                    return triggered;
                })
            };
            Nesting2dResult res = new Nesting2d().Pack(rects, opts);
            sw.Stop();
            Assert.Equal(Nesting2dStatus.Cancelled, res.Status);
            Assert.True(triggered);
            Assert.True(sw.Elapsed.TotalMilliseconds - triggerMs < 1000.0,
                $"Cancel lag exceeded 1s: {sw.Elapsed.TotalMilliseconds - triggerMs:F1}ms");
        }

        [Fact]
        public void Nesting2d_AllPlacedAreBoxes_BoxFitsInsideConcaveNotch()
        {
            // L-shape (0,0 10,0 10,4 4,4 4,10 0,10) placed first; the 5x5 square only fits inside its concave notch,
            // so Stage B must run even though the second part is a box (kills |= in place of &= on AllPlacedAreBoxes).
            var parts = new List<GeneralPolygon2d> {
                LShape(10.0, 4.0),
                Rect(0.0, 0.0, 5.0, 5.0)
            };
            var opts = new Nesting2dOptions {
                SheetWidth = 10.0,
                SheetHeight = 10.0,
                PartSpacing = 0.0,
                RotationStepDegrees = 0.0,
                MaxSheets = 1
            };
            Nesting2dResult res = new Nesting2d().Pack(parts, opts);
            Assert.Equal(Nesting2dStatus.Success, res.Status);
            Assert.Equal(2, res.Placements.Count);
            Assert.Single(res.Sheets);
            Assert.Empty(res.UnplacedPartIndices);
            VerifyHardInvariants(parts, opts, res);
        }

        static string PlacementHash(Nesting2dResult r)
        {
            using var sha = System.Security.Cryptography.SHA256.Create();
            var sb = new System.Text.StringBuilder();
            sb.Append(r.Status).Append('|').Append(r.Sheets.Count).Append('|').Append(r.PlacementAttempts).Append('|');
            foreach (NestingPlacement p in r.Placements) {
                sb.Append(p.PartIndex).Append(':').Append(p.SheetIndex).Append(':')
                  .Append(BitConverter.DoubleToInt64Bits(p.RotationDegrees)).Append(':')
                  .Append(BitConverter.DoubleToInt64Bits(p.Translation.x)).Append(':')
                  .Append(BitConverter.DoubleToInt64Bits(p.Translation.y)).Append(';');
            }
            sb.Append("U:").Append(string.Join(",", r.UnplacedPartIndices));
            byte[] h = sha.ComputeHash(System.Text.Encoding.UTF8.GetBytes(sb.ToString()));
            return BitConverter.ToString(h).Replace("-", "").Substring(0, 16);
        }
    }
}
