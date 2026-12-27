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
            var budgetOpts = new Nesting2dOptions { SheetWidth = 64, SheetHeight = 48, MaxPlacementAttempts = 1 };
            Nesting2dResult budgetRes = new Nesting2d().Pack(parts, budgetOpts);
            Assert.Equal(Nesting2dStatus.PartialPlacement, budgetRes.Status);
            Assert.NotEmpty(budgetRes.UnplacedPartIndices);
            Assert.Contains("MaxPlacementAttempts", budgetRes.Error);

            // Mid-loop cancellation
            int polls = 0;
            var cancelOpts = new Nesting2dOptions {
                SheetWidth = 64,
                SheetHeight = 48,
                Cancel = new ProgressCancel(() => ++polls >= 3)
            };
            Assert.Equal(Nesting2dStatus.Cancelled, new Nesting2d().Pack(parts, cancelOpts).Status);
        }
    }
}
