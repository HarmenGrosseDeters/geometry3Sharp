using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // gs.TerrainPolygonStatistics (issue #3989). The numbers are checked against the exact checker tools/PolygonStatisticsJudge by
    // benchmarks/PolygonStatisticsBench; here against numbers computed by hand, other operations and the invariances.
    public class TerrainPolygonStatisticsTests
    {
        static DMesh3 Grid(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> height, Func<int, int, bool> keep = null)
        {
            var mesh = new DMesh3();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    mesh.AppendVertex(new Vector3d(x0 + i * cell, y0 + j * cell, height(x0 + i * cell, y0 + j * cell)));
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    if (keep != null && !keep(i, j)) continue;
                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                    if ((i + j) % 2 == 0) { mesh.AppendTriangle(a, b, d); mesh.AppendTriangle(a, d, c); }
                    else { mesh.AppendTriangle(a, b, c); mesh.AppendTriangle(b, d, c); }
                }
            return mesh;
        }

        static double Bumpy(double x, double y) => ((int)Math.Floor(x * 7 + y * 13) % 9) - 4 + 0.25 * x;

        static Polygon2d Ring(params double[] xy)
        {
            var list = new List<Vector2d>();
            for (int i = 0; i < xy.Length; i += 2) list.Add(new Vector2d(xy[i], xy[i + 1]));
            return new Polygon2d(list);
        }

        static GeneralPolygon2d Polygon(Polygon2d outer, params Polygon2d[] holes)
        {
            var p = new GeneralPolygon2d(outer);
            foreach (var h in holes) p.AddHole(h, false, false);
            return p;
        }

        static Polygon2d Box(double x0, double y0, double x1, double y1) => Ring(x0, y0, x1, y0, x1, y1, x0, y1);

        // a few polygons over [0, 8]^2: holed, partly outside, concave, edges on grid lines, a hole inside one triangle
        static List<GeneralPolygon2d> Mixed() => new List<GeneralPolygon2d> {
            Polygon(Box(1, 1, 5, 6), Box(2.25, 2.5, 3.5, 3.75), Box(4, 4, 4.5, 5)),
            Polygon(Ring(5.5, 5.25, 10, 6, 7, 9.5, 6.25, 7)),
            Polygon(Ring(1, 6, 3.3, 6.4, 5, 6.1, 4.2, 7.7, 3, 7, 1.4, 7.9)),
            Polygon(Box(0, 0, 8, 8)),
            Polygon(Box(5.125, 0.25, 7.875, 3.5), Box(6.6, 1.1, 6.8, 1.3)) };

        static PolygonHeightStatistics[] Run(TerrainPolygonStatistics op, TerrainPolygonStatisticsStatus expected = TerrainPolygonStatisticsStatus.Ok)
        {
            Assert.True(op.Compute() == (expected == TerrainPolygonStatisticsStatus.Ok), op.Status + " " + op.Message);
            Assert.Equal(expected, op.Status);
            return op.Results.ToArray();
        }

        static double[] Numbers(PolygonHeightStatistics r) => new[] { r.PolygonArea, r.CoveredArea, r.UncoveredArea, r.FirstOnlyArea, r.SecondOnlyArea,
            r.NeitherArea, r.Minimum, r.Maximum, r.Mean, r.Integral, r.PositivePart, r.NegativePart };

        static void AssertBitEqual(PolygonHeightStatistics[] a, PolygonHeightStatistics[] b, string what = "")
        {
            Assert.Equal(a.Length, b.Length);
            for (int i = 0; i < a.Length; ++i) {
                Assert.Equal(a[i].Status, b[i].Status);
                Assert.True(Numbers(a[i]).Select(BitConverter.DoubleToInt64Bits).SequenceEqual(Numbers(b[i]).Select(BitConverter.DoubleToInt64Bits)),
                    $"{what} polygon {i}: {string.Join(" ", Numbers(a[i]))} != {string.Join(" ", Numbers(b[i]))}");
            }
        }

        [Fact]
        public void PlaneWithHoleAndPartCoverage_HasTheClosedFormNumbers()
        {
            var plane = Grid(5, 5, 0, 0, 1, (x, y) => x + 2 * y);
            var r = Run(new TerrainPolygonStatistics(plane, new[] {
                Polygon(Box(1, 1, 3, 3), Box(1.5, 1.5, 2, 2)),
                Polygon(Box(3, 1, 5, 2)),
                Polygon(Box(5, 5, 6, 6)) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(new[] { 3.75, 3.75, 0, 0, 0, 0, 3, 9 }, Numbers(r[0]).Take(8));
            Assert.Equal(22.6875, r[0].Integral);
            Assert.Equal(22.6875 / 3.75, r[0].Mean, 14);
            Assert.Equal(22.6875, r[0].PositivePart);
            Assert.Equal(0, r[0].NegativePart);
            Assert.Equal(new[] { 2, 1, 1, 0, 0, 0, 5, 8, 6.5, 6.5, 6.5, 0.0 }, Numbers(r[1]));
            Assert.Equal(PolygonHeightStatisticsStatus.NoCoverage, r[2].Status);
            Assert.Equal(new[] { 1.0, 0, 1 }, Numbers(r[2]).Take(3));
            Assert.True(Numbers(r[2]).Skip(6).All(double.IsNaN) && double.IsNaN(r[2].ValueErrorBound));
        }

        // |num / den - value| <= bound, without rounding
        static bool Covers(double value, double bound, long num, long den)
        {
            const int Exp = -1100;
            BigInteger Int(double d)
            {
                long bits = BitConverter.DoubleToInt64Bits(d);
                int biased = (int)((bits >> 52) & 0x7FF);
                BigInteger m = (bits & 0xFFFFFFFFFFFFFL) | (biased == 0 ? 0L : 0x10000000000000L);
                return (bits < 0 ? -m : m) << ((biased == 0 ? -1074 : biased - 1075) - Exp);
            }
            return BigInteger.Abs(Int(value) * den - ((BigInteger)num << -Exp)) <= Int(bound) * den;
        }

        [Fact]
        public void Bounds_CoverTheDistanceToTheExactValue()
        {
            var plane = Grid(5, 5, 0, 0, 1, (x, y) => x + 2 * y);
            var r = Run(new TerrainPolygonStatistics(plane, new[] {
                Polygon(Box(1, 1, 3, 3), Box(1.5, 1.5, 2, 2)),
                Polygon(Ring(0, 0, 3, 0, 0, 3)),                                                // mean 3, area 9/2
                Polygon(Box(0, 0, 4, 4), Box(2.5, 1.125, 2.75, 1.25)) }));                      // a hole inside one triangle
            Assert.True(Covers(r[0].Mean, r[0].ValueErrorBound, 121, 20));                      // 6.05 is not a double
            Assert.False(Covers(r[0].Mean, 0, 121, 20));
            Assert.True(Covers(r[1].Mean, r[1].ValueErrorBound, 3, 1));
            double hole = 0.25 * 0.125;
            Assert.Equal(16 - hole, r[2].CoveredArea);
            Assert.Equal(16 * 6 - hole * (2.625 + 2 * 1.1875), r[2].Integral);
        }

        [Fact]
        public void Datum_SplitsTheIntegral_AndKeepsHeightsAndMeanBitForBit()
        {
            var ramp = Grid(3, 3, 0, 0, 1, (x, y) => x);
            var polygons = new[] { Polygon(Box(0, 0, 2, 2)) };
            var at0 = Run(new TerrainPolygonStatistics(ramp, polygons))[0];
            var at1 = Run(new TerrainPolygonStatistics(ramp, polygons) { Datum = 1 })[0];
            Assert.Equal(new[] { 0.0, 1, 1 }, new[] { at1.Integral, at1.PositivePart, at1.NegativePart });
            Assert.Equal(new[] { at0.Minimum, at0.Maximum, at0.Mean }, new[] { at1.Minimum, at1.Maximum, at1.Mean });
            // a datum that cuts through triangles
            var cut = Run(new TerrainPolygonStatistics(ramp, polygons) { Datum = 0.5 })[0];
            Assert.Equal(new[] { 2.0, 2.25, 0.25 }, new[] { cut.Integral, cut.PositivePart, cut.NegativePart });
            var third = Run(new TerrainPolygonStatistics(ramp, polygons) { Datum = 1.0 / 3 })[0];
            Assert.Equal(BitConverter.DoubleToInt64Bits(at0.Mean), BitConverter.DoubleToInt64Bits(third.Mean));
        }

        [Fact]
        public void TwoSurfaces_ReportTheDifferenceAndTheAreaOfEachKind()
        {
            var first = Grid(5, 5, 0, 0, 1, (x, y) => x);
            var second = Grid(5, 5, 1, 0, 1, (x, y) => x + 1);
            var r = Run(new TerrainPolygonStatistics(first, second, new[] { Polygon(Box(0, 0, 2, 1)), Polygon(Box(3, 3, 6, 5)) }));
            Assert.Equal(new[] { 2.0, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 0 }, Numbers(r[0]));
            Assert.Equal(new[] { 6.0, 1, 5, 0, 1, 4, 1, 1, 1, 1, 1, 0 }, Numbers(r[1]));
            var same = Run(new TerrainPolygonStatistics(first, new DMesh3(first), Mixed()), TerrainPolygonStatisticsStatus.PartialFailure);
            foreach (var s in same.Where(s => s.Status == PolygonHeightStatisticsStatus.Ok))
                Assert.Equal(new[] { 0.0, 0, 0, 0, 0, 0 }, Numbers(s).Skip(6));
        }

        [Fact]
        public void PiecesOfATiling_AddUpToTheWhole_AndHaveNoUncoveredArea()
        {
            var tin = Grid(9, 9, 0, 0, 1, Bumpy);
            var r = Run(new TerrainPolygonStatistics(tin, new[] {
                Polygon(Box(1.3, 0.7, 6.9, 7.1)),
                Polygon(Box(1.3, 0.7, 3.05, 7.1)),
                Polygon(Ring(3.05, 0.7, 6.9, 0.7, 3.05, 7.1)),
                Polygon(Ring(6.9, 0.7, 6.9, 7.1, 3.05, 7.1)) }));
            foreach (var p in r) Assert.Equal(0, p.UncoveredArea);
            Assert.Equal(r[0].CoveredArea, r[1].CoveredArea + r[2].CoveredArea + r[3].CoveredArea, 11);
            Assert.Equal(r[0].Integral, r[1].Integral + r[2].Integral + r[3].Integral, 11);
            Assert.Equal(r[0].PositivePart, r[1].PositivePart + r[2].PositivePart + r[3].PositivePart, 11);
            Assert.Equal(r[0].Maximum, Math.Max(r[1].Maximum, Math.Max(r[2].Maximum, r[3].Maximum)));
        }

        [Fact]
        public void Rectangles_AgreeWithTerrainCellVolumes()
        {
            var first = Grid(9, 9, 0, 0, 1, Bumpy);
            var second = Grid(12, 12, -0.7, -0.45, 0.83, (x, y) => Bumpy(y, x) * 0.5);
            var cells = new TerrainCellVolumes(first, second, 0.5, 0.25, 2.5, 3.5, 3, 2);
            Assert.True(cells.Compute());
            var polygons = new List<GeneralPolygon2d>();
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 3; ++i)
                    polygons.Add(Polygon(Box(0.5 + 2.5 * i, 0.25 + 3.5 * j, 3 + 2.5 * i, 3.75 + 3.5 * j)));
            var r = Run(new TerrainPolygonStatistics(first, second, polygons));
            for (int k = 0; k < r.Length; ++k) {
                Assert.Equal(cells.OverlapArea[k], r[k].CoveredArea, 10);
                Assert.Equal(cells.FillVolume[k], r[k].PositivePart, 9);
                Assert.Equal(cells.CutVolume[k], r[k].NegativePart, 9);
            }
        }

        [Fact]
        public void Wall_GivesNoHeightOfTheOtherSide_AndTJunctionsLeaveNothingUncovered()
        {
            var low = Grid(3, 3, 0, 0, 1, (x, y) => 0);
            MeshEditor.Append(low, Grid(5, 5, 2, 0, 0.5, (x, y) => 10));                       // hanging nodes on x = 2
            int a = low.AppendVertex(new Vector3d(2, 0, 0)), b = low.AppendVertex(new Vector3d(2, 2, 0)), c = low.AppendVertex(new Vector3d(2, 2, 10));
            low.AppendTriangle(a, b, c);                                                        // part of the wall: no plan area
            var r = Run(new TerrainPolygonStatistics(low, new[] { Polygon(Box(0, 0, 2, 2)), Polygon(Box(2, 0, 4, 2)), Polygon(Box(0.3, 0.1, 3.7, 1.9)) }));
            Assert.Equal(new[] { 0.0, 0 }, new[] { r[0].Minimum, r[0].Maximum });
            Assert.Equal(new[] { 10.0, 10 }, new[] { r[1].Minimum, r[1].Maximum });
            Assert.Equal(new[] { 0.0, 10 }, new[] { r[2].Minimum, r[2].Maximum });
            Assert.All(r, p => Assert.Equal(0, p.UncoveredArea));
            Assert.Equal(1.7 * 1.8 * 10, r[2].Integral, 12);
        }

        [Fact]
        public void HoleInsideAPieceOfTwoTriangles_IsCutOut()
        {
            // the common part of the two triangles is a hexagon; the hole is inside it, away from the boxes of all its edges
            var up = new DMesh3();
            up.AppendVertex(new Vector3d(0, 0, 0)); up.AppendVertex(new Vector3d(6, 0, 0)); up.AppendVertex(new Vector3d(3, 6, 0));
            up.AppendTriangle(0, 1, 2);
            var down = new DMesh3();
            down.AppendVertex(new Vector3d(0, 4, 1)); down.AppendVertex(new Vector3d(3, -2, 1)); down.AppendVertex(new Vector3d(6, 4, 1));
            down.AppendTriangle(0, 1, 2);
            var r = Run(new TerrainPolygonStatistics(up, down, new[] { Polygon(Box(-1, -3, 7, 7), Box(2.75, 1.75, 3.25, 2.25)) }))[0];
            Assert.Equal(new[] { 79.75, 11.75, 68, 6, 6, 56 }, Numbers(r).Take(6));
            Assert.Equal(11.75, r.Integral);
        }

        [Fact]
        public void SeamWithHangingNodes_LeavesExactlyNothingUncovered()
        {
            // two sheets that meet along the slanted line y = 3 x, the right one with more nodes on it
            var mesh = new DMesh3();
            void Fan(Vector3d apex, params int[] seam)
            {
                int a = mesh.AppendVertex(apex);
                var ids = seam.Select(k => mesh.AppendVertex(new Vector3d(k, 3 * k, 0))).ToArray();
                for (int i = 0; i + 1 < ids.Length; ++i)
                    mesh.AppendTriangle(a, ids[i], ids[i + 1]);
            }
            Fan(new Vector3d(-20, 17, 0), 0, 7);
            Fan(new Vector3d(27, 4, 0), 0, 1, 2, 3, 4, 5, 6, 7);
            var polygons = new[] {
                Polygon(Ring(-0.3, 2.9, 5.7, 3.1, 7.3, 14.9, 1.1, 11.3)),
                Polygon(Ring(0.11, 1.7, 3.9, 4.3, 5.13, 17.9, 0.7, 6.1)),
                Polygon(Ring(1.9, 3.3, 6.1, 11.7, 4.7, 16.3, 2.1, 12.9)),
                Polygon(Ring(0.37, 0.53, 4.01, 2.69, 6.83, 19.07, 0.59, 5.71)) };
            foreach (var r in Run(new TerrainPolygonStatistics(mesh, polygons)))
                Assert.Equal(0, r.UncoveredArea);
        }

        [Fact]
        public void Gaps_AreUncoveredArea()
        {
            var holed = Grid(9, 9, 0, 0, 1, Bumpy, (i, j) => !(i >= 2 && i < 4 && j >= 3 && j < 6));
            var r = Run(new TerrainPolygonStatistics(holed, new[] { Polygon(Box(0, 0, 8, 8)), Polygon(Box(2.5, 3.5, 3.5, 5.5)), Polygon(Box(5, 5, 7, 7)) }),
                TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(new[] { 64.0, 58, 6 }, Numbers(r[0]).Take(3));
            Assert.Equal(PolygonHeightStatisticsStatus.NoCoverage, r[1].Status);
            Assert.Equal(new[] { 2.0, 0, 2 }, Numbers(r[1]).Take(3));
            Assert.Equal(new[] { 4.0, 4, 0 }, Numbers(r[2]).Take(3));
        }

        [Fact]
        public void Rings_AreCheckedPerPolygon()
        {
            var plane = Grid(9, 9, 0, 0, 1, (x, y) => x);
            double nan = double.NaN;
            var square = Box(1, 1, 5, 5);
            var cases = new (GeneralPolygon2d, PolygonHeightStatisticsStatus)[] {
                (Polygon(Ring(1, 1, 5, 5, 5, 1, 1, 5)), PolygonHeightStatisticsStatus.SelfCrossingRing),
                (Polygon(Ring(1, 1, 5, 1, 3, 3, 5, 5, 1, 5, 3, 3)), PolygonHeightStatisticsStatus.SelfCrossingRing),   // touches itself at a point
                (Polygon(Ring(1, 1, 5, 1, 3, 1, 3, 4)), PolygonHeightStatisticsStatus.SelfCrossingRing),               // runs back along itself
                (Polygon(Ring(1, 1, 5, 1, 5, 5, 3, 1, 1, 5)), PolygonHeightStatisticsStatus.SelfCrossingRing),         // a corner on an edge
                (Polygon(square, Box(6, 6, 7, 7)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),
                (Polygon(square, Box(4, 4, 6, 6)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),
                (Polygon(square, Box(1, 2, 2, 3)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),               // shares a piece of an edge
                (Polygon(square, Box(2, 2, 4, 4), Box(2.5, 2.5, 3, 3)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),
                (Polygon(square, Box(2.5, 2.5, 3, 3), Box(2, 2, 4, 4)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),
                (Polygon(square, Box(2, 2, 3, 3), Box(3, 2, 4, 3)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),   // two holes share an edge
                (Polygon(square, Ring(5, 3, 6, 2, 6, 4)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),         // outside, at one point of the outline
                (Polygon(Ring(1, 1, 2, 2, 3, 3)), PolygonHeightStatisticsStatus.NoArea),
                (Polygon(square, Box(1, 1, 5, 3), Box(1, 3, 5, 5)), PolygonHeightStatisticsStatus.HoleOutsideOrCrossing),
                (Polygon(Ring(1, 1, 2, 2)), PolygonHeightStatisticsStatus.TooFewPoints),
                (Polygon(Ring(1, 1, 2, 2, 2, 2, 1, 1)), PolygonHeightStatisticsStatus.TooFewPoints),
                (Polygon(Ring(1, 1, nan, 2, 3, 1)), PolygonHeightStatisticsStatus.NonFinite),
                (Polygon(square, Ring(2, 2, double.PositiveInfinity, 2, 3, 3)), PolygonHeightStatisticsStatus.NonFinite),
                (Polygon(Ring(0, 0, 1e61, 0, 0, 1)), PolygonHeightStatisticsStatus.OutOfRange),
                // accepted: a closing point and a doubled point; holes that touch the outer ring and each other at points
                (Polygon(Ring(1, 1, 3, 1, 3, 1, 3, 3, 1, 3, 1, 1)), PolygonHeightStatisticsStatus.Ok),
                (Polygon(square, Box(2, 2, 3, 3), Box(3, 3, 4, 4)), PolygonHeightStatisticsStatus.Ok),                  // edges in line, one common point
                (Polygon(square, Ring(1, 3, 2, 2, 3, 3, 2, 4), Box(3, 3, 4, 4)), PolygonHeightStatisticsStatus.Ok) };
            var r = Run(new TerrainPolygonStatistics(plane, cases.Select(c => c.Item1).ToList()), TerrainPolygonStatisticsStatus.PartialFailure);
            for (int i = 0; i < cases.Length; ++i) {
                Assert.True(cases[i].Item2 == r[i].Status, $"polygon {i}: {r[i].Status} {r[i].Message}");
                Assert.Equal(r[i].Status != PolygonHeightStatisticsStatus.Ok, r[i].Message.Length > 0);
            }
            Assert.Equal(new[] { 4.0, 4 }, Numbers(r[cases.Length - 3]).Take(2));
            Assert.Equal(new[] { 14.0, 14 }, Numbers(r[cases.Length - 2]).Take(2));
            Assert.Equal(new[] { 13.0, 13 }, Numbers(r[cases.Length - 1]).Take(2));
        }

        [Fact]
        public void RefusedCalls_GiveNoResults()
        {
            var plane = Grid(3, 3, 0, 0, 1, (x, y) => x);
            var polygons = new[] { Polygon(Box(0, 0, 1, 1)) };
            var folded = new DMesh3(plane);
            folded.AppendTriangle(folded.AppendVertex(new Vector3d(0, 0, 5)), folded.AppendVertex(new Vector3d(1, 0, 5)), folded.AppendVertex(new Vector3d(0, 1, 5)));
            var bad = new (TerrainPolygonStatistics, TerrainPolygonStatisticsStatus)[] {
                (new TerrainPolygonStatistics(null, polygons), TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, (DMesh3)null, polygons), TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, null), TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, new GeneralPolygon2d[] { null }), TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(new DMesh3(), polygons), TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, plane, polygons) { Datum = 1 }, TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, polygons) { Datum = double.NaN }, TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(plane, polygons) { UpAxis = (TerrainUpAxis)7 }, TerrainPolygonStatisticsStatus.InvalidInput),
                (new TerrainPolygonStatistics(folded, polygons), TerrainPolygonStatisticsStatus.NotHeightField),
                (new TerrainPolygonStatistics(plane, folded, polygons), TerrainPolygonStatisticsStatus.NotHeightField),
                (new TerrainPolygonStatistics(Grid(3, 3, 0, 0, 1e-4, (x, y) => 0), polygons), TerrainPolygonStatisticsStatus.OutOfRange),
                (new TerrainPolygonStatistics(plane, polygons) { CancelF = () => true }, TerrainPolygonStatisticsStatus.Cancelled) };
            foreach (var (op, status) in bad) {
                Assert.Empty(Run(op, status));
                Assert.NotEqual("", op.Message);
            }
        }

        [Fact]
        public void Cancel_AtEveryCall_LeavesNoResults_AndTheInstanceStillWorks()
        {
            var tin = Grid(33, 33, 0, 0, 0.25, Bumpy);
            var op = new TerrainPolygonStatistics(tin, Mixed());
            var expected = Run(new TerrainPolygonStatistics(tin, Mixed()));
            int calls = 0;
            op.CancelF = () => { ++calls; return false; };
            Run(op);
            int total = calls;
            Assert.True(total > 5);
            for (int stop = 1; stop <= total; stop += 1 + total / 17) {
                int left = stop;
                op.CancelF = () => --left <= 0;
                Assert.Empty(Run(op, TerrainPolygonStatisticsStatus.Cancelled));
            }
            op.CancelF = null;
            AssertBitEqual(expected, Run(op));
        }

        [Fact]
        public void Reuse_ComputeTwice_AndAfterAChange()
        {
            var tin = Grid(9, 9, 0, 0, 1, Bumpy);
            var other = Grid(9, 9, 0.5, 0.5, 1, (x, y) => Bumpy(y, x));
            var op = new TerrainPolygonStatistics(tin, other, Mixed());
            var first = Run(op, TerrainPolygonStatisticsStatus.Ok);
            AssertBitEqual(first, Run(op));
            tin.SetVertex(40, tin.GetVertex(40) + new Vector3d(0, 0, 3));
            var moved = Run(op);
            AssertBitEqual(Run(new TerrainPolygonStatistics(tin, other, Mixed())), moved);
            Assert.NotEqual(first[0].Integral, moved[0].Integral);
        }

        [Fact]
        public void TriangleAndVertexOrder_AndSerialAgainstParallel_GiveTheSameBits()
        {
            var tin = Grid(33, 33, 0.1, 0.2, 0.25, Bumpy);          // several blocks of triangles per polygon
            var other = Grid(27, 27, 0.0, 0.0, 0.31, (x, y) => 0.7 * Bumpy(y, x));
            foreach (var second in new[] { null, other }) {
                Func<DMesh3, DMesh3, TerrainPolygonStatistics> make = (a, b) => b == null
                    ? new TerrainPolygonStatistics(a, Mixed()) { Datum = 0.3 } : new TerrainPolygonStatistics(a, b, Mixed());
                var expected = Run(make(tin, second));
                AssertBitEqual(expected, Run(make(Shuffled(tin, 5), second == null ? null : Shuffled(second, 6))), "shuffled");
                gParallel.SerialOnThisThread = true;
                try {
                    AssertBitEqual(expected, Run(make(tin, second)), "serial");
                } finally {
                    gParallel.SerialOnThisThread = false;
                }
                for (int k = 0; k < 3; ++k)
                    AssertBitEqual(expected, Run(make(tin, second)), "repeated");
            }
        }

        // vertex ids and triangle order permuted, the corners of each triangle rotated
        static DMesh3 Shuffled(DMesh3 mesh, int seed)
        {
            var random = new Random(seed);
            var order = mesh.VertexIndices().OrderBy(_ => random.Next()).ToArray();
            var id = new Dictionary<int, int>();
            var copy = new DMesh3();
            foreach (int v in order) id[v] = copy.AppendVertex(mesh.GetVertex(v));
            foreach (int t in mesh.TriangleIndices().OrderBy(_ => random.Next())) {
                Index3i tri = mesh.GetTriangle(t);
                int r = random.Next(3);
                copy.AppendTriangle(id[tri[r]], id[tri[(r + 1) % 3]], id[tri[(r + 2) % 3]]);
            }
            return copy;
        }

        static TerrainPolygonStatistics Transformed(Similarity s, bool two, double datum)
        {
            Func<DMesh3, DMesh3> map = mesh => {
                var copy = new DMesh3(mesh);
                foreach (int v in copy.VertexIndices()) copy.SetVertex(v, s.Apply(copy.GetVertex(v)));
                return copy;
            };
            var polygons = Mixed().Select(p => Polygon(new Polygon2d(p.Outer.Vertices.Select(s.Apply2d).ToList()),
                p.Holes.Select(h => new Polygon2d(h.Vertices.Select(s.Apply2d).ToList())).ToArray())).ToList();
            var first = map(Grid(9, 9, 0, 0, 1, Bumpy));
            return two ? new TerrainPolygonStatistics(first, map(Grid(9, 9, 0.5, 0.5, 1, (x, y) => Bumpy(y, x))), polygons)
                : new TerrainPolygonStatistics(first, polygons) { Datum = s.Apply(new Vector3d(0, 0, datum)).z };
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Invariance_UnderSimilaritiesOfThePlane(string name)
        {
            var s = Similarity.ByName(name);
            foreach (bool two in new[] { false, true }) {
                var a = Run(Transformed(Similarity.Identity, two, 0.3));
                var b = Run(Transformed(s, two, 0.3));
                double k = s.Scale, resolution = 1000 * s.Resolution(8) + 1e-12;
                for (int i = 0; i < a.Length; ++i) {
                    double[] want = Numbers(a[i]), got = Numbers(b[i]);
                    for (int f = 0; f < want.Length; ++f) {
                        bool area = f < 6, height = f >= 6 && f < 9;
                        double back = area ? got[f] / (k * k) : height && !two ? (got[f] - s.Translation.z) / k : height ? got[f] / k : got[f] / (k * k * k);
                        Assert.True(Math.Abs(back - want[f]) <= resolution * (area || height ? 1 : 100), $"{name} polygon {i} number {f}: {back} != {want[f]}");
                    }
                }
            }
        }

        [Fact]
        public void PowersOfTwo_ScaleTheResultsBitForBit()
        {
            foreach (bool two in new[] { false, true }) {
                var a = Run(Transformed(Similarity.Identity, two, 0.3));
                foreach (int e in new[] { -10, -3, 1, 10, 100, 190 }) {
                    var s = new Similarity("2^" + e, Math.Pow(2, e), Matrix3d.Identity, Vector3d.Zero);
                    var b = Run(Transformed(s, two, 0.3));
                    double k = s.Scale;
                    foreach (var r in b) {
                        r.PolygonArea /= k * k; r.CoveredArea /= k * k; r.UncoveredArea /= k * k;
                        r.FirstOnlyArea /= k * k; r.SecondOnlyArea /= k * k; r.NeitherArea /= k * k;
                        r.Minimum /= k; r.Maximum /= k; r.Mean /= k;
                        r.Integral /= k * k * k; r.PositivePart /= k * k * k; r.NegativePart /= k * k * k;
                    }
                    AssertBitEqual(a, b, "2^" + e);
                }
            }
        }

        [Fact]
        public void UpAxes_GiveTheSameNumbers()
        {
            var tin = Grid(9, 9, 0, 0, 1, Bumpy);
            var expected = Run(new TerrainPolygonStatistics(tin, Mixed()) { Datum = 0.3 });
            foreach (var (up, turn) in new (TerrainUpAxis, Func<Vector3d, Vector3d>)[] {
                (TerrainUpAxis.Y, v => new Vector3d(v.y, v.z, v.x)), (TerrainUpAxis.X, v => new Vector3d(v.z, v.x, v.y)) }) {
                var turned = new DMesh3(tin);
                foreach (int v in turned.VertexIndices()) turned.SetVertex(v, turn(turned.GetVertex(v)));
                AssertBitEqual(expected, Run(new TerrainPolygonStatistics(turned, Mixed()) { Datum = 0.3, UpAxis = up }), up.ToString());
            }
        }

        [Fact]
        public void Numbers_HaveSmallFiniteBounds_FarFromTheOrigin()
        {
            var tin = Grid(9, 9, 632117.25, 5712043.5, 1.001, (x, y) => 400 + Math.Round(Bumpy(x - 632000, y - 5712000) * 0.37, 3));
            var r = Run(new TerrainPolygonStatistics(tin, new[] { Polygon(Box(632118, 5712044, 632124, 5712050)) }))[0];
            Assert.Equal(36, r.CoveredArea);
            Assert.InRange(r.AreaErrorBound, 0, 36e-12);
            Assert.InRange(r.ValueErrorBound, 0, 1e-12);
            Assert.InRange(r.IntegralErrorBound, 0, 1e-10);
            Assert.InRange(r.Mean, r.Minimum, r.Maximum);
            Assert.Equal(r.Mean * r.CoveredArea, r.Integral, 8);
        }

        // ---- found by the review: faults that the tests above did not notice ---------------------------------------------

        [Fact]
        public void Datum_WithMoreDigitsThanTheHeights()
        {
            var mesh = Grid(5, 5, 0, 0, 1, (x, y) => x == 4 && y == 4 ? 1024 : 0);
            var r = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(0, 0, 2, 2)) }) { Datum = 0.1 });
            Assert.Equal(0.4, r[0].NegativePart);
        }

        [Fact]
        public void RingDirection_DoesNotMatter()
        {
            var mesh = Grid(9, 9, 0, 0, 1, Bumpy);
            var a = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(1.5, 1.5, 6.5, 6.5), Box(3.25, 3.25, 4.75, 4.75)) }));
            var b = Run(new TerrainPolygonStatistics(mesh, new[] {
                Polygon(Ring(1.5, 1.5, 1.5, 6.5, 6.5, 6.5, 6.5, 1.5), Ring(3.25, 3.25, 3.25, 4.75, 4.75, 4.75, 4.75, 3.25)) }));
            AssertBitEqual(a, b);
        }

        [Fact]
        public void PolygonThatOnlyTouchesTheTerrainAlongTheAxis_HasNoCoverage()
        {
            var r = Run(new TerrainPolygonStatistics(Grid(3, 3, 0, 0, 1, (x, y) => 1), new[] { Polygon(Ring(0.25, 0, 0.5, -1, 1.5, -1, 1.5, 0)) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(PolygonHeightStatisticsStatus.NoCoverage, r[0].Status);
            Assert.Equal(0, r[0].CoveredArea);
        }

        [Theory]
        [InlineData(new double[] { 0, 0, 4, 0, 4, 4, 2, 0, 0, 4 })]                      // a corner on an earlier edge
        [InlineData(new double[] { 4, 4, 2, 0, 0, 4, 0, 0, 4, 0 })]                      // the same ring: the corner is on a later edge
        public void RingWithACornerOnAnotherEdge_IsRefused(double[] xy)
        {
            var r = Run(new TerrainPolygonStatistics(Grid(9, 9, 0, 0, 1, Bumpy), new[] { Polygon(Ring(xy)) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(PolygonHeightStatisticsStatus.SelfCrossingRing, r[0].Status);
        }

        [Fact]
        public void Bounds_HoldForVerySmallNumbers()
        {
            // heights below the smallest normal double: the lowest height, half of x at 1, is not a double
            double tiny = 7 * double.Epsilon;
            var r = Run(new TerrainPolygonStatistics(Grid(5, 5, 0, 0, 1, (x, y) => x * tiny), new[] { Polygon(Box(0.5, 0.5, 1.5, 1.5)) }));
            Assert.True(r[0].ValueErrorBound > 0, $"{r[0].Minimum} {r[0].ValueErrorBound}");
        }

        [Theory]
        [InlineData(1e-17)] [InlineData(1e-30)] [InlineData(1e-40)]
        public void NarrowStripOfCoverage_NoNumberWithoutABound(double width)
        {
            // covered: width x 1, heights x + 2y from 2 to 4, mean 3 (+ width / 2)
            var r = Run(new TerrainPolygonStatistics(Grid(5, 5, 0, 0, 1, (x, y) => x + 2 * y), new[] { Polygon(Box(-3, 1, width, 2)) }))[0];
            Assert.True(r.ValueErrorBound < 0.01, $"bound {r.ValueErrorBound}");
            Assert.True(double.IsNaN(r.Mean) || Covers(r.Mean, r.ValueErrorBound, 3, 1), $"mean {r.Mean} +- {r.ValueErrorBound}");
        }

        [Fact]
        public void ErrorBounds_AreTheSameForEveryTriangleOrder()
        {
            var mesh = Grid(9, 9, 0, 0, 1, (x, y) => Math.Sin(3 * x + y));
            var turned = new DMesh3(false, false, false);
            foreach (int v in mesh.VertexIndices()) turned.AppendVertex(mesh.GetVertex(v));
            foreach (int t in mesh.TriangleIndices().Reverse()) turned.AppendTriangle(mesh.GetTriangle(t));
            var a = Run(new TerrainPolygonStatistics(mesh, Mixed().Skip(3).ToList()));
            var b = Run(new TerrainPolygonStatistics(turned, Mixed().Skip(3).ToList()));
            for (int i = 0; i < a.Length; ++i) {
                Assert.Equal(a[i].ValueErrorBound, b[i].ValueErrorBound);
                Assert.Equal(a[i].IntegralErrorBound, b[i].IntegralErrorBound);
                Assert.Equal(Numbers(a[i]), Numbers(b[i]));
            }
        }

        [Fact]
        public void AGiganticPolygonAndAVeryNarrowStrip_KeepTheMean()
        {
            var plane = Grid(5, 5, 0, 0, 1, (x, y) => x + 2 * y);
            var r = Run(new TerrainPolygonStatistics(plane, new[] { Polygon(Box(-1e40, -1e40, 1e40, 1e40)), Polygon(Box(-3, 1, 1e-30, 2)) }));
            Assert.Equal(16, r[0].CoveredArea, 9);
            Assert.Equal(6, r[0].Mean, 9);
            Assert.Equal(96, r[0].Integral, 9);
            Assert.Equal(3, r[1].Mean, 9);
            Assert.True(r[1].ValueErrorBound < 1e-9, $"bound {r[1].ValueErrorBound}");
        }


        [Fact]
        public void ANumberThatCannotBeBounded_IsNaN_AndTheOthersKeepTheirBound()
        {
            // the covered strip of width 1e-40 lies 1000 away from the corner the areas are summed from: its area drowns in the rounding
            var mesh = Grid(5, 5, 0, 0, 1, (x, y) => x + 2 * y);
            MeshEditor.Append(mesh, Grid(2, 2, -1000, 0, 1, (x, y) => 0));
            var r = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(-3, 1, 1e-40, 2)) }))[0];
            Assert.True(double.IsNaN(r.Mean), $"mean {r.Mean} +- {r.ValueErrorBound}");
            Assert.True(Math.Abs(r.CoveredArea - 1e-40) <= r.AreaErrorBound, $"area {r.CoveredArea} +- {r.AreaErrorBound}");   // drowned, but within its bound
            Assert.Equal(2, r.Minimum);
            Assert.Equal(4, r.Maximum);
            Assert.True(r.ValueErrorBound < 1e-9, $"bound {r.ValueErrorBound}");
        }

        [Fact]
        public void ALongRing_IsCheckedAndCut_LikeAShortOne()
        {
            // 2000 points: the edges are searched by their y range; a square with every side split into 500 pieces is the same region
            var mesh = Grid(9, 9, 0, 0, 1, Bumpy);
            var split = new List<Vector2d>();
            var corners = new[] { new Vector2d(1.5, 1.25), new Vector2d(6.5, 1.25), new Vector2d(6.5, 6.75), new Vector2d(1.5, 6.75) };
            for (int c = 0; c < 4; ++c)
                for (int i = 0; i < 500; ++i)
                    split.Add(corners[c] + (i / 512.0) * (corners[(c + 1) % 4] - corners[c]));
            var hole = Box(3, 3, 5, 5);
            var a = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(corners), hole) }));
            var b = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(split), hole) }));
            for (int k = 0; k < Numbers(a[0]).Length; ++k)
                Assert.Equal(Numbers(a[0])[k], Numbers(b[0])[k], 9);

            // without the hole, and with both rings split: long straight sides, where all edges of a side have the same height range
            var holeSplit = new List<Vector2d>();
            for (int c = 0; c < 4; ++c)
                for (int i = 0; i < 64; ++i)
                    holeSplit.Add(hole[c] + (i / 64.0) * (hole[(c + 1) % 4] - hole[c]));
            var one = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(corners)) }));
            var many = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(split)) }));
            var both = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(split), new Polygon2d(holeSplit)) }));
            for (int k = 0; k < Numbers(a[0]).Length; ++k) {
                Assert.Equal(Numbers(one[0])[k], Numbers(many[0])[k], 9);
                Assert.Equal(Numbers(a[0])[k], Numbers(both[0])[k], 9);
            }

            var crossed = new List<Vector2d>(split);
            (crossed[700], crossed[1700]) = (crossed[1700], crossed[700]);
            var r = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(new Polygon2d(crossed)) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(PolygonHeightStatisticsStatus.SelfCrossingRing, r[0].Status);
        }

        [Fact]
        public void AnEmptyListOfPolygons_IsInvalidInput()
        {
            var op = new TerrainPolygonStatistics(Grid(3, 3, 0, 0, 1, (x, y) => 0), new List<GeneralPolygon2d>());
            Assert.False(op.Compute());
            Assert.Equal(TerrainPolygonStatisticsStatus.InvalidInput, op.Status);
        }

        [Fact]
        public void TheMessageNamesTheFirstPairOfEdgesThatCross()
        {
            // edge 0 crosses the edges 2 and 3; edge 3 lies further left, so the edge search meets it first
            var r = Run(new TerrainPolygonStatistics(Grid(3, 3, 0, 0, 1, (x, y) => 0), new[] { Polygon(Ring(0, 0, 10, 0, 8, 2, 8, -2, 2, 2)) }),
                TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal("ring 0: edges 0 and 2 cross or touch", r[0].Message);
        }


        /// <summary>
        /// Rings and gaps with edges on the axes: the margin of an edge's box is relative, so there is none at 0, and an edge there only touches the
        /// boxes beside it. The terrain is a set of unit cells, so the areas can be counted.
        /// </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        public void EdgesOnTheAxes_AreNotLost(int pattern)
        {
            bool Cell(int i, int j) => (((3 * i + 5 * j + i * j + pattern) % 7) + 7) % 7 > 2;
            var mesh = new DMesh3();
            for (int i = -4; i < 4; ++i)
                for (int j = -4; j < 4; ++j) {
                    if (!Cell(i, j)) continue;
                    int a = mesh.AppendVertex(new Vector3d(i, j, 1)), b = mesh.AppendVertex(new Vector3d(i + 1, j, 1));
                    int c = mesh.AppendVertex(new Vector3d(i + 1, j + 1, 1)), d = mesh.AppendVertex(new Vector3d(i, j + 1, 1));
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            var polygons = new List<GeneralPolygon2d>();
            var expected = new List<int>();
            for (int x0 = -3; x0 <= 0; ++x0)
                for (int x1 = Math.Max(0, x0 + 1); x1 <= 3; ++x1)
                    for (int y0 = -3; y0 <= 0; ++y0)
                        for (int y1 = Math.Max(0, y0 + 1); y1 <= 3; ++y1) {
                            var corners = new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) };
                            var ring = new Polygon2d();
                            for (int c = 0; c < 4; ++c)
                                for (int k = 0; k < 8; ++k)
                                    ring.AppendVertex(corners[c] + (k / 8.0) * (corners[(c + 1) % 4] - corners[c]));
                            polygons.Add(new GeneralPolygon2d(ring));
                            int count = 0;
                            for (int i = x0; i < x1; ++i)
                                for (int j = y0; j < y1; ++j)
                                    if (Cell(i, j)) ++count;
                            expected.Add(count);
                        }
            var op = new TerrainPolygonStatistics(mesh, polygons);
            op.Compute();
            Assert.Equal(expected.Count, op.Results.Count);
            for (int p = 0; p < expected.Count; ++p) {
                Assert.Equal(expected[p], op.Results[p].CoveredArea, 12);
                if (expected[p] > 0) Assert.Equal(expected[p], op.Results[p].Integral, 12);
            }
        }

        [Fact]
        public void HolesThatShareAPieceOfAnEdgeOnAnAxis_AreRefused()
        {
            Polygon2d Split(Polygon2d p)
            {
                var ring = new Polygon2d();
                for (int c = 0; c < 4; ++c)
                    for (int k = 0; k < 8; ++k)
                        ring.AppendVertex(p[c] + (k / 8.0) * (p[(c + 1) % 4] - p[c]));
                return ring;
            }
            var r = Run(new TerrainPolygonStatistics(Grid(3, 3, -1, -1, 1, (x, y) => 0), new[] {
                Polygon(Box(-5, -5, 5, 5), Split(Box(-2, -1, 0, 1)), Split(Box(0, -1, 2, 1))) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal(PolygonHeightStatisticsStatus.HoleOutsideOrCrossing, r[0].Status);
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ManyHoles_InAnyOrder_AreCutOut(bool shuffled)
        {
            // 144 unit holes: holes are compared with the holes near them only, and their rings are searched as one tree
            var mesh = Grid(33, 33, 0, 0, 1, (x, y) => x);
            var holes = new List<Polygon2d>();
            for (int i = 0; i < 12; ++i)
                for (int j = 0; j < 12; ++j)
                    holes.Add(Box(2 + 2.25 * i + 0.25, 2 + 2.25 * j + 0.25, 2 + 2.25 * i + 1.25, 2 + 2.25 * j + 1.25));
            if (shuffled) {
                var random = new Random(1);
                holes = holes.OrderBy(_ => random.Next()).ToList();
            }
            var r = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(1, 1, 31, 31), holes.ToArray()) }));
            Assert.Equal(900 - 144, r[0].CoveredArea, 9);
            Assert.Equal((900 - 144) * 16.0 + 144 * 16.0 - holes.Sum(h => (h[0].x + h[1].x) / 2), r[0].Integral, 8);

            holes.Add(Box(holes[77][0].x + 0.25, holes[77][0].y + 0.25, holes[77][0].x + 0.5, holes[77][0].y + 0.5));    // a hole in a hole
            var bad = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(1, 1, 31, 31), holes.ToArray()) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal("ring 145 is inside ring 78", bad[0].Message);

            holes[144] = Box(40, 40, 41, 41);                   // far from the outer ring and from every hole
            bad = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(1, 1, 31, 31), holes.ToArray()) }), TerrainPolygonStatisticsStatus.PartialFailure);
            Assert.Equal("ring 145 is outside the outer ring", bad[0].Message);
        }

        [Fact]
        public void LongSlantedHoles_AreCutOut()
        {
            // 80 thin parallelograms across the grid: their boxes meet far more triangles than their edges do
            var mesh = Grid(41, 33, 0, 0, 1, (x, y) => x);
            var holes = new List<Polygon2d>();
            for (int i = 0; i < 80; ++i) {
                double x = 2 + 0.2 * i;
                holes.Add(Ring(x, 2, x + 0.1, 2, x + 15.1, 28, x + 15, 28));
            }
            var r = Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(Box(1, 1, 39, 31), holes.ToArray()) }));
            double area = 0, moment = 0;
            foreach (var h in holes) {
                double one = 26 * (h[1].x - h[0].x);
                area += one;
                moment += one * (h[0].x + h[1].x + h[2].x + h[3].x) / 4;
            }
            Assert.Equal(38 * 30 - area, r[0].CoveredArea, 9);
            Assert.Equal(30 * (39.0 * 39 - 1) / 2 - moment, r[0].Integral, 8);
        }

        // the review's inputs for the doubles that decide a side: coordinates many magnitudes apart, where their rounding is largest
        static PolygonHeightStatistics OnTriangles(double[] xy, string triangles, Polygon2d polygon, Func<int, double> height = null)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < xy.Length / 2; ++i)
                mesh.AppendVertex(new Vector3d(xy[2 * i], xy[2 * i + 1], height?.Invoke(i) ?? i));
            foreach (string t in triangles.Split(' '))
                mesh.AppendTriangle(t[0] - '0', t[1] - '0', t[2] - '0');
            return Run(new TerrainPolygonStatistics(mesh, new[] { Polygon(polygon) }))[0];
        }

        [Fact]
        public void ADenominatorBeyondTheDoubles_DecidesNothing()
        {
            // the common denominator of a cut point overflows: its quotient must not read as 0
            double a = Math.Pow(2, -509), n = Math.Pow(2, -457);
            var r = OnTriangles(new[] { -0.5, 0.5, 0.5, 0.5, 0.5, n, -n, 0, -0.5, -2 * n, -0.5, -3, 0.5, -3, 0, -2 }, "031 132 043 567",
                Ring(-1, 1, -1, -2 * n + a, 5, 10 * n, 5, 1), i => 1);
            Assert.Equal(0.5, r.CoveredArea, 9);
        }

        [Fact]
        public void TheRoundingOfBothProducts_IsAllowedFor()
        {
            var r = OnTriangles(new[] { 9.466330862652142E-30, 0, 3.454467422037778E-77, -40, -40, 8, 4, 24 }, "012 023",
                Ring(-4.489733029880534E+51, -20, 2, 4, -24, -1.7516230804060213E-46));
            Assert.Equal(95.86, r.CoveredArea, 2);
            r = OnTriangles(new[] { 0.0, -20, 5, -24, -2, -4 }, "012",
                Ring(1.7859177988785547E-101, -536870912, -5.714936956411375E-101, 16, 8, 0));
            Assert.Equal(25.71, r.CoveredArea, 2);
        }

        [Fact]
        public void ATurnWithinTheRounding_IsDecidedExactly()
        {
            var r = OnTriangles(new[] { 1, -8.096408020401042E-79, -0.25, 0, -1.25, 0.25 }, "012",
                Ring(1, 2.4289224061203126E-78, -1.5, 5.397605346934028E-79, -2, -2.698802673467014E-79, -1, 8.096408020401042E-79));
            Assert.Equal(2.59, r.Minimum / 1e-77, 2);
        }
    }
}
