// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Breaklines, outline and holes of <see cref="TerrainScatteredTIN"/> (issue #3844), judged by <see cref="TerrainLineChecker"/> in whole
    /// numbers without library code. The numbers in the test names' comments are those of the design's list of tests.
    /// </summary>
    public class TerrainScatteredTINBreaklineTests
    {
        const double E0 = 324300, N0 = 5642300;   // UTM size

        sealed class Case
        {
            public List<Vector3d> Points = new List<Vector3d>();
            public List<TerrainBreakline> Lines = new List<TerrainBreakline>();
            public Vector2d[] Outline;
            public List<Vector2d[]> Holes = new List<Vector2d[]>();
            public double MaxError = 0.1;

            public TerrainScatteredTIN Make() => new TerrainScatteredTIN(Points) {
                MaxError = MaxError, Breaklines = Lines, Outline = Outline, Holes = Holes
            };

            public TerrainLineChecker Checker() => new TerrainLineChecker(Points, Lines, Outline, Holes, MaxError);

            /// <summary> computes and checks everything the checker knows </summary>
            public TerrainScatteredTIN Good()
            {
                TerrainScatteredTIN tin = Make();
                Assert.True(tin.Compute(), tin.Status + " " + tin.Message);
                Assert.True(tin.Result.CheckValidity(true, FailMode.ReturnOnly));
                TerrainLineChecker checker = Checker();
                TerrainLineChecker.Snapshot result = TerrainLineChecker.Snapshot.Of(tin);
                Assert.Equal(new List<string>(), checker.Check(result));
                if (Lines.Count > 0) {
                    double worst = checker.LargestContradiction(out double unsure);
                    Assert.True(worst <= MaxError + unsure);
                    if (tin.LineHeightGap != null) {
                        var bare = new TerrainScatteredTIN(Points) { MaxError = MaxError };
                        Assert.True(bare.Compute());
                        Assert.Equal(new List<string>(), checker.CheckGaps(result, bare.Result, worst > 0 ? MaxError : 0));
                    }
                }
                return tin;
            }
        }

        static TerrainBreakline Line(params double[] xyz)
        {
            var p = new List<Vector3d>();
            for (int i = 0; i < xyz.Length; i += 3) p.Add(new Vector3d(xyz[i], xyz[i + 1], xyz[i + 2]));
            return new TerrainBreakline(p, TerrainBreaklineHeights.FromInput);
        }

        static Vector2d[] Ring(params double[] xy) => Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();
        static Vector2d[] Box(double x0, double y0, double x1, double y1) => Ring(x0, y0, x1, y0, x1, y1, x0, y1);

        /// <summary> n x n points of a height function on [0, size]^2, jittered so that none lies on a line of a test, corners included </summary>
        static List<Vector3d> Scan(int n, double size, Func<double, double, double> z, int seed = 1, double ox = 0, double oy = 0)
        {
            var r = new Random(seed);
            var p = new List<Vector3d>();
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    double x = (i + 0.8 * r.NextDouble()) * size / n, y = (j + 0.8 * r.NextDouble()) * size / n;
                    p.Add(new Vector3d(ox + x, oy + y, z(x, y)));
                }
            foreach ((double x, double y) in new[] { (0.0, 0.0), (size, 0.0), (0.0, size), (size, size) }) p.Add(new Vector3d(ox + x, oy + y, z(x, y)));
            return p;
        }

        static double Hills(double x, double y) => 2 * Math.Sin(0.9 * x) * Math.Cos(0.7 * y) + 0.1 * x;
        static double Flat(double x, double y) => 0;

        // Every triangle and line piece by positions, so that two results compare without their numbering.
        static string Shape(TerrainScatteredTIN tin, double scale = 1)
        {
            string P(int v) { Vector3d p = tin.Result.GetVertex(v) * scale; return FormattableString.Invariant($"{p.x:R},{p.y:R},{p.z:R}"); }
            string Turned(string a, string b, string c) => new[] { a + " " + b + " " + c, b + " " + c + " " + a, c + " " + a + " " + b }.OrderBy(s => s, StringComparer.Ordinal).First();
            IEnumerable<string> tris = tin.Result.TriangleIndices().Select(t => tin.Result.GetTriangle(t)).Select(t => Turned(P(t.a), P(t.b), P(t.c)));
            IEnumerable<string> lines = tin.BreaklineEdges.Select(e => string.CompareOrdinal(P(e.a), P(e.b)) < 0 ? P(e.a) + " " + P(e.b) : P(e.b) + " " + P(e.a));
            return string.Join("\n", tris.OrderBy(s => s, StringComparer.Ordinal).Concat(lines.OrderBy(s => s, StringComparer.Ordinal)));
        }

        // ------------------------------------------------- known terrain

        /// <summary> Two planes that meet in a ridge: with the ridge as a line the surface is exact with the corners and the ridge's ends alone. </summary>
        [Fact]
        public void Ridge_NeedsNoPointsWithTheLine()
        {
            double Ridge(double x, double y) => 10 - Math.Abs(x - 5);
            var c = new Case { Points = Scan(30, 10, Ridge), MaxError = 0.02 };
            c.Lines.Add(Line(5, 0, 10, 5, 10, 10));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(6, tin.Result.VertexCount);
            Assert.Single(tin.BreaklineEdges);
            Assert.Empty(tin.StepTriangles);
            // (no point lies on the ridge, so without the line the surface cuts it off: that is what the line is for, and it is reported)
            Assert.Equal(5, tin.LineHeightGap[0]);   // at its ends on the border
            Assert.False(tin.LinesAgree);
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = 0.02 };
            Assert.True(bare.Compute());
            Assert.True(bare.Result.VertexCount > 30, "the canary sees no gain: " + bare.Result.VertexCount);
        }

        /// <summary> A step (a kerb 1 m high, 0.2 wide): crest and toe as lines give the exact surface. </summary>
        [Fact]
        public void Step_CrestAndToe_ExactSurface()
        {
            double Step(double x, double y) => x <= 5 ? 0 : x >= 5.2 ? 1 : (x - 5) / 0.2;
            var c = new Case { Points = Scan(40, 10, Step), MaxError = 1e-9 };
            c.Lines.Add(Line(5, 0, 0, 5, 10, 0));
            c.Lines.Add(Line(5.2, 0, 1, 5.2, 10, 1));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(8, tin.Result.VertexCount);
            Assert.Equal(2, tin.BreaklineEdges.Count);
        }

        // ------------------------------------------------- the design's list

        // 1: a line vertex 1.8 cm beside another line, a third line starting inside that gap, 1 m higher; also with the second crossing the first
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LinesCloserThanTheirHeights_NoneMovesOverAnother(bool crossing)
        {
            var c = new Case { Points = Scan(12, 10, (x, y) => 0, 3).Select(p => new Vector3d(p.x, p.y - 5, p.z)).ToList(), MaxError = 0.2 };
            c.Lines.Add(Line(0, 0, 0, 10, 0, 0));
            c.Lines.Add(crossing ? Line(3, 0.018, 0, 5, -2, 0) : Line(3, 0.018, 0, 5, 2, 0));
            c.Lines.Add(Line(4, 0.006, 1, 4.5, 0.012, 1));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(crossing ? 1 : 0, tin.Junctions);
            Assert.False(tin.LinesAgree);
            Assert.NotEmpty(tin.StepTriangles);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(4, 0.006, 1));
        }

        // 2
        [Fact]
        public void CrossingLines_OneJunctionAtTheMiddleHeight_InAnyOrder()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Lines.Add(Line(1, 1, 0, 9, 9, 0));
            c.Lines.Add(Line(1, 9, 0.08, 9, 1, 0.08));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(1, tin.Junctions);
            Assert.Equal(4, tin.BreaklineEdges.Count);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(5, 5, 0.04));
            string shape = Shape(tin);
            c.Lines.Reverse();
            Assert.Equal(shape, Shape(c.Good()));
            c.Lines[0] = Line(9, 1, 0.08, 1, 9, 0.08);
            Assert.Equal(shape, Shape(c.Good()));
        }

        [Fact]
        public void CrossingLines_OneMetreApart_Contradict()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Lines.Add(Line(1, 1, 0, 9, 9, 0));
            c.Lines.Add(Line(1, 9, 1, 9, 1, 1));
            c.Lines.Add(Line(2, 1, 2, 2, 9, 2));
            TerrainScatteredTIN tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.ContradictingLines, tin.Status);
            Assert.Null(tin.Result);
            Assert.Equal(new[] { "(2, 2): 0 to 2", "(2, 8): 1 to 2", "(5, 5): 0 to 1" }, tin.ContradictingPlaces.Select(p => p.ToString()).OrderBy(s => s, StringComparer.Ordinal));
            // the reuse of the instance forgets them
            tin.Breaklines = null;
            Assert.True(tin.Compute());
            Assert.Empty(tin.ContradictingPlaces);
        }

        // 2, at the limit: exactly MaxError apart is allowed, the next double is not
        [Fact]
        public void CrossingLines_ExactlyMaxErrorApart_AreAllowed()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.25 };
            c.Lines.Add(Line(1, 1, 0, 5, 5, 0, 9, 9, 0));
            c.Lines.Add(Line(1, 9, 0.25, 5, 5, 0.25, 9, 1, 0.25));
            Assert.Contains(c.Good().Result.Vertices(), v => v == new Vector3d(5, 5, 0.125));
            double more = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(0.25) + 1);
            c.Lines[1] = Line(1, 9, 0.25, 5, 5, more, 9, 1, 0.25);
            TerrainScatteredTIN tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.ContradictingLines, tin.Status);
        }

        /// <summary> Lines on one plane agree wherever they cross, also at MaxError 0, although the crossings and heights there are rounded. </summary>
        [Fact]
        public void CrossingLinesOnAPlane_NeverContradict_AtMaxErrorZero()
        {
            var r = new Random(4);
            for (int i = 0; i < 100; ++i) {
                double ox = i % 2 == 0 ? 0 : E0, oy = i % 2 == 0 ? 0 : N0, slope = 1 << (i % 5);
                var c = new Case { MaxError = 0, Points = Scan(2, 16, (x, y) => slope * x, 1, ox, oy) };
                for (int l = 0; l < 4; ++l) {
                    int x0 = r.Next(8), x1 = 8 + r.Next(8);   // (small integers: the heights at the ends are exact)
                    c.Lines.Add(Line(ox + x0, oy + r.Next(16), slope * x0, ox + x1, oy + r.Next(16), slope * x1));
                }
                TerrainScatteredTIN tin = c.Make();
                Assert.True(tin.Compute(), i + ": " + tin.Status + " " + tin.Message);
            }
        }

        // 3: the ending line's surveyed height counts, although the other line's height there is no double
        [Fact]
        public void TJunction_TakesTheSurveyedHeight_AtMaxErrorZero()
        {
            var c = new Case { Points = Scan(10, 4, Flat, 2), MaxError = 0 };
            c.Lines.Add(Line(0, 0, 0, 3, 3, 1));
            c.Lines.Add(Line(1, 1, 1.0 / 3, 3, 1, 0));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(1, tin.Junctions);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(1, 1, 1.0 / 3));
            Assert.Equal(3, tin.BreaklineEdges.Count);
        }

        [Theory]
        [InlineData(1e-9, 0)]    // short of the line: they do not touch
        [InlineData(-1e-9, 1)]   // past it: a crossing and a piece of 1e-9
        public void TJunction_ABillionthOff_StaysAsGiven(double gap, int junctions)
        {
            var c = new Case { Points = Scan(10, 10, Flat, 2), MaxError = 0.5 };
            c.Lines.Add(Line(1, 5, 0, 9, 5, 0));
            c.Lines.Add(Line(4, 5 + gap, 0.25, 4, 9, 0.25));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(junctions, tin.Junctions);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(4, 5 + gap, 0.25));
        }

        // 4
        [Fact]
        public void LinesOnTopOfEachOther_Contradict_ATwinBesideGivesSteps()
        {
            var c = new Case { Points = Scan(20, 10, Flat), MaxError = 0.2 };
            c.Lines.Add(Line(1, 5, 0, 9, 5, 0));
            c.Lines.Add(Line(2, 5, 1, 8, 5, 1));
            TerrainScatteredTIN tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.ContradictingLines, tin.Status);
            Assert.Equal(2, tin.ContradictingPlaces.Count);

            c.Lines[1] = Line(1, 5.01, 0.5, 9, 5.01, 0.5);
            tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.False(tin.LinesAgree);
            Assert.NotEmpty(tin.StepTriangles);
            Assert.InRange(tin.LineHeightGap[0], 0, 1e-12);
            Assert.InRange(tin.LineHeightGap[1], 0.5 - 1e-12, 0.5 + 1e-12);

            // the same height on top of each other is no fault: one chain
            c.Lines[1] = Line(2, 5, 0, 8, 5, 0);
            tin = c.Good();
            Assert.Equal(3, tin.BreaklineEdges.Count);
            Assert.True(tin.LinesAgree);
        }

        // 5
        [Fact]
        public void PointsOnALine_AreConflicts_BesideItAreMet()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            int on = c.Points.Count;
            c.Points.Add(new Vector3d(4, 4, 1));               // on the line
            c.Points.Add(new Vector3d(6, 6 + 1e-9, 1));        // beside it
            c.Points.Add(new Vector3d(8, 8, -1.5));            // at its end
            c.Points.Add(new Vector3d(3, 3, 0.1));             // on it, exactly MaxError off
            c.Lines.Add(Line(2, 2, 0, 8, 8, 0));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(new[] { on, on + 2 }, tin.Conflicts);
            Assert.InRange(tin.MaxConflict, 1.5, 1.5 + 1e-12);
            Assert.InRange(tin.AchievedError, 1.5, 1.5 + 1e-12);
            Assert.False(tin.MaxErrorMet);
            Assert.False(tin.RawMaxErrorMet);
            Assert.False(tin.LinesAgree);
            Assert.Contains("2 point(s) lie exactly on a breakline", tin.Message);
            Assert.Single(tin.BreaklineEdges);
            Assert.Contains(tin.Result.Vertices(), v => v == c.Points[on + 1]);
            Assert.NotEmpty(tin.StepTriangles);
        }

        // 6 and 12: points exactly on a ring, over and within the bound, inserted before and after the ring
        [Fact]
        public void PointsOnTheOutline_SplitItOnlyWhenNeeded()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1, Outline = Box(2, 2, 8, 8) };
            c.Points.Add(new Vector3d(4, 2, 1));       // over: a vertex of the result, on the straight edge
            c.Points.Add(new Vector3d(2, 6, 0.05));    // within
            c.Points.Add(new Vector3d(8, 8, 3));       // at a corner: the corner takes its height
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(4, 2, 1));
            Assert.DoesNotContain(tin.Result.Vertices(), v => v.x == 2 && v.y == 6);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(8, 8, 3));
        }

        /// <summary> A ring's own vertices get the height of the surface there (exact on a plane), or that of the line they are on. </summary>
        [Fact]
        public void RingVertices_LieOnTheSurface()
        {
            double Plane(double x, double y) => 0.25 * x + 0.5 * y;
            var c = new Case { MaxError = 5, Outline = Ring(1, 2, 7, 1, 9, 8, 3, 9) };
            foreach ((double x, double y) in new[] { (0, 0), (10, 0), (10, 10), (0, 10), (3, 4), (6, 5) }) c.Points.Add(new Vector3d(x, y, Plane(x, y)));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(4, tin.Result.VertexCount);
            Assert.All(tin.Result.Vertices(), v => Assert.Equal(Plane(v.x, v.y), v.z));
            c.Lines.Add(Line(0, 5, 3, 10, 5, 3));
            Assert.All(c.Good().Result.Vertices().Where(v => v.y == 5), v => Assert.Equal(3, v.z));
        }

        // The border against the surface without rings: within MaxError. A scan point on the ring between its corners that became a vertex of it
        // keeps its own height, up to MaxError off that surface, and so up to twice that off the border before it.
        static double GoodBorder(Case c, bool everything = true)
        {
            TerrainScatteredTIN tin = everything ? c.Good() : c.Make();
            Assert.True(everything || tin.Compute(), tin.Message);
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = c.MaxError };
            Assert.True(bare.Compute());
            double off = TerrainLineChecker.BorderHeight(TerrainLineChecker.Snapshot.Of(tin), bare.Result);
            var scan = new HashSet<Vector2d>(c.Points.Select(p => p.xy));
            scan.ExceptWith(bare.Result.Vertices().Select(v => v.xy));
            scan.ExceptWith(c.Holes.Append(c.Outline ?? new Vector2d[0]).SelectMany(ring => ring));   // (known when the border was made)
            bool own = tin.Result.VertexIndices().Any(v => tin.Result.IsBoundaryVertex(v) && scan.Contains(tin.Result.GetVertex(v).xy));
            Assert.True(off <= (own ? 3 : 1) * c.MaxError * (1 + 1e-9) + 1e-9, "the border is " + off + " off, MaxError " + c.MaxError);
            return off;
        }

        /// <summary> A ring over a ridge gets one vertex at the crest per crossing, at its height, and none on the plane parts. </summary>
        [Fact]
        public void RingAcrossARidge_FollowsIt()
        {
            double Ridge(double x, double y) => -Math.Abs(x - 5);
            var c = new Case { MaxError = 0.01, Outline = Box(1, 1, 9, 9) };
            foreach ((double x, double y) in new[] { (0.0, 0.0), (10, 0), (10, 10), (0, 10), (5, 0), (5, 3), (5, 7), (5, 10) }) c.Points.Add(new Vector3d(x, y, Ridge(x, y)));
            GoodBorder(c);
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(new[] { new Vector3d(5, 1, 0), new Vector3d(5, 9, 0) },
                tin.Result.VertexIndices().Where(tin.Result.IsBoundaryVertex).Select(tin.Result.GetVertex).Where(v => v.x == 5).OrderBy(v => v.y));
            Assert.Equal(6, tin.Result.VertexCount);   // 4 corners and 2 places: the edge between these has the points of the crest on it
            // (the check sees a place that is too high)
            TerrainLineChecker.Snapshot wrong = TerrainLineChecker.Snapshot.Of(tin);
            wrong.V[wrong.V.FindIndex(v => v == new Vector3d(5, 1, 0))] = new Vector3d(5, 1, 0.02);
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = c.MaxError };
            Assert.True(bare.Compute());
            Assert.InRange(TerrainLineChecker.BorderHeight(wrong, bare.Result), 0.019, 0.021);
        }

        /// <summary> Rings on hills keep the height of the surface without them everywhere, with few vertices. </summary>
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.5)]
        public void Rings_FollowTheTerrain(double maxError)
        {
            var c = new Case { Points = Scan(60, 30, Hills, 3, E0, N0), MaxError = maxError };
            c.Outline = Ring(E0 + 2, N0 + 3, E0 + 27.3, N0 + 1.1, E0 + 28, N0 + 25, E0 + 4.7, N0 + 28.2);
            c.Holes.Add(Ring(E0 + 10, N0 + 10, E0 + 19, N0 + 11, E0 + 14, N0 + 20));
            Assert.InRange(GoodBorder(c), 0.5 * maxError, maxError);
            TerrainScatteredTIN tin = c.Good();
            Assert.InRange(tin.Result.VertexIndices().Count(tin.Result.IsBoundaryVertex), 20, maxError > 0.1 ? 150 : 400);
        }

        /// <summary> The same with a line across: the border meets the line at its height and follows the wall beside it. Compared with a run without rings whose line has vertices at the crossings. </summary>
        [Fact]
        public void Rings_FollowTheTerrainBesideALine()
        {
            var c = new Case { Points = Scan(40, 20, Hills), MaxError = 0.1, Outline = Box(3, 2, 17, 16) };
            c.Lines.Add(Line(1, 9, 4, 19, 9, 6.25));
            TerrainScatteredTIN tin = c.Good(), cut = c.Make();
            cut.Outline = null;
            cut.Breaklines = new[] { Line(1, 9, 4, 3, 9, 4.25, 17, 9, 6, 19, 9, 6.25) };
            Assert.True(cut.Compute());
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(3, 9, 4.25));
            Assert.InRange(TerrainLineChecker.BorderHeight(TerrainLineChecker.Snapshot.Of(tin), cut.Result), 0.05, 0.1);
        }

        /// <summary>
        /// The first row of a turned grid is straight only up to rounding: the hull passes some of its points by, and at the row the surface
        /// falls from the hull to them like a wall. A hole across the row still meets the terrain behind it, not the top of that wall.
        /// </summary>
        [Theory]
        [InlineData(0, 0, 1)]
        [InlineData(0, 0, 0.01)]    // at small angles to the row
        [InlineData(E0, N0, 1)]
        [InlineData(E0, N0, 0.01)]
        public void HoleAcrossTheEdgeOfATurnedGrid_FollowsTheTerrain(double x0, double y0, double height)
        {
            for (int seed = 0; seed < 250; ++seed) {
                var r = new Random(seed);
                double turn = 2 * Math.PI * r.NextDouble(), c = Math.Cos(turn), s = Math.Sin(turn);
                Vector2d P(double x, double y) => new Vector2d(x0 + c * x - s * y, y0 + s * x + c * y);
                var grid = new Case { MaxError = 0.1 };
                for (int i = 0; i <= 5; ++i)
                    for (int j = 0; j <= 3; ++j) {
                        Vector2d p = P(i, j);
                        grid.Points.Add(new Vector3d(p.x, p.y, j == 0 && (i == 0 || i == 5) ? 0 : -5));
                    }
                grid.Holes.Add(Enumerable.Range(0, r.Next(3, 6)).Select(i => P(1 + 3 * r.NextDouble(), height * r.NextDouble() * (i % 2 == 0 ? -1 : 1.5))).ToArray());
                TerrainScatteredTIN tin = seed < 20 ? grid.Good() : grid.Make();
                Assert.True(seed < 20 || tin.Compute(), tin.Message);
                DMesh3 mesh = tin.Result;
                foreach (int e in mesh.BoundaryEdgeIndices()) {
                    Vector3d a = mesh.GetVertex(mesh.GetEdgeV(e).a), b = mesh.GetVertex(mesh.GetEdgeV(e).b);
                    for (int k = 0; k <= 20; ++k) {
                        Vector3d p = a + 0.05 * k * (b - a);
                        double x = c * (p.x - x0) + s * (p.y - y0), y = c * (p.y - y0) - s * (p.x - x0);
                        if (y > 1e-4 && x >= 1 && x <= 4) Assert.True(Math.Abs(p.z + 5) <= 0.1, seed + ": height " + p.z + " at " + x + ", " + y);
                    }
                }
            }
        }

        /// <summary>
        /// The border along such a side goes through the points that the hull passes by, not straight from corner to corner above or below them:
        /// every grid point on a side that is not cut away is within MaxError of the border there, and none counts as outside.
        /// </summary>
        [Theory]
        [InlineData(0, 0, 0)]
        [InlineData(0, 0, 0.1)]
        [InlineData(E0, N0, 0)]
        [InlineData(E0, N0, 0.1)]
        public void SidesOfATurnedGrid_StayWithinTheBound(double x0, double y0, double maxError)
        {
            const int N = 12, M = 9;
            for (int seed = 0; seed < 150; ++seed) {
                var r = new Random(seed);
                double turn = 2 * Math.PI * r.NextDouble(), c = Math.Cos(turn), s = Math.Sin(turn);
                Vector2d P(double x, double y) => new Vector2d(x0 + c * x - s * y, y0 + s * x + c * y);
                var grid = new Case { MaxError = maxError };
                var z = new double[N + 1, M + 1];
                for (int i = 0; i <= N; ++i)
                    for (int j = 0; j <= M; ++j) {
                        z[i, j] = 5 * Math.Sin(0.9 * i + seed) * Math.Cos(0.7 * j) + r.NextDouble();
                        if (maxError > 0 && r.Next(3) == 0 && i > 0) z[i, j] = z[i - 1, j] + 0.05;   // some points need no vertex
                        Vector2d p = P(i, j);
                        grid.Points.Add(new Vector3d(p.x, p.y, z[i, j]));
                    }
                // a hole across the side y = 0, between the grid points 3 and 6, and on every other run a breakline that ends on another side
                double left = 3.1 + 0.8 * r.NextDouble(), right = 5.1 + 0.8 * r.NextDouble(), deep = 0.1 + 2.5 * r.NextDouble();
                grid.Holes.Add(new[] { P(left, -1), P(right, -1), P(right, deep), P(left, deep) });
                if (seed % 2 == 1) {
                    Vector2d end = P(N, 4.5), start = P(8.5, 4.5);
                    grid.Lines.Add(new TerrainBreakline(new[] { new Vector3d(start.x, start.y, 0), new Vector3d(end.x, end.y, 1) }, TerrainBreaklineHeights.FromInput));
                }
                TerrainScatteredTIN tin = seed < 20 ? grid.Good() : grid.Make();
                Assert.True(seed < 20 || tin.Compute(), tin.Message);

                DMesh3 mesh = tin.Result;
                var near = new int[N + 1, M + 1];
                foreach (int e in mesh.BoundaryEdgeIndices()) {
                    Vector3d a = mesh.GetVertex(mesh.GetEdgeV(e).a), b = mesh.GetVertex(mesh.GetEdgeV(e).b);
                    for (int i = 0; i <= N; ++i)
                        for (int j = 0; j <= M; ++j) {
                            if (i > 0 && i < N && j > 0 && j < M) continue;
                            Vector2d d = b.xy - a.xy, p = P(i, j);
                            double t = (p - a.xy).Dot(d) / d.LengthSquared;
                            if (t < -1e-7 || t > 1 + 1e-7 || (a.xy + t * d - p).Length > 1e-7) continue;
                            near[i, j]++;
                            double off = Math.Abs(a.z + t * (b.z - a.z) - z[i, j]);
                            Assert.True(off <= maxError + 1e-6, seed + ": " + off + " at " + i + ", " + j);
                        }
                }
                for (int i = 0; i <= N; ++i)
                    Assert.True(i == 4 || i == 5 ? near[i, 0] == 0 : near[i, 0] > 0 && near[i, M] > 0, seed + ": point " + i);
                Assert.True(tin.MaxErrorMet);
                Assert.Equal(2 * ((int)deep + 1), tin.PointsOutsideDomain);   // the grid points 4 and 5 of the rows that the hole covers
            }
        }

        /// <summary>
        /// Rings against such a side in every way that could make them meet the bent border: corners some units in the last place beside it, right next
        /// to its points, pieces at angles down to 1e-14, and points with others all around them inside the wall.
        /// </summary>
        [Fact]
        public void RingsBesideThePointsOfASide_DoNotMeetTheBorder()
        {
            const double O = 1 << 20, U = 1.0 / (1L << 32);
            for (int seed = 0; seed < 3000; ++seed) {
                var r = new Random(seed);
                double In(double a, double b) => a + (b - a) * r.NextDouble();
                double turn = seed % 3 == 0 ? 0 : In(0, 2 * Math.PI), c = Math.Cos(turn), s = Math.Sin(turn);
                Vector2d P(double x, double y) => new Vector2d(O + c * x - s * y, O + s * x + c * y);
                var scene = new Case { MaxError = new[] { 0, 0.1, 1 }[r.Next(3)] };
                var taken = new HashSet<Vector2d>();
                void Add(double x, double y, double z)
                {
                    Vector2d p = P(x, y);
                    if (taken.Add(p)) scene.Points.Add(new Vector3d(p.x, p.y, z));
                }
                Add(0, 0, 0);
                Add(10, 0, 1);
                Add(4, 8, 0);
                for (int i = r.Next(5); i > 0; --i) Add(In(1, 9), In(0.5, 4), In(-5, 5));
                double last = 5;
                for (int i = r.Next(1, 14); i > 0; --i) {
                    last = r.Next(3) > 0 ? In(0.5, 9.5) : last + U * r.Next(-40, 40) * (1 << r.Next(8));
                    Add(last, U * r.Next(5), In(-5, 5));
                }
                double at = r.Next(2) == 0 ? In(1, 9) : last + r.Next(-30, 31) * U * (1 << r.Next(12)), length = In(0.1, 3) * (r.Next(2) * 2 - 1);
                if (seed % 2 == 0) {
                    scene.Holes.Add(new[] { P(at, -U * r.Next(4)), P(at + length, Math.Pow(10, -14 * r.NextDouble()) * Math.Abs(length)), P(at + In(0.2, 1) * length, r.Next(2) == 0 ? -1 : In(0.1, 3)) });
                } else {
                    scene.Holes.Add(new[] { P(at, U * r.Next(-60, 60)), P(at + length, U * r.Next(-3000, 3000) * (1 << r.Next(4))), P(at + In(0.5, 1) * length, -2048 * U * In(-3, 6)) });
                    double beside = at + length * Math.Pow(10, -4 * r.NextDouble());
                    if (beside > 0.2 && beside < 9.8) Add(beside, U * r.Next(5), In(-5, 5));
                }
                TerrainScatteredTIN tin = scene.Make();
                Assert.True(tin.Compute() || tin.Status == TerrainScatteredTINStatus.EmptyDomain, seed + ": " + tin.Message);
                if (tin.Status != TerrainScatteredTINStatus.Ok) continue;
                if (seed % 10 < 2) Assert.Equal(new List<string>(), scene.Checker().Check(TerrainLineChecker.Snapshot.Of(tin)));

                // the points of the side that have no other point and no ring close to them: the border passes them within MaxError
                Vector2d Turned(Vector3d p) => new Vector2d(c * (p.x - O) + s * (p.y - O), c * (p.y - O) - s * (p.x - O));
                List<Vector3d> side = scene.Points.Where(p => Turned(p).y < 5 * U).ToList();
                Vector2d[] hole = scene.Holes[0];
                side = side.Where(p => side.All(q => q == p || Math.Abs(Turned(q).x - Turned(p).x) > 4000 * U)
                    && Enumerable.Range(0, 3).All(i => new Segment2d(hole[i], hole[(i + 1) % 3]).DistanceSquared(p.xy) > 4096.0 * 4096 * U * U)).ToList();   // (twice what the 2D mesher may move a ring)
                DMesh3 mesh = tin.Result;
                foreach (int e in mesh.BoundaryEdgeIndices()) {
                    Vector3d a = mesh.GetVertex(mesh.GetEdgeV(e).a), b = mesh.GetVertex(mesh.GetEdgeV(e).b);
                    Vector2d ta = Turned(a), tb = Turned(b);
                    if (Math.Abs(ta.y) > 100 * U || Math.Abs(tb.y) > 100 * U) continue;
                    foreach (Vector3d p in side) {
                        double t = (Turned(p).x - ta.x) / (tb.x - ta.x);
                        double margin = 1000 * U / Math.Abs(tb.x - ta.x);   // (its corners keep 16 units and more from the points)
                        if (t > margin && t < 1 - margin) Assert.True(Math.Abs(a.z + t * (b.z - a.z) - p.z) <= scene.MaxError + 1e-3, seed + ": " + p);
                    }
                }
            }
        }

        /// <summary> Where no such wall is, a ring vertex has exactly the height of the surface at its place. </summary>
        [Fact]
        public void RingVertices_KeepTheHeightAtTheirPlace()
        {
            const double O = 1 << 20;
            TerrainScatteredTIN tin;
            // on the hull of a slope
            var c = new Case { MaxError = 0.1 };
            foreach ((double x, double y) in new[] { (0, 0), (8, 0), (8, 8), (0, 8) }) c.Points.Add(new Vector3d(O + x, O + y, 512 * x + 256 * y));
            c.Holes.Add(Ring(O + 2, O - 2, O + 6, O - 2, O + 4, O + 2));
            Assert.Contains(c.Good().Result.Vertices(), v => v == new Vector3d(O + 3, O, 1536));

            // a piece that leaves the hull at a tiny angle, with a cliff 5 mm beside its end: no vertex fits before the cliff
            c = new Case { Points = Scan(8, 10, (x, y) => x < 4.9975 ? 0 : -5, 1, O, O), MaxError = 0.1 };
            c.Points.Add(new Vector3d(O + 4.9951171875, O, 0));
            c.Points.Add(new Vector3d(O + 5, O, -5));
            c.Holes.Add(Ring(O + 4.990234375, O, O + 9, O + 1e-6, O + 7, O + 3));
            Assert.Contains(c.Good().Result.Vertices(), v => v == new Vector3d(O + 4.990234375, O, 0));

            // a piece that stays less than 16 units inside the hull for 19 mm, over a wall one unit thick and teeth of 1 m behind it: it follows the teeth
            c = new Case { MaxError = 0.1 };
            foreach ((double x, double y, double z) in new[] { (0.0, 0.0, 5.0), (10, 0, 5), (0, 10, -5), (10, 10, -5) }) c.Points.Add(new Vector3d(O + x, O + y, z));
            for (int i = 0; i <= 32; ++i) c.Points.Add(new Vector3d(O + 4 + i / 512.0, O + 1.0 / (1L << 32), -5 - i % 2));
            c.Holes.Add(Ring(O + 4.0009765625, O, O + 9, O + 1e-6, O + 7, O - 3));
            tin = c.Good();
            Assert.InRange(tin.Result.Vertices().Count(v => v.x > O + 4.001 && v.x < O + 4.019 && v.y < O + 1e-6), 5, 100);

            // a corner inside, on top of a wall 16 units in the last place thick
            c = new Case { MaxError = 0.1 };
            for (int y = 0; y <= 10; ++y)
                foreach ((double x, double z) in new[] { (0.0, 0.0), (5, 0), (5 + 1.0 / (1 << 28), -5), (10, -5) }) c.Points.Add(new Vector3d(O + x, O + y, z));
            c.Holes.Add(Ring(O + 5, O + 5.5, O + 8, O + 4, O + 8, O + 7));
            Assert.Contains(c.Good().Result.Vertices(), v => v == new Vector3d(O + 5, O + 5.5, 0));
        }

        /// <summary>
        /// Two ring pieces that meet at a tiny angle, with small triangles at that corner: places near it are left out on both, or the bent
        /// pieces would meet. The corner is the first, the middle or the last point of the ring.
        /// </summary>
        [Fact]
        public void RingPiecesAtATinyAngle_StayApart()
        {
            for (int seed = 0; seed < 600; ++seed) {
                var r = new Random(seed);
                double U(double a) => a * (2 * r.NextDouble() - 1);
                var c = new Case { MaxError = seed % 2 * 1e-3 };
                foreach ((int x, int y) in new[] { (-500, -500), (500, -500), (500, 500), (-500, 500) }) c.Points.Add(new Vector3d(x, y, U(1)));
                var corner = new Vector2d(U(450), U(450));
                for (int i = 0; i < 4; ++i) {
                    double near = Math.Pow(10, -5 * r.NextDouble());
                    c.Points.Add(new Vector3d(corner.x + U(near), corner.y + U(near), U(1)));
                }
                var far = new Vector2d(U(450), U(450));
                Vector2d d = far - corner, third = corner + (0.3 + 0.7 * r.NextDouble()) * d + Math.Pow(10, -6 - 6 * r.NextDouble()) * new Vector2d(-d.y, d.x);
                var ring = new[] { corner, far, third };
                c.Holes.Add(new[] { ring[seed % 3], ring[(seed + 1) % 3], ring[(seed + 2) % 3] });
                TerrainScatteredTIN tin = c.Make();
                Assert.True(tin.Compute(), seed + ": " + tin.Message);
            }
        }

        /// <summary> Rings through points of a coarse grid: surface vertices exactly on the border, and corners at scan points with their own height. </summary>
        [Fact]
        public void RingsThroughGridPoints_FollowTheTerrain()
        {
            for (int seed = 0; seed < 1500; ++seed) {
                var r = new Random(seed);
                var c = new Case { MaxError = 0.5 };
                for (int x = 0; x <= 7; ++x)
                    for (int y = 0; y <= 7; ++y) c.Points.Add(new Vector3d(x, y, 0.25 * r.Next(8)));
                c.Outline = Ring(r.Next(4), r.Next(4), 4 + r.Next(4), r.Next(4), 4 + r.Next(4), 4 + r.Next(4), r.Next(4), 4 + r.Next(4));
                GoodBorder(c, seed < 20);
            }
        }

        /// <summary> A ring along a side of the hull that was rounded outwards passes by a scan point on that side: the border still takes its height. </summary>
        [Fact]
        public void RingAlongTheHull_PassesNoPointOnIt()
        {
            for (int seed = 0; seed < 200; ++seed) {
                var r = new Random(seed);
                int dx = r.Next(1, 6), dy = r.Next(1, 6);
                var c = new Case { MaxError = 0.1 };
                for (int i = 0; i <= 4; ++i) c.Points.Add(new Vector3d(i * dx, i * dy, i % 2));
                c.Points.Add(new Vector3d(-4 * dy, 4 * dx, 0));
                double x = dx * (0.2 + 0.6 * r.NextDouble());
                c.Outline = Box(x, -30, 60, 60);
                GoodBorder(c);
                Assert.Contains(c.Good().Result.Vertices(), v => v.Distance(new Vector3d(dx, dy, 1)) < 1e-9);   // (or a place beside it by a rounding)
            }
        }

        [Fact]
        public void RandomRings_FollowTheTerrain()
        {
            int done = 0;
            for (int seed = 0; seed < 400; ++seed) {
                Case c = Random(seed);
                c.Lines.Clear();
                if (c.Outline == null && c.Holes.Count == 0 || seed % 2 == 1 || c.Make().Compute() == false) continue;   // (odd: places beside a ring by a rounding)
                GoodBorder(c);
                done++;
            }
            Assert.InRange(done, 100, 400);
        }

        /// <summary> A ring crosses an oblique side of the hull at a place that rounds to outside of it about every second time: its height is that of the side. </summary>
        [Fact]
        public void RingAcrossObliqueHullSides_HasTheHeightOfTheSide()
        {
            double Plane(double x, double y) => 100 + 0.25 * (x - E0) + 0.5 * (y - N0);
            for (int seed = 0; seed < 100; ++seed) {
                var r = new Random(seed);
                double turn = r.NextDouble();
                var c = new Case { MaxError = 1e-3 };
                for (int i = 0; i < 4; ++i) {
                    double x = E0 + 50 * Math.Cos(turn + i * Math.PI / 2), y = N0 + 50 * Math.Sin(turn + i * Math.PI / 2);
                    c.Points.Add(new Vector3d(x, y, Plane(x, y)));
                }
                c.Outline = Enumerable.Range(0, 5).Select(i => new Vector2d(E0 + (40 + 20 * r.NextDouble()) * Math.Cos(1.2 * i), N0 + (40 + 20 * r.NextDouble()) * Math.Sin(1.2 * i))).ToArray();
                Assert.All(c.Good().Result.Vertices(), v => Assert.InRange(v.z - Plane(v.x, v.y), -1e-5, 1e-5));
            }
        }

        // a point on the ring that is within the bound on the surface without the ring, but over it on the ring's straight edge
        [Fact]
        public void PointOnTheOutline_OverTheBoundOnlyWithTheRing_IsInsertedAfterwards()
        {
            double Bowl(double x, double y) => 0.05 * ((x - 5) * (x - 5) + (y - 5) * (y - 5));
            var c = new Case { MaxError = 0.02, Outline = Box(1, 1, 9, 9) };
            for (int i = 0; i <= 40; ++i) for (int j = 0; j <= 40; ++j) c.Points.Add(new Vector3d(i / 4.0, j / 4.0, Bowl(i / 4.0, j / 4.0)));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.True(tin.Result.Vertices().Count(v => v.x == 1) > 4);
            Assert.Equal(1681 - 33 * 33, tin.PointsOutsideDomain);
        }

        // 7 and 13
        [Fact]
        public void OutlineAndHoles_CutLines_AndNothingLeavesTheData()
        {
            var c = new Case { Points = Scan(25, 10, Hills), MaxError = 0.1, Outline = Box(-5, 1, 7, 20) };
            c.Lines.Add(Line(0.5, 5, Hills(0.5, 5), 9, 5, Hills(9, 5)));
            c.Holes.Add(Box(3, 4, 4, 6));
            c.Holes.Add(Box(6, 8, 15, 30));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.True(tin.PointsOutsideDomain > 0);
            Assert.All(tin.Result.Vertices(), v => Assert.True(v.x >= 0 && v.x <= 7 && v.y >= 1 && v.y <= 10));
            // the line is cut at x = 3, 4 and 7
            double[] xs = tin.BreaklineEdges.SelectMany(e => new[] { tin.Result.GetVertex(e.a).x, tin.Result.GetVertex(e.b).x }).Distinct().OrderBy(x => x).ToArray();
            Assert.Equal(new[] { 0.5, 3, 4, 7 }, xs);
            Assert.Equal(3, tin.Junctions);
        }

        [Fact]
        public void HullAsOutline_SameTrianglesAsWithout()
        {
            var c = new Case { Points = Scan(25, 10, Hills), MaxError = 0.1 };
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = 0.1 };
            Assert.True(bare.Compute());
            c.Outline = Box(0, 0, 10, 10);
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(Shape(bare), Shape(tin));
            Assert.Equal(0, tin.PointsOutsideDomain);
            Assert.Null(tin.LinesAgree);
            // a hole outside the data changes nothing either
            c.Outline = null;
            c.Holes.Add(Box(20, 20, 30, 30));
            Assert.Equal(Shape(bare), Shape(c.Good()));
        }

        // 8 and 15
        [Theory]
        [InlineData(0, true)]
        [InlineData(1, false)]
        [InlineData(3, false)]
        public void RaisedLine_DoesNotAgree(double up, bool agrees)
        {
            var c = new Case { Points = Scan(40, 10, (x, y) => 0.2 * x), MaxError = 0.1 };
            c.Lines.Add(Line(2, 3, 0.4 + up, 8, 7, 1.6 + up));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(agrees, tin.LinesAgree);
            Assert.InRange(tin.LineHeightGap[0], up - 0.1 - 1e-9, up + 0.1 + 1e-9);
            TerrainScatteredTIN unchecked1 = c.Make();
            unchecked1.CheckLineHeights = false;
            Assert.True(unchecked1.Compute());
            Assert.Null(unchecked1.LinesAgree);
            Assert.Null(unchecked1.LineHeightGap);
            Assert.Equal(Shape(tin), Shape(unchecked1));
        }

        /// <summary> A line that agrees at both ends and at every vertex, but passes 1 m over a pit between them. </summary>
        [Fact]
        public void LineOverAPit_IsSeenBetweenItsVertices()
        {
            double Pit(double x, double y) => -Math.Max(0, 1 - Math.Max(Math.Abs(x - 5), Math.Abs(y - 5)));
            var c = new Case { Points = Scan(60, 10, Pit), MaxError = 0.05 };
            c.Lines.Add(Line(1, 5, 0, 9, 5, 0));
            TerrainScatteredTIN tin = c.Good();
            Assert.InRange(tin.LineHeightGap[0], 0.8, 1.05);
            Assert.False(tin.LinesAgree);
        }

        /// <summary> The surface without the line has its peak exactly on the line, between the line's vertices. </summary>
        [Fact]
        public void LineThroughAPeak_IsSeenAtThePoint()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Points.Add(new Vector3d(4, 5, 1));
            c.Lines.Add(Line(1, 5, 0, 9, 5, 0));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(1, tin.LineHeightGap[0]);
            Assert.Single(tin.Conflicts);
        }

        // 9
        [Fact]
        public void PlanInDegrees_HeightsInMetres()
        {
            var c = new Case { MaxError = 0.2, Outline = Ring(6.4001, 50.9001, 6.4009, 50.9001, 6.4009, 50.9009, 6.4001, 50.9009) };
            foreach (Vector3d p in Scan(40, 10, Hills)) c.Points.Add(new Vector3d(6.4 + p.x * 1e-4, 50.9 + p.y * 1e-4, 100 + p.z));
            c.Lines.Add(Line(6.4002, 50.9002, 100 + Hills(2, 2), 6.4008, 50.9007, 100 + Hills(8, 7)));
            TerrainScatteredTIN tin = c.Good();
            Assert.True(tin.MaxErrorMet);
            Assert.False(tin.LinesAgree);   // straight over the hills
            Assert.True(tin.Result.TriangleCount > 50);
        }

        // 10: pieces that share more than an end point would show as crossing, flipped or a wrong area
        [Fact]
        public void NearConcurrentLines_AtUtmSize_NothingCrosses()
        {
            int junctions = 0;
            for (int seed = 0; seed < 2000; ++seed) {
                var r = new Random(seed);
                double off = Math.Pow(10, -9 + 7 * r.NextDouble());
                var c = new Case { MaxError = 0.5, Points = { new Vector3d(E0, N0, 0), new Vector3d(E0 + 100, N0, 0), new Vector3d(E0, N0 + 100, 0), new Vector3d(E0 + 100, N0 + 100, 0) } };
                double x = E0 + 30 + 40 * r.NextDouble(), y = N0 + 30 + 40 * r.NextDouble();
                for (int i = 0; i < 5; ++i) {
                    double t = Math.PI * r.NextDouble(), dx = 25 * Math.Cos(t), dy = 25 * Math.Sin(t), ox = off * r.NextDouble(), oy = off * r.NextDouble();
                    c.Lines.Add(Line(x + ox - dx, y + oy - dy, 0.1 * i, x + ox + dx, y + oy + dy, 0.1 * i));
                }
                TerrainScatteredTIN tin = c.Make();
                tin.CheckLineHeights = false;
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.Equal(new List<string>(), c.Checker().Check(TerrainLineChecker.Snapshot.Of(tin)));
                junctions += tin.Junctions;
            }
            Assert.True(junctions > 8000, "the lines hardly meet: " + junctions);
        }

        // 11
        [Fact]
        public void OrderAndDirectionOfTheInput_DoNotMatter()
        {
            var c = new Case { Points = Scan(25, 10, Hills, 5, E0, N0), MaxError = 0.1, Outline = Ring(E0 + 1, N0 + 1, E0 + 9.3, N0 + 0.7, E0 + 8, N0 + 9, E0 + 0.5, N0 + 8) };
            c.Lines.Add(Line(E0 + 1.1, N0 + 2.3, 0, E0 + 8.7, N0 + 7.1, 0.05));
            c.Lines.Add(Line(E0 + 1.3, N0 + 8.1, 0, E0 + 7.7, N0 + 1.9, 0, E0 + 9.7, N0 + 9.1, 0));
            c.Holes.Add(Box(E0 + 3, N0 + 3, E0 + 4.4, N0 + 4.6));
            c.Holes.Add(Box(E0 + 4, N0 + 4, E0 + 6.1, N0 + 6.3));
            TerrainScatteredTIN tin = c.Good();
            string shape = Shape(tin);
            Assert.True(tin.Junctions >= 4);
            for (int seed = 0; seed < 6; ++seed) {
                var r = new Random(seed);
                var d = new Case { MaxError = 0.1, Points = c.Points.OrderBy(_ => r.Next()).ToList(), Lines = c.Lines.OrderBy(_ => r.Next()).ToList(), Holes = c.Holes.OrderBy(_ => r.Next()).ToList() };
                d.Lines = d.Lines.Select(l => r.Next(2) == 0 ? l : new TerrainBreakline(l.Points.Select((p, i) => new Vector3d(p.x, p.y, l.Z[i])).Reverse(), TerrainBreaklineHeights.FromInput)).ToList();
                int turn = r.Next(4);
                d.Outline = c.Outline.Skip(turn).Concat(c.Outline.Take(turn)).ToArray();
                if (seed % 2 == 0) Array.Reverse(d.Outline);
                TerrainScatteredTIN other = d.Make();
                Assert.True(other.Compute());
                Assert.Equal(shape, Shape(other));
                Assert.Equal(tin.LineHeightGap.OrderBy(g => g), other.LineHeightGap.OrderBy(g => g));
            }
        }

        /// <summary> -0.0 is the same place as 0.0, in lines, rings and points, and does not reach the result. </summary>
        [Fact]
        public void NegativeZero_IsZero()
        {
            Case With(double zero)
            {
                var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1, Outline = Ring(zero, zero, 10, zero, 10, 10, zero, 10) };
                c.Lines.Add(Line(zero, 5, 0, 9, 5, 0));
                c.Holes.Add(Ring(zero, zero, 2, zero, zero, 2));
                c.Points.Add(new Vector3d(-zero, 5, 1));
                return c;
            }
            TerrainScatteredTIN tin = With(0.0).Good(), other = With(-0.0).Good();
            Assert.Equal(Shape(tin), Shape(other));
            Assert.Single(other.Conflicts);
        }

        /// <summary> A line hardly longer than the plan's tolerance is still a line. </summary>
        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-5)]
        public void VeryShortLine_AtUtmSize(double length)
        {
            var c = new Case { Points = Scan(8, 10, Flat, 1, E0, N0) };
            c.Lines.Add(Line(E0 + 5, N0 + 5, 0, E0 + 5 + length, N0 + 5, 0));
            Assert.Single(c.Good().BreaklineEdges);
        }

        [Fact]
        public void OneStraightLine_WithoutRings()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Lines.Add(Line(1, 1, 0, 3, 3, 0, 4, 4, 0, 9, 9, 0));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(3, tin.BreaklineEdges.Count);
            Assert.Equal(0, tin.Junctions);
        }

        // 14
        [Fact]
        public void LineOutsideTheData_IsKeptAndMeasured()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Lines.Add(Line(5, 5, 0, 13, 5, 0));        // 3 outside
            c.Lines.Add(Line(20, 0, 7, 20, 4, 7));       // all of it
            c.Lines.Add(Line(10, 2, 0, 10, 8, 0));       // on the hull: inside
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(7, tin.LineLengthWithoutData, 12);
            Assert.False(tin.LinesAgree);
            Assert.Equal(0, tin.LineHeightGap[0]);
            Assert.True(double.IsNaN(tin.LineHeightGap[1]));
            Assert.Equal(0, tin.LineHeightGap[2]);
            Assert.Equal(20, tin.Result.GetBounds().Max.x);
        }

        /// <summary> Both ends outside the data, the middle over it: the gap still sees the middle. </summary>
        [Fact]
        public void LineAcrossTheWholeData_IsComparedInside()
        {
            var c = new Case { Points = Scan(12, 10, Flat), MaxError = 0.1 };
            c.Lines.Add(Line(-1, 5, 2, 11, 5, 2));
            TerrainScatteredTIN tin = c.Good();
            Assert.Equal(2, tin.LineHeightGap[0]);
            Assert.Equal(2, tin.LineLengthWithoutData, 12);
        }

        // 16
        [Fact]
        public void MaxVertices_KeepsLinesAndDomain()
        {
            var c = new Case { Points = Scan(30, 10, Hills), MaxError = 0.01, Outline = Box(1, 1, 9, 9) };
            c.Lines.Add(Line(Enumerable.Range(0, 20).SelectMany(i => new[] { 2 + 0.3 * i, 5 + (i % 2) * 0.2, Hills(2 + 0.3 * i, 5) }).ToArray()));
            foreach (int max in new[] { 5, 60, 300 }) {
                TerrainScatteredTIN tin = c.Make();
                tin.MaxVertices = max;
                Assert.False(tin.Compute());
                Assert.Equal(TerrainScatteredTINStatus.VertexLimitReached, tin.Status);
                Assert.False(tin.MaxErrorMet);
                Assert.True(tin.AchievedError > 0.01);
                List<string> faults = c.Checker().Check(TerrainLineChecker.Snapshot.Of(tin));
                Assert.DoesNotContain(faults, f => !f.StartsWith("over the bound") && !f.StartsWith("conflict: the bound"));
                Assert.Equal(19, tin.BreaklineEdges.Count);
                if (max == 5) Assert.Null(tin.LinesAgree);   // the surface without lines is cut off too
            }
        }

        /// <summary> The fixed vertices alone are over the limit, and the bound is met with them: still the limit status, as without lines. </summary>
        [Fact]
        public void MaxVertices_BelowTheLineVertices_WithTheBoundMet()
        {
            var c = new Case { Points = Scan(10, 10, Flat), MaxError = 0.01 };
            c.Lines.Add(Line(Enumerable.Range(0, 20).SelectMany(i => new[] { 2 + 0.3 * i, 5 + (i % 2) * 0.2, 0.0 }).ToArray()));
            TerrainScatteredTIN tin = c.Make();
            tin.MaxVertices = 10;
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.VertexLimitReached, tin.Status);
            Assert.Equal(24, tin.Result.VertexCount);
            Assert.True(tin.AchievedError <= 0.01);
        }

        // 17
        [Theory]
        [InlineData(DuplicateHeightMode.Mean)]
        [InlineData(DuplicateHeightMode.First)]
        [InlineData(DuplicateHeightMode.Min)]
        [InlineData(DuplicateHeightMode.Max)]
        public void PointsAtOnePosition_OnAndOffALine(DuplicateHeightMode mode)
        {
            var c = new Case { Points = Scan(8, 10, Flat), MaxError = 0.25 };
            int n = c.Points.Count;
            c.Lines.Add(Line(2, 2, 0, 8, 8, 0));
            c.Points.Add(new Vector3d(4, 4, 0));      // on the line, all within
            c.Points.Add(new Vector3d(4, 4, 0.25));
            TerrainScatteredTIN tin = c.Make();
            tin.DuplicateMode = mode;
            Assert.True(tin.Compute());
            Assert.True(tin.MaxErrorMet);
            Assert.True(tin.RawMaxErrorMet, "each of the two is within MaxError of the line");
            Assert.Empty(tin.Conflicts);

            c.Points.Add(new Vector3d(4, 4, -0.5));   // one of them over, their common height depends on the mode
            tin = c.Make();
            tin.DuplicateMode = mode;
            Assert.True(tin.Compute());
            Assert.False(tin.RawMaxErrorMet);
            Assert.True(tin.RawAchievedError >= 0.5);
            Assert.Equal(mode == DuplicateHeightMode.Min ? new[] { n } : new int[0], tin.Conflicts);

            c.Points.RemoveRange(n, 3);               // off the line
            c.Points.Add(new Vector3d(4, 2, 0));
            c.Points.Add(new Vector3d(4, 2, 2));
            c.Outline = Box(1, 1, 9, 9);
            tin = c.Make();
            tin.DuplicateMode = mode;
            Assert.True(tin.Compute());
            Assert.True(tin.MaxErrorMet);
            Assert.False(tin.RawMaxErrorMet);
            // and outside the domain they do not count, except in the number of points outside
            c.Outline = null;
            c.Holes.Add(Box(3.5, 1.5, 4.5, 2.5));
            c.Points.RemoveRange(0, n - 4);           // only the corners are left
            tin = c.Make();
            tin.DuplicateMode = mode;
            Assert.True(tin.Compute());
            Assert.True(tin.RawMaxErrorMet);
            Assert.Equal(2, tin.PointsOutsideDomain);
        }

        // 17, at a line's vertex and inside a piece: one of two heights is too low or too high while the representative one is within
        [Theory]
        [InlineData(2, -0.5)]
        [InlineData(2, 0.5)]
        [InlineData(4, -0.5)]
        [InlineData(4, 0.5)]
        public void PointsAtOnePositionOnALine_EachOneCounts(double at, double z)
        {
            var c = new Case { Points = Scan(8, 10, Flat), MaxError = 0.25 };
            c.Lines.Add(Line(2, 2, 0, 8, 8, 0));
            c.Points.Add(new Vector3d(at, at, 0));
            c.Points.Add(new Vector3d(at, at, z));
            TerrainScatteredTIN tin = c.Make();
            tin.DuplicateMode = DuplicateHeightMode.First;
            Assert.True(tin.Compute());
            Assert.True(tin.MaxErrorMet);
            Assert.Empty(tin.Conflicts);
            Assert.False(tin.RawMaxErrorMet);
            Assert.InRange(tin.RawAchievedError, 0.5, 0.5 + 1e-9);
        }

        // 18
        [Fact]
        public void LineWithTwoHeightsAtOnePlace()
        {
            var c = new Case { Points = Scan(8, 10, Flat), MaxError = 0.25 };
            c.Lines.Add(Line(2, 2, 0, 5, 5, 0, 5, 5, 0.25, 8, 8, 0.25));
            Assert.Contains(c.Good().Result.Vertices(), v => v == new Vector3d(5, 5, 0.125));
            c.Lines[0] = Line(2, 2, 0, 5, 5, 0, 5, 5, 1, 8, 8, 1);
            TerrainScatteredTIN tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.ContradictingLines, tin.Status);
            // a line of one place is a fixed vertex
            c.Lines[0] = Line(5, 5, 1, 5, 5, 1);
            tin = c.Good();
            Assert.Empty(tin.BreaklineEdges);
            Assert.Contains(tin.Result.Vertices(), v => v == new Vector3d(5, 5, 1));
            Assert.Equal(1, tin.LineHeightGap[0]);
            Assert.False(tin.LinesAgree);
        }

        // 19
        [Fact]
        public void Rings_ThatCrossTouchAndOverlap()
        {
            var c = new Case { Points = Scan(20, 10, Hills), MaxError = 0.1, Outline = Ring(1, 1, 9, 9, 9, 1, 1, 9) };   // a bow tie
            TerrainScatteredTIN tin = c.Good();
            double Area(TerrainScatteredTIN t) => t.Result.TriangleIndices().Sum(i => {
                Index3i q = t.Result.GetTriangle(i);
                Vector3d a = t.Result.GetVertex(q.a), b = t.Result.GetVertex(q.b) - a, d = t.Result.GetVertex(q.c) - a;
                return 0.5 * (b.x * d.y - b.y * d.x);
            });
            Assert.Equal(32, Area(tin), 9);
            c.Outline = null;
            c.Holes.Add(Box(2, 2, 5, 5));
            c.Holes.Add(Box(4, 4, 6, 6));     // overlaps the first
            c.Holes.Add(Box(6, 6, 7, 7));     // touches it at a corner
            c.Holes.Add(Box(7, 6, 8, 7));     // shares a side
            Assert.Equal(100 - 14, Area(c.Good()), 9);
            c.Outline = Box(1, 1, 5, 9);
            c.Holes.Add(Box(8, 1, 9, 2));     // outside the outline
            Assert.Equal(32 - 10, Area(c.Good()), 9);
        }

        [Fact]
        public void NothingLeft_IsAStatus()
        {
            var c = new Case { Points = Scan(8, 10, Hills), Outline = Box(20, 20, 30, 30) };
            TerrainScatteredTIN tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.EmptyDomain, tin.Status);
            Assert.Null(tin.Result);
            c.Outline = null;
            c.Holes.Add(Box(-1, -1, 11, 11));
            tin = c.Make();
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.EmptyDomain, tin.Status);
        }

        // ------------------------------------------------- input, reuse, invariance

        public static IEnumerable<object[]> BadInput()
        {
            TerrainBreakline[] L(params TerrainBreakline[] l) => l;
            yield return new object[] { L((TerrainBreakline)null), null, null };
            yield return new object[] { L(Line(1, 1, 0)), null, null };
            yield return new object[] { L(new TerrainBreakline(Ring(1, 1, 2, 2))), null, null };   // no heights
            yield return new object[] { L(Line(1, 1, 0, 2, double.NaN, 0)), null, null };
            yield return new object[] { L(Line(1, 1, 0, 2, 2, double.PositiveInfinity)), null, null };
            yield return new object[] { L(Line(1, 1, 0, 1e80, 2, 0)), null, null };
            yield return new object[] { null, Ring(1, 1, 2, 2), null };
            yield return new object[] { null, Ring(1, 1, 2, 2, double.NaN, 3), null };
            yield return new object[] { null, null, new Vector2d[][] { null } };
            yield return new object[] { null, null, new[] { Ring(1, 1, 2, 2) } };
        }

        [Theory]
        [MemberData(nameof(BadInput))]
        public void BadLinesAndRings_AreRefused(TerrainBreakline[] lines, Vector2d[] outline, Vector2d[][] holes)
        {
            var tin = new TerrainScatteredTIN(Scan(5, 10, Flat)) { Breaklines = lines, Outline = outline, Holes = holes };
            Assert.False(tin.Compute());
            Assert.Equal(TerrainScatteredTINStatus.InvalidInput, tin.Status);
            Assert.NotEmpty(tin.Message);
            Assert.Null(tin.Result);
        }

        [Fact]
        public void EmptyLists_AreNoConstraints()
        {
            List<Vector3d> points = Scan(15, 10, Hills);
            var bare = new TerrainScatteredTIN(points);
            var tin = new TerrainScatteredTIN(points) { Breaklines = new TerrainBreakline[0], Holes = new Vector2d[0][] };
            Assert.True(bare.Compute());
            Assert.True(tin.Compute());
            Assert.Equal(Shape(bare), Shape(tin));
        }

        [Fact]
        public void Reuse_GivesTheSameAndForgetsTheOldOutputs()
        {
            Case c = Mixed(0, 0, 1, 1);
            TerrainScatteredTIN tin = c.Good();
            string shape = Shape(tin);
            double[] gap = tin.LineHeightGap.ToArray();
            Assert.True(tin.Compute());
            Assert.Equal(shape, Shape(tin));
            Assert.Equal(gap, tin.LineHeightGap);
            tin.Breaklines = null;
            tin.Outline = null;
            tin.Holes = null;
            Assert.True(tin.Compute());
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = c.MaxError };
            Assert.True(bare.Compute());
            Assert.Equal(Shape(bare), Shape(tin));
            Assert.Empty(tin.BreaklineEdges);
            Assert.Empty(tin.Conflicts);
            Assert.Empty(tin.StepTriangles);
            Assert.Equal(0, tin.Junctions + tin.PointsOutsideDomain + tin.MaxConflict + tin.StepDistance + tin.LineLengthWithoutData);
            Assert.Null(tin.LineHeightGap);
            Assert.Null(tin.LinesAgree);
        }

        // a case with crossings, a conflict, a line partly outside, an outline and a hole, on coordinates scaled about the origin and shifted
        static Case Mixed(double ox, double oy, double sxy, double sz)
        {
            var c = new Case { MaxError = 0.125 * sz };
            Vector3d P(double x, double y, double z) => new Vector3d(ox + x * sxy, oy + y * sxy, z * sz);
            TerrainBreakline L(params double[] v) => new TerrainBreakline(Enumerable.Range(0, v.Length / 3).Select(i => P(v[3 * i], v[3 * i + 1], v[3 * i + 2])), TerrainBreaklineHeights.FromInput);
            Vector2d[] R(params double[] v) => Enumerable.Range(0, v.Length / 2).Select(i => { Vector3d p = P(v[2 * i], v[2 * i + 1], 0); return new Vector2d(p.x, p.y); }).ToArray();
            foreach (Vector3d p in Scan(25, 10, Hills, 9)) c.Points.Add(P(p.x, p.y, p.z));
            c.Points.Add(P(5, 5, 3));
            c.Lines.Add(L(2, 2, 0, 8, 8, 0));
            c.Lines.Add(L(1.3, 7.1, 0.0625, 12, 2.9, 0));
            c.Outline = R(0.7, 0.9, 9.1, 0.3, 11, 9.3, 0.2, 9.7);
            c.Holes.Add(R(6, 6, 7.3, 6.1, 6.9, 7.7));
            return c;
        }

        /// <summary> Powers of two give the same result bit for bit, scaled; the other frames (UTM size, millimetres, turned) pass every check. </summary>
        [Fact]
        public void Similarities_ExactForPowersOfTwo_AndRightInEveryFrame()
        {
            Case c = Mixed(0, 0, 1, 1);
            TerrainScatteredTIN tin = c.Good();
            Assert.Single(tin.Conflicts);
            string shape = Shape(tin);
            int frames = 0;
            foreach (Similarity s in Similarity.All()) {
                Vector2d T(Vector2d p) { Vector3d q = s.Apply(new Vector3d(p.x, p.y, 0)); return new Vector2d(q.x, q.y); }
                // (a turn about x or y is none of a terrain: the turned heights would be those of another surface; the plan turns with it)
                Vector3d T3(Vector3d p) { Vector2d q = T(new Vector2d(p.x, p.y)); return new Vector3d(q.x, q.y, p.z * s.Scale + s.Translation.z); }
                var d = new Case { MaxError = c.MaxError * s.Scale, Points = c.Points.Select(T3).ToList(), Outline = c.Outline.Select(T).ToArray(), Holes = c.Holes.Select(h => h.Select(T).ToArray()).ToList() };
                d.Lines = c.Lines.Select(l => new TerrainBreakline(l.Points.Select((p, i) => T3(new Vector3d(p.x, p.y, l.Z[i]))), TerrainBreaklineHeights.FromInput)).ToList();
                TerrainScatteredTIN other = d.Good();
                Assert.Equal(tin.LinesAgree, other.LinesAgree);
                if (!s.IsExact) continue;
                frames++;
                Assert.Equal(shape, Shape(other, 1 / s.Scale));
                Assert.Equal(tin.LineHeightGap, other.LineHeightGap.Select(g => g / s.Scale));
                Assert.Equal(tin.LineLengthWithoutData, other.LineLengthWithoutData / s.Scale);
                Assert.Equal(tin.StepDistance, other.StepDistance / s.Scale);
                Assert.Equal(tin.StepTriangles, other.StepTriangles);
                Assert.Equal(tin.MaxConflict, other.MaxConflict / s.Scale);
            }
            Assert.True(frames >= 2);
            // plan and height by different powers
            Assert.Equal(new[] { tin.Result.TriangleCount, tin.Junctions, tin.Conflicts[0] },
                new[] { Mixed(0, 0, 1.0 / 64, 32).Good() }.SelectMany(t => new[] { t.Result.TriangleCount, t.Junctions, t.Conflicts[0] }));
        }

        [Fact]
        public void Cancel_AtEveryStage_GivesTheStatusAndNoResult()
        {
            Case c = Mixed(0, 0, 1, 1);
            int calls = 0;
            TerrainScatteredTIN tin = c.Make();
            tin.CancelF = () => { calls++; return false; };
            Assert.True(tin.Compute());
            int all = calls;
            for (int stop = 1; stop <= all; stop += Math.Max(1, all / 60)) {
                calls = 0;
                tin.CancelF = () => ++calls >= stop;
                Assert.False(tin.Compute());
                Assert.Equal(TerrainScatteredTINStatus.Cancelled, tin.Status);
                Assert.Null(tin.Result);
                Assert.Empty(tin.BreaklineEdges);
                Assert.Null(tin.LinesAgree);
            }
        }

        // ------------------------------------------------- random cases and the checker itself

        /// <summary>
        /// Points, lines and rings on a small grid, so that they meet each other all the time, moved by up to 20 times the mesher's tolerance
        /// in every second case.
        /// </summary>
        static Case Random(int seed)
        {
            var r = new Random(seed);
            double o = seed % 2 == 0 ? 0 : 1 << 20, amp = seed % 2 == 0 ? 0 : new[] { 0.2, 1, 3, 20 }[r.Next(4)] * Math.Pow(2, -21);
            double J(double v) => o + v + (r.Next(2) == 0 ? amp * (2 * r.NextDouble() - 1) : 0);
            int m = r.Next(3, 10);
            var c = new Case { MaxError = new[] { 0, 0.1, 0.25, 0.5 }[r.Next(4)] };
            for (int i = r.Next(5, 120); i > 0; --i) c.Points.Add(new Vector3d(J(r.Next(m + 1)), J(r.Next(m + 1)), 0.25 * r.Next(5)));
            c.Points.Add(new Vector3d(o, o, 0)); c.Points.Add(new Vector3d(o + m, o, 0)); c.Points.Add(new Vector3d(o, o + m, 0));
            c.Points = c.Points.GroupBy(p => (p.x, p.y)).Select(g => g.First()).ToList();
            double z = 0.25 * r.Next(4);
            for (int i = r.Next(0, 6); i > 0; --i)
                c.Lines.Add(Line(Enumerable.Range(0, r.Next(2, 6)).SelectMany(_ => new[] { J(r.Next(-1, m + 2)), J(r.Next(-1, m + 2)), z + c.MaxError * r.Next(3) / 2 }).ToArray()));
            Vector2d[] R() { int x = r.Next(-1, m), y = r.Next(-1, m), w = r.Next(1, m + 1), h = r.Next(1, m + 1); return Ring(J(x), J(y), J(x + w), J(y), J(x + w), J(y + h), J(x), J(y + h)); }
            if (r.Next(3) == 0) c.Outline = R();
            for (int i = r.Next(0, 3); i > 0; --i) c.Holes.Add(R());
            return c;
        }

        [Fact]
        public void RandomLinesAndRings_AllChecked()
        {
            int done = 0, conflicts = 0, junctions = 0, outside = 0;
            for (int seed = 0; seed < 600; ++seed) {
                Case c = Random(seed);
                TerrainScatteredTIN tin = c.Make();
                tin.CheckLineHeights = seed % 2 == 0;
                if (!tin.Compute()) {
                    Assert.True(tin.Status == TerrainScatteredTINStatus.ContradictingLines || tin.Status == TerrainScatteredTINStatus.EmptyDomain, seed + ": " + tin.Status + " " + tin.Message);
                    if (tin.Status == TerrainScatteredTINStatus.ContradictingLines) Assert.True(c.Checker().LargestContradiction(out double unsure) > c.MaxError - unsure);
                    continue;
                }
                TerrainLineChecker checker = c.Checker();
                TerrainLineChecker.Snapshot result = TerrainLineChecker.Snapshot.Of(tin);
                List<string> faults = checker.Check(result);
                // (which of two overlapping lines within a tolerance of each other counts once is open)
                if (seed % 2 == 1) faults.RemoveAll(f => f.StartsWith("length without data"));
                Assert.True(faults.Count == 0, seed + ": " + string.Join("; ", faults));
                if (tin.LineHeightGap != null) {
                    var bare = new TerrainScatteredTIN(c.Points) { MaxError = c.MaxError };
                    Assert.True(bare.Compute());
                    faults = checker.CheckGaps(result, bare.Result, checker.LargestContradiction(out _) > 0 ? c.MaxError : 0);
                    Assert.True(faults.Count == 0, seed + ": " + string.Join("; ", faults));
                }
                done++;
                conflicts += tin.Conflicts.Count;
                junctions += tin.Junctions;
                outside += tin.PointsOutsideDomain;
            }
            Assert.True(done > 400 && conflicts > 200 && junctions > 1000 && outside > 1000, done + " " + conflicts + " " + junctions + " " + outside);
        }

        /// <summary> Every kind of planted error is found: a check that accepts a wrong result proves nothing. </summary>
        [Fact]
        public void Checker_FindsPlantedErrors()
        {
            Case c = Mixed(0, 0, 1, 1);
            TerrainScatteredTIN tin = c.Make();
            Assert.True(tin.Compute());
            var bare = new TerrainScatteredTIN(c.Points) { MaxError = c.MaxError };
            Assert.True(bare.Compute());
            void Finds(string kind, Action<TerrainLineChecker.Snapshot> plant)
            {
                TerrainLineChecker.Snapshot s = TerrainLineChecker.Snapshot.Of(tin);
                plant(s);
                List<string> faults = c.Checker().Check(s).Concat(c.Checker().CheckGaps(s, bare.Result, 0.125)).ToList();
                Assert.True(faults.Any(f => f.StartsWith(kind)), kind + " not found: " + string.Join("; ", faults));
            }
            Assert.Empty(c.Checker().Check(TerrainLineChecker.Snapshot.Of(tin)));
            Finds("flipped", s => s.T[7] = new Index3i(s.T[7].b, s.T[7].a, s.T[7].c));
            Finds("area", s => s.T.RemoveAt(7));
            Finds("lost point", s => s.T.RemoveAll(t => s.V[t.a].x < 5));
            Finds("not manifold", s => s.T.Add(s.T[7]));
            Finds("line missing", s => s.Lines.RemoveAt(0));
            Finds("line piece", s => s.Lines.Add(new Index2i(0, s.V.Count - 1)));
            // a piece across another one: from one side of a listed piece to the other
            Finds("crossing", s => {
                Index2i e = s.Lines[0];
                int[] sides = s.T.Where(t => (t.a == e.a || t.b == e.a || t.c == e.a) && (t.a == e.b || t.b == e.b || t.c == e.b)).Select(t => t.a + t.b + t.c - e.a - e.b).ToArray();
                s.Lines.Add(new Index2i(sides[0], sides[1]));
            });
            // the edge of a line flipped to the other diagonal, the piece still listed
            Finds("line piece", s => {
                Index2i e = s.Lines[0];
                int[] at = Enumerable.Range(0, s.T.Count).Where(i => s.T[i].array.Contains(e.a) && s.T[i].array.Contains(e.b)).ToArray();
                int p = s.T[at[0]].array.Sum() - e.a - e.b, q = s.T[at[1]].array.Sum() - e.a - e.b;
                s.T[at[0]] = new Index3i(e.a, p, q);
                s.T[at[1]] = new Index3i(e.b, q, p);
            });
            int lineEnd = tin.Result.VertexIndices().ToList().FindIndex(v => tin.Result.GetVertex(v) == new Vector3d(2, 2, 0));
            Finds("line height", s => s.V[lineEnd] = new Vector3d(2, 2, 0.01));
            Finds("line vertex", s => s.V[lineEnd] = new Vector3d(2, 2.001, 0));
            Finds("over the bound", s => s.Conflicts.Clear());
            int inner = tin.Result.VertexIndices().ToList().FindIndex(v => c.Points.Contains(tin.Result.GetVertex(v)));
            Finds("over the bound", s => s.V[inner] += new Vector3d(0, 0, 0.2));
            Finds("conflict", s => s.Conflicts.Add(0));
            Finds("conflict", s => s.Met = true);
            Finds("points outside", s => s.Outside++);
            Finds("achieved error", s => s.Achieved = 1);
            Finds("length without data", s => s.NoData *= 1.001);
            Finds("gap", s => s.Gap[0] += 0.2);
            Finds("steps", s => s.StepDistance *= 1.001);
            Finds("steps", s => s.Steps.RemoveAt(0));
            // a triangle in the hole
            Finds("domain", s => {
                int v = s.V.Count;
                foreach (Vector2d p in c.Holes[0]) s.V.Add(new Vector3d(p.x, p.y, 0));
                s.T.Add(new Index3i(v, v + 1, v + 2));
            });
        }
    }
}
