using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Reducer.KeepShape (#4520): a count that is too small for the shape gives more triangles, not another shape </summary>
    public class ReducerKeepShapeTests
    {
        readonly Xunit.Abstractions.ITestOutputHelper _out;
        public ReducerKeepShapeTests(Xunit.Abstractions.ITestOutputHelper o) { _out = o; }

        static DMesh3 Box(Vector3d centre, Vector3d half, int n)
        {
            return new GridBox3Generator { Box = new Box3d(centre, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // a top on four legs, each part of 192 triangles
        static DMesh3 Table()
        {
            DMesh3 m = Box(new Vector3d(0, 0, 1), new Vector3d(1, 0.6, 0.05), 5);
            foreach (int x in new[] { -1, 1 })
                foreach (int y in new[] { -1, 1 })
                    MeshEditor.Append(m, Box(new Vector3d(0.9 * x, 0.5 * y, 0.45), new Vector3d(0.05, 0.05, 0.45), 5));
            return m;
        }

        // a wall of 100 bricks, each only 3 % of the wall in size: losing one is seen in the volume, not in the distance. Every other one is stored inside out if asked
        static DMesh3 Bricks(bool insideOut = false, int n = 3)
        {
            var m = new DMesh3(false);
            for (int i = 0; i < 100; ++i) {
                DMesh3 b = Box(new Vector3d(1.1 * (i % 10), 0, 1.1 * (i / 10)), new Vector3d(0.25, 0.1, 0.1), n);
                if (insideOut && i % 2 == 1)
                    b.ReverseOrientation();
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static DMesh3 Balls(int n, double radius)
        {
            var m = new DMesh3(false);
            for (int i = 0; i < 20; ++i) {
                DMesh3 b = Ball(n);
                MeshTransforms.Scale(b, radius);
                MeshTransforms.Translate(b, new Vector3d(i % 10, 0, i / 10));
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static DMesh3 Ball(int n = 12) { return new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh(); }

        // a ball with a long thin horn
        static DMesh3 Horned(int n)
        {
            DMesh3 m = Ball(n);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.97)
                    m.SetVertex(v, p + new Vector3d(0, 0, 60 * (p.z - 0.97)));
            }
            return m;
        }

        // (the full distance both ways, not the points that the Reducer looks at)
        static void SameShape(DMesh3 input, DMesh3 result)
        {
            Assert.Equal(input.IsClosed(), result.IsClosed());
            Assert.True(result.CheckValidity());
            double size = input.GetBounds().DiagonalLength;
            var h = new MeshHausdorffDistance(input, result) { Tolerance = 1e-3 * size };
            h.Compute();
            Assert.InRange(h.UpperBound / size, 0, 0.0225);
            if (input.IsClosed())
                Assert.InRange(SimplifiedShape.VolumeOfParts(result) / SimplifiedShape.VolumeOfParts(input), 0.95, 1.05);
        }

        static void SameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.Vertices(), b.Vertices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            Assert.Equal(a.Triangles(), b.Triangles());
        }

        static DMesh3 Reduced(DMesh3 input, int count, bool keepShape = true)
        {
            var m = new DMesh3(input);
            new Reducer(m) { KeepShape = keepShape }.ReduceToTriangleCount(count);
            return m;
        }

        // (only what the base library has too)
        [Fact]
        public void Simplify_TableKeepsItsLegs()
        {
            GeometryResult<DMesh3> r = MeshOps.Simplify(Table(), new SolidSimplifyFacadeOptions { TargetTriangleCount = 24 });
            Assert.True(r.IsSuccess, r.Error);
            SameShape(Table(), r.Value);
            Assert.Contains(r.Warnings, w => w.Contains("24 was not reached"));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void CountTooSmall_KeepsTheShape(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            foreach (DMesh3 start in new[] { Table(), Bricks(), Horned(12) }) {
                int count = start.TriangleCount / 40;
                DMesh3 expected = Reduced(start, count), input = Invariance.Transformed(start, s), m = new DMesh3(input);
                var r = new Reducer(m);
                r.ReduceToTriangleCount(count);
                Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
                Assert.False(r.TargetReached);
                Assert.Contains("too small for the shape", r.ShapeWarning);
                SameShape(input, m);
                Assert.True(m.TriangleCount <= 0.75 * start.TriangleCount, $"{m.TriangleCount} of {start.TriangleCount}");
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(expected, Invariance.MappedBack(m, s)));
            }
        }

        // the same far outside the usual sizes
        [Theory]
        [InlineData(100)]
        [InlineData(-100)]
        public void PowersOfTwo_SameResult(int k)
        {
            DMesh3 start = Table(), expected = Reduced(start, 24), m = Table();
            MeshTransforms.Scale(m, Math.Pow(2, k));
            new Reducer(m).ReduceToTriangleCount(24);
            MeshTransforms.Scale(m, Math.Pow(2, -k));
            SameMesh(expected, m);
        }

        [Fact]
        public void KeepShapeOff_TheCountComesFirst()
        {
            DMesh3 start = Table(), m = new DMesh3(start);
            var r = new Reducer(m) { KeepShape = false };
            r.ReduceToTriangleCount(24);
            Assert.True(r.TargetReached);
            Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            Assert.Null(r.ShapeWarning);
            GeometryResult<DMesh3> f = MeshOps.Simplify(start, new SolidSimplifyFacadeOptions { TargetTriangleCount = 24, KeepShape = false });
            Assert.True(f.Value.TriangleCount <= 24);
            Assert.Contains(f.Warnings, w => w.Contains("lost their shape"));
        }

        // a count that the shape allows: not one bit changes
        [Fact]
        public void ShapeKept_IsTheResultWithoutTheCheck()
        {
            foreach (DMesh3 start in new[] { Ball(), Table(), Horned(12) }) {
                var m = new DMesh3(start);
                var r = new Reducer(m);
                r.ReduceToTriangleCount(start.TriangleCount * 2 / 5);
                Assert.Equal(ReducerShapeStatus.Kept, r.ShapeStatus);
                Assert.Null(r.ShapeWarning);
                Assert.True(r.TargetReached);
                SameMesh(Reduced(start, start.TriangleCount * 2 / 5, false), m);
            }
        }

        // the first result spends its triangles on the wrong places: the second has the shape with as few
        [Fact]
        public void CountCanBeReached_ShapeAndCount()
        {
            DMesh3 start = Table(), m = new DMesh3(start);
            int count = 72;
            Assert.NotNull(SimplifiedShape.Warning(start, Reduced(start, 24, false)));
            var r = new Reducer(m);
            r.ReduceToTriangleCount(count);
            Assert.True(r.TargetReached);
            Assert.Null(r.ShapeWarning);
            SameShape(start, m);
        }

        // no distance above 2 %, but half of the volume gone
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void VolumeLost_IsSeenAndKept(bool insideOut)
        {
            DMesh3 start = Bricks(insideOut), lost = Reduced(start, 400, false), m = new DMesh3(start);
            Assert.True(SimplifiedShape.DistanceFound(start, lost) < 0.02 * start.GetBounds().DiagonalLength);
            Assert.True(SimplifiedShape.VolumeOfParts(lost) < 0.8 * SimplifiedShape.VolumeOfParts(start));
            Assert.Contains("smaller than that of the input", SimplifiedShape.Warning(start, lost));
            var r = new Reducer(m);
            r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameShape(start, m);
            Assert.Equal(0, r.RepeatTries);     // (the volume is held by its own guard, without a limit on the distance)
            Assert.True(m.TriangleCount < start.TriangleCount, "the volume that may go is not used");
            // (stored inside out or not: the same work)
            Assert.Equal(Reduced(Bricks(), 400).TriangleCount, m.TriangleCount);
        }

        // an open part, or parts that lie far apart, don't hide what the closed ones lose
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void VolumeOfTheClosedParts_CountsInEveryFile(bool open)
        {
            DMesh3 start = Bricks(open);
            if (open) {
                DMesh3 ball = Ball();
                ball.RemoveTriangle(0);
                MeshTransforms.Scale(ball, 0.6);
                MeshTransforms.Translate(ball, new Vector3d(5, 3, 5));
                MeshEditor.Append(start, ball);
            } else
                MeshEditor.Append(start, Box(new Vector3d(300, 0, 0), new Vector3d(0.1, 0.1, 0.1), 3));
            Assert.Contains("smaller than that of the input", SimplifiedShape.Warning(start, Reduced(start, 420, false)));
            Assert.Equal(open ? 0 : 1, new SimplifiedShape(start).VolumeSign[start.MaxTriangleID - 1]);
            DMesh3 m = new DMesh3(start);
            var r = new Reducer(m);
            r.ReduceToTriangleCount(420);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.InRange(SimplifiedShape.VolumeOfParts(m) / SimplifiedShape.VolumeOfParts(start), 0.95, 1.05);
            Assert.True(m.TriangleCount < start.TriangleCount);
            // (the volume of the open one is not guarded)
            if (open)
                Assert.InRange(m.TriangleIndices().Count(t => m.GetTriCentroid(t).y > 1), 1, 40);
        }

        // a large box and three bars beside it: a bar has hardly any of the volume, and all of it lies within 2 %
        static DMesh3 Bars(double half, bool bowtie, int n)
        {
            var corner = new Vector3d(1, 0.6, 0.4);
            DMesh3 m = Box(Vector3d.Zero, corner, 5);
            for (int i = 0; i < 3; ++i) {
                var size = new Vector3d(0.6, half, half);
                DMesh3 bar = Box(bowtie && i == 0 ? corner + size : new Vector3d(0, 0.8 + 0.15 * i, 0), size, n);
                if (i == 1)
                    bar.ReverseOrientation();
                MeshEditor.Append(m, bar);
            }
            if (bowtie == false)
                return m;
            // (the first bar begins at the corner of the box: one vertex of two parts)
            int[] same = m.VertexIndices().Where(v => m.GetVertex(v).Distance(corner) < 1e-9).ToArray();
            Assert.Equal(2, same.Length);
            var joined = new DMesh3(false);
            int[] map = m.VertexIndices().Select(v => v == same[1] ? -1 : joined.AppendVertex(m.GetVertex(v))).ToArray();
            map[same[1]] = map[same[0]];
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                joined.AppendTriangle(map[q.a], map[q.b], map[q.c]);
            }
            return joined;
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]       // (the repeat goes on from a head start, with the limit on the distance)
        public void OnePartAlone_KeepsMostOfItsVolume(bool bowtie, bool headStart)
        {
            DMesh3 start = Bars(0.02, bowtie, headStart ? 12 : 5), lost = Reduced(start, 36, false), m = new DMesh3(start);
            var shape = new SimplifiedShape(start);
            Assert.Equal(4, shape.PartVolume.Length);
            Assert.Equal(1.2 * 0.04 * 0.04, shape.PartVolume[2], 12);
            Assert.All(shape.PartChanges(start), c => Assert.Equal(0, c, 9));
            // (together the parts have lost next to nothing)
            Assert.Null(SimplifiedShape.Warning(start, lost));
            Assert.Contains("A part of the mesh has lost its shape", shape.Lost(lost, null, true, out double excess));
            Assert.Equal(shape.PartChanges(lost).Max(c => Math.Abs(c)) / 0.25, excess, 9);
            Assert.False(shape.FarAway);

            var r = new Reducer(m) { VolumeGuardAlone = headStart == false, HeadStartTriangles = headStart ? 50 : int.MaxValue };
            r.ReduceToTriangleCount(36);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(headStart ? 1 : 0, r.RepeatTries);
            Assert.Equal(headStart, r.RepeatStartTriangles < start.TriangleCount);
            Assert.All(shape.PartChanges(m), c => Assert.InRange(c, -0.25, 0.25));
            Assert.True(shape.PartChanges(m).Max(c => Math.Abs(c)) > 0.02, "the volume that may go is not used");
            Assert.InRange(m.TriangleCount, 36, 140);
            SameShape(start, m);
        }

        // round parts give their volume away bit by bit, so the limit is used up; the sums that the reduction keeps are those of the result
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]       // (each ball has a vertex in common with the next)
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void LimitOfAPart_IsUsedButNotPassed(bool bowtie, bool headStart)
        {
            DMesh3 start = Box(Vector3d.Zero, new Vector3d(1, 1, 1), 12);
            var balls = new DMesh3(false);
            for (int i = 0; i < 4; ++i) {
                DMesh3 ball = Ball(headStart ? 25 : 13);
                MeshTransforms.Scale(ball, 0.18);
                MeshTransforms.Translate(ball, new Vector3d(0.36 * i, 1.5, 0));
                if (i == 2)
                    ball.ReverseOrientation();
                MeshEditor.Append(balls, ball);
            }
            if (bowtie) {
                var one = new DMesh3(false);
                var at = new Dictionary<Vector3d, int>();
                foreach (int t in balls.TriangleIndices()) {
                    int[] v = balls.GetTriangle(t).array.Select(k => {
                        Vector3d p = balls.GetVertex(k), key = new Vector3d(Math.Round(p.x, 9), Math.Round(p.y, 9), Math.Round(p.z, 9));
                        return at.TryGetValue(key, out int id) ? id : at[key] = one.AppendVertex(p);
                    }).ToArray();
                    one.AppendTriangle(v[0], v[1], v[2]);
                }
                Assert.Equal(3, one.VertexIndices().Count(v => one.IsBowtieVertex(v)));
                balls = one;
            }
            MeshEditor.Append(start, balls);
            DMesh3 m = new DMesh3(start);
            var shape = new SimplifiedShape(start);
            Assert.Equal(5, shape.PartVolume.Length);
            var r = new Reducer(m) { VolumeGuardAlone = headStart == false, HeadStartTriangles = headStart ? 250 : int.MaxValue };
            r.ReduceToTriangleCount(30);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(headStart, r.RepeatStartTriangles < start.TriangleCount);
            // (one step further a ball would have lost too much for a start)
            Assert.True(r.RepeatStartTriangles > 250);
            double[] change = shape.PartChanges(m), volume = shape.PartVolume;
            _out.WriteLine($"{start.TriangleCount} {m.TriangleCount} tries {r.RepeatTries} start {r.RepeatStartTriangles} " + string.Join(" ", change));
            for (int i = 0; i < 5; ++i) {
                Assert.InRange(change[i], -0.25, 0.25);
                Assert.Equal(change[i] * volume[i], r.RepeatPartChange[i], 9);
            }
            if (headStart == false)
                Assert.InRange(change.Min(), -0.25, -0.22);
        }

        // the closed parts together are as thin as a sheet, but one is solid: its own limit holds without one for all
        [Fact]
        public void SolidPartBesideASheet_HasItsOwnLimit()
        {
            DMesh3 start = Box(Vector3d.Zero, new Vector3d(0.7, 0.7, 1e-7), 9);
            MeshEditor.Append(start, Box(new Vector3d(0, 0, 0.1), new Vector3d(0.13, 0.005, 0.005), 5));
            var shape = new SimplifiedShape(start);
            Assert.Equal(0, shape.Volume);
            Assert.Single(shape.PartVolume);
            Assert.True(shape.PartChanges(Reduced(start, 8, false))[0] < -0.25);
            DMesh3 m = new DMesh3(start);
            var r = new Reducer(m);
            r.ReduceToTriangleCount(8);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            _out.WriteLine($"tries {r.RepeatTries} {m.TriangleCount} {shape.PartChanges(m)[0]}");
            Assert.InRange(r.RepeatTries, 0, 1);       // (with the limit on the distance alone it takes more)
            Assert.InRange(shape.PartChanges(m)[0], -0.25, 0.25);
            Assert.InRange(m.TriangleCount, 8, 60);
        }

#if !NETFRAMEWORK
        // the default is for those who ask for a reduction. Every Reducer that the library makes for a step of another operation says that it does without
        // (SolidOps.Simplify is the caller's own reduction, and one on an empty mesh only reads settings)
        [Fact]
        public void ReducersInsideOtherOperations_DoWithout()
        {
            string root = ExactCodeAnalyzerTests.RepoRoot();
            var open = new List<string>();
            int seen = 0;
            foreach (string dir in new[] { "mesh", "mesh_ops", "demos/PrintPrep/src" })
                foreach (string file in System.IO.Directory.GetFiles(System.IO.Path.Combine(root, dir), "*.cs", System.IO.SearchOption.AllDirectories)) {
                    string text = string.Join("\n", System.IO.File.ReadLines(file).Where(l => l.TrimStart().StartsWith("//") == false));
                    foreach (System.Text.RegularExpressions.Match at in System.Text.RegularExpressions.Regex.Matches(text, @"new (g3\.)?(Counting)?Reducer\(")) {
                        ++seen;
                        string made = text.Substring(at.Index, text.IndexOf(';', at.Index) - at.Index);
                        if (made.Contains("KeepShape = false") == false && made.Contains("WithoutNormals()") == false && System.IO.Path.GetFileName(file) != "SolidOps.cs")
                            open.Add(System.IO.Path.GetFileName(file) + ": " + made);
                    }
                }
            Assert.True(seen >= 10, seen + " found");
            Assert.True(open.Count == 0, string.Join("\n", open));
        }
#endif

        // too small to be seen, or a sheet with two sides: not looked at one by one
        [Fact]
        public void SmallPartsAndSheets_HaveNoLimitOfTheirOwn()
        {
            DMesh3 start = Bars(0.02, false, 5);
            MeshEditor.Append(start, Box(new Vector3d(0, -1, 0), new Vector3d(0.03, 0.03, 0.03), 5));
            MeshEditor.Append(start, Box(new Vector3d(0, -1.5, 0), new Vector3d(0.6, 0.6, 1e-5), 5));
            var shape = new SimplifiedShape(start);
            Assert.Equal(4, shape.PartVolume.Length);
            foreach (int t in start.TriangleIndices())
                Assert.Equal(start.GetTriCentroid(t).y > -0.7, shape.PartOf[t] >= 0);
            Assert.All(start.TriangleIndices(), t => Assert.NotEqual(0, shape.VolumeSign[t]));
        }

        // the patches of a large mesh would each count the volume for themselves
        [Fact]
        public void VolumeGuard_HoldsWithPatches()
        {
            DMesh3 start = Balls(30, 0.3), m = new DMesh3(start), plain = new DMesh3(start);
            var p = new Reducer(plain) { PatchMode = ReducerPatchMode.On, KeepShape = false };
            p.ReduceToTriangleCount(600);
            Assert.Equal(ReducerPatchStatus.Used, p.PatchStatus);
            Assert.False(new SimplifiedShape(start).Lost(plain, null, true, out _) == null);
            var r = new Reducer(m) { PatchMode = ReducerPatchMode.On };
            r.ReduceToTriangleCount(600);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(0, r.RepeatTries);
            SameShape(start, m);
        }

        [Fact]
        public void LargerVolume_IsSeenToo()
        {
            var thick = new DMesh3(false);
            for (int i = 0; i < 100; ++i)
                MeshEditor.Append(thick, Box(new Vector3d(1.1 * (i % 10), 0, 1.1 * (i / 10)), new Vector3d(0.27, 0.11, 0.11), 3));
            Assert.Contains("30.7 % larger than that of the input", SimplifiedShape.Warning(Bricks(), thick));
            new SimplifiedShape(Bricks()).Lost(thick, null, true, out double excess);
            Assert.InRange(excess, 6.1, 6.2);       // (30.7 of 5)
        }

        // the farthest place lies between the measured points: the points alone say 1.1 or 0.4 %
        [Theory]
        [InlineData(0.3)]
        [InlineData(0.1)]
        public void FarthestPlaceBetweenThePoints_IsMeasured(double above)
        {
            // a sheet of 20 x 20 squares with a hole of 2 x 2, and one point a little above it
            DMesh3 sheet = new DMesh3(false), flat = new DMesh3(false);
            for (int k = 0; k < 441; ++k)
                sheet.AppendVertex(new Vector3d(k % 21, k / 21, k == 21 * 15 + 3 ? above : 0));
            for (int k = 0; k < 420; ++k) {
                int x = k % 21, y = k / 21;
                if (x == 20 || (x >= 15 && x < 17 && y >= 10 && y < 12))
                    continue;
                sheet.AppendTriangle(k, k + 1, k + 22);
                sheet.AppendTriangle(k, k + 22, k + 21);
            }
            foreach (int k in new[] { 0, 20, 440, 420 })
                flat.AppendVertex(sheet.GetVertex(k));
            flat.AppendTriangle(0, 1, 2);
            flat.AppendTriangle(0, 2, 3);
            var shape = new SimplifiedShape(sheet);
            Assert.Equal(above, shape.DistanceTo(flat), 9);
            string lost = shape.Lost(flat, null, false, out double excess);
            Assert.Contains("at least 3.5 % of the model's size away", lost);
            Assert.InRange(excess, 1.7, 1.8);
            Assert.True(shape.FarAway);
        }

        // (the volume is a product of three lengths)
        [Theory]
        [InlineData(-320)]
        [InlineData(310)]
        public void VeryLargeOrSmall_NotChecked(int k)
        {
            DMesh3 m = Bricks();
            MeshTransforms.Scale(m, Math.Pow(2, k));
            var r = new Reducer(m);
            r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            Assert.Equal(400, m.TriangleCount);
        }

        [Fact]
        public void Simplify_SaysThatTheCountIsTooSmall()
        {
            var result = MeshOps.Simplify(Bricks(), new SolidSimplifyFacadeOptions { TargetTriangleCount = 400 });
            Assert.Contains(result.Warnings, w => w.Contains("The count is too small for the shape"));
        }

        [Fact]
        public void VertexCount_KeepsTheShape()
        {
            DMesh3 m = Table();
            var r = new Reducer(m);
            r.ReduceToVertexCount(20);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.False(r.TargetReached);
            SameShape(Table(), m);
        }

        [Fact]
        public void SecondReductionOnOneInstance_IsLikeAFreshOne()
        {
            DMesh3 m = Table();
            var r = new Reducer(m);
            r.ReduceToTriangleCount(24);
            Assert.False(r.HasDeviationReference);
            Assert.False(r.DeviationIsTwoSided);
            Assert.Equal(0, r.MaxDeviation);
            Assert.Null(r.MaxDeviationTwoSidedAsked);
            DMesh3 first = new DMesh3(m);
            m.Copy(Table());
            r.ReduceToTriangleCount(24);
            SameMesh(first, m);
            m.Copy(Bricks());
            r.ReduceToTriangleCount(400);
            SameMesh(Reduced(Bricks(), 400), m);
            // the caller's own limit afterwards
            DMesh3 plain = Table();
            new Reducer(plain) { MaxDeviation = 0.02 }.ReduceToTriangleCount(24);
            m.Copy(Table());
            r.MaxDeviation = 0.02;
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            Assert.True(r.DeviationIsTwoSided);
            SameMesh(plain, m);
        }

        // the caller's reference and its false for the second direction are used by none of the repeats, and are there afterwards
        [Fact]
        public void SettingsOfTheCaller_AreGivenBack()
        {
            DMesh3 m = Table();
            var r = new Reducer(m) { MaxDeviationTwoSided = false };
            r.SetDeviationReference(Ball());
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameMesh(Reduced(Table(), 24), m);
            Assert.True(r.HasDeviationReference);
            Assert.False(r.MaxDeviationTwoSidedAsked);
            Assert.Equal(0, r.MaxDeviation);
        }

        [Fact]
        public void Constraints_HoldInTheRepeat()
        {
            DMesh3 m = Table();
            var cons = new MeshConstraints();
            int[] pinned = m.VertexIndices().Where(v => v % 25 == 0).ToArray();
            foreach (int v in pinned)
                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            var r = new Reducer(m);
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            foreach (int v in pinned) {
                Assert.True(m.IsVertex(v));
                Assert.Equal(Table().GetVertex(v), m.GetVertex(v));
                Assert.True(cons.GetVertexConstraint(v).Fixed);
            }
            SameShape(Table(), m);
        }

        // a cancel at any time leaves a whole mesh; one in the repeat leaves the finished first result
        [Fact]
        public void Cancel_LeavesTheFirstResult()
        {
            DMesh3 lost = Reduced(Table(), 24, false);
            int polls = 0;
            new Reducer(Table()) { KeepShape = false, Progress = new ProgressCancel(() => { ++polls; return false; }) }.ReduceToTriangleCount(24);
            int all = 0;
            new Reducer(Table()) { Progress = new ProgressCancel(() => { ++all; return false; }) }.ReduceToTriangleCount(24);
            Assert.True(all > polls + 100, $"{all}, {polls}");
            int firsts = 0;
            for (int at = polls + 1; at < all; at += Math.Max(1, (all - polls) / 25)) {
                DMesh3 m = Table();
                int n = 0;
                var r = new Reducer(m) { Progress = new ProgressCancel(() => ++n >= at) };
                r.ReduceToTriangleCount(24);
                Assert.True(m.CheckValidity());
                Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
                Assert.Null(r.ShapeWarning);
                Assert.Equal(0, r.MaxDeviation);
                SameMesh(lost, m);
                ++firsts;
            }
            Assert.True(firsts > 20);
        }

        // a cancel while the result is measured: it stays, but nothing is said about its shape
        [Fact]
        public void CancelInTheMeasurement_NotChecked()
        {
            int plain = 0, all = 0;
            new Reducer(Ball()) { KeepShape = false, Progress = new ProgressCancel(() => { ++plain; return false; }) }.ReduceToTriangleCount(600);
            var whole = new Reducer(Ball()) { Progress = new ProgressCancel(() => { ++all; return false; }) };
            whole.ReduceToTriangleCount(600);
            Assert.Equal(ReducerShapeStatus.Kept, whole.ShapeStatus);
            Assert.True(all > plain + 10, $"{all}, {plain}");
            DMesh3 expected = Reduced(Ball(), 600, false);
            for (int at = plain + 1; at <= all; ++at) {
                DMesh3 m = Ball();
                int n = 0;
                var r = new Reducer(m) { Progress = new ProgressCancel(() => ++n >= at) };
                r.ReduceToTriangleCount(600);
                Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
                SameMesh(expected, m);
            }
        }

        // all that belongs to the first result is there again after a cancel in the repeat
        [Fact]
        public void CancelInTheRepeat_GivesBackTheFirstResultWithAllItsData()
        {
            DMesh3 start = Table();
            // (a ball in the top: crossings that stay)
            MeshEditor.Append(start, Box(new Vector3d(0, 0, 1), new Vector3d(0.3, 0.3, 0.3), 5));
            int[] line = start.EdgeIndices().Where(e => e % 7 == 0).ToArray();
            (Reducer r, DMesh3 m, MeshConstraints c) Run(bool keepShape, bool log, Func<bool> cancel)
            {
                var c = new MeshConstraints();
                foreach (int e in line)
                    c.SetOrUpdateEdgeConstraint(e, EdgeConstraint.NoFlips);
                var m = new DMesh3(start);
                var r = new Reducer(m) { KeepShape = keepShape, RecordCollapseLog = log, ErrorSamples = 0, Progress = new ProgressCancel(cancel) };
                r.SetExternalConstraints(c);
                r.ReduceToTriangleCount(40);
                return (r, m, c);
            }
            foreach (bool log in new[] { false, true }) {
                int polls = 0, all = 0;
                var first = Run(false, log, () => { ++polls; return false; });
                var full = Run(true, log, () => { ++all; return false; });
                Assert.Equal(ReducerShapeStatus.KeptByRepeat, full.r.ShapeStatus);
                Assert.Equal(ReducerCheckStatus.CrossingsLeft, first.r.CheckStatus);
                Assert.NotEqual(first.r.LargestErrorEstimate, full.r.LargestErrorEstimate);
                for (int at = polls + 1; at < all; at += Math.Max(1, (all - polls) / 30)) {
                    int n = 0;
                    var run = Run(true, log, () => ++n >= at);
                    SameMesh(first.m, run.m);
                    Assert.Equal(ReducerShapeStatus.NotChecked, run.r.ShapeStatus);
                    Assert.Equal(first.r.CheckStatus, run.r.CheckStatus);
                    Assert.Equal(first.r.CrossingPairsLeft, run.r.CrossingPairsLeft);
                    Assert.Equal(first.r.LargestErrorEstimate, run.r.LargestErrorEstimate);
                    Assert.Equal(first.r.CollapseLog, run.r.CollapseLog);
                    Assert.All(line, e => Assert.Equal(first.c.HasEdgeConstraint(e), run.c.HasEdgeConstraint(e)));
                }
            }
        }

        // a large mesh: the repeat starts from a mesh that was reduced without the limit, as long as that one is close to the input
        [Fact]
        public void HeadStart_SameShapeFewerSteps()
        {
            DMesh3 start = Horned(40);
            DMesh3 At(int headStart, out int from)
            {
                var m = new DMesh3(start);
                var r = new Reducer(m) { HeadStartTriangles = headStart };
                r.ReduceToTriangleCount(20);
                Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
                from = r.RepeatStartTriangles;
                SameShape(start, m);
                return m;
            }
            DMesh3 full = At(int.MaxValue, out int all), quick = At(2000, out int few);
            Assert.Equal(start.TriangleCount, all);
            Assert.InRange(few, 1900, 2000);
            Assert.InRange(quick.TriangleCount, 0.5 * full.TriangleCount, 1.5 * full.TriangleCount);

            // the start is the plain reduction, and the rest keeps to what is left of the limit
            start.RemoveTriangle(start.TriangleIndices().First(t => start.GetTriCentroid(t).z < -0.9));      // (open: no guard for the volume)
            At(60, out int again);
            Assert.InRange(again, 200, 2000);       // (not down to 60: the horn would be gone)
            DMesh3 m1 = new DMesh3(start), m2 = new DMesh3(start);
            var r = new Reducer(m1) { HeadStartTriangles = 2000, ErrorSamples = 0 };
            r.ReduceToTriangleCount(20);
            var first = new Reducer(m2) { KeepShape = false, ErrorSamples = 0 };
            double firstError = 0;
            for (int count = start.TriangleCount / 2; count > 2000; count /= 2) {
                first.ReduceToTriangleCount(count);
                firstError += first.LargestErrorEstimate;
            }
            first.ReduceToTriangleCount(2000);
            firstError += first.LargestErrorEstimate;
            double near = SimplifiedShape.DistanceFound(start, m2), limit = 0.02 * start.GetBounds().DiagonalLength;
            Assert.True(near > 0);
            Assert.Equal(limit - near, r.RepeatLimit, 12);
            var second = new Reducer(m2) { MaxDeviation = r.RepeatLimit, ErrorSamples = 0 };
            second.ReduceToTriangleCount(20);
            SameMesh(m2, m1);
            Assert.Equal(firstError + second.LargestErrorEstimate, r.LargestErrorEstimate, 12);
        }

        // the same with everything that the start has to pass on: fixed vertices, the volume that is gone already, the count of vertices, the error
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void HeadStart_PassesOnWhatItDid(bool vertexCount)
        {
            DMesh3 start = Bricks(false, 9), m = new DMesh3(start);
            var cons = new MeshConstraints();
            int[] pinned = m.VertexIndices().Where(v => v % 997 == 0).ToArray();
            foreach (int v in pinned)
                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            var r = new Reducer(m) { HeadStartTriangles = 2400, VolumeGuardAlone = false };
            r.SetExternalConstraints(cons);
            if (vertexCount)
                r.ReduceToVertexCount(200);
            else
                r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.False(r.TargetReached);
            Assert.InRange(r.RepeatStartTriangles, 1200, 2400);
            SameShape(start, m);
            foreach (int v in pinned) {
                Assert.Equal(start.GetVertex(v), m.GetVertex(v));
                Assert.True(cons.GetVertexConstraint(v).Fixed);
            }
            Assert.True(r.LargestErrorEstimate < 0.03 * start.GetBounds().DiagonalLength);
        }

        // small balls: the start has lost a little of the volume, and the rest may lose only what is left
        [Fact]
        public void HeadStart_CountsTheVolumeThatIsGone()
        {
            DMesh3 start = Balls(14, 0.3), m = new DMesh3(start);
            var r = new Reducer(m) { HeadStartTriangles = start.TriangleCount / 2, VolumeGuardAlone = false };
            r.ReduceToTriangleCount(100);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.True(r.RepeatStartTriangles <= start.TriangleCount / 2);
            Assert.Equal(1, r.RepeatTries);
            SameShape(start, m);
        }

        // near in the distance, but too much of the volume is gone: no head start
        [Fact]
        public void HeadStart_NotFromAMeshThatLostTheVolume()
        {
            DMesh3 start = Balls(8, 0.1), m = new DMesh3(start), there = Reduced(start, 800, false);
            Assert.True(SimplifiedShape.DistanceFound(start, there) < 0.004 * start.GetBounds().DiagonalLength);
            Assert.True(SimplifiedShape.VolumeOfParts(there) < 0.95 * SimplifiedShape.VolumeOfParts(start));
            var r = new Reducer(m) { HeadStartTriangles = 800, VolumeGuardAlone = false };
            r.ReduceToTriangleCount(100);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.InRange(r.RepeatStartTriangles, 1000, start.TriangleCount);
            Assert.Equal(1, r.RepeatTries);
            SameShape(start, m);
        }

        // a constraint that went with its edge in the first reduction is there again in the repeat
        [Theory]
        [InlineData(int.MaxValue)]
        [InlineData(400)]       // (with a head start)
        public void EdgeConstraints_AreThereAgainInTheRepeat(int headStart)
        {
            DMesh3 m = Table(), first = Table();
            int[] line = m.EdgeIndices().Where(e => e % 7 == 0).ToArray();
            MeshConstraints Constrained()
            {
                var c = new MeshConstraints();
                foreach (int e in line)
                    c.SetOrUpdateEdgeConstraint(e, EdgeConstraint.NoFlips);
                return c;
            }
            var before = new Reducer(first) { KeepShape = false };
            before.SetExternalConstraints(Constrained());
            before.ReduceToTriangleCount(24);
            MeshConstraints cons = Constrained();
            var r = new Reducer(m) { HeadStartTriangles = headStart };
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(headStart == 400, r.RepeatStartTriangles < 480);
            int back = line.Count(e => m.IsEdge(e) && first.IsEdge(e) == false);
            Assert.True(back > 0, $"{back} of {line.Count(m.IsEdge)}, {first.TriangleCount} to {m.TriangleCount}");
            Assert.All(line, e => Assert.True(cons.HasEdgeConstraint(e) == m.IsEdge(e), $"{e}"));
        }

        // the log of the collapses is that of one run on the caller's mesh: no head start then
        [Fact]
        public void HeadStart_NotWithALogOfTheCollapses()
        {
            DMesh3 start = Horned(40), m = new DMesh3(start);
            var r = new Reducer(m) { HeadStartTriangles = 2000, RecordCollapseLog = true };
            r.ReduceToTriangleCount(20);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(start.TriangleCount, r.RepeatStartTriangles);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void OtherReductions_AreNotTouched(int which)
        {
            DMesh3 a = Table(), b = Table();
            foreach (DMesh3 m in new[] { a, b }) {
                var r = new Reducer(m) { KeepShape = m == a };
                if (which == 0) { r.MaxDeviation = 1; r.ReduceToTriangleCount(24); }
                if (which == 1) { r.SetProjectionTarget(new MeshProjectionTarget(Ball(), new DMeshAABBTree3(Ball(), true))); r.ReduceToTriangleCount(24); }
                if (which == 4) {
                    var cons = new MeshConstraints();
                    cons.SetOrUpdateVertexConstraint(0, new VertexConstraint(new MeshProjectionTarget(Ball(), new DMeshAABBTree3(Ball(), true))));
                    r.SetExternalConstraints(cons);
                    r.ReduceToTriangleCount(24);
                }
                if (which == 2) r.ReduceToEdgeLength(1);
                if (which == 3) r.ReduceToMaxQuadricError(0.1);
                Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            }
            SameMesh(a, b);
        }

        // a sheet with two sides has no volume that could be lost
        [Fact]
        public void SheetWithTwoSides_IsJudgedByTheDistance()
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(1, 1, 1e-6), 9), start = new DMesh3(m);
            Assert.Equal(0, new SimplifiedShape(start).Volume);
            var r = new Reducer(m);
            r.ReduceToTriangleCount(12);
            Assert.Equal(ReducerShapeStatus.Kept, r.ShapeStatus);
        }

        // PairCoincidentVertices: a twin edge goes with its edge. There the volume has no guard of its own, and the limits are halved
        [Fact]
        public void PairedVertices_KeepTheShapeToo()
        {
            DMesh3 start = Bricks(), m = new DMesh3(start);
            var r = new Reducer(m) { PairCoincidentVertices = true };
            r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameShape(start, m);

            // (the last try is a reduction of its own: nothing of the tries before is left)
            Assert.True(r.RepeatTries > 1);
            DMesh3 alone = new DMesh3(start);
            new Reducer(alone) { PairCoincidentVertices = true, MaxDeviation = r.RepeatLimit }.ReduceToTriangleCount(400);
            SameMesh(alone, m);
        }

        // PairCoincidentVertices with open pieces: some shrink away within every limit. The result is the best of all tries, the first one included, and not the last
        [Fact]
        public void Lost_IsTheBestOfAllTries()
        {
            int lost = 0, firstIsBest = 0, better = 0;
            for (int seed = 0; seed < 150; ++seed) {
                var random = new Random(seed);
                // (a box, of one sheet or of six, without its top, and with gaps, in the upper part or everywhere)
                var half = new Vector3d(0.1 + 0.1 * random.Next(6), 0.1 + 0.1 * random.Next(4), 0.1 + 0.1 * random.Next(3));
                DMesh3 start = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, half), EdgeVertices = 3 + seed % 4, NoSharedVertices = seed % 3 != 0 }.Generate().MakeDMesh();
                foreach (int t in start.TriangleIndices().ToArray()) {
                    double height = start.GetTriCentroid(t).z / half.z;
                    if (height > 0.99 || (height > (seed % 2 == 0 ? 0.4 : -2) && random.Next(2) == 0))
                        start.RemoveTriangle(t);
                }
                DMesh3 m = new DMesh3(start), plain = new DMesh3(start);
                new Reducer(plain) { PairCoincidentVertices = true, KeepShape = false }.ReduceToTriangleCount(start.TriangleCount / 8);
                var r = new Reducer(m) { PairCoincidentVertices = true };
                r.ReduceToTriangleCount(start.TriangleCount / 8);
                if (r.ShapeStatus != ReducerShapeStatus.Lost)
                    continue;
                ++lost;
                Assert.NotNull(r.ShapeWarning);
                Assert.Equal(r.ShapeWarning, SimplifiedShape.Warning(start, m));
                var shape = new SimplifiedShape(start);
                shape.Lost(plain, null, true, out double before);
                shape.Lost(m, null, true, out double now);
                Assert.True(now <= before, $"seed {seed}: {now} after {before}");
                if (now < before)
                    ++better;
                else {
                    SameMesh(plain, m);
                    ++firstIsBest;
                }
            }
            Assert.True(firstIsBest > 2 && better > 2, $"{lost} {firstIsBest} {better}");
        }
    }
}
