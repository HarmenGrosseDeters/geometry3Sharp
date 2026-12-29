using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TetMeshFidelityTests
    {
        static DMesh3 Box(Vector3d half) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, half) }.Generate().MakeDMesh();

        // the tets of a box itself (5 tets), so every number is known
        static TetMesh3 BoxTets(double x, double y, double z)
        {
            var t = new TetMesh3();
            for (int i = 0; i < 8; ++i)
                t.Vertices.Add(new Vector3d((i & 1) != 0 ? x : -x, (i & 2) != 0 ? y : -y, (i & 4) != 0 ? z : -z));
            foreach (var q in new[] { new[] { 0, 1, 2, 4 }, new[] { 3, 2, 1, 7 }, new[] { 5, 4, 7, 1 }, new[] { 6, 7, 4, 2 }, new[] { 1, 2, 4, 7 } })
                t.Tets.Add(new Index4i(q[0], q[1], q[2], q[3]));
            // the boundary: the facets of one tet only, outward
            var faces = new System.Collections.Generic.Dictionary<(int, int, int), (Index3i Face, int Uses)>();
            foreach (Index4i c in t.Tets) {
                foreach (Index3i f in new[] { new Index3i(c.b, c.c, c.d), new Index3i(c.a, c.d, c.c), new Index3i(c.a, c.b, c.d), new Index3i(c.a, c.c, c.b) }) {
                    int[] k = { f.a, f.b, f.c };
                    Array.Sort(k);
                    var key = (k[0], k[1], k[2]);
                    faces[key] = (f, faces.TryGetValue(key, out var seen) ? seen.Uses + 1 : 1);
                }
            }
            foreach (var face in faces.Values)
                if (face.Uses == 1)
                    t.BoundaryTriangles.Add(face.Face);
            return t;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BoxGrownInZ_GivesTheKnownDriftAndDistances(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            TetMesh3 tets = BoxTets(4, 2, 1.25);
            Assert.Null(TetMeshQuality.NotValidReason(tets));
            for (int i = 0; i < tets.Vertices.Count; ++i)
                tets.Vertices[i] = s.Apply(tets.Vertices[i]);
            TetMeshFidelity f = TetMeshFidelity.Measure(tets, Invariance.Transformed(Box(new Vector3d(4, 2, 1)), s));
            double tol = s.IsExact ? 0 : s.DistanceResolution(5);
            Assert.InRange(f.VolumeDrift, 0.25 - tol, 0.25 + tol);
            Assert.InRange(f.MaxBoundaryVertexToInput / s.Scale, 0.25 - tol, 0.25 + tol);
            // the input's corners lie on the side faces of the grown box
            Assert.InRange(f.MaxInputVertexToBoundary / s.Scale, -tol, tol);
        }

        // tets as large as the input but beside it by an eighth of its width: the drift is 0, an eighth is extra and an eighth missing
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ExactVolumes_AddWhatIsExtraAndWhatIsMissing(string frame)
        {
            Similarity s = Similarity.ByName(frame); TetMesh3 tets = BoxTets(4, 2, 1);
            for (int i = 0; i < tets.Vertices.Count; ++i) tets.Vertices[i] = s.Apply(tets.Vertices[i] + new Vector3d(1, 0, 0));
            DMesh3 input = Invariance.Transformed(Box(new Vector3d(4, 2, 1)), s); double tol = s.IsExact ? 0 : 1e-6;
            TetMeshFidelity f = TetMeshFidelity.Measure(tets, input); Assert.InRange(f.VolumeDrift, -tol, tol);
            f.MeasureVolumesExactly(tets, input);
            Assert.InRange(f.VolumeError, 0.25 - tol, 0.25 + tol); Assert.InRange(f.MissingVolume, 0.125 - tol, 0.125 + tol);
            Assert.InRange(f.ExcessVolume, 1.0 / 7 - (s.IsExact ? 1e-15 : tol), 1.0 / 7 + (s.IsExact ? 1e-15 : tol));
        }

        [Fact]
        public void ExactVolumes_OfHollowNestedAndInsideOutInputs()
        {
            (double, double, double) of(TetMesh3 t, DMesh3 m) { TetMeshFidelity f = TetMeshFidelity.Measure(t, m); f.MeasureVolumesExactly(t, m); return (f.VolumeError, f.ExcessVolume, f.MissingVolume); }
            DMesh3 box(double half, bool inward, double x = 0) { DMesh3 m = Box(half * Vector3d.One); if (inward) m.ReverseOrientation(); MeshTransforms.Translate(m, x, 0, 0); return m; }
            DMesh3 with(DMesh3 a, DMesh3 b) { MeshEditor.Append(a, b); return a; }
            TetMesh3 cube = BoxTets(2, 2, 2);
            Assert.Equal((0.0, 0.0, 0.0), of(cube, box(2, false)));
            Assert.Equal((0.0, 0.0, 0.0), of(cube, box(2, true)));                                            // turned as a whole
            Assert.Equal((0.0, 0.0, 0.0), of(cube, with(box(2, false), box(1, false))));                      // a part inside another one counts once
            Assert.Equal((8.0 / 56, 8.0 / 56, 0.0), of(cube, with(box(2, false), box(1, true))));             // a hollow space that the tets fill
            Assert.Equal((8.0 / 72, 0.0, 8.0 / 72), of(cube, with(box(2, false), box(1, true, 8))));          // a second part, inside out, without tets
            (double error, double excess, double missing) = of(cube, box(1, false, 8)); Assert.True(double.IsNaN(error) && double.IsNaN(excess) && double.IsNaN(missing));   // nothing in common
        }

        [Fact]
        public void SmallerBox_HasNegativeDrift()
        {
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 0.5), Box(new Vector3d(4, 2, 1)));
            Assert.Equal(-0.5, f.VolumeDrift);
            f.Judge(BoxTets(4, 2, 0.5), Box(new Vector3d(4, 2, 1))); Assert.Equal(0.5, f.VolumeError);
            Assert.Equal(0.0, f.MaxBoundaryVertexToInput);
            Assert.Equal(0.5, f.MaxInputVertexToBoundary);
        }

        [Fact]
        public void OpenOrMisorientedInput_HasNoDrift()
        {
            DMesh3 open = Box(new Vector3d(4, 2, 1));
            open.RemoveTriangle(0);
            Assert.True(double.IsNaN(TetMeshFidelity.Measure(BoxTets(4, 2, 1), open).VolumeDrift));
            DMesh3 flipped = Box(new Vector3d(4, 2, 1));
            flipped.ReverseTriOrientation(0);
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 1), flipped);
            Assert.True(double.IsNaN(f.VolumeDrift));
            Assert.Equal(0.0, f.MaxBoundaryVertexToInput);
        }

        [Fact]
        public void EmptyInput_MeasuresNothing()
        {
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(1, 1, 1), new DMesh3());
            Assert.True(double.IsNaN(f.VolumeDrift) && double.IsNaN(f.MaxBoundaryVertexToInput) && double.IsNaN(f.MaxInputVertexToBoundary));
        }

        // #2964: Success, and 41 % more volume than the input, which the offset makes smaller
        [Theory]
        [InlineData(600, 0.41, 14.14)]
        [InlineData(2400, 0.10, 5.30)]
        public void ThinSlab_ReportsItsDrift(double relativeOffset, double drift, double distance)
        {
            DMesh3 slab = Box(new Vector3d(3000, 3000, 35));
            var op = new MeshTetrahedralization(slab) { MaxVolumeError = 0, RequireSameTopology = false, RelativeOffset = relativeOffset };
            Assert.True(op.Compute(), op.Error);
            TetMeshFidelity f = TetMeshFidelity.Measure(op.Result, slab);
            Assert.InRange(f.VolumeDrift, drift - 0.02, drift + 0.02);
            Assert.InRange(f.MaxBoundaryVertexToInput, 0.9 * distance, 1.1 * distance);
        }

        // every run reports it, and a run without a result does not keep the one before
        [Fact]
        public void Compute_ReportsFidelity_OfEveryRun()
        {
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            var op = new MeshTetrahedralization(box) { RelativeAlpha = 10, CreaseAngleDegrees = 30 };
            Assert.Null(op.Fidelity);
            Assert.True(op.Compute(), op.Error);
            TetMeshFidelity f = TetMeshFidelity.Measure(op.Result, box);
            Assert.Equal(f.VolumeDrift, op.Fidelity.VolumeDrift);
            Assert.Equal(f.MaxBoundaryVertexToInput, op.Fidelity.MaxBoundaryVertexToInput);
            Assert.Equal(f.MaxInputVertexToBoundary, op.Fidelity.MaxInputVertexToBoundary);
            op.CancelF = () => true;
            Assert.False(op.Compute());
            Assert.Null(op.Fidelity);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Compute_FidelityScalesWithTheInput(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (!s.IsExact)
                return;     // (another frame gives another tet mesh, so other numbers)
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            var a = new MeshTetrahedralization(box) { RelativeAlpha = 10 };
            var b = new MeshTetrahedralization(Invariance.Transformed(box, s)) { RelativeAlpha = 10 };
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(a.Fidelity.VolumeDrift, b.Fidelity.VolumeDrift);
            Assert.Equal(a.Fidelity.MaxBoundaryVertexToInput, b.Fidelity.MaxBoundaryVertexToInput / s.Scale);
            Assert.Equal(a.Fidelity.MaxInputVertexToBoundary, b.Fidelity.MaxInputVertexToBoundary / s.Scale);
        }

        // an inside-out input has the same solid, and a vertex in no triangle is no part of it
        [Fact]
        public void InsideOutInputAndUnusedVertex_ChangeNothing()
        {
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            box.ReverseOrientation();
            box.AppendVertex(new Vector3d(100, 100, 100));
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 0.5), box);
            Assert.Equal(-0.5, f.VolumeDrift);
            Assert.Equal(0.5, f.MaxInputVertexToBoundary);
        }

        // ---- MaxVolumeError: no plain Success for tets that do not follow the input (#2964) ----

        static DMesh3 Slab() => Box(new Vector3d(3000, 3000, 35));
        static MeshTetrahedralization Run(DMesh3 m, double limit, Action<MeshTetrahedralization> set = null)
        {
            // (the volume and the topology are what is tested here: no limit on the distance)
            var tm = new MeshTetrahedralization(m) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, MaxVolumeError = limit, RequireSameTopology = false, MaxWholeDistance = 0 }; set?.Invoke(tm);
            bool ok = tm.Compute(); Assert.Equal(tm.Status == MeshTetrahedralization.TetStatus.Success, ok);
            return tm;
        }
        static void AssertSameTets(TetMesh3 a, TetMesh3 b, double scale = 1)
        {
            Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); Assert.Equal(a.Vertices.ConvertAll(v => v * scale), b.Vertices);
        }

        [Fact]
        public void TheLimitIsOnByDefault() { var t = new MeshTetrahedralization(Slab()); Assert.Equal(0.05, t.MaxVolumeError); Assert.True(t.RequireSameTopology); Assert.Equal(0, t.MaxRelativeDistance); }

        [Fact]
        public void ThinSlab_AboveTheLimit_IsNoSuccess()
        {
            MeshTetrahedralization plain = Run(Slab(), 0), tm = Run(Slab(), 0.05, t => t.FidelityRetries = 0);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, plain.Status); Assert.True(double.IsNaN(plain.Fidelity.VolumeError)); Assert.Null(plain.Error);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status);
            Assert.InRange(tm.Fidelity.VolumeError, 0.40, 0.42); Assert.Equal(tm.Fidelity.VolumeDrift, tm.Fidelity.VolumeError);
            Assert.Contains("40.78 %", tm.Error); Assert.Contains("MaxVolumeError = 5 %", tm.Error);
            AssertSameTets(plain.Result, tm.Result); Assert.NotNull(tm.Targets); Assert.DoesNotContain("fidelity_retries", tm.Counts.Keys);
        }

        [Fact]
        public void BelowTheLimit_TheResultIsTheSameAsWithoutOne()
        {
            DMesh3 cube = Box(new Vector3d(1, 1, 1)); MeshTetrahedralization plain = Run(cube, 0), tm = Run(cube, 0.05);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); AssertSameTets(plain.Result, tm.Result); Assert.Equal(plain.Counts, tm.Counts);
            Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.03);
            foreach (double off in new[] { -1, double.NaN, double.PositiveInfinity }) Assert.True(double.IsNaN(Run(cube, off).Fidelity.VolumeError));
        }

        [Fact]
        public void AFinerTryRepairsThePlate_AndLeavesTheOptions()
        {
            DMesh3 plate = Box(new Vector3d(10, 10, 0.4)); MeshTetrahedralization tm = Run(plate, 0.05);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Null(TetMeshQuality.NotValidReason(tm.Result)); Assert.Null(tm.Error);
            Assert.Equal(1, tm.Counts["fidelity_retries"]); Assert.InRange(tm.Fidelity.VolumeError, 0, 0.05);
            Assert.Equal(40, tm.RelativeAlpha); Assert.Equal(600, tm.RelativeOffset); Assert.True(tm.UsedAlpha < plate.GetBounds().DiagonalLength / 99);
            AssertSameTets(new Func<TetMesh3>(() => { var f = new MeshTetrahedralization(plate) { RelativeAlpha = 100, RelativeOffset = 2400 }; f.Compute(); return f.Result; })(), tm.Result);
            // again on the same instance, and after a limit no try can reach: the best try, named as not following
            TetMesh3 first = tm.Result; tm.MaxVolumeError = 1e-4; tm.FidelityRetries = 1; Assert.False(tm.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); AssertSameTets(first, tm.Result); Assert.Equal(40, tm.RelativeAlpha);
            tm.MaxVolumeError = 0.05; Assert.True(tm.Compute()); Assert.Null(tm.Error); AssertSameTets(first, tm.Result);
        }

        [Fact]
        public void SimilaritiesGiveTheSameAnswer()
        {
            // two boxes side by side: the sampled error, not the signed volume
            DMesh3 m = Box(new Vector3d(4, 4, 0.1)), other = Box(new Vector3d(4, 4, 0.1)); MeshTransforms.Translate(other, new Vector3d(0, 0, 3)); MeshEditor.Append(m, other);
            MeshTetrahedralization first = Run(m, 0.05, t => t.FidelityRetries = 0); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, first.Status);
            Assert.InRange(first.Fidelity.VolumeError / first.Fidelity.VolumeDrift, 0.95, 1.05);
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization tm = Run(Invariance.Transformed(m, s), 0.05, t => t.FidelityRetries = 0);
                Assert.Equal(first.Status, tm.Status);
                if (s.IsExact) { AssertSameTets(first.Result, tm.Result, s.Scale); Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError); }
                else Assert.InRange(tm.Fidelity.VolumeError / tm.Fidelity.VolumeDrift, 0.9, 1.1);       // (another box, so another offset and drift)
            }
        }

        [Theory, InlineData("one box"), InlineData("overlapping"), InlineData("nested"), InlineData("open"), InlineData("inside out"), InlineData("nested inside out")]
        public void ExcessVolume_WhereTheSignedVolumeSaysNothing(string name)
        {
            // the tets of a box of 8 x 4 x 2.5 around a solid of 8 x 4 x 2: a quarter too much
            DMesh3 m = Box(new Vector3d(4, 2, 1));
            switch (name) {
                case "overlapping": m = Box(new Vector3d(3, 2, 1)); MeshTransforms.Translate(m, new Vector3d(-1, 0, 0)); { DMesh3 b = Box(new Vector3d(3, 2, 1)); MeshTransforms.Translate(b, new Vector3d(1, 0, 0)); MeshEditor.Append(m, b); } break;
                case "nested": case "nested inside out": MeshEditor.Append(m, Box(new Vector3d(3, 1, 0.5))); if (name != "nested") m.ReverseOrientation(); break;
                case "open": { DMesh3 fine = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(4, 2, 1)), EdgeVertices = 8 }.Generate().MakeDMesh(); fine.RemoveTriangle(5); m = fine; break; }
                case "inside out": m.ReverseOrientation(); break;
            }
            TetMesh3 tets = BoxTets(4, 2, 1.25); TetMeshFidelity f = TetMeshFidelity.Measure(tets, m); Assert.True(double.IsNaN(f.VolumeError));
            f.Judge(tets, m);
            Assert.InRange(f.VolumeError, 0.23, 0.27); Assert.InRange(f.ExcessVolume, 0.23, 0.27); Assert.InRange(f.MissingVolume, 0, 1e-3); if (name == "one box" || name == "inside out") Assert.Equal(Math.Abs(f.VolumeDrift), f.VolumeError); Assert.Equal(name != "one box" && name != "inside out", f.VolumeBySamples);
            if (name == "overlapping" || name.StartsWith("nested")) Assert.True(f.VolumeDrift < 0.1, "the signed volume was right: no case for this test");
        }

        [Fact]
        public void ASheetEnclosesNothing_AndIsReported()
        {
            var sheet = new DMesh3(); foreach (var (x, y) in new[] { (0, 0), (1, 0), (1, 1), (0, 1) }) sheet.AppendVertex(new Vector3d(x, y, 0)); sheet.AppendTriangle(0, 1, 2); sheet.AppendTriangle(0, 2, 3);
            MeshTetrahedralization tm = Run(sheet, 0.05, t => t.FidelityRetries = 0);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.True(tm.Fidelity.VolumeError > 1);
            // no finer try: it could not get closer
            MeshTetrahedralization again = Run(sheet, 0.05); Assert.DoesNotContain("fidelity_retries", again.Counts.Keys); AssertSameTets(tm.Result, again.Result);
            // two of them, both sides: closed, and still no volume to measure exactly; the number of the samples stays
            var other = new DMesh3(sheet); other.ReverseOrientation(); MeshEditor.Append(sheet, other); other = new DMesh3(sheet); MeshTransforms.Translate(other, 0, 0, 0.5); MeshEditor.Append(sheet, other);
            Assert.True(Run(sheet, 0.05, t => t.FidelityRetries = 0).Fidelity.VolumeError > 1);
        }

        [Fact]
        public void ATryThatIsNoBetter_IsDropped()
        {
            // two boxes 1e-5 apart stay joined at every try: the first one, with the fewest tets, is the result
            DMesh3 m = Box(new Vector3d(1, 1, 1)), b = Box(new Vector3d(1, 1, 1)); MeshTransforms.Translate(b, new Vector3d(2.00001, 0, 0)); MeshEditor.Append(m, b);
            MeshTetrahedralization one = Run(m, 0, t => { t.RequireSameTopology = true; t.FidelityRetries = 0; t.Improve = false; });
            MeshTetrahedralization tm = Run(m, 0, t => { t.RequireSameTopology = true; t.FidelityRetries = 1; t.Improve = false; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(1, tm.Counts["fidelity_retries"]); Assert.True(tm.UsedAlpha <= one.UsedAlpha); Assert.True(tm.Fidelity.VolumeError <= one.Fidelity.VolumeError);
        }

        [Fact]
        public void ATargetTetCountIsNotOverriddenByFinerTries()
        {
            MeshTetrahedralization tm = Run(Box(new Vector3d(1, 1, 1)), 1e-4, t => t.TargetTetCount = 2000);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.DoesNotContain("fidelity_retries", tm.Counts.Keys);
        }

        [Fact]
        public void CancelledInATry_IsCancelled()
        {
            DMesh3 plate = Box(new Vector3d(10, 10, 0.4)); int calls = 0; Run(plate, 0, t => t.CancelF = () => { ++calls; return false; });
            int n = 0; MeshTetrahedralization tm = Run(plate, 0.05, t => t.CancelF = () => ++n > calls + 5);
            // the first try stays (as with TargetTetCount)
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); AssertSameTets(Run(plate, 0).Result, tm.Result); Assert.True(tm.Fidelity.VolumeError > 0.05); Assert.Equal(1, tm.Counts["fidelity_retries"]); Assert.Equal(40, tm.RelativeAlpha); Assert.Equal(600, tm.RelativeOffset);
        }

        // a plate of 1 x 1 x 0.012: at the last wrap size the error is the offset's, so a third try with a finer offset follows it
        static MeshTetrahedralization ThinPlate(DMesh3 m, int retries) { return Run(m, 0.05, t => { t.RelativeAlpha = 4; t.RelativeOffset = 240; t.FidelityRetries = retries; t.Improve = false; }); }
        static DMesh3 Plate() { return Box(new Vector3d(0.5, 0.5, 0.006)); }

        [Fact]
        public void AFinerOffsetFollowsAThinPlate()
        {
            MeshTetrahedralization before = ThinPlate(Plate(), 2), tm = ThinPlate(Plate(), 3);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, before.Status); Assert.Equal(2, before.Counts["fidelity_retries"]); Assert.True(before.Fidelity.VolumeError > 0.1);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Equal(3, tm.Counts["fidelity_retries"]); Assert.Null(tm.Error); Assert.Null(TetMeshQuality.NotValidReason(tm.Result));
            // the size of the second try, and an offset that is as fine as needed and not finer: the error meets the aim of 90 % of the limit
            Assert.Equal(before.UsedAlpha, tm.UsedAlpha); Assert.InRange(before.UsedOffset / tm.UsedOffset, 2, 5); Assert.InRange(tm.Fidelity.VolumeError, 0.04, 0.0495);
            Assert.Equal(4, tm.RelativeAlpha); Assert.Equal(240, tm.RelativeOffset); Assert.Equal(3, new MeshTetrahedralization(Plate()).FidelityRetries);
            TetMesh3 first = tm.Result; Assert.True(tm.Compute()); AssertSameTets(first, tm.Result);
        }

        [Fact]
        public void AFinerOffsetNeedsTheSecondTry()
        {
            // the second try ends at the limit of points: the first is the best, and its offset says nothing about a size that did not finish
            var tm = new MeshTetrahedralization(Plate()) { RelativeAlpha = 4, RelativeOffset = 240, Improve = false, RequireSameTopology = false, MaxFinerPoints = 300 }; Assert.False(tm.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(2, tm.Counts["fidelity_retries"]); Assert.InRange(tm.Mesh.CachedBounds.DiagonalLength / tm.UsedAlpha, 9.9, 10.1);
        }

        [Fact]
        public void AFinerOffset_GivesTheSameAnswerForSimilarities()
        {
            MeshTetrahedralization first = null;
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization tm = ThinPlate(Invariance.Transformed(Plate(), s), 3); first = first ?? tm;
                Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
                if (s.IsExact) { AssertSameTets(first.Result, tm.Result, s.Scale); Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError); }
            }
        }

        // the numbers of the thin real models of #2964: only the first two get below 5 %
        [Theory, InlineData(0.1750, 0.1408, 13), InlineData(0.0637, 0.0370, 2), InlineData(0.1230, 0.0438, 0), InlineData(0.1230, 0.0618, 0), InlineData(0.5849, 0.1394, 0)]
        [InlineData(0.06, 0.06, 1.33), InlineData(0.06, 0.09, 2), InlineData(0.9, 0.899, 0), InlineData(0.8, 0.8, 17.8), InlineData(0.051, 0.0105, 0), InlineData(0.051, 0.0115, 2.1), InlineData(0.051, double.NaN, 0)]
        public void AFinerOffsetIsTriedOnlyWhereItHelps(double error, double byOffset, double finer)
        {
            double f = MeshTetrahedralization.FinerOffset(error, byOffset, 0.05);
            if (finer == 0) Assert.True(double.IsNaN(f), f.ToString()); else Assert.InRange(f, finer * 0.95, finer * 1.05);
        }

        [Fact]
        public void AFinerOffsetIsNotTried_ForAFilledGapOrHole()
        {
            // a plate with a hole of a tenth of alpha: the volume is right, the hole is filled at every size
            MeshTetrahedralization tm = Run(Drilled(0.004), 0.05, t => { t.RelativeAlpha = 8; t.RelativeOffset = 900; t.Improve = false; t.RequireSameTopology = true; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(2, tm.Counts["fidelity_retries"]);
            // also where the volume is just within the limit
            tm.MaxVolumeError = 1.05 * tm.Fidelity.VolumeError; Assert.False(tm.Compute()); Assert.Equal(2, tm.Counts["fidelity_retries"]);
            // the same hole in a thin plate, where the offset alone could be cured: the hole stays filled, so there is no third try either
            DMesh3 thin = Drilled(0.004); foreach (int v in thin.VertexIndices()) { Vector3d p = thin.GetVertex(v); thin.SetVertex(v, new Vector3d(p.x, p.y, 0.06 * p.z)); }
            tm = Run(thin, 0.05, t => { t.RelativeAlpha = 4; t.RelativeOffset = 240; t.Improve = false; t.RequireSameTopology = true; });
            Assert.Equal(2, tm.Counts["fidelity_retries"]); Assert.True(tm.Fidelity.VolumeError > 0.05); Assert.Equal(TetMeshFidelity.TopologyResult.Different, tm.Fidelity.Topology);
        }

        // a third try that is closer and still too far off takes the place of the second, as the tries before it do
        [Theory, InlineData(3, 1, 0.06, false), InlineData(3, 1, 0.05, true), InlineData(3, 0, 0.04, false), InlineData(2, 1, 0.04, false), InlineData(3, 1, double.NaN, false)]
        public void AFinerOffsetIsLeftOutForAnotherMissOnly(int ran, int misses, double error, bool leftOut)
        {
            Assert.Equal(leftOut, MeshTetrahedralization.MissesAnother(ran, misses, error, 0.05));
        }

        [Fact]
        public void AFinerOffsetThatAddsAFalseHandle_DoesNotReplaceTheSecondTry()
        {
            // a thin ball shell with an opening: the third try has the right volume and a handle the input has not (found by the review)
            DMesh3 ball(double r) { return new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 8 }.Generate().MakeDMesh(); }
            DMesh3 cut(DMesh3 a, DMesh3 b) { var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference); Assert.True(op.Compute()); return op.Result; }
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 1), new Vector3d(0.3, 0.3, 1)) }.Generate().MakeDMesh(), shell = cut(cut(ball(0.7), ball(0.7 - 0.0247)), box);
            MeshTetrahedralization tm = Run(shell, 0.14, t => { t.RelativeAlpha = 8; t.RelativeOffset = 170; t.Improve = false; t.RequireSameTopology = true; t.FidelityRetries = 3; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(3, tm.Counts["fidelity_retries"]);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, tm.Fidelity.Topology); Assert.True(tm.Fidelity.VolumeError > 0.14); Assert.Contains("volume", tm.Error);
            Assert.Equal(shell.CachedBounds.DiagonalLength / (170 * 25.0 / 3), tm.UsedOffset, 9);      // (the offset of the second try)
        }

        // asked by the exact check itself (the only cancel of the judging)
        static bool AskedByTheCheck() { string s = new System.Diagnostics.StackTrace().ToString(); return s.Contains("MeasureVolumesExactly") || s.Contains("Cancellable"); }

        // the exact check of a large input takes seconds: a cancel stops it, before it starts and while a boolean runs
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void CancelledDuringTheExactCheck_IsCancelled(int at)
        {
            DMesh3 m = CubeWithTurnedTriangles(); if (at > 1) for (int k = 0; k < 4; ++k) MeshRefine(m);
            int asked = 0; int thread = Environment.CurrentManagedThreadId; bool sameThread = true;
            void set(MeshTetrahedralization t) { t.RelativeAlpha = 20; t.FidelityRetries = 2; t.Improve = false; }
            MeshTetrahedralization tm = Run(m, 0.05, t => { set(t); t.CancelF = () => { sameThread &= Environment.CurrentManagedThreadId == thread; return t.Result != null && AskedByTheCheck() && ++asked >= at; }; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Equal(at, asked); Assert.True(sameThread);
            // the try stays, with the numbers of the samples, and no finer one starts
            AssertSameTets(Run(m, 0, set).Result, tm.Result); Assert.True(tm.Fidelity.VolumeBySamples); Assert.False(tm.Counts.ContainsKey("fidelity_retries"));
        }

        // both sides are joined, one is cut with the tets: three booleans, and each of them asks (a slow one more than once)
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void EveryBooleanOfTheExactVolumesAsks(int at)
        {
            int asked = 0; var f = new TetMeshFidelity(); Assert.False(f.MeasureVolumesExactly(BoxTets(1, 1, 1), Box(new Vector3d(1, 1, 2)), () => ++asked >= at));
            Assert.Equal(at, asked); Assert.True(double.IsNaN(f.VolumeError));
        }

        [Fact]
        public void ACancelledBoolean_StopsAtOnce()
        {
            DMesh3 a = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 60 }.Generate().MakeDMesh(), b = new DMesh3(a); MeshTransforms.Translate(b, 0.3, 0.2, 0.1);
            ExactMeshBoolean op() { return new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Intersection); }
            ExactMeshBoolean plain = op(), never = op(), stopped = op(), before = op(); Assert.True(plain.Compute());
            Assert.True(TetMeshFidelity.ComputeCancellable(never, () => false, out bool done)); Assert.True(done); Assert.Equal(plain.Result.Vertices(), never.Result.Vertices()); Assert.Equal(plain.Result.Triangles(), never.Result.Triangles());
            int asked = 0; Assert.False(TetMeshFidelity.ComputeCancellable(stopped, () => ++asked > 1, out done)); Assert.False(done); Assert.Equal(2, asked);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, stopped.Status); Assert.Null(stopped.Result);
            // cancelled before the start: it does not run at all
            Assert.False(TetMeshFidelity.ComputeCancellable(before, () => true, out done)); Assert.False(done); Assert.Null(before.Result); Assert.NotEqual(ExactMeshBoolean.BooleanStatus.Cancelled, before.Status);
            // an exception of the cancel function stops it too
            var thrown = op(); asked = 0; Assert.Throws<TimeoutException>(() => TetMeshFidelity.ComputeCancellable(thrown, () => ++asked > 1 ? throw new TimeoutException() : false, out _));
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, thrown.Status);
        }

        static void MeshRefine(DMesh3 m) { foreach (int e in new System.Collections.Generic.List<int>(m.EdgeIndices())) m.SplitEdge(e, out _); }

        [Fact]
        public void CancelledDuringTheExactCheckOfAFinerTry_KeepsTheBestTry()
        {
            // the first try is measured exactly and misses, the cancel comes in the check of the second
            DMesh3 m = CubeWithTurnedTriangles(); bool second = false; MeshTetrahedralization op = null;
            void set(MeshTetrahedralization t) { t.RelativeAlpha = 8; t.RelativeOffset = 40; t.Improve = false; op = t; }
            MeshTetrahedralization first = Run(m, 0, set);
            MeshTetrahedralization tm = Run(m, 0.05, t => { set(t); t.CancelF = () => { second |= op.RelativeAlpha > 8; return second && op.Result != null && AskedByTheCheck(); }; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); AssertSameTets(first.Result, tm.Result);
            Assert.Equal(1, tm.Counts["fidelity_retries"]); Assert.Equal(8, tm.RelativeAlpha); Assert.False(tm.Fidelity.VolumeBySamples); Assert.True(tm.Fidelity.VolumeError > 0.05);
        }

        [Fact]
        public void ACancelFunctionThatNeverCancels_ChangesNothing()
        {
            DMesh3 m = CubeWithTurnedTriangles();
            void set(MeshTetrahedralization t) { t.RelativeAlpha = 20; t.FidelityRetries = 0; t.Improve = false; }
            MeshTetrahedralization without = Run(m, 0.05, set), with = Run(m, 0.05, t => { set(t); t.CancelF = () => false; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, with.Status); AssertSameTets(without.Result, with.Result); Assert.Equal(without.Fidelity.VolumeError, with.Fidelity.VolumeError);
            // an exception of the cancel function reaches the caller
            Assert.Throws<TimeoutException>(() => Run(m, 0.05, t => { set(t); t.CancelF = () => t.Result != null && AskedByTheCheck() ? throw new TimeoutException() : false; }));
        }

        // a plate with a through hole, narrower than the default alpha, whose volume is small
        static DMesh3 Drilled(double hole, double shift = 0)
        {
            // ring around the square hole, both sides; the corners 0..3 outside, 4..7 hole, the same + 8 on top
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k) { foreach (double r in new[] { 1, hole }) foreach (var (x, y) in new[] { (-1, -1), (1, -1), (1, 1), (-1, 1) }) m.AppendVertex(new Vector3d(shift + r * x, r * y, 0.4 * k)); }
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(i, i + 4, j + 4); m.AppendTriangle(i, j + 4, j); m.AppendTriangle(i + 8, j + 12, i + 12); m.AppendTriangle(i + 8, j + 8, j + 12);
                m.AppendTriangle(i, j, j + 8); m.AppendTriangle(i, j + 8, i + 8); m.AppendTriangle(i + 4, j + 12, j + 4); m.AppendTriangle(i + 4, i + 12, j + 12);
            }
            Assert.True(m.IsClosed()); return m;
        }

        [Fact]
        public void AFilledHole_IsSeenByTheTopology_AndAFinerTryKeepsIt()
        {
            DMesh3 m = Drilled(0.03);
            // the volume does not see it: 0.1 % of the part
            Assert.True(Run(m, 0.1).Fidelity.Topology == TetMeshFidelity.TopologyResult.Different);
            MeshTetrahedralization no = Run(m, 0, t => { t.RequireSameTopology = true; t.FidelityRetries = 0; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, no.Status); Assert.Contains("a hole of the input is filled", no.Error); Assert.DoesNotContain("volume", no.Error);
            MeshTetrahedralization yes = Run(m, 0, t => t.RequireSameTopology = true);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, yes.Status); Assert.Equal(TetMeshFidelity.TopologyResult.Same, yes.Fidelity.Topology);
            Assert.Equal(1, MeshMeasurements.Genus(yes.Result.ToSurfaceMesh()).Genus);
        }

        [Fact]
        public void PartsJoinedByTheWrap_AreADifferentTopology()
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1)), b = Box(new Vector3d(1, 1, 1)); MeshTransforms.Translate(b, new Vector3d(2.005, 0, 0)); MeshEditor.Append(m, b);
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, Run(m, 0, t => { t.RequireSameTopology = true; t.FidelityRetries = 0; }).Fidelity.Topology);
        }

        [Fact]
        public void ADeepPocket_IsSeenByTheDistance()
        {
            // the wall of a blind hole: the drilled plate closed by a floor would do; here the through hole, whose edge in the middle of the depth has vertices
            DMesh3 m = Drilled(0.03); foreach (int e in new System.Collections.Generic.List<int>(m.EdgeIndices())) { Index2i v = m.GetEdgeV(e); if (v.b == v.a + 8 && v.a >= 4) m.SplitEdge(e, out DMesh3.EdgeSplitInfo _); }
            MeshTetrahedralization no = Run(m, 0, t => { t.MaxRelativeDistance = 0.02; t.FidelityRetries = 0; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, no.Status); Assert.Contains("of the diagonal apart (MaxRelativeDistance = 2 %)", no.Error);
            Assert.Equal(Math.Max(no.Fidelity.MaxBoundaryVertexToInput, no.Fidelity.MaxInputVertexToBoundary), no.Fidelity.SurfaceDistance);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, Run(m, 0, t => t.MaxRelativeDistance = 0.02).Status);
            // the same for the surface inside out: the outside is then on the other side of the normals
            var turned = new DMesh3(m); turned.ReverseOrientation();
            TetMeshFidelity f = TetMeshFidelity.Measure(no.Result, turned); f.Judge(no.Result, turned); Assert.Equal(no.Fidelity.SurfaceDistance, f.SurfaceDistance);
        }

        [Theory, InlineData("nested"), InlineData("overlapping"), InlineData("open"), InlineData("grown")]
        public void NoFalseAlarm_ForShellsInsideTheSolid(string name)
        {
            DMesh3 m = Box(new Vector3d(4, 2, 1));
            switch (name) {
                case "nested": MeshEditor.Append(m, Box(new Vector3d(3, 1, 0.5))); break;
                case "overlapping": m = Box(new Vector3d(3, 2, 1)); MeshTransforms.Translate(m, new Vector3d(-1, 0, 0)); { DMesh3 b = Box(new Vector3d(3, 2, 1)); MeshTransforms.Translate(b, new Vector3d(1, 0, 0)); MeshEditor.Append(m, b); } break;
                case "open": m.RemoveTriangle(0); break;
            }
            TetMesh3 tets = BoxTets(4, 2, 1.25); TetMeshFidelity f = TetMeshFidelity.Measure(tets, m); Assert.True(double.IsNaN(f.SurfaceDistance)); Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.Topology);
            f.Judge(tets, m);
            Assert.InRange(f.SurfaceDistance, 0.2499, 0.2501);          // (the vertices of the inner box are 0.75 from the boundary)
            Assert.Equal(name == "overlapping" || name == "open" ? TetMeshFidelity.TopologyResult.NotComparable : TetMeshFidelity.TopologyResult.Same, f.Topology);
        }

        [Theory]
        [InlineData(1, 2, 0.25), InlineData(3, 6, 2), InlineData(5, 6, 2)]                    // inside: not surface; partly and all outside: surface
        [InlineData(1, 1, 0.25), InlineData(6, 6, 2)]                                         // the same without area
        [InlineData(1, 2, 1.25, 0, true), InlineData(1, 1, 1.25, 0, true)]                    // in a hollow of the solid: surface
        [InlineData(1, 2, 0.501, 1.001), InlineData(1, 1, 0.501, 1.001)]                      // just above the top, farther from the (here lower) tets than the top itself
        public void ASheetFoldedOntoItself_CountsOnlyOutsideTheSolid(double from, double to, double expected, double z = 0, bool hollow = false)
        {
            // two triangles back to back: the normals at their vertices cancel out (Thingi10K 37731 has one inside)
            foreach (int exponent in new[] { 0, -40, 40 }) {
                double s = Math.Pow(2, exponent); DMesh3 m = Box(new Vector3d(4, 2, 1) * s); if (hollow) { DMesh3 h = Box(new Vector3d(3, 1, 0.5) * s); h.ReverseOrientation(); MeshEditor.Append(m, h); }
                int a = m.AppendVertex(new Vector3d(from, 0, z) * s), b = m.AppendVertex(new Vector3d(to, 0, z) * s), c = m.AppendVertex(new Vector3d(from, 0.5, z) * s);
                m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, b);
                TetMesh3 tets = BoxTets(4 * s, 2 * s, (z > 0 ? 0.5 : 1.25) * s); TetMeshFidelity f = TetMeshFidelity.Measure(tets, m); f.Judge(tets, m);
                Assert.InRange(f.SurfaceDistance / s, expected - 1e-9, expected + 0.1);
            }
        }

        [Theory, InlineData(0), InlineData(1), InlineData(2)]
        public void ASheetAtAThinSlit_IsSurface(int axis)
        {
            // only one direction leads out of the solid: across a slit thinner than the way looked. The slit's own vertices are near the sides, 0.1 from the tets' boundary
            Vector3d R(double x, double y, double z) => axis == 0 ? new Vector3d(z, x, y) : axis == 1 ? new Vector3d(y, z, x) : new Vector3d(x, y, z);
            DMesh3 m = Box(R(4, 2, 1)), slit = Box(R(3.9, 1.9, 0.001)); slit.ReverseOrientation(); MeshEditor.Append(m, slit);
            int a = m.AppendVertex(R(0, 0, 0.0015)), b = m.AppendVertex(R(1, 0, 0.0015)), c = m.AppendVertex(R(0, 0.5, 0.0015)); m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, b);
            Vector3d t = R(4, 2, 1.25); TetMesh3 tets = BoxTets(t.x, t.y, t.z); TetMeshFidelity f = TetMeshFidelity.Measure(tets, m); f.Judge(tets, m);
            Assert.InRange(f.SurfaceDistance, 1.24, 1.25);
        }

        [Fact]
        public void AHoleFilledAndAPartJoined_DoNotCancelOut()
        {
            // plate with a hole (Euler number 0) and a box (2), joined and filled: one shell with 2
            DMesh3 m = Drilled(0.03), b = Box(new Vector3d(0.5, 0.5, 0.2)); MeshTransforms.Translate(b, new Vector3d(1.505, 0, 0.2)); MeshEditor.Append(m, b);
            MeshTetrahedralization tm = Run(m, 0, t => { t.RequireSameTopology = true; t.FidelityRetries = 0; }); DMesh3 surface = tm.Result.ToSurfaceMesh();
            Assert.Equal(0, MeshMeasurements.Genus(surface).Genus); Assert.Single(MeshConnectedComponents.Separate(surface));
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, tm.Fidelity.Topology);
        }

        [Fact]
        public void PartsThatShareAVertex_AreNotCompared()
        {
            DMesh3 a = Box(new Vector3d(1, 1, 1)), m = new DMesh3(); var ids = new System.Collections.Generic.Dictionary<Vector3d, int>();
            int id(Vector3d p) { if (!ids.TryGetValue(p, out int i)) ids[p] = i = m.AppendVertex(p); return i; }
            foreach (Vector3d o in new[] { Vector3d.Zero, new Vector3d(2, 2, 2) }) foreach (int t in a.TriangleIndices()) { Index3i i = a.GetTriangle(t); m.AppendTriangle(id(a.GetVertex(i.a) + o), id(a.GetVertex(i.b) + o), id(a.GetVertex(i.c) + o)); }
            Assert.Equal(15, m.VertexCount); Assert.True(m.IsClosed());
            TetMesh3 tets = BoxTets(4, 4, 4); TetMeshFidelity f = TetMeshFidelity.Measure(tets, m); f.Judge(tets, m); Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.Topology);
        }

        [Fact]
        public void ACavityFilledOnRequest_IsNoVolumeError()
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1)), c = Box(new Vector3d(0.6, 0.6, 0.6)); c.ReverseOrientation(); MeshEditor.Append(m, c);
            MeshTetrahedralization tm = Run(m, 0.05, t => { t.FillEnclosedCavities = true; t.RequireSameTopology = true; t.MaxRelativeDistance = 0.02; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.DoesNotContain("fidelity_retries", tm.Counts.Keys);
            Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.03); Assert.Equal(TetMeshFidelity.TopologyResult.Same, tm.Fidelity.Topology);
        }

        // a box of 2 x 2 x 2, its end twisted through itself: closed, oriented, one part, and its signed volume counts the end as negative
        static DMesh3 Twisted()
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 12 }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); double u = (p.x - 0.4) / 0.6; if (u > 0) m.SetVertex(v, new Vector3d(p.x + 2 * u, p.y * (1 - 2 * u), p.z)); }
            return m;
        }

        [Fact]
        public void APartThatCrossesItself_IsMeasuredBySamples()
        {
            MeshTetrahedralization tm = Run(Twisted(), 0.05);
            Assert.True(tm.Fidelity.VolumeDrift > 0.5, "the signed volume was right: no case for this test"); Assert.True(tm.Mesh.IsClosed());
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.DoesNotContain("fidelity_retries", tm.Counts.Keys); Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.05);
        }

        [Fact]
        public void AWorseFinerTryIsNotKept()
        {
            // the first wrap closes the opening, the finer ones enter (the stop for that is off here) and leave a shell of the box
            DMesh3 m = OpenBox(0.4); void set(MeshTetrahedralization t) { t.RelativeAlpha = 8; t.RelativeOffset = 100; t.StopAtOpenings = false; t.Improve = false; }
            MeshTetrahedralization first = Run(m, 1e-3, t => { set(t); t.FidelityRetries = 0; }), tm = Run(m, 1e-3, set);
            Assert.InRange(first.Fidelity.MissingVolume, 0, 0.01); Assert.InRange(first.Fidelity.VolumeError, 0.01, 0.15);
            Assert.Equal(2, tm.Counts["fidelity_retries"]); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status);
            MeshTetrahedralization finer = Run(m, 0, t => { t.RelativeAlpha = 40; t.RelativeOffset = 100 * 25.0 / 3; t.Improve = false; }); finer.Fidelity.Judge(finer.Result, m);
            Assert.InRange(finer.Fidelity.MissingVolume, 0.8, 1); Assert.True(finer.Fidelity.VolumeError > 0.8);
            AssertSameTets(first.Result, tm.Result); Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError);
        }

        [Theory, InlineData(1, 0.5, 2, 0.1, true), InlineData(2, 0.1, 1, 0.5, false), InlineData(1, 0.1, 1, 0.2, true), InlineData(1, 0.2, 1, 0.1, false), InlineData(1, 0.1, 1, 0.1, false)]
        public void TheBestTryMissesTheFewestLimits_ThenHasTheSmallestError(int misses, double error, int bestMisses, double bestError, bool better)
        {
            Assert.Equal(better, MeshTetrahedralization.Better(misses, error, bestMisses, bestError));
        }

        [Fact]
        public void MissingVolume_CountsWhereOpenPartsOverlapOnce()
        {
            // x from -1 to 1 and from 0 to 2, together 12; the tets fill x from -1 to 0, so 8 of 12 are missing (12 of 16 if the overlap counts twice)
            DMesh3 m = OpenBox(0.3), b = OpenBox(0.3); MeshTransforms.Translate(b, new Vector3d(1, 0, 0)); MeshEditor.Append(m, b);
            TetMesh3 half = BoxTets(0.5, 1, 1); for (int i = 0; i < half.Vertices.Count; ++i) half.Vertices[i] -= new Vector3d(0.5, 0, 0);
            TetMeshFidelity f = TetMeshFidelity.Measure(half, m); f.Judge(half, m);
            Assert.InRange(f.MissingVolume, 0.65, 0.685); Assert.InRange(f.ExcessVolume, 0, 0.01); Assert.InRange(f.VolumeError, 0.65, 0.69);
        }

        // (review of PR 3390) a small open part next to a big closed one: a shell of it is less than a tenth of the volume
        static DMesh3 PlateAndOpenBox(double half)
        {
            DMesh3 m = Box(new Vector3d(3, 3, 0.12)), b = OpenBox(4 * half); MeshTransforms.Scale(b, 0.5); MeshTransforms.Translate(b, new Vector3d(0, 0, 2)); MeshEditor.Append(m, b); return m;
        }
        static double VolumeAbove(TetMesh3 m, double z)
        {
            double v = 0; foreach (Index4i t in m.Tets) { Vector3d a = m.Vertices[t.a]; if (a.z > z) v += Math.Abs((m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a))) / 6; }
            return v;
        }

        [Theory, InlineData(0.15), InlineData(0.2)]
        public void AnOpenPartIsNotLostInAFinerTry(double half)
        {
            DMesh3 m = PlateAndOpenBox(half); MeshTetrahedralization tm = Run(m, 0.05, t => t.Improve = false);
            Assert.Equal(1, tm.Counts["fidelity_retries"]); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Contains("opening", tm.Error);
            Assert.InRange(VolumeAbove(tm.Result, 1), 0.95, 1.15);
        }

        [Fact]
        public void AFinerTryThatLostAnOpenPart_IsJudgedByWhatIsMissing()
        {
            // the same without the stop: extra volume alone would be within the limit
            DMesh3 m = PlateAndOpenBox(0.2); MeshTetrahedralization finer = Run(m, 0, t => { t.RelativeAlpha = 100; t.RelativeOffset = 2400; t.Improve = false; }); finer.Fidelity.Judge(finer.Result, m);
            Assert.True(VolumeAbove(finer.Result, 1) < 0.2); Assert.True(finer.Fidelity.ExcessVolume < 0.05); Assert.InRange(finer.Fidelity.MissingVolume, 0.08, 0.1); Assert.InRange(finer.Fidelity.VolumeError, 0.08, 0.15);
        }

        [Fact]
        public void AnOpenPartMissingInTheFirstTry_IsNoSuccess()
        {
            // a cube of 4 and a cube of 2 without its lid, a tenth of the volume, which the first wrap enters already
            DMesh3 m = Box(new Vector3d(2, 2, 2)), b = OpenBox(2); MeshTransforms.Translate(b, new Vector3d(4, 0, 0)); MeshEditor.Append(m, b);
            MeshTetrahedralization tm = Run(m, 0.05, t => t.Improve = false);
            Assert.True(tm.Fidelity.ExcessVolume < 0.05); Assert.InRange(tm.Fidelity.MissingVolume, 0.07, 0.11); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Contains("opening", tm.Error);
        }

        // (second review) a square bar once around a circle that overlaps itself by one segment: the solid is seg / (seg + 1) of the signed volume
        static DMesh3 Bar(int seg)
        {
            var m = new DMesh3(); int n = seg + 1;
            for (int i = 0; i <= n; ++i) {
                double a = 2 * Math.PI * i / seg;
                foreach (var (r, z) in new[] { (0.7, -0.3), (1.3, -0.3), (1.3, 0.3), (0.7, 0.3) }) m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
            }
            for (int i = 0; i < n; ++i) for (int k = 0; k < 4; ++k) { int a = 4 * i + k, b = 4 * i + (k + 1) % 4; m.AppendTriangle(a, a + 4, b); m.AppendTriangle(b, a + 4, b + 4); }
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3); int e = 4 * n; m.AppendTriangle(e, e + 2, e + 1); m.AppendTriangle(e, e + 3, e + 2);
            return m;
        }

        [Theory, InlineData(50, 400), InlineData(50, 230), InlineData(36, 210)]
        public void APartThatCrossesItselfALittle_IsNotMeasuredByTheSignedVolume(int seg, double offset)
        {
            DMesh3 m = Bar(seg); double solid = Math.Abs(TetMeshFidelity.SignedVolume(m)) * seg / (seg + 1);
            MeshTetrahedralization t = Run(m, 0.05, x => { x.RelativeOffset = offset; x.FidelityRetries = 0; x.Improve = false; });
            double real = (Math.Abs(TetMeshFidelity.SignedVolume(t.Result.ToSurfaceMesh())) - solid) / solid;
            Assert.True(real > 0.055); Assert.InRange(t.Fidelity.VolumeError, real - 0.012, real + 0.012); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status);
        }

        // a cube with 32 triangles in the middle of one side turned over (3 % of the surface): near them the winding number of the samples is wrong
        static DMesh3 CubeWithTurnedTriangles()
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh(); int turned = 0;
            foreach (int t in new System.Collections.Generic.List<int>(m.TriangleIndices())) {
                Vector3d p = m.GetTriCentroid(t);
                if (p.z > 0.99 && Math.Abs(p.x) < 0.8 && Math.Abs(p.y) < 0.8) { m.ReverseTriOrientation(t); ++turned; }
            }
            Assert.Equal(32, turned); return m;
        }

        // two bars that cross: closed, but its volume comes from samples. The coarse wrap is 10.6 % off (exactly), the samples say 10.1 %
        static DMesh3 CrossedBars(double half = 0.52, bool open = false)
        {
            DMesh3 m = Box(new Vector3d(0.5, 0.15, 0.15)); MeshEditor.Append(m, Box(new Vector3d(0.15, half, 0.155)));
            if (open) m.RemoveTriangle(0);
            return m;
        }
        static MeshTetrahedralization RunCrossedBars(DMesh3 m, double limit, Action<MeshTetrahedralization> set = null) =>
            Run(m, limit, t => { t.RelativeAlpha = 15; t.RelativeOffset = 300; t.Improve = false; t.FidelityRetries = 0; set?.Invoke(t); });

        [Fact]
        public void SamplesJustBelowTheLimit_DoNotAcceptAWrongMesh()
        {
            DMesh3 m = CrossedBars(); const double limit = 0.1035;
            var samples = RunCrossedBars(m, 0.2);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, samples.Status);
            Assert.True(samples.Fidelity.VolumeBySamples); Assert.Equal(TetMeshFidelity.VolumeSamples, samples.Fidelity.SamplesTaken);          // far below the limit: no more work
            Assert.InRange(samples.Fidelity.VolumeError, 0.09, limit - 1e-3);

            var t = RunCrossedBars(m, limit);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status);
            Assert.False(t.Fidelity.VolumeBySamples);
            Assert.True(t.Fidelity.VolumeError > limit + 1e-3, $"{t.Fidelity.VolumeError}");
        }

        [Fact]
        public void SamplesNearTheLimit_ARightMeshStaysASuccess()
        {
            DMesh3 m = CrossedBars(); const double limit = 0.11;
            var t = RunCrossedBars(m, limit); var far = RunCrossedBars(m, 0.2);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            Assert.False(t.Fidelity.VolumeBySamples);
            Assert.InRange(t.Fidelity.VolumeError, 0.105, limit);
            Assert.Equal(far.Result.Vertices, t.Result.Vertices); Assert.Equal(far.Result.Tets, t.Result.Tets);
            t.Compute(); Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status); Assert.False(t.Fidelity.VolumeBySamples);       // reuse
        }

        [Fact]
        public void SamplesNearTheLimit_MoreOfThemDecideWithoutAnExactBoolean()
        {
            var t = RunCrossedBars(CrossedBars(), 0.12);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status); Assert.True(t.Fidelity.VolumeBySamples);
            Assert.InRange(t.Fidelity.SamplesTaken, 4 * TetMeshFidelity.VolumeSamples, 16 * TetMeshFidelity.VolumeSamples);
            Assert.InRange(t.Fidelity.VolumeError, 0.103, 0.108);       // (exactly 0.1056; the first 4,000 samples say 0.1013)
        }

        // above the limit no sample decides on a closed input (turned triangles mislead all of them): 0.1044 by the first samples, 0.0947 exactly
        [Fact]
        public void SamplesAboveTheLimit_AClosedInputIsMeasuredExactlyAtOnce()
        {
            var t = RunCrossedBars(CrossedBars(0.5), 0.1035);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status); Assert.False(t.Fidelity.VolumeBySamples); Assert.InRange(t.Fidelity.VolumeError, 0.094, 0.0955);
        }

        // an open input cannot be measured exactly: the best estimate decides, in both directions (the first 4,000 samples say 0.2098 and 0.2142, a million 0.2140 and 0.2109)
        [Theory]
        [InlineData(0.5, 0.212, false)]
        [InlineData(0.52, 0.2125, true)]
        public void SamplesNearTheLimit_OpenInput(double half, double limit, bool follows)
        {
            DMesh3 m = CrossedBars(half, open: true); double first = RunCrossedBars(m, 0.9).Fidelity.VolumeError;
            Assert.Equal(!follows, first <= limit);
            var t = RunCrossedBars(m, limit);
            Assert.Equal(follows ? MeshTetrahedralization.TetStatus.Success : MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status);
            Assert.True(t.Fidelity.VolumeBySamples); Assert.Equal(16 * TetMeshFidelity.VolumeSamples, t.Fidelity.SamplesTaken); Assert.Equal(follows, t.Fidelity.VolumeError <= limit);
        }

        // a turned box without one triangle, and tets that lack a share of it at one end
        static (TetMesh3 Tets, DMesh3 Input) OpenBoxWithoutAnEnd(double l, double w, double h, double gone, Quaterniond turn)
        {
            DMesh3 grid(Box3d b, int n)
            {
                DMesh3 g = new GridBox3Generator { Box = b, EdgeVertices = n }.Generate().MakeDMesh(); new MergeCoincidentEdges(g).Apply(); g = new DMesh3(g, true);
                foreach (int v in g.VertexIndices()) g.SetVertex(v, turn * g.GetVertex(v));
                return g;
            }
            DMesh3 input = grid(new Box3d(Vector3d.Zero, new Vector3d(l, w, h)), 25), kept = grid(new Box3d(new Vector3d(-l * gone, 0, 0), new Vector3d(l * (1 - gone), w * (1 - 1e-9), h * (1 - 1e-9))), 2);
            input.RemoveTriangle(3, true, false);
            return (Run(kept, 0, t => t.KeepInputSurface = true).Result, input);
        }

        // a turned box without one triangle, and tets that lack an end of it (4.5 %): the points of the first set lie in planes along the cut and say 5.7 to 5.9 %, and so do more points of the same kind
        [Theory]
        [InlineData(25, true)]
        [InlineData(324, true)]
        [InlineData(623, true)]
        [InlineData(2659, false)]           // (the first 4,000 mixed points inside are 1.2 points off, the first 100,000 in the box 0.8: all of them are needed)
        public void SamplesNearTheLimit_MissingVolumeOfATurnedOpenBox(int seed, bool alongThePlanes)
        {
            var r = new Random(seed); double l = 1 + r.NextDouble(), w = 0.3 + 0.5 * r.NextDouble(), h = 0.3 + 0.5 * r.NextDouble();
            double gone = 0.05 + (r.Next(2) == 0 ? 1 : -1) * (0.002 + 0.006 * r.NextDouble());
            var turn = new Quaterniond(new Vector3d(r.NextDouble(), r.NextDouble(), 1).Normalized, 360 * r.NextDouble());
            (TetMesh3 tets, DMesh3 input) = OpenBoxWithoutAnEnd(l, w, h, gone, turn);

            var shared = new TetInputStructures(); TetMeshFidelity f = TetMeshFidelity.Measure(tets, input, shared); f.Judge(tets, input, shared);
            if (alongThePlanes) Assert.InRange(f.VolumeError - gone, 0.01, 0.02);
            Assert.True(f.VolumeInDoubt(0.05));
            foreach (int times in new[] { 4, 16 }) {
                f.SampleVolume(tets, input, shared, times);
                Assert.InRange(f.VolumeError - gone, -TetMeshFidelity.SampleScatter(gone, f.SamplesTaken), TetMeshFidelity.SampleScatter(gone, f.SamplesTaken));
            }
            if (alongThePlanes) Assert.False(f.VolumeError > 0.05);
        }

        // a thin plate across its box: of 16,000 points for the missing volume 2,396 are inside, and they say 4.0 % where 4.7 % are missing. Only the points inside count for the scatter
        [Fact]
        public void SamplesNearTheLimit_ThinOpenPlate()
        {
            var r = new Random(2); double l = 1 + r.NextDouble(), w = 0.3 + 0.5 * r.NextDouble(), h = 0.004 + 0.02 * r.NextDouble();
            double gone = 0.05 + (r.Next(2) == 0 ? 1 : -1) * (0.002 + 0.012 * r.NextDouble());
            var turn = new Quaterniond(new Vector3d(r.NextDouble(), r.NextDouble(), 0.3).Normalized, 360 * r.NextDouble());
            (TetMesh3 tets, DMesh3 input) = OpenBoxWithoutAnEnd(l, w, h, gone, turn);

            var shared = new TetInputStructures(); TetMeshFidelity f = TetMeshFidelity.Measure(tets, input, shared); f.Judge(tets, input, shared);
            Assert.InRange(f.SamplesSeen, 500, 700); Assert.True(f.VolumeInDoubt(0.05));
            f.SampleVolume(tets, input, shared, 4);
            Assert.InRange(f.SamplesSeen, 2000, 3000); Assert.Equal(16000, f.SamplesTaken);
            Assert.True(Math.Abs(f.VolumeError - 0.05) > TetMeshFidelity.SampleScatter(f.VolumeError, f.SamplesTaken)); Assert.True(f.VolumeInDoubt(0.05));
            var copy = new TetMeshFidelity(); copy.TakeVolumes(f); Assert.Equal(f.SamplesSeen, copy.SamplesSeen);
            Assert.InRange(f.VolumeError - gone, -TetMeshFidelity.SampleScatter(gone, f.SamplesSeen), 0);
        }

        [Fact]
        public void Sample_OfTheLargerSetsHasIndependentCoordinates()
        {
            var seen = new System.Collections.Generic.HashSet<double>(); Vector3d sum = Vector3d.Zero; const int n = 10000;
            for (int i = 0; i < n; ++i) {
                Vector3d p = TetMeshFidelity.sample(i, 4); Assert.Equal(p, TetMeshFidelity.sample(i, 16)); sum += p;
                for (int k = 0; k < 3; ++k) { Assert.InRange(p[k], 0, 1 - 1e-16); Assert.True(seen.Add(p[k])); }
            }
            for (int k = 0; k < 3; ++k) Assert.InRange(sum[k] / n, 0.488, 0.512);        // (four standard errors)
        }

        [Fact]
        public void SamplesNearTheLimit_CancelBeforeMoreOfThem()
        {
            MeshTetrahedralization op = null;
            var t = RunCrossedBars(CrossedBars(), 0.12, x => { op = x; x.CancelF = () => op.Fidelity != null && !double.IsNaN(op.Fidelity.VolumeError); });
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, t.Status); Assert.Equal(TetMeshFidelity.VolumeSamples, t.Fidelity.SamplesTaken); Assert.NotNull(t.Result);
        }

        [Fact]
        public void SamplesNearTheLimit_InEveryFrame()
        {
            DMesh3 m = CrossedBars(); const double limit = 0.1035; double first = double.NaN;
            foreach (Similarity s in Similarity.All()) {
                var t = RunCrossedBars(Invariance.Transformed(m, s), limit); if (double.IsNaN(first)) first = t.Fidelity.VolumeError;
                Assert.False(t.Fidelity.VolumeBySamples, s.ToString()); Assert.InRange(t.Fidelity.VolumeError, 0.09, 0.12);
                Assert.Equal(t.Fidelity.VolumeError <= limit ? MeshTetrahedralization.TetStatus.Success : MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status);
                if (s.IsExact) { Assert.Equal(first, t.Fidelity.VolumeError); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status); }
            }
        }

        [Theory]
        [InlineData(0, 0)]
        [InlineData(0.05, 0.014849)]
        [InlineData(0.5, 0.067082)]
        [InlineData(3, 0.126491)]
        public void SampleScatter_IsFourStandardErrors(double share, double want)
        {
            Assert.Equal(want, TetMeshFidelity.SampleScatter(share, 4000), 6); Assert.InRange(TetMeshFidelity.SampleScatter(share, 64000) - want / 4, -1e-6, 1e-6);
        }

        [Fact]
        public void TurnedTriangles_DoNotRefuseARightMesh()
        {
            DMesh3 m = CubeWithTurnedTriangles(), whole = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh();
            void set(MeshTetrahedralization t) { t.RelativeAlpha = 20; t.FidelityRetries = 0; t.Improve = false; }
            MeshTetrahedralization right = Run(whole, 0.05, set), first = null;
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization tm = Run(Invariance.Transformed(m, s), 0.05, set); first = first ?? tm;
                Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.False(tm.Fidelity.VolumeBySamples);
                Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.025); if (s.IsExact) Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError);
            }
            Assert.InRange(first.Fidelity.VolumeError - right.Fidelity.VolumeError, -1e-9, 1e-9);
            TetMeshFidelity f = TetMeshFidelity.Measure(first.Result, m); f.Judge(first.Result, m); Assert.True(f.VolumeError > 0.1); Assert.True(f.VolumeBySamples);
        }

        // every triangle with its own vertices, as in an STL file: no edge is shared by id, but the surface is closed
        [Fact]
        public void TurnedTrianglesOfATriangleSoup_DoNotRefuseARightMesh()
        {
            DMesh3 m = CubeWithTurnedTriangles(), soup = new DMesh3(); Vector3d a = Vector3d.Zero, b = a, c = a;
            foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref a, ref b, ref c); soup.AppendTriangle(soup.AppendVertex(a), soup.AppendVertex(b), soup.AppendVertex(c)); }
            Assert.False(soup.IsClosed());
            MeshTetrahedralization tm = Run(soup, 0.05, t => { t.RelativeAlpha = 20; t.FidelityRetries = 0; t.Improve = false; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.False(tm.Fidelity.VolumeBySamples); Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.025);
        }

        // the exact measure takes the input without its filled cavities too: with them the error would be 10 %
        [Fact]
        public void TurnedTrianglesAndAFilledCavity_DoNotRefuseARightMesh()
        {
            DMesh3 m = CubeWithTurnedTriangles(), c = Box(new Vector3d(0.45, 0.45, 0.45)); c.ReverseOrientation(); MeshEditor.Append(m, c);
            MeshTetrahedralization tm = Run(m, 0.05, t => { t.RelativeAlpha = 20; t.FidelityRetries = 0; t.Improve = false; t.FillEnclosedCavities = true; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.False(tm.Fidelity.VolumeBySamples); Assert.InRange(tm.Fidelity.VolumeError, 0.01, 0.025);
        }

        // two cubes 4.9 % too large: the samples say more than 5 %
        [Theory, InlineData(327), InlineData(329)]
        public void TheScatterOfTheSamples_DoesNotRefuseARightMesh(double offset)
        {
            DMesh3 m = Box(Vector3d.One), other = Box(Vector3d.One); MeshTransforms.Translate(other, 3, 0, 0); MeshEditor.Append(m, other);
            MeshTetrahedralization tm = Run(m, 0.05, t => { t.RelativeAlpha = 20; t.RelativeOffset = offset; t.FidelityRetries = 0; t.Improve = false; });
            TetMeshFidelity f = TetMeshFidelity.Measure(tm.Result, m); f.Judge(tm.Result, m); Assert.True(f.VolumeError > 0.05); Assert.True(f.VolumeBySamples);
            Assert.InRange(tm.Fidelity.VolumeError, 0.045, 0.05); Assert.InRange(tm.Fidelity.VolumeError - Math.Abs(f.VolumeDrift), -1e-9, 1e-9);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
        }

        // an open input has no volume of its own: the samples decide, as before
        [Fact]
        public void AnOpenInput_IsNotMeasuredExactly()
        {
            DMesh3 m = OpenBox(0.5); TetMesh3 cube = BoxTets(2, 2, 2); var f = new TetMeshFidelity(); f.MeasureVolumesExactly(cube, m); Assert.True(double.IsNaN(f.VolumeError));
            // a closed cube with an open one beside it
            DMesh3 both = Box(Vector3d.One); MeshTransforms.Translate(m, 4, 0, 0); MeshEditor.Append(both, m);
            f = new TetMeshFidelity(); f.MeasureVolumesExactly(BoxTets(1, 1, 1), both); Assert.True(double.IsNaN(f.VolumeError));
        }

        // (second review) a closed cube of 2 and many open boxes of 0.5 far apart; the tets are the cube alone, so all the boxes are missing
        [Theory, InlineData(12, 50, false), InlineData(17, 50, false), InlineData(25, 50, false), InlineData(17, 2000, false), InlineData(1100, 3, true)]
        public void ManyOpenPartsFarApart_AreMeasuredOneByOne(int count, double spacing, bool cannotTell)
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1)), box = OpenBox(0.6); MeshTransforms.Scale(box, 0.25);
            if (count > 100) { box = Box(new Vector3d(0.25, 0.25, 0.25)); box.RemoveTriangle(3); }
            for (int i = 1; i <= count; ++i) { var b = new DMesh3(box); MeshTransforms.Translate(b, new Vector3d(spacing * (i % 5), spacing * (i / 5), 3)); MeshEditor.Append(m, b); }
            TetMesh3 cube = BoxTets(1, 1, 1); TetMeshFidelity f = TetMeshFidelity.Measure(cube, m); f.Judge(cube, m);
            if (cannotTell) { Assert.True(double.IsNaN(f.MissingVolume)); Assert.True(double.IsNaN(f.VolumeError)); return; }
            double real = count * 0.125 / (8 + count * 0.125); Assert.InRange(f.MissingVolume, 0.93 * real, 1.02 * real);
        }

        [Fact]
        public void ALargeOpenPartAmongManyTinyOnes_IsMeasured()
        {
            // more open parts than are sampled: the largest come first, the tiny ones left over have next to no volume
            DMesh3 m = Box(new Vector3d(1, 1, 1)), tiny = Box(new Vector3d(0.01, 0.01, 0.01)), open = OpenBox(0.3); tiny.RemoveTriangle(3);
            for (int i = 0; i < 1050; ++i) { var b = new DMesh3(tiny); MeshTransforms.Translate(b, new Vector3d(0.1 * (i % 40), 0.1 * (i / 40), 5)); MeshEditor.Append(m, b); }
            MeshTransforms.Translate(open, new Vector3d(6, 0, 0)); MeshEditor.Append(m, open);
            TetMesh3 cube = BoxTets(1, 1, 1); TetMeshFidelity f = TetMeshFidelity.Measure(cube, m); f.Judge(cube, m);
            Assert.InRange(f.MissingVolume, 0.48, 0.51);
        }

        [Fact]
        public void AnOpenPartThatFillsNearlyNothingOfItsBox_CannotBeMeasured_AndIsNoSuccess()
        {
            // a bar of 0.02 along the diagonal of a box of 100: about 1 of 200,000 points of the box would be in it
            DMesh3 m = Box(new Vector3d(0.01, 0.01, 86)); m.RemoveTriangle(3); MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, new Vector3d(1, 1, 1).Normalized));
            MeshTetrahedralization tm = Run(m, 0.05, t => { t.RelativeAlpha = 1000; t.RelativeOffset = 60000; t.FidelityRetries = 0; t.Improve = false; });
            Assert.True(double.IsNaN(tm.Fidelity.VolumeError)); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Contains("cannot be measured", tm.Error);
        }

        [Fact]
        public void AFinerTryKeepsTheSmallestSizeInside()
        {
            // TargetEdgeLength below the clamp of the first try: with the clamp of the finer alpha the tets inside would be up to 125 times as many
            DMesh3 m = Box(new Vector3d(1, 0.3, 0.1)); void set(MeshTetrahedralization t) { t.RelativeAlpha = 10; t.RelativeOffset = 100; t.TargetEdgeLength = 0.01; t.Improve = false; }
            MeshTetrahedralization first = Run(m, 0, set), tm = Run(m, 0.05, set); Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
            Assert.True(tm.Counts["fidelity_retries"] > 0); Assert.True(tm.Result.Tets.Count < 6 * first.Result.Tets.Count, tm.Result.Tets.Count + " " + first.Result.Tets.Count);
            // and only the finer tries: the next Compute() starts afresh
            tm.RelativeAlpha = 20; tm.MaxVolumeError = 0; tm.Compute(); AssertSameTets(Run(m, 0, t => { set(t); t.RelativeAlpha = 20; }).Result, tm.Result);
        }

        [Fact]
        public void TooManyPointsInAFinerTry_LeaveTheFirst()
        {
            MeshTetrahedralization tm = Run(Slab(), 0.05, t => { t.MaxFinerPoints = 1; t.Improve = false; }), first = Run(Slab(), 0, t => t.Improve = false);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(2, tm.Counts["fidelity_retries"]); AssertSameTets(first.Result, tm.Result);
        }

        [Fact]
        public void TheSecondFinerTryHasAFifthOfTheAlpha()
        {
            DMesh3 m = Slab(); MeshTetrahedralization tm = Run(m, 0.055, t => t.Improve = false);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Equal(2, tm.Counts["fidelity_retries"]);
            Assert.InRange(m.CachedBounds.DiagonalLength / tm.UsedAlpha, 199, 201);
        }

        [Theory, InlineData(0.05, 0.94, true), InlineData(0.05, 0.96, false), InlineData(0.2, 0.79, true), InlineData(0.2, 0.81, false), InlineData(0, 0.94, true), InlineData(0, 0.96, false)]
        public void AFinerWrapThatLostMoreThanTheLimitIsStopped(double limit, double share, bool stopped)
        {
            var tm = new MeshTetrahedralization(Slab()) { MaxVolumeError = limit }; DMesh3 wrap = Box(new Vector3d(1, 1, share));
            Assert.Equal(stopped, tm.StopFinerTry(wrap, 8) != null); Assert.Null(tm.StopFinerTry(wrap, double.NaN));       // (NaN: a closed input)
            tm.StopAtOpenings = false; Assert.Null(tm.StopFinerTry(wrap, 8)); tm.MaxFinerWrapTriangles = 11; Assert.Contains("12 triangles", tm.StopFinerTry(wrap, 8));
        }

        [Fact]
        public void TheLimitOfTrianglesIsForTheFirstRunOfATry()
        {
            // a try with a local alpha that misses the angles runs a second time with a smoother field and more triangles; stopped there, it would lose its first run
            DMesh3 m = TetMeshLocalAlphaTests.Comb();
            void set(MeshTetrahedralization t) { t.RelativeAlpha = 5; t.RelativeOffset = 150; t.MaxSurfaceDeviation = m.CachedBounds.DiagonalLength / 100; t.SliverDihedralDegrees = 20; t.ImprovePasses = 1; t.RescuePasses = 0; }
            MeshTetrahedralization free = Run(m, 0.1, set), once = Run(m, 0.1, t => { set(t); t.Improve = false; });
            Assert.Equal(1, free.Counts["local_alpha_retry_kept"]); Assert.Equal(1, free.Counts["fidelity_retries"]); int first = once.Wrap.Result.TriangleCount; Assert.True(free.Wrap.Result.TriangleCount > first);
            MeshTetrahedralization tm = Run(m, 0.1, t => { set(t); t.MaxFinerWrapTriangles = first; }), less = Run(m, 0.1, t => { set(t); t.MaxFinerWrapTriangles = first - 1; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); AssertSameTets(free.Result, tm.Result); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, less.Status);
        }

        [Fact]
        public void PointLimitReached_StaysThatWithinTheLimits()
        {
            MeshTetrahedralization tm = Run(Box(new Vector3d(1, 1, 1)), 0.05, t => { t.MaxSteinerPoints = 50; t.RequireSameTopology = true; });
            Assert.Equal(MeshTetrahedralization.TetStatus.PointLimitReached, tm.Status); Assert.True(tm.Fidelity.VolumeError < 0.05); Assert.Equal(TetMeshFidelity.TopologyResult.Same, tm.Fidelity.Topology);
        }

        // a box of 2 x 2 x 2 with a square opening in its top (an open surface)
        static DMesh3 OpenBox(double opening)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 16 }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply();
            foreach (int t in System.Linq.Enumerable.ToList(m.TriangleIndices())) { Vector3d c = m.GetTriCentroid(t); if (c.z > 0.999 && Math.Abs(c.x) < opening / 2 && Math.Abs(c.y) < opening / 2) m.RemoveTriangle(t); }
            return m;
        }

        [Fact]
        public void AWrapThatGoesThroughAnOpening_IsNotMeshed()
        {
            // the default wrap already enters: the finer one is a thin shell, which took more than 25 s to mesh and was further off (60 % to 74 %) from the defaults
            DMesh3 m = OpenBox(2); MeshTetrahedralization tm = Run(m, 0.05, t => { t.RelativeAlpha = 20; t.RelativeOffset = 300; }), first = Run(m, 0.05, t => { t.RelativeAlpha = 20; t.RelativeOffset = 300; t.FidelityRetries = 0; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Equal(1, tm.Counts["fidelity_retries"]);
            Assert.Contains("opening", tm.Error); Assert.DoesNotContain("opening", first.Error); Assert.Equal(MeshAlphaWrap.WrapStatus.Success, tm.WrapStatus);
            Assert.Equal(first.Result.Tets.Count, tm.Result.Tets.Count); Assert.InRange(tm.Fidelity.VolumeError, 0.9, 1);
            // a run after it is not stopped by the rule of the run before
            tm.Mesh = Box(new Vector3d(0.1, 0.1, 0.1)); tm.MaxVolumeError = 0; tm.RelativeAlpha = 20; Assert.True(tm.Compute(), tm.Error);
        }

        [Fact]
        public void AnInputOfTwoParts_IsRepairedByAFinerTry()
        {
            // (the volume is sampled here, so the rule for openings has a volume to compare with)
            DMesh3 m = Box(new Vector3d(1, 1, 0.025)), b = Box(new Vector3d(1, 1, 0.025)); MeshTransforms.Translate(b, new Vector3d(0, 0, 1)); MeshEditor.Append(m, b);
            MeshTetrahedralization tm = Run(m, 0.05, t => t.Improve = false); Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
            Assert.True(tm.Counts["fidelity_retries"] > 0); Assert.InRange(tm.Fidelity.ExcessVolume, 0, 0.05); Assert.True(tm.Fidelity.VolumeBySamples);
            // several parts: always the samples, the signed volumes of the parts can cancel
            Assert.Equal(tm.Fidelity.ExcessVolume * (1 - tm.Fidelity.MissingVolume) + tm.Fidelity.MissingVolume, tm.Fidelity.VolumeError);
            // the finer wrap has less than 0.9 of the first volume and is right: the rule compares with the part inside the input
            MeshTetrahedralization first = Run(m, 0); double volume(MeshTetrahedralization t) { return Math.Abs(TetMeshFidelity.SignedVolume(t.Result.ToSurfaceMesh())); }
            Assert.True(volume(tm) < 0.88 * volume(first), volume(tm) + " " + volume(first));
        }

        [Fact]
        public void AWrapThatClosesASmallOpening_IsWithinTheLimit()
        {
            // the default wrap closes a small opening, and that is within the limit
            MeshTetrahedralization small = Run(OpenBox(0.18), 0.05); Assert.Equal(MeshTetrahedralization.TetStatus.Success, small.Status); Assert.DoesNotContain("fidelity_retries", small.Counts.Keys);
        }

        [Fact]
        public void AFinerWrapWithTooManyTriangles_IsNotMeshed()
        {
            MeshTetrahedralization tm = Run(Slab(), 0.05, t => t.MaxFinerWrapTriangles = 5000);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.Contains("triangles", tm.Error); Assert.NotNull(tm.Result);
            Assert.InRange(tm.Fidelity.VolumeError, 0.40, 0.42);
        }

        [Fact]
        public void PointsWithoutTriangles_HaveNoLimit()
        {
            var m = new DMesh3(); foreach (Vector3d v in Box(new Vector3d(1, 1, 1)).Vertices()) m.AppendVertex(v);
            MeshTetrahedralization off = Run(m, 0), on = Run(m, 0.05);
            Assert.Equal(off.Status, on.Status); Assert.Equal(off.Error, on.Error); Assert.DoesNotContain("fidelity_retries", on.Counts.Keys);
        }
    }
}
