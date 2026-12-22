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
            var tm = new MeshTetrahedralization(m) { MaxVolumeError = limit, RequireSameTopology = false }; set?.Invoke(tm);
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
            Assert.InRange(f.VolumeError, 0.23, 0.27); Assert.Equal(name == "one box" || name == "inside out", double.IsNaN(f.ExcessVolume));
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
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Null(tm.Result); Assert.Null(tm.Fidelity); Assert.Equal(40, tm.RelativeAlpha); Assert.Equal(600, tm.RelativeOffset);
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

        [Fact]
        public void AWorseFinerTryIsNotKept()
        {
            // a square bar that runs 1.4 times around a circle: it covers itself, so its signed volume is above its solid and every finer wrap is further below it
            var m = new DMesh3(); int n = 28;
            for (int i = 0; i <= n; ++i) {
                double a = 1.4 * 2 * Math.PI * i / n;
                foreach (var (r, z) in new[] { (0.7, -0.3), (1.3, -0.3), (1.3, 0.3), (0.7, 0.3) }) m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
            }
            for (int i = 0; i < n; ++i) for (int k = 0; k < 4; ++k) { int a = 4 * i + k, b = 4 * i + (k + 1) % 4; m.AppendTriangle(a, a + 4, b); m.AppendTriangle(b, a + 4, b + 4); }
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3); int e = 4 * n; m.AppendTriangle(e, e + 2, e + 1); m.AppendTriangle(e, e + 3, e + 2);
            Assert.True(m.IsClosed());
            MeshTetrahedralization first = Run(m, 0.05, t => t.FidelityRetries = 0), tm = Run(m, 0.05);
            Assert.Equal(2, tm.Counts["fidelity_retries"]); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status);
            MeshTetrahedralization finer = Run(m, 0, t => { t.RelativeAlpha = 100; t.RelativeOffset = 2400; });
            Assert.True(Math.Abs(finer.Fidelity.VolumeDrift) > 1.05 * first.Fidelity.VolumeError, finer.Fidelity.VolumeDrift + " " + first.Fidelity.VolumeError);
            Assert.Equal(first.Result.Tets.Count, tm.Result.Tets.Count); Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError);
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
            Assert.Equal(first.Result.Tets.Count, tm.Result.Tets.Count); Assert.InRange(tm.Fidelity.VolumeError, 0.4, 0.5);
            // a run after it is not stopped by the rule of the run before
            tm.Mesh = Box(new Vector3d(0.1, 0.1, 0.1)); tm.MaxVolumeError = 0; tm.RelativeAlpha = 20; Assert.True(tm.Compute(), tm.Error);
        }

        [Fact]
        public void AnInputOfTwoParts_IsRepairedByAFinerTry()
        {
            // (the volume is sampled here, so the rule for openings has a volume to compare with)
            DMesh3 m = Box(new Vector3d(1, 1, 0.025)), b = Box(new Vector3d(1, 1, 0.025)); MeshTransforms.Translate(b, new Vector3d(0, 0, 1)); MeshEditor.Append(m, b);
            MeshTetrahedralization tm = Run(m, 0.05); Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
            Assert.True(tm.Counts["fidelity_retries"] > 0); Assert.InRange(tm.Fidelity.ExcessVolume, 0, 0.05);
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
