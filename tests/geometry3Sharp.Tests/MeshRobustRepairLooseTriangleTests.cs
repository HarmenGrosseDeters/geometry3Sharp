using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3824: loose triangles beside a clean solid were wrapped into closed bodies of their own, reported as clean, because the clean solid is set aside (PassThroughCleanParts) and the rest repaired alone
    /// </summary>
    public class MeshRobustRepairLooseTriangleTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 6) => new GridBox3Generator { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();

        static DMesh3 With(DMesh3 m, params Vector3d[] corners)
        {
            m = new DMesh3(m);
            for (int i = 0; i < corners.Length; i += 3)
                m.AppendTriangle(m.AppendVertex(corners[i]), m.AppendVertex(corners[i + 1]), m.AppendVertex(corners[i + 2]));
            return m;
        }

        // n triangles along x, 3 apart, with the given length and height
        static DMesh3 WithTriangles(double length, double height, int n = 1) =>
            With(Box(Vector3d.Zero, 5), Enumerable.Range(0, n).SelectMany(i => new[] { new Vector3d(9 + 3 * i, 0, 0), new Vector3d(9 + 3 * i + length, 0, 0), new Vector3d(9 + 3 * i + length / 2, height, 0) }).ToArray());

        static int Bodies(DMesh3 m) => MeshConnectedComponents.Separate(m).Length;

        // the triangles by the bits of their corners, whatever the order in the storage
        static string Triangles(DMesh3 m) => string.Join("\n", m.TriangleIndices().Select(t => {
            Index3i v = m.GetTriangle(t);
            string[] p = v.array.Select(i => { Vector3d q = m.GetVertex(i); return q.x.ToString("R") + " " + q.y.ToString("R") + " " + q.z.ToString("R"); }).ToArray();
            int first = Array.IndexOf(p, p.OrderBy(x => x, StringComparer.Ordinal).First());
            return p[first] + "; " + p[(first + 1) % 3] + "; " + p[(first + 2) % 3];
        }).OrderBy(x => x, StringComparer.Ordinal));

        // the box alone, its triangles bit for bit
        static MeshRobustRepair AssertTheBoxAlone(MeshRobustRepair r, DMesh3 box)
        {
            int left = r.Mesh.TriangleCount - box.TriangleCount;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(Triangles(box), Triangles(r.Mesh));
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.False(r.UsedAlphaWrap || r.UsedSolidify || r.UsedExactResolve);
            Assert.Equal(box.TriangleCount, r.PassedThroughTriangles);
            Assert.Equal("", r.FallbackReason);
            Assert.Equal(left, r.LooseTrianglesLeftOut);
            return r;
        }

        [Theory]
        [InlineData(2, 0, 1)] [InlineData(0.02, 0, 1)] [InlineData(8, 0, 1)] [InlineData(2, 1, 1)] [InlineData(8, 4, 1)] [InlineData(1, 0.4, 5)]
        public void LooseTriangles_BecomeNoBody(double length, double height, int n)
        {
            DMesh3 m = WithTriangles(length, height, n), box = Box(Vector3d.Zero, 5);
            MeshRobustRepair r = AssertTheBoxAlone(new MeshRobustRepair(new DMesh3(m)), box);
            // (16 of 616 and 5 of 0.2 on 600: more than the share that is marked; 1 of 601, but as a single piece a tenth of the diagonal long)
            Assert.Equal(length >= 1 && height > 0 ? MeshRobustRepair.Losses.OpenSurface : MeshRobustRepair.Losses.None, r.ResultLosses);
            var whole = new MeshRobustRepair(new DMesh3(m)) { PassThroughCleanParts = false };
            Assert.True(whole.Apply(), whole.ResultReason);
            Assert.Equal(1, Bodies(whole.Mesh));
            Assert.Equal(whole.ResultPath, r.ResultPath);
            Assert.Equal(whole.ResultLosses, r.ResultLosses);
            Assert.Equal(1000, ResultChecks.Volume(whole.Mesh), 6);
        }

        public static TheoryData<string> Frames() { var d = new TheoryData<string>(); foreach (Similarity s in Similarity.All()) d.Add(s.Name); return d; }

        [Theory, MemberData(nameof(Frames))]
        public void InEveryFrame_AndTwice(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Invariance.Transformed(WithTriangles(2, 1, 2), s), box = Invariance.Transformed(Box(Vector3d.Zero, 5), s);
            MeshRobustRepair r = AssertTheBoxAlone(new MeshRobustRepair(new DMesh3(m)), box);
            r.Mesh = new DMesh3(m);
            AssertTheBoxAlone(r, box);
            // the same instance on another input: nothing of it stays
            r.Mesh = Invariance.Transformed(Box(new Vector3d(1, 2, 3), 1), s);
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.PassThrough, r.ResultPath);
        }

        // a body stored as separate triangles with cracks is no loose triangles: it stays a body, and so does an open box beside a loose triangle
        // also where every other triangle faces the wrong way (in its winding number they cancel)
        [Theory]
        [InlineData(0.98, false)] [InlineData(0.99, true)]
        public void ABodyOfSeparateTriangles_IsKept(double size, bool turned)
        {
            DMesh3 cube = Box(new Vector3d(20, 0, 0), 3, 2), m = Box(Vector3d.Zero, 5);
            foreach (int t in cube.TriangleIndices()) {
                Vector3d c = cube.GetTriCentroid(t);
                Index3i tv = cube.GetTriangle(t);
                m.AppendTriangle(m.AppendVertex(c + size * (cube.GetVertex(tv.a) - c)), m.AppendVertex(c + size * (cube.GetVertex(turned && t % 2 == 1 ? tv.c : tv.b) - c)), m.AppendVertex(c + size * (cube.GetVertex(turned && t % 2 == 1 ? tv.b : tv.c) - c)));
            }
            var r = new MeshRobustRepair(m) { SolidifyResolution = 48 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(2, Bodies(r.Mesh));
            Assert.InRange(ResultChecks.Volume(r.Mesh), 1000 + 0.9 * 216, 1000 + 1.1 * 216);
        }

        [Fact]
        public void AnOpenBoxBesideThem_IsStillRepaired()
        {
            DMesh3 open = Box(new Vector3d(0, 20, 0), 3, 3);
            open.RemoveTriangle(0);
            DMesh3 m = WithTriangles(2, 1);
            MeshEditor.Append(m, open);
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(2, Bodies(r.Mesh));
            Assert.Equal(1216, ResultChecks.Volume(r.Mesh), 6);
        }

        // four and more triangles that meet in a point are a part for the check of lost parts, which would refuse the box without them: they stay as before.
        // In two groups they are judged one by one, in one group they are all there is
        [Theory]
        [InlineData(1, 4)] [InlineData(2, 6)]
        public void TrianglesAroundAPoint_AreNotRefused(int stars, int n)
        {
            DMesh3 m = Box(Vector3d.Zero, 5);
            for (int s = 0; s < stars; ++s) {
                var c = new Vector3d(9 + 4 * s, 0, 0);
                int hub = m.AppendVertex(c);
                for (int i = 0; i < n; ++i)
                    m.AppendTriangle(hub, m.AppendVertex(c + new Vector3d(Math.Cos(i), Math.Sin(i), 0)), m.AppendVertex(c + new Vector3d(Math.Cos(i + 0.5), Math.Sin(i + 0.5), 0)));
            }
            var r = new MeshRobustRepair(m) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(1 + stars, Bodies(r.Mesh));
            Assert.Equal(0, r.LooseTrianglesLeftOut);
        }

        // a loose triangle stored twice, the same or turned, is no body either
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ATriangleStoredTwice_BecomesNoBody(bool turned)
        {
            Vector3d a = new Vector3d(9, 0, 0), b = new Vector3d(11, 0, 0), c = new Vector3d(10, 1, 0);
            DMesh3 box = Box(Vector3d.Zero, 5);
            AssertTheBoxAlone(new MeshRobustRepair(With(box, a, b, c, a, turned ? c : b, turned ? b : c)), box);
        }

        // nothing of a run stays in the instance: the next inputs are repaired as by a new one
        [Fact]
        public void TheNextInput_IsRepairedAsByANewInstance()
        {
            DMesh3 open = Box(new Vector3d(0, 20, 0), 3, 3);
            open.RemoveTriangle(0);
            MeshEditor.Append(open, Box(Vector3d.Zero, 5));
            DMesh3 alone = With(new DMesh3(), new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 1, 0));
            var r = new MeshRobustRepair(null) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            foreach (DMesh3 next in new[] { open, alone }) {
                r.Mesh = WithTriangles(2, 1);
                AssertTheBoxAlone(r, Box(Vector3d.Zero, 5));
                r.Mesh = new DMesh3(next);
                var fresh = new MeshRobustRepair(new DMesh3(next)) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
                Assert.True(fresh.Apply());
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(fresh.ResultPath, r.ResultPath);
                Assert.Equal(0, r.LooseTrianglesLeftOut);
                Assert.Equal(Triangles(fresh.Mesh), Triangles(r.Mesh));
            }
        }

        // parts far apart that are repaired one by one, a loose triangle among them: it still becomes a body there, so that the others are repaired at all
        [Fact]
        public void AmongPartsRepairedOneByOne_IsAsBefore()
        {
            DMesh3 m = With(MeshRobustRepairFarPartSolidifyTests.PlateScene(2), new Vector3d(0, 300, 0), new Vector3d(1, 300, 0), new Vector3d(0.5, 300.5, 0));
            MeshEditor.Append(m, Box(new Vector3d(0, -300, 0), 1));
            var r = new MeshRobustRepair(m) { ExactResolve = false, SolidifyResolution = 16 };
            Assert.True(r.Apply(), r.ResultReason + " " + r.ClusterStop + " " + r.ClusterCount);
            Assert.Equal(3, r.ClusterCount);
        }

        // (an owner decision is open on what becomes of flat sheets: unchanged here)
        [Fact]
        public void AFlatSheet_IsAsBefore()
        {
            DMesh3 m = Box(Vector3d.Zero, 5);
            int a = m.AppendVertex(new Vector3d(9, 0, 0)), b = m.AppendVertex(new Vector3d(13, 0, 0)), c = m.AppendVertex(new Vector3d(13, 4, 0)), d = m.AppendVertex(new Vector3d(9, 4, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            var r = new MeshRobustRepair(m) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(2, Bodies(r.Mesh));
        }

        // without anything beside it nothing changes: there is no clean part to return
        [Fact]
        public void ALooseTriangleAlone_IsAsBefore()
        {
            var r = new MeshRobustRepair(With(new DMesh3(), new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 1, 0))) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
        }
    }
}
