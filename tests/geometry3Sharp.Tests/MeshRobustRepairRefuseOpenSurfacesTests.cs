using System;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.RefuseOpenSurfaces (issue 3922): surfaces without thickness are refused, solids with damage are repaired </summary>
    public class MeshRobustRepairRefuseOpenSurfacesTests
    {
        static DMesh3 Box(Vector3d c, Vector3d half) { return new TrivialBox3Generator() { Box = new Box3d(c, half) }.Generate().MakeDMesh(); }
        static DMesh3 Cube() { return Box(Vector3d.Zero, Vector3d.One); }

        // the cube without the two triangles of each of the first n of its sides
        static DMesh3 CubeWithout(int sides)
        {
            DMesh3 m = Cube();
            var normals = m.TriangleIndices().Select(t => Rounded(m.GetTriNormal(t))).Distinct().Take(sides).ToList();
            foreach (int t in m.TriangleIndices().Where(t => normals.Contains(Rounded(m.GetTriNormal(t)))).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        static Vector3d Rounded(Vector3d v) { v.Round(6); return v; }

        static DMesh3 SphereWithHole()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > 0.97).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 Plus(DMesh3 a, DMesh3 b)
        {
            var m = new DMesh3(a);
            var editor = new MeshEditor(m);
            editor.AppendMesh(b);
            return m;
        }

        static DMesh3 Sheet(Vector3d origin, double size)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(origin), b = m.AppendVertex(origin + new Vector3d(size, 0, 0)),
                c = m.AppendVertex(origin + new Vector3d(size, size, 0)), d = m.AppendVertex(origin + new Vector3d(0, size, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        static DMesh3 Moved(DMesh3 mesh, Similarity f)
        {
            var m = new DMesh3(mesh);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, f.Apply(m.GetVertex(v)));
            return m;
        }

        static void AssertSameMesh(DMesh3 expected, DMesh3 actual)
        {
            Assert.Equal(expected.VertexIndices().Select(v => expected.GetVertex(v)), actual.VertexIndices().Select(v => actual.GetVertex(v)));
            Assert.Equal(expected.TriangleIndices().Select(t => expected.GetTriangle(t)), actual.TriangleIndices().Select(t => actual.GetTriangle(t)));
        }

        static void AssertRefusedAsGiven(DMesh3 input, Action<MeshRobustRepair> configure = null)
        {
            var repair = new MeshRobustRepair(new DMesh3(input)) { RefuseOpenSurfaces = true };
            configure?.Invoke(repair);
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.OpenSurfaceInput, repair.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.None, repair.ResultPath);
            Assert.True(repair.SurfaceInputSolidShare < repair.MinSolidShare);
            AssertSameMesh(input, repair.Mesh);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(0.0009765625)]
        [InlineData(1024.0)]
        public void OpenSurfaces_AreRefusedBeforeAnyRepair(double scale)
        {
            foreach (DMesh3 m in new[] { Sheet(Vector3d.Zero, 1), CubeWithout(3) }) {
                MeshTransforms.Scale(m, scale);
                AssertRefusedAsGiven(m);
                AssertRefusedAsGiven(m, r => r.WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles);
            }
        }

        [Fact]
        public void SolidWithAHole_IsRepairedAsWithoutTheOption()
        {
            var plain = new MeshRobustRepair(SphereWithHole());
            var refusing = new MeshRobustRepair(SphereWithHole()) { RefuseOpenSurfaces = true };
            Assert.True(plain.Apply());
            Assert.True(refusing.Apply(), refusing.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refusing.Mesh));
            Assert.True(refusing.SurfaceInputSolidShare >= 0.5);
            AssertSameMesh(plain.Mesh, refusing.Mesh);
            // and again, on the same instance with a new input
            refusing.Mesh = Cube();
            Assert.True(refusing.Apply(), refusing.ResultReason);
            Assert.True(double.IsNaN(refusing.SurfaceInputSolidShare));       // closed: not asked
        }

        [Fact]
        public void BoxWithoutItsLid_PassesAtTheDefaultShare_AndIsRefusedByAHigherOne()
        {
            var repair = new MeshRobustRepair(CubeWithout(1)) { RefuseOpenSurfaces = true };
            Assert.True(repair.Apply(), repair.ResultReason);
            double share = repair.SurfaceInputSolidShare;
            Assert.InRange(share, 0.5, 0.999);
            AssertRefusedAsGiven(CubeWithout(1), r => r.MinSolidShare = 1.0);
        }

        // a solid with a sheet beside it passes the share, and the sheet is not in any solid: refused after the repair
        [Fact]
        public void SheetBesideASolid_IsRefusedAfterTheRepair_AndTheSettingsStay()
        {
            DMesh3 input = Plus(Cube(), Sheet(new Vector3d(3, 0, 0), 0.5));
            var repair = new MeshRobustRepair(new DMesh3(input)) { RefuseOpenSurfaces = true, MarkLostSurface = false, WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures };
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.OpenSurfaceLost, repair.ResultReason);
            Assert.True(repair.SurfaceInputSolidShare >= 0.5);
            Assert.True((repair.ResultLosses & (MeshRobustRepair.Losses.OpenSurface | MeshRobustRepair.Losses.ThickenedSurface)) != 0);
            Assert.False(repair.MarkLostSurface);
            Assert.Equal(MeshRobustRepair.InputWraps.SurfaceFilesAndFailures, repair.WrapInput);
        }

        [Fact]
        public void Cancelled_IsNoRefusalOfTheSurfaces()
        {
            var repair = new MeshRobustRepair(CubeWithout(3)) { RefuseOpenSurfaces = true, CancelF = () => true };
            Assert.False(repair.Apply());
            Assert.NotEqual(MeshRobustRepair.OpenSurfaceInput, repair.ResultReason);
        }

        // both refusals and the success are the same moved, turned and scaled
        [Fact]
        public void Outcomes_DoNotDependOnTheFrame()
        {
            foreach (Similarity f in Similarity.All()) {
                AssertRefusedAsGiven(Moved(CubeWithout(3), f));
                var fin = new MeshRobustRepair(Moved(Plus(Cube(), Sheet(new Vector3d(3, 0, 0), 0.5)), f)) { RefuseOpenSurfaces = true };
                Assert.False(fin.Apply(), f.Name);
                Assert.Equal(MeshRobustRepair.OpenSurfaceLost, fin.ResultReason);
                var holed = new MeshRobustRepair(Moved(SphereWithHole(), f)) { RefuseOpenSurfaces = true };
                Assert.True(holed.Apply(), f.Name + ": " + holed.ResultReason);
            }
        }

        // a cancel during the marks ends them, not the repair: no success without the check
        [Fact]
        public void CancelledAtTheMarks_IsNoSuccess()
        {
            MeshRobustRepair repair = null;
            repair = new MeshRobustRepair(SphereWithHole()) { RefuseOpenSurfaces = true, CancelF = () => repair.PhaseMilliseconds.ContainsKey("lost_surface") };
            Assert.False(repair.Apply());
        }

        // with a low share a file of surfaces is repaired, and even then no wrap of the file as given is taken
        [Fact]
        public void NoWrapOfTheFile_AlsoBelowTheUsualShare()
        {
            var repair = new MeshRobustRepair(CubeWithout(3)) { RefuseOpenSurfaces = true, MinSolidShare = 1e-9, WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles };
            repair.Apply();
            Assert.NotEqual(MeshRobustRepair.OpenSurfaceInput, repair.ResultReason);
            Assert.True(repair.SurfaceInputSolidShare < MeshRobustRepair.SurfaceInputMaxSolidShare);
            Assert.Equal("", repair.InputWrapReason);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1.5)]
        [InlineData(double.NaN)]
        public void ShareOutOfRange_Throws_OnlyWithTheOption(double share)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshRobustRepair(Cube()) { RefuseOpenSurfaces = true, MinSolidShare = share }.Apply());
            Assert.True(new MeshRobustRepair(Cube()) { MinSolidShare = share }.Apply());
        }

        /// <summary> the exact step closes a sheet that is a little bent into a thin fin on the solid: 6 % of the area </summary>
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.001)]
        public void ABentFinOnASolid_IsRefused(double bend)
        {
            DMesh3 m = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, 5);
            int a = m.AppendVertex(new Vector3d(0, -3, 4)), b = m.AppendVertex(new Vector3d(bend, 3, 4));
            int c = m.AppendVertex(new Vector3d(0, 3, 10)), d = m.AppendVertex(new Vector3d(bend, -3, 10));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            foreach (Similarity f in Similarity.All()) {
                var repair = new MeshRobustRepair(Moved(m, f)) { RefuseOpenSurfaces = true };
                Assert.False(repair.Apply(), f.Name);
                Assert.Equal(MeshRobustRepair.OpenSurfaceLost, repair.ResultReason);
            }
        }

        /// <summary> thin against the scene, but solid: the file has no open surface at all </summary>
        [Fact]
        public void AThinClosedPlateBesideALargeBox_IsKept()
        {
            DMesh3 m = MeshRobustRepairResolvesTests.Box(new Vector3d(-505, 0, 0), 500), part = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, 1);
            foreach (int v in part.VertexIndices().ToArray()) {
                Vector3d p = part.GetVertex(v);
                part.SetVertex(v, new Vector3d(20 + 5 * p.x, 5 * p.y, 0.0003 * p.z));
            }
            var repair = new MeshRobustRepair(Plus(m, part)) { RefuseOpenSurfaces = true };
            Assert.True(repair.Apply(), repair.ResultReason);
        }
    }
}
