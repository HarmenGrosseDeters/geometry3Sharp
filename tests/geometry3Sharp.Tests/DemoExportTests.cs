#if NET10_0_OR_GREATER
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The export helpers of the demos (demos/G3Demos/Demos/Core.cs, DemoExport) and the mine's export (MineWorld.ExportSolid). </summary>
    public class DemoExportTests
    {
        static List<DMesh3> CubeGrid(int n)
        {
            var parts = new List<DMesh3>();
            for (int k = 0; k < n; ++k) for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i)
                parts.Add(Shapes.Box(new Vector3d(i + 0.5, j + 0.5, k + 0.5), new Vector3d(0.5, 0.5, 0.5), 2));
            return parts;
        }

        [Theory]
        [InlineData(2)]
        [InlineData(3)]       // an odd number of parts per level
        public void UnionAll_JoinsAGridOfClosedParts_IntoOneSolid(int n)
        {
            List<DMesh3> parts = CubeGrid(n);
            int total = parts.Sum(p => p.TriangleCount);
            DMesh3 u = DemoExport.UnionAll(parts, out string err);
            Assert.True(u != null, err);
            Assert.Equal((double)(n * n * n), Shapes.Volume(u), 9);
            DemoExport.Report r = DemoExport.Check(u);
            Assert.True(r.Ok, r.Status);
            Assert.True(u.TriangleCount <= total / 2, "the seam faces are gone");               // the inner faces drop out; the outer faces keep their chunk-sized triangles
            Assert.Equal(total, parts.Sum(p => p.TriangleCount));                      // the parts are not changed
            Assert.Equal(u.TriangleCount, DemoExport.UnionAll(CubeGrid(n), out _).TriangleCount);   // deterministic
        }

        [Fact]
        public void UnionAll_RefusesNothing_AndABrokenPart_WithTheReason()
        {
            Assert.Null(DemoExport.UnionAll(new DMesh3[0], out string e0));
            Assert.Equal("nothing to export", e0);
            Assert.Null(DemoExport.UnionAll(new DMesh3[] { null, new DMesh3() }, out string e1));
            List<DMesh3> parts = CubeGrid(2);
            parts[3].RemoveTriangle(0);                                                  // no longer a closed solid
            Assert.Null(DemoExport.UnionAll(parts, out string e2));
            Assert.Contains("union failed", e2);
            DMesh3 one = DemoExport.UnionAll(new[] { CubeGrid(1)[0] }, out _);          // a single part is copied, not aliased
            Assert.Equal(1.0, Shapes.Volume(one), 12);
        }

        [Fact]
        public void Check_RefusesAClosedMeshOfZeroVolume()
        {
            var flat = new DMesh3();                                                    // one triangle and its reverse: closed, winding-closed, manifold, but flat
            flat.AppendVertex(new Vector3d(0, 0, 0)); flat.AppendVertex(new Vector3d(1, 0, 0)); flat.AppendVertex(new Vector3d(0, 1, 0));
            flat.AppendTriangle(0, 1, 2); flat.AppendTriangle(0, 2, 1);
            Assert.True(flat.IsClosed());
            DemoExport.Report r = DemoExport.Check(flat);
            Assert.False(r.Ok);
            Assert.Equal("volume not positive", r.Status);
            Assert.Equal(0.0, r.Volume, 12);
            Assert.Null(DemoExport.ToBinaryStl(flat, out _, out string err));
            Assert.Contains("volume not positive", err);
        }

        [Fact]
        public void Check_RefusesAMeshThatIsClosedByIdsButNotWindingClosed()
        {
            var cube = Shapes.Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 2);
            var flipped = new DMesh3(cube);
            Assert.Equal(MeshResult.Ok, flipped.ReverseTriOrientation(0));              // every edge still has two triangles, but one pair runs the same way
            Assert.True(flipped.IsClosed());
            Assert.False(ExactMeshBoolean.IsWindingClosed(flipped));
            DemoExport.Report r = DemoExport.Check(flipped);
            Assert.False(r.Ok);
            Assert.Equal("not closed", r.Status);
            Assert.Null(DemoExport.ToBinaryStl(flipped, out _, out string err));
            Assert.Contains("not closed", err);
        }

        [Fact]
        public void Check_FlagsEveryWayAMeshIsNotASolid()
        {
            DMesh3 cube = Shapes.Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 2);
            DemoExport.Report ok = DemoExport.Check(cube);
            Assert.True(ok.Ok && ok.Closed && ok.Manifold && ok.Finite);
            Assert.Equal(8.0, ok.Volume, 12);
            Assert.Equal(cube.TriangleCount, ok.Triangles);
            Assert.False(DemoExport.Check(null).Ok);
            Assert.False(DemoExport.Check(new DMesh3()).Ok);
            var open = new DMesh3(cube); open.RemoveTriangle(0);
            DemoExport.Report ro = DemoExport.Check(open);
            Assert.False(ro.Ok);
            Assert.Equal("not closed", ro.Status);
            var inside = new DMesh3(cube); inside.ReverseOrientation();                 // inside out: negative volume
            DemoExport.Report ri = DemoExport.Check(inside);
            Assert.False(ri.Ok);
            Assert.Equal("volume not positive", ri.Status);
            var nan = new DMesh3(cube); nan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.False(DemoExport.Check(nan).Ok);
        }

        [Fact]
        public void ToBinaryStl_WritesTheTrianglesOfASoundSolid_AndRefusesTheRest()
        {
            DMesh3 cube = Shapes.Box(new Vector3d(1, 2, 3), new Vector3d(1, 1, 1), 2);
            byte[] bytes = DemoExport.ToBinaryStl(cube, out DemoExport.Report rep, out string err);
            Assert.True(bytes != null, err);
            Assert.True(rep.Ok);
            Assert.Equal(84 + 50 * cube.TriangleCount, bytes.Length);                   // binary STL: 80 byte header, count, 50 bytes per triangle
            Assert.Equal(cube.TriangleCount, BitConverter.ToInt32(bytes, 80));
            var lib = new MemoryStream();
            using (var lw = new BinaryWriter(lib, System.Text.Encoding.ASCII, true)) new STLWriter().Write(lw, new List<WriteMesh> { new WriteMesh(cube) }, WriteOptions.Defaults);
            Assert.Equal(lib.ToArray(), bytes);                                          // byte for byte what the library's STLWriter writes (which cannot run in the browser)
            var builder = new DMesh3Builder();
            IOReadResult read = new STLReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, read.code);
            DMesh3 back = builder.Meshes[0];
            Assert.Equal(cube.TriangleCount, back.TriangleCount);
            Assert.Equal(Shapes.Volume(cube), Shapes.Volume(back), 5);
            var open = new DMesh3(cube); open.RemoveTriangle(0);
            Assert.Null(DemoExport.ToBinaryStl(open, out DemoExport.Report r2, out string e2));
            Assert.False(r2.Ok);
            Assert.Contains("not a sound solid", e2);
        }

        [Fact]
        public void MineExport_IsOneWatertightSolid_OfTheVolumeOfAllParts()
        {
            MineWorld w = MineWorld.CreatePlannedPit(BenchPlan.FromSeed(42), out string perr);
            Assert.True(w != null, perr);
            w.Cut(new Vector3d(14, 16, 6), new Vector3d(1, 0, 0), new CutParams { Shear = 0.5 }, false);
            Assert.True(w.SpreaderRun(2).Placed >= 1);
            int chunkTris = w.Layers.Sum(l => l.World.TriangleCount);
            double layers = w.Layers.Sum(l => l.World.Chunks.Sum(c => Shapes.Volume(c))), spoil = Shapes.Volume(w.Spoil);

            DMesh3 withSpoil = w.ExportSolid(true, out string e1);
            Assert.True(withSpoil != null, e1);
            DemoExport.Report r = DemoExport.Check(withSpoil);
            Assert.True(r.Ok, r.Status);
            Assert.Equal(layers + spoil, r.Volume, 7);                                   // the layers share a plane, the spoil lies beside the pit field: volumes add
            Assert.True(withSpoil.TriangleCount < chunkTris / 2, $"{withSpoil.TriangleCount} of {chunkTris}: the seams between chunks and layers are gone");
            Assert.Equal(withSpoil.GetBounds().Min.z, 0.0);
            DMesh3 without = w.ExportSolid(false, out string e2);
            Assert.True(without != null, e2);
            Assert.Equal(layers, Shapes.Volume(without), 7);
            Assert.True(DemoExport.Check(without).Ok);
            Assert.Equal(Shapes.Hash(new[] { withSpoil }), Shapes.Hash(new[] { w.ExportSolid(true, out _) }));   // deterministic
            byte[] stl = DemoExport.ToBinaryStl(withSpoil, out _, out string e3);
            Assert.True(stl != null, e3);
            Assert.Equal(84 + 50 * withSpoil.TriangleCount, stl.Length);
        }

        [Fact]
        public void MineExport_OfSeed42_IsPinnedToTheBitsOfTheBrowserCheck()
        {
            string line = MineScript.RunExport("{\"Seed\":42}");
            string stable = System.Text.RegularExpressions.Regex.Replace(line, @" ms=\d+$", "");          // the time is not a result
            Assert.Equal("mineexport seed=42 ok=True tris=1056 volume=8819.408575 out=df5defc7a059c8f4 stlBytes=52884", stable);
        }

        [Fact]
        public void MineExport_OfAnUntouchedMine_IsTheBox_AndABrokenChunkFailsTheExport()
        {
            var w = new MineWorld(24, 24, 2, 8, 4);
            DMesh3 box = w.ExportSolid(false, out string err);
            Assert.True(box != null, err);
            Assert.Equal(24.0 * 24 * 10, Shapes.Volume(box), 8);
            AxisAlignedBox3d bb = box.GetBounds();
            foreach (int tid in box.TriangleIndices()) {                                   // no inner face is left: every triangle lies in a face of the bounding box
                Index3i t = box.GetTriangle(tid);
                var v = new[] { box.GetVertex(t.a), box.GetVertex(t.b), box.GetVertex(t.c) };
                bool onFace = false;
                for (int axis = 0; axis < 3; ++axis) foreach (double c in new[] { bb.Min[axis], bb.Max[axis] }) if (v.All(p => p[axis] == c)) onFace = true;
                Assert.True(onFace);
            }
            w.Layers[0].World.Chunks[0].RemoveTriangle(0);
            Assert.Null(w.ExportSolid(false, out string e2));
            Assert.Contains("union failed", e2);
        }
    }
}
#endif
