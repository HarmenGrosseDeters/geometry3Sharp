using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshAlphaWrap.CenterInput (#2751): the wrap moves its input by a lattice multiple nearest to the bounding box centre, and its Result back.
    // Before it, a model at UTM coordinates gave another wrap than the same model near the origin (rounding of the Steiner points at absolute coordinates).
    public class AlphaWrapCenterInputTests
    {
        // a sphere and a box on it, on a grid of 2^-20 so that translations by multiples of 2^10 add no rounding to the input
        static DMesh3 Model(double scale = 1.0)
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 40.0 * scale, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(36 * scale, 0, 0), new Vector3d(16 * scale, 16 * scale, 16 * scale)) }.Generate().MakeDMesh();
            MeshEditor.Append(box, input);
            double g = scale * Math.Pow(2, -20);
            foreach (int v in input.VertexIndices()) { Vector3d p = input.GetVertex(v); input.SetVertex(v, new Vector3d(Math.Round(p.x / g) * g, Math.Round(p.y / g) * g, Math.Round(p.z / g) * g)); }
            return input;
        }

        static DMesh3 Moved(DMesh3 m, Vector3d t)
        {
            var c = new DMesh3(m, false);
            foreach (int v in c.VertexIndices()) c.SetVertex(v, c.GetVertex(v) + t);
            return c;
        }

        static MeshAlphaWrap Wrap(DMesh3 m, bool center = true) => new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, CenterInput = center };

        static string Hash(DMesh3 m)
        {
            var h = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); h.Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';'); }
            foreach (int t in m.TriangleIndices()) { Index3i tri = m.GetTriangle(t); h.Append(tri.a).Append(',').Append(tri.b).Append(',').Append(tri.c).Append(';'); }
            return h.ToString();
        }

        static string Topology(DMesh3 m)
        {
            var h = new System.Text.StringBuilder();
            foreach (int t in m.TriangleIndices()) { Index3i tri = m.GetTriangle(t); h.Append(tri.a).Append(',').Append(tri.b).Append(',').Append(tri.c).Append(';'); }
            return h.ToString();
        }

        // the translate by a lattice multiple gives the same wrap: the same triangles on the same vertex ids, the vertices equal up to the rounding of the final move back
        [Theory]
        [InlineData(1024.0, 0.0, 0.0)]
        [InlineData(350208.0, 5650432.0, 1024.0)]
        [InlineData(-262144.0, 4194304.0, 2048.0)]
        public void LatticeTranslate_GivesTheSameWrap(double tx, double ty, double tz)
        {
            DMesh3 m = Model();
            var t = new Vector3d(tx, ty, tz);
            var w0 = Wrap(m); Assert.True(w0.Compute());
            var w1 = Wrap(Moved(m, t)); Assert.True(w1.Compute());
            Assert.Equal(Topology(w0.Result), Topology(w1.Result));
            double ulp = Math.Max(Math.Max(Math.Abs(tx), Math.Abs(ty)), Math.Abs(tz)) * Math.Pow(2, -52) * 2 + 1e-12;
            foreach (int v in w0.Result.VertexIndices()) {
                Vector3d a = w0.Result.GetVertex(v), b = w1.Result.GetVertex(v) - t;
                Assert.True((a - b).Length <= 4 * ulp, $"vertex {v}: {(a - b).Length}");
            }
            Assert.Equal(w0.Counts["steiner_points"], w1.Counts["steiner_points"]);
            Assert.True(w1.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w1.Result, true));
        }

        // without centering the same translates give other wraps (the reason of the option; kills a CenterInput that does nothing)
        [Fact]
        public void WithoutCentering_UtmTranslate_ChangesTheWrap()
        {
            DMesh3 m = Model();
            var t = new Vector3d(350208.0, 5650432.0, 1024.0);
            var w0 = Wrap(m, false); Assert.True(w0.Compute());
            var w1 = Wrap(Moved(m, t), false); Assert.True(w1.Compute());
            var c1 = Wrap(Moved(m, t), true); Assert.True(c1.Compute());
            var c0 = Wrap(m, true); Assert.True(c0.Compute());
            Assert.Equal(Topology(c0.Result), Topology(c1.Result));
            Assert.NotEqual(Topology(w0.Result), Topology(w1.Result));
        }

        // arbitrary (not lattice) offsets: still a clean, closed wrap of the same size and place
        [Theory]
        [InlineData(1234.567, -98765.4321, 77.7)]
        [InlineData(350000.123456, 5650000.654321, 350.987)]
        [InlineData(-5.0e6, 3.3e6, 1.0e5)]
        public void ArbitraryOffset_GivesACleanWrapInPlace(double tx, double ty, double tz)
        {
            DMesh3 m = Model();
            var t = new Vector3d(tx, ty, tz);
            DMesh3 moved = Moved(m, t);
            var w0 = Wrap(m); Assert.True(w0.Compute());
            var w1 = Wrap(moved); Assert.True(w1.Compute());
            Assert.True(w1.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w1.Result, true));
            AxisAlignedBox3d b0 = w0.Result.GetBounds(), b1 = w1.Result.GetBounds();
            double tol = 0.5 * w0.UsedAlpha;
            Assert.True((b1.Min - t - b0.Min).Length < tol && (b1.Max - t - b0.Max).Length < tol, $"{b1.Min - t} {b0.Min}");
            Assert.InRange(w1.Result.TriangleCount / (double)w0.Result.TriangleCount, 0.9, 1.1);
            // (the input is untouched)
            var again = Moved(m, t);
            foreach (int v in moved.VertexIndices()) Assert.Equal(again.GetVertex(v), moved.GetVertex(v));
        }

        // an input near the origin (lattice multiple 0) is wrapped as before, bit for bit
        [Fact]
        public void NearTheOrigin_CenterInputChangesNothing()
        {
            DMesh3 m = Model();
            var on = Wrap(m, true); var off = Wrap(m, false);
            Assert.True(on.Compute()); Assert.True(off.Compute());
            Assert.Equal(Hash(off.Result), Hash(on.Result));
        }

        // Compute twice on one instance, and the inputs are restored (Mesh, Points, AlphaField)
        [Fact]
        public void Reuse_RestoresTheInputs_AndRepeats()
        {
            DMesh3 m = Moved(Model(), new Vector3d(350000.0, 5650000.0, 350.0));
            var queried = new List<Vector3d>();
            AxisAlignedBox3d bounds = m.GetBounds();
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, AlphaField = p => { lock (queried) queried.Add(p); return 1e9; } };
            Assert.True(w.Compute());
            string h1 = Hash(w.Result);
            Assert.Same(m, w.Mesh);
            Assert.Equal(bounds.Min, m.GetBounds().Min);
            Assert.NotNull(w.AlphaField);
            Assert.NotEmpty(queried);
            // (the field is asked in world coordinates, inside the input's box and its margin)
            double margin = 10 * w.UsedAlpha;
            Assert.All(queried, p => Assert.True(p.x > bounds.Min.x - margin && p.x < bounds.Max.x + margin && p.y > bounds.Min.y - margin && p.y < bounds.Max.y + margin));
            Assert.True(w.Compute());
            Assert.Equal(h1, Hash(w.Result));
        }

        // an input outside the supported range is refused as before (the check is made on the coordinates of the input, not the centered ones)
        [Fact]
        public void FlatInputFarFromTheOrigin_IsStillRefused()
        {
            var m = new DMesh3();
            double big = 4.0e9;
            int a = m.AppendVertex(new Vector3d(big, big, big)), b = m.AppendVertex(new Vector3d(big + 1, big, big)), c = m.AppendVertex(new Vector3d(big, big + 1, big));
            m.AppendTriangle(a, b, c);
            var on = new MeshAlphaWrap(m) { MaxThreads = 1, CenterInput = true };
            var off = new MeshAlphaWrap(m) { MaxThreads = 1, CenterInput = false };
            bool okOn = on.Compute(), okOff = off.Compute();
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(okOff, okOn);
        }

        // the tetrahedral extraction of a wrap is in world coordinates
        [Fact]
        public void ExtractTetMesh_IsInWorldCoordinates()
        {
            var t = new Vector3d(350000.0, 5650000.0, 350.0);
            DMesh3 m = Moved(Model(), t);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1 };
            Assert.True(w.Compute());
            TetMesh3 tm = w.ExtractTetMesh();
            Assert.NotNull(tm);
            AxisAlignedBox3d b = m.GetBounds();
            double margin = 3 * w.UsedAlpha;
            Assert.All(tm.Vertices, p => Assert.True(p.x > b.Min.x - margin && p.x < b.Max.x + margin && p.z > b.Min.z - margin && p.z < b.Max.z + margin, p.ToString()));
        }

        // an input whose centre is within half a lattice of the origin is not moved: bit for bit the wrap of before (kills a lattice finer than the diagonal)
        [Fact]
        public void CenterWithinHalfALattice_IsNotMoved()
        {
            DMesh3 m = Moved(Model(), new Vector3d(58.0, -58.0, 58.0));
            var on = Wrap(m, true); var off = Wrap(m, false);
            Assert.True(on.Compute()); Assert.True(off.Compute());
            Assert.Equal(Hash(off.Result), Hash(on.Result));
        }

        // a coordinate whose subtraction of the lattice multiple would round: nothing is moved (kills dropping the exactness check)
        [Fact]
        public void InexactSubtraction_NothingIsMoved()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(1000.123456789, 0.1, 0.2)), b = m.AppendVertex(new Vector3d(2096252.0, 3.3, 4.4));
            int c = m.AppendVertex(new Vector3d(1500000.5, 1000.5, 20.25)), d = m.AppendVertex(new Vector3d(1200000.25, 400.5, 900.75));
            m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); m.AppendTriangle(b, c, d);
            var on = Wrap(m, true); var off = Wrap(m, false);
            bool okOn = on.Compute(), okOff = off.Compute();
            Assert.Equal(okOff, okOn);
            Assert.Equal(off.Status, on.Status);
            if (okOff) Assert.Equal(Hash(off.Result), Hash(on.Result));
        }
    }
}
