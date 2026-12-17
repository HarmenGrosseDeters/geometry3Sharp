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
        static DMesh3 Model(double scale = 1.0, int edgeVertices = 8)
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 40.0 * scale, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(36 * scale, 0, 0), new Vector3d(16 * scale, 16 * scale, 16 * scale)) }.Generate().MakeDMesh();
            MeshEditor.Append(input, box);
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

        // provenance of the "identical up to one ulp at a few vertices" of the CenterInput doc (#2965 follow-up): the wrap of the translate is, vertex by vertex and bit for bit, the wrap of the
        // original plus the translation in one double addition (the wrap itself is identical in the centred frame; the move back rounds c + t to nearest). So the world frames differ exactly where
        // that sum is inexact, by at most half a unit in the last place of the sum, and only at vertices that are not input points (an input point, moved by the exact subtraction, comes back exactly)
        [Theory]
        [InlineData(1024.0, 0.0, 0.0)]
        [InlineData(350208.0, 5650432.0, 1024.0)]
        [InlineData(-262144.0, 4194304.0, 2048.0)]
        public void LatticeTranslate_DiffersFromTheOriginalPlusTheTranslation_ByTheRoundingOfThatOneSumOnly(double tx, double ty, double tz)
        {
            DMesh3 m = Model();
            var t = new Vector3d(tx, ty, tz);
            var inputPoints = new System.Collections.Generic.HashSet<(long, long, long)>();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); inputPoints.Add((BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(p.z))); }
            var w0 = Wrap(m); Assert.True(w0.Compute());
            var w1 = Wrap(Moved(m, t)); Assert.True(w1.Compute());
            Assert.Equal(Topology(w0.Result), Topology(w1.Result));
            int inexact = 0, inexactInputPoints = 0;
            foreach (int v in w0.Result.VertexIndices()) {
                Vector3d a = w0.Result.GetVertex(v), b = w1.Result.GetVertex(v);
                bool anyInexact = false;
                for (int c = 0; c < 3; ++c) {
                    double sum = a[c] + t[c], bb = sum - a[c], err = (a[c] - (sum - bb)) + (t[c] - bb);   // TwoSum: err is the rounding error of the one addition
                    Assert.Equal(BitConverter.DoubleToInt64Bits(sum), BitConverter.DoubleToInt64Bits(b[c]));
                    if (err != 0) anyInexact = true;
                    Assert.True(Math.Abs(err) <= 0.5 * (BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(Math.Abs(sum)) + 1) - Math.Abs(sum)) + 1e-300);
                }
                if (anyInexact) {
                    ++inexact;
                    if (inputPoints.Contains((BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(a.z)))) ++inexactInputPoints;
                }
            }
            Assert.True(inexact > 0, "non-vacuous: some vertex has an inexact sum");
            Assert.Equal(0, inexactInputPoints);
        }

        // the real-data one-ulp differences (#2965 follow-up, run 49926621328: Wrap(P) against Wrap(C) + T, both with the library default): where the input is not near the origin its own lattice
        // shift S_C is not zero, so the benchmark's C result is moved back twice, fl(fl(c + S_C) + T), and the P result once, fl(c + S_C + T): a double rounding, which differs from the single one
        // only when the first rounding lands on a tie of the second (about 1 in 2^11 coordinates). c is the result in the centred frame (CenterInput false on the exactly moved input)
        [Theory]
        [InlineData(300.0, 70.0, -90.0)]
        [InlineData(-210.0, 130.0, 95.0)]
        public void OneUlpDifferences_AreTheDoubleRoundingOfTheMoveBackAtTies(double cx, double cy, double cz)
        {
            DMesh3 m = Moved(Model(1.0, 30), new Vector3d(cx, cy, cz));
            var T = new Vector3d(350208.0, 5650432.0, 1024.0);
            DMesh3 pIn = Moved(m, T);
            var wC = new MeshAlphaWrap(m) { RelativeAlpha = 150, RelativeOffset = 600, MaxThreads = 1 };
            var wP = new MeshAlphaWrap(pIn) { RelativeAlpha = 150, RelativeOffset = 600, MaxThreads = 1 };
            Vector3d sC = wC.plan_centering(), sP = wP.plan_centering();
            Assert.True(sC.x != 0 || sC.y != 0 || sC.z != 0, "C must have a lattice shift of its own");
            Assert.True(wC.Compute()); Assert.True(wP.Compute());
            DMesh3 rC = wC.Result, rP = wP.Result;
            // the centred frame: the input moved by S_C exactly, wrapped without centering
            var cIn = new DMesh3(m, false);
            foreach (int v in cIn.VertexIndices()) cIn.SetVertex(v, cIn.GetVertex(v) - sC);
            var wc = new MeshAlphaWrap(cIn) { RelativeAlpha = 150, RelativeOffset = 600, MaxThreads = 1, CenterInput = false };
            Assert.True(wc.Compute());
            DMesh3 c = wc.Result;
            Assert.Equal(c.MaxVertexID, rC.MaxVertexID); Assert.Equal(c.MaxVertexID, rP.MaxVertexID);
            int differing = 0, predicted = 0, coords = 0;
            foreach (int v in c.VertexIndices()) {
                Vector3d cv = c.GetVertex(v), pw = rP.GetVertex(v), cw = rC.GetVertex(v);
                bool diff = false, pred = false;
                for (int k = 0; k < 3; ++k) {
                    double single = cv[k] + (sC[k] + (sP[k] - sC[k]));            // S_P = S_C + T when the lattice shifts are translation consistent
                    Assert.Equal(BitConverter.DoubleToInt64Bits(sC[k] + T[k]), BitConverter.DoubleToInt64Bits(sP[k]));
                    double once = cv[k] + sP[k], twice = (cv[k] + sC[k]) + T[k];
                    Assert.Equal(BitConverter.DoubleToInt64Bits(once), BitConverter.DoubleToInt64Bits(pw[k]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(cw[k]), BitConverter.DoubleToInt64Bits(cv[k] + sC[k]));
                    ++coords;
                    if (BitConverter.DoubleToInt64Bits(twice) != BitConverter.DoubleToInt64Bits(pw[k])) pred = true;
                    if (BitConverter.DoubleToInt64Bits(cw[k] + T[k]) != BitConverter.DoubleToInt64Bits(pw[k])) diff = true;
                    _ = single;
                }
                if (diff) ++differing; if (pred) ++predicted;
                Assert.Equal(pred, diff);   // the observed difference at a vertex is exactly the double rounding's
            }
            Assert.True(coords > 20000, "coords " + coords);
            Assert.True(differing > 0, $"non-vacuous: {differing} of {c.VertexCount} vertices differ ({coords} coordinates)");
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
            Func<Vector3d, double> field = p => { lock (queried) queried.Add(p); return 1e9; };
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, AlphaField = field };
            Assert.True(w.Compute());
            string h1 = Hash(w.Result);
            Assert.Same(m, w.Mesh);
            Assert.Equal(bounds.Min, m.GetBounds().Min);
            Assert.Same(field, w.AlphaField);
            Assert.NotEmpty(queried);
            // (the field is asked in world coordinates, inside the input's box and its margin)
            double margin = 10 * w.UsedAlpha;
            Assert.All(queried, p => Assert.True(p.x > bounds.Min.x - margin && p.x < bounds.Max.x + margin && p.y > bounds.Min.y - margin && p.y < bounds.Max.y + margin));
            Assert.True(w.Compute());
            Assert.Equal(h1, Hash(w.Result));
            Assert.Same(field, w.AlphaField);
        }

        // the default pins the main change of #2897
        [Fact]
        public void CenterInput_IsOnByDefault()
        {
            Assert.True(new MeshAlphaWrap(Model()).CenterInput);
        }

        // an input outside the supported range is refused as before, also when its moved coordinates would be inside it (kills dropping the range check of plan_centering)
        [Fact]
        public void InputFarFromTheOrigin_IsStillRefused()
        {
            double size = Math.Pow(2, 100), offset = Math.Pow(2, 130);
            DMesh3 m = Moved(Model(size), new Vector3d(offset, offset, offset));
            var on = Wrap(m, true); var off = Wrap(m, false);
            Assert.False(off.Compute());
            Assert.False(on.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.InvalidInput, off.Status);
            Assert.Equal(MeshAlphaWrap.WrapStatus.InvalidInput, on.Status);
        }

        // an input inside the range whose moved coordinates would leave it is not moved (it is wrapped as before, not refused)
        [Fact]
        public void MovedCoordinatesBelowTheRange_NothingIsMoved()
        {
            DMesh3 m = Moved(Model(Math.Pow(2, -150)), new Vector3d(Math.Pow(2, -120), Math.Pow(2, -120), Math.Pow(2, -120)));
            var on = Wrap(m, true); var off = Wrap(m, false);
            Assert.True(off.Compute());
            Assert.True(on.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, on.Status);
            Assert.Equal(Hash(off.Result), Hash(on.Result));
        }

        // the lattice is the smallest power of two at least the diagonal, exactly (Math.Log(2^m, 2) is above m for m = 29, 31, 39, ...)
        [Fact]
        public void PowerOfTwoAtLeast_IsExact()
        {
            for (int m = -900; m <= 999; ++m) {
                double p = Math.Pow(2, m);
                Assert.Equal(p, MeshAlphaWrap.PowerOfTwoAtLeast(p));
                Assert.Equal(2 * p, MeshAlphaWrap.PowerOfTwoAtLeast(p * (1 + Math.Pow(2, -52))));
                if (m > -900) Assert.Equal(p, MeshAlphaWrap.PowerOfTwoAtLeast(p * (1 - Math.Pow(2, -53))));
            }
            Assert.Equal(0.0, MeshAlphaWrap.PowerOfTwoAtLeast(double.Epsilon));
            Assert.Equal(0.0, MeshAlphaWrap.PowerOfTwoAtLeast(double.PositiveInfinity));
            Assert.Equal(0.0, MeshAlphaWrap.PowerOfTwoAtLeast(0));
        }

        // the shift is the nearest lattice multiple, halves up (kills Round, Floor without the half, in every coordinate)
        [Theory]
        [InlineData(-0.3, 0.0)]
        [InlineData(-0.5, 0.0)]
        [InlineData(-0.6, -1.0)]
        [InlineData(0.5, 1.0)]
        [InlineData(1.5, 2.0)]
        [InlineData(-1.5, -1.0)]
        [InlineData(2.5, 3.0)]
        [InlineData(0.3, 0.0)]
        public void PlanCentering_IsTheNearestLatticeMultiple_HalvesUp(double centreInLattices, double expected)
        {
            DMesh3 m = Model();
            AxisAlignedBox3d b = m.GetBounds();
            double lattice = Math.Pow(2, Math.Ceiling(Math.Log(b.Diagonal.Length, 2)));
            Vector3d target = new Vector3d(centreInLattices, -centreInLattices, centreInLattices) * lattice;
            DMesh3 moved = Moved(m, target - b.Center);
            Vector3d shift = Wrap(moved).plan_centering();
            Assert.Equal(expected * lattice, shift.x);
            Assert.Equal(Math.Floor(-centreInLattices + 0.5) * lattice, shift.y);
            Assert.Equal(expected * lattice, shift.z);
        }

        // a collinear cloud of diagonal exactly 2^m: the lattice is the diagonal at every scale (Math.Log(2^k, 2) is above k for k = 29 and others)
        [Theory]
        [InlineData(0)]
        [InlineData(-20)]
        [InlineData(28)]
        [InlineData(29)]
        [InlineData(30)]
        [InlineData(31)]
        [InlineData(-47)]
        public void ExactPowerOfTwoDiagonal_IsScaleInvariantBitForBit(int k)
        {
            string reference = ScaledHash(0);
            Assert.Equal(reference, ScaledHash(k));
        }

        static string ScaledHash(int k)
        {
            double s = Math.Pow(2, k);
            var pts = new List<Vector3d>();
            for (int i = 0; i <= 8; ++i) pts.Add(new Vector3d((4.75 + i / 8.0) * s, 0, 0));
            var w = new MeshAlphaWrap(pts) { Alpha = 0.3 * s, Offset = 0.03 * s, MaxThreads = 1 };
            Assert.True(w.Compute(), w.Error);
            var h = new System.Text.StringBuilder();
            foreach (int v in w.Result.VertexIndices()) { Vector3d p = w.Result.GetVertex(v) / s; h.Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';'); }
            h.Append(Topology(w.Result));
            return h.ToString();
        }

        // a centre at exactly half a lattice: the translates by k lattices give the same wrap (round half up; Math.Round rounds to even)
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void CentreAtHalfALattice_TranslatesGiveTheSameWrap(int k)
        {
            DMesh3 m = Model();
            AxisAlignedBox3d b = m.GetBounds();
            double lattice = Math.Pow(2, Math.Ceiling(Math.Log(b.Diagonal.Length, 2)));
            Vector3d c = b.Center;
            DMesh3 half = Moved(m, new Vector3d(0.5 * lattice - c.x, -c.y, -c.z));
            Assert.Equal(0.5 * lattice, half.GetBounds().Center.x);
            var w0 = Wrap(half); Assert.True(w0.Compute());
            var w1 = Wrap(Moved(half, new Vector3d(k * lattice, 0, 0))); Assert.True(w1.Compute());
            Assert.Equal(Topology(w0.Result), Topology(w1.Result));
            Assert.Equal(w0.Counts["steiner_points"], w1.Counts["steiner_points"]);
        }

        // a centre within half a lattice of the origin on the negative side is not moved (kills a floor without the half)
        [Fact]
        public void NegativeCentreWithinHalfALattice_IsNotMoved()
        {
            DMesh3 m = Model();
            AxisAlignedBox3d b = m.GetBounds();
            double lattice = Math.Pow(2, Math.Ceiling(Math.Log(b.Diagonal.Length, 2)));
            DMesh3 neg = Moved(m, new Vector3d(-0.3 * lattice - b.Center.x, 0.4 * lattice - b.Center.y, -0.3 * lattice - b.Center.z));
            var on = Wrap(neg, true); var off = Wrap(neg, false);
            Assert.True(on.Compute()); Assert.True(off.Compute());
            Assert.Equal(Hash(off.Result), Hash(on.Result));
        }

        // the invariance over the similarities on the default path: powers of two bit for bit, the others the same wrap up to the rounding
        [Fact]
        public void Similarities_GiveTheSameWrap()
        {
            DMesh3 m = Moved(Model(), new Vector3d(300.0, 20.0, -10.0));
            var w0 = Wrap(m); Assert.True(w0.Compute());
            foreach (Similarity sim in Similarity.All()) {
                var c = new DMesh3(m, false);
                foreach (int v in c.VertexIndices()) c.SetVertex(v, sim.Apply(c.GetVertex(v)));
                var w = Wrap(c); Assert.True(w.Compute(), sim.Name);
                Assert.True(w.Result.IsClosed(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result, true));
                if (sim.IsExact) {
                    Assert.Equal(Topology(w0.Result), Topology(w.Result));
                    foreach (int v in w0.Result.VertexIndices())
                        Assert.Equal(sim.Apply(w0.Result.GetVertex(v)), w.Result.GetVertex(v));
                } else
                    Assert.InRange(w.Result.TriangleCount / (double)w0.Result.TriangleCount, 0.8, 1.25);
            }
        }

        // a tiny symmetric model far from the origin: the move back of ExtractTetMesh flattens a sliver tet, so the default refuses (null) while CenterInput = false works
        [Fact]
        public void ExtractTetMesh_TinySymmetricModelFarFromTheOrigin_IsRefusedNotInverted()
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 1.0e-5, EdgeVertices = 8 }.Generate().MakeDMesh();
            var t = new Vector3d(5.0e6, 5.0e6, 5.0e6);
            foreach (int v in input.VertexIndices()) input.SetVertex(v, input.GetVertex(v) + t);
            var off = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, CenterInput = false };
            Assert.True(off.Compute());
            Assert.NotNull(off.ExtractTetMesh());
            var on = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1 };
            Assert.True(on.Compute());
            Assert.Null(on.ExtractTetMesh());   // the refusal (seen for symmetric inputs of mm to cm size at UTM coordinates)
            Assert.NotNull(on.Result);
        }

        // jittered models far from the origin: whenever the default returns a tet mesh, every tet has the orientation of the uncentred one
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ExtractTetMesh_JitteredModelFarFromTheOrigin_ReturnsOnlyPositiveTets(int seed)
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube() { Radius = 2.0e-3, EdgeVertices = 8 }.Generate().MakeDMesh();
            var rnd = new Random(seed);
            var t = new Vector3d(350000.0, 5.5e6, 120.0);
            foreach (int v in input.VertexIndices()) {
                Vector3d q = input.GetVertex(v);
                input.SetVertex(v, new Vector3d(q.x * (1 + 0.02 * rnd.NextDouble()), q.y * (1 + 0.02 * rnd.NextDouble()), q.z * (1 + 0.02 * rnd.NextDouble())) + t);
            }
            var off = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1, CenterInput = false };
            Assert.True(off.Compute());
            TetMesh3 reference = off.ExtractTetMesh();
            Assert.NotNull(reference);
            int sign = Orientation(reference, 0);
            var on = new MeshAlphaWrap(input) { RelativeAlpha = 10, RelativeOffset = 100, MaxThreads = 1 };
            Assert.True(on.Compute());
            TetMesh3 tm = on.ExtractTetMesh();
            Assert.NotNull(tm);   // (the orientation loop below runs: the jittered sphere has no flat sliver)
            for (int i = 0; i < tm.Tets.Count; ++i) Assert.Equal(sign, Orientation(tm, i));
        }

        // the orientation check itself, on a tet that the move back flips and one that it flattens
        // review of #2905 (hand mutant: a naive double determinant instead of the exact Orient3d): four coplanar points (z = 1 - x - y) and the same with d moved by one ulp of z, which flips the exact orientation
        // from flat to positive or negative while the double determinant rounds to the wrong sign or zero
        [Fact]
        public void OrientationChanged_IsExact_AOneUlpMoveOfACoplanarPoint()
        {
            var a = new Vector3d(0.0938595867742349, 0.02834747652200631, 0.8777929367037588);
            var b = new Vector3d(0.8357651039198697, 0.43276706790505337, -0.26853217182492306);
            var c = new Vector3d(0.762280082457942, 0.0021060533511106927, 0.23561386419094732);
            var d2 = new Vector3d(0.4453871940548014, 0.7215400323407826, -0.166927226395584);
            var d = new Vector3d(d2.x, d2.y, -0.16692722639558402);
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, d2));
            // the exact signs themselves (a mutant that decides by a double determinant, in whichever reference point form, gets one of them wrong or zero); the first line pins the fixture
            int sd = AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z), sd2 = AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d2.x, d2.y, d2.z);
            Assert.NotEqual(sd, sd2);
            Assert.Equal(-1, sd); Assert.Equal(0, sd2);
            Assert.False(MeshAlphaWrap.OrientationChanged(a, b, c, d2, a, b, c, d2));
        }

        // review of #2905 (hand mutants: a double determinant referenced at a, and the one referenced at d): four points of the plane x + y + z = 1 on a grid of 2^-30 (exactly coplanar: the exact
        // orientation is 0 in every vertex order, so nothing changed), where the double determinant has a nonzero sign that depends on the vertex order: the a-referenced one differs between the
        // orders (a,b,c,d) and (b,c,a,d), the d-referenced one between (a,b,c,d) and (b,a,c,d)
        [Fact]
        public void OrientationChanged_ExactlyCoplanarPoints_AreUnchangedInEveryVertexOrder()
        {
            var a = new Vector3d(0.11806577816605568, 0.41812282241880894, 0.4638113994151354);
            var b = new Vector3d(0.16496210265904665, 0.3420558078214526, 0.49298208951950073);
            var c = new Vector3d(0.1519845323637128, 0.4889630973339081, 0.35905237030237913);
            var d = new Vector3d(0.4216983560472727, 0.03920725453644991, 0.5390943894162774);
            Assert.Equal(0, AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z));
            Assert.Equal(0, AdaptivePredicates.Orient3d(b.x, b.y, b.z, c.x, c.y, c.z, a.x, a.y, a.z, d.x, d.y, d.z));
            Assert.Equal(0, AdaptivePredicates.Orient3d(b.x, b.y, b.z, a.x, a.y, a.z, c.x, c.y, c.z, d.x, d.y, d.z));
            Assert.False(MeshAlphaWrap.OrientationChanged(a, b, c, d, b, c, a, d));
            Assert.False(MeshAlphaWrap.OrientationChanged(a, b, c, d, b, a, c, d));
        }

        // the exact predicate needs coordinates 0 or in [2^-100, 2^100] (the range audit of the callers): a tet outside is refused as changed, on either side
        [Fact]
        public void OrientationChanged_OutsideTheExactRange_IsRefusedAsChanged()
        {
            var a = new Vector3d(0, 0, 0); var b = new Vector3d(1, 0, 0); var c = new Vector3d(0, 1, 0); var d = new Vector3d(0, 0, 1);
            var big = new Vector3d(0, 0, Math.Pow(2, 120));
            Assert.False(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, d));
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, big));
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, big, a, b, c, d));
        }

        [Fact]
        public void OrientationChanged_DetectsAFlipAndAFlattening_NotASameSignMove()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(1, 0, 0), c = new Vector3d(0, 1, 0), d = new Vector3d(0, 0, 1);
            Assert.False(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, new Vector3d(0, 0, 2)));
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, new Vector3d(0, 0, -1)));          // flipped
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, d, a, b, c, new Vector3d(0.25, 0.25, 0)));      // flat
            Assert.True(MeshAlphaWrap.OrientationChanged(a, b, c, new Vector3d(0, 0, -1), a, b, c, new Vector3d(0, 0, 0)));   // the other sign to flat
        }

        // the lattice is the smallest power of two at least x, also for mantissa bits far below the top
        [Fact]
        public void PowerOfTwoAtLeast_RoundsUpFromTheLowMantissaBits()
        {
            foreach (double p in new[] { 1.0, 4.0, 0.125, 1024.0 }) {
                Assert.Equal(p, MeshAlphaWrap.PowerOfTwoAtLeast(p));
                Assert.Equal(2 * p, MeshAlphaWrap.PowerOfTwoAtLeast(1.5 * p));
                Assert.Equal(2 * p, MeshAlphaWrap.PowerOfTwoAtLeast(p * (1 + Math.Pow(2, -52))));
                Assert.Equal(2 * p, MeshAlphaWrap.PowerOfTwoAtLeast(p * (1 + Math.Pow(2, -40))));
            }
        }

        // the centre rounds to the same lattice multiple after a translate by a lattice multiple, also within one ulp of a half lattice (fl(lo + hi) rounds differently there)
        [Theory]
        [InlineData(0.25, 0.75 - 1.1102230246251565e-16 * 2, 1.0)]
        [InlineData(0.25, 0.75, 1.0)]
        [InlineData(-0.75, -0.25, 1.0)]
        [InlineData(0.125, 0.875 - 1.1102230246251565e-16, 1.0)]
        public void LatticeShift_IsTranslationConsistent_AtAHalfLattice(double lo, double hi, double lattice)
        {
            double s0 = MeshAlphaWrap.LatticeShift(lo, hi, lattice);
            for (int k = -3; k <= 3; ++k) {
                double tlo = lo + k * lattice, thi = hi + k * lattice;
                if (tlo - k * lattice != lo || thi - k * lattice != hi) continue;   // (the translate must be exact)
                Assert.Equal(s0 + k * lattice, MeshAlphaWrap.LatticeShift(tlo, thi, lattice));
            }
        }

        // the repro of the review: x from 0.25 to 0.75 - 2^-51, y extent 0.6: the shift on x is 0 at k = 0 and 2 at k = 2
        [Fact]
        public void LatticeShift_ReviewRepro_XFromQuarterToThreeQuartersMinusUlp()
        {
            double hi = 0.75 - Math.Pow(2, -51);
            Assert.Equal(0.0, MeshAlphaWrap.LatticeShift(0.25, hi, 1.0));
            Assert.Equal(2.0, MeshAlphaWrap.LatticeShift(0.25 + 2, hi + 2, 1.0));
            Assert.Equal(1.0, MeshAlphaWrap.LatticeShift(0.25, 0.75, 1.0));          // the exact tie goes up
            Assert.Equal(0.0, MeshAlphaWrap.LatticeShift(-0.75, -0.25, 1.0));       // -0.5 is a tie too: up is 0
        }

        static int Orientation(TetMesh3 tm, int i)
        {
            Index4i t = tm.Tets[i];
            Vector3d a = tm.Vertices[t.a], b = tm.Vertices[t.b], c = tm.Vertices[t.c], d = tm.Vertices[t.d];
            return AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z);
        }

        // nothing moved: the vertices of ExtractTetMesh are those of the triangulation, the sign of a zero included
        [Fact]
        public void ExtractTetMesh_NothingMoved_IsTheSameAsWithoutCentering()
        {
            DMesh3 m = Model();
            var on = Wrap(m, true); var off = Wrap(m, false);
            Assert.True(on.Compute()); Assert.True(off.Compute());
            TetMesh3 a = on.ExtractTetMesh(), b = off.ExtractTetMesh();
            Assert.Equal(b.Vertices.Count, a.Vertices.Count);
            for (int i = 0; i < a.Vertices.Count; ++i)
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(b.Vertices[i][c]), BitConverter.DoubleToInt64Bits(a.Vertices[i][c]));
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
