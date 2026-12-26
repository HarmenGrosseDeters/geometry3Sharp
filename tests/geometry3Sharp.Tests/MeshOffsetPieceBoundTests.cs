using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The band certificate bounds a flat piece of the surface as a whole where the bound from its centre is not enough (MeshOffset.PieceBound, #3894):
    /// far less work at a tight tolerance, nothing lost that was certified, and still an upper bound of the error everywhere.
    /// </summary>
    public class MeshOffsetPieceBoundTests
    {
        // a closed solid with curved and flat parts and long triangles: a ball with waves, cut flat below
        static DMesh3 Solid()
        {
            var gen = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 7 };
            DMesh3 m = gen.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                p *= 1 + 0.12 * Math.Sin(5 * p.x + 1) * Math.Sin(4 * p.y) + 0.05 * Math.Sin(9 * p.z);
                if (p.z < -0.4) p.z = -0.4 + 0.02 * (p.z + 0.4);
                m.SetVertex(v, new Vector3d(p.x, 2.5 * p.y, p.z));
            }
            return m;
        }

        static DMesh3 Box()
        {
            var g = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(1, 2, 3), new Vector3d(4, 2.5, 1.2)) };
            return g.Generate().MakeDMesh();
        }

        static DMesh3 Offset(DMesh3 input, double d)
        {
            var o = new MeshOffset(new DMesh3(input), d) { RelativeCellSize = 0.5, RefineMissingSurface = false };
            Assert.True(o.Compute());
            return o.Result;
        }

        sealed class Run { public double Dev; public int Uncertified; public HashSet<int> Bad; public double[] Per; public long Evaluations; }

        static Run Certify(DMesh3 input, DMesh3 surface, double d, double tol, bool centreOnly = false, bool parallel = false)
        {
            var bad = new List<int>();
            var run = new Run() { Per = new double[surface.MaxTriangleID] };
            long before = MeshOffset.BandEvaluationsForTests;
            using (centreOnly ? new CentreBoundsOnly() : null)
                run.Dev = MeshOffset.band_deviation(input, new DMeshAABBTree3(input, true), surface, d, tol, 6, parallel, out run.Uncertified, bad, 0, null, run.Per);
            run.Bad = new HashSet<int>(bad);
            run.Evaluations = MeshOffset.BandEvaluationsForTests - before;
            return run;
        }

        [Theory]
        [InlineData(0.2, 0.2, 4)] [InlineData(-0.2, 0.2, 4)] [InlineData(0.2, 0.5, 1.5)]
        public void NothingCertifiedIsLost_WithFarFewerPieces(double d, double tolCells, double fewer)
        {
            foreach (DMesh3 input in new[] { Box(), Solid() }) {
                DMesh3 surface = Offset(input, d);
                double tol = tolCells * 0.5 * Math.Abs(d);
                Run old = Certify(input, surface, d, tol, true), now = Certify(input, surface, d, tol);
                Assert.True(now.Bad.IsSubsetOf(old.Bad), "a triangle is not certified any more");
                Assert.True(now.Dev <= Math.Max(old.Dev, tol), now.Dev + " above " + old.Dev);
                Assert.True(now.Evaluations * fewer < old.Evaluations, now.Evaluations + " pieces, before " + old.Evaluations);
            }
        }

        // every bound holds at points all over its triangle, measured against each input triangle without the tree
        [Theory]
        [InlineData(0.15, 0.03)] [InlineData(0.15, 0.3)] [InlineData(-0.15, 0.03)] [InlineData(-0.15, 0.3)]
        public void TheBoundHoldsAllOverEveryTriangle(double d, double tolCells)
        {
            DMesh3 input = Solid(), surface = Offset(input, d);
            // shift vertices in and out, so that errors of all sizes around the tolerance are there
            double tol = tolCells * 0.5 * Math.Abs(d);
            var rnd = new Random(7);
            foreach (int v in surface.VertexIndices())
                if (rnd.Next(4) == 0) surface.SetVertex(v, surface.GetVertex(v) + 3 * tol * (rnd.NextDouble() - 0.5) * surface.CachedBounds.Diagonal.Normalized);
            Run now = Certify(input, surface, d, tol);
            Assert.InRange(now.Uncertified, 1, surface.TriangleCount - 1);
            Triangle3d[] tris = input.TriangleIndices().Select(t => { var x = new Triangle3d(); input.GetTriVertices(t, ref x.V0, ref x.V1, ref x.V2); return x; }).ToArray();
            int step = Math.Max(1, surface.TriangleCount / 400), i = 0;
            foreach (int t in surface.TriangleIndices()) {
                if (i++ % step != 0) continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                surface.GetTriVertices(t, ref a, ref b, ref c);
                for (int k = 0; k < 8; ++k) {
                    double u = k < 3 ? (k == 0 ? 1 : 0) : rnd.NextDouble(), w = k < 3 ? (k == 1 ? 1 : 0) : (1 - u) * rnd.NextDouble();
                    Vector3d p = u * a + w * b + (1 - u - w) * c;
                    double sq = double.PositiveInfinity;
                    for (int j = 0; j < tris.Length; ++j) sq = Math.Min(sq, DistPoint3Triangle3.DistanceSqr(ref p, ref tris[j], out _, out _));
                    double error = Math.Abs(Math.Sqrt(sq) - Math.Abs(d));
                    Assert.True(error <= now.Per[t] + 1e-12, "triangle " + t + ": error " + error + " above its bound " + now.Per[t]);
                }
            }
        }

        // one vertex off by a little more than the tolerance, to either side: refused; by a little less: certified
        [Theory]
        [InlineData(1.05, false)] [InlineData(-1.05, false)] [InlineData(0.95, true)] [InlineData(-0.95, true)]
        public void AVertexOffByMoreThanTheTolerance_IsRefused(double off, bool certified)
        {
            DMesh3 input = Box();
            const double D = 0.25, Tol = 0.01;
            // a square 0.25 above one triangle of the box's top: exact there
            var surface = new DMesh3();
            double z = input.CachedBounds.Max.z + D;
            Vector3d m = input.GetTriCentroid(input.TriangleIndices().First(t => input.GetTriNormal(t).z > 0.9));
            int[] v = new int[4];
            for (int i = 0; i < 4; ++i) v[i] = surface.AppendVertex(new Vector3d(m.x + (i == 1 || i == 2 ? 0.4 : -0.4), m.y + (i >= 2 ? 0.4 : -0.4), z));
            surface.AppendTriangle(v[0], v[1], v[2]); surface.AppendTriangle(v[0], v[2], v[3]);
            Run flat = Certify(input, surface, D, Tol);
            Assert.Equal(0, flat.Uncertified);
            Assert.InRange(flat.Dev, 0, 1e-12);          // (from the centre alone it is just below the tolerance)
            Assert.Equal(2, flat.Evaluations);
            surface.SetVertex(v[1], surface.GetVertex(v[1]) + off * Tol * Vector3d.AxisZ);
            Run moved = Certify(input, surface, D, Tol);
            Assert.Equal(certified ? 0 : 1, moved.Uncertified);
            Assert.InRange(moved.Dev, 0.999 * Math.Abs(off) * Tol, certified ? Tol : double.PositiveInfinity);
        }

        // a triangle whose corners all have the right distance but which passes through the input between them
        [Fact]
        public void APieceThroughTheInput_IsRefused()
        {
            DMesh3 input = Box();
            AxisAlignedBox3d b = input.CachedBounds;
            const double D = 0.25;
            var surface = new DMesh3();
            surface.AppendTriangle(surface.AppendVertex(new Vector3d(b.Min.x - D, b.Center.y, b.Center.z)), surface.AppendVertex(new Vector3d(b.Max.x + D, b.Center.y - 0.5, b.Center.z)),
                surface.AppendVertex(new Vector3d(b.Max.x + D, b.Center.y + 0.5, b.Center.z)));
            foreach (double tol in new[] { 0.01, 0.2, 0.3 })
                Assert.Equal(1, Certify(input, surface, D, tol).Uncertified);
        }

        // a tolerance above the distance: the piece may touch the input, and lie on its other side, but its lowest corner is off by more than the tolerance
        [Theory]
        [InlineData(0.25, 0.25, -0.2, 0.3)]          // through the top of the box
        [InlineData(-0.02, -0.02, -0.26, 0.375)]     // inside the box, though the distance is wanted outside
        public void ACornerOnTheOtherSide_IsRefusedWithAToleranceAboveTheDistance(double z0, double z1, double z2, double tol)
        {
            DMesh3 input = Box();
            const double D = 0.25;
            Vector3d m = input.GetTriCentroid(input.TriangleIndices().First(t => input.GetTriNormal(t).z > 0.9));
            var surface = new DMesh3();
            surface.AppendTriangle(surface.AppendVertex(m + new Vector3d(-0.4, -0.4, z0)), surface.AppendVertex(m + new Vector3d(0.4, -0.4, z1)), surface.AppendVertex(m + new Vector3d(0, 0.4, z2)));
            Run now = Certify(input, surface, D, tol);
            Assert.Equal(1, now.Uncertified);
            Assert.True(now.Dev >= D - z2 - 1e-12, "bound " + now.Dev);
        }

        // a long piece among many small ones: the list of its block does not reach the small box near its end
        [Fact]
        public void APartOfTheInputNearTheEndOfALongPiece_IsSeen()
        {
            const double D = 0.25, Tol = 0.05;
            DMesh3 input = Box();
            Vector3d m = input.GetTriCentroid(input.TriangleIndices().First(t => input.GetTriNormal(t).z > 0.9)) + D * Vector3d.AxisZ;
            var surface = new DMesh3();
            Vector3d far = m + new Vector3d(1.2, 0, 0);
            surface.AppendTriangle(surface.AppendVertex(m + new Vector3d(-1.2, -0.1, 0)), surface.AppendVertex(far), surface.AppendVertex(m + new Vector3d(-1.2, 0.1, 0)));
            for (int i = 0; i < 400; ++i) {
                Vector3d q = m + new Vector3d(-0.4 + 0.02 * (i % 20), -0.4 + 0.02 * (i / 20), 0);
                surface.AppendTriangle(surface.AppendVertex(q), surface.AppendVertex(q + 0.02 * Vector3d.AxisX), surface.AppendVertex(q + 0.02 * Vector3d.AxisY));
            }
            Assert.Equal(0, Certify(input, surface, D, Tol).Uncertified);
            var small = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(far + 0.15 * Vector3d.AxisZ, 0.05 * Vector3d.One) }.Generate().MakeDMesh();
            MeshEditor.Append(input, small);
            Run now = Certify(input, surface, D, Tol);
            Assert.Contains(0, now.Bad);
            Assert.True(now.Per[0] >= 0.15 - 1e-12, "bound " + now.Per[0]);
        }

        // the side of a piece is that of its centre only where the input is closed
        [Fact]
        public void AnOpenInput_IsJudgedFromTheCentresAlone()
        {
            DMesh3 input = Box();
            input.RemoveTriangle(input.TriangleIndices().First(t => input.GetTriNormal(t).z < -0.9));
            Vector3d m = input.GetTriCentroid(input.TriangleIndices().First(t => input.GetTriNormal(t).z > 0.9)) + 0.25 * Vector3d.AxisZ;
            var surface = new DMesh3();
            surface.AppendTriangle(surface.AppendVertex(m - 0.4 * Vector3d.AxisX), surface.AppendVertex(m + 0.4 * Vector3d.AxisX), surface.AppendVertex(m + 0.4 * Vector3d.AxisY));
            Run now = Certify(input, surface, 0.25, 0.05), centres = Certify(input, surface, 0.25, 0.05, true);
            Assert.True(centres.Evaluations > 1);
            Assert.Equal(centres.Evaluations, now.Evaluations);
            Assert.Equal(centres.Per, now.Per);
        }

        [Fact]
        public void ParallelAndAgain_GiveTheSameBounds()
        {
            DMesh3 input = Solid(), surface = Offset(input, 0.15);
            foreach (double tol in new[] { 0.003, 0.03 }) {
                Run serial = Certify(input, surface, 0.15, tol), parallel = Certify(input, surface, 0.15, tol, false, true), again = Certify(input, surface, 0.15, tol, false, true);
                Assert.Equal(serial.Per, parallel.Per); Assert.Equal(serial.Per, again.Per);
                Assert.Equal(serial.Dev, parallel.Dev); Assert.Equal(serial.Uncertified, parallel.Uncertified);
            }
        }

        [Fact]
        public void InEveryFrame_TheSameIsCertified()
        {
            DMesh3 input = Solid(), surface = Offset(input, 0.15);
            const double Tol = 0.006;
            Run at = Certify(input, surface, 0.15, Tol);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 i = Invariance.Transformed(input, s), f = Invariance.Transformed(surface, s);
                Run moved = Certify(i, f, s.Scale * 0.15, s.Scale * Tol);
                if (s.IsExact) {
                    Assert.Equal(at.Uncertified, moved.Uncertified);
                    Assert.Equal(at.Per.Select(x => s.Scale * x), moved.Per);
                } else {
                    // (rounding of the coordinates can turn a triangle that is just at the tolerance)
                    Assert.InRange(moved.Uncertified, at.Uncertified - 0.01 * surface.TriangleCount, at.Uncertified + 0.01 * surface.TriangleCount);
                }
            }
        }

        // far from the origin the dot products of a gap are off by more than the pieces themselves: without the term for it some bounds are too low. All coordinates are multiples
        // of 2^-30 and the move is a power of two, so the moved meshes are exact, and the errors are measured before the move, where rounding is a million times smaller
        [Fact]
        public void FarFromTheOrigin_TheRoundingIsInTheBound()
        {
            const double Grid = 1.0 / (1 << 30), D = 0.125;
            Func<Vector3d, Vector3d> snap = p => new Vector3d(Math.Round(p.x / Grid) * Grid, Math.Round(p.y / Grid) * Grid, Math.Round(p.z / Grid) * Grid);
            var rnd = new Random(5);
            Func<Vector3d> any = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
            int certified = 0;
            for (int k = 0; k < 150; ++k) {
                Vector3d[] c = { snap(any()), snap(any()), snap(any()), snap(any()) };
                if ((c[1] - c[0]).Cross(c[2] - c[0]).Dot(c[3] - c[0]) > 0) (c[1], c[2]) = (c[2], c[1]);     // (outward: the normal of 0, 1, 2 points away from 3)
                if (Math.Abs((c[1] - c[0]).Cross(c[2] - c[0]).Dot(c[3] - c[0])) < 0.02) continue;
                var solid = new DMesh3();
                foreach (Vector3d p in c) solid.AppendVertex(p);
                solid.AppendTriangle(0, 1, 2); solid.AppendTriangle(0, 3, 1); solid.AppendTriangle(1, 3, 2); solid.AppendTriangle(2, 3, 0);
                var pieces = new DMesh3();
                foreach (Index3i t in solid.Triangles()) {
                    Vector3d a = c[t.a], b = c[t.b], e = c[t.c], n = (b - a).Cross(e - a).Normalized;
                    for (int i = 0; i < 6; ++i) {
                        Func<Vector3d> on = () => { double u = rnd.NextDouble(), v = rnd.NextDouble() * (1 - u); return snap(a + u * (b - a) + v * (e - a) + D * n); };
                        pieces.AppendTriangle(pieces.AppendVertex(on()), pieces.AppendVertex(on()), pieces.AppendVertex(on()));
                    }
                }
                var move = new Vector3d(1 << rnd.Next(4, 21), 1 << rnd.Next(4, 21), 1 << rnd.Next(4, 21));
                DMesh3 farSolid = new DMesh3(solid), farPieces = new DMesh3(pieces);
                MeshTransforms.Translate(farSolid, move);
                MeshTransforms.Translate(farPieces, move);
                Run run = Certify(farSolid, farPieces, D, 1e-4 * D);
                foreach (int t in pieces.TriangleIndices()) {
                    if (run.Bad.Contains(t)) continue;
                    ++certified;
                    var s = new Triangle3d();
                    pieces.GetTriVertices(t, ref s.V0, ref s.V1, ref s.V2);
                    foreach (Vector3d p in new[] { s.V0, s.V1, s.V2, (s.V0 + s.V1 + s.V2) / 3, (s.V0 + s.V1) / 2, (s.V1 + s.V2) / 2, (s.V2 + s.V0) / 2 }) {
                        double sq = solid.TriangleIndices().Min(o => MeshQueries.TriDistanceSqr(solid, o, p));
                        double off = Math.Abs(Math.Sqrt(sq) - D);
                        Assert.True(off <= run.Per[t] + 1e-15, $"{off} above {run.Per[t]}, moved by {move}");
                    }
                }
            }
            Assert.True(certified > 2000, certified + " certified");
        }
    }
}
