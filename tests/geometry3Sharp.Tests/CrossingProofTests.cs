using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.CrossingProof on results made to mislead it: solids with one cross section (x, z) along y, whose pieces of the offset surface are looked at around y = 0.
    /// A piece it calls proven must be near the result everywhere, measured at many points of the piece. The results are certified (within Band of the offset) where the pieces are, or named bad.
    /// </summary>
    public class CrossingProofTests
    {
        const double D = 0.3, Band = 0.01, Within = 0.1, Room = Within - Band;

        static Vector2d P(double x, double z) { return new Vector2d(x, z); }

        // the solids over these outlines (counterclockwise in x, z), from y = -5 to 5
        static DMesh3 Along(params Vector2d[][] outlines)
        {
            var m = new DMesh3();
            foreach (Vector2d[] outline in outlines) {
                var loop = new List<Vector2d>(outline);
                int n = loop.Count, first = m.MaxVertexID;
                foreach (double y in new[] { -5.0, 5.0 })
                    foreach (Vector2d p in loop) m.AppendVertex(new Vector3d(p.x, y, p.y));
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    m.AppendTriangle(first + j, first + i, first + n + j);
                    m.AppendTriangle(first + n + j, first + i, first + n + i);
                }
                var cut = new EarClip(loop);
                foreach (Index3i t in cut.Triangles) {
                    m.AppendTriangle(first + t.a, first + t.b, first + t.c);
                    m.AppendTriangle(first + n + t.a, first + n + t.c, first + n + t.b);
                }
            }
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            return m;
        }

        // ear clipping of a small outline
        sealed class EarClip
        {
            public readonly List<Index3i> Triangles = new List<Index3i>();
            public EarClip(List<Vector2d> p)
            {
                var left = Enumerable.Range(0, p.Count).ToList();
                while (left.Count > 2) {
                    int k = Enumerable.Range(0, left.Count).First(i => {
                        int a = left[(i + left.Count - 1) % left.Count], b = left[i], c = left[(i + 1) % left.Count];
                        return Side(p[a], p[b], p[c]) > 0 && left.All(q => q == a || q == b || q == c || Side(p[a], p[b], p[q]) < 0 || Side(p[b], p[c], p[q]) < 0 || Side(p[c], p[a], p[q]) < 0);
                    });
                    Triangles.Add(new Index3i(left[(k + left.Count - 1) % left.Count], left[k], left[(k + 1) % left.Count]));
                    left.RemoveAt(k);
                }
            }
            static double Side(Vector2d a, Vector2d b, Vector2d c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }
        }

        static MeshOffset.CrossingProof Proof(DMesh3 input, DMesh3 result, DMesh3 bad = null)
        {
            var proof = new MeshOffset.CrossingProof(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), bad == null ? null : new DMeshAABBTree3(bad, true), D, Within, Band);
            Assert.True(proof.Usable);
            return proof;
        }

        // proven as expected, and never where a point of the piece is farther than Within from the result
        static void AssertProven(bool expected, bool proven, DMesh3 result, IEnumerable<Vector3d> piece)
        {
            var tree = new DMeshAABBTree3(result, true);
            double far = piece.Max(p => Math.Sqrt(MeshQueries.TriDistanceSqr(result, tree.FindNearestTriangle(p), p)));
            Assert.True(!proven || far <= Within, $"proven, but a point is {far} away");
            Assert.True(expected || far > Within, $"the case shows nothing: all of the piece is within {far}");
            Assert.Equal(expected, proven);
        }

        static IEnumerable<Vector3d> OverFace(Vector3d centre, double radius)
        {
            for (int i = 0; i <= 10; ++i)
                for (int k = 0; k < 24; ++k)
                    yield return centre + 0.1 * i * radius * new Vector3d(Math.Cos(k * Math.PI / 12), Math.Sin(k * Math.PI / 12), 0) + D * Vector3d.AxisZ;
        }

        static Vector3d Direction(double degrees) { double t = degrees * MathUtil.Deg2Rad; return new Vector3d(Math.Cos(t), 0, Math.Sin(t)); }

        static readonly Vector2d[] Floor = { P(-3, -1), P(3, -1), P(3, 0), P(-3, 0) };
        static readonly Vector2d[] FloorOffset = { P(-3 - D, -1 - D), P(3 + D, -1 - D), P(3 + D, D), P(-3 - D, D) };

        [Fact]
        public void AFace_IsProven_WhereTheResultIs()
        {
            DMesh3 result = Along(FloorOffset);
            Vector3d c = new Vector3d(0.4, 0.2, 0);
            AssertProven(true, Proof(Along(Floor), result).Face(c, Vector3d.AxisZ, 1, 1e-12), result, OverFace(c, 1));
        }

        [Fact]
        public void AFace_WithoutAResult_IsNotProven()
        {
            // (the result of another part only, far away)
            DMesh3 result = Along(new[] { P(10, 0), P(11, 0), P(11, 1), P(10, 1) });
            AssertProven(false, Proof(Along(Floor), result).Face(Vector3d.Zero, Vector3d.AxisZ, 1, 1e-12), result, OverFace(Vector3d.Zero, 1));
        }

        [Fact]
        public void AFace_UnderADentOfBadTriangles_IsNotProven()
        {
            // a dent beside the middle of the piece, deeper than the inner copy
            DMesh3 result = Along(new[] { FloorOffset[0], FloorOffset[1], FloorOffset[2], P(0.7, D), P(0.7, 0.05), P(0.4, 0.05), P(0.4, D), FloorOffset[3] });
            var bad = new DMesh3(result);
            foreach (int t in result.TriangleIndices()) {
                Vector3d n = result.GetTriNormal(t), c = result.GetTriCentroid(t);
                if (!(Math.Abs(n.y) < 0.5 && c.x > 0.39 && c.x < 0.71 && c.z > 0 && c.z < D - 1e-6)) bad.RemoveTriangle(t);
            }
            Assert.Equal(6, bad.TriangleCount);
            AssertProven(false, Proof(Along(Floor), result, bad).Face(Vector3d.Zero, Vector3d.AxisZ, 1, 1e-12), result, OverFace(Vector3d.Zero, 1));
            // beside the dent it is
            Vector3d beside = new Vector3d(-1, 0, 0);
            AssertProven(true, Proof(Along(Floor), result, bad).Face(beside, Vector3d.AxisZ, 1, 1e-12), result, OverFace(beside, 1));
        }

        // a floor and a wall; the result lies in both layers, but as far out as they allow: at their corner it is 1.41 bands away from the offset
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void AFace_BesideAWall_IsProvenOnlyOutsideTheLayerOfTheWall(bool inside)
        {
            const double within = 1.2 * Band, o = D + Band;
            DMesh3 input = Along(new[] { P(-1, -1), P(3, -1), P(3, 0), P(0, 0), P(0, 3), P(-1, 3) });
            DMesh3 result = Along(new[] { P(-1 - o, -1 - o), P(3 + o, -1 - o), P(3 + o, o), P(o, o), P(o, 3 + o), P(-1 - o, 3 + o) });
            var proof = new MeshOffset.CrossingProof(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), null, D, within, Band);
            // (the piece begins a tenth of the band, or a little more than all of it, beside the offset of the wall)
            double radius = 2 * Band, x = D + radius + (inside ? 0.1 : 1.3) * Band;
            var c = new Vector3d(x, 0, 0);
            var tree = new DMeshAABBTree3(result, true);
            double far = OverFace(c, radius).Max(p => Math.Sqrt(MeshQueries.TriDistanceSqr(result, tree.FindNearestTriangle(p), p)));
            Assert.Equal(inside, far > within);
            Assert.Equal(!inside, proof.Face(c, Vector3d.AxisZ, radius, 1e-12));
        }

        // a block with its edge at the origin, and a spike beside the edge that is a little longer than Room (turned by 22.5 degrees from the middle direction).
        // The result: Band outside of the offset of both, so over the spike farther than Within from the offset of the edge
        static void EdgeWithSpike(double length, out DMesh3 input, out DMesh3 result)
        {
            Vector3d tip = length * Direction(22.5);
            Vector2d[] block = { P(-1, -1), P(0, -1), P(0, 0), P(-1, 0) }, spike = { P(-0.1, -0.06), P(-0.06, -0.1), P(tip.x, tip.z) };
            input = Along(block, spike);
            Func<Vector2d, double> distance = p => new[] { block, spike }.Min(s => Enumerable.Range(0, s.Length).Min(i => new Segment2d(s[i], s[(i + 1) % s.Length]).DistanceSquared(p)));
            var outline = new List<Vector2d> { P(-0.5, -0.5) };
            for (int k = 0; k <= 400; ++k) {
                Vector3d u = Direction(-60 + 210 * k / 400.0);
                double lo = 0.2, hi = 1;
                for (int i = 0; i < 50; ++i) {
                    double r = 0.5 * (lo + hi);
                    if (distance(P(r * u.x, r * u.z)) < (D + Band) * (D + Band)) lo = r; else hi = r;
                }
                outline.Add(P(lo * u.x, lo * u.z));
            }
            result = Along(outline.ToArray());
        }

        [Theory]
        [InlineData(0.9, true)] [InlineData(1.05, false)]
        public void AnEdge_IsProvenOnlyIfNothingStandsInItsArc(double length, bool expected)
        {
            DMesh3 input, result;
            EdgeWithSpike(length * Room, out input, out result);
            var piece = Enumerable.Range(0, 91).SelectMany(k => new[] { -0.1, 0, 0.1 }.Select(y => y * Vector3d.AxisY + D * Direction(k)));
            AssertProven(expected, Proof(input, result).Edge(Vector3d.Zero, Vector3d.AxisY, 0.1, Direction(0), Direction(90), 0.5 * Math.PI, 1e-12), result, piece);
        }

        [Fact]
        public void AVertex_IsNotProven_IfSomethingStandsInItsCap()
        {
            DMesh3 input, result;
            EdgeWithSpike(1.05 * Room, out input, out result);
            Vector3d m = Direction(45);
            AssertProven(false, Proof(input, result).Vertex(Vector3d.Zero, m, 0.45), result, OverVertex(m, 0.45));
        }

        [Fact]
        public void AVertex_IsProven_WhereTheResultIs()
        {
            // the corner of a cube, and a block with one side across the corner's middle direction at |d|
            DMesh3 input = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(-0.5 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            Vector3d m = Vector3d.One.Normalized;
            var frame = new Frame3f(Vector3d.Zero, m);
            DMesh3 result = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d((D - 2) * m, frame.X, frame.Y, frame.Z, new Vector3d(2, 2, 2)) }.Generate().MakeDMesh();
            AssertProven(true, Proof(input, result).Vertex(Vector3d.Zero, m, 0.3), result, OverVertex(m, 0.3));
        }

        static IEnumerable<Vector3d> OverVertex(Vector3d m, double radius)
        {
            for (int i = 0; i < 5000; ++i) {
                double z = 1 - (2 * i + 1) / 5000.0, t = i * Math.PI * (3 - Math.Sqrt(5)), r = Math.Sqrt(1 - z * z);
                var u = new Vector3d(r * Math.Cos(t), r * Math.Sin(t), z);
                if (u.Distance(m) <= radius) yield return D * u;
            }
        }

        // a result that ends beside the middle of the piece: the large piece is not settled, the half over the result is
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void APiece_IsNotSettledByItsMiddle(bool edge)
        {
            Vector2d[] end = { FloorOffset[0], P(0.6, FloorOffset[1].y), P(0.6, D), FloorOffset[3] };
            DMesh3 input = Along(Floor), result = Along(end), bad = new DMesh3(result);
            foreach (int t in result.TriangleIndices())
                if (result.GetTriNormal(t).x < 0.5) bad.RemoveTriangle(t);
            Assert.Equal(2, bad.TriangleCount);
            var search = new MeshOffset.PatchSearch(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), D, 2 * Within, Within, 0, () => false) { Crossing = Proof(input, result, bad) };
            Func<double, double, bool> settled = (from, to) => edge
                ? search.SettledEdge(Vector3d.Zero, Vector3d.AxisX, from, to, Vector3d.AxisZ, Vector3d.AxisZ, 0, 1e-12)
                : search.SettledFace(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, from, to, -0.1, 0.1, 1e-12);
            Assert.False(settled(-1, 1));
            Assert.True(settled(-1, 0));
        }

        // the tip of a flat pyramid: its directions lie in a small part of the sphere, which is settled if one point of the result is near
        [Fact]
        public void ABluntTip_IsSettledOnlyByAResultThere()
        {
            Vector3d[] foot = { new Vector3d(1, 1, -0.1), new Vector3d(-1, 1, -0.1), new Vector3d(-1, -1, -0.1), new Vector3d(1, -1, -0.1) };
            var input = new DMesh3();
            foreach (Vector3d p in foot) input.AppendVertex(p);
            int tip = input.AppendVertex(Vector3d.Zero), below = input.AppendVertex(-Vector3d.AxisZ);
            for (int i = 0; i < 4; ++i) { input.AppendTriangle(i, (i + 1) % 4, tip); input.AppendTriangle((i + 1) % 4, i, below); }
            Assert.True(input.IsClosed() && Invariance.Volume(input) > 0);
            foreach (bool there in new[] { true, false }) {
                DMesh3 result = Along(there ? FloorOffset : new[] { P(10, 0), P(11, 0), P(11, 1), P(10, 1) });
                var search = new MeshOffset.PatchSearch(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), D, 2 * Within, Within, 0, () => false);
                Assert.Equal(there, search.SettledVertex(Vector3d.Zero, foot.Select(p => p.Normalized).ToList()));
            }
        }
    }
}
