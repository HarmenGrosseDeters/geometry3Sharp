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

        // -- results that would be called near if one step of the proof were left out

        static DMesh3 Block(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }
        static DMesh3 Small(Vector3d centre, double half) { return Block(centre - half * Vector3d.One, centre + half * Vector3d.One); }

        const double Ad = 0.2, Near = 0.05;
        static MeshOffset.CrossingProof ProofNear(DMesh3 input, DMesh3 result, DMesh3 bad = null, double band = 0.8 * Near)
        {
            var proof = new MeshOffset.CrossingProof(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), bad == null ? null : new DMeshAABBTree3(bad, true), Ad, Near, band);
            Assert.True(proof.Usable);
            return proof;
        }
        static readonly Vector3d Up = Vector3d.AxisZ;
        static DMesh3 Slab(double top = 0) { return Block(new Vector3d(-3, -3, -1), new Vector3d(3, 3, top)); }
        static DMesh3 SlabOffset() { return Block(new Vector3d(-3 - Ad, -3 - Ad, -1 - Ad), new Vector3d(3 + Ad, 3 + Ad, Ad)); }

        [Fact]
        public void ACrumbBetweenTheCopies_ProvesNothing()
        {
            // (nearer to the inner copy than to the offset: a copy that is not all of the way in would lie inside it)
            DMesh3 crumb = Block(new Vector3d(-0.01, -0.01, 0.8 * Ad), new Vector3d(0.01, 0.01, 0.95 * Ad));
            Assert.False(ProofNear(Slab(), crumb).Face(Vector3d.Zero, Up, 0.5, 0));
        }

        [Fact]
        public void TheErrorOfAPiece_TakesFromTheRoomForTheInput()
        {
            const double room = 0.2 * Near;
            // (the face is at z = 0; the input stands half of the room above it)
            Assert.True(ProofNear(Slab(), SlabOffset()).Face(Vector3d.Zero, Up, 0.5, 0.9 * room));
            Assert.True(ProofNear(Slab(0.5 * room), SlabOffset()).Face(Vector3d.Zero, Up, 0.5, 0));
            Assert.False(ProofNear(Slab(0.5 * room), SlabOffset()).Face(Vector3d.Zero, Up, 0.5, 0.9 * room));
        }

        // a crumb that is not certified lies across one of the two copies, so the line between them goes through its wall once
        [Theory]
        [InlineData(0.13, 0.18)] [InlineData(0.22, 0.27)]
        public void ABadCrumb_IsLookedForAtBothCopies(double from, double to)
        {
            DMesh3 crumb = Block(new Vector3d(-0.01, -0.01, from), new Vector3d(0.01, 0.01, to));
            Assert.False(ProofNear(Slab(), crumb, crumb).Face(Vector3d.Zero, Up, 0.03, 0));
            Assert.True(ProofNear(Slab(), crumb).Face(Vector3d.Zero, Up, 0.03, 0));      // (it is the list that says no)
        }

        [Fact]
        public void AnUndecidedParity_IsNotAProof()
        {
            // a crumb between the copies, one wall of which leans over the line by 1e-6
            DMesh3 crumb = Block(new Vector3d(0, -0.013, 0.8 * Ad), new Vector3d(0.02, 0.011, 0.9 * Ad));
            foreach (int v in crumb.VertexIndices()) {
                Vector3d p = crumb.GetVertex(v);
                if (p.x < 0.01) crumb.SetVertex(v, new Vector3d(p.z > 0.85 * Ad ? 5e-7 : -5e-7, p.y, p.z));
            }
            Assert.Equal(-1, new DMeshAABBTree3(crumb, true).SegmentParity((Ad - Near) * Up, Up, 2 * Near));
            Assert.False(ProofNear(Slab(), crumb).Face(Vector3d.Zero, Up, 0.5, 0));
        }

        // a bad crumb at the end of the outer copy of an arc, or at the rim of a cap: as far from its middle as the piece reaches
        [Theory]
        [InlineData(0)] [InlineData(90)]
        public void AnArc_ReachesToItsEnds(double end)
        {
            DMesh3 input = Along(new[] { P(-1, -1), P(0, -1), P(0, 0), P(-1, 0) }), result = Along(RoundCorner(Ad));
            DMesh3 crumb = Small((Ad + Near) * Direction(end), 1e-3), both = new DMesh3(result);
            MeshEditor.Append(both, crumb);
            Func<DMesh3, DMesh3, bool> edge = (r, bad) => ProofNear(input, r, bad).Edge(Vector3d.Zero, Vector3d.AxisY, 0.01, Direction(0), Direction(90), 0.5 * Math.PI, 0);
            Assert.True(edge(result, null));
            Assert.False(edge(both, crumb));
        }

        static Vector2d[] RoundCorner(double r)
        {
            var o = new List<Vector2d> { P(-1 - r, -1 - r), P(r, -1 - r) };
            for (int k = 0; k <= 45; ++k) { Vector3d u = r * Direction(2 * k); o.Add(P(u.x, u.z)); }
            o.Add(P(-1 - r, r));
            return o.ToArray();
        }

        [Fact]
        public void ACap_ReachesToItsRim()
        {
            // a spike up to the origin; its result is a block with the top at |d|, near enough for a small cap
            var input = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(-0.02, -0.02, -1), new Vector3d(0.02, -0.02, -1), new Vector3d(0, 0.03, -1), Vector3d.Zero }) input.AppendVertex(p);
            input.AppendTriangle(0, 2, 1); input.AppendTriangle(0, 1, 3); input.AppendTriangle(1, 2, 3); input.AppendTriangle(2, 0, 3);
            Assert.True(Invariance.Volume(input) > 0);
            const double chord = 0.5;
            DMesh3 result = Block(new Vector3d(-0.5, -0.5, -1.5), new Vector3d(0.5, 0.5, 0.97 * Ad));
            // (at the rim: chord 0.96 of the cap's, in between |d| and |d| + within times it)
            double half = Math.Asin(0.5 * 0.96 * chord);
            Vector3d rim = (Ad + Near) * new Vector3d(Math.Sin(2 * half), 0, Math.Cos(2 * half));
            Assert.InRange(rim.Distance((Ad + Near) * Up), 1.05 * Ad * chord, (Ad + Near) * chord);
            DMesh3 crumb = Small(rim, 1e-3), both = new DMesh3(result);
            MeshEditor.Append(both, crumb);
            Assert.True(ProofNear(input, result).Vertex(Vector3d.Zero, Up, chord));
            Assert.False(ProofNear(input, both, crumb).Vertex(Vector3d.Zero, Up, chord));
        }

        // the tip of a pyramid that is blunt in one direction only: its directions reach far to two sides, whichever spoke comes last
        [Theory]
        [InlineData(0, 1, 2, 3)] [InlineData(1, 2, 3, 0)] [InlineData(2, 3, 0, 1)] [InlineData(3, 0, 1, 2)] [InlineData(0, 2, 1, 3)] [InlineData(3, 1, 2, 0)]
        public void ATip_IsSettledOnlyIfItsFarthestDirectionIs(params int[] order)
        {
            Vector3d[] foot = { new Vector3d(6, 1, -0.6), new Vector3d(-6, 1, -0.6), new Vector3d(-6, -1, -0.6), new Vector3d(6, -1, -0.6) };
            var input = new DMesh3();
            foreach (Vector3d p in foot) input.AppendVertex(p);
            int tip = input.AppendVertex(Vector3d.Zero), below = input.AppendVertex(-2 * Up);
            for (int i = 0; i < 4; ++i) { input.AppendTriangle(i, (i + 1) % 4, tip); input.AppendTriangle((i + 1) % 4, i, below); }
            Assert.True(input.IsClosed() && Invariance.Volume(input) > 0);
            // the normals of the faces, the farthest directions, are 0.5 to both sides of the middle
            double far = Ad * Enumerable.Range(0, 4).Max(i => foot[i].Cross(foot[(i + 1) % 4]).Normalized.Distance(Up));
            var spokes = order.Select(i => foot[i].Normalized).ToList();
            foreach (double tol in new[] { 0.9 * far, 1.1 * far }) {
                DMesh3 crumb = Small(Ad * Up, 1e-3);
                var search = new MeshOffset.PatchSearch(new DMeshAABBTree3(input, true), new DMeshAABBTree3(crumb, true), Ad, 2 * tol, tol, 0, () => false);
                Assert.Equal(tol > far, search.SettledVertex(Vector3d.Zero, spokes));
            }
        }

        // -- the pieces that cover_offset makes: every point that is missing without the proof is missing with it

        static MeshOffset.Cover Check(DMesh3 input, DMesh3 result, double d, double h, double near, bool proof, DMesh3 bad = null)
        {
            var tree = new DMeshAABBTree3(input, true);
            var badTree = bad == null || bad.TriangleCount == 0 ? null : new DMeshAABBTree3(bad, true);
            Func<DMeshAABBTree3, MeshOffset.CrossingProof> crossing = r => new MeshOffset.CrossingProof(tree, r, badTree, d, near, near * (1 - 1.0 / 1024));
            return MeshOffset.cover_offset(input, tree, result, d, h, near, true, () => false, crossing: proof ? crossing : null);
        }

        static int AssertNothingHidden(DMesh3 input, DMesh3 result, double d, double h, double near, DMesh3 bad = null)
        {
            MeshOffset.Cover all = Check(input, result, d, h, near, false, bad), with = Check(input, result, d, h, near, true, bad);
            var found = new HashSet<Vector3d>(with.Missing);
            int hidden = all.Missing.Count(p => !found.Contains(p));
            Assert.True(hidden == 0, $"{hidden} of {all.Missing.Count} missing points are not found with the proof");
            return all.Missing.Count;
        }

        // the middle of a piece of a row lies beside the slanted side of the triangle, farther from the input than the inner copy of a point on it:
        // a crumb around that copy is within the band, and holds the point where the parity is counted
        [Theory]
        [InlineData(0.7)] [InlineData(0.75)] [InlineData(0.875)]
        public void APieceWithItsMiddleBesideTheTriangle_IsNotProven(double x)
        {
            Vector3d[] top = { Vector3d.Zero, Vector3d.AxisX, new Vector3d(0.01, 0.0499, 0) };
            var input = new DMesh3();
            foreach (Vector3d p in top) input.AppendVertex(p);
            foreach (Vector3d p in top) input.AppendVertex(p - 0.5 * Up);
            input.AppendTriangle(0, 1, 2); input.AppendTriangle(3, 5, 4);
            for (int i = 0; i < 3; ++i) { int j = (i + 1) % 3; input.AppendTriangle(i, i + 3, j); input.AppendTriangle(j, i + 3, j + 3); }
            Assert.True(input.IsClosed() && Invariance.Volume(input) > 0);
            // (within the band everywhere)
            Vector3d at = new Vector3d(x, 0.5 * 0.0499, Ad - Near);
            DMesh3 crumb = Small(at, 1e-4);
            var tree = new DMeshAABBTree3(input, true);
            foreach (Vector3d p in crumb.Vertices()) Assert.InRange(Math.Sqrt(MeshQueries.TriDistanceSqr(input, tree.FindNearestTriangle(p), p)), Ad - Near * (1 - 1.0 / 1024), Ad);
            Assert.True(AssertNothingHidden(input, crumb, Ad, 0.1, Near) > 100);
        }

        // results that end somewhere: the offset of the input cut by a plane, with the triangles at the cut in the bad list
        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)]
        public void WhereTheResultEnds_NoMissingPointIsHidden(int seed)
        {
            var random = new Random(seed);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            double d = seed % 2 == 0 ? Ad : -Ad, h = 0.5 * Ad, near = 0.5 * h;
            // a prism over a triangle with one long side, whose foot lies anywhere under it: rows that begin and end elsewhere
            Vector3d[] top = { Vector3d.Zero, new Vector3d(between(2.5, 3.5), 0, 0), new Vector3d(between(0.1, 2.4), between(1.4, 1.8), 0) };
            var input = new DMesh3();
            foreach (Vector3d p in top) input.AppendVertex(p);
            foreach (Vector3d p in top) input.AppendVertex(p - 1.2 * Up);
            input.AppendTriangle(0, 1, 2); input.AppendTriangle(3, 5, 4);
            for (int i = 0; i < 3; ++i) { int j = (i + 1) % 3; input.AppendTriangle(i, i + 3, j); input.AppendTriangle(j, i + 3, j + 3); }
            MeshTransforms.Rotate(input, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(between(-1, 1), between(-1, 1), 1).Normalized, between(0, 90)));
            var whole = new MeshOffset(input, d) { RelativeCellSize = 0.5 };
            Assert.True(whole.Compute() && whole.BandCertified);
            var tree = new DMeshAABBTree3(input, true);
            int missing = 0;
            for (int k = 0; k < 6; ++k) {
                DMesh3 result = new DMesh3(whole.Result);
                AxisAlignedBox3d box = result.CachedBounds;
                Vector3d at = box.Center + new Vector3d(between(-0.3, 0.3), between(-0.2, 0.2), between(-0.2, 0.2)), n = new Vector3d(between(-1, 1), between(-1, 1), between(-1, 1)).Normalized;
                var cut = new MeshPlaneCut(result, at, n);
                Assert.True(cut.Cut() && cut.FillHoles() && result.IsClosed());
                var bad = new DMesh3(result);
                foreach (int t in result.TriangleIndices()) {
                    Vector3d a = result.GetTriVertex(t, 0), b = result.GetTriVertex(t, 1), c = result.GetTriVertex(t, 2);
                    bool cap = Math.Abs(n.Dot(a - at)) + Math.Abs(n.Dot(b - at)) + Math.Abs(n.Dot(c - at)) < 1e-9;
                    if (!cap) bad.RemoveTriangle(t);
                }
                Assert.True(bad.TriangleCount > 0);
                missing += AssertNothingHidden(input, result, d, h, near, bad);
            }
            Assert.True(missing > 1000, missing + " missing points");
        }
    }
}
