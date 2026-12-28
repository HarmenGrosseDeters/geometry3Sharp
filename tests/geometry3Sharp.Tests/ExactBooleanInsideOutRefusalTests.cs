using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Status = g3.ExactMeshBoolean.BooleanStatus;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean.RefuseInsideOutInputs (#4452): an operation whose result would lack the solid of an inside-out part is refused, and only such an operation: a result that is right
    /// with the inputs as given stays, bit for bit. The solids are known, so each case is judged by the volume of the result
    /// </summary>
    public class ExactBooleanInsideOutRefusalTests
    {
        static readonly Ops[] AllOps = { Ops.Union, Ops.Intersection, Ops.Difference };

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Turned(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Tetrahedron(Vector3d a, Vector3d b, Vector3d c, Vector3d top)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { a, b, c, top })
                m.AppendVertex(v);
            m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(1, 3, 0);
            m.AppendTriangle(2, 3, 1);
            m.AppendTriangle(0, 3, 2);
            return Volume(m) < 0 ? Turned(m) : m;
        }

        // each triangle with vertices of its own
        static DMesh3 Loose(DMesh3 m)
        {
            var loose = new DMesh3();
            foreach (Index3i t in m.Triangles())
                loose.AppendTriangle(loose.AppendVertex(m.GetVertex(t.a)), loose.AppendVertex(m.GetVertex(t.b)), loose.AppendVertex(m.GetVertex(t.c)));
            return loose;
        }

        // without its triangles in the plane z
        static DMesh3 Open(DMesh3 m, double z)
        {
            foreach (int t in m.TriangleIndices().ToArray())
                if (new[] { m.GetTriangle(t).a, m.GetTriangle(t).b, m.GetTriangle(t).c }.All(v => m.GetVertex(v).z == z))
                    m.RemoveTriangle(t, false, false);
            return m;
        }

        // the prism from z = 0 to height over a polygon that may cross itself (its caps are fans, whose triangles may overlap)
        static DMesh3 Prism(double height, params Vector2d[] polygon)
        {
            var m = new DMesh3();
            int n = polygon.Length;
            foreach (double z in new[] { 0, height })
                foreach (Vector2d p in polygon)
                    m.AppendVertex(new Vector3d(p.x, p.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            for (int i = 1; i + 1 < n; ++i) {
                m.AppendTriangle(0, i + 1, i);
                m.AppendTriangle(n, n + i, n + i + 1);
            }
            Assert.True(m.IsClosed());
            return m;
        }

        // a square with a corner drawn out across itself: a loop of area 16 counterclockwise and one of area 0.5 clockwise
        static DMesh3 Fold(double height)
        {
            return Prism(height, new Vector2d(-1, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4), new Vector2d(0, -1));
        }

        static double Volume(DMesh3 m)
        {
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        }

        // the operation answers right (the volume want, and the result of the option switched off bit for bit), or it is refused where the inputs as given give another volume
        static void AssertRefusedWhereWrong(DMesh3 a, DMesh3 b, Ops op, double want, bool refused, string name)
        {
            var given = new ExactMeshBoolean(a, b, op) { RefuseInsideOutInputs = false };
            Assert.True(given.Compute(), name + ": " + given.Error);
            bool right = Math.Abs(Volume(given.Result) - want) < 1e-9;
            Assert.True(right == !refused, $"{name}: the case is not what it says, volume {Volume(given.Result)} for {want}");
            var x = new ExactMeshBoolean(a, b, op);
            Assert.True(x.RefuseInsideOutInputs);
            Assert.Equal(right, x.Compute());
            if (right) {
                Assert.Equal(Status.Success, x.Status);
                Assert.Equal("", Invariance.Difference(given.Result, x.Result));
            } else {
                Assert.Equal(Status.InsideOutInput, x.Status);
                Assert.Null(x.Result);
                Assert.Contains("DMesh3.ReverseOrientation", x.Error);
                Assert.Contains("SolidBooleanPipeline", x.Error);
            }
        }

        // name, A, B, the volumes of A + B, A * B, A - B of the solids meant, and which of the three are refused
        static IEnumerable<(string name, DMesh3 a, DMesh3 b, double[] want, string refused)> Table()
        {
            DMesh3 A = Box(0, 0, 0, 4, 4, 4), B = Box(2, 2, 2, 6, 6, 6), far = Box(10, 0, 0, 11, 1, 1), hollow = Turned(Box(1, 1, 1, 2, 2, 2)), inHollow = Box(1.2, 1.2, 1.2, 1.8, 1.8, 1.8);
            double body = 0.6 * 0.6 * 0.6;
            yield return ("both right", A, B, new[] { 120.0, 8, 56 }, "");
            yield return ("A turned", Turned(A), B, new[] { 120.0, 8, 56 }, "UID");
            yield return ("B turned", A, Turned(B), new[] { 120.0, 8, 56 }, "UID");
            yield return ("both turned", Turned(A), Turned(B), new[] { 120.0, 8, 56 }, "UID");
            yield return ("the same box turned", A, Turned(A), new[] { 64.0, 64, 0 }, "ID");
            yield return ("A turned, stored twice", Join(Turned(A), Turned(A)), B, new[] { 120.0, 8, 56 }, "UID");
            // (every edge has four triangles, and no triangle has a neighbour by its vertices)
            yield return ("A turned, stored as loose triangles", Loose(Turned(A)), B, new[] { 120.0, 8, 56 }, "UID");
            // (the two boxes of the first input have an edge in common, so that edge has four triangles)
            yield return ("A and a smaller turned box at its edge, stored as loose triangles", Join(Loose(A), Loose(Turned(Box(4, 4, 0, 6, 6, 4)))), B, new[] { 128.0, 16, 64 }, "UID");
            // (a whole face in common: two parts by their own vertices)
            yield return ("A and a turned box on its top", Join(A, Turned(Box(0, 0, 4, 4, 4, 6))), B, new[] { 144.0, 16, 80 }, "UID");
            yield return ("A turned, stored twice as loose triangles", Join(Loose(Turned(A)), Loose(Turned(A))), B, new[] { 120.0, 8, 56 }, "UID");
            yield return ("wall of a hollow", Join(A, hollow), B, new[] { 119.0, 8, 55 }, "");
            yield return ("body in a hollow", Join(A, hollow, inHollow), B, new[] { 119 + body, 8, 55 + body }, "");
            yield return ("turned body in a hollow", Join(A, hollow, Turned(inHollow)), B, new[] { 119 + body, 8, 55 + body }, "UD");
            // (a hollow that opens to the outside: its wall sticks out of the solid by 0.25; the box after it is turned, a quarter of it lies in A)
            yield return ("wall of a pocket", Join(A, Turned(Box(0.5, 0.5, 1, 1.5, 1.5, 4.25))), B, new[] { 117.0, 8, 53 }, "");
            // (its wall in two open pieces, that are closed together only; the upper one sticks out for the most part, and a small box touches it along an edge)
            yield return ("wall of a pocket in two pieces", Join(A, Turned(Open(Box(0.5, 0.5, 1, 1.5, 1.5, 3.875), 3.875)), Turned(Open(Box(0.5, 0.5, 3.875, 1.5, 1.5, 4.25), 3.875)), Box(1.5, 1.5, 3.875, 1.75, 1.75, 4.25)), B, new[] { 117.015625, 8, 53.015625 }, "");
            // (three of its four triangles begin at the tip, once turned, which sticks out by a seventh of its height)
            double tip = 0.5 * 3.5 / 3 * (1 - 1.0 / 343);
            DMesh3 pointed = Turned(Tetrahedron(new Vector3d(0.5, 0.5, 1), new Vector3d(1.5, 0.5, 1), new Vector3d(1, 1.5, 1), new Vector3d(1, 1, 4.5)));
            yield return ("wall of a pocket with a tip", Join(A, pointed), B, new[] { 120 - tip, 8, 56 - tip }, "");
            // (that wall sticks out into a turned box above: the box above is lost, but nothing of both was to be had)
            DMesh3 pocket = Join(A, Turned(Box(0.5, 0.5, 1, 1.5, 1.5, 4.25))), above = Box(0, 0, 4.125, 2, 2, 5);
            yield return ("wall of a pocket within a turned box", Turned(above), pocket, new[] { 64.5, 0, 3.5 }, "UD");
            yield return ("the same, the pocket first", pocket, Turned(above), new[] { 64.5, 0, 61 }, "U");
            yield return ("turned box partly in A", Join(A, Turned(Box(3.5, 0.5, 0.5, 5.5, 1.5, 1.5))), B, new[] { 121.5, 8, 57.5 }, "UD");
            yield return ("two hollows that overlap", Join(A, Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)), Turned(Box(1, 1, 1, 1.75, 1.75, 1.75))), B, new[] { 120 - 1.296875, 8, 56 - 1.296875 }, "");
            // (the small box cuts the wall of the hollow and lies within the turned box, whose own triangles it does not meet)
            yield return ("within a turned box with a hollow", Box(1.5, 1.5, 1.5, 2.5, 2.5, 2.5), Turned(Join(A, hollow)), new[] { 63.125, 0.875, 0.125 }, "UID");
            yield return ("turned part elsewhere", Join(A, Turned(far)), B, new[] { 121.0, 8, 57 }, "UD");
            yield return ("tool with a turned part elsewhere", A, Join(B, Turned(far)), new[] { 121.0, 8, 56 }, "U");
            yield return ("tool with a turned part in A", A, Join(B, Turned(Box(0.5, 0.5, 0.5, 1, 1, 1))), new[] { 120, 8.125, 55.875 }, "ID");
            yield return ("turned box that touches along an edge", Join(A, Turned(Box(4, 4, 0, 5, 5, 4))), Box(-3, 0, 0, -1, 1, 1), new[] { 70.0, 0, 68 }, "UD");
            // (no triangle of the turned box lies where the difference and the intersection change)
            yield return ("within a turned box", Box(1, 1, 1, 2, 2, 2), Join(Turned(A), Box(10, 0, 0, 14, 4, 4), Turned(Box(11, 1, 1, 12, 2, 2))), new[] { 127.0, 1, 0 }, "UID");
            yield return ("flat part", Join(A, Box(10, 0, 0, 11, 1, 0)), B, new[] { 120.0, 8, 56 }, "");
            yield return ("a surface that crosses itself", Fold(1), Box(-0.9, -0.9, -1, 5, 5, 0.5), new[] { 5.9 * 5.9 * 1.5 + 16 * 0.5, 8, 8 }, "");
            yield return ("that surface beside a turned part", Join(Fold(1), Turned(far)), Box(-0.9, -0.9, -1, 5, 5, 0.5), new[] { 5.9 * 5.9 * 1.5 + 16 * 0.5 + 1, 8, 9 }, "UD");
            // (the turned L has the clockwise loop in its box but not within it, and lies outside the other solid)
            DMesh3 L = Prism(1, new Vector2d(-1.5, -1.5), new Vector2d(-1.5, 5), new Vector2d(-2, 5), new Vector2d(-2, -2), new Vector2d(5, -2), new Vector2d(5, -1.5));
            yield return ("that surface within the box of a turned part", Join(Fold(1), Turned(L)), Box(-0.9, -0.9, -1, 5, 5, 0.5), new[] { 5.9 * 5.9 * 1.5 + 16 * 0.5 + 6.75, 8, 14.75 }, "UD");
            yield return ("turned speck", Join(A, Turned(Box(10, 0, 0, 10 + 1e-4, 1e-4, 1e-4))), B, new[] { 120.0, 8, 56 }, "");
            yield return ("that surface turned", Turned(Fold(1)), Box(1, 1, -1, 5, 5, 0.5), new[] { 24 + 16 - 4.5, 4.5, 11.5 }, "UID");
        }

        [Fact]
        public void RefusedWhereTheResultLacksASolid_AndNowhereElse()
        {
            foreach (var (name, a, b, want, refused) in Table())
                for (int i = 0; i < 3; ++i)
                    AssertRefusedWhereWrong(a, b, AllOps[i], want[i], refused.Contains("UID"[i]), name + ", " + AllOps[i]);
        }

        // A turned part below what the rounding may do to the surface is no loss to speak of beside a larger solid; as the whole input it is
        [Fact]
        public void APartThinnerThanTheRoundingLimit_CountsOnlyWhereItIsTheInput()
        {
            DMesh3 A = Box(0, 0, 0, 4, 4, 4), B = Box(2, 2, 2, 6, 6, 6);
            DMesh3 speck = Turned(Box(10, 0, 0, 10 + 1e-6, 1e-6, 1e-6)), plate = Turned(Box(10, 0, 0, 14, 4, 1e-6)), thicker = Turned(Box(10, 0, 0, 14, 4, 1e-2));
            foreach (DMesh3 part in new[] { speck, plate }) {
                var kept = new ExactMeshBoolean(Join(A, part), B, Ops.Union);
                Assert.True(kept.Compute(), kept.Error);
                Assert.Equal(120, Volume(kept.Result), 4);
                var alone = new ExactMeshBoolean(part, B, Ops.Union);
                Assert.False(alone.Compute());
                Assert.Equal(Status.InsideOutInput, alone.Status);
            }
            // (what is small is measured by what the parts enclose, not by the material: a box that is all hollow but for 1e-4)
            var shell = new ExactMeshBoolean(Join(A, Turned(Box(1e-4, 1e-4, 1e-4, 4 - 1e-4, 4 - 1e-4, 4 - 1e-4)), plate), Box(20, 0, 0, 21, 1, 1), Ops.Union);
            Assert.True(shell.Compute(), shell.Error);
            // (also where something else of the input has a negative winding number: the wall of a pocket that sticks out of the solid by 0.25)
            DMesh3 pocket = Turned(Box(0.5, 0.5, 1, 1.5, 1.5, 4.25));
            var both = new ExactMeshBoolean(Join(A, pocket, plate), B, Ops.Union);
            Assert.True(both.Compute(), both.Error);
            Assert.False(new ExactMeshBoolean(Join(A, pocket, thicker), B, Ops.Union).Compute());
            var refused = new ExactMeshBoolean(Join(A, thicker), B, Ops.Union);
            Assert.False(refused.Compute());
            Assert.Equal(Status.InsideOutInput, refused.Status);
            // (thin parts that make up a good part of their input count too)
            var plates = new ExactMeshBoolean(Join(Turned(Box(0, 0, 0, 4, 4, 1e-6)), Box(10, 0, 0, 14, 4, 1e-6)), B, Ops.Union);
            Assert.False(plates.Compute());
            Assert.Equal(Status.InsideOutInput, plates.Status);
        }

        // which way round a part is that is thinner than its coordinates resolve, is rounding: a plate of one unit in the last place, far from the origin
        [Fact]
        public void APartThinnerThanItsCoordinatesResolve_IsNotRefused()
        {
            const double far = 1L << 30, thin = 1.0 / (1 << 22);
            DMesh3 plate = Turned(Box(0, 0, 0, 1, 1, thin)), block = Box(2, 0, 0, 3, 1, 1);
            var near = new ExactMeshBoolean(plate, block, Ops.Union);
            Assert.False(near.Compute());
            Assert.Equal(Status.InsideOutInput, near.Status);
            foreach (DMesh3 m in new[] { plate, block })
                MeshTransforms.Translate(m, new Vector3d(far, far, far));
            Assert.Equal(thin, plate.CachedBounds.Depth);
            var away = new ExactMeshBoolean(plate, block, Ops.Union);
            Assert.True(away.Compute(), away.Error);
            Assert.Equal(1, Volume(away.Result), 6);
            // (128 times that is a plate)
            var resolved = new ExactMeshBoolean(Turned(Box(far, far, far, far + 1, far + 1, far + 128 * thin)), block, Ops.Union);
            Assert.False(resolved.Compute());
            Assert.Equal(Status.InsideOutInput, resolved.Status);
        }

        [Fact]
        public void TheErrorNamesTheInputsAndHowManyParts()
        {
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = Box(3, 0, 0, 4, 1, 1), c = Box(6, 0, 0, 7, 1, 1), d = Box(9, 0, 0, 10, 1, 1);
            var op = new ExactMeshBoolean(new[] { a, Turned(Join(b, c)), d, Join(Box(0, 5, 0, 1, 6, 1), Turned(Box(3, 5, 0, 4, 6, 1))) }, Ops.Union);
            Assert.False(op.Compute());
            Assert.Equal(Status.InsideOutInput, op.Status);
            Assert.StartsWith("input mesh 1 is stored inside out (2 closed parts of it enclose a negative volume); input mesh 3 is stored inside out (a closed part of it encloses a negative volume), ", op.Error);
            Assert.Contains("RefuseInsideOutInputs = false", op.Error);
            // (the wall of a hollow encloses a negative volume too, but is not counted, also where no triangle of the input lies in the changed region)
            var (_, inner, outer, _, _) = Table().First(x => x.name == "within a turned box");
            foreach (Ops o in AllOps) {
                op = new ExactMeshBoolean(inner, outer, o);
                Assert.False(op.Compute());
                Assert.StartsWith("input mesh 1 is stored inside out (a closed part of it encloses a negative volume), ", op.Error);
            }
            // (a turned part is counted once, also beside one that is closed by position only and touches it along an edge)
            op = new ExactMeshBoolean(Join(Turned(b), Loose(Box(4, 1, 0, 4.5, 1.5, 1))), d, Ops.Union);
            Assert.False(op.Compute());
            Assert.StartsWith("input mesh 0 is stored inside out (a closed part of it encloses a negative volume), ", op.Error);
            // (nor is a right part within a turned one, although the winding number in front of it is negative)
            op = new ExactMeshBoolean(Join(Turned(Box(0, 0, 0, 4, 4, 4)), Box(1, 1, 1, 2, 2, 2)), Box(10, 0, 0, 11, 1, 1), Ops.Union);
            Assert.False(op.Compute());
            Assert.StartsWith("input mesh 0 is stored inside out (a closed part of it encloses a negative volume), ", op.Error);
        }

        // Every triangle of the turned copy lies on one of the other input, which stands for both
        [Fact]
        public void ATurnedCopyOfTheOtherInput_IsRefused()
        {
            var r = new Random(4452);
            Func<Vector3d> next = () => new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
            for (int i = 0; i < 40; ++i) {
                DMesh3 a = Tetrahedron(next(), next(), next(), next());
                var op = new ExactMeshBoolean(a, Turned(a), Ops.Intersection);
                Assert.False(op.Compute(), "tetrahedron " + i);
                Assert.Equal(Status.InsideOutInput, op.Status);
            }
        }

        // Faces that touch, or a tip on a face, but for the last digits: the region that both have is as small as those, and nothing is lost
        [Fact]
        public void ATurnedBoxThatTouchesTheOther_LosesNothingInTheIntersection()
        {
            var r = new Random(4452);
            for (int i = 0; i < 60; ++i) {
                var turn = new Quaterniond(new Vector3d(r.NextDouble(), r.NextDouble(), 1).Normalized, 360 * r.NextDouble());
                var by = new Vector3d(1000 * r.NextDouble(), 1000 * r.NextDouble(), 0);
                DMesh3 a = Turned(Join(Box(0, 2, 3, 4, 4, 5), Box(3, 2, 1, 7, 3, 3))), box = Box(1, 3, 1, 4, 4, 3);
                DMesh3 tip = Tetrahedron(new Vector3d(0, 2, 7), new Vector3d(3, 2, 7), new Vector3d(1, 4, 7), new Vector3d(1.1, 2.7, 5));
                foreach (DMesh3 m in new[] { a, box, tip })
                    foreach (int v in m.VertexIndices())
                        m.SetVertex(v, turn * m.GetVertex(v) + by);
                foreach (DMesh3 b in new[] { box, tip }) {
                    var op = new ExactMeshBoolean(a, b, Ops.Intersection);
                    Assert.True(op.Compute(), "position " + i + ": " + op.Error);
                    Assert.True(Math.Abs(Volume(op.Result)) < 1e-10);
                }
            }
        }

        // Edges that touch but for the last digits: the region that both have is a needle, whose volume and area are both only rounding
        [Fact]
        public void ATurnedBoxThatTouchesTheOtherAlongAnEdge_IsNotRefused()
        {
            var r = new Random(4490);
            for (int i = 0; i < 100; ++i) {
                var turn = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble()).Normalized, 360 * r.NextDouble());
                DMesh3 a = Box(0, 0, 0, 2, 2, 2), b = Turned(Box(2, 2, 0, 4, 4, 3));
                foreach (DMesh3 m in new[] { a, b })
                    MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                foreach (Ops o in new[] { Ops.Intersection, Ops.Difference }) {
                    var op = new ExactMeshBoolean(a, b, o);
                    Assert.True(op.Compute(), "position " + i + ", " + o + ": " + op.Error);
                    Assert.Equal(o == Ops.Difference ? 8 : 0, Volume(op.Result), 9);
                }
            }
        }

        // The region between two faces that touch but for the last digits is closed, but on a part of its boundary only the wall of the other input's hollow has a negative number
        [Fact]
        public void ATurnedPartThatTouchesTheOtherInputByAFace_IsNotRefused()
        {
            var r = new Random(4490);
            for (int i = 0; i < 60; ++i) {
                var turn = new Quaterniond(new Vector3d(r.NextDouble(), r.NextDouble(), 1).Normalized, 360 * r.NextDouble());
                DMesh3 a = Join(Box(2, 2, 1, 9, 8, 8), Turned(Box(2, 3, 3, 8, 7, 7)));
                DMesh3 b = Join(Loose(Box(2, 6, 1, 3, 7, 5)), Loose(Box(4, 6, 3, 8, 8, 5)), Loose(Turned(Box(0, 6, 4, 2, 9, 7))));
                foreach (DMesh3 m in new[] { a, b })
                    MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                var op = new ExactMeshBoolean(a, b, Ops.Difference);
                Assert.True(op.Compute(), "position " + i + ": " + op.Error);
                // (294 without the hollow of 96 and without what the right boxes take from the wall: 2 of the first, 8 of the second)
                Assert.Equal(188, Volume(op.Result), 4);
            }
        }

        // A region thinner than the rounding may move the surface (2e-6 of the size here) is no loss to speak of, unless the turned solid is about as thin
        [Fact]
        public void AThinOverlapWithATurnedPart_CountsOnlyBesideAThinSolid()
        {
            foreach (var (overlap, thickness, refused) in new[] { (1e-7, 4.0, false), (1e-3, 4.0, true), (1e-7, 1e-5, true) }) {
                var op = new ExactMeshBoolean(Box(0, 0, 0, 4, 4, 4), Turned(Box(0, 0, 4 - overlap, 4, 4, 4 - overlap + thickness)), Ops.Intersection);
                Assert.True(op.Compute() != refused, "overlap " + overlap + ", thickness " + thickness + ": " + op.Error);
                Assert.Equal(refused ? Status.InsideOutInput : Status.Success, op.Status);
            }
            // (what lies within the region doesn't make it thinner: the other input is ten plates that overlap each other)
            const double h = 4e-4;
            var plates = new DMesh3[10];
            for (int i = 0; i < plates.Length; ++i)
                plates[i] = Box(-1, -1, (i - 0.25) * h / 10, 5, 5, (i + 1.25) * h / 10);
            var within = new ExactMeshBoolean(Join(Box(10, 0, 0, 14, 4, 4), Turned(Box(0, 0, 0, 4, 4, h))), Join(plates), Ops.Intersection);
            Assert.False(within.Compute());
            Assert.Equal(Status.InsideOutInput, within.Status);
        }

        // A turned crumb that hangs on the surface by an edge (two real models have one of 4 or 6 triangles) is not worth a refusal. One that stands alone is, and so is one that hangs on such a
        // crumb only, and one that is larger or longer, though it is less than a millionth of the volume
        [Fact]
        public void ATurnedCrumbThatHangsOnTheSurface_IsNotRefused()
        {
            // (A: a cube and a smaller box whose edges are short enough for a crumb; all coordinates in 1/8, so that common edges are equal by position)
            DMesh3 cube = Box(0, 0, 0, 100, 100, 100), small = Box(101, 0, 0, 101.25, 0.25, 0.25), unit = Box(101, 0, 0, 102, 1, 1), B = Box(98, 98, 98, 120, 120, 120);
            Func<double, DMesh3> crumb = x => Turned(Tetrahedron(new Vector3d(x, 0.25, 0), new Vector3d(x + 0.125, 0.25, 0.125), new Vector3d(x, 0.25, 0.25), new Vector3d(x, 0.375, 0.125)));
            // (its first edge is the one of the crumb at 101.25 that is farthest from the box)
            DMesh3 besideIt = Turned(Tetrahedron(new Vector3d(101.375, 0.25, 0.125), new Vector3d(101.25, 0.375, 0.125), new Vector3d(101.375, 0.375, 0.25), new Vector3d(101.375, 0.375, 0)));
            foreach (var (name, parts, refused) in new[] {
                ("on an edge", new[] { cube, small, crumb(101.25) }, false),
                ("alone", new[] { cube, small, crumb(103) }, true),
                ("on an edge, and another on this one", new[] { cube, small, crumb(101.25), besideIt }, false),
                ("the same in the other order", new[] { cube, small, besideIt, crumb(101.25) }, false),
                ("two on each other", new[] { cube, crumb(101.25), besideIt }, true),
                ("a hundredth of the length", new[] { cube, unit, Turned(Box(102, 0, 1, 103, 1, 1.875)) }, true),
                ("long, but thin", new[] { cube, Turned(Tetrahedron(new Vector3d(100, 100, 0), new Vector3d(100.1, 100, 50), new Vector3d(100, 100, 100), new Vector3d(100, 100.1, 50))) }, true),
                ("short, but a fiftieth of the volume", new[] { Box(0, 0, 0, 0.25, 0.25, 0.25), small, crumb(101.25) }, true),
                ("short, but a ten-thousandth of the volume", new[] { Box(0, 0, 0, 2, 2, 2), small, crumb(101.25) }, true),
                ("a crumb beside a box as small", new[] { small, crumb(101.25) }, true) })
                foreach (DMesh3 a in new[] { Join(parts), Loose(Join(parts)) }) {
                    var op = new ExactMeshBoolean(a, B, Ops.Union);
                    Assert.True(op.Compute() != refused, name + ": " + op.Error);
                    Assert.Equal(refused ? Status.InsideOutInput : Status.Success, op.Status);
                }
            // (the length is that of its own input, not of a first one 100 times larger)
            var second = new ExactMeshBoolean(Box(-20000, 0, 0, -10000, 10000, 10000), Join(cube, unit, Turned(Box(102, 0, 1, 103, 1, 1.875))), Ops.Union);
            Assert.False(second.Compute());
            Assert.Equal(Status.InsideOutInput, second.Status);
            Assert.StartsWith("input mesh 1 ", second.Error);
            // (and standing on the whole top of the other)
            var onTop = new ExactMeshBoolean(Join(cube, unit, Turned(Box(101, 0, 1, 102, 1, 1.875))), B, Ops.Union);
            Assert.False(onTop.Compute());
            Assert.Equal(Status.InsideOutInput, onTop.Status);
        }

        // The crumbs are found in one pass over the mesh
        [Fact]
        public void ManyTurnedCrumbs_AreFoundInOnePass()
        {
            DMesh3 A = Box(0, 0, 0, 100, 100, 100);
            const int n = 400;
            for (int i = 0; i < n; ++i) {
                double y = 0.25 * i;
                MeshEditor.Append(A, Box(101, y, 0, 101.125, y + 0.125, 0.125));
                MeshEditor.Append(A, Turned(Box(101, y, 0.125, 101.125, y + 0.125, 0.25)));
            }
            var op = new ExactMeshBoolean(A, Box(98, 98, 98, 120, 120, 120), Ops.Union);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(3 * A.TriangleCount, op.CrumbEdgesAsked);
        }

        [Fact]
        public void InputsThatLoseTheResultOnlyTogether_AreAllNamed()
        {
            DMesh3[] turned = { Turned(Box(0, 0, 0, 4, 4, 4)), Turned(Box(1, 1, 1, 5, 5, 5)), Turned(Box(2, 2, 2, 6, 6, 6)) };
            var op = new ExactMeshBoolean(turned, Ops.Intersection);
            Assert.False(op.Compute());
            for (int m = 0; m < 3; ++m)
                Assert.Contains("input mesh " + m + " is stored inside out (a closed part of it encloses", op.Error);
            // (on the faces of a right box in the same place: there the other two are negative behind the face only)
            DMesh3 box = Box(0, 0, 0, 4, 4, 4);
            op = new ExactMeshBoolean(new[] { box, Turned(box), Turned(box) }, Ops.Intersection);
            Assert.False(op.Compute());
            Assert.StartsWith("input mesh 1 is stored inside out (a closed part of it encloses a negative volume); input mesh 2 is stored inside out (", op.Error);
        }

        [Fact]
        public void BesideAnEmptyInputAndAlone_ATurnedInputIsRefused()
        {
            DMesh3 turned = Turned(Box(0, 0, 0, 1, 1, 1)), empty = new DMesh3();
            foreach (DMesh3[] inputs in new[] { new[] { turned }, new[] { turned, empty }, new[] { empty, turned }, new[] { empty, turned, empty } }) {
                var op = new ExactMeshBoolean(inputs, Ops.Union);
                Assert.False(op.Compute());
                Assert.Equal(Status.InsideOutInput, op.Status);
                Assert.Contains("input mesh " + Array.IndexOf(inputs, turned) + " ", op.Error);
            }
            var nothing = new ExactMeshBoolean(empty, turned, Ops.Difference);
            Assert.True(nothing.Compute(), nothing.Error);
            Assert.Equal(0, nothing.Result.TriangleCount);
        }

        [Fact]
        public void OneInstance_RefusedThenAsGivenThenRefusedThenOtherInputs()
        {
            DMesh3 A = Box(0, 0, 0, 4, 4, 4), B = Box(2, 2, 2, 6, 6, 6);
            var op = new ExactMeshBoolean(Turned(A), B, Ops.Union);
            Assert.False(op.Compute());
            string first = op.Error;
            op.RefuseInsideOutInputs = false;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(64, Volume(op.Result), 9);
            Assert.True(string.IsNullOrEmpty(op.Error));
            op.RefuseInsideOutInputs = true;
            Assert.False(op.Compute());
            Assert.Equal((Status.InsideOutInput, first), (op.Status, op.Error));
            Assert.Null(op.Result);
            op.MeshA = A;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(120, Volume(op.Result), 9);
        }

        [Fact]
        public void ARefusedRunKeepsNoClassification_AlsoWithoutMeshOutput()
        {
            DMesh3 A = Box(0, 0, 0, 4, 4, 4), B = Box(2, 2, 2, 6, 6, 6);
            foreach (bool skip in new[] { false, true }) {
                var op = new ExactMeshBoolean(A, Turned(B), Ops.Difference) { RetainClassification = true, SkipMeshOutput = skip, CountInsideOutCells = true };
                Assert.False(op.Compute());
                Assert.Equal(Status.InsideOutInput, op.Status);
                Assert.Null(op.Result);
                Assert.Null(op.CertificateKeep);
                Assert.Null(op.StacksPerPiece);
                Assert.Equal(1, op.InsideOutCells);
            }
        }

        // The question leaves the winding numbers as they were, also of an input that is negative on both sides of a piece: an open box within the clockwise loop of a surface that
        // crosses itself keeps its effect
        [Fact]
        public void TheQuestionLeavesTheEffectOfAnOpenInputAsItIs()
        {
            DMesh3 A = Fold(1), B = Box(-0.4, -0.4, 0.3, -0.1, -0.1, 0.7);
            B.RemoveTriangle(0);
            foreach (Ops op in AllOps) {
                var asked = new ExactMeshBoolean(A, B, op) { AllowOpenMeshes = true };
                var given = new ExactMeshBoolean(A, B, op) { AllowOpenMeshes = true, RefuseInsideOutInputs = false };
                Assert.True(asked.Compute(), op + ": " + asked.Error);
                Assert.True(given.Compute(), op + ": " + given.Error);
                Assert.Equal(given.OpenInputsWithoutEffect, asked.OpenInputsWithoutEffect);
                Assert.Equal(given.Result.TriangleCount, asked.Result.TriangleCount);
                if (op == Ops.Union)
                    Assert.Empty(asked.OpenInputsWithoutEffect);
            }
        }

        // A predicate reads the winding numbers itself, so a negative one may be what it asks for; a single mesh is repaired by Resolve as before
        [Fact]
        public void APredicateAndResolve_TakeTheInputsAsGiven()
        {
            DMesh3 A = Turned(Box(0, 0, 0, 4, 4, 4)), B = Box(2, 2, 2, 6, 6, 6);
            var op = new ExactMeshBoolean(new[] { A, B }, w => w[0] < 0 || w[1] > 0);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(120, Volume(op.Result), 9);
            DMesh3 resolved = ExactMeshBoolean.Resolve(A);
            Assert.NotNull(resolved);
            Assert.Equal(0, resolved.TriangleCount);
        }

        [Fact]
        public void TheEachMethodsAndTheUnion_RefuseToo_AndThePipelineRepairs()
        {
            DMesh3 A = Box(0, 0, 0, 4, 4, 4), B = Box(2, 2, 2, 6, 6, 6);
            var status = new Status[2];
            DMesh3[] results = ExactMeshBoolean.DifferenceEach(A, new List<DMesh3> { B, Turned(B) }, null, status);
            Assert.Equal(new[] { Status.Success, Status.InsideOutInput }, status);
            Assert.Equal(56, Volume(results[0]), 9);
            Assert.Null(results[1]);
            Assert.Null(ExactMeshBoolean.Union(new[] { A, Turned(B) }));
            // (what Error points to)
            var pipeline = new SolidBooleanPipeline(new List<DMesh3> { A, Turned(B) }, Ops.Difference);
            Assert.True(pipeline.Compute(), pipeline.Error);
            Assert.Equal(56, Volume(pipeline.Result), 9);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheAnswerIsTheSameInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (var (name, a, b, want, refused) in Table()) {
                // (coordinates that are not exact in the frame would make the shared edge of the two boxes and the flat part others)
                if (s.IsExact == false && (name.StartsWith("turned box that touches") || name == "flat part"))
                    continue;
                for (int i = 0; i < 3; ++i) {
                    var here = new ExactMeshBoolean(a, b, AllOps[i]);
                    here.Compute();
                    var there = new ExactMeshBoolean(Invariance.Transformed(a, s), Invariance.Transformed(b, s), AllOps[i]);
                    there.Compute();
                    Assert.True((here.Status, here.Error) == (there.Status, there.Error), $"{name}, {AllOps[i]}: {here.Status} {here.Error}, in the frame {there.Status} {there.Error}");
                    if (here.Status == Status.Success && s.IsExact)
                        Assert.Equal("", Invariance.Difference(here.Result, Invariance.MappedBack(there.Result, s)));
                }
            }
        }

        // (volumes of such inputs leave the range of a double)
        [Theory]
        [InlineData(-400)]
        [InlineData(400)]
        public void TheAnswerIsTheSame_ForVeryLargeAndVerySmallInputs(int exponent)
        {
            var s = new Similarity("scale 2^" + exponent, Math.Pow(2, exponent), Matrix3d.Identity, Vector3d.Zero);
            foreach (var (name, a, b, want, refused) in Table())
                for (int i = 0; i < 3; ++i) {
                    var there = new ExactMeshBoolean(Invariance.Transformed(a, s), Invariance.Transformed(b, s), AllOps[i]);
                    there.Compute();
                    Assert.True(there.Status == (refused.Contains("UID"[i]) ? Status.InsideOutInput : Status.Success), $"{name}, {AllOps[i]}: {there.Status} {there.Error}");
                }
            // (the size is not that of an empty input)
            var alone = new ExactMeshBoolean(new DMesh3(), Invariance.Transformed(Turned(Box(0, 0, 0, 4, 4, 4)), s), Ops.Union);
            Assert.False(alone.Compute());
            Assert.Equal(Status.InsideOutInput, alone.Status);
        }

        // Inputs of up to four boxes and spheres, none for the most part in the others, some with a hollow and some turned: refused where the result is not that of the same inputs with every part
        // the right way round, and nowhere else. Also: the same answer in one thread, in a second run and with coordinates 2^30 times larger
        [Fact]
        public void RandomInputsWithKnownSolids_RefusedExactlyWhereWrong()
        {
            int kept = 0, refused = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var r = new Random(seed);
                Input(r, out DMesh3 givenA, out DMesh3 rightA);
                Input(r, out DMesh3 givenB, out DMesh3 rightB);
                foreach (Ops op in AllOps) {
                    var given = new ExactMeshBoolean(givenA, givenB, op) { RefuseInsideOutInputs = false };
                    var right = new ExactMeshBoolean(rightA, rightB, op);
                    Assert.True(given.Compute(), given.Error);
                    Assert.True(right.Compute(), "seed " + seed + ": every part is the right way round, " + right.Error);
                    bool same = Math.Abs(Volume(given.Result) - Volume(right.Result)) < 1e-9 && Math.Abs(Area(given.Result) - Area(right.Result)) < 1e-6;
                    var x = new ExactMeshBoolean(givenA, givenB, op);
                    Assert.True(same == x.Compute(), $"seed {seed} {op}: volume {Volume(given.Result)}, right {Volume(right.Result)}, {x.Status}");
                    Assert.Equal(same ? Status.Success : Status.InsideOutInput, x.Status);
                    if (same)
                        ++kept;
                    else
                        ++refused;
                    if (seed % 6 != 0)
                        continue;
                    gParallel.SerialOnThisThread = true;
                    try {
                        var serial = new ExactMeshBoolean(givenA, givenB, op);
                        serial.Compute();
                        Assert.Equal((x.Status, x.Error), (serial.Status, serial.Error));
                    } finally {
                        gParallel.SerialOnThisThread = false;
                    }
                    var s = new Similarity("scale 2^30", Math.Pow(2, 30), Matrix3d.Identity, Vector3d.Zero);
                    var large = new ExactMeshBoolean(Invariance.Transformed(givenA, s), Invariance.Transformed(givenB, s), op);
                    large.Compute();
                    Assert.Equal((x.Status, x.Error), (large.Status, large.Error));
                }
            }
            Assert.True(kept > 30 && refused > 30, kept + " kept, " + refused + " refused");
        }

        static double Area(DMesh3 m)
        {
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y;
        }

        static void Input(Random r, out DMesh3 given, out DMesh3 right)
        {
            given = new DMesh3();
            right = new DMesh3();
            var centers = new List<Vector3d>();
            int n = 1 + r.Next(4);
            while (centers.Count < n) {
                var c = new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble()) * 3;
                if (centers.Exists(o => (c - o).MaxAbs < 1))
                    continue;       // (so that most of each lies outside of the others)
                centers.Add(c);
                double h = 0.5 + 0.3 * r.NextDouble();
                DMesh3 part = r.Next(2) == 0 ? Box(c.x - h, c.y - h, c.z - h, c.x + h, c.y + h, c.z + h) : new Sphere3Generator_NormalizedCube() { EdgeVertices = 4, Radius = h, NoSharedVertices = false }.Generate().MakeDMesh();
                if (part.TriangleCount > 12)
                    MeshTransforms.Translate(part, c);
                MeshEditor.Append(right, part);
                MeshEditor.Append(given, r.Next(3) == 0 ? Turned(part) : part);
            }
            // a solid with a hollow, away from the others
            if (r.Next(2) == 0) {
                DMesh3 wall = Turned(Box(4.5, 1.5, 1.5, 5, 2, 2)), outside = Box(4, 1, 1, 5.5, 2.5, 2.5);
                foreach (DMesh3 m in new[] { given, right })
                    MeshEditor.Append(m, wall);
                MeshEditor.Append(right, outside);
                MeshEditor.Append(given, outside);
            }
        }
    }
}
