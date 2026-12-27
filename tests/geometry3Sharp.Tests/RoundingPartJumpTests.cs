using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Edit = g3.MeshRoundingRepair.ScriptEdit;
using Kind = g3.MeshRoundingRepair.ScriptKind;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The check of MeshRoundingRepair for edits that jump over a separate part (#3463, docs/internal/design/SAFE_ROUNDING.md section 9.4). A solid with a dent in
    /// its top (or a hill on it), a tetrahedron in the way of the surface, and one planted edit that flattens the dent (Script): refused with the
    /// check, applied without it. RoundingPartJumpResultTests: the results of Booleans.
    /// </summary>
    public class RoundingPartJumpTests
    {
        const double Depth = 0.3;

        // a square with the corners 0 to 3 at z = 0, the tip 4 below, and its top: a fan around the vertex 5 at height z
        static DMesh3 Fan(double z)
        {
            var m = Pyramid();
            int c = m.AppendVertex(new Vector3d(0, 0, z));
            for (int i = 0; i < 4; ++i)
                m.AppendTriangle(i, (i + 1) % 4, c);
            return m;
        }

        // the same with two vertices, 5 and 6, in the top
        static DMesh3 Ridge(double z)
        {
            var m = Pyramid();
            int p = m.AppendVertex(new Vector3d(-0.4, 0, z)), q = m.AppendVertex(new Vector3d(0.4, 0, z));
            m.AppendTriangle(0, 1, q); m.AppendTriangle(0, q, p); m.AppendTriangle(1, 2, q);
            m.AppendTriangle(2, 3, p); m.AppendTriangle(2, p, q); m.AppendTriangle(3, 0, p);
            return m;
        }

        // the same with a top of two triangles, folded along the edge 0 - 2: the corners 1 and 3 are at height z
        static DMesh3 Fold(double z)
        {
            var m = Pyramid();
            m.SetVertex(1, m.GetVertex(1) + z * Vector3d.AxisZ);
            m.SetVertex(3, m.GetVertex(3) + z * Vector3d.AxisZ);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }

        // a tetrahedron with a vertex of three triangles, 4, in its top
        static DMesh3 Corner(double z)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-1, -1, 0)); m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendVertex(new Vector3d(0, 0, -2)); m.AppendVertex(new Vector3d(0, 0, z));
            for (int i = 0; i < 3; ++i) {
                m.AppendTriangle((i + 1) % 3, i, 3);
                m.AppendTriangle(i, (i + 1) % 3, 4);
            }
            return m;
        }

        static DMesh3 Pyramid()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-1, -1, 0)); m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(1, 1, 0)); m.AppendVertex(new Vector3d(-1, 1, 0));
            m.AppendVertex(new Vector3d(0, 0, -2));
            for (int i = 0; i < 4; ++i)
                m.AppendTriangle((i + 1) % 4, i, 4);
            return m;
        }

        // a tetrahedron around p, or the hollow space of its shape
        static DMesh3 With(DMesh3 m, Vector3d p, bool hollow = false, double size = 0.02, bool open = false)
        {
            m = new DMesh3(m);
            int a = m.AppendVertex(p + size * new Vector3d(-1, -1, -1)), b = m.AppendVertex(p + size * new Vector3d(1, -1, -0.9)),
                c = m.AppendVertex(p + size * new Vector3d(0.1, 1, -0.8)), d = m.AppendVertex(p + size * new Vector3d(0.05, 0.1, 1));
            var faces = new List<Index3i> { new Index3i(a, c, b), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) };
            foreach (Index3i f in open ? faces.Take(3) : faces)
                m.AppendTriangle(hollow ? new Index3i(f.b, f.a, f.c) : f);
            return m;
        }

        static readonly Vector3d Under = new Vector3d(0.05, 0.03, -0.1);

        static (DMesh3 mesh, Edit edit) Planted(string kind)
        {
            switch (kind) {
                case "move": return (Fan(-Depth), new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero });
                case "contraction": return (Fan(-Depth), new Edit { Kind = Kind.Collapse, A = 5, B = 0, P = new Vector3d(-1, -1, 0) });
                case "corner removal": return (Corner(-Depth), new Edit { Kind = Kind.RemoveVertex, A = 4 });
                case "joint move": return (Ridge(-Depth), new Edit { Kind = Kind.MovePair, A = 5, B = 6, P = new Vector3d(-0.4, 0, 0), Q = new Vector3d(0.4, 0, 0) });
                case "flip": {
                    // (the fold: from the valley 0 - 2 to the ridge 1 - 3)
                    DMesh3 m = Fold(Depth);
                    return (m, new Edit { Kind = Kind.Flip, A = 0, B = 2 });
                }
                default: throw new ArgumentException(kind);
            }
        }

        [Theory]
        [InlineData("move")] [InlineData("contraction")] [InlineData("corner removal")] [InlineData("joint move")] [InlineData("flip")]
        public void AnEditThatJumpsOverAPart_IsRefused(string kind)
        {
            (DMesh3 solid, Edit edit) = Planted(kind);
            Vector3d at = kind == "flip" ? new Vector3d(0.05, 0.03, 0.15) : Under;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 start = Invariance.Transformed(With(solid, at), s);
                Edit e = edit;
                e.P = s.Apply(edit.P); e.Q = s.Apply(edit.Q);
                Assert.Equal("", ExactPlaces.Wrong(start));

                // without the check the edit is made and the part is inside
                var jumped = new DMesh3(start);
                MeshRoundingRepair r = Apply(jumped, e, true);
                Assert.True(r.ScriptAccepted[0], s.Name);
                Assert.Equal(0, r.PartJumpsRefused);
                Assert.NotEqual("", ExactPlaces.Wrong(jumped));

                var kept = new DMesh3(start);
                r = Apply(kept, e, false);
                Assert.False(r.ScriptAccepted[0], s.Name);
                Assert.True(r.PartJumpsRefused > 0);
                Assert.True(start.IsSameMesh(kept, true, Epsilon: 0), s.Name);
            }
        }

        // a ball with that many vertices inside the solid of Fan(-Depth), its top poking out into the dent
        static DMesh3 DentedWithBall(int vertices)
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 0.4, EdgeVertices = 13 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(sphere).Apply();
            var ball = new DMesh3(sphere, true);
            while (ball.VertexCount < vertices)
                Assert.Equal(MeshResult.Ok, ball.SplitEdge(ball.EdgeIndices().First(), out _));
            Assert.Equal(vertices, ball.VertexCount);
            MeshTransforms.Translate(ball, new Vector3d(0.01, 0.02, -0.6));
            DMesh3 m = Fan(-Depth);
            MeshEditor.Append(m, ball);
            return m;
        }

        // #2359: a part above the limit of no_corner_stays is not judged, and that is known before a ray is cast for its corners
        [Theory]
        [InlineData(999, true)] [InlineData(1000, true)] [InlineData(1001, false)] [InlineData(3000, false)]
        public void ThePartsSizeIsKnownBeforeItsCornersAreJudged(int vertices, bool judged)
        {
            var edit = new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero };
            MeshRoundingRepair r = Apply(DentedWithBall(vertices), edit, false);
            Assert.Equal(judged, r.CornersJudged > 0);
            Assert.Equal(judged, r.PartJumpsRefused > 0);
            Assert.Equal(!judged, r.ScriptAccepted[0]);
        }

        // #4338: that a part is too large is remembered, but only until an edit: here one takes the part down to the limit, and then it is judged
        [Theory]
        [InlineData(1001, false)] [InlineData(1002, true)]
        public void APartThatShrinksToTheLimitIsJudgedAgain(int vertices, bool stillTooLarge)
        {
            DMesh3 m = DentedWithBall(vertices);
            Vector3d dent = m.GetVertex(5);
            // (an edge of the ball away from its split one)
            int a = m.VertexIndices().Last(v => v < 700 && m.GetVertex(v).z < -0.7), b = m.VtxVerticesItr(a).Max();
            var flatten = new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero };
            MeshRoundingRepair r = Apply(m, false, flatten, new Edit { Kind = Kind.Move, A = 5, P = dent },
                new Edit { Kind = Kind.Collapse, A = a, B = b, P = (m.GetVertex(a) + m.GetVertex(b)) / 2 }, flatten);
            Assert.Equal(new[] { true, true, true, stillTooLarge }, r.ScriptAccepted);
        }

        // the same where one object repairs a second mesh with the same ids: its part is at the limit, that of the first was above it
        [Fact]
        public void APartOfTheNextMeshIsJudgedAnew()
        {
            var flatten = new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero };
            MeshRoundingRepair r = Apply(new DMesh3(DentedWithBall(1001)), false, flatten);     // (a copy starts to count its edits at 1)
            Assert.True(r.ScriptAccepted[0]);
            r.Mesh = new DMesh3(DentedWithBall(1000));
            r.Apply();
            Assert.Equal(new[] { false }, r.ScriptAccepted);
        }

        static MeshRoundingRepair Apply(DMesh3 mesh, Edit edit, bool allow) { return Apply(mesh, allow, edit); }

        static MeshRoundingRepair Apply(DMesh3 mesh, bool allow, params Edit[] edits)
        {
            var r = new MeshRoundingRepair(mesh) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = edits.ToList() };
            MeshRoundingRepair.AllowPartJumpsOnThisThread = allow;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.AllowPartJumpsOnThisThread = false;
            }
            Assert.Equal(edits.Length, r.ScriptAccepted.Count);
            return r;
        }

        // the part is in the box of the edit, but the surface does not pass it: above the flat top, or below the bottom of the dent
        [Theory]
        [InlineData(0.05, 0.03, -0.1, 0.1, true)]
        [InlineData(0.6, 0.55, -0.2, 0.0, false)]
        [InlineData(0.05, 0.03, -0.1, -0.2, false)]
        public void OnlyAPartThatIsPassed_StopsTheEdit(double x, double y, double z, double to, bool stops)
        {
            bool hollow = z == -0.2;
            DMesh3 m = With(Fan(-Depth), new Vector3d(x, y, z), hollow);
            Assert.Equal("", ExactPlaces.Wrong(m));
            MeshRoundingRepair r = Apply(m, new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, to) }, false);
            Assert.Equal(!stops, r.ScriptAccepted[0]);
            Assert.Equal("", ExactPlaces.Wrong(m));
        }

        // a hollow space right under the top: a move of the top down past it would leave it outside
        [Fact]
        public void AHollowSpace_IsNotLeftOutside()
        {
            DMesh3 m = With(Fan(0), Under, true);
            Assert.Equal("", ExactPlaces.Wrong(m));
            var edit = new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, -Depth) };
            Assert.False(Apply(new DMesh3(m), edit, false).ScriptAccepted[0]);
            Assert.True(Apply(m, edit, true).ScriptAccepted[0]);
            Assert.NotEqual("", ExactPlaces.Wrong(m));
        }

        // the part crosses the top (as the rounding can make it): the move to its right side is made, the one to its wrong side is not. A move that leaves
        // it crossing is none of this check's business
        [Theory]
        [InlineData(false, -0.2, true)] [InlineData(false, 0.2, false)] [InlineData(true, 0.2, true)] [InlineData(true, -0.2, false)]
        [InlineData(false, 0.005, true)] [InlineData(true, -0.005, true)]
        public void APartThatCrossesTheSurface_GoesToItsRightSide(bool hollow, double to, bool made)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(With(Fan(0), new Vector3d(0.05, 0.03, 0), hollow), s);
                var edit = new Edit { Kind = Kind.Move, A = 5, P = s.Apply(new Vector3d(0, 0, to)) };
                Assert.Equal(made, Apply(m, edit, false).ScriptAccepted[0]);
            }
        }

        // the hollow space crosses the top, and one of its three lower corners is passed: it still crosses, which is for the count of the crossings
        [Fact]
        public void APartThatStillCrosses_IsNotJudged()
        {
            DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, 0), true);
            Assert.True(Apply(m, new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, -0.018) }, false).ScriptAccepted[0]);
        }

        // the crossing solid in a box around everything (the winding number is one more everywhere) and in a hollow one (one less): the move out of the
        // solid is made in the first, although it stays inside the box, and the one that ends at the winding number 0 in the second
        [Theory]
        [InlineData(false, -0.2)] [InlineData(true, 0.2)]
        public void TheSideIsTheOneOfTheWindingNumber(bool inverted, double to)
        {
            DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, 0)), box = BooleanFuzzShapes.Box(new Vector3d(-9, -9, -9), new Vector3d(9, 9, 9));
            if (inverted)
                box.ReverseOrientation();
            MeshEditor.Append(m, box);
            Assert.True(Apply(m, new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, to) }, false).ScriptAccepted[0]);
        }

        // a joint move whose first vertex hardly moves: the second one passes the part
        [Fact]
        public void TheSecondVertexOfAJointMove_Counts()
        {
            var edit = new Edit { Kind = Kind.MovePair, A = 5, B = 6, P = new Vector3d(-0.4, 0, 0.01), Q = new Vector3d(0.4, 0, 0.3) };
            DMesh3 m = With(Ridge(0), new Vector3d(0.4, 0.01, 0.1));
            Assert.False(Apply(m, edit, false).ScriptAccepted[0]);
        }

        // a part that earlier edits have moved into the way of the surface
        [Fact]
        public void APartThatHasMoved_IsFound()
        {
            DMesh3 m = With(Fan(-Depth), Under + 0.5 * Vector3d.AxisZ);
            List<Edit> script = Enumerable.Range(6, 4).Select(v => new Edit { Kind = Kind.Move, A = v, P = m.GetVertex(v) - 0.5 * Vector3d.AxisZ }).ToList();
            script.Add(new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero });
            var r = new MeshRoundingRepair(m) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = script };
            r.Apply();
            Assert.Equal(new[] { true, true, true, true, false }, r.ScriptAccepted);
            Assert.Equal(1, r.PartJumpsRefused);
        }

        // a part of three triangles, open: it has no inside, but it is not passed either; where it crosses the surface any side is right
        [Fact]
        public void AnOpenPart_IsNotJumpedOver_AndHasNoWrongSide()
        {
            var flat = new Edit { Kind = Kind.Move, A = 5, P = Vector3d.Zero };
            Assert.False(Apply(With(Fan(-Depth), Under, open: true), flat, false).ScriptAccepted[0]);
            foreach (double to in new[] { -0.2, 0.2 })
                Assert.True(Apply(With(Fan(0), new Vector3d(0.05, 0.03, 0), open: true), new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, to) }, false).ScriptAccepted[0]);
        }

        // an edit at the rim of an open sheet encloses nothing
        [Fact]
        public void AnEditAtTheRim_IsNotStopped()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-1, -1, 0)); m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(1, 1, 0)); m.AppendVertex(new Vector3d(-1, 1, 0));
            int c = m.AppendVertex(new Vector3d(0, 0, -Depth));
            m.AppendTriangle(0, 1, c); m.AppendTriangle(1, 2, c); m.AppendTriangle(2, 3, c);
            m = With(m, Under);
            foreach (bool allow in new[] { true, false })
                Assert.True(Apply(new DMesh3(m), new Edit { Kind = Kind.Move, A = c, P = Vector3d.Zero }, allow).ScriptAccepted[0]);
        }

        // a hollow space too thin for its coordinates, which the repair removes in any case: it may be jumped over, else a degenerate triangle stays
        // and the result is not clean (seed 301372, a difference)
        [Fact]
        public void APartThatIsRemovedInTheEnd_DoesNotStopTheRepair()
        {
            DMesh3[] solids = ThinPartCases.Make(301372);
            var b = new ExactMeshBoolean(solids[0], solids[1], ExactMeshBoolean.Operations.Difference);
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            Assert.True(b.RoundingClean);
            Assert.Equal(1, b.Rounding.RemovedComponents);
            Assert.Equal("", ExactPlaces.Wrong(b.Result));
        }

        // the same where the part crosses the surface and its last corner on the right side would go
        [Fact]
        public void ACrossingPartThatIsRemovedInTheEnd_DoesNotStopAnEdit()
        {
            DMesh3[] solids = ThinPartCases.Make(303558);
            var b = new ExactMeshBoolean(solids[0], solids[1], ExactMeshBoolean.Operations.Union);
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            Assert.True(b.RoundingClean);
            Assert.Equal(0, b.Rounding.PartJumpsRefused);
            Assert.Equal("", ExactPlaces.Wrong(b.Result));
        }

        // the part crosses the top and its own corner moves (6 to 9 are the corners of the tetrahedron, 6 the lowest, 9 the highest): the last corner on
        // the right side does not go to the wrong one, in one step or from the surface (the start 0). The last corner on the wrong side may go to the right one
        [Theory]
        [InlineData(false, 9, 0.02, -0.01, false)] [InlineData(false, 9, 0, -0.01, false)] [InlineData(false, 9, 0.02, 0, false)] [InlineData(false, 9, 0.02, 0.01, true)]
        [InlineData(true, 9, 0.02, -0.01, true)]
        [InlineData(true, 6, -0.0015, 0.0002, false)] [InlineData(false, 6, -0.0015, 0.0002, true)]
        public void ThePartItself_DoesNotMoveToTheWrongSide(bool hollow, int corner, double from, double to, bool made)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, corner == 9 ? 0 : 0.0185), hollow);
                Vector3d p = m.GetVertex(corner);
                m.SetVertex(corner, new Vector3d(p.x, p.y, from));
                DMesh3 start = Invariance.Transformed(m, s);
                // (a corner exactly on the top stays there in the exact frames)
                if ((from == 0 || to == 0) && s.IsExact == false)
                    continue;
                var edit = new Edit { Kind = Kind.Move, A = corner, P = s.Apply(new Vector3d(p.x, p.y, to)) };
                Assert.True(Apply(new DMesh3(start), edit, true).ScriptAccepted[0]);
                MeshRoundingRepair r = Apply(start, edit, false);
                Assert.True(made == r.ScriptAccepted[0], s.Name);
                Assert.Equal(made ? 0 : 1, r.PartJumpsRefused);
            }
        }

        // the last corner on the right side vanishes in a contraction, or is removed
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void TheLastCornerOnTheRightSide_IsNotRemoved(bool removal)
        {
            foreach (double top in new[] { 0.01, -0.001 }) {
                DMesh3 m = Fan(0);
                int a = m.AppendVertex(new Vector3d(-0.02, -0.02, -0.01)), b = m.AppendVertex(new Vector3d(0.03, -0.02, -0.01)), c = m.AppendVertex(new Vector3d(0, 0.02, -0.01));
                int d = m.AppendVertex(new Vector3d(0, 0, top)), e = m.AppendVertex(new Vector3d(0, 0, -0.03));
                foreach (Index3i t in new[] { new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d), new Index3i(b, a, e), new Index3i(c, b, e), new Index3i(a, c, e) })
                    m.AppendTriangle(t);
                // (the part that is inside from the start is not stopped: the edit does not make it worse)
                Assert.Equal(top < 0, Apply(m, new Edit { Kind = removal ? Kind.RemoveVertex : Kind.Collapse, A = d, B = a, P = m.GetVertex(a) }, false).ScriptAccepted[0]);
            }
        }

        // two corners of the part are on the right side and move at once: not both to the wrong one
        [Fact]
        public void AJointMoveOfThePart_IsJudgedAtBothNewPositions()
        {
            DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, 0.017));
            Vector3d c = m.GetVertex(8), d = m.GetVertex(9);
            Assert.True(m.GetVertex(6).z < 0 && m.GetVertex(7).z < 0 && c.z > 0 && d.z > 0);
            Edit To(double zc, double zd) => new Edit { Kind = Kind.MovePair, A = 8, B = 9, P = new Vector3d(c.x, c.y, zc), Q = new Vector3d(d.x, d.y, zd) };
            Assert.True(Apply(new DMesh3(m), To(0.002, -0.0001), false).ScriptAccepted[0]);
            Assert.True(Apply(new DMesh3(m), To(-0.002, 0.01), false).ScriptAccepted[0]);
            Assert.False(Apply(new DMesh3(m), To(-0.002, -0.0001), false).ScriptAccepted[0]);
            // (only the second one is on the right side)
            m = With(Fan(0), new Vector3d(0.05, 0.03, 0));
            c = m.GetVertex(8); d = m.GetVertex(9);
            Assert.False(Apply(m, To(c.z - 0.001, -0.01), false).ScriptAccepted[0]);
        }

        // the part lies over the dent like a lid, three corners on the rim: the fourth may go into the solid, the part does not
        [Fact]
        public void APartWithItsCornersOnTheSurface_IsNotInside()
        {
            DMesh3 m = Fan(-Depth);
            int a = m.AppendVertex(new Vector3d(1, -1, 0)), b = m.AppendVertex(new Vector3d(-1, 1, 0)), c = m.AppendVertex(new Vector3d(-1, -1, 0)), d = m.AppendVertex(new Vector3d(0.9, 0.9, -0.02));
            foreach (Index3i t in new[] { new Index3i(a, b, c), new Index3i(b, a, d), new Index3i(c, b, d), new Index3i(a, c, d) })
                m.AppendTriangle(t);
            Assert.True(Invariance.Volume(m) > Invariance.Volume(Fan(-Depth)));
            Assert.True(Apply(m, new Edit { Kind = Kind.Move, A = d, P = new Vector3d(0.9, 0.9, -0.1) }, false).ScriptAccepted[0]);
        }

        // three corners on those of one face of the dent, which tells nothing: the middles of the triangles at the moved corner do
        [Fact]
        public void APartOnAFace_IsNotInside_ByItsMovedTriangles()
        {
            DMesh3 m = Fan(-Depth);
            int a = m.AppendVertex(m.GetVertex(0)), b = m.AppendVertex(m.GetVertex(1)), c = m.AppendVertex(m.GetVertex(5)), d = m.AppendVertex(new Vector3d(0.9, 0.9, -0.02));
            foreach (Index3i t in new[] { new Index3i(b, a, c), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) })
                m.AppendTriangle(t);
            Assert.True(Invariance.Volume(m) > Invariance.Volume(Fan(-Depth)));
            Assert.True(Apply(m, new Edit { Kind = Kind.Move, A = d, P = new Vector3d(0.9, 0.9, -0.1) }, false).ScriptAccepted[0]);
        }

        // a second Apply on the same instance, after the part has been turned around: now it is a hollow space, which may move in
        [Fact]
        public void TheSideIsMeasuredAnewInEveryApply()
        {
            DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, 0));
            Vector3d d = m.GetVertex(9);
            var r = new MeshRoundingRepair(m) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = new List<Edit> { new Edit { Kind = Kind.Move, A = 9, P = new Vector3d(d.x, d.y, -0.01) } } };
            r.Apply();
            Assert.Equal(new[] { false }, r.ScriptAccepted);
            Assert.Equal(1, r.PartJumpsRefused);
            foreach (int t in m.VtxTrianglesItr(9).Concat(m.VtxTrianglesItr(6)).Distinct().ToArray())
                m.ReverseTriOrientation(t);
            r.Apply();
            Assert.Equal(new[] { true }, r.ScriptAccepted);
            Assert.Equal(0, r.PartJumpsRefused);
        }

        // an edit turns the solid part inside out (its corner 8 passes the edge 6 - 7) before its last corner would go in: it is still a solid part
        [Fact]
        public void APartThatIsInsideOutForAWhile_KeepsItsSide()
        {
            DMesh3 m = With(Fan(0), new Vector3d(0.05, 0.03, 0));
            Vector3d c = m.GetVertex(8), d = m.GetVertex(9);
            var r = new MeshRoundingRepair(m) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = new List<Edit> {
                new Edit { Kind = Kind.Move, A = 8, P = c - 0.06 * Vector3d.AxisY }, new Edit { Kind = Kind.Move, A = 9, P = new Vector3d(d.x, d.y, -0.01) } } };
            r.Apply();
            Assert.Equal(new[] { true, false }, r.ScriptAccepted);
        }

        // parts of the exclusive or of three solids that touch each other along edges: an edit beside them is not stopped, the result stays clean
        [Fact]
        public void PartsThatTouch_DoNotStopTheRepair()
        {
            DMesh3[] solids = BooleanManySolidsCases.Make("hollow", 1650, out _);
            var b = new ExactMeshBoolean(solids, w => (w.Count(x => x > 0) & 1) == 1);
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            Assert.True(b.RoundingClean);
            Assert.True(b.Result.IsClosed());
            Assert.True(b.Rounding.PartJumpsRefused == 0);
        }

        // several vertices of any components at once (a step that does not go through the evaluation of the single edits)
        [Fact]
        public void AMoveOfSeveralVertices_IsJudgedAsAWhole()
        {
            static bool Wrong(DMesh3 m, params (int v, Vector3d by)[] moves)
            {
                var r = new MeshRoundingRepair(m) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = new List<Edit>() };
                r.Apply();
                var before = new DMesh3(m);
                bool wrong = r.moves_to_wrong_side(moves.ToDictionary(x => x.v, x => m.GetVertex(x.v) + x.by), moves.SelectMany(x => m.VtxTrianglesItr(x.v)).Distinct().ToList());
                Assert.True(before.IsSameMesh(m, true, Epsilon: 0));
                Assert.Equal(wrong ? 1 : 0, r.PartJumpsRefused);
                return wrong;
            }
            Vector3d down = -0.1 * Vector3d.AxisZ, up = -down;
            foreach (bool hollow in new[] { false, true }) {
                // the whole part through the top, and back
                DMesh3 above = With(Fan(0), new Vector3d(0.05, 0.03, 0.05), hollow), below = With(Fan(0), new Vector3d(0.05, 0.03, -0.05), hollow);
                Assert.Equal(!hollow, Wrong(above, (6, down), (7, down), (8, down), (9, down)));
                Assert.Equal(hollow, Wrong(below, (6, up), (7, up), (8, up), (9, up)));
                Assert.False(Wrong(above, (6, up), (7, up), (8, up), (9, up)));
            }
            // the top past the part, alone and with the part
            DMesh3 solid = With(Fan(0), new Vector3d(0.05, 0.03, 0.05));
            Assert.True(Wrong(solid, (5, 2 * up)));
            Assert.False(Wrong(solid, (5, 2 * up), (6, 2 * up), (7, 2 * up), (8, 2 * up), (9, 2 * up)));
            Assert.True(Wrong(solid, (5, 2 * up), (6, 0.1 * up)));
            // the part crosses the top: its highest corner goes down and the top up, together too far
            DMesh3 crossing = With(Fan(0), new Vector3d(0.05, 0.03, 0));
            Assert.False(Wrong(crossing, (9, 0.1 * down)));
            Assert.False(Wrong(crossing, (5, 0.15 * up)));
            Assert.True(Wrong(crossing, (9, 0.1 * down), (5, 0.15 * up)));
            // (a corner that does not move, 9, is passed by the top, while another one of the part moves a little)
            Assert.True(Wrong(crossing, (6, 0.01 * down), (5, 0.3 * up)));
            Assert.False(Wrong(crossing));
        }

        // the winding number by the ray against the one by solid angles; points above and beside corners and edges of the mesh as well
        // the joint sample (MeshRoundingRepairJointSample.cs) moves several vertices at once: a small part that crosses the top does not go to the wrong side
        [Fact]
        public void TheJointSample_TakesNoPartToTheWrongSide()
        {
            foreach (bool hollow in new[] { false, true }) {
                int wrong = 0, refused = 0, repaired = 0;
                for (int i = 0; i < 12; ++i) {
                    DMesh3 start = With(Fan(0), new Vector3d(0.05 + 0.02 * i, 0.03, (hollow ? 1 : -1) * (0.008 + 0.001 * i)), hollow);
                    DMesh3 Run(bool allow, Similarity s, out int left)
                    {
                        DMesh3 m = Invariance.Transformed(start, s);
                        // (no pass: only the state of the repair is set up)
                        var r = new MeshRoundingRepair(m) { MaxDisplacement = 0.02, RemoveTinyComponents = false, MaxPasses = 0 };
                        MeshRoundingRepair.AllowPartJumpsOnThisThread = allow;
                        try {
                            r.Apply();
                            left = r.JointSampleForTests();
                        } finally {
                            MeshRoundingRepair.AllowPartJumpsOnThisThread = false;
                        }
                        refused += r.PartJumpsRefused;
                        return m;
                    }
                    DMesh3 without = Run(true, Similarity.Identity, out int crossings);
                    if (crossings == 0 && ExactPlaces.Wrong(without) != "")
                        ++wrong;
                    DMesh3 with = Run(false, Similarity.Identity, out crossings);
                    if (crossings > 0)
                        continue;
                    ++repaired;
                    Assert.Equal("", ExactPlaces.Wrong(with));
                    foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                        DMesh3 scaled = Run(false, s, out crossings);
                        Assert.Equal(0, crossings);
                        Assert.Equal("", Invariance.Difference(with, Invariance.MappedBack(scaled, s)));
                    }
                }
                // (the scenes reach the check, and the stage still repairs with it)
                Assert.True(wrong > 0 && refused > 0 && repaired > 0, hollow + ": " + wrong + " wrong, " + refused + " refused, " + repaired + " repaired");
            }
        }

        [Fact]
        public void UpwardCrossings_IsTheWindingNumber()
        {
            var rng = new Random(3463);
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 4 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices().ToArray())
                if (v % 3 == 0)
                    m.SetVertex(v, m.GetVertex(v) * (0.7 + 0.5 * rng.NextDouble()));
            var inner = new DMesh3(m);
            MeshTransforms.Scale(inner, 0.5);
            MeshEditor.Append(m, inner);
            Triangle3d[] tris = m.TriangleIndices().Select(t => new Triangle3d(m.GetVertex(m.GetTriangle(t).a), m.GetVertex(m.GetTriangle(t).b), m.GetVertex(m.GetTriangle(t).c))).ToArray();
            var tree = new DMeshAABBTree3(m, true);
            var seen = new HashSet<int>();
            int unknown = 0;
            Vector3d[] corners = m.Vertices().ToArray();
            for (int i = 0; i < 3000; ++i) {
                Vector3d p = 1.3 * new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1), q = corners[rng.Next(corners.Length)];
                if (i % 3 == 1) p = new Vector3d(q.x, q.y, p.z);
                if (i % 3 == 2) p = new Vector3d(q.x, p.y, p.z);
                double w = tree.WindingNumber(p);
                if (Math.Abs(w - Math.Round(w)) > 1e-6)
                    continue;
                // (in the plane of a triangle and in its box: it may lie on it, so there may be no answer)
                if (MeshRoundingRepair.UpwardCrossings(p, tris, out int n) == false) {
                    ++unknown;
                    continue;
                }
                Assert.Equal((int)Math.Round(w), n);
                seen.Add(n);
            }
            Assert.Equal(3, seen.Count);
            Assert.InRange(unknown, 0, 150);
            // on a corner, an edge and a triangle: no answer
            Triangle3d f = new Triangle3d(Vector3d.Zero, new Vector3d(4, 0, 0), new Vector3d(0, 4, 8));
            foreach (Vector3d p in new[] { f.V0, f.V2, new Vector3d(1, 0, 0), new Vector3d(1, 1, 2) })
                Assert.False(MeshRoundingRepair.UpwardCrossings(p, new[] { f }, out _));
        }
    }
}
