using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Edit = g3.MeshRoundingRepair.ScriptEdit;
using Kind = g3.MeshRoundingRepair.ScriptKind;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The check of MeshRoundingRepair for edits that jump over a separate part (#3463, docs/design/SAFE_ROUNDING.md section 9.4). A solid with a dent in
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
                Assert.Equal("", ThinPartCases.WrongPlaces(start));

                // without the check the edit is made and the part is inside
                var jumped = new DMesh3(start);
                MeshRoundingRepair r = Apply(jumped, e, true);
                Assert.True(r.ScriptAccepted[0], s.Name);
                Assert.Equal(0, r.PartJumpsRefused);
                Assert.NotEqual("", ThinPartCases.WrongPlaces(jumped));

                var kept = new DMesh3(start);
                r = Apply(kept, e, false);
                Assert.False(r.ScriptAccepted[0], s.Name);
                Assert.True(r.PartJumpsRefused > 0);
                Assert.True(start.IsSameMesh(kept, true, Epsilon: 0), s.Name);
            }
        }

        static MeshRoundingRepair Apply(DMesh3 mesh, Edit edit, bool allow)
        {
            var r = new MeshRoundingRepair(mesh) { MaxDisplacement = 2, RemoveTinyComponents = false, Script = new List<Edit> { edit } };
            MeshRoundingRepair.AllowPartJumpsOnThisThread = allow;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.AllowPartJumpsOnThisThread = false;
            }
            Assert.Single(r.ScriptAccepted);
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
            Assert.Equal("", ThinPartCases.WrongPlaces(m));
            MeshRoundingRepair r = Apply(m, new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, to) }, false);
            Assert.Equal(!stops, r.ScriptAccepted[0]);
            Assert.Equal("", ThinPartCases.WrongPlaces(m));
        }

        // a hollow space right under the top: a move of the top down past it would leave it outside
        [Fact]
        public void AHollowSpace_IsNotLeftOutside()
        {
            DMesh3 m = With(Fan(0), Under, true);
            Assert.Equal("", ThinPartCases.WrongPlaces(m));
            var edit = new Edit { Kind = Kind.Move, A = 5, P = new Vector3d(0, 0, -Depth) };
            Assert.False(Apply(new DMesh3(m), edit, false).ScriptAccepted[0]);
            Assert.True(Apply(m, edit, true).ScriptAccepted[0]);
            Assert.NotEqual("", ThinPartCases.WrongPlaces(m));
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
            Assert.Equal("", ThinPartCases.WrongPlaces(b.Result));
        }

        // the winding number by the ray against the one by solid angles; points above and beside corners and edges of the mesh as well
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
