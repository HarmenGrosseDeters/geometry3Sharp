using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean.InsideOutCells asks one triangle of each component. A triangle without area that closes a T-junction gets a width of one rounding error where the solid is turned,
    /// and can face either way: a plain prism was refused as inside out at some angles, and one that is inside out was used at others.
    /// </summary>
    public class InsideOutThinTriangleTests
    {
        // a prism over the triangle (0, 0), (1, 0), (1, 1) from z = 0 to height. One wall at the z axis is split at every whole z, the other isn't: triangles whose corners all lie on the axis close
        // the gap
        static DMesh3 Prism(int height, Func<Vector3d, Vector3d> place, bool inverted = false)
        {
            var m = new DMesh3();
            int id(int corner, int z) => 3 * z + corner;
            for (int z = 0; z <= height; ++z) {
                m.AppendVertex(place(new Vector3d(0, 0, z)));
                m.AppendVertex(place(new Vector3d(1, inverted ? 1 : 0, z)));      // (inverted: these two corners swapped)
                m.AppendVertex(place(new Vector3d(1, inverted ? 0 : 1, z)));
            }
            m.AppendTriangle(id(0, 0), id(2, 0), id(1, 0));
            m.AppendTriangle(id(0, height), id(1, height), id(2, height));
            for (int z = 0; z < height; ++z) {
                m.AppendTriangle(id(0, z), id(1, z), id(1, z + 1));
                m.AppendTriangle(id(0, z), id(1, z + 1), id(0, z + 1));
                m.AppendTriangle(id(1, z), id(2, z), id(2, z + 1));
                m.AppendTriangle(id(1, z), id(2, z + 1), id(1, z + 1));
                m.AppendTriangle(id(0, height), id(2, z + 1), id(2, z));
                if (z > 0)
                    m.AppendTriangle(id(0, 0), id(0, z), id(0, z + 1));
            }
            m.AppendTriangle(id(0, height), id(2, 0), id(0, 0));
            return m;
        }

        static Matrix3d Turn(double degrees) => Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);

        static DMesh3 FarBox(Func<Vector3d, Vector3d> place)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (int v in box.VertexIndices())
                box.SetVertex(v, place(box.GetVertex(v)));
            return box;
        }

        static Func<Vector3d, Vector3d> Place(double degrees, int up, Similarity s = null)
        {
            Matrix3d turn = Turn(degrees);
            return p => (s ?? Similarity.Identity).Apply(turn * (p + new Vector3d(0, 0, up)));
        }

        static ExactMeshBoolean Union(DMesh3 prism, DMesh3 box) =>
            new ExactMeshBoolean(prism, box, ExactMeshBoolean.Operations.Union) { CountInsideOutCells = true, RefuseInsideOutInputs = false };

        // coordinates as a file has them: float (digits 0) or some digits after the point. The triangle on the axis is then up to a thousandth of its length wide
        static Func<Vector3d, Vector3d> Written(int digits, Func<Vector3d, Vector3d> place, double shift)
        {
            Func<double, double> write = x => digits == 0 ? (float)(x + shift) : Math.Round(x + shift, digits);
            return p => { Vector3d q = place(p); return new Vector3d(write(q.x), write(q.y), write(q.z)); };
        }

        [Theory]
        [InlineData(0, 0)]
        [InlineData(0, 1000)]
        [InlineData(4, 0)]
        [InlineData(4, 1000)]
        [InlineData(3, 0)]
        [InlineData(3, 1000)]
        public void ATurnedPrismWithRoundedCoordinates_IsReadTheRightWay(int digits, double shift)
        {
            var wrong = new List<string>();
            foreach (bool inverted in new[] { false, true })
                for (int height = 2; height <= 3; ++height)
                    for (int degrees = 0; degrees < 360; degrees += 4) {
                        DMesh3 prism = Prism(height, Written(digits, Place(degrees, 2), shift), inverted);
                        Assert.True(prism.IsClosed());
                        ExactMeshBoolean op = Union(prism, FarBox(p => p - 100 * Vector3d.One));
                        op.Compute();
                        // (what is refused later, because it crosses itself after the rounding, is not used either)
                        if (op.InsideOutCells != (inverted ? 1 : 0))
                            wrong.Add(inverted + " " + height + " " + degrees + ": " + op.InsideOutCells);
                    }
            Assert.Equal("", string.Join("; ", wrong));
        }

        [Theory]
        [InlineData(2, 1)]
        [InlineData(2, 2)]
        [InlineData(3, 2)]
        [InlineData(3, 3)]
        public void ATurnedPrism_IsNotRefusedAsInsideOut_AtAnyAngle(int height, int up)
        {
            var wrong = new List<string>();
            for (int degrees = 0; degrees < 360; degrees += 2) {
                DMesh3 prism = Prism(height, Place(degrees, up));
                Assert.True(prism.IsClosed());
                var op = new SolidBooleanPipeline(prism, FarBox(p => p), ExactMeshBoolean.Operations.Union) { RepairOnRefusal = false };
                string why = !op.Compute() ? op.Status.ToString() : Math.Abs(Invariance.Volume(op.Result) - (1 + 0.5 * height)) > 1e-6 ? "volume " + Invariance.Volume(op.Result) : MeshRobustRepair.NotCleanReason(op.Result, false);
                if (why != "")
                    wrong.Add(degrees + ": " + why);
            }
            Assert.Equal("", string.Join("; ", wrong));
        }

        // a prism whose surface really is inside out is refused at every angle, also where a thin triangle has the smallest corner
        [Theory]
        [InlineData(2, 1)]
        [InlineData(2, 2)]
        [InlineData(3, 2)]
        [InlineData(3, 3)]
        public void AnInvertedPrism_IsRefused_AtEveryAngle(int height, int up)
        {
            for (int degrees = 0; degrees < 360; degrees += 2) {
                var op = new SolidBooleanPipeline(Prism(height, Place(degrees, up), true), FarBox(p => p), ExactMeshBoolean.Operations.Union) { RepairOnRefusal = false };
                Assert.False(op.Compute(), degrees + " degrees");
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.InsideOutInput, op.Status);
            }
        }

        // the smallest corner can belong to thin triangles only: another corner has to be asked
        [Theory]
        [InlineData(-1)]
        [InlineData(3)]
        public void ACornerOfThinTrianglesOnly_DoesNotDecide(double end)
        {
            var wrong = new List<string>();
            foreach (bool inverted in new[] { false, true })
                for (int degrees = 0; degrees < 360; degrees += 2) {
                    DMesh3 m = Prism(2, Place(degrees, 2), inverted);
                    // (three triangles to a point further along the axis instead of the one that closes the gap)
                    int x = m.AppendVertex(Place(degrees, 2)(end * Vector3d.AxisZ));
                    Assert.Equal(MeshResult.Ok, m.RemoveTriangle(m.FindTriangle(0, 3, 6), false));
                    m.AppendTriangle(0, 3, x);
                    m.AppendTriangle(3, 6, x);
                    m.AppendTriangle(6, 0, x);
                    Assert.True(m.IsClosed());
                    ExactMeshBoolean op = Union(m, FarBox(p => p));
                    op.Compute();
                    if (op.InsideOutCells != (inverted ? 1 : 0))
                        wrong.Add(inverted + " " + degrees + ": " + op.InsideOutCells);
                }
            Assert.Equal("", string.Join("; ", wrong));
        }

        // a thin triangle can have one short edge and two long ones
        [Theory]
        [InlineData(1e-6)]
        [InlineData(2 - 1e-6)]
        public void AThinTriangleWithAShortEdge_DoesNotDecide(double split)
        {
            var wrong = new List<string>();
            foreach (bool inverted in new[] { false, true })
                for (int degrees = 0; degrees < 360; degrees += 2) {
                    ExactMeshBoolean op = Union(Prism(2, p => Place(degrees, 2)(new Vector3d(p.x, p.y, p.z == 1 ? split : p.z)), inverted), FarBox(p => p));
                    op.Compute();
                    if (op.InsideOutCells != (inverted ? 1 : 0))
                        wrong.Add(inverted + " " + degrees + ": " + op.InsideOutCells);
                }
            Assert.Equal("", string.Join("; ", wrong));
        }

        // where every triangle of a component is thin, the first one still decides
        [Fact]
        public void AnInvertedNeedle_IsStillCounted()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 1e-7, 0)), d = m.AppendVertex(new Vector3d(0.5, 0, 1e-7));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, d, b);
            m.AppendTriangle(a, c, d);
            m.AppendTriangle(b, d, c);
            ExactMeshBoolean op = Union(m, FarBox(p => p));
            op.Compute();
            Assert.Equal(1, op.InsideOutCells);
            m.ReverseOrientation();
            op = Union(m, FarBox(p => p));
            op.Compute();
            Assert.Equal(0, op.InsideOutCells);
        }

        // the choice doesn't depend on the order of the triangles and corners, nor on a scale by a power of two
        [Fact]
        public void TheCountIsTheSame_InEveryOrderAndFrame()
        {
            foreach (int degrees in new[] { 10, 38, 312 })
                foreach (bool inverted in new[] { false, true })
                    foreach (Similarity s in Similarity.All()) {
                        DMesh3 prism = Prism(2, Place(degrees, 2, s), inverted);
                        var asked = new HashSet<Vector3d>();
                        for (int order = 0; order < 8; ++order) {
                            var random = new Random(order);
                            var shuffled = new DMesh3();
                            int[] vertices = prism.VertexIndices().OrderBy(_ => random.Next()).ToArray(), to = new int[prism.MaxVertexID];
                            foreach (int v in vertices)
                                to[v] = shuffled.AppendVertex(prism.GetVertex(v));
                            foreach (int t in prism.TriangleIndices().OrderBy(_ => random.Next()).ToArray()) {
                                Index3i c = prism.GetTriangle(t);
                                int first = random.Next(3);
                                shuffled.AppendTriangle(to[c[first]], to[c[(first + 1) % 3]], to[c[(first + 2) % 3]]);
                            }
                            ExactMeshBoolean op = Union(shuffled, FarBox(s.Apply));
                            op.CountRayObserverForTests = t => {
                                if (t < shuffled.TriangleCount) {       // (the triangles of the first mesh come first, in their order)
                                    Index3i c = shuffled.GetTriangle(t);
                                    asked.Add(shuffled.GetVertex(c.a) + (shuffled.GetVertex(c.b) + shuffled.GetVertex(c.c)));
                                }
                            };
                            Assert.True(op.Compute(), op.Error);
                            Assert.Equal(inverted ? 1 : 0, op.InsideOutCells);
                            Assert.True(op.Compute());
                            Assert.Equal(inverted ? 1 : 0, op.InsideOutCells);
                        }
                        // (the same triangle each time; its corners may be added in another order)
                        Assert.True(asked.All(a => a.Distance(asked.First()) < 1e-6 * s.Scale), string.Join(" ", asked));
                    }
        }
    }
}
