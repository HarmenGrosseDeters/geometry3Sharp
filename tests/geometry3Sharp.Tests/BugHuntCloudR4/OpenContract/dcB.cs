using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.OpenContract.dcB
{
    public class DualContouringFindingsTests
    {
        sealed class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Volume(DMesh3 m, Vector3d c)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i i = m.GetTriangle(t);
                v += (m.GetVertex(i.a) - c).Dot((m.GetVertex(i.b) - c).Cross(m.GetVertex(i.c) - c)) / 6;
            }
            return v;
        }
        static double Ball(double r) { return 4.0 / 3.0 * Math.PI * r * r * r; }

        static DualContouring UniformSphere(double cell)
        {
            return new DualContouring() {
                Implicit = new Fn(p => p.Length - 1), InsideIsLess = true, CellSize = cell, Simplify = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.5)
            };
        }

        // S7. Promise: "inside is where the field is greater than IsoValue", and "The polygon normal must point from inside to outside". |p| - 0.5 > 0 is
        // everything but a ball: the surface is a cavity, its normals point into the ball, its volume is -4/3 pi 0.5^3. It does not touch the bounds.
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void DualContouring_Generate_CavityIsTurnedInsideOut(bool simplify)
        {
            var dc = new DualContouring() {
                Implicit = new Fn(p => p.Length - 0.5), InsideIsLess = false, CellSize = 0.1, Simplify = simplify,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.03)
            };
            dc.Generate();
            Assert.True(dc.Mesh.IsClosed());
            double v = Volume(dc.Mesh, Vector3d.Zero), expected = -Ball(0.5);
            Assert.True(Math.Abs(v - expected) < 0.25 * Math.Abs(expected), "expected signed volume " + expected + ", actual " + v);
        }

        // S9. A cancelled Generate() has no result: with Simplify = true (the default) Mesh is null then, and MeshWindingNumberSolidify reads "return null;    // cancelled"
        // from it. With Simplify = false the mesh of the run before stays and reads as the result.
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void DualContouring_Generate_CancelledRunKeepsTheMeshOfTheRunBefore(bool simplify)
        {
            DualContouring dc = UniformSphere(0.25);
            dc.Simplify = simplify;
            dc.Generate();
            dc.CancelF = () => true;
            dc.Generate();
            Assert.True(dc.Mesh == null, "expected no mesh after a cancelled run, actual " + (dc.Mesh == null ? 0 : dc.Mesh.TriangleCount) + " triangles of the run before");
        }
    }
}
