using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3922: the halves of SolidPlaneCut had cut faces a rounding apart, so that their exact union kept both faces inside the solid. Uses only the API from
    // before CutFacesMatch, so that it also compiles against the older library and fails there; the other cases are in SolidPlaneCutFacesMatchTests
    public class SolidPlaneCutSeamTests
    {
        internal static DMesh3 Box(double x, double y, double z, Vector3d center, double degrees)
        {
            var half = new Vector3d(0.5 * x, 0.5 * y, 0.5 * z);
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(half, half), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees));
            MeshTransforms.Translate(box, center);
            return box;
        }

        // a triangle by its corners, from the smallest one on
        internal static (Vector3d, Vector3d, Vector3d) Key(DMesh3 mesh, int tid, bool reversed)
        {
            Vector3d a = mesh.GetTriVertex(tid, 0), b = mesh.GetTriVertex(tid, reversed ? 2 : 1), c = mesh.GetTriVertex(tid, reversed ? 1 : 2);
            if (b.CompareTo(a) < 0 && b.CompareTo(c) < 0)
                return (b, c, a);
            return c.CompareTo(a) < 0 && c.CompareTo(b) < 0 ? (c, a, b) : (a, b, c);
        }

        internal static double Area(DMesh3 mesh) => mesh.TriangleIndices().Sum(mesh.GetTriArea);

        // the area of the triangles of a that b has reversed, bit for bit
        internal static double SharedArea(DMesh3 a, DMesh3 b)
        {
            var other = new HashSet<(Vector3d, Vector3d, Vector3d)>(b.TriangleIndices().Select(t => Key(b, t, true)));
            return a.TriangleIndices().Where(t => other.Contains(Key(a, t, false))).Sum(a.GetTriArea);
        }

        // without the triangles that both have, the surfaces of the halves are the surface of the solid: no cut face is left over
        internal static void AssertSharedCutFace(DMesh3 solid, SolidPlaneCut cut, double least)
        {
            double shared = SharedArea(cut.Kept, cut.Removed), whole = Area(solid);
            Assert.True(shared >= least * whole, "the halves share " + shared + " of " + whole);
            Assert.InRange((Area(cut.Kept) + Area(cut.Removed) - 2 * shared) / whole, 1 - 1e-9, 1 + 1e-9);
        }

        internal static void AssertJoins(DMesh3 solid, params DMesh3[] pieces)
        {
            var union = new ExactMeshBoolean(pieces, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            Assert.True(union.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(union.Result));
            Assert.InRange(Area(union.Result) / Area(solid), 1 - 1e-9, 1 + 1e-9);      // (a face left inside counts twice)
            var parts = new MeshConnectedComponents(union.Result);
            parts.FindConnectedT();
            Assert.Equal(1, parts.Count);
        }

        static SolidPlaneCut Cut(DMesh3 solid, Vector3d origin, Vector3d normal)
        {
            var cut = new SolidPlaneCut(solid, origin, normal);
            Assert.True(cut.Compute(), cut.Error);
            Assert.False(cut.IsExact);
            return cut;
        }

        [Fact]
        public void AcrossAnAxis_TheHalvesJoinAgain()
        {
            DMesh3 box = Box(300, 100, 80, new Vector3d(25, -40, 15), 35);
            Vector3d origin = box.CachedBounds.Center;
            SolidPlaneCut cut = Cut(box, origin, Vector3d.AxisX);
            AssertSharedCutFace(box, cut, 0.05);
            AssertJoins(box, cut.Kept, cut.Removed);
        }

        // the corners of the cut face have the coordinate of the plane, bit for bit
        [Fact]
        public void AcrossAnAxis_TheCutFaceIsInThePlane()
        {
            DMesh3 box = Box(300, 260, 80, new Vector3d(10, 20, 30), 35);
            Vector3d origin = box.CachedBounds.Center + new Vector3d(0.1, 0.2, 0.3);
            for (int axis = 0; axis < 3; ++axis) {
                foreach (double sign in new[] { 1.0, -7.0 }) {
                    Vector3d normal = Vector3d.Zero;
                    normal[axis] = sign;
                    SolidPlaneCut cut = Cut(box, origin, normal);
                    foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                        double[] near = half.Vertices().Select(v => v[axis]).Where(x => Math.Abs(x - origin[axis]) < 1e-6).ToArray();
                        Assert.True(near.Length >= 4);
                        Assert.All(near, x => Assert.Equal(origin[axis], x));
                    }
                }
            }
        }

        // each half of the first cut is cut again at another height: the first cut face stays flat, and all four pieces join
        [Fact]
        public void AcrossTwoAxes_FourPiecesJoinAgain()
        {
            DMesh3 box = Box(300, 260, 80, new Vector3d(10, 20, 30), 35);
            Vector3d center = box.CachedBounds.Center;
            SolidPlaneCut first = Cut(box, center, Vector3d.AxisX);
            SolidPlaneCut low = Cut(first.Kept, center - new Vector3d(0, 15, 0), Vector3d.AxisY);
            SolidPlaneCut high = Cut(first.Removed, center + new Vector3d(0, 15, 0), Vector3d.AxisY);
            DMesh3[] pieces = { low.Kept, low.Removed, high.Kept, high.Removed };
            foreach (DMesh3 piece in pieces)
                foreach (Vector3d v in piece.Vertices())
                    Assert.True(v.x == center.x || Math.Abs(v.x - center.x) > 1e-6, "a corner beside the first cut face");
            AssertJoins(box, pieces);
        }

        // later cuts keep what is flat across an axis: a new point on an edge between two points of the same height has that height
        [Fact]
        public void PlainCut_KeepsAFlatFaceFlat()
        {
            const double z = 0.1;
            DMesh3 box = Box(3, 2, 1, Vector3d.Zero, 0);
            MeshTransforms.Translate(box, new Vector3d(0.7, 0.3, z));
            int cut = 0;
            for (int i = 1; i < 40; ++i) {
                var mesh = new DMesh3(box);
                var plane = new MeshPlaneCut(mesh, new Vector3d(0.7 + 0.07 * i, 0.4, 0.3), new Vector3d(1, 0.31, 0.07).Normalized);
                Assert.True(plane.Cut() && plane.FillHoles());
                foreach (Vector3d v in mesh.Vertices()) {
                    if (Math.Abs(v.z - z) > 1e-9)
                        continue;
                    ++cut;
                    Assert.Equal(z, v.z);
                }
            }
            Assert.True(cut > 100);
        }
    }
}
