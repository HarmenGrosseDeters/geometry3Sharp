using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.Losses.DividedSpace: a block with a notch that has its own walls and, over it, the faces of the whole block. The file does not say whether the notch is solid, and the repair fills a part
    /// of it: a shape under no reading of the file. Such a result is marked, and the pipeline refuses or marks it; new surface that closes an opening of the file is none of this kind.
    /// </summary>
    public class MeshRobustRepairDividedSpaceTests
    {
        const MeshRobustRepair.Losses Divided = MeshRobustRepair.Losses.DividedSpace;

        static DMesh3 Box(double x, double y, double z, double X, double Y, double Z)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x + X, y + Y, z + Z) / 2, new Vector3d(X - x, Y - y, Z - z) / 2) }.Generate().MakeDMesh();
        }

        // a box of n x n squares per face (without the shared corners of the generator for one square, so that each face can lose a square)
        static DMesh3 FineBox(double x, double y, double z, double X, double Y, double Z, int n)
        {
            var m = new DMesh3();
            Vector3d o = new Vector3d(x, y, z), a = new Vector3d(X - x, 0, 0), b = new Vector3d(0, Y - y, 0), c = new Vector3d(0, 0, Z - z);
            Quad(m, o, b, a, n); Quad(m, o + c, a, b, n);
            Quad(m, o, a, c, n); Quad(m, o + b, c, a, n);
            Quad(m, o, c, b, n); Quad(m, o + a, b, c, n);
            new MergeCoincidentEdges(m).Apply();
            Assert.True(m.IsClosed());
            return m;
        }

        // n x n squares, first the one at o; its normal is u x v
        static void Quad(DMesh3 m, Vector3d o, Vector3d u, Vector3d v, int n)
        {
            int first = m.MaxVertexID;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(o + u * i / n + v * j / n);
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int a = first + j * (n + 1) + i;
                    m.AppendTriangle(a, a + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + n + 1);
                }
            }
        }

        const double Corner = 1.5 * 1.5 * 1.5, Edge = 2 * 1.5 * 1.5;

        // a block of 4 x 4 x 3 with a notch at a corner or at an edge
        static DMesh3 WithNotch(bool edge)
        {
            var o = new ExactMeshBoolean(Box(0, 0, 0, 4, 4, 3), edge ? Box(1, 2.5, 1.5, 3, 5, 5) : Box(2.5, 2.5, 1.5, 5, 5, 5), Ops.Difference);
            Assert.True(o.Compute());
            return new DMesh3(o.Result, true);
        }

        // and over the notch the faces of the whole block again, n x n squares each
        static DMesh3 Notch(bool edge, int n, bool sewn)
        {
            DMesh3 m = WithNotch(edge);
            Vector3d x = Vector3d.AxisX, y = Vector3d.AxisY, z = Vector3d.AxisZ;
            if (edge) {
                Quad(m, new Vector3d(1, 4, 1.5), 1.5 * z, 2 * x, n);
                Quad(m, new Vector3d(1, 2.5, 3), 2 * x, 1.5 * y, n);
            } else {
                Quad(m, new Vector3d(4, 2.5, 1.5), 1.5 * y, 1.5 * z, n);
                Quad(m, new Vector3d(2.5, 4, 1.5), 1.5 * z, 1.5 * x, n);
                Quad(m, new Vector3d(2.5, 2.5, 3), 1.5 * x, 1.5 * y, n);
            }
            if (sewn)
                new MergeCoincidentEdges(m).Apply();
            return m;
        }

        const int Resolution = 48;      // (a coarse grid for the time: the cut is the same with the default of 128)

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static MeshRobustRepair Repaired(DMesh3 m, Action<MeshRobustRepair> set = null)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = Resolution };
            set?.Invoke(r);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        [Theory]
        [InlineData(false, 1, false)]
        [InlineData(false, 1, true)]
        [InlineData(false, 4, true)]
        [InlineData(true, 1, false)]
        [InlineData(true, 1, true)]
        [InlineData(true, 3, false)]
        public void ANotchThatComesBackPartlyFilled_IsMarked(bool edge, int n, bool sewn)
        {
            double empty = 48 - (edge ? Edge : Corner);
            DMesh3 m = Notch(edge, n, sewn);
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repaired(Invariance.Transformed(m, s));
                double solid = Volume(r.Mesh) / (s.Scale * s.Scale * s.Scale), filled = (solid - empty) / (48 - empty);
                // (a repair that reads the notch as solid or as empty is right without a mark)
                bool partly = filled > 0.05 && filled < 0.95;
                Assert.True(partly, s.Name + " " + filled + ": the test shows nothing any more");
                Assert.True((r.ResultLosses & Divided) != 0, s.Name + " " + filled + " " + r.DividedSpaceShare);
                // (as much is wrong as the smaller part holds: never more, but for the points at which it is measured)
                double least = Math.Min(filled, 1 - filled) * (48 - empty) / solid;
                Assert.InRange(r.DividedSpaceShare, 0.7 * least, 1.02 * least);
            }
        }

        [Fact]
        public void AFreeEdgeAtOnePlaceOfTheRim_DoesNotHideACut()
        {
            // a small loose triangle stands at the edge of the notch
            DMesh3 m = Notch(false, 2, true);
            int a = m.AppendVertex(new Vector3d(2.5, 3, 3)), b = m.AppendVertex(new Vector3d(2.5, 3.3, 3)), c = m.AppendVertex(new Vector3d(2.5, 3.15, 3.3));
            m.AppendTriangle(a, b, c);
            MeshRobustRepair r = Repaired(m);
            Assert.True((r.ResultLosses & Divided) != 0, r.DividedSpaceShare + " " + r.ResultPath);
        }

        [Fact]
        public void ThePowersOfTwo_GiveTheSameShare()
        {
            DMesh3 m = Notch(false, 2, true);
            double share = Repaired(m).DividedSpaceShare;
            Assert.True(share > 0.01);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact))
                Assert.Equal(share, Repaired(Invariance.Transformed(m, s)).DividedSpaceShare);
        }

        // openings that the repair closes, in the outer wall and in the wall of a hollow space inside, where the surface that closes it lies in a closed space of the file too
        static DMesh3 WithOpenings(bool hollow, bool twice)
        {
            DMesh3 m = FineBox(0, 0, 0, 4, 4, 3, 4), inside = FineBox(1, 1, 1, 3, 3, 2, 2);
            if (hollow) {
                inside.ReverseOrientation();
                foreach (int t in inside.TriangleIndices().Where(t => Math.Abs(inside.GetTriNormal(t).z) > 0.9 && inside.GetTriCentroid(t).z > 1.5 && inside.GetTriCentroid(t).x < 2 && inside.GetTriCentroid(t).y < 2).ToList())
                    inside.RemoveTriangle(t);
                Assert.Equal(46, inside.TriangleCount);
                MeshEditor.Append(m, inside);
            } else {
                m.RemoveTriangle(0);
                m.RemoveTriangle(1);
            }
            if (twice)
                MeshEditor.Append(m, new DMesh3(m));
            return new DMesh3(m, true);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void ASurfaceThatClosesAnOpening_IsNotMarked(bool hollow, bool twice)
        {
            DMesh3 m = WithOpenings(hollow, twice);
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repaired(Invariance.Transformed(m, s));
                Assert.InRange(Volume(r.Mesh) / (s.Scale * s.Scale * s.Scale), hollow ? 43.9 : 47.9, hollow ? 44.1 : 48.1);
                Assert.True((r.ResultLosses & Divided) == 0, s.Name + " " + r.DividedSpaceShare);
                Assert.True(!(r.DividedSpaceShare > 0), s.Name + " " + r.DividedSpaceShare);
            }
        }

        [Fact]
        public void ANotchWithoutItsFaces_AndABlock_AreNotMarked()
        {
            foreach (DMesh3 m in new[] { WithNotch(false), WithNotch(true), Box(0, 0, 0, 4, 4, 3) })
                Assert.Equal(MeshRobustRepair.Losses.None, Repaired(m).ResultLosses);
        }

        // (Find on its own: the pieces that count, and those that don't)
        static List<MeshRobustRepairDividedSpace.Cut> Find(DMesh3 given, DMesh3 result, bool serial = false)
        {
            return MeshRobustRepairDividedSpace.Find(given, result, Math.Abs(Volume(result)), () => false, serial);
        }

        /// <summary> how often a repair that ended with this result asks CancelF for the mark, after the result stands (for tests that cancel at every call) </summary>
        internal static int Questions(DMesh3 given, MeshRobustRepair r)
        {
            int n = 1;
            if (r.ResultPath == MeshRobustRepair.ResultPaths.PassThrough)
                return 0;
            MeshRobustRepairDividedSpace.Find(given, r.Mesh, Math.Abs(Volume(r.Mesh)), () => { System.Threading.Interlocked.Increment(ref n); return false; });
            return n;
        }

        [Fact]
        public void ACut_IsWorthTheSmallerPart_AndOnlyWhereTheSpaceIsClosed()
        {
            // a closed block, and a "result" that ends at a plane through it: a quarter of the block is cut off
            DMesh3 block = Box(0, 0, 0, 4, 4, 4), part = Box(0, 0, 0, 4, 4, 3);
            MeshRobustRepairDividedSpace.Cut cut = Assert.Single(Find(block, part));
            Assert.InRange(cut.Volume, 15.9, 16.1);
            Assert.InRange(cut.Box.Min.z, 2.99, 3.01);
            Assert.InRange(cut.Box.Max.z, 2.99, 3.01);

            // with a small window beside the plane: the points of the cut that see out of it do not count, the others do
            DMesh3 withWindow = FineBox(0, 0, 0, 4, 4, 4, 10);
            foreach (int t in withWindow.TriangleIndices().ToList()) {
                Vector3d c = withWindow.GetTriCentroid(t);
                if (c.x > 3.99 && c.y > 1.6 && c.y < 2.4 && c.z > 3.2 && c.z < 3.6)
                    withWindow.RemoveTriangle(t);
            }
            Assert.InRange(Assert.Single(Find(withWindow, part)).Volume, 10, 15.5);

            // another body beyond the wall of the file: the space ends at the wall
            DMesh3 blockAndMore = new DMesh3(block), partAndMore = new DMesh3(part);
            foreach (DMesh3 m in new[] { blockAndMore, partAndMore })
                MeshEditor.Append(m, Box(-1, -1, 4.5, 5, 5, 5));
            Assert.InRange(Assert.Single(Find(blockAndMore, partAndMore)).Volume, 15.9, 16.1);

            // the same with one face gone, away from the plane or beside it: the space is not closed, a way out is found
            foreach (Vector3d gone in new[] { Vector3d.AxisZ, Vector3d.AxisX }) {
                DMesh3 open = new DMesh3(block);
                foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).Dot(gone) > 0.9).ToList())
                    open.RemoveTriangle(t);
                Assert.Equal(10, open.TriangleCount);
                Assert.Empty(Find(open, part));
            }

            // a window of 1 x 1 in a wall leaves it open too (a pumpkin with eyes is no closed space), but one square of 1/8 is a gap
            DMesh3 fine = FineBox(0, 0, 0, 4, 4, 4, 4), finer = FineBox(0, 0, 0, 4, 4, 4, 32);
            foreach (DMesh3 m in new[] { fine, finer }) {
                double side = m == fine ? 1 : 1.0 / 8;
                Assert.Single(Find(m, part));
                List<int> window = m.TriangleIndices().Where(t => m.GetTriNormal(t).x > 0.9 && m.GetTriCentroid(t).y > 2 && m.GetTriCentroid(t).y < 2 + side && m.GetTriCentroid(t).z > 1 && m.GetTriCentroid(t).z < 1 + side).ToList();
                Assert.Equal(2, window.Count);
                foreach (int t in window)
                    m.RemoveTriangle(t);
                Assert.Equal(m == fine ? 0 : 1, Find(m, part).Count);
            }

            // the surface of the file itself divides nothing
            Assert.Empty(Find(block, block));
        }

        [Fact]
        public void TwoBodiesThatTouch_AreNotCut()
        {
            // two boxes on each other, both open where they touch: closed on their own they are solid on both sides of the new surface. With one of them alone half of the space is empty
            DMesh3 lower = Box(0, 0, 0, 4, 4, 3), upper = Box(0, 0, 3, 4, 4, 6), both = new DMesh3(lower), given = new DMesh3();
            MeshEditor.Append(both, upper);
            foreach (DMesh3 box in new[] { lower, upper }) {
                DMesh3 open = new DMesh3(box);
                foreach (int t in open.TriangleIndices().Where(t => Math.Abs(open.GetTriCentroid(t).z - 3) < 0.01).ToList())
                    open.RemoveTriangle(t);
                Assert.Equal(10, open.TriangleCount);
                MeshEditor.Append(given, open);
            }
            Assert.Empty(Find(given, both));
            Assert.InRange(Assert.Single(Find(given, lower)).Volume, 47.5, 48.5);
            Assert.InRange(Assert.Single(Find(given, upper)).Volume, 47.5, 48.5);
        }

        [Fact]
        public void ParallelEqualsSerial_AndEveryRunIsTheSame()
        {
            DMesh3 m = Notch(false, 3, false), r = Repaired(m).Mesh;
            List<MeshRobustRepairDividedSpace.Cut> serial = Find(m, r, true);
            Assert.NotEmpty(serial);
            for (int k = 0; k < 5; ++k)
                Assert.Equal(serial.Select(c => (c.Volume, c.Box.Min, c.Box.Max)), Find(m, r).Select(c => (c.Volume, c.Box.Min, c.Box.Max)));
        }

        [Fact]
        public void ASecondRepairWithTheSameInstance_StartsAnew()
        {
            var r = new MeshRobustRepair(Notch(false, 1, true)) { SolidifyResolution = Resolution };
            Assert.True(r.Apply());
            double share = r.DividedSpaceShare;
            Assert.True(share > 0.01);
            // (the result of the first is closed: nothing to repair)
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.DividedSpaceShare));
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);

            Assert.Equal(share, Repaired(Notch(false, 1, true)).DividedSpaceShare);
            MeshRobustRepair off = Repaired(Notch(false, 1, true), x => x.MarkLostSurface = false);
            Assert.True(double.IsNaN(off.DividedSpaceShare));
            Assert.Equal(MeshRobustRepair.Losses.None, off.ResultLosses & Divided);
        }

        [Theory]
        [InlineData(false, 2, true)]
        [InlineData(true, 2, true)]
        [InlineData(false, 2, false)]       // (without a new surface the exact step fills a part of it, where the squares are small enough and the block is turned)
        [InlineData(true, 3, false)]
        public void ThePipeline_RefusesOrMarksThePartlyFilledNotch(bool edge, int n, bool newSurface)
        {
            // (the tool is away from the notch)
            DMesh3 tool = Box(-1, -1, -1, 1, 1, 1);
            var turned = new Similarity("turned", 1, Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37), Vector3d.Zero);
            foreach (Similarity s in newSurface ? new[] { Similarity.Identity, Similarity.Rotated, Similarity.Utm } : new[] { turned }) {
                DMesh3 a = Invariance.Transformed(Notch(edge, n, true), s), b = Invariance.Transformed(tool, s);
                foreach (bool strict in new[] { false, true }) {
                    var p = new SolidBooleanPipeline(a, b, Ops.Difference) {
                        RepairOnRefusal = true, RepairOnRefusalNewSurface = newSurface, RepairOnRefusalRefuseNotConfirmed = strict, RobustRepairSetupForTests = r => r.SolidifyResolution = Resolution
                    };
                    bool ok = p.Compute();
                    string text = s.Name + " strict " + strict + ": " + p.Status + " " + p.Error + " " + p.Report.DividedSpaceVolumeShare;
                    Assert.True(ok != strict, text);
                    if (strict) {
                        // (the report of a refusal is that of the first refusal; what the repair came to is in the route)
                        Assert.Contains("walls around a space on all sides", string.Join(" ", p.Report.Route.Select(x => x.Change)));
                        Assert.NotNull(p.Report.UnconfirmedResult);
                    } else {
                        Assert.InRange(p.Report.DividedSpaceVolumeShare, p.RepairOnRefusalMaxResultError, 0.1);
                        Assert.True(p.Report.RepairVolumeNotConfirmed, text);
                    }
                }
            }
        }

        [Theory]
        [InlineData(-28)]       // (the areas are below 2e-16, where Vector3d.Normalized gives zero)
        [InlineData(-40)]
        public void ThePipeline_GivesTheSameShare_ForATinyModel(int power)
        {
            double share(int k)
            {
                var s = new Similarity("2^" + k, Math.Pow(2, k), Matrix3d.Identity, Vector3d.Zero);
                var p = new SolidBooleanPipeline(Invariance.Transformed(Notch(true, 4, false), s), Invariance.Transformed(Box(-0.5, -0.5, -0.5, 0.6, 0.6, 0.6), s), Ops.Union) {
                    RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => r.SolidifyResolution = Resolution
                };
                Assert.True(p.Compute(), s.Name + ": " + p.Status + " " + p.Error);
                return p.Report.DividedSpaceVolumeShare;
            }
            double want = share(0);
            Assert.True(want > 0.005, want.ToString());
            Assert.Equal(want, share(power));
        }

        [Fact]
        public void ThePipeline_LeavesARepairedOpeningAlone()
        {
            var p = new SolidBooleanPipeline(WithOpenings(true, false), Box(-1, -1, -1, 0.5, 0.5, 0.5), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RobustRepairSetupForTests = r => r.SolidifyResolution = Resolution };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, p.Report.DividedSpaceVolumeShare);
        }

        // the faces over the notch lie a hair above it, so nothing is joined to its walls
        [Theory]
        [InlineData(false, 1e-5)] [InlineData(false, 1e-4)] [InlineData(true, 1e-4)]
        public void ANotchBelowAGap_IsMarked(bool edge, double gap)
        {
            DMesh3 m = Notch(edge, 1, false);
            double away = gap * m.CachedBounds.DiagonalLength, empty = 48 - (edge ? Edge : Corner);
            var moved = new HashSet<int>();
            foreach (int t in m.TriangleIndices())
                if (t >= WithNotch(edge).TriangleCount)
                    foreach (int v in m.GetTriangle(t).array)
                        if (moved.Add(v))
                            m.SetVertex(v, m.GetVertex(v) + away * m.GetTriNormal(t));
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repaired(Invariance.Transformed(m, s));
                double filled = (Volume(r.Mesh) / (s.Scale * s.Scale * s.Scale) - empty) / (48 - empty);
                Assert.True(filled > 0.05 && filled < 0.95, s.Name + " " + filled + ": the test shows nothing any more");
                Assert.True((r.ResultLosses & Divided) != 0, s.Name);
            }
        }

        // the other body covers the whole notch: the result is the same whether the notch is solid or empty
        [Fact]
        public void ACutThatIsNotInTheResult_IsNoReasonToRefuse()
        {
            DMesh3 m = Notch(false, 1, true);
            foreach (Similarity s in Similarity.All()) {
                SolidBooleanPipeline union(DMesh3 other) => new SolidBooleanPipeline(Invariance.Transformed(m, s), Invariance.Transformed(other, s), Ops.Union) {
                    RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = true, RobustRepairSetupForTests = r => r.SolidifyResolution = Resolution };
                SolidBooleanPipeline beside = union(Box(10, 0, 0, 11, 1, 1)), over = union(Box(2.3, 2.3, 1.3, 6, 6, 6));
                Assert.False(beside.Compute(), s.Name);
                Assert.Contains("walls around a space on all sides", string.Join(" ", beside.Report.Route.Select(x => x.Change)));
                Assert.True(over.Compute(), s.Name + " " + over.Error);
                Assert.Equal(0, over.Report.DividedSpaceVolumeShare);
                double scale = s.Scale * s.Scale * s.Scale, want = 48 + 3.7 * 3.7 * 4.7 - 1.7 * 1.7 * 1.7;
                Assert.InRange(Volume(over.Result) / scale, want - 0.05, want + 0.05);
            }
        }

        // the hollow of a thin shell has a hole, so its free edges are near to the outer wall: they still count as free, and the surface that closes the hole is no cut
        // (on Find alone, with the hole closed as the repair does it: a repair of this shell takes 25 s)
        [Fact]
        public void AHoleInTheInnerWallOfAThinShell_IsNotMarked()
        {
            DMesh3 ball(double radius) => new Sphere3Generator_NormalizedCube { EdgeVertices = 16, Radius = radius }.Generate().MakeDMesh();
            DMesh3 inner = new DMesh3(ball(0.99), true, false, false), file = new DMesh3(ball(1), true, false, false), result = new DMesh3(file);
            foreach (int t in new List<int>(inner.TriangleIndices()))
                if (inner.GetTriCentroid(t).Normalized.Dot(new Vector3d(1, 0.4, 0.2).Normalized) > 0.95)
                    inner.RemoveTriangle(t);
            inner.ReverseOrientation();
            MeshEditor.Append(file, inner);
            Assert.True(new SimpleHoleFiller(inner, Assert.Single(new MeshBoundaryLoops(inner).Loops)).Fill());
            MeshEditor.Append(result, inner);
            Assert.True(result.IsClosed());
            Assert.InRange(Math.Abs(Volume(result)), 0.11, 0.2);
            Assert.Empty(Find(file, result));

            // (without the hole's free edges the same surface is a cut: the test can see one)
            DMesh3 whole = new DMesh3(ball(0.99), true, false, false);
            whole.ReverseOrientation();
            DMesh3 closed = new DMesh3(ball(1), true, false, false);
            MeshEditor.Append(closed, whole);
            Assert.Single(Find(closed, result));
        }

        // the caller is asked every 64 triangles, not for each one (#4428), and whatever question it says yes to, there is no answer
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Cancel_IsAskedOnceInAWhile(bool serial)
        {
            DMesh3 file = FineBox(0, 0, 0, 1, 1, 1, 20), result = FineBox(0, 0, 0, 1, 1, 1.0001, 20);
            int n = result.TriangleCount, asked = 0;
            Assert.True(n > 4000);
            Assert.NotNull(MeshRobustRepairDividedSpace.Find(file, result, 1, () => System.Threading.Interlocked.Increment(ref asked) < 0, serial));
            Assert.InRange(asked, n / 64, n / 64 + 3);
            int all = asked;
            for (int stop = 0; stop < all; ++stop) {
                asked = 0;
                // (yes to this one question only: it must not be forgotten)
                Assert.Null(MeshRobustRepairDividedSpace.Find(file, result, 1, () => System.Threading.Interlocked.Increment(ref asked) == stop + 1, serial));
                Assert.True(serial == false || asked == stop + 1, stop + " " + asked);
            }
        }
    }
}
