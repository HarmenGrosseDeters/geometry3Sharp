using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.LostParts (#3499): a refused repair names every separate part of the input that its result lacks. </summary>
    public class MeshRobustRepairNamedLostPartsTests
    {
        // a unit box without the first skip triangles
        internal static DMesh3 OpenBox(Vector3d lo, int skip)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(lo + 0.5 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (int t in m.TriangleIndices().Take(skip).ToList())
                m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

        static DMesh3 Disc(Vector3d c, double r, int n)
        {
            var m = new DMesh3();
            int o = m.AppendVertex(c);
            int[] v = Enumerable.Range(0, n).Select(i => m.AppendVertex(c + new Vector3d(r * Math.Cos(2 * Math.PI * i / n), r * Math.Sin(2 * Math.PI * i / n), 0))).ToArray();
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(o, v[i], v[(i + 1) % n]);
            return m;
        }

        // an open box and two loose discs; the triangles of the discs are 10..21 and 22..29
        static DMesh3 BoxWithTwoDiscs()
        {
            DMesh3 m = OpenBox(Vector3d.Zero, 2);
            MeshEditor.Append(m, Disc(new Vector3d(2, 2, 2), 0.01, 12));
            MeshEditor.Append(m, Disc(new Vector3d(-3, 0, 1), 0.02, 8));
            return m;
        }

        [Fact]
        public void EveryLostPart_IsNamed_WithItsTrianglesBoxAndShare()
        {
            DMesh3 input = BoxWithTwoDiscs();
            double area = MeshMeasurements.AreaT(input, input.TriangleIndices());
            var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Equal(2, r.LostParts.Count);
            Assert.Equal(Enumerable.Range(10, 12), r.LostParts[0].TriangleIds);
            Assert.Equal(Enumerable.Range(22, 8), r.LostParts[1].TriangleIds);
            foreach (MeshRobustRepair.LostPart p in r.LostParts) {
                Assert.True(p.Open);
                Assert.Equal(MeshMeasurements.AreaT(input, p.TriangleIds) / area, p.AreaShare, 12);
                AxisAlignedBox3d box = MeshMeasurements.BoundsT(input, p.TriangleIds);
                Assert.Equal(box.Min, p.Bounds.Min);        // (in the input's coordinates: the working frame is a power of two)
                Assert.Equal(box.Max, p.Bounds.Max);
            }
        }

        [Fact]
        public void ASuccess_AndACancel_NameNothing_AndAReusedInstanceResets()
        {
            var r = new MeshRobustRepair(BoxWithTwoDiscs()) { WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.False(r.Apply());
            int[][] first = r.LostParts.Select(p => p.TriangleIds.ToArray()).ToArray();
            r.Mesh = BoxWithTwoDiscs();
            Assert.False(r.Apply());
            Assert.Equal(first, r.LostParts.Select(p => p.TriangleIds.ToArray()));
            r.Mesh = OpenBox(Vector3d.Zero, 2);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Empty(r.LostParts);
            r.Mesh = BoxWithTwoDiscs();
            r.CancelF = () => true;
            Assert.False(r.Apply());
            Assert.Empty(r.LostParts);
            // (cancelled after the check has refused the result)
            r.Mesh = BoxWithTwoDiscs();
            r.CancelF = () => r.ResultPath != MeshRobustRepair.ResultPaths.None;
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Empty(r.LostParts);
        }

        [Fact]
        public void AClosedLostPart_IsNamedAsClosed()
        {
            DMesh3 input = OpenBox(Vector3d.Zero, 0), kept = new DMesh3(input);
            MeshEditor.Append(input, OpenBox(new Vector3d(5, 0, 0), 0));
            var r = new MeshRobustRepair(input) { RepairF = m => new DMesh3(kept), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, MinVolumeIoU = 0.1, NoCompletion = true };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostSeparatePart, r.ResultReason);
            MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
            Assert.False(lost.Open);
            Assert.Equal(Enumerable.Range(12, 12), lost.TriangleIds);
            Assert.Equal(0.5, lost.AreaShare, 12);
        }

        [Fact]
        public void ALostPartWhoseHoleWasCapped_HasItsOwnTrianglesOnly()
        {
            // a box with a curved sheet through it (capped before the repair) and a box apart; the first is taken out of the result
            DMesh3 input = RobustRepairCurvedSheetFrameTests.BoxWithCurvedSheet();
            int own = input.TriangleCount;
            double size = input.GetBounds().MaxDim, middle = input.GetBounds().Max.x + size;
            MeshEditor.Append(input, OpenBox(new Vector3d(middle + size, 0, 0), 0));
            double end = input.GetBounds().Max.x;
            var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, NoCompletion = true,
                AfterApplyCoreTestHook = result => {
                    double cut = result.GetBounds().Max.x * (middle / end);         // (in the working frame)
                    if (result.GetBounds().Min.x < cut)
                        foreach (int t in result.TriangleIndices().Where(t => result.GetTriCentroid(t).x < cut).ToList())
                            result.RemoveTriangle(t, true, false);
                }
            };
            Assert.False(r.Apply());
            Assert.Equal(1, r.CurvedSheetsCapped);
            MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
            Assert.Equal(Enumerable.Range(0, own), lost.TriangleIds);
            Assert.True(lost.Open);         // (as in the input, not closed by its cap)
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Equal(MeshMeasurements.AreaT(input, lost.TriangleIds) / MeshMeasurements.AreaT(input, input.TriangleIndices()), lost.AreaShare, 12);
        }

        // every triangle with corners of its own, as many web models store their faces
        internal static DMesh3 Unjoined(DMesh3 m)
        {
            var u = new DMesh3();
            foreach (Index3i t in m.Triangles()) {
                int a = u.AppendVertex(m.GetVertex(t.a));
                u.AppendVertex(m.GetVertex(t.b));
                u.AppendVertex(m.GetVertex(t.c));
                u.AppendTriangle(a, a + 1, a + 2);
            }
            return u;
        }

        static DMesh3 Ball(Vector3d c, double r, bool inward)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            if (inward)
                m.ReverseOrientation();
            return m;
        }

        // the repair's result is replaced by the kept mesh (a stage that loses the rest)
        static MeshRobustRepair Losing(DMesh3 input, DMesh3 kept)
        {
            return new MeshRobustRepair(input) { RepairF = m => new DMesh3(kept), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, MinVolumeIoU = 0.1, NoCompletion = true };
        }

        [Theory]
        [InlineData("ball", false, false)]
        [InlineData("ball stored inside out", false, false)]
        [InlineData("disc in two layers", true, false)]
        [InlineData("disc twice, the same side up, in two layers", true, false)]
        [InlineData("curved sheet in two layers", true, false)]
        [InlineData("ball with a gap", true, false)]
        public void ALostPart_IsOpen_OnlyIfItEnclosesNothing(string kind, bool open, bool hollow)
        {
            DMesh3 part = Ball(new Vector3d(5, 0, 0), 0.5, kind == "ball stored inside out");
            if (kind == "ball with a gap") {
                part.RemoveTriangle(0, true, false);
            } else if (kind.EndsWith("layers")) {
                if (kind.StartsWith("disc"))
                    part = Disc(new Vector3d(5, 0, 0), 0.5, 12);
                else
                    foreach (int t in part.TriangleIndices().Where(t => part.GetTriCentroid(t).z < 0).ToList())
                        part.RemoveTriangle(t, true, false);
                DMesh3 back = new DMesh3(part);
                if (kind.Contains("same side") == false)
                    back.ReverseOrientation();
                MeshEditor.Append(part, back);
            }
            foreach (bool joined in new[] { true, false }) {
                DMesh3 kept = OpenBox(Vector3d.Zero, 0), input = new DMesh3(kept);
                MeshEditor.Append(input, joined ? part : Unjoined(part));
                MeshRobustRepair r = Losing(input, kept);
                Assert.False(r.Apply());
                MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
                Assert.Equal(open, lost.Open);
                Assert.Equal(hollow, lost.Hollow);
                Assert.Equal(open, r.ResultReason == MeshRobustRepair.LostFarOpenPart);
            }
        }

        /// <summary> a hollow space in a box whose sides are stored apart (so that the box of each side leaves the space alone): in the body that stays, and in one that is lost too </summary>
        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void ALostHollowSpace_IsNamedAsHollow(bool bodyLost, bool reversed)
        {
            DMesh3 body = OpenBox(Vector3d.Zero, 0), far = OpenBox(new Vector3d(5, 0, 0), 0);
            DMesh3 input = Unjoined(body);
            MeshEditor.Append(input, Ball(0.5 * Vector3d.One, 0.15, true));
            MeshEditor.Append(input, far);
            DMesh3 kept = new DMesh3(far);
            if (bodyLost == false)
                MeshEditor.Append(kept, body);
            if (reversed)
                input.ReverseOrientation();
            // (the wall is put back if the body around it is there: nothing is lost then)
            MeshRobustRepair back = Losing(new DMesh3(input), kept);
            Assert.Equal(bodyLost == false, back.Apply());
            Assert.Equal(bodyLost == false, back.HollowSpacesPutBack);
            Assert.Equal(bodyLost ? 2 : 0, back.LostParts.Count);
            // both checks see a space that is not put back: it is filled, and its wall is a lost part
            MeshRobustRepair both = Losing(new DMesh3(input), kept);
            both.NoHollowsPutBack = true;
            Assert.False(both.Apply());
            Assert.Equal(bodyLost ? 0 : 1, both.HollowSpacesFilled);
            if (bodyLost == false)
                Assert.Equal(MeshRobustRepair.HollowFilled + "; " + MeshRobustRepair.LostHollowSpace, both.ResultReason);
            MeshRobustRepair r = Losing(input, kept);
            r.NoHollowsPutBack = true;
            r.RefuseFilledHollows = false;      // (the check for lost parts does not depend on it)
            Assert.False(r.Apply());
            Assert.Equal(bodyLost ? 2 : 1, r.LostParts.Count);
            Assert.True(r.LostParts.Last().Hollow);
            Assert.False(r.LostParts.Last().Open);
            if (bodyLost) {
                Assert.False(r.LostParts[0].Hollow);
                Assert.False(r.LostParts[0].Open);
            } else
                Assert.Equal(MeshRobustRepair.LostHollowSpace, r.ResultReason);
        }

        /// <summary> the repair works on a copy without repeated triangles: the ids are those of the input all the same </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ALostPart_HasTheIdsOfTheInput_AlsoWithRepeatedTriangles(bool fullReading)
        {
            DMesh3 kept = OpenBox(Vector3d.Zero, 0), input = Unjoined(kept);
            Index3i first = input.GetTriangle(0);
            input.AppendTriangle(input.AppendVertex(input.GetVertex(first.a)), input.AppendVertex(input.GetVertex(first.b)), input.AppendVertex(input.GetVertex(first.c)));
            int before = input.MaxTriangleID;
            MeshEditor.Append(input, Ball(new Vector3d(5, 0, 0), 0.5, false));
            MeshRobustRepair r = Losing(new DMesh3(input), kept);
            r.FullReading = fullReading;
            Assert.False(r.Apply());
            Assert.Equal(1, r.RepeatedTrianglesDropped);
            MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
            Assert.Equal(Enumerable.Range(before, input.MaxTriangleID - before), lost.TriangleIds.OrderBy(t => t));
            Assert.False(lost.Open);
        }

        /// <summary> a part of 1e-9 at coordinates of 5e6 has no inside that its coordinates can tell: closed, not hollow </summary>
        [Fact]
        public void APartBelowTheResolutionOfItsCoordinates_IsNotCalledHollow()
        {
            foreach (int step in new[] { 4, 64, 1 << 20 }) {
                double h = step * Math.Pow(2, -30);     // (the coordinates' own step is 2^-30)
                var at = new Vector3d(5e6, 5e6, 5e6);
                DMesh3 input = OpenBox(Vector3d.Zero, 0);
                foreach (int v in input.VertexIndices())
                    input.SetVertex(v, at + h * input.GetVertex(v));
                Assert.Equal(MeshRobustRepairLostPartKind.Kind.Closed, new MeshRobustRepairLostPartKind(input).Of(input.TriangleIndices().ToList(), input.GetBounds().DiagonalLength));
            }
        }

        [Fact]
        public void APart_IsThere_UpToAQuarterOfItsDiagonal()
        {
            foreach (double scale in new[] { 1.0, Math.Pow(2, -500), Math.Pow(2, 400) }) {
                DMesh3 input = OpenBox(Vector3d.Zero, 0);
                MeshEditor.Append(input, OpenBox(new Vector3d(5, 0, 0), 0));
                MeshTransforms.Scale(input, scale);
                List<MeshRobustRepairLostParts.Part> parts = MeshRobustRepairLostParts.Parts(input);
                foreach ((double distance, int lost) in new[] { (0.24, 1), (0.26, 2) }) {
                    DMesh3 result = OpenBox(new Vector3d(-1 - distance * Math.Sqrt(3), 0, 0), 0);
                    MeshTransforms.Scale(result, scale);
                    Assert.Equal(lost, MeshRobustRepairLostParts.AllLost(parts, result).Count);
                }
            }
            // squared distances underflow to 0 here: nothing reads as lost, so a part that is there is not lost either
            DMesh3 tiny = OpenBox(Vector3d.Zero, 0);
            MeshEditor.Append(tiny, OpenBox(new Vector3d(5, 0, 0), 0));
            MeshTransforms.Scale(tiny, Math.Pow(2, -541));
            Assert.Empty(MeshRobustRepairLostParts.AllLost(MeshRobustRepairLostParts.Parts(tiny), tiny));
        }

        [Theory]
        [InlineData("ball, its largest triangle turned")]
        [InlineData("small ball and a larger one turned the other way, touching boxes")]
        [InlineData("box, a corner stored as 0 and as -0")]     // (their hashes differ on .NET Framework only)
        [InlineData("two boxes joined along an edge")]
        public void AnOddlyStoredSolid_IsClosed(string kind)
        {
            DMesh3 m;
            if (kind.StartsWith("ball")) {
                m = Ball(Vector3d.Zero, 1, false);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, (1 + 0.003 * v) * m.GetVertex(v));       // (one triangle is the largest by far more than rounding)
                m.ReverseTriOrientation(m.TriangleIndices().OrderByDescending(m.GetTriArea).First());
            } else if (kind.StartsWith("small")) {
                m = Ball(Vector3d.Zero, 0.5, false);
                DMesh3 fine = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh();        // (more solid, smaller triangles)
                MeshTransforms.Translate(fine, new Vector3d(1.5, 0, 0));
                fine.ReverseOrientation();
                MeshEditor.Append(m, fine);
            } else if (kind.StartsWith("box")) {
                m = Unjoined(OpenBox(Vector3d.Zero, 0));
                int v = m.VertexIndices().First(i => m.GetVertex(i) == Vector3d.Zero);
                m.SetVertex(v, new Vector3d(-0.0, -0.0, -0.0));
            } else {
                m = Unjoined(OpenBox(Vector3d.Zero, 0));        // (they share the edge x = y = 1)
                MeshEditor.Append(m, Unjoined(OpenBox(new Vector3d(1, 1, 0), 0)));
            }
            Assert.Equal(MeshRobustRepairLostPartKind.Kind.Closed, new MeshRobustRepairLostPartKind(m).Of(m.TriangleIndices().ToList(), m.GetBounds().DiagonalLength));
        }

        /// <summary> a solid stored inside another one is no hollow space </summary>
        [Fact]
        public void ALostInsert_IsClosed_AndNotHollow()
        {
            DMesh3 body = OpenBox(Vector3d.Zero, 0), input = Unjoined(body);
            MeshEditor.Append(input, Ball(0.5 * Vector3d.One, 0.15, false));
            MeshRobustRepair r = Losing(input, body);
            Assert.False(r.Apply());
            MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
            Assert.False(lost.Hollow);
            Assert.False(lost.Open);
        }

        /// <summary> not a list of every loss: a plain rectangle (2 triangles) is no part of the check; the search is reported where it ran </summary>
        [Fact]
        public void ALostRectangle_IsNotListed_AndTheSearchIsReported()
        {
            DMesh3 input = BoxWithTwoDiscs();
            int v = input.AppendVertex(new Vector3d(9, 0, 0));
            input.AppendVertex(new Vector3d(9, 0.1, 0));
            input.AppendVertex(new Vector3d(9, 0.1, 0.1));
            input.AppendVertex(new Vector3d(9, 0, 0.1));
            input.AppendTriangle(v, v + 1, v + 2);
            input.AppendTriangle(v, v + 2, v + 3);
            var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.False(r.Apply());
            Assert.Equal(new[] { 12, 8 }, r.LostParts.Select(p => p.TriangleIds.Count));
            Assert.True(r.LostPartsSearched);
            r.Mesh = OpenBox(Vector3d.Zero, 2);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.False(r.LostPartsSearched);
        }

        [Fact]
        public void AnEmptyResult_LacksEveryPart_AndNoResultNamesNone()
        {
            var empty = new MeshRobustRepair(BoxWithTwoDiscs()) { WrapInput = MeshRobustRepair.InputWraps.None, NoCompletion = true,
                AfterApplyCoreTestHook = result => {
                    foreach (int t in result.TriangleIndices().ToList())
                        result.RemoveTriangle(t, true, false);
                }
            };
            Assert.False(empty.Apply());
            Assert.Equal(new[] { 10, 12, 8 }, empty.LostParts.Select(p => p.TriangleIds.Count));
            // (no stage has a result)
            var none = new MeshRobustRepair(BoxWithTwoDiscs()) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = m => new DMesh3(), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, SkipSolidifyForTests = true };
            Assert.False(none.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.None, none.ResultPath);
            Assert.Empty(none.LostParts);
            Assert.False(none.LostPartsSearched);
        }

        [Fact]
        public void TheKindOfALostPart_IsTheSame_UnderSimilarities()
        {
            DMesh3 body = OpenBox(Vector3d.Zero, 0), input = Unjoined(body);
            MeshEditor.Append(input, Ball(0.5 * Vector3d.One, 0.15, true));
            MeshEditor.Append(input, Unjoined(Ball(new Vector3d(3, 0, 0), 0.1, false)));
            MeshEditor.Append(input, Disc(new Vector3d(-3, 0, 0), 0.1, 8));
            foreach (Similarity s in Similarity.All()) {
                var kind = new MeshRobustRepairLostPartKind(Invariance.Transformed(input, s));
                int n = body.TriangleCount, b = Ball(Vector3d.Zero, 1, false).TriangleCount;
                Func<int, int, MeshRobustRepairLostPartKind.Kind> of = (from, count) => {
                    List<int> ids = Enumerable.Range(from, count).ToList();
                    return kind.Of(ids, MeshRobustRepairLostParts.diagonal(MeshMeasurements.BoundsT(Invariance.Transformed(input, s), ids)));
                };
                Assert.True(of(0, n) == MeshRobustRepairLostPartKind.Kind.Closed, s.ToString());
                Assert.True(of(n, b) == MeshRobustRepairLostPartKind.Kind.Hollow, s.ToString());
                Assert.True(of(n + b, b) == MeshRobustRepairLostPartKind.Kind.Closed, s.ToString());
                Assert.True(of(n + 2 * b, 8) == MeshRobustRepairLostPartKind.Kind.Open, s.ToString());
            }
        }

        [Fact]
        public void Invariant_UnderSimilarities()
        {
            DMesh3 input = BoxWithTwoDiscs();
            foreach (Similarity s in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, s)) { WrapInput = MeshRobustRepair.InputWraps.None };
                Assert.False(r.Apply(), s.ToString());
                Assert.True(r.LostParts.Count == 2, s + ": " + r.ResultReason);
                Assert.Equal(Enumerable.Range(10, 12), r.LostParts[0].TriangleIds);
                AxisAlignedBox3d box = MeshMeasurements.BoundsT(Invariance.Transformed(input, s), r.LostParts[1].TriangleIds);
                Assert.True(box.Min.Distance(r.LostParts[1].Bounds.Min) <= 1e-12 * (box.DiagonalLength + box.Min.Length), s.ToString());
            }
        }
    }
}
