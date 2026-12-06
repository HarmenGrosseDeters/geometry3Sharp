// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Direct unit and internal-counter tests for #2114 Approach A (kept separate from
    /// MeshMiteredOffsetTests.Cancel2Chain.cs so the base-compatible file compiles cleanly against master
    /// under tools/new_tests_on_base.py).
    /// </summary>
    public class MeshMiteredOffsetTests_Cancel2ChainInternals
    {
        static DMesh3 SingleTriangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c);
            m.AppendTriangle(ia, ib, ic);
            return m;
        }

        [Fact]
        public void CancelExactOppositeTriangles_DirectUnitAndMutantGuards()
        {
            Vector3d p0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d p1 = new Vector3d(1.0, 0.0, 0.0);
            Vector3d p2 = new Vector3d(0.0, 1.0, 0.0);

            // 1. Exact opposite pair (including cyclic rotation (p1, p0, p2)) cancels cleanly to empty.
            {
                DMesh3 a = SingleTriangle(p0, p1, p2);
                DMesh3 b = SingleTriangle(p1, p0, p2);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, b, out int cancelled);
                Assert.Equal(1, cancelled);
                Assert.Equal(0, res.TriangleCount);
            }

            // 2. Near-opposite pair differing by 1 ULP must NEVER cancel (kills near-opposite tolerance mutant).
            {
                double oneUlpUp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1);
                Vector3d p1Near = new Vector3d(oneUlpUp, 0.0, 0.0);
                DMesh3 a = SingleTriangle(p0, p1, p2);
                DMesh3 b = SingleTriangle(p0, p2, p1Near);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, b, out int cancelled);
                Assert.Equal(0, cancelled);
                Assert.Equal(2, res.TriangleCount);
            }

            // 3. Same-orientation duplicate pair (with cyclic shift) must NEVER cancel (kills same-orientation mutant).
            {
                DMesh3 a = SingleTriangle(p0, p1, p2);
                DMesh3 b = SingleTriangle(p1, p2, p0);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, b, out int cancelled);
                Assert.Equal(0, cancelled);
                Assert.Equal(2, res.TriangleCount);
            }

            // 4. Multiplicity +2 and -1 cancels 1 pair and leaves 1 forward triangle with preserved orientation;
            //    symmetric +1 and -2 cancels 1 pair and leaves 1 backward triangle.
            {
                DMesh3 a = SingleTriangle(p0, p1, p2);
                int ia = a.AppendVertex(p0), ib = a.AppendVertex(p1), ic = a.AppendVertex(p2);
                a.AppendTriangle(ia, ib, ic);
                DMesh3 b = SingleTriangle(p0, p2, p1);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, b, out int cancelled);
                Assert.Equal(1, cancelled);
                Assert.Equal(1, res.TriangleCount);
                Index3i t = res.GetTriangle(0);
                Assert.True((res.GetVertex(t.b) - res.GetVertex(t.a)).Cross(res.GetVertex(t.c) - res.GetVertex(t.a)).z > 0);

                DMesh3 b2 = SingleTriangle(p0, p2, p1);
                int jb = b2.AppendVertex(p0), jc = b2.AppendVertex(p2), ja = b2.AppendVertex(p1);
                b2.AppendTriangle(jb, jc, ja);
                DMesh3 resNeg = MeshMiteredOffset.CancelExactOppositeTriangles(SingleTriangle(p0, p1, p2), b2, out int cancelledNeg);
                Assert.Equal(1, cancelledNeg);
                Assert.Equal(1, resNeg.TriangleCount);
                Index3i tn = resNeg.GetTriangle(0);
                Assert.True((resNeg.GetVertex(tn.b) - resNeg.GetVertex(tn.a)).Cross(resNeg.GetVertex(tn.c) - resNeg.GetVertex(tn.a)).z < 0);
            }

            // 5. -0.0 and +0.0 coordinates are equal exact positions and cancel.
            {
                DMesh3 a = SingleTriangle(new Vector3d(-0.0, 0.0, -0.0), p1, p2);
                DMesh3 b = SingleTriangle(new Vector3d(0.0, -0.0, 0.0), p2, p1);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, b, out int cancelled);
                Assert.Equal(1, cancelled);
                Assert.Equal(0, res.TriangleCount);
            }

            // 6. Degenerate triangle (coincident vertices) is skipped.
            {
                DMesh3 a = SingleTriangle(p0, p0, p1);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(a, null, out int cancelled);
                Assert.Equal(0, cancelled);
                Assert.Equal(0, res.TriangleCount);
            }

            // 7. Two adjacent unit cubes sharing face x=1 with matching diagonal (1,0,0)-(1,1,1):
            //    2 opposite shared triangles cancel, leaving a 20-triangle winding-closed 2-cycle.
            {
                DMesh3 MakeUnitBox(double x0)
                {
                    var m = new DMesh3();
                    int v000 = m.AppendVertex(new Vector3d(x0, 0, 0));
                    int v100 = m.AppendVertex(new Vector3d(x0 + 1, 0, 0));
                    int v110 = m.AppendVertex(new Vector3d(x0 + 1, 1, 0));
                    int v010 = m.AppendVertex(new Vector3d(x0, 1, 0));
                    int v001 = m.AppendVertex(new Vector3d(x0, 0, 1));
                    int v101 = m.AppendVertex(new Vector3d(x0 + 1, 0, 1));
                    int v111 = m.AppendVertex(new Vector3d(x0 + 1, 1, 1));
                    int v011 = m.AppendVertex(new Vector3d(x0, 1, 1));
                    // -Z, +Z, -Y, +Y
                    m.AppendTriangle(v000, v010, v110); m.AppendTriangle(v000, v110, v100);
                    m.AppendTriangle(v001, v101, v111); m.AppendTriangle(v001, v111, v011);
                    m.AppendTriangle(v000, v100, v101); m.AppendTriangle(v000, v101, v001);
                    m.AppendTriangle(v010, v011, v111); m.AppendTriangle(v010, v111, v110);
                    // -X and +X using identical diagonal (y=0,z=0)-(y=1,z=1)
                    m.AppendTriangle(v000, v001, v011); m.AppendTriangle(v000, v011, v010);
                    m.AppendTriangle(v100, v111, v101); m.AppendTriangle(v100, v110, v111);
                    return m;
                }
                DMesh3 left = MakeUnitBox(0.0);
                DMesh3 right = MakeUnitBox(1.0);
                DMesh3 res = MeshMiteredOffset.CancelExactOppositeTriangles(left, right, out int cancelled);
                Assert.Equal(2, cancelled);
                Assert.Equal(20, res.TriangleCount);
                Assert.True(ExactMeshBoolean.IsWindingClosed(res));

                // 8. Non-manifold shared edge: two diagonally touching boxes [0,1]^3 and [1,2]x[1,2]x[0,1] share
                //    vertical edge (1,1,0)-(1,1,1) with 4 incident faces; unwelded output stays winding-closed.
                DMesh3 diag = MakeUnitBox(1.0);
                MeshTransforms.Translate(diag, new Vector3d(0, 1, 0));
                DMesh3 resNM = MeshMiteredOffset.CancelExactOppositeTriangles(left, diag, out int cancelledNM);
                Assert.Equal(0, cancelledNM);
                Assert.Equal(24, resNM.TriangleCount);
                Assert.True(ExactMeshBoolean.IsWindingClosed(resNM));
            }
        }

        [Fact]
        public void InternalCounters_AndPreCheckFallbackFlag_VerifiedAcrossModes()
        {
            // 1. Outward clean input: cancels > 2000 pairs, pieces < 25k, coplanar tests < 35k, no fallback.
            DMesh3 boxCyl = QuadBooleanScenarioShapes.Shape("box-cyl");
            var opOut = new MeshMiteredOffset {
                Mesh = new DMesh3(boxCyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 1.5
            };
            Assert.True(opOut.Compute() && opOut.Status == MeshMiteredOffset.OffsetStatus.Success);
            Assert.False(opOut.OutwardPreCheckFellBack);
            Assert.True(opOut.CancelledTrianglePairs > 2000, $"CancelledTrianglePairs={opOut.CancelledTrianglePairs}");
            Assert.True(opOut.BooleanPieces > 0 && opOut.BooleanPieces < 25000, $"BooleanPieces={opOut.BooleanPieces}");
            Assert.True(opOut.BooleanCoplanarTests < 35000, $"BooleanCoplanarTests={opOut.BooleanCoplanarTests}");

            // 2. Non-convex Inward (general boolean path): cancels internal walls inside combined only.
            var opIn = new MeshMiteredOffset {
                Mesh = new DMesh3(boxCyl),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.04,
                MiterLimit = 1.5
            };
            Assert.True(opIn.Compute() && opIn.Status == MeshMiteredOffset.OffsetStatus.Success);
            Assert.False(opIn.OutwardPreCheckFellBack);
            Assert.True(opIn.CancelledTrianglePairs > 0, $"Inward CancelledTrianglePairs={opIn.CancelledTrianglePairs}");
            Assert.True(opIn.BooleanPieces > 0);

            // 3. DoubleSided: cancels internal walls and opposing +/-n prism bottoms.
            DMesh3 wedge = QuadBooleanScenarioShapes.Shape("wedge");
            var opDbl = new MeshMiteredOffset {
                Mesh = new DMesh3(wedge),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.04,
                MiterLimit = 1.5
            };
            Assert.True(opDbl.Compute() && opDbl.Status == MeshMiteredOffset.OffsetStatus.Success);
            Assert.False(opDbl.OutwardPreCheckFellBack);
            Assert.True(opDbl.CancelledTrianglePairs > 500, $"DoubleSided CancelledTrianglePairs={opDbl.CancelledTrianglePairs}");

            // 4. Inside-out component with positive net volume (+8 - 1 = +7) in Outward mode: passes the early volume
            //    check, reaches the Outward pre-check, fails pre-check (OutwardPreCheckFellBack = true), and refuses as InsideOut.
            DMesh3 posBox = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(2, 2, 2), 1);
            DMesh3 revBox = QuadBooleanScenarioShapes.Box(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1), 1);
            revBox.ReverseOrientation();
            var mixedInsideOut = new DMesh3(posBox);
            MeshEditor.Append(mixedInsideOut, revBox);
            var opRev = new MeshMiteredOffset {
                Mesh = mixedInsideOut,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.False(opRev.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, opRev.Status);
            Assert.True(opRev.OutwardPreCheckFellBack);

            // 5. Overlapping same-orientation shells in Outward mode: call 1 falls back (setting OutwardPreCheckFellBack)
            //    and takes the existing self-overlap resolution path.
            DMesh3 a = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1), 2);
            var overlap = new DMesh3(a);
            MeshEditor.Append(overlap, b);
            var opOv = new MeshMiteredOffset {
                Mesh = overlap,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(opOv.Compute() && opOv.Status == MeshMiteredOffset.OffsetStatus.Success);
            Assert.True(opOv.OutwardPreCheckFellBack);

            // 6. Even negative-winding shells (large positive box +8 and two coincident reversed shells -2, net +6 > 0):
            //    pre-check detects WindingOutsideZeroOneOfInput[0] == true, falls back, and negCheck refuses as InsideOut.
            var evenNeg = new DMesh3(posBox);
            MeshEditor.Append(evenNeg, revBox);
            MeshEditor.Append(evenNeg, revBox);
            var opEvenNeg = new MeshMiteredOffset {
                Mesh = evenNeg,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.False(opEvenNeg.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, opEvenNeg.Status);
            Assert.True(opEvenNeg.OutwardPreCheckFellBack);
        }
    }
}
