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
        public void InternalCounters_CleanModes_Verified()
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
            Assert.False(opOut.NonPositivePolyhedronFallback);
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
            Assert.False(opIn.NonPositivePolyhedronFallback);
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
            Assert.False(opDbl.NonPositivePolyhedronFallback);
            Assert.True(opDbl.CancelledTrianglePairs > 500, $"DoubleSided CancelledTrianglePairs={opDbl.CancelledTrianglePairs}");
        }

        [Fact]
        public void InternalCounters_PreCheckFallbacksAndUndecided_Verified()
        {
            // 1. Inside-out component with positive net volume (+8 - 1 = +7) in Outward mode: passes the early volume
            //    check, reaches the Outward pre-check, and refuses directly as InsideOut without running the full
            //    two-mesh union (L2: BooleanPieces is only workMesh's 24 triangles, CancelledTrianglePairs == 0).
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
            Assert.Equal("closed input mesh contains an inside-out shell", opRev.Error);
            Assert.True(opRev.OutwardPreCheckFellBack);
            Assert.True(opRev.OutwardDirectPreCheckExit);
            Assert.Equal(0, opRev.CancelledTrianglePairs);
            Assert.True(opRev.BooleanPieces <= 48, $"InsideOut should refuse directly from pre-check without two-mesh union; BooleanPieces={opRev.BooleanPieces}");

            // 5. Overlapping same-orientation shells in Outward mode: call 1 detects WindingOutsideZeroOne in pre-check
            //    and jumps straight to self-overlap resolution (setting OutwardPreCheckFellBack and OutwardDirectPreCheckExit).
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
            Assert.True(opOv.OutwardDirectPreCheckExit);

            // 6. Even negative-winding shells (large positive box +8 and two coincident reversed shells -2, net +6 > 0):
            //    pre-check detects WindingOutsideZeroOneOfInput[0] == true and negCheck refuses as InsideOut.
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

            // 7. InsideOutUndecided > 0 on pre-check (L1, kills mutant M7 removing "|| pre.InsideOutUndecided > 0"):
            //    even on a clean box, undecided pre-check rays refuse directly as InsideOut.
            var opUndecided = new MeshMiteredOffset {
                Mesh = new DMesh3(posBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5,
                OutwardPreCheckHook = pre => pre.InsideOutUndecided = 1
            };
            Assert.False(opUndecided.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, opUndecided.Status);
            Assert.True(opUndecided.OutwardPreCheckFellBack);
        }

        [Fact]
        public void FoldedPrism_TopCapOrientationGuard_FlagsAndFallsBackInOutwardMode()
        {
            // M1 direct unit check: a valid bottom cap (Orient3d(a0,b0,c0,a1) > 0) paired with an inverted top cap
            // (Orient3d(a1,b1,c1,a0) > 0) folds the prism into a negative-winding region. append_prism must still emit
            // the triangles (matching master) and set nonPositivePolyhedron = true.
            Vector3d a0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d b0 = new Vector3d(1.0, 0.0, 0.0);
            Vector3d c0 = new Vector3d(0.0, 1.0, 0.0);
            Vector3d a1 = new Vector3d(0.0, 0.0, 1.0);
            Vector3d b1 = new Vector3d(1.0, 0.0, 1.0);
            Vector3d c1 = new Vector3d(0.0, 1.0, 1.0);

            bool goodFlag = false;
            var goodDst = new DMesh3();
            Assert.True(MeshMiteredOffset.append_prism(goodDst, a0, b0, c0, a1, b1, c1, 0, 1, 2, ref goodFlag));
            Assert.False(goodFlag);
            Assert.Equal(8, goodDst.TriangleCount);

            // Swapping b1 and c1 keeps Orient3d(a0,b0,c0,a1) > 0 while inverting the top cap (Orient3d(a1,c1,b1,a0) > 0).
            bool foldedFlag = false;
            var foldedDst = new DMesh3();
            Assert.True(MeshMiteredOffset.append_prism(foldedDst, a0, b0, c0, a1, c1, b1, 0, 1, 2, ref foldedFlag));
            Assert.True(foldedFlag);
            Assert.Equal(8, foldedDst.TriangleCount);

            // Degenerate prism (b1 == b0 gives a zero-area side triangle, Orient3d == 0): must flag true (kills >= 0 -> > 0 mutant).
            bool degenFlag = false;
            var degenDst = new DMesh3();
            Assert.True(MeshMiteredOffset.append_prism(degenDst, a0, b0, c0, a1, b0, c1, 0, 1, 2, ref degenFlag));
            Assert.True(degenFlag);
            Assert.Equal(8, degenDst.TriangleCount);

            // M1 end-to-end constructed folded prism: a fat closed triangular prism on [0.25, 0.45]^3 (all dihedral
            // angles 45 or 90 degrees, zero thin blades) whose sloped face y + z = 0.70 contains a valid sliver
            // triangle (sa, sb, sc) with edge 1e-6 and vertices offset by 2-3 ULP (2^-54) in y and -z, so unitN =
            // (0, 1/sqrt(2), 1/sqrt(2)). Adding off = 0.25 * unitN moves the top cap into [0.5, 1.0) where 1 ULP =
            // 2^-53, strictly inverting the top cap (Orient3d(a1,b1,c1,a0) > 0) while Orient3d(a0,b0,c0,a1) > 0 holds.
            // Disjoint boxes at [-0.5,-0.45]^3 and [0.45,0.5]^3 pin the work-frame scale to exact identity (scaleExp = 0, origin = 0).
            double ulp = 5.5511151231257827e-17; // 2^-54 (1 ULP at 0.35)
            Vector3d sa = new Vector3d(0.30, 0.35, 0.35);
            Vector3d sb = new Vector3d(0.30 + 1e-6, 0.35 + 3 * ulp, 0.35 - 3 * ulp);
            Vector3d sc = new Vector3d(0.30 + 5e-7, 0.35 + 2 * ulp, 0.35 - 2 * ulp);
            Vector3d e1 = (sb - sa) * 1e6;
            Vector3d e2 = (sc - sa) * 1e6;
            Vector3d nRaw = e1.Cross(e2);
            Vector3d nUnit = nRaw / nRaw.Length;
            Vector3d off = 0.25 * nUnit;
            Assert.True(ExactPredicates.Orient3d(sa, sb, sc, sa + off) > 0);
            Assert.True(ExactPredicates.Orient3d(sa + off, sb + off, sc + off, sa) > 0);

            var mesh = new DMesh3();
            int p0 = mesh.AppendVertex(new Vector3d(0.25, 0.25, 0.25));
            int p1 = mesh.AppendVertex(new Vector3d(0.25, 0.45, 0.25));
            int p2 = mesh.AppendVertex(new Vector3d(0.25, 0.25, 0.45));
            int q0 = mesh.AppendVertex(new Vector3d(0.45, 0.25, 0.25));
            int q1 = mesh.AppendVertex(new Vector3d(0.45, 0.45, 0.25));
            int q2 = mesh.AppendVertex(new Vector3d(0.45, 0.25, 0.45));
            int isa = mesh.AppendVertex(sa), isb = mesh.AppendVertex(sb), isc = mesh.AppendVertex(sc);
            // Prism caps (-X and +X) and axis-aligned sides (-Z and -Y)
            mesh.AppendTriangle(p0, p2, p1);
            mesh.AppendTriangle(q0, q1, q2);
            mesh.AppendTriangle(p0, p1, q1); mesh.AppendTriangle(p0, q1, q0);
            mesh.AppendTriangle(p0, q0, q2); mesh.AppendTriangle(p0, q2, p2);
            // Sloped face (p2, q2, q1, p1) on y + z = 0.70 triangulated cleanly (non-overlapping) around (isa, isb, isc)
            mesh.AppendTriangle(isa, isb, isc);
            mesh.AppendTriangle(p2, q2, isb); mesh.AppendTriangle(p2, isb, isa);
            mesh.AppendTriangle(q2, q1, isb); mesh.AppendTriangle(q1, isc, isb);
            mesh.AppendTriangle(q1, p1, isc); mesh.AppendTriangle(p1, isa, isc);
            mesh.AppendTriangle(p1, p2, isa);
            // Anchor boxes preserve [-0.5, 0.5]^3 bounds (scaleExp = 0, origin = 0) without burying the sliver's
            // (0, +1, +1) prism inside certified octree cells, so NonPositivePolyhedronFallback is still exercised.
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(-0.45, -0.45, -0.45), 1));
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(0.45, -0.5, 0.45), new Vector3d(0.5, -0.45, 0.5), 1));
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, 0.45, -0.5), new Vector3d(-0.45, 0.5, -0.45), 1));
            Assert.True(mesh.IsClosed());
            Assert.True(ExactMeshBoolean.IsWindingClosed(mesh));

            var op = new MeshMiteredOffset {
                Mesh = mesh,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                MiterLimit = 1.5
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status}: {op.Error}");
            Assert.True(op.NonPositivePolyhedronFallback, "folded top-cap prism must trigger NonPositivePolyhedronFallback");
            Assert.True(op.OutwardPreCheckFellBack, "NonPositivePolyhedronFallback must send Outward to the two-mesh fallback");
            Assert.Equal(0, op.CancelledTrianglePairs);
            Assert.NotNull(op.Result);
            Assert.True(op.Result.IsClosed());
            Assert.True(op.Result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void EmitterPositiveOrientationGuards_EmitScaledCollinearAndEdgeWedgeNonConvex_FlagTrue()
        {
            // 1. ConvexPolyhedron.EmitScaled guard: a closed unit cube with a midpoint inserted on edge (5, 6) so
            //    the +Z face starts with three collinear vertices (5, mid, 6) -> fan triangulation emits a zero-area
            //    triangle (Orient3d == 0). EmitScaled succeeds and flags nonPositivePolyhedron = true.
            var cleanPoly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
            bool cleanPolyFlag = false;
            Assert.True(cleanPoly.EmitScaled(new DMesh3(), Vector3d.Zero, 1.0, ref cleanPolyFlag));
            Assert.False(cleanPolyFlag);

            var colPoly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
            int midIdx = colPoly.Verts.Count;
            colPoly.Verts.Add(new Vector3d(1.0, 0.0, 1.0)); // midpoint of vertex 5 (1,-1,1) and vertex 6 (1,1,1)
            colPoly.Faces[1] = new System.Collections.Generic.List<int> { 5, midIdx, 6, 7, 4 }; // +Z face
            colPoly.Faces[5] = new System.Collections.Generic.List<int> { 1, 2, 6, midIdx, 5 }; // +X face (keeps exact edge balance)
            bool colPolyFlag = false;
            var colDst = new DMesh3();
            Assert.True(colPoly.EmitScaled(colDst, Vector3d.Zero, 1.0, ref colPolyFlag));
            Assert.True(colPolyFlag, "EmitScaled must flag nonPositivePolyhedron when fan triangulation emits a collinear (Orient3d == 0) triangle");
            Assert.True(colDst.TriangleCount > 0);

            // 2. emit_edge_wedge guard: a 90-degree edge with miterLimit = 0.1 forces the bevel fallback to the
            //    single apex 0.1 * d * u, producing a concave dart profile [0, d*n1, 0.1*d*u, d*n2] whose fan
            //    triangles pass Orient3d but whose vertex centroid lies strictly outside the reflex outer faces.
            var emptyUmbrellas = new System.Collections.Generic.List<System.Collections.Generic.List<int>>[2];
            var emptyMap = new System.Collections.Generic.Dictionary<long, int>(PairKeys.Comparer);
            var emptyNormals = new Vector3d[0];
            Vector3d pa = new Vector3d(0.0, 0.0, 0.0), pb = new Vector3d(1.0, 0.0, 0.0), pc0 = new Vector3d(0.0, -1.0, 0.0);
            Vector3d n1 = new Vector3d(0.0, 1.0, 0.0), n2 = new Vector3d(0.0, 0.0, 1.0);

            bool cleanWedgeFlag = false;
            Assert.True(MeshMiteredOffset.emit_edge_wedge(new DMesh3(), pa, pb, 0, 1, pc0, n1, n2, 1.0, 4.0,
                isNegSide: false, 0, 0, emptyUmbrellas, emptyMap, emptyNormals, out _, ref cleanWedgeFlag));
            Assert.False(cleanWedgeFlag);

            bool concaveWedgeFlag = false;
            var wedgeDst = new DMesh3();
            Assert.True(MeshMiteredOffset.emit_edge_wedge(wedgeDst, pa, pb, 0, 1, pc0, n1, n2, 1.0, 0.1,
                isNegSide: false, 0, 0, emptyUmbrellas, emptyMap, emptyNormals, out _, ref concaveWedgeFlag));
            Assert.True(concaveWedgeFlag, "emit_edge_wedge must flag nonPositivePolyhedron when the wedge centroid is not strictly inside");
            Assert.True(wedgeDst.TriangleCount > 0);
        }
    }
}
