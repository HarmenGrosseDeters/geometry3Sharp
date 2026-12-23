// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Planted-error (mutant) self-tests for <see cref="StraightSkeletonJudge"/>.
    /// Every clause of the independent judge (J1 bijection, J2 exact single cover, J3 roof height = line distance,
    /// J4 closed/manifold/SI-free mesh, J5 2^k bit-identity) must catch deliberately corrupted skeletons and roofs.
    /// </summary>
    public class StraightSkeletonJudgeTests
    {
        static GeneralPolygon2d MakeRectangle(double w, double h)
        {
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(w, 0), new Vector2d(w, h), new Vector2d(0, h)
            }));
        }

        static GeneralPolygon2d MakeSquareWithHole()
        {
            var outer = new Polygon2d(new[] {
                new Vector2d(-10, -10), new Vector2d(10, -10), new Vector2d(10, 10), new Vector2d(-10, 10)
            });
            var hole = new Polygon2d(new[] {
                new Vector2d(-4, -4), new Vector2d(-4, 4), new Vector2d(4, 4), new Vector2d(4, -4)
            });
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);
            return gp;
        }

        static StraightSkeleton2dResult CloneSkeletonWith(
            StraightSkeleton2dResult src,
            StraightSkeleton2dNode[] nodes = null,
            StraightSkeleton2dArc[] arcs = null,
            StraightSkeleton2dFace[] faces = null,
            int[][] truncLoops = null)
        {
            return new StraightSkeleton2dResult(
                src.Status,
                src.FailureReason,
                nodes ?? src.Nodes.ToArray(),
                arcs ?? src.Arcs.ToArray(),
                faces ?? src.Faces.ToArray(),
                truncLoops ?? src.TruncationLoops.ToArray(),
                src.MaxSkeletonTime,
                src.WorkSteps);
        }

        [Fact]
        public void Judge_AcceptsCleanFullRoofAndBevel()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(full.Ok, full.FailureReason);
            StraightSkeletonJudge.Verdict vFull = StraightSkeletonJudge.JudgeRoof(rect, full, PolygonRoofMode.FullRoof);
            Assert.True(vFull.Passed, vFull.Summary());

            PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(rect, 0.75);
            Assert.True(bevel.Ok, bevel.FailureReason);
            Assert.True(bevel.HasFlatTop);
            StraightSkeletonJudge.Verdict vBevel = StraightSkeletonJudge.JudgeRoof(rect, bevel, PolygonRoofMode.Bevel, 0.75);
            Assert.True(vBevel.Passed, vBevel.Summary());

            StraightSkeletonJudge.Verdict vPow2 = StraightSkeletonJudge.JudgeScalePow2BitIdentical(rect, PolygonRoofMode.FullRoof);
            Assert.True(vPow2.Passed, vPow2.Summary());
        }

        [Fact]
        public void PlantedError_J1_MissingFace_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            var fewer = skel.Faces.Take(skel.Faces.Count - 1).ToArray();
            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, faces: fewer);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J1_Bijection"), v.Summary());
        }

        [Fact]
        public void PlantedError_J1_DuplicateInputEdgeAssignment_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            var faces = skel.Faces.ToArray();
            // Reassign face 1 to claim face 0's input edge
            faces[1] = new StraightSkeleton2dFace(faces[1].InputEdgeId, faces[0].RingIndex, faces[0].EdgeIndex, faces[1].BoundaryNodes);
            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J1_Bijection"), v.Summary());
        }

        [Fact]
        public void PlantedError_J1_SwappedFaceEdgeProvenance_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            var faces = skel.Faces.ToArray();
            var f0 = faces[0];
            var f2 = faces[2];
            faces[0] = new StraightSkeleton2dFace(f0.InputEdgeId, f2.RingIndex, f2.EdgeIndex, f0.BoundaryNodes);
            faces[2] = new StraightSkeleton2dFace(f2.InputEdgeId, f0.RingIndex, f0.EdgeIndex, f2.BoundaryNodes);
            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J1_Bijection"), v.Summary());
        }

        [Fact]
        public void PlantedError_J2_FaceShiftedOutsideCausingOverlap_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            // Move internal ridge node outside the rectangle -> creates face crossing and overhang
            var nodes = skel.Nodes.ToArray();
            int internalIdx = Array.FindIndex(nodes, n => !n.IsInputVertex);
            Assert.True(internalIdx >= 0);
            nodes[internalIdx] = new StraightSkeleton2dNode(
                nodes[internalIdx].Id,
                new Vector2d(nodes[internalIdx].Position.x, 10.0),
                nodes[internalIdx].Time,
                false, -2, -1);

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J2_SingleCover"), v.Summary());
        }

        [Fact]
        public void PlantedError_J2_GapInFaceCover_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            // Replace one face's internal ridge node with a new indented node -> leaves a gap between adjacent faces
            var nodes = skel.Nodes.ToList();
            var faces = skel.Faces.ToArray();
            int origNodeId = faces[0].BoundaryNodes[2];
            Vector2d origPos = nodes[origNodeId].Position;
            int indentedId = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(indentedId, new Vector2d(origPos.x, origPos.y - 0.5), nodes[origNodeId].Time - 0.5, false, -2, -1));

            var mutatedBoundary = (int[])faces[0].BoundaryNodes.Clone();
            mutatedBoundary[2] = indentedId;
            faces[0] = new StraightSkeleton2dFace(faces[0].InputEdgeId, faces[0].RingIndex, faces[0].EdgeIndex, mutatedBoundary);

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes.ToArray(), faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J2_SingleCover"), v.Summary());
        }

        [Fact]
        public void PlantedError_J2_OverlappingFaceCover_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            // Push one face's internal node upward into the opposite face -> overlap!
            var nodes = skel.Nodes.ToList();
            var faces = skel.Faces.ToArray();
            int origNodeId = faces[0].BoundaryNodes[2];
            Vector2d origPos = nodes[origNodeId].Position;
            int pushedId = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(pushedId, new Vector2d(origPos.x, origPos.y + 0.5), nodes[origNodeId].Time + 0.5, false, -2, -1));

            var mutatedBoundary = (int[])faces[0].BoundaryNodes.Clone();
            mutatedBoundary[2] = pushedId;
            faces[0] = new StraightSkeleton2dFace(faces[0].InputEdgeId, faces[0].RingIndex, faces[0].EdgeIndex, mutatedBoundary);

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes.ToArray(), faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J2_SingleCover"), v.Summary());
            Assert.Contains("Crossing or T-junction", v.Summary());
        }

        [Fact]
        public void PlantedError_J2_NestedFaceInteriorOverlapWithoutEdgeCrossing_IsCaught()
        {
            // Construct a face strictly contained inside another face (zero segment crossings between them)
            // so the exact rational interior-witness check (JudgeWindingRat) must catch the overlap (kills M15).
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            var nodes = skel.Nodes.ToList();
            int a = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(a, new Vector2d(2.2, 0.4), 0.4, false, -2, -1));
            int b = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(b, new Vector2d(3.8, 0.4), 0.4, false, -2, -1));
            int c = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(c, new Vector2d(3.0, 1.2), 1.2, false, -2, -1));

            // Replace face 2 (top edge) with a tiny CCW triangle strictly inside face 0 (bottom edge)
            var faces = skel.Faces.ToArray();
            faces[2] = new StraightSkeleton2dFace(faces[2].InputEdgeId, faces[2].RingIndex, faces[2].EdgeIndex, new[] { a, b, c });

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes.ToArray(), faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J2_SingleCover"), v.Summary());
            Assert.Contains("overlapping faces", v.Summary());
        }

        [Fact]
        public void PlantedError_J3_WrongSkeletonNodeHeight_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            // Perturb internal node height upward by 1e-9 (tests lower-bound clause)
            var nodesUp = skel.Nodes.ToArray();
            int internalIdx = Array.FindIndex(nodesUp, n => !n.IsInputVertex);
            nodesUp[internalIdx] = new StraightSkeleton2dNode(
                nodesUp[internalIdx].Id,
                nodesUp[internalIdx].Position,
                nodesUp[internalIdx].Time + 1e-9,
                false, -2, -1);

            StraightSkeleton2dResult brokenUp = CloneSkeletonWith(skel, nodes: nodesUp);
            StraightSkeletonJudge.Verdict vUp = StraightSkeletonJudge.JudgeSkeleton(rect, brokenUp);
            Assert.False(vUp.Passed);
            Assert.True(vUp.HasClause("J3_Height"), vUp.Summary());
            Assert.Contains("larger than slope*dist_to_line", vUp.Summary());

            // Perturb internal node height downward by 1e-9 (tests upper-bound clause, kills M13)
            var nodesDown = skel.Nodes.ToArray();
            nodesDown[internalIdx] = new StraightSkeleton2dNode(
                nodesDown[internalIdx].Id,
                nodesDown[internalIdx].Position,
                nodesDown[internalIdx].Time - 1e-9,
                false, -2, -1);

            StraightSkeleton2dResult brokenDown = CloneSkeletonWith(skel, nodes: nodesDown);
            StraightSkeletonJudge.Verdict vDown = StraightSkeletonJudge.JudgeSkeleton(rect, brokenDown);
            Assert.False(vDown.Passed);
            Assert.True(vDown.HasClause("J3_Height"), vDown.Summary());
            Assert.Contains("smaller than slope*dist_to_line", vDown.Summary());
        }

        [Fact]
        public void PlantedError_J3_WrongRoofMeshHeight_UpAndDown_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            foreach (double delta in new[] { +1e-9, -1e-9 }) {
                DMesh3 brokenMesh = new DMesh3(roof.Mesh);
                int peakVid = -1;
                foreach (int vid in brokenMesh.VertexIndices()) {
                    if (brokenMesh.GetVertex(vid).z > 0.5) { peakVid = vid; break; }
                }
                Assert.True(peakVid >= 0);
                Vector3d p = brokenMesh.GetVertex(peakVid);
                brokenMesh.SetVertex(peakVid, new Vector3d(p.x, p.y, p.z + delta));

                var brokenRoof = new PolygonRoofResult(roof.Status, "", brokenMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
                Assert.False(v.Passed);
                Assert.True(v.HasClause("J3_Height"), v.Summary());
            }
        }

        [Fact]
        public void PlantedError_J3_WrongFlatTopHeight_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(rect, 0.75);
            Assert.True(bevel.Ok);
            Assert.True(bevel.HasFlatTop);

            DMesh3 brokenMesh = new DMesh3(bevel.Mesh);
            foreach (int vid in brokenMesh.VertexIndices()) {
                Vector3d p = brokenMesh.GetVertex(vid);
                if (p.z > 0.0) brokenMesh.SetVertex(vid, new Vector3d(p.x, p.y, p.z + 0.05));
            }
            var brokenRoof = new PolygonRoofResult(bevel.Status, "", brokenMesh, bevel.Skeleton, bevel.HasFlatTop, bevel.MaxHeight + 0.05);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.Bevel, 0.75);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J3_Height"), v.Summary());
        }

        [Fact]
        public void PlantedError_J2_MissingFlatTopCap_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(rect, 0.75);
            Assert.True(bevel.Ok);
            Assert.True(bevel.HasFlatTop);

            DMesh3 noTop = new DMesh3(bevel.Mesh);
            foreach (int tid in noTop.TriangleIndices().ToArray()) {
                if (noTop.GetTriangleGroup(tid) == PolygonRoofGenerator.FlatTopGroupId)
                    noTop.RemoveTriangle(tid, bRemoveIsolatedVertices: false);
            }
            var brokenRoof = new PolygonRoofResult(bevel.Status, "", noTop, bevel.Skeleton, bevel.HasFlatTop, bevel.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.Bevel, 0.75);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J1_Bijection") && v.HasClause("J2_SingleCover") && v.HasClause("J4_CleanMesh"), v.Summary());
        }

        [Fact]
        public void PlantedError_J4_OpenBoundaryMesh_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            DMesh3 openMesh = new DMesh3(roof.Mesh);
            int bottomTri = -1;
            foreach (int tid in openMesh.TriangleIndices()) {
                if (openMesh.GetTriangleGroup(tid) == PolygonRoofGenerator.BottomCapGroupId) {
                    bottomTri = tid;
                    break;
                }
            }
            Assert.True(bottomTri >= 0);
            openMesh.RemoveTriangle(bottomTri, bRemoveIsolatedVertices: false);

            var brokenRoof = new PolygonRoofResult(roof.Status, "", openMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J4_CleanMesh"), v.Summary());
        }

        [Fact]
        public void PlantedError_J4_InvertedTriangleOrientation_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            // Reverse every triangle so the mesh is closed and manifold but inside-out (negative exact volume)
            DMesh3 invMesh = new DMesh3(roof.Mesh);
            invMesh.ReverseOrientation();
            var brokenRoof = new PolygonRoofResult(roof.Status, "", invMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J4_CleanMesh"), v.Summary());
            Assert.Contains("signed volume", v.Summary(), StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void PlantedError_J4_NonFiniteVertex_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            DMesh3 nanMesh = new DMesh3(roof.Mesh);
            int peakVid = -1;
            foreach (int vid in nanMesh.VertexIndices()) {
                if (nanMesh.GetVertex(vid).z > 0.5) { peakVid = vid; break; }
            }
            Assert.True(peakVid >= 0);
            Vector3d p = nanMesh.GetVertex(peakVid);
            nanMesh.SetVertex(peakVid, new Vector3d(p.x, p.y, double.NaN));

            var brokenRoof = new PolygonRoofResult(roof.Status, "", nanMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J4_CleanMesh"), v.Summary());
            Assert.Contains("Non-finite", v.Summary());
        }

        [Fact]
        public void PlantedError_J4_BowtieVertexMesh_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            // Attach a tiny closed tetrahedron sharing a single apex vertex -> closed edge-manifold mesh with a bowtie vertex (kills M14)
            DMesh3 bowtieMesh = new DMesh3(roof.Mesh);
            int sharedVid = -1;
            foreach (int vid in bowtieMesh.VertexIndices()) {
                if (bowtieMesh.GetVertex(vid).z > 0.5) { sharedVid = vid; break; }
            }
            Assert.True(sharedVid >= 0);
            Vector3d apex = bowtieMesh.GetVertex(sharedVid);
            int v1 = bowtieMesh.AppendVertex(apex + new Vector3d(0.2, 0.0, 0.5));
            int v2 = bowtieMesh.AppendVertex(apex + new Vector3d(0.0, 0.2, 0.5));
            int v3 = bowtieMesh.AppendVertex(apex + new Vector3d(-0.2, -0.2, 0.5));
            int gid = PolygonRoofGenerator.RoofFaceGroupBase;
            bowtieMesh.AppendTriangle(sharedVid, v1, v2, gid);
            bowtieMesh.AppendTriangle(sharedVid, v2, v3, gid);
            bowtieMesh.AppendTriangle(sharedVid, v3, v1, gid);
            bowtieMesh.AppendTriangle(v1, v3, v2, gid);

            var brokenRoof = new PolygonRoofResult(roof.Status, "", bowtieMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J4_CleanMesh"), v.Summary());
            Assert.Contains("disconnected triangle fans", v.Summary());
        }

        [Fact]
        public void PlantedError_J4_SelfIntersectingRoofMesh_IsCaught()
        {
            GeneralPolygon2d poly = MakeSquareWithHole();
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(poly);
            Assert.True(roof.Ok, roof.FailureReason);

            // Push one roof ridge vertex down through the z=0 bottom cap to create a real 3D self-intersection
            DMesh3 siMesh = new DMesh3(roof.Mesh);
            int ridgeVid = -1;
            foreach (int vid in siMesh.VertexIndices()) {
                if (siMesh.GetVertex(vid).z > 0.5) { ridgeVid = vid; break; }
            }
            Assert.True(ridgeVid >= 0);
            Vector3d p = siMesh.GetVertex(ridgeVid);
            siMesh.SetVertex(ridgeVid, new Vector3d(p.x, p.y, -2.0));

            var brokenRoof = new PolygonRoofResult(roof.Status, "", siMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J4_CleanMesh"), v.Summary());
        }

        [Fact]
        public void PlantedError_J5_OneUlpDriftUnderPow2Scale_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult baseRoof = PolygonRoofGenerator.GenerateFullRoof(rect);
            GeneralPolygon2d scaledRect = StraightSkeletonJudge.ScalePolygonPow2(rect, 10);
            PolygonRoofResult scaledRoof = PolygonRoofGenerator.GenerateFullRoof(scaledRect);
            Assert.True(baseRoof.Ok && scaledRoof.Ok);

            // Mutate one vertex of scaledRoof by 1 ULP
            DMesh3 driftedMesh = new DMesh3(scaledRoof.Mesh);
            int peakVid = -1;
            foreach (int vid in driftedMesh.VertexIndices()) {
                if (driftedMesh.GetVertex(vid).z > 0.0) { peakVid = vid; break; }
            }
            Assert.True(peakVid >= 0);
            Vector3d p = driftedMesh.GetVertex(peakVid);
            double nudgedX = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(p.x) + 1);
            driftedMesh.SetVertex(peakVid, new Vector3d(nudgedX, p.y, p.z));

            var brokenScaled = new PolygonRoofResult(scaledRoof.Status, "", driftedMesh, scaledRoof.Skeleton, scaledRoof.HasFlatTop, scaledRoof.MaxHeight);
            var v = new StraightSkeletonJudge.Verdict();
            StraightSkeletonJudge.CompareRoofBitIdentical(v, baseRoof, brokenScaled, 10);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J5_Pow2"), v.Summary());
        }

        [Fact]
        public void PlantedError_J6_ShiftedCollinearCutUpperEndpoint_IsCaught()
        {
            // Two collinear edges on y = 0 (wall length 20) separated by a symmetric rectangular notch:
            //   e0 = (0,0)->(8,0), notch (8,0)->(8,-2)->(12,-2)->(12,0), e4 = (12,0)->(20,0), top at y = 10.
            // The notch closes at p* = (10, 2) and the true vertical cut rises perpendicularly to q* = (10, 5)
            // on the horizontal ridge y = 5. Moving q* horizontally along y = 5 preserves J1, J2, and J3
            // (both incident faces lie in the same plane z = y), so only J6_CollinearCut catches it.
            var poly = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(8, 0),
                new Vector2d(8, -2), new Vector2d(12, -2), new Vector2d(12, 0),
                new Vector2d(20, 0), new Vector2d(20, 10), new Vector2d(0, 10)
            }));

            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(poly);
            Assert.True(skel.Ok, skel.FailureReason);
            StraightSkeletonJudge.Verdict clean = StraightSkeletonJudge.JudgeSkeleton(poly, skel);
            Assert.True(clean.Passed, clean.Summary());

            // Locate the upper cut node q* = (10, 5) shared by coplanar faces 0 and 4
            int qId = -1;
            for (int i = 0; i < skel.Nodes.Count; ++i) {
                var n = skel.Nodes[i];
                if (!n.IsInputVertex && Math.Abs(n.Position.x - 10.0) < 1e-9 && Math.Abs(n.Position.y - 5.0) < 1e-9) {
                    qId = i;
                    break;
                }
            }
            Assert.True(qId >= 0, "Expected upper vertical cut node at (10, 5).");

            foreach (double xShift in new[] { 10.001, 10.5, 12.0, 14.9 }) {
                var nodes = skel.Nodes.ToArray();
                nodes[qId] = new StraightSkeleton2dNode(qId, new Vector2d(xShift, 5.0), 5.0, false, -2, -1);
                StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes);
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(poly, broken);
                Assert.False(v.Passed, $"Shifted cut endpoint x={xShift} was not caught!");
                Assert.True(v.HasClause("J6_CollinearCut"), $"Expected J6_CollinearCut for x={xShift}, got: {v.Summary()}");
                Assert.False(v.HasClause("J1_Bijection") || v.HasClause("J2_SingleCover") || v.HasClause("J3_Height"),
                    $"Expected only J6_CollinearCut to fail (confirming J1-J3 miss this defect), got: {v.Summary()}");
            }
        }

        [Fact]
        public void PlantedError_J6_ParallelCutWithDetachedLowerStart_IsCaught()
        {
            // Same collinear-wall polygon: replace the vertical cut (10,2)->(10,5) with a staircase
            // (10,2)->(10.5,2)->(10.5,5) shared between the two coplanar faces. Both J1-J3 stay valid
            // (every node sits on z = y with exact single cover), but J6 must reject the bogus border.
            var poly = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(8, 0),
                new Vector2d(8, -2), new Vector2d(12, -2), new Vector2d(12, 0),
                new Vector2d(20, 0), new Vector2d(20, 10), new Vector2d(0, 10)
            }));

            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(poly);
            Assert.True(skel.Ok, skel.FailureReason);

            int pId = -1, qId = -1;
            for (int i = 0; i < skel.Nodes.Count; ++i) {
                var n = skel.Nodes[i];
                if (!n.IsInputVertex && Math.Abs(n.Position.x - 10.0) < 1e-9 && Math.Abs(n.Position.y - 2.0) < 1e-9) pId = i;
                if (!n.IsInputVertex && Math.Abs(n.Position.x - 10.0) < 1e-9 && Math.Abs(n.Position.y - 5.0) < 1e-9) qId = i;
            }
            Assert.True(pId >= 0 && qId >= 0);

            var nodes = skel.Nodes.ToList();
            nodes[qId] = new StraightSkeleton2dNode(qId, new Vector2d(10.5, 5.0), 5.0, false, -2, -1);
            int kneeId = nodes.Count;
            nodes.Add(new StraightSkeleton2dNode(kneeId, new Vector2d(10.5, 2.0), 2.0, false, -2, -1));

            var faces = skel.Faces.ToArray();
            for (int f = 0; f < faces.Length; ++f) {
                int[] bn = faces[f].BoundaryNodes;
                var next = new List<int>(bn.Length + 1);
                for (int k = 0; k < bn.Length; ++k) {
                    int a = bn[k], b = bn[(k + 1) % bn.Length];
                    next.Add(a);
                    if ((a == pId && b == qId) || (a == qId && b == pId))
                        next.Add(kneeId);
                }
                if (next.Count != bn.Length)
                    faces[f] = new StraightSkeleton2dFace(faces[f].InputEdgeId, faces[f].RingIndex, faces[f].EdgeIndex, next.ToArray());
            }

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes.ToArray(), faces: faces);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(poly, broken);
            Assert.False(v.Passed, "Detached staircase coplanar border was not caught!");
            Assert.True(v.HasClause("J6_CollinearCut"), $"Expected J6_CollinearCut, got: {v.Summary()}");
        }
    }
}
