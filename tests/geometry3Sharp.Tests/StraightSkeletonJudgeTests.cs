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
        }

        [Fact]
        public void PlantedError_J3_WrongSkeletonNodeHeight_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(rect);
            Assert.True(skel.Ok);

            // Perturb internal node height by 1e-9 (well above the tight ~1e-14 ULP bound, invisible to loose epsilons)
            var nodes = skel.Nodes.ToArray();
            int internalIdx = Array.FindIndex(nodes, n => !n.IsInputVertex);
            nodes[internalIdx] = new StraightSkeleton2dNode(
                nodes[internalIdx].Id,
                nodes[internalIdx].Position,
                nodes[internalIdx].Time + 1e-9,
                false, -2, -1);

            StraightSkeleton2dResult broken = CloneSkeletonWith(skel, nodes: nodes);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(rect, broken);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J3_Height"), v.Summary());
        }

        [Fact]
        public void PlantedError_J3_WrongRoofMeshHeight_IsCaught()
        {
            GeneralPolygon2d rect = MakeRectangle(6, 4);
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok);

            // Lift one roof peak vertex in the 3D DMesh3 by 1e-9
            DMesh3 brokenMesh = new DMesh3(roof.Mesh);
            int peakVid = -1;
            foreach (int vid in brokenMesh.VertexIndices()) {
                if (brokenMesh.GetVertex(vid).z > 0.5) { peakVid = vid; break; }
            }
            Assert.True(peakVid >= 0);
            Vector3d p = brokenMesh.GetVertex(peakVid);
            brokenMesh.SetVertex(peakVid, new Vector3d(p.x, p.y, p.z + 1e-9));

            var brokenRoof = new PolygonRoofResult(roof.Status, "", brokenMesh, roof.Skeleton, roof.HasFlatTop, roof.MaxHeight);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(rect, brokenRoof, PolygonRoofMode.FullRoof);
            Assert.False(v.Passed);
            Assert.True(v.HasClause("J3_Height"), v.Summary());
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
    }
}
