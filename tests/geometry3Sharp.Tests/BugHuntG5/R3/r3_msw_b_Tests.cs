using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshSkinWeights_B_Tests
    {
        static double BoneWeight(MeshSkinWeights skin, int vid, int bone)
        {
            double sum = 0;
            int start = vid * MeshSkinWeights.BonesPerVertex;
            for (int k = 0; k < MeshSkinWeights.BonesPerVertex; k++) {
                if (skin.BoneIndex[start + k] == bone)
                    sum += skin.Weight[start + k];
            }
            return sum;
        }

        static double TotalWeight(MeshSkinWeights skin, int vid)
        {
            double sum = 0;
            int start = vid * MeshSkinWeights.BonesPerVertex;
            for (int k = 0; k < MeshSkinWeights.BonesPerVertex; k++) {
                if (skin.BoneIndex[start + k] >= 0) {
                    Assert.True(MathUtil.IsFinite(skin.Weight[start + k]));
                    Assert.True(skin.Weight[start + k] >= 0);
                    sum += skin.Weight[start + k];
                }
            }
            return sum;
        }

        [Fact]
        public void S1_ClosedMesh_OutwardBox_WithInteriorBones_Succeeds()
        {
            DMesh3 bar = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 0.5, 0.5)),
                EdgeVertices = 9,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            Segment3d[] bones = new[] {
                new Segment3d(new Vector3d(-4.5, 0.0, 0.0), Vector3d.Zero),
                new Segment3d(Vector3d.Zero, new Vector3d(4.5, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(bar, bones) {
                ClosedMesh = bar
            };

            bool ok = skin.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in bar.VertexIndices()) {
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Vector3d p = bar.GetVertex(v);
                if (p.x <= -4.9)
                    Assert.True(BoneWeight(skin, v, 0) > 0.9);
                if (p.x >= 4.9)
                    Assert.True(BoneWeight(skin, v, 1) > 0.9);
            }
        }

        [Fact]
        public void S2_GroupsInside_PieceWithOnlyGroupZeroBone_NotPulledByAdjacentGroup()
        {
            DMesh3 pieceA = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 2.0, 1.0)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            int pieceAMaxVid = pieceA.MaxVertexID;

            DMesh3 pieceB = new GridBox3Generator {
                Box = new Box3d(new Vector3d(1.35, 0.0, 0.0), new Vector3d(0.4, 0.6, 0.6)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 mesh = new DMesh3(pieceA, true);
            MeshEditor.Append(mesh, pieceB);

            Segment3d[] bones = new[] {
                new Segment3d(new Vector3d(0.0, -1.5, 0.0), new Vector3d(0.0, 1.5, 0.0)),
                new Segment3d(new Vector3d(1.35, -0.4, 0.0), new Vector3d(1.35, 0.4, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones) {
                BoneGroups = new[] { 0, 1 },
                SolidResolution = 32
            };

            bool ok = skin.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            for (int v = 0; v < pieceAMaxVid; v++) {
                if (!mesh.IsVertex(v))
                    continue;
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Assert.Equal(0.0, BoneWeight(skin, v, 1), 12);
                Assert.Equal(1.0, BoneWeight(skin, v, 0), 12);
            }
        }

        [Fact]
        public void S3_GroupsInside_InwardOrientedPiece_StillRespectsBoneGroups()
        {
            DMesh3 pieceA = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 2.0, 1.0)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            int pieceAMaxVid = pieceA.MaxVertexID;

            DMesh3 pieceB = new GridBox3Generator {
                Box = new Box3d(new Vector3d(1.35, 0.0, 0.0), new Vector3d(0.4, 0.6, 0.6)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 mesh = new DMesh3(pieceA, true);
            MeshEditor.Append(mesh, pieceB);
            mesh.ReverseOrientation();

            Segment3d[] bones = new[] {
                new Segment3d(new Vector3d(0.0, -1.5, 0.0), new Vector3d(0.0, 1.5, 0.0)),
                new Segment3d(new Vector3d(1.35, -0.4, 0.0), new Vector3d(1.35, 0.4, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones) {
                BoneGroups = new[] { 1, 2 },
                SolidResolution = 32
            };

            bool ok = skin.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            for (int v = 0; v < pieceAMaxVid; v++) {
                if (!mesh.IsVertex(v))
                    continue;
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Assert.Equal(0.0, BoneWeight(skin, v, 1), 12);
                Assert.Equal(1.0, BoneWeight(skin, v, 0), 12);
            }
        }

        [Fact]
        public void S4_ClosedMesh_WithFarUnusedVertex_Succeeds()
        {
            DMesh3 box = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 closedWithUnused = new DMesh3(box, true);
            closedWithUnused.AppendVertex(new Vector3d(1e6, 0.0, 0.0));

            Segment3d[] bones = new[] {
                new Segment3d(new Vector3d(0.2, 0.5, 0.5), new Vector3d(0.8, 0.5, 0.5))
            };

            MeshSkinWeights skin = new MeshSkinWeights(box, bones) {
                ClosedMesh = closedWithUnused
            };

            bool ok = skin.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in box.VertexIndices()) {
                Assert.Equal(1.0, BoneWeight(skin, v, 0), 12);
            }
        }

        [Fact]
        public void S5_Hang_ColdComponentNearEndOfCoarseBar_FollowsNearestPlaceNotTriVertexA()
        {
            DMesh3 bar = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 0.5, 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            int barMaxVid = bar.MaxVertexID;

            DMesh3 badge = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(4.7, -0.3, 0.7), new Vector3d(0.2, 0.1, 0.1)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 mesh = new DMesh3(bar, true);
            MeshEditor.Append(mesh, badge);

            Segment3d[] bones = new[] {
                new Segment3d(new Vector3d(-4.8, 0.0, 0.0), new Vector3d(-2.0, 0.0, 0.0)),
                new Segment3d(new Vector3d(2.0, 0.0, 0.0), new Vector3d(4.8, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones) {
                ClosedMesh = mesh
            };

            bool ok = skin.Compute();
            Assert.True(ok);
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            for (int v = barMaxVid; v < mesh.MaxVertexID; v++) {
                if (!mesh.IsVertex(v))
                    continue;
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Assert.True(BoneWeight(skin, v, 1) > 0.8);
            }
        }
    }
}
