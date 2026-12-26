using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshSkinWeights_A_Tests
    {
        static double BoneWeight(MeshSkinWeights skin, int vertexId, int bone)
        {
            double sum = 0.0;
            int start = vertexId * MeshSkinWeights.BonesPerVertex;
            for (int k = 0; k < MeshSkinWeights.BonesPerVertex; k++)
            {
                if (skin.BoneIndex[start + k] == bone)
                    sum += skin.Weight[start + k];
            }
            return sum;
        }

        static double TotalWeight(MeshSkinWeights skin, int vertexId)
        {
            double sum = 0.0;
            int start = vertexId * MeshSkinWeights.BonesPerVertex;
            for (int k = 0; k < MeshSkinWeights.BonesPerVertex; k++)
            {
                if (skin.BoneIndex[start + k] >= 0)
                    sum += skin.Weight[start + k];
            }
            return sum;
        }

        [Fact]
        public void ClosedMesh_OutwardBarWithInteriorBones_SucceedsAndAssignsNearestBone()
        {
            DMesh3 bar = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 0.5, 0.5)),
                EdgeVertices = 9,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            Segment3d[] bones = new[]
            {
                new Segment3d(new Vector3d(-4.8, 0.0, 0.0), Vector3d.Zero),
                new Segment3d(Vector3d.Zero, new Vector3d(4.8, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(bar, bones)
            {
                ClosedMesh = bar
            };

            Assert.True(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in bar.VertexIndices())
            {
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Vector3d p = bar.GetVertex(v);
                if (p.x < -4.0)
                    Assert.True(BoneWeight(skin, v, 0) > 0.9);
                if (p.x > 4.0)
                    Assert.True(BoneWeight(skin, v, 1) > 0.9);
            }
        }

        [Fact]
        public void BoneGroups_TrunkOnlySeparatePiece_NotPulledByTouchingLimbBone()
        {
            DMesh3 mesh = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            int trunkVertexLimit = mesh.MaxVertexID;

            DMesh3 limb = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(1.5, 0.0, 0.0), new Vector3d(0.6, 0.4, 0.4)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, limb);

            Segment3d[] bones = new[]
            {
                new Segment3d(new Vector3d(-0.6, 0.0, 0.0), new Vector3d(-0.2, 0.0, 0.0)),
                new Segment3d(new Vector3d(1.15, 0.0, 0.0), new Vector3d(1.85, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones)
            {
                BoneGroups = new[] { 0, 1 },
                SolidResolution = 32
            };

            Assert.True(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in mesh.VertexIndices())
            {
                if (v < trunkVertexLimit)
                {
                    Assert.Equal(0.0, BoneWeight(skin, v, 1));
                    Assert.True(BoneWeight(skin, v, 0) > 0.999999);
                }
            }
        }

        [Fact]
        public void BoneGroups_InwardOrientedSeparatePieces_StillIsolateGroups()
        {
            DMesh3 mesh = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(-0.95, 0.0, 0.0), new Vector3d(1.05, 0.5, 0.5)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            mesh.ReverseOrientation();
            int piece0Limit = mesh.MaxVertexID;

            DMesh3 piece1 = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(0.5, 0.0, 0.0), new Vector3d(0.5, 0.4, 0.4)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            piece1.ReverseOrientation();
            MeshEditor.Append(mesh, piece1);

            Segment3d[] bones = new[]
            {
                new Segment3d(new Vector3d(-1.8, 0.0, 0.0), new Vector3d(-1.2, 0.0, 0.0)),
                new Segment3d(new Vector3d(0.2, 0.0, 0.0), new Vector3d(0.8, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones)
            {
                BoneGroups = new[] { 1, 2 },
                SolidResolution = 32
            };

            Assert.True(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in mesh.VertexIndices())
            {
                if (v < piece0Limit)
                {
                    Assert.Equal(0.0, BoneWeight(skin, v, 1));
                    Assert.True(BoneWeight(skin, v, 0) > 0.999999);
                }
            }
        }

        [Fact]
        public void ClosedMesh_FarUnusedVertex_DoesNotBreakVisibilityOrWeights()
        {
            DMesh3 mesh = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 0.5, 0.5)),
                EdgeVertices = 5,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 closed = new DMesh3(mesh);
            closed.AppendVertex(new Vector3d(1e5, 0.0, 0.0));

            Segment3d[] bones = new[]
            {
                new Segment3d(new Vector3d(-0.8, 0.0, 0.0), Vector3d.Zero),
                new Segment3d(Vector3d.Zero, new Vector3d(0.8, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(mesh, bones)
            {
                ClosedMesh = closed
            };

            Assert.True(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in mesh.VertexIndices())
            {
                Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                Vector3d p = mesh.GetVertex(v);
                if (p.x < -0.7)
                    Assert.True(BoneWeight(skin, v, 0) > 0.8);
                if (p.x > 0.7)
                    Assert.True(BoneWeight(skin, v, 1) > 0.8);
            }
        }

        [Fact]
        public void Hang_ColdComponentNearRightEndOfCoarseClosedBar_FollowsRightBone()
        {
            DMesh3 combined = new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 0.5, 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            int buttonStart = combined.MaxVertexID;

            DMesh3 button = new TrivialBox3Generator
            {
                Box = new Box3d(new Vector3d(4.6, 0.75, 0.25), new Vector3d(0.2, 0.1, 0.15)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshEditor.Append(combined, button);

            Segment3d[] bones = new[]
            {
                new Segment3d(new Vector3d(-4.8, 0.0, 0.0), new Vector3d(-0.2, 0.0, 0.0)),
                new Segment3d(new Vector3d(0.2, 0.0, 0.0), new Vector3d(4.8, 0.0, 0.0))
            };

            MeshSkinWeights skin = new MeshSkinWeights(combined, bones)
            {
                ClosedMesh = combined
            };

            Assert.True(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);

            foreach (int v in combined.VertexIndices())
            {
                if (v >= buttonStart)
                {
                    Assert.True(Math.Abs(TotalWeight(skin, v) - 1.0) < 1e-9);
                    Assert.True(BoneWeight(skin, v, 1) > 0.8);
                }
            }
        }
    }
}
