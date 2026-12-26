using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class DVectorCopyBackTests
    {
        private static DVector<int> BuildByAdd(int length, int seedOffset)
        {
            var v = new DVector<int>();
            for (int i = 0; i < length; ++i)
                v.Add(seedOffset + i);
            return v;
        }

        private static DVector<int> BuildByResize(int length, int seedOffset)
        {
            var v = new DVector<int>();
            v.resize(length);
            for (int i = 0; i < length; ++i)
                v[i] = seedOffset + i;
            return v;
        }

        private static DVector<int> BuildByPopBack(int length, int seedOffset)
        {
            var v = new DVector<int>();
            // Push past at least one extra element (and across a block boundary when length is near one)
            int extra = 3;
            for (int i = 0; i < length + extra; ++i)
                v.Add(seedOffset + i);
            for (int i = 0; i < extra; ++i)
                v.pop_back();
            return v;
        }

        private static DVector<int> BuildByCopy(int length, int seedOffset)
        {
            var src = BuildByResize(length, seedOffset);
            var v = new DVector<int>();
            v.resize(length + 2100);
            v.copy(src);
            return v;
        }

        private static List<int> ExpectedList(int length, int seedOffset)
        {
            var list = new List<int>(length);
            for (int i = 0; i < length; ++i)
                list.Add(seedOffset + i);
            return list;
        }

        private static void AssertMatchesList(List<int> expected, DVector<int> actual)
        {
            Assert.Equal(expected.Count, actual.Length);
            Assert.Equal(expected.Count == 0, actual.empty);
            for (int i = 0; i < expected.Count; ++i)
                Assert.Equal(expected[i], actual[i]);
            if (expected.Count > 0)
                Assert.Equal(expected[expected.Count - 1], actual.back);
        }

        [Fact]
        public void Copy_SameLengthBlockMultiple_AddDstFromResizeSrc_CopiesAllElements()
        {
            var dst = BuildByAdd(2048, 0);
            var src = BuildByResize(2048, 10000);

            dst.copy(src);

            AssertMatchesList(ExpectedList(2048, 10000), dst);
        }

        [Fact]
        public void Copy_FromVectorShrunkByPopBackAcrossBlockBoundary_CopiesAllElements()
        {
            var src = BuildByAdd(2049, 1);
            src.pop_back();
            src.pop_back(); // Length == 2047, still holds 2 blocks internally

            var dst = new DVector<int>();
            dst.copy(src);

            AssertMatchesList(ExpectedList(2047, 1), dst);
        }

        [Fact]
        public void Copy_ChainedCopyThroughLargerVector_CopiesAllElements()
        {
            var b = BuildByAdd(2048, 100);
            var a = new DVector<int>();
            a.resize(5000);
            a.copy(b);

            var c = BuildByAdd(2048, 0);
            c.copy(a);

            AssertMatchesList(ExpectedList(2048, 100), c);
        }

        [Fact]
        public void BackGetter_AfterResizeToBlockMultiple_ReturnsLastElement()
        {
            var v = new DVector<int>();
            v.resize(2048);
            v[2047] = 12345;

            Assert.Equal(12345, v.back);
        }

        [Fact]
        public void BackSetter_AfterResizeToBlockMultiple_UpdatesLastElement()
        {
            var v = new DVector<int>();
            v.resize(4096);
            v.back = 777;

            Assert.Equal(777, v[4095]);
            Assert.Equal(777, v.back);
        }

        [Fact]
        public void CopyAndBack_AllBoundaryLengthsAndConstructionPaths_MatchList()
        {
            int[] lengths = {
                0, 1, 2, 3, 4, 5,
                2046, 2047, 2048, 2049, 2050,
                4094, 4095, 4096, 4097, 4098
            };

            Func<int, int, DVector<int>>[] builders = {
                BuildByAdd, BuildByResize, BuildByPopBack, BuildByCopy
            };

            foreach (int len in lengths) {
                List<int> expected = ExpectedList(len, 1000);
                for (int bi = 0; bi < builders.Length; ++bi) {
                    DVector<int> src = builders[bi](len, 1000);
                    AssertMatchesList(expected, src);

                    if (len > 0) {
                        int sentinel = 999999 + len * 10 + bi;
                        src.back = sentinel;
                        Assert.Equal(sentinel, src[len - 1]);
                        Assert.Equal(sentinel, src.back);
                        src.back = expected[len - 1];
                    }

                    // Copy into destinations constructed in every way (empty, same-len Add, same-len resize, larger)
                    DVector<int>[] dsts = {
                        new DVector<int>(),
                        BuildByAdd(len, 1),
                        BuildByResize(len, 2),
                        BuildByPopBack(len, 3),
                        BuildByAdd(len + 2050, 4)
                    };
                    foreach (DVector<int> dst in dsts) {
                        dst.copy(src);
                        AssertMatchesList(expected, dst);
                    }
                }
            }
        }

        [Fact]
        public void SetVerticesMeshChange_ApplyAndRevert_At2048VerticesWithResizedBuffer()
        {
            const int nVerts = 2048;
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
            for (int i = 0; i < nVerts; ++i) {
                mesh.AppendVertex(new NewVertexInfo(
                    new Vector3d(i, 0.0, 0.0),
                    new Vector3f(0f, 0f, 1f),
                    Vector3f.Zero,
                    new Vector2f(i * 0.001f, 0f)));
            }

            var oldPos = new DVector<double>();
            oldPos.resize(nVerts * 3);
            var newPos = new DVector<double>();
            newPos.resize(nVerts * 3);
            var oldNrm = new DVector<float>();
            oldNrm.resize(nVerts * 3);
            var newNrm = new DVector<float>();
            newNrm.resize(nVerts * 3);
            var oldUV = new DVector<float>();
            oldUV.resize(nVerts * 2);
            var newUV = new DVector<float>();
            newUV.resize(nVerts * 2);

            for (int i = 0; i < nVerts; ++i) {
                oldPos[3 * i] = i; oldPos[3 * i + 1] = 0.0; oldPos[3 * i + 2] = 0.0;
                newPos[3 * i] = i; newPos[3 * i + 1] = 5.0; newPos[3 * i + 2] = -2.0;
                oldNrm[3 * i] = 0f; oldNrm[3 * i + 1] = 0f; oldNrm[3 * i + 2] = 1f;
                newNrm[3 * i] = 0f; newNrm[3 * i + 1] = 1f; newNrm[3 * i + 2] = 0f;
                oldUV[2 * i] = i * 0.001f; oldUV[2 * i + 1] = 0f;
                newUV[2 * i] = i * 0.001f; newUV[2 * i + 1] = 1f;
            }

            var change = new SetVerticesMeshChange {
                OldPositions = oldPos,
                NewPositions = newPos,
                OldNormals = oldNrm,
                NewNormals = newNrm,
                OldUVs = oldUV,
                NewUVs = newUV
            };

            change.Apply(mesh);
            Assert.Equal(new Vector3d(0, 5.0, -2.0), mesh.GetVertex(0));
            Assert.Equal(new Vector3d(nVerts - 1, 5.0, -2.0), mesh.GetVertex(nVerts - 1));
            Assert.Equal(new Vector3f(0f, 1f, 0f), mesh.GetVertexNormal(nVerts - 1));
            Assert.Equal(new Vector2f((nVerts - 1) * 0.001f, 1f), mesh.GetVertexUV(nVerts - 1));

            change.Revert(mesh);
            Assert.Equal(new Vector3d(0, 0.0, 0.0), mesh.GetVertex(0));
            Assert.Equal(new Vector3d(nVerts - 1, 0.0, 0.0), mesh.GetVertex(nVerts - 1));
            Assert.Equal(new Vector3f(0f, 0f, 1f), mesh.GetVertexNormal(nVerts - 1));
            Assert.Equal(new Vector2f((nVerts - 1) * 0.001f, 0f), mesh.GetVertexUV(nVerts - 1));
        }
    }
}
