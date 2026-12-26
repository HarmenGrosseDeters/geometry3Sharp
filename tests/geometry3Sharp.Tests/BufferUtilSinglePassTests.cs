using System.Collections;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class BufferUtilSinglePassTests
    {
        private sealed class OneShotEnumerable<T> : IEnumerable<T>
        {
            private readonly Queue<T> _queue;

            public OneShotEnumerable(IEnumerable<T> items)
            {
                _queue = new Queue<T>(items);
            }

            public IEnumerator<T> GetEnumerator()
            {
                while (_queue.Count > 0)
                    yield return _queue.Dequeue();
            }

            IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
        }

        private sealed class DuplicatableBox : IDuplicatable<DuplicatableBox>
        {
            public int Value;
            public DuplicatableBox(int value) { Value = value; }
            public DuplicatableBox Duplicate() => new DuplicatableBox(Value);
        }

        [Fact]
        public void ToVector3d_SinglePassEnumerable_PreservesValues()
        {
            Vector3d[] fromDouble = BufferUtil.ToVector3d(new OneShotEnumerable<double>(new[] { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 }));
            Assert.Equal(new[] { new Vector3d(1, 2, 3), new Vector3d(4, 5, 6) }, fromDouble);

            Vector3d[] fromFloat = BufferUtil.ToVector3d(new OneShotEnumerable<float>(new[] { 1f, 2f, 3f }));
            Assert.Equal(new[] { new Vector3d(1, 2, 3) }, fromFloat);

            Vector3d[] fromVec3f = BufferUtil.ToVector3d(new OneShotEnumerable<Vector3f>(new[] { new Vector3f(7f, 8f, 9f) }));
            Assert.Equal(new[] { new Vector3d(7, 8, 9) }, fromVec3f);

            Vector3d[] fromVec3d = BufferUtil.ToVector3d(new OneShotEnumerable<Vector3d>(new[] { new Vector3d(10, 11, 12) }));
            Assert.Equal(new[] { new Vector3d(10, 11, 12) }, fromVec3d);
        }

        [Fact]
        public void ToVector3f_SinglePassEnumerable_PreservesValues()
        {
            Vector3f[] fromFloat = BufferUtil.ToVector3f(new OneShotEnumerable<float>(new[] { 1f, 2f, 3f, 4f, 5f, 6f }));
            Assert.Equal(new[] { new Vector3f(1, 2, 3), new Vector3f(4, 5, 6) }, fromFloat);

            Vector3f[] fromDouble = BufferUtil.ToVector3f(new OneShotEnumerable<double>(new[] { 1.5, 2.5, 3.5 }));
            Assert.Equal(new[] { new Vector3f(1.5f, 2.5f, 3.5f) }, fromDouble);

            Vector3f[] fromVec3f = BufferUtil.ToVector3f(new OneShotEnumerable<Vector3f>(new[] { new Vector3f(7f, 8f, 9f) }));
            Assert.Equal(new[] { new Vector3f(7, 8, 9) }, fromVec3f);

            Vector3f[] fromVec3d = BufferUtil.ToVector3f(new OneShotEnumerable<Vector3d>(new[] { new Vector3d(10, 11, 12) }));
            Assert.Equal(new[] { new Vector3f(10, 11, 12) }, fromVec3d);
        }

        [Fact]
        public void ToIndex3i_SinglePassEnumerable_PreservesValues()
        {
            Index3i[] fromInt = BufferUtil.ToIndex3i(new OneShotEnumerable<int>(new[] { 10, 20, 30, 40, 50, 60 }));
            Assert.Equal(new[] { new Index3i(10, 20, 30), new Index3i(40, 50, 60) }, fromInt);

            Index3i[] fromIndex3i = BufferUtil.ToIndex3i(new OneShotEnumerable<Index3i>(new[] { new Index3i(1, 2, 3) }));
            Assert.Equal(new[] { new Index3i(1, 2, 3) }, fromIndex3i);

            Index3i[] fromVec3i = BufferUtil.ToIndex3i(new OneShotEnumerable<Vector3i>(new[] { new Vector3i(4, 5, 6) }));
            Assert.Equal(new[] { new Index3i(4, 5, 6) }, fromVec3i);
        }

        [Fact]
        public void Filter_StatefulDeduplicatingPredicate_CallsPredicateOncePerElement()
        {
            int[] data = { 5, 7, 5, 9, 7 };
            HashSet<int> seen = new HashSet<int>();
            int calls = 0;

            int[] result = BufferUtil.Filter(data, x => {
                calls++;
                return seen.Add(x);
            });

            Assert.Equal(data.Length, calls);
            Assert.Equal(new[] { 5, 7, 9 }, result);
            Assert.Null(BufferUtil.Filter(data, _ => false));
        }

        [Fact]
        public void DeepCopy_Array_SinglePassEnumerable_PreservesValues()
        {
            var source = new OneShotEnumerable<DuplicatableBox>(new[] {
                new DuplicatableBox(11),
                new DuplicatableBox(22)
            });

            DuplicatableBox[] copy = DeepCopy.Array(source);

            Assert.Equal(2, copy.Length);
            Assert.Equal(11, copy[0].Value);
            Assert.Equal(22, copy[1].Value);
        }
    }
}
