using System;
using System.Collections;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class BufferUtilConfirmedTests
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

            IEnumerator IEnumerable.GetEnumerator()
            {
                return GetEnumerator();
            }
        }

        // S4: core/BufferUtil.cs — ToVector3d<T> enumerates IEnumerable<T> twice (Count() then foreach),
        // silently returning zero vectors for a valid single-pass sequence.
        [Fact]
        public void ToVector3d_SinglePassEnumerable_PreservesValues()
        {
            var source = new OneShotEnumerable<double>(new double[] { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 });

            Vector3d[] result = BufferUtil.ToVector3d(source);

            Assert.Equal(2, result.Length);
            Assert.Equal(new Vector3d(1.0, 2.0, 3.0), result[0]);
            Assert.Equal(new Vector3d(4.0, 5.0, 6.0), result[1]);
        }

        // S5: core/BufferUtil.cs — ToVector3f<T> enumerates IEnumerable<T> twice (Count() then foreach),
        // silently returning zero vectors for a valid single-pass sequence.
        [Fact]
        public void ToVector3f_SinglePassEnumerable_PreservesValues()
        {
            var source = new OneShotEnumerable<float>(new float[] { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f });

            Vector3f[] result = BufferUtil.ToVector3f(source);

            Assert.Equal(2, result.Length);
            Assert.Equal(new Vector3f(1.0f, 2.0f, 3.0f), result[0]);
            Assert.Equal(new Vector3f(4.0f, 5.0f, 6.0f), result[1]);
        }

        // S6: core/BufferUtil.cs — ToIndex3i<T> enumerates IEnumerable<T> twice (Count() then foreach),
        // silently returning zero Index3i elements for a valid single-pass sequence.
        [Fact]
        public void ToIndex3i_SinglePassEnumerable_PreservesValues()
        {
            var source = new OneShotEnumerable<int>(new int[] { 10, 20, 30, 40, 50, 60 });

            Index3i[] result = BufferUtil.ToIndex3i(source);

            Assert.Equal(2, result.Length);
            Assert.Equal(new Index3i(10, 20, 30), result[0]);
            Assert.Equal(new Index3i(40, 50, 60), result[1]);
        }
    }
}
