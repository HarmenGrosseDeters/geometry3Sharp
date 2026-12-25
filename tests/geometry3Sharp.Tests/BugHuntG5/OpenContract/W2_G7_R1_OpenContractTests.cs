using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G7_R1_OpenContractTests
    {
        private sealed class DummyGridElem : IGridElement3
        {
            public int Value;

            public IGridElement3 CreateNewGridElement(bool bCopy)
            {
                return new DummyGridElem { Value = bCopy ? Value : 0 };
            }
        }

        private sealed class ArrayPointSet : IPointSet
        {
            private readonly Vector3d[] _points;

            public ArrayPointSet(Vector3d[] points)
            {
                _points = points;
            }

            public int VertexCount => _points.Length;
            public int MaxVertexID => _points.Length;
            public bool HasVertexNormals => false;
            public bool HasVertexColors => false;
            public Vector3d GetVertex(int i) => _points[i];
            public Vector3f GetVertexNormal(int i) => Vector3f.Zero;
            public Vector3f GetVertexColor(int i) => Vector3f.Zero;
            public bool IsVertex(int vID) => vID >= 0 && vID < _points.Length;
            public IEnumerable<int> VertexIndices() => Enumerable.Range(0, _points.Length);
            public int Timestamp => 0;
        }

        private sealed class OneShotEnumerable<T> : IEnumerable<T>
        {
            private readonly T[] _items;
            private bool _consumed;

            public OneShotEnumerable(T[] items)
            {
                _items = items;
            }

            public IEnumerator<T> GetEnumerator()
            {
                if (_consumed)
                    yield break;
                _consumed = true;
                for (int i = 0; i < _items.Length; ++i)
                    yield return _items[i];
            }

            IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
        }

        [Fact]
        public void ContOrientedBox3_SinglePassEnumerable_ContainsAllInputPoints()
        {
            Vector3d[] pts = new Vector3d[]
            {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(2.0, 0.0, 0.0),
                new Vector3d(0.0, 4.0, 0.0),
                new Vector3d(0.0, 0.0, 6.0)
            };

            var cont = new ContOrientedBox3(new OneShotEnumerable<Vector3d>(pts));
            Assert.True(cont.ResultValid);
            for (int i = 0; i < pts.Length; ++i)
                Assert.True(cont.Box.Contains(pts[i]));
        }
    }
}
