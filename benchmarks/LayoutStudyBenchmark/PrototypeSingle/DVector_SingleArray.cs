using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Throwaway benchmark prototype (Part B.3): same public and internal API as core/DVector.cs,
    /// backed by a single contiguous T[] array grown by doubling to measure the upper bound of flat storage.
    /// </summary>
    public class DVector<T> : IEnumerable<T>
    {
        const int InitialCapacity = 2048;

        T[] Data;
        int nCount;

        public DVector()
        {
            Data = new T[InitialCapacity];
            nCount = 0;
        }

        public DVector(DVector<T> copy)
        {
            nCount = copy.nCount;
            int cap = Math.Max(InitialCapacity, copy.Data.Length);
            Data = new T[cap];
            if (nCount > 0)
                Array.Copy(copy.Data, 0, Data, 0, nCount);
        }

        public DVector(T[] data)
        {
            Initialize(data);
        }

        public DVector(IEnumerable<T> init)
        {
            Data = new T[InitialCapacity];
            nCount = 0;
            foreach (T v in init)
                Add(v);
        }

        public int Length {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return nCount; }
        }

        // Single-array storage presents one block of length Data.Length so RefCountVector.trim() and
        // gSerialization BlockIterator() work unchanged without touching library files.
        public int BlockCount {
            get { return Data.Length; }
        }

        public int size {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return nCount; }
        }

        public bool empty {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return nCount == 0; }
        }

        public int MemoryUsageBytes {
            get { return Data.Length * System.Runtime.InteropServices.Marshal.SizeOf(default(T)); }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        void grow(int minCapacity)
        {
            int cur = Data.Length;
            int next = cur < InitialCapacity ? InitialCapacity : cur * 2;
            if ((uint)next < (uint)minCapacity)
                next = minCapacity;
            Array.Resize(ref Data, next);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Add(T value)
        {
            int idx = nCount;
            if ((uint)idx >= (uint)Data.Length)
                grow(idx + 1);
            Data[idx] = value;
            nCount = idx + 1;
        }

        public void Add(T value, int nRepeat)
        {
            if (nRepeat <= 0)
                return;
            int need = nCount + nRepeat;
            if (need > Data.Length)
                grow(need);
            for (int i = 0; i < nRepeat; i++)
                Data[nCount++] = value;
        }

        public void Add(T[] values)
        {
            if (values.Length == 0)
                return;
            int need = nCount + values.Length;
            if (need > Data.Length)
                grow(need);
            Array.Copy(values, 0, Data, nCount, values.Length);
            nCount = need;
        }

        public void Add(T[] values, int nRepeat)
        {
            if (nRepeat <= 0 || values.Length == 0)
                return;
            int need = nCount + values.Length * nRepeat;
            if (need > Data.Length)
                grow(need);
            for (int i = 0; i < nRepeat; i++) {
                Array.Copy(values, 0, Data, nCount, values.Length);
                nCount += values.Length;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void push_back(T value)
        {
            Add(value);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void pop_back()
        {
            if (nCount > 0)
                nCount--;
        }

        public void insert(T value, int index)
        {
            insertAt(value, index);
        }

        [MethodImpl(JitHints.Optimize)]
        public void insertAt(T value, int index)
        {
            int s = nCount;
            if (index == s) {
                Add(value);
            } else if (index > s) {
                resize(index);
                Add(value);
            } else {
                Data[index] = value;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        public void resize(int count)
        {
            if (nCount == count)
                return;
            if (count > Data.Length) {
                grow(count);
            } else if (count < nCount) {
                // Keep shrunk tail zeroed so a later growth matches fresh zero-initialized blocks.
                Array.Clear(Data, count, nCount - count);
            }
            nCount = count;
        }

        internal void ResizeLikePushBack(int count)
        {
            resize(count);
        }

        internal void SetFirst(T[] src, int count)
        {
            Array.Copy(src, 0, Data, 0, count);
        }

        internal void SetFirstRepeating(T[] pattern, int count)
        {
            T[] target = Data;
            int plen = pattern.Length;
            int j = 0;
            for (int i = 0; i < count; ++i) {
                target[i] = pattern[j];
                if (++j == plen)
                    j = 0;
            }
        }

        public void copy(DVector<T> copyIn)
        {
            int len = copyIn.nCount;
            if (Data == null || Data.Length < len) {
                int cap = Math.Max(InitialCapacity, len);
                Data = new T[cap];
            } else if (len < nCount) {
                Array.Clear(Data, len, nCount - len);
            }
            if (len > 0)
                Array.Copy(copyIn.Data, 0, Data, 0, len);
            nCount = len;
        }

        public T this[int i]
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Data[i]; }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set { Data[i] = value; }
        }

        public T back {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Data[nCount - 1]; }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set { Data[nCount - 1] = value; }
        }

        public T front {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Data[0]; }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set { Data[0] = value; }
        }

        internal T[] RawBlock(int blockIndex)
        {
            if (blockIndex != 0)
                throw new ArgumentOutOfRangeException(nameof(blockIndex));
            return Data;
        }

        public void GetBuffer(T[] data)
        {
            Array.Copy(Data, 0, data, 0, nCount);
        }

        public T[] GetBuffer()
        {
            T[] data = new T[nCount];
            Array.Copy(Data, 0, data, 0, nCount);
            return data;
        }

        public T[] ToArray()
        {
            return GetBuffer();
        }

        public T2[] GetBufferCast<T2>()
        {
            T2[] data = new T2[nCount];
            for (int k = 0; k < nCount; ++k)
                data[k] = (T2)Convert.ChangeType(Data[k], typeof(T2));
            return data;
        }

        public byte[] GetBytes()
        {
            int n = System.Runtime.InteropServices.Marshal.SizeOf(typeof(T));
            byte[] buffer = new byte[nCount * n];
            if (nCount > 0)
                Buffer.BlockCopy(Data, 0, buffer, 0, nCount * n);
            return buffer;
        }

        public void Initialize(T[] data)
        {
            nCount = data.Length;
            int cap = Math.Max(InitialCapacity, nCount);
            Data = new T[cap];
            if (nCount > 0)
                Array.Copy(data, 0, Data, 0, nCount);
        }

        [Obsolete("Clear() sets every element to default but keeps the length (unlike List.Clear). Use Fill(default) for that, or resize(0) to empty the vector.")]
        public void Clear()
        {
            Fill(default(T));
        }

        public void Fill(T value)
        {
            T[] d = Data;
            for (int i = 0; i < d.Length; ++i)
                d[i] = value;
        }

        public void Apply(Action<T, int> applyF)
        {
            T[] d = Data;
            int n = nCount;
            for (int i = 0; i < n; ++i)
                applyF(d[i], i);
        }

        public void ApplyReplace(Func<T, int, T> applyF)
        {
            T[] d = Data;
            int n = nCount;
            for (int i = 0; i < n; ++i)
                d[i] = applyF(d[i], i);
        }

        public static unsafe void FastGetBuffer(DVector<double> v, double* pBuffer)
        {
            if (v.nCount > 0)
                System.Runtime.InteropServices.Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
        }

        public static unsafe void FastGetBuffer(DVector<float> v, float* pBuffer)
        {
            if (v.nCount > 0)
                System.Runtime.InteropServices.Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
        }

        public static unsafe void FastGetBuffer(DVector<int> v, int* pBuffer)
        {
            if (v.nCount > 0)
                System.Runtime.InteropServices.Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
        }

        public IEnumerator<T> GetEnumerator()
        {
            T[] d = Data;
            int n = nCount;
            for (int i = 0; i < n; ++i)
                yield return d[i];
        }

        IEnumerator IEnumerable.GetEnumerator()
        {
            return GetEnumerator();
        }

        public struct DBlock
        {
            public T[] data;
            public int usedCount;
        }

        public IEnumerable<DBlock> BlockIterator()
        {
            yield return new DBlock() { data = Data, usedCount = nCount };
        }
    }
}
