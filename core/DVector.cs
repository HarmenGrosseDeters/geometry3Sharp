using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace g3
{
    // Prototype (#4351 item 2): single contiguous T[] storage with lazy empty array,
    // exact capacity where size is known (copy, compact copy, resize, Reserve, AdoptExact),
    // and 1.5x growth for unknown-size appends.
    public class DVector<T> : IEnumerable<T>
    {
        const int CompatBlockSize = 2048;
        const int InitialGrowCapacity = 64;
        // Standard CLR single-dimensional array element limit (Array.MaxLength on .NET 6+).
        internal const int MaxArrayLength = 0x7FEFFFFF;

        T[] Data;
        int nCount;

        static T[] AllocExactForCopy(int len)
        {
            if (len <= 0)
                return Array.Empty<T>();
#if NET5_0_OR_GREATER
            if (!RuntimeHelpers.IsReferenceOrContainsReferences<T>())
                return GC.AllocateUninitializedArray<T>(len);
#endif
            return new T[len];
        }

        public DVector()
        {
            Data = Array.Empty<T>();
            nCount = 0;
        }

        internal DVector(int initialCapacity)
        {
            if (initialCapacity > MaxArrayLength)
                throw new OutOfMemoryException("DVector capacity exceeds CLR single-array element limit (" + MaxArrayLength + ")");
            Data = initialCapacity > 0 ? new T[initialCapacity] : Array.Empty<T>();
            nCount = 0;
        }

        public DVector(DVector<T> copy)
        {
            int len = copy.nCount;
            nCount = len;
            if (len == 0) {
                Data = Array.Empty<T>();
            } else {
                Data = AllocExactForCopy(len);
                Array.Copy(copy.Data, 0, Data, 0, len);
            }
        }

        public DVector(T[] data)
        {
            Initialize(data);
        }

        public DVector(IEnumerable<T> init)
        {
            if (init is ICollection<T> col) {
                int len = col.Count;
                if (len == 0) {
                    Data = Array.Empty<T>();
                    nCount = 0;
                } else {
                    Data = new T[len];
                    col.CopyTo(Data, 0);
                    nCount = len;
                }
                return;
            }
            Data = Array.Empty<T>();
            nCount = 0;
            foreach (T v in init)
                Add(v);
        }

        public int Length {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return nCount; }
        }

        public int BlockCount {
            get { return CompatBlockSize; }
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
            get {
                if (Data.Length == 0)
                    return 0;
                return Data.Length * Marshal.SizeOf(typeof(T));
            }
        }

        internal int Capacity {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Data.Length; }
        }

        internal T[] RawBuffer {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Data; }
        }

        /// <summary>
        /// Ensure backing capacity is at least minCapacity using an exact allocation (no geometric overshoot).
        /// </summary>
        internal void Reserve(int minCapacity)
        {
            if (minCapacity <= Data.Length)
                return;
            if (minCapacity > MaxArrayLength)
                throw new OutOfMemoryException("DVector capacity exceeds CLR single-array element limit (" + MaxArrayLength + ")");
            Array.Resize(ref Data, minCapacity);
        }

        /// <summary>
        /// Adopt an owned exact-length array directly without copying.
        /// </summary>
        internal void AdoptExact(T[] exactArray)
        {
            if (exactArray == null || exactArray.Length == 0) {
                Data = Array.Empty<T>();
                nCount = 0;
            } else {
                Data = exactArray;
                nCount = exactArray.Length;
            }
        }

        /// <summary>
        /// Release unused tail capacity if Data.Length exceeds nCount.
        /// </summary>
        internal void TrimExcess()
        {
            if (nCount == 0) {
                Data = Array.Empty<T>();
            } else if (Data.Length > nCount) {
                T[] trimmed = AllocExactForCopy(nCount);
                Array.Copy(Data, 0, trimmed, 0, nCount);
                Data = trimmed;
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        void grow(int minCapacity)
        {
            if (minCapacity < 0 || minCapacity > MaxArrayLength)
                throw new OutOfMemoryException("DVector length exceeds CLR single-array element limit (" + MaxArrayLength + ")");
            int cur = Data.Length;
            long nextLong = cur < InitialGrowCapacity ? InitialGrowCapacity : (long)cur + (cur >> 1);
            if (nextLong < minCapacity)
                nextLong = minCapacity;
            if (nextLong > MaxArrayLength)
                nextLong = MaxArrayLength;
            Array.Resize(ref Data, (int)nextLong);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Add(T value)
        {
            int idx = nCount;
            T[] d = Data;
            if ((uint)idx < (uint)d.Length) {
                d[idx] = value;
                nCount = idx + 1;
            } else {
                add_with_grow(value);
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        void add_with_grow(T value)
        {
            int idx = nCount;
            grow(idx + 1);
            Data[idx] = value;
            nCount = idx + 1;
        }

        public void Add(T value, int nRepeat)
        {
            if (nRepeat <= 0)
                return;
            int need = checked(nCount + nRepeat);
            if (need > Data.Length)
                grow(need);
            T[] d = Data;
            int idx = nCount;
            for (int i = 0; i < nRepeat; i++)
                d[idx + i] = value;
            nCount = need;
        }

        public void Add(T[] values)
        {
            if (values.Length == 0)
                return;
            int need = checked(nCount + values.Length);
            if (need > Data.Length)
                grow(need);
            Array.Copy(values, 0, Data, nCount, values.Length);
            nCount = need;
        }

        public void Add(T[] values, int nRepeat)
        {
            if (nRepeat <= 0 || values.Length == 0)
                return;
            int need = checked(nCount + checked(values.Length * nRepeat));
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
            if (nCount > 0) {
                nCount--;
#if NET5_0_OR_GREATER
                if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
                    Data[nCount] = default(T);
#else
                Data[nCount] = default(T);
#endif
            }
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
                int need = checked(index + 1);
                if (need > Data.Length)
                    grow(need);
                Data[index] = value;
                nCount = need;
            } else {
                Data[index] = value;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        public void resize(int count)
        {
            if (count < 0)
                throw new ArgumentOutOfRangeException(nameof(count));
            if (nCount == count)
                return;
            if (count == 0) {
                Data = Array.Empty<T>();
                nCount = 0;
                return;
            }
            if (count > Data.Length) {
                if (count > MaxArrayLength)
                    throw new OutOfMemoryException("DVector resize exceeds CLR single-array element limit (" + MaxArrayLength + ")");
                Array.Resize(ref Data, count);
            } else if (count < nCount) {
                if (Data.Length > CompatBlockSize && count <= (Data.Length >> 1)) {
                    T[] shrunk = AllocExactForCopy(count);
                    Array.Copy(Data, 0, shrunk, 0, count);
                    Data = shrunk;
                } else {
                    Array.Clear(Data, count, nCount - count);
                }
            }
            nCount = count;
        }

        /// <summary> resize(count) with exact capacity </summary>
        internal void ResizeLikePushBack(int count)
        {
            resize(count);
        }

        /// <summary> sets the first count elements (the vector has at least that many) to those of src </summary>
        internal void SetFirst(T[] src, int count)
        {
            if (count > 0)
                Array.Copy(src, 0, Data, 0, count);
        }

        /// <summary> sets the first count elements to the pattern repeated from index 0 </summary>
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
            if (len == 0) {
                Data = Array.Empty<T>();
                nCount = 0;
                return;
            }
            if (Data == null || Data.Length < len || (Data.Length > CompatBlockSize && Data.Length > len * 2)) {
                Data = AllocExactForCopy(len);
            } else if (len < nCount) {
                Array.Clear(Data, len, nCount - len);
            }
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

        public void GetBuffer(T[] data)
        {
            if (nCount > 0)
                Array.Copy(Data, 0, data, 0, nCount);
        }

        public T[] GetBuffer()
        {
            if (nCount == 0)
                return Array.Empty<T>();
            T[] data = AllocExactForCopy(nCount);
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
            int n = Marshal.SizeOf<T>();
            byte[] buffer = new byte[nCount * n];
            if (nCount > 0)
                Buffer.BlockCopy(Data, 0, buffer, 0, nCount * n);
            return buffer;
        }

        public void Initialize(T[] data)
        {
            int len = data.Length;
            nCount = len;
            if (len == 0) {
                Data = Array.Empty<T>();
            } else {
                Data = AllocExactForCopy(len);
                Array.Copy(data, 0, Data, 0, len);
            }
        }

        /// <summary>
        /// Sets every element to default. The length does not change, unlike List.Clear().
        /// </summary>
        [Obsolete("Clear() sets every element to default but keeps the length (unlike List.Clear). Use Fill(default) for that, or resize(0) to empty the vector.")]
        public void Clear()
        {
            Fill(default(T));
        }

        /// <summary>
        /// Set every element to value. The length does not change.
        /// </summary>
        public void Fill(T value)
        {
            T[] d = Data;
            int n = nCount;
            for (int i = 0; i < n; ++i)
                d[i] = value;
        }

        /// <summary>
        /// Apply action to each element of vector.
        /// </summary>
        public void Apply(Action<T, int> applyF)
        {
            T[] d = Data;
            int n = nCount;
            for (int i = 0; i < n; ++i)
                applyF(d[i], i);
        }

        /// <summary>
        /// set vec[i] = applyF(vec[i], i) for each element of vector
        /// </summary>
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
                Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
        }

        public static unsafe void FastGetBuffer(DVector<float> v, float* pBuffer)
        {
            if (v.nCount > 0)
                Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
        }

        public static unsafe void FastGetBuffer(DVector<int> v, int* pBuffer)
        {
            if (v.nCount > 0)
                Marshal.Copy(v.Data, 0, new IntPtr(pBuffer), v.nCount);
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

        /// <summary>
        /// Yields chunks of at most BlockCount (2048) elements in independent snapshot arrays so callers holding a block
        /// while the vector grows retain an unmodified copy without pinning the backing array.
        /// </summary>
        public IEnumerable<DBlock> BlockIterator()
        {
            if (nCount == 0) {
                yield return new DBlock() { data = Array.Empty<T>(), usedCount = 0 };
                yield break;
            }
            for (int offset = 0; offset < nCount; offset += CompatBlockSize) {
                int used = Math.Min(CompatBlockSize, nCount - offset);
                T[] chunk = AllocExactForCopy(used);
                Array.Copy(Data, offset, chunk, 0, used);
                yield return new DBlock() { data = chunk, usedCount = used };
            }
        }
    }
}
