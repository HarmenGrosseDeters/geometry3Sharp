using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace g3
{
    /// <summary>
    /// Dynamic vector backed by a single contiguous array that grows geometrically by 1.5x when
    /// capacity is exceeded, with exact-capacity internal helpers for copies, resizes, and readers.
    /// Note that on .NET Framework 4.8 without <c>&lt;gcAllowVeryLargeObjects enabled="true"/&gt;</c>
    /// (and on 32-bit runtimes), any single managed array is capped at 2 GB.
    /// </summary>
    public class DVector<T> : IEnumerable<T>
    {
        const int CompatBlockSize = 2048;
        internal const int InitialGrowCapacity = 64;
        // Standard CLR single-dimensional array element limit (Array.MaxLength on .NET 6+).
        internal const int MaxArrayLength = 0x7FEFFFFF;
        // Conservative byte payload ceiling for a single 1D array under the 2 GB CLR object limit
        // (32-bit runtimes, and .NET Framework 4.8 when gcAllowVeryLargeObjects is not enabled).
        internal const long MaxTwoGbArrayPayloadBytes = 0x7FFFFFC7L - 32L;

        internal static readonly int ElementSizeBytes = ComputeElementSizeBytes();
        internal static readonly bool IsNetFrameworkRuntime = DetectNetFramework();
        internal static readonly bool HasHardTwoGbLimit = IntPtr.Size == 4;

        T[] Data;
        int nCount;

        static int ComputeElementSizeBytes()
        {
#if NET5_0_OR_GREATER
            return Math.Max(1, Unsafe.SizeOf<T>());
#else
            if (!typeof(T).IsValueType)
                return IntPtr.Size;
            if (typeof(T) == typeof(bool))
                return 1;
            if (typeof(T) == typeof(char))
                return 2;
            try {
                return Math.Max(1, Marshal.SizeOf(typeof(T)));
            } catch {
                return IntPtr.Size;
            }
#endif
        }

        static bool DetectNetFramework()
        {
            try {
                string desc = RuntimeInformation.FrameworkDescription;
                if (!string.IsNullOrEmpty(desc) && desc.StartsWith(".NET Framework", StringComparison.OrdinalIgnoreCase))
                    return true;
            } catch {
                // fall back to core library check below
            }
            return string.Equals(typeof(object).Assembly.GetName().Name, "mscorlib", StringComparison.OrdinalIgnoreCase);
        }

        /// <summary>
        /// Maximum element count for a single contiguous array of elements of size <paramref name="elementSizeBytes"/>.
        /// Pure calculation so callers and tests can check both 64-bit .NET and 2 GB-limited (.NET Framework 4.8 / 32-bit) limits without allocating.
        /// </summary>
        internal static int MaxElementsFor(int elementSizeBytes, bool twoGbObjectLimit)
        {
            if (!twoGbObjectLimit)
                return MaxArrayLength;
            int stride = Math.Max(1, elementSizeBytes);
            long byBytes = MaxTwoGbArrayPayloadBytes / stride;
            return byBytes >= MaxArrayLength ? MaxArrayLength : (int)byBytes;
        }

        internal static string FormatLimitExceededMessage(string typeName, long requestedElements, int elementSizeBytes, bool twoGbObjectLimit)
        {
            int maxElements = MaxElementsFor(elementSizeBytes, twoGbObjectLimit);
            long requestedBytes = requestedElements > 0 && elementSizeBytes > 0 && requestedElements <= long.MaxValue / elementSizeBytes
                ? requestedElements * elementSizeBytes
                : long.MaxValue;
            if (twoGbObjectLimit) {
                return string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "DVector<{0}> cannot allocate {1} elements (~{2} bytes): exceeds the 2 GB single-array limit ({3} elements of {4} bytes). On 64-bit .NET Framework 4.8, enable <gcAllowVeryLargeObjects enabled=\"true\"/> in App.config, or use 64-bit .NET.",
                    typeName, requestedElements, requestedBytes, maxElements, elementSizeBytes);
            }
            return string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "DVector<{0}> cannot allocate {1} elements: exceeds the CLR single-array limit of {2} elements.",
                typeName, requestedElements, maxElements);
        }

        internal static int ValidateExactCapacity(long requestedCapacity, int elementSizeBytes, bool twoGbObjectLimit)
        {
            if (requestedCapacity < 0)
                throw new ArgumentOutOfRangeException(nameof(requestedCapacity), "DVector capacity cannot be negative.");
            int hardMax = MaxElementsFor(elementSizeBytes, twoGbObjectLimit);
            if (requestedCapacity > hardMax)
                throw new OutOfMemoryException(FormatLimitExceededMessage(typeof(T).Name, requestedCapacity, elementSizeBytes, twoGbObjectLimit));
            return (int)requestedCapacity;
        }

        /// <summary>
        /// Computes the next backing array capacity under 1.5x geometric growth.
        /// When <paramref name="clampGeometricAtTwoGb"/> is true (e.g. .NET Framework 4.8 where gcAllowVeryLargeObjects may be off),
        /// geometric overshoot is clamped to the 2 GB element ceiling if <paramref name="minCapacity"/> itself fits within 2 GB.
        /// </summary>
        internal static int ComputeNextCapacity(int currentCapacity, long minCapacity, int elementSizeBytes, bool twoGbObjectLimit, bool clampGeometricAtTwoGb = false)
        {
            if (minCapacity < 0)
                throw new OutOfMemoryException(FormatLimitExceededMessage(typeof(T).Name, minCapacity, elementSizeBytes, twoGbObjectLimit));
            int hardMax = MaxElementsFor(elementSizeBytes, twoGbObjectLimit);
            if (minCapacity > hardMax)
                throw new OutOfMemoryException(FormatLimitExceededMessage(typeof(T).Name, minCapacity, elementSizeBytes, twoGbObjectLimit));

            long nextLong = currentCapacity < InitialGrowCapacity
                ? InitialGrowCapacity
                : (long)currentCapacity + (currentCapacity >> 1);
            if (nextLong < minCapacity)
                nextLong = minCapacity;

            if (clampGeometricAtTwoGb && !twoGbObjectLimit) {
                int twoGbMax = MaxElementsFor(elementSizeBytes, twoGbObjectLimit: true);
                if (minCapacity <= twoGbMax && nextLong > twoGbMax)
                    nextLong = twoGbMax;
            }

            if (nextLong > hardMax)
                nextLong = hardMax;
            return (int)nextLong;
        }

        static T[] AllocArrayChecked(int len, bool uninitializedForCopy)
        {
            if (len <= 0)
                return Array.Empty<T>();
            try {
#if NET5_0_OR_GREATER
                if (uninitializedForCopy && !RuntimeHelpers.IsReferenceOrContainsReferences<T>())
                    return GC.AllocateUninitializedArray<T>(len);
#endif
                return new T[len];
            } catch (OutOfMemoryException ex) when (IsNetFrameworkRuntime && (long)len * ElementSizeBytes > MaxTwoGbArrayPayloadBytes) {
                throw new OutOfMemoryException(FormatLimitExceededMessage(typeof(T).Name, len, ElementSizeBytes, twoGbObjectLimit: true), ex);
            }
        }

        static void ResizeArrayChecked(ref T[] data, int newLength)
        {
            try {
                Array.Resize(ref data, newLength);
            } catch (OutOfMemoryException ex) when (IsNetFrameworkRuntime && (long)newLength * ElementSizeBytes > MaxTwoGbArrayPayloadBytes) {
                throw new OutOfMemoryException(FormatLimitExceededMessage(typeof(T).Name, newLength, ElementSizeBytes, twoGbObjectLimit: true), ex);
            }
        }

        static T[] AllocExactForCopy(int len)
        {
            return AllocArrayChecked(len, uninitializedForCopy: true);
        }

        public DVector()
        {
            Data = Array.Empty<T>();
            nCount = 0;
        }

        internal DVector(int initialCapacity)
        {
            if (initialCapacity <= 0) {
                Data = Array.Empty<T>();
            } else {
                int cap = ValidateExactCapacity(initialCapacity, ElementSizeBytes, HasHardTwoGbLimit);
                Data = AllocArrayChecked(cap, uninitializedForCopy: false);
            }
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
                    int cap = ValidateExactCapacity(len, ElementSizeBytes, HasHardTwoGbLimit);
                    Data = AllocArrayChecked(cap, uninitializedForCopy: false);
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

        /// <summary>
        /// Maximum element count a block returned by <see cref="BlockIterator"/> may hold.
        /// Returns at least 2048 for compatibility with callers that inspect a default vector's block size,
        /// and equals <see cref="Length"/> when the vector exceeds 2048 elements because storage is one contiguous array.
        /// </summary>
        public int BlockCount {
            get { return nCount > CompatBlockSize ? nCount : CompatBlockSize; }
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
                long bytes = (long)Data.Length * ElementSizeBytes;
                return bytes > int.MaxValue ? int.MaxValue : (int)bytes;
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
            int cap = ValidateExactCapacity(minCapacity, ElementSizeBytes, HasHardTwoGbLimit);
            ResizeArrayChecked(ref Data, cap);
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
        void grow(long minCapacity)
        {
            int next = ComputeNextCapacity(Data.Length, minCapacity, ElementSizeBytes, HasHardTwoGbLimit, clampGeometricAtTwoGb: IsNetFrameworkRuntime);
            ResizeArrayChecked(ref Data, next);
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
            grow((long)idx + 1);
            Data[idx] = value;
            nCount = idx + 1;
        }

        public void Add(T value, int nRepeat)
        {
            if (nRepeat <= 0)
                return;
            long need = (long)nCount + nRepeat;
            if (need > Data.Length)
                grow(need);
            T[] d = Data;
            int idx = nCount;
            for (int i = 0; i < nRepeat; i++)
                d[idx + i] = value;
            nCount = (int)need;
        }

        public void Add(T[] values)
        {
            if (values.Length == 0)
                return;
            long need = (long)nCount + values.Length;
            if (need > Data.Length)
                grow(need);
            Array.Copy(values, 0, Data, nCount, values.Length);
            nCount = (int)need;
        }

        public void Add(T[] values, int nRepeat)
        {
            if (nRepeat <= 0 || values.Length == 0)
                return;
            long addLen = (long)values.Length * nRepeat;
            long need = (long)nCount + addLen;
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
                long need = (long)index + 1;
                if (need > Data.Length)
                    grow(need);
                Data[index] = value;
                nCount = (int)need;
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
                int cap = ValidateExactCapacity(count, ElementSizeBytes, HasHardTwoGbLimit);
                ResizeArrayChecked(ref Data, cap);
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
            long totalBytes = (long)nCount * n;
            int len = ValidateExactCapacity(totalBytes, 1, HasHardTwoGbLimit);
            byte[] buffer = len == 0 ? Array.Empty<byte>() : new byte[len];
            if (nCount > 0)
                Buffer.BlockCopy(Data, 0, buffer, 0, len);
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

        /// <summary>
        /// View over a contiguous storage slice returned by <see cref="BlockIterator"/>.
        /// Writes to <see cref="data"/> at indices <c>0 .. usedCount - 1</c> modify the vector directly
        /// while the vector has not reallocated; once the vector grows or replaces its backing array,
        /// a previously obtained <see cref="DBlock"/> still points to the old array and is no longer the live storage.
        /// </summary>
        public struct DBlock
        {
            public T[] data;
            public int usedCount;
        }

        /// <summary>
        /// Yields the live backing storage array as a single <see cref="DBlock"/> with <see cref="DBlock.usedCount"/>
        /// equal to <see cref="Length"/>. Writes through <see cref="DBlock.data"/> modify the vector directly;
        /// however, a block taken before the vector grows (or is resized/trimmed/copied into a new array)
        /// is no longer the live storage.
        /// </summary>
        public IEnumerable<DBlock> BlockIterator()
        {
            yield return new DBlock() { data = Data, usedCount = nCount };
        }
    }
}
