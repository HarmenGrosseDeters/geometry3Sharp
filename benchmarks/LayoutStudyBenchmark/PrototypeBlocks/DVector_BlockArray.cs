using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Throwaway benchmark prototype (Part B.3): same public and internal API as core/DVector.cs,
    /// replacing List&lt;T[]&gt; with a raw T[][] block array to remove the List indirection and _size check.
    /// </summary>
    public class DVector<T> : IEnumerable<T>
    {
        T[][] Blocks;
        int nBlocksUsed;
        int iCurBlock;
        int iCurBlockUsed;

        int nBlockSize = 2048;   // (1 << 11)
        const int nShiftBits = 11;
        const int nBlockIndexBitmask = 2047;   // low 11 bits

        public DVector()
        {
            iCurBlock = 0;
            iCurBlockUsed = 0;
            Blocks = new T[4][];
            Blocks[0] = new T[nBlockSize];
            nBlocksUsed = 1;
        }

        public DVector(DVector<T> copy)
        {
            nBlockSize = copy.nBlockSize;
            iCurBlock = copy.iCurBlock;
            iCurBlockUsed = copy.iCurBlockUsed;
            nBlocksUsed = copy.nBlocksUsed;
            Blocks = new T[Math.Max(4, nBlocksUsed)][];
            for (int i = 0; i < nBlocksUsed; ++i) {
                Blocks[i] = new T[nBlockSize];
                Array.Copy(copy.Blocks[i], Blocks[i], copy.Blocks[i].Length);
            }
        }

        public DVector(T[] data)
        {
            Initialize(data);
        }

        public DVector(IEnumerable<T> init)
        {
            iCurBlock = 0;
            iCurBlockUsed = 0;
            Blocks = new T[4][];
            Blocks[0] = new T[nBlockSize];
            nBlocksUsed = 1;
            foreach (T v in init)
                Add(v);
        }

        public int Length {
            get { return iCurBlock * nBlockSize + iCurBlockUsed; }
        }

        public int BlockCount {
            get { return nBlockSize; }
        }

        public int size {
            get { return Length; }
        }

        public bool empty {
            get { return iCurBlock == 0 && iCurBlockUsed == 0; }
        }

        public int MemoryUsageBytes {
            get { return (nBlocksUsed == 0) ? 0 : nBlocksUsed * nBlockSize * System.Runtime.InteropServices.Marshal.SizeOf(Blocks[0][0]); }
        }

        void ensure_block_capacity(int needed)
        {
            if (needed > Blocks.Length) {
                int next = Math.Max(needed, Blocks.Length * 2);
                Array.Resize(ref Blocks, next);
            }
        }

        public void Add(T value)
        {
            if (iCurBlockUsed == nBlockSize) {
                if (iCurBlock == nBlocksUsed - 1) {
                    ensure_block_capacity(nBlocksUsed + 1);
                    Blocks[nBlocksUsed++] = new T[nBlockSize];
                }
                iCurBlock++;
                iCurBlockUsed = 0;
            }
            Blocks[iCurBlock][iCurBlockUsed] = value;
            iCurBlockUsed++;
        }

        public void Add(T value, int nRepeat)
        {
            for (int i = 0; i < nRepeat; i++)
                Add(value);
        }

        public void Add(T[] values)
        {
            for (int i = 0; i < values.Length; ++i)
                Add(values[i]);
        }

        public void Add(T[] values, int nRepeat)
        {
            for (int i = 0; i < nRepeat; i++)
                for (int j = 0; j < values.Length; ++j)
                    Add(values[j]);
        }

        public void push_back(T value)
        {
            this.Add(value);
        }

        public void pop_back()
        {
            if (iCurBlockUsed == 0 && iCurBlock > 0) {
                iCurBlock--;
                iCurBlockUsed = nBlockSize;
            }
            if (iCurBlockUsed > 0)
                iCurBlockUsed--;
            if (iCurBlockUsed == 0 && iCurBlock > 0) {
                iCurBlock--;
                iCurBlockUsed = nBlockSize;
            }
        }

        public void insert(T value, int index)
        {
            insertAt(value, index);
        }

        [MethodImpl(JitHints.Optimize)]
        public void insertAt(T value, int index)
        {
            int s = size;
            if (index == s) {
                push_back(value);
            } else if (index > s) {
                resize(index);
                push_back(value);
            } else {
                this[index] = value;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        public void resize(int count)
        {
            if (Length == count)
                return;

            int nNumSegs = 1 + count / nBlockSize;
            int nCurCount = nBlocksUsed;

            if (nNumSegs < nCurCount) {
                for (int i = nNumSegs; i < nCurCount; ++i)
                    Blocks[i] = null;
                nBlocksUsed = nNumSegs;
            } else if (nNumSegs > nCurCount) {
                ensure_block_capacity(nNumSegs);
                for (int i = nCurCount; i < nNumSegs; ++i)
                    Blocks[i] = new T[nBlockSize];
                nBlocksUsed = nNumSegs;
            }

            iCurBlockUsed = count - (nNumSegs - 1) * nBlockSize;
            iCurBlock = nNumSegs - 1;
        }

        internal void ResizeLikePushBack(int count)
        {
            resize(count);
            if (count > 0 && count % nBlockSize == 0) {
                Blocks[--nBlocksUsed] = null;
                iCurBlock = count / nBlockSize - 1;
                iCurBlockUsed = nBlockSize;
            }
        }

        internal void SetFirst(T[] src, int count)
        {
            for (int done = 0, block = 0; done < count; ++block) {
                int n = Math.Min(nBlockSize, count - done);
                Array.Copy(src, done, Blocks[block], 0, n);
                done += n;
            }
        }

        internal void SetFirstRepeating(T[] pattern, int count)
        {
            for (int done = 0, block = 0; done < count; ++block) {
                int n = Math.Min(nBlockSize, count - done);
                T[] target = Blocks[block];
                int j = done % pattern.Length;
                for (int i = 0; i < n; ++i) {
                    target[i] = pattern[j];
                    if (++j == pattern.Length)
                        j = 0;
                }
                done += n;
            }
        }

        public void copy(DVector<T> copyIn)
        {
            int len = copyIn.Length;
            int fullBlocks = len >> nShiftBits;
            int rem = len & nBlockIndexBitmask;
            int neededBlocks = (len == 0) ? 1 : (rem == 0 ? fullBlocks : fullBlocks + 1);

            if (this.Blocks == null) {
                this.Blocks = new T[Math.Max(4, neededBlocks)][];
                this.nBlocksUsed = 0;
            }
            if (this.nBlocksUsed > neededBlocks) {
                for (int k = neededBlocks; k < this.nBlocksUsed; ++k)
                    this.Blocks[k] = null;
                this.nBlocksUsed = neededBlocks;
            } else if (this.nBlocksUsed < neededBlocks) {
                ensure_block_capacity(neededBlocks);
                for (int k = this.nBlocksUsed; k < neededBlocks; ++k)
                    this.Blocks[k] = new T[nBlockSize];
                this.nBlocksUsed = neededBlocks;
            }

            for (int k = 0; k < fullBlocks; ++k)
                Array.Copy(copyIn.Blocks[k], this.Blocks[k], nBlockSize);
            if (rem > 0)
                Array.Copy(copyIn.Blocks[fullBlocks], this.Blocks[fullBlocks], rem);

            iCurBlock = neededBlocks - 1;
            iCurBlockUsed = (len == 0) ? 0 : (rem == 0 ? nBlockSize : rem);
        }

        public T this[int i]
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get { return Blocks[i >> nShiftBits][i & nBlockIndexBitmask]; }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set { Blocks[i >> nShiftBits][i & nBlockIndexBitmask] = value; }
        }

        public T back {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get {
                return (iCurBlockUsed == 0 && iCurBlock > 0)
                    ? Blocks[iCurBlock - 1][nBlockSize - 1]
                    : Blocks[iCurBlock][iCurBlockUsed - 1];
            }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            set {
                if (iCurBlockUsed == 0 && iCurBlock > 0)
                    Blocks[iCurBlock - 1][nBlockSize - 1] = value;
                else
                    Blocks[iCurBlock][iCurBlockUsed - 1] = value;
            }
        }

        public T front {
            get { return Blocks[0][0]; }
            set { Blocks[0][0] = value; }
        }

        internal T[] RawBlock(int blockIndex) => Blocks[blockIndex];

        public void GetBuffer(T[] data)
        {
            int nLen = this.Length;
            for (int k = 0; k < nLen; ++k)
                data[k] = this[k];
        }

        public T[] GetBuffer()
        {
            T[] data = new T[this.Length];
            for (int k = 0; k < this.Length; ++k)
                data[k] = this[k];
            return data;
        }

        public T[] ToArray()
        {
            return GetBuffer();
        }

        public T2[] GetBufferCast<T2>()
        {
            T2[] data = new T2[this.Length];
            for (int k = 0; k < this.Length; ++k)
                data[k] = (T2)Convert.ChangeType(this[k], typeof(T2));
            return data;
        }

        public byte[] GetBytes()
        {
            Type type = typeof(T);
            int n = System.Runtime.InteropServices.Marshal.SizeOf(type);
            byte[] buffer = new byte[this.Length * n];
            int i = 0;
            for (int k = 0; k < iCurBlock; ++k) {
                Buffer.BlockCopy(Blocks[k], 0, buffer, i, nBlockSize * n);
                i += nBlockSize * n;
            }
            Buffer.BlockCopy(Blocks[iCurBlock], 0, buffer, i, iCurBlockUsed * n);
            return buffer;
        }

        public void Initialize(T[] data)
        {
            int blocks = data.Length / nBlockSize;
            int rem = data.Length - blocks * nBlockSize;
            int total = (rem != 0 || blocks == 0) ? blocks + 1 : blocks;
            Blocks = new T[Math.Max(4, total)][];
            nBlocksUsed = 0;
            int ai = 0;
            for (int i = 0; i < blocks; ++i) {
                T[] block = new T[nBlockSize];
                Array.Copy(data, ai, block, 0, nBlockSize);
                Blocks[nBlocksUsed++] = block;
                ai += nBlockSize;
            }
            iCurBlockUsed = rem;
            if (iCurBlockUsed != 0 || nBlocksUsed == 0) {
                T[] last = new T[nBlockSize];
                Array.Copy(data, ai, last, 0, iCurBlockUsed);
                Blocks[nBlocksUsed++] = last;
            } else {
                iCurBlockUsed = nBlockSize;
            }
            iCurBlock = nBlocksUsed - 1;
        }

        [Obsolete("Clear() sets every element to default but keeps the length (unlike List.Clear). Use Fill(default) for that, or resize(0) to empty the vector.")]
        public void Clear()
        {
            Fill(default(T));
        }

        public void Fill(T value)
        {
            for (int b = 0; b < nBlocksUsed; ++b) {
                T[] block = Blocks[b];
                if (block == null)
                    continue;
                for (int i = 0; i < block.Length; ++i)
                    block[i] = value;
            }
        }

        public void Apply(Action<T, int> applyF)
        {
            for (int bi = 0; bi < iCurBlock; ++bi) {
                T[] block = Blocks[bi];
                int i0 = bi * nBlockSize;
                for (int k = 0; k < nBlockSize; ++k)
                    applyF(block[k], i0 + k);
            }
            T[] lastblock = Blocks[iCurBlock];
            int last0 = iCurBlock * nBlockSize;
            for (int k = 0; k < iCurBlockUsed; ++k)
                applyF(lastblock[k], last0 + k);
        }

        public void ApplyReplace(Func<T, int, T> applyF)
        {
            for (int bi = 0; bi < iCurBlock; ++bi) {
                T[] block = Blocks[bi];
                int i0 = bi * nBlockSize;
                for (int k = 0; k < nBlockSize; ++k)
                    block[k] = applyF(block[k], i0 + k);
            }
            T[] lastblock = Blocks[iCurBlock];
            int last0 = iCurBlock * nBlockSize;
            for (int k = 0; k < iCurBlockUsed; ++k)
                lastblock[k] = applyF(lastblock[k], last0 + k);
        }

        public static unsafe void FastGetBuffer(DVector<double> v, double* pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(pCur.ToInt64() + v.nBlockSize * sizeof(double));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }

        public static unsafe void FastGetBuffer(DVector<float> v, float* pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(pCur.ToInt64() + v.nBlockSize * sizeof(float));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }

        public static unsafe void FastGetBuffer(DVector<int> v, int* pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(pCur.ToInt64() + v.nBlockSize * sizeof(int));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }

        public IEnumerator<T> GetEnumerator()
        {
            for (int bi = 0; bi < iCurBlock; ++bi) {
                T[] block = Blocks[bi];
                for (int k = 0; k < nBlockSize; ++k)
                    yield return block[k];
            }
            T[] lastblock = Blocks[iCurBlock];
            for (int k = 0; k < iCurBlockUsed; ++k)
                yield return lastblock[k];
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
            for (int i = 0; i < iCurBlock; ++i)
                yield return new DBlock() { data = Blocks[i], usedCount = nBlockSize };
            yield return new DBlock() { data = Blocks[iCurBlock], usedCount = iCurBlockUsed };
        }
    }
}
