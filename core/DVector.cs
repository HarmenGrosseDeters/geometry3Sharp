using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{

    //
    // [RMS] AAAAHHHH usage of Blocks vs iCurBlock is not consistent!!
    //   - Should be supporting Capacity vs Size...
    //   - this[] operator does not check bounds, so it can write to any valid Block
    //   - some fns discard Blocks beyond iCurBlock
    //   - wtf...
    public class DVector<T> : IEnumerable<T>
    {
        List<T[]> Blocks;
        int iCurBlock;
        int iCurBlockUsed;
        
        // [RMS] nBlockSize must be a power-of-two, so we can use bit-shifts in operator[]
        int nBlockSize = 2048;   // (1 << 11)
        const int nShiftBits = 11;
        const int nBlockIndexBitmask = 2047;   // low 11 bits

        public DVector() {
            iCurBlock = 0;
            iCurBlockUsed = 0;
            Blocks = new List<T[]>();
            Blocks.Add(new T[nBlockSize]);
        }

        public DVector(DVector<T> copy)
        {
            nBlockSize = copy.nBlockSize;
            iCurBlock = copy.iCurBlock;
            iCurBlockUsed = copy.iCurBlockUsed;
            Blocks = new List<T[]>();
            for ( int i = 0; i < copy.Blocks.Count; ++i ) {
                Blocks.Add(new T[nBlockSize]);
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
            Blocks = new List<T[]>();
            Blocks.Add(new T[nBlockSize]);
            foreach (T v in init)
                Add(v);
        }



        //public int Capacity {
        //    get { return Blocks.Count * nBlockSize;  }
        //}

        public int Length {
            get { return iCurBlock * nBlockSize + iCurBlockUsed;  }
        }

        public int BlockCount {
            get { return nBlockSize; }
        }

        public int size {
            get { return Length; }
        }
                
        public bool empty 
        {
            get { return iCurBlock == 0 && iCurBlockUsed == 0; }
        }
        
        public int MemoryUsageBytes {
            get { return (Blocks.Count == 0) ? 0 : Blocks.Count * nBlockSize * System.Runtime.InteropServices.Marshal.SizeOf(Blocks[0][0]); }
        }

        public void Add(T value)
        {
            if ( iCurBlockUsed == nBlockSize ) {
                if ( iCurBlock == Blocks.Count-1 )
                    Blocks.Add(new T[nBlockSize]);
                iCurBlock++;
                iCurBlockUsed = 0;
            }
            Blocks[iCurBlock][iCurBlockUsed] = value;
            iCurBlockUsed++;
        }

        public void Add(T value, int nRepeat) {
            for (int i = 0; i < nRepeat; i++)
                Add(value);
        }

        public void Add(T[] values)
        {
            // TODO make this more efficient?
            for (int i = 0; i < values.Length; ++i)
                Add(values[i]);
        }

        public void Add(T[] values, int nRepeat)
        {
            for (int i = 0; i < nRepeat; i++)
                for (int j = 0; j < values.Length; ++j)
                    Add(values[j]);
        }


        public void push_back(T value) {
            this.Add(value);
        }
        public void pop_back() {
            // resize() can leave an empty current block, then the last element is in the previous block
            if (iCurBlockUsed == 0 && iCurBlock > 0) {
                iCurBlock--;
                iCurBlockUsed = nBlockSize;
            }
            if (iCurBlockUsed > 0)
                iCurBlockUsed--;
            if (iCurBlockUsed == 0 && iCurBlock > 0)
            {
                iCurBlock--;
                iCurBlockUsed = nBlockSize;

                // remove block ??
            }
        }

        public void insert(T value, int index) {
            insertAt(value, index);
        }
        [MethodImpl(JitHints.Optimize)]
        public void insertAt(T value, int index) {
            int s = size;
            if (index == s) {
                push_back( value );
            } else if ( index > s ) { 
                resize( index );
                push_back(value);
            } else {
                this[index] = value;
            }
        }


        [MethodImpl(JitHints.Optimize)]
        public void resize(int count) {
            if (Length == count)
                return;

            // figure out how many segments we need
            int nNumSegs = 1 + (int)count / nBlockSize;

            // figure out how many are currently allocated...
            int nCurCount = Blocks.Count;

            // erase extra segments memory
            for (int i = nNumSegs; i < nCurCount; ++i)
                Blocks[i] = null;

            // resize to right number of segments
            // (the list of segments at least doubles: insertAt past the end resizes at every new segment, and a list copied each
            // time makes filling a large vector quadratic)
            if ( nNumSegs >= Blocks.Count ) {
                if ( nNumSegs > Blocks.Capacity )
                    Blocks.Capacity = Math.Max(nNumSegs, 2 * Blocks.Capacity);
            } else
                Blocks.RemoveRange(nNumSegs, Blocks.Count - nNumSegs);

            // allocate new segments
            for (int i = (int)nCurCount; i < nNumSegs; ++i) {
                Blocks.Add(new T[nBlockSize]);
            }

            // mark last segment
            iCurBlockUsed = count - (nNumSegs-1)*nBlockSize;

            iCurBlock = nNumSegs-1;            
        }


        /// <summary> resize(count) that leaves the state that count push_backs leave (a full last block at a multiple of the block size, not an empty block after it) </summary>
        internal void ResizeLikePushBack(int count)
        {
            resize(count);
            if (count > 0 && count % nBlockSize == 0) {
                // (resize adds a block for the next element: the pushes would not have added it yet)
                Blocks.RemoveAt(Blocks.Count - 1);
                iCurBlock = count / nBlockSize - 1;
                iCurBlockUsed = nBlockSize;
            }
        }

        /// <summary> sets the first count elements (the vector has at least that many) to those of src, block by block </summary>
        internal void SetFirst(T[] src, int count)
        {
            for (int done = 0, block = 0; done < count; ++block) {
                int n = Math.Min(nBlockSize, count - done);
                Array.Copy(src, done, Blocks[block], 0, n);
                done += n;
            }
        }

        /// <summary> sets the first count elements (the vector has at least that many) to the pattern repeated from index 0: element i is pattern[i % pattern.Length] </summary>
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

            if (this.Blocks == null)
                this.Blocks = new List<T[]>(neededBlocks);
            if (this.Blocks.Count > neededBlocks)
                this.Blocks.RemoveRange(neededBlocks, this.Blocks.Count - neededBlocks);
            else if (this.Blocks.Count < neededBlocks) {
                if (this.Blocks.Capacity < neededBlocks)
                    this.Blocks.Capacity = neededBlocks;
                for (int k = this.Blocks.Count; k < neededBlocks; ++k)
                    this.Blocks.Add(new T[nBlockSize]);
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
            // [RMS] bit-shifts here are significantly faster
            get {
                //int bi = i / nBlockSize;
                //return Blocks[bi][i - (bi * nBlockSize)];
                //int bi = i >> nShiftBits;
                //return Blocks[bi][i - (bi << nShiftBits)];
                return Blocks[i >> nShiftBits][i & nBlockIndexBitmask];
            }
            set {
                //int bi = i / nBlockSize;
                //Blocks[bi][i - (bi * nBlockSize)] = value;
                //int bi = i >> nShiftBits;
                //Blocks[bi][i - (bi << nShiftBits)] = value;
                Blocks[i >> nShiftBits][i & nBlockIndexBitmask] = value;
            }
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



        // TODO: 
        //   - iterate through blocks in above to avoid div/mod for each element
        //   - provide function that takes lambda?


        // [RMS] slowest option, but only one that is completely generic
        public void GetBuffer(T[] data)
        {
            int nLen = this.Length;
            for (int k = 0; k < nLen; ++k)
                data[k] = this[k];
        }
        public T[] GetBuffer()      // todo: deprecate this...
        {
            T[] data = new T[this.Length];
            for (int k = 0; k < this.Length; ++k)
                data[k] = this[k];
            return data;
        }
        public T[] ToArray() {
            return GetBuffer();
        }

        // warning: this may be quite slow!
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
            // blocks after iCurBlock may still be allocated, but are not used
            for ( int k = 0; k < iCurBlock; ++k ) {
                Buffer.BlockCopy(Blocks[k], 0, buffer, i, nBlockSize * n);
                i += nBlockSize * n;
            }
            Buffer.BlockCopy(Blocks[iCurBlock], 0, buffer, i, iCurBlockUsed * n);
            return buffer;
        }



        public void Initialize(T[] data)
        {
            int blocks = data.Length / nBlockSize;
            Blocks = new List<T[]>();
            int ai = 0;
            for (int i = 0; i < blocks; ++i) {
                T[] block = new T[nBlockSize];
                Array.Copy(data, ai, block, 0, nBlockSize);
                Blocks.Add(block);
                ai += nBlockSize;
            }
            iCurBlockUsed = data.Length - ai;
            if (iCurBlockUsed != 0 || Blocks.Count == 0) {
                T[] last = new T[nBlockSize];
                Array.Copy(data, ai, last, 0, iCurBlockUsed);
                Blocks.Add(last);
            } else {
                iCurBlockUsed = nBlockSize;
            }
            iCurBlock = Blocks.Count - 1;
        }




        /// <summary>
        /// Calls Array.Clear() on each block, which sets value to 'default' for type.
        /// The length does not change, unlike List.Clear().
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
            foreach (var block in Blocks) {
                if (block == null)
                    continue;
                for (int i = 0; i < block.Length; ++i)      // no Array.Fill in netstandard2.0
                    block[i] = value;
            }
        }


        /// <summary>
        /// Apply action to each element of vector. Iterates by block so this is more efficient.
        /// </summary>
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


        /// <summary>
        /// set vec[i] = applyF(vec[i], i) for each element of vector
        /// </summary>
        public void ApplyReplace(Func<T, int, T> applyF)
        {
            for ( int bi = 0; bi < iCurBlock; ++bi ) {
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




        /*
         * [RMS] C# resolves generics at compile-type, so we cannot call an overloaded
         *   function based on the generic type. Hence, we have these static helpers for
         *   common cases...
         */

        public static unsafe void FastGetBuffer(DVector<double> v, double * pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;     // blocks after iCurBlock are not used
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(
                    pCur.ToInt64() + v.nBlockSize * sizeof(double));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }
        public static unsafe void FastGetBuffer(DVector<float> v, float * pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;     // blocks after iCurBlock are not used
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(
                    pCur.ToInt64() + v.nBlockSize * sizeof(float));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }
        public static unsafe void FastGetBuffer(DVector<int> v, int * pBuffer)
        {
            IntPtr pCur = new IntPtr(pBuffer);
            int N = v.iCurBlock + 1;     // blocks after iCurBlock are not used
            for (int k = 0; k < N - 1; k++) {
                System.Runtime.InteropServices.Marshal.Copy(v.Blocks[k], 0, pCur, v.nBlockSize);
                pCur = new IntPtr(
                    pCur.ToInt64() + v.nBlockSize * sizeof(int));
            }
            System.Runtime.InteropServices.Marshal.Copy(v.Blocks[N - 1], 0, pCur, v.iCurBlockUsed);
        }



        public IEnumerator<T> GetEnumerator() {
            for (int bi = 0; bi < iCurBlock; ++bi) {
                T[] block = Blocks[bi];
                for (int k = 0; k < nBlockSize; ++k)
                    yield return block[k];
            }
            T[] lastblock = Blocks[iCurBlock];
            for (int k = 0; k < iCurBlockUsed; ++k)
                yield return lastblock[k];
        }
        IEnumerator IEnumerable.GetEnumerator() {
            return GetEnumerator();
        }



        // block iterator
        public struct DBlock
        {
            public T[] data;
            public int usedCount;
        }
		public IEnumerable< DBlock > BlockIterator() {
            for (int i = 0; i < iCurBlock; ++i)
                yield return new DBlock() { data = Blocks[i], usedCount = nBlockSize };
            yield return new DBlock() { data = Blocks[iCurBlock], usedCount = iCurBlockUsed };
		}

    }
}
