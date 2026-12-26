// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Append-only list in fixed-size chunks that are never moved: elements can be read while another thread
    /// appends (appends must be serialized by the caller).
    /// </summary>
    public class ChunkedList<T>
    {
        // 2048 elements: chunks of structs up to 40 bytes stay below the large object heap threshold (85000 bytes)
        const int Shift = 11, Size = 1 << Shift, Mask = Size - 1;
        volatile T[][] chunks = new T[16][];
        int count;

        public int Count { get { return System.Threading.Volatile.Read(ref count); } }

        public T this[int i] { get { return chunks[i >> Shift][i & Mask]; } }

        /// <summary> element i by reference (it must have been Set), for Volatile reads and writes </summary>
        internal ref T Ref(int i) { return ref chunks[i >> Shift][i & Mask]; }

        readonly object growLock = new object();

        /// <summary> set element i (thread-safe for distinct i; Count becomes at least i + 1) </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Set(int i, T v)
        {
            int ci = i >> Shift;
            T[][] ch = chunks;
            if (ci >= ch.Length || ch[ci] == null) {
                lock (growLock) {
                    ch = chunks;
                    if (ci >= ch.Length) {
                        int n = ch.Length;
                        while (n <= ci) n *= 2;
                        T[][] grown = new T[n][];
                        Array.Copy(ch, grown, ch.Length);
                        chunks = ch = grown;
                    }
                    // (a plain store that the fast paths read without the lock: in the .NET memory model a reference
                    // assignment is a release and the read through it is data-dependent, on ARM64 too)
                    if (ch[ci] == null)
                        ch[ci] = new T[Size];
                }
            }
            ch[ci][i & Mask] = v;
            int c;
            while ((c = System.Threading.Volatile.Read(ref count)) < i + 1)
                if (System.Threading.Interlocked.CompareExchange(ref count, i + 1, c) == c)
                    break;
        }

        [MethodImpl(JitHints.Optimize)]
        public void Add(T v)
        {
            int c = count, ci = c >> Shift;
            T[][] ch = chunks;
            if (ci == ch.Length) {
                T[][] grown = new T[2 * ch.Length][];
                Array.Copy(ch, grown, ch.Length);
                chunks = ch = grown;
            }
            if (ch[ci] == null)
                ch[ci] = new T[Size];
            ch[ci][c & Mask] = v;
            System.Threading.Volatile.Write(ref count, c + 1);
        }
    }



    /// <summary>
    /// Hash for edge keys (a &lt;&lt; 32 | b): the default long hash is a ^ b, which collides for most edges of a mesh
    /// </summary>
    internal sealed class EdgeKeyComparer : IEqualityComparer<long>
    {
        public static readonly EdgeKeyComparer Instance = new EdgeKeyComparer();
        public bool Equals(long a, long b) { return a == b; }
        [MethodImpl(JitHints.Optimize)]
        public int GetHashCode(long key)
        {
            // SplitMix64 finalizer
            ulong z = (ulong)key + 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            z ^= z >> 31;
            return (int)z ^ (int)(z >> 32);
        }
    }
}
