using System;

namespace g3
{
    /// <summary>
    /// A set of non-negative ids as a bit array, enumerated in ascending id order: the contract of the
    /// <c>SortedSet&lt;int&gt;</c> it replaces where that is used only for ordered iteration, <c>Contains</c> and <c>Count</c>.
    /// Add and Contains are O(1); Clear and the enumeration cost O(span of the ids touched / 64). Not thread safe.
    /// </summary>
    internal sealed class IdBitSet
    {
        ulong[] words;
        int count;
        int lo = int.MaxValue, hi = -1;     // the range of words that may be non-zero

        internal IdBitSet(int idBound) { words = new ulong[Math.Max(1, (idBound + 63) >> 6)]; }

        internal int Count { get { return count; } }

        /// <summary> adds id (a duplicate changes nothing); returns true if it was not in the set </summary>
        internal bool Add(int id)
        {
            if (id < 0) throw new ArgumentOutOfRangeException(nameof(id));
            int w = id >> 6;
            if (w >= words.Length) Array.Resize(ref words, Math.Max(w + 1, words.Length * 2));
            ulong bit = 1UL << (id & 63);
            if ((words[w] & bit) != 0) return false;
            words[w] |= bit;
            ++count;
            if (w < lo) lo = w;
            if (w > hi) hi = w;
            return true;
        }

        internal bool Contains(int id)
        {
            if (id < 0) return false;
            int w = id >> 6;
            return w < words.Length && (words[w] & (1UL << (id & 63))) != 0;
        }

        internal void Clear()
        {
            if (hi >= 0) Array.Clear(words, lo, hi - lo + 1);
            count = 0; lo = int.MaxValue; hi = -1;
        }

        /// <summary> the ids in ascending order into a new array </summary>
        internal int[] ToArray()
        {
            int[] a = new int[count];
            int k = 0;
            foreach (int id in this) a[k++] = id;
            return a;
        }

        public Enumerator GetEnumerator() { return new Enumerator(this); }

        /// <summary> ascending ids; the set must not change during the enumeration </summary>
        internal struct Enumerator
        {
            readonly ulong[] words; readonly int hi;
            int w; ulong rest; int cur;
            internal Enumerator(IdBitSet s)
            {
                words = s.words; hi = s.hi; w = s.lo; cur = -1;
                rest = s.hi >= 0 ? words[s.lo] : 0;
                if (s.hi < 0) w = 0;
            }
            public int Current { get { return cur; } }
            public bool MoveNext()
            {
                while (rest == 0) {
                    if (++w > hi) return false;
                    rest = words[w];
                }
                int bit = trailingZeros(rest);
                rest &= rest - 1;
                cur = (w << 6) + bit;
                return true;
            }
            static int trailingZeros(ulong x)
            {
                int n = 0;
                if ((x & 0xFFFFFFFFUL) == 0) { n += 32; x >>= 32; }
                if ((x & 0xFFFFUL) == 0) { n += 16; x >>= 16; }
                if ((x & 0xFFUL) == 0) { n += 8; x >>= 8; }
                if ((x & 0xFUL) == 0) { n += 4; x >>= 4; }
                if ((x & 0x3UL) == 0) { n += 2; x >>= 2; }
                if ((x & 1UL) == 0) n += 1;
                return n;
            }
        }
    }
}
