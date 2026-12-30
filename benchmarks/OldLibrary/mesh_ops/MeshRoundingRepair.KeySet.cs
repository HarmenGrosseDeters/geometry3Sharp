using System;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        /// <summary> a set of longs that is emptied in constant time, however large it once was (HashSet.Clear writes over all its places; the repair empties the set for every edit it looks at) </summary>
        internal sealed class KeySet
        {
            long[] keys = new long[16];
            int[] stamps = new int[16];
            int stamp = 1;

            public int Count { get; private set; }

            public void Clear()
            {
                Count = 0;
                if (++stamp == int.MaxValue) {
                    Array.Clear(stamps, 0, stamps.Length);
                    stamp = 1;
                }
            }

            // the place of key, or the free one where it belongs
            int place(long key)
            {
                int mask = keys.Length - 1, k = EdgeKeyComparer.Instance.GetHashCode(key) & mask;
                while (stamps[k] == stamp && keys[k] != key)
                    k = (k + 1) & mask;
                return k;
            }

            public bool Contains(long key) { return stamps[place(key)] == stamp; }

            public bool Add(long key)
            {
                int k = place(key);
                if (stamps[k] == stamp)
                    return false;
                keys[k] = key; stamps[k] = stamp;
                if (2 * ++Count > keys.Length)
                    grow();
                return true;
            }

            void grow()
            {
                long[] old = keys;
                int[] used = stamps;
                keys = new long[2 * old.Length];
                stamps = new int[2 * old.Length];
                for (int i = 0; i < old.Length; ++i)
                    if (used[i] == stamp) {
                        int k = place(old[i]);
                        keys[k] = old[i]; stamps[k] = stamp;
                    }
            }
        }
    }
}
