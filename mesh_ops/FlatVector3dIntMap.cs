using System;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Flat open-addressed linear-probing map from <see cref="Vector3d"/> to <see cref="int"/>.
    /// Prototype for #4351 trial 3: treats -0.0 as +0.0 and NaN == NaN (matching Dictionary&lt;Vector3d, int&gt;).
    /// </summary>
    internal struct FlatVector3dIntMap
    {
        struct Entry
        {
            public Vector3d Key;
            public int Value;
            public byte Used;
        }

        Entry[] entries;
        int mask;
        int count;
        int growAt;

        public FlatVector3dIntMap(int capacity)
        {
            int cap = 16;
            long target = Math.Max(16L, ((long)capacity * 10L + 6L) / 7L);
            while (cap < target && cap < (1 << 29))
                cap <<= 1;
            entries = new Entry[cap];
            mask = cap - 1;
            count = 0;
            growAt = (int)((long)cap * 7L / 10L);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool EqualKey(in Vector3d a, in Vector3d b)
        {
            return (a.x == b.x || (double.IsNaN(a.x) && double.IsNaN(b.x)))
                && (a.y == b.y || (double.IsNaN(a.y) && double.IsNaN(b.y)))
                && (a.z == b.z || (double.IsNaN(a.z) && double.IsNaN(b.z)));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Hash(in Vector3d k)
        {
            double x = k.x == 0.0 ? 0.0 : (double.IsNaN(k.x) ? double.NaN : k.x);
            double y = k.y == 0.0 ? 0.0 : (double.IsNaN(k.y) ? double.NaN : k.y);
            double z = k.z == 0.0 ? 0.0 : (double.IsNaN(k.z) ? double.NaN : k.z);
            ulong h = (ulong)BitConverter.DoubleToInt64Bits(x);
            h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9UL;
            h ^= (ulong)BitConverter.DoubleToInt64Bits(y);
            h = (h ^ (h >> 27)) * 0x94d049bb133111ebUL;
            h ^= (ulong)BitConverter.DoubleToInt64Bits(z);
            return h ^ (h >> 31);
        }

        void Grow()
        {
            int newCap = entries.Length << 1;
            var old = entries;
            entries = new Entry[newCap];
            mask = newCap - 1;
            growAt = (int)((long)newCap * 7L / 10L);
            for (int i = 0; i < old.Length; ++i) {
                if (old[i].Used == 0) continue;
                int slot = (int)(Hash(in old[i].Key) & (uint)mask);
                while (entries[slot].Used != 0)
                    slot = (slot + 1) & mask;
                entries[slot] = old[i];
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TryGetValue(Vector3d key, out int value)
        {
            int slot = (int)(Hash(in key) & (uint)mask);
            while (true) {
                ref Entry e = ref entries[slot];
                if (e.Used == 0) {
                    value = 0;
                    return false;
                }
                if (EqualKey(in e.Key, in key)) {
                    value = e.Value;
                    return true;
                }
                slot = (slot + 1) & mask;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Set(Vector3d key, int value)
        {
            if (count >= growAt)
                Grow();
            int slot = (int)(Hash(in key) & (uint)mask);
            while (true) {
                ref Entry e = ref entries[slot];
                if (e.Used == 0) {
                    e.Key = key;
                    e.Value = value;
                    e.Used = 1;
                    count++;
                    return;
                }
                if (EqualKey(in e.Key, in key)) {
                    e.Value = value;
                    return;
                }
                slot = (slot + 1) & mask;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public int Increment(Vector3d key)
        {
            if (count >= growAt)
                Grow();
            int slot = (int)(Hash(in key) & (uint)mask);
            while (true) {
                ref Entry e = ref entries[slot];
                if (e.Used == 0) {
                    e.Key = key;
                    e.Value = 1;
                    e.Used = 1;
                    count++;
                    return 0;
                }
                if (EqualKey(in e.Key, in key)) {
                    int prev = e.Value;
                    e.Value = prev + 1;
                    return prev;
                }
                slot = (slot + 1) & mask;
            }
        }
    }
}
