// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

// Nested dissection: the indexed max-heaps of the FM refinement
namespace g3
{
    internal static partial class CholeskyNestedDissection
    {
        // Deterministic indexed max-heap on keys (gain desc, id asc), storing vertex ids in [0, capacity).
        struct MaxGainHeap
        {
            int[] heap;
            int[] pos;
            int[] gain;
            public int Count;

            public MaxGainHeap(int capacity)
            {
                heap = new int[capacity];
                pos = new int[capacity];
                gain = new int[capacity];
                for (int i = 0; i < capacity; ++i) pos[i] = -1;
                Count = 0;
            }

            public void Clear()
            {
                for (int i = 0; i < Count; ++i) pos[heap[i]] = -1;
                Count = 0;
            }

            public int TopGain() { return gain[heap[0]]; }
            public int TopVertex() { return heap[0]; }

            bool Better(int a, int b)
            {
                int ga = gain[a], gb = gain[b];
                return ga > gb || (ga == gb && a < b);
            }

            public void PushOrUpdate(int v, int g)
            {
                int p = pos[v];
                if (p < 0) {
                    gain[v] = g;
                    p = Count++;
                    heap[p] = v;
                    pos[v] = p;
                    SiftUp(p);
                } else {
                    int old = gain[v];
                    gain[v] = g;
                    if (g > old) SiftUp(p);
                    else if (g < old) SiftDown(p);
                }
            }

            public void Remove(int v)
            {
                int p = pos[v];
                if (p < 0) return;
                pos[v] = -1;
                int last = heap[--Count];
                if (p < Count) {
                    heap[p] = last;
                    pos[last] = p;
                    SiftUp(p);
                    SiftDown(pos[last]);
                }
            }

            public int Pop()
            {
                int top = heap[0];
                pos[top] = -1;
                int last = heap[--Count];
                if (Count > 0) {
                    heap[0] = last;
                    pos[last] = 0;
                    SiftDown(0);
                }
                return top;
            }

            void SiftUp(int p)
            {
                int v = heap[p];
                while (p > 0) {
                    int parent = (p - 1) >> 1;
                    int pv = heap[parent];
                    if (!Better(v, pv)) break;
                    heap[p] = pv;
                    pos[pv] = p;
                    p = parent;
                }
                heap[p] = v;
                pos[v] = p;
            }

            void SiftDown(int p)
            {
                int v = heap[p];
                while (true) {
                    int c = (p << 1) + 1;
                    if (c >= Count) break;
                    if (c + 1 < Count && Better(heap[c + 1], heap[c])) c++;
                    int cv = heap[c];
                    if (!Better(cv, v)) break;
                    heap[p] = cv;
                    pos[cv] = p;
                    p = c;
                }
                heap[p] = v;
                pos[v] = p;
            }
        }

        // Sparse-key indexed max-heap backed by reusable O(nv) pos[] array (maintained at -1 between uses).
        struct SparseMaxGainHeap
        {
            int[] heap;
            int[] gain;
            int[] pos;
            public int Count;

            public SparseMaxGainHeap(int[] posBacking, int initialCap)
            {
                pos = posBacking;
                heap = new int[Math.Max(32, initialCap)];
                gain = new int[Math.Max(32, initialCap)];
                Count = 0;
            }

            public void Clear()
            {
                for (int i = 0; i < Count; ++i) pos[heap[i]] = -1;
                Count = 0;
            }

            public int TopGain() { return gain[0]; }
            public int TopVertex() { return heap[0]; }

            void EnsureCapacity(int need)
            {
                if (need <= heap.Length) return;
                int nc = Math.Max(need, heap.Length * 2);
                Array.Resize(ref heap, nc);
                Array.Resize(ref gain, nc);
            }

            public void PushOrUpdate(int v, int g)
            {
                int p = pos[v];
                if (p < 0) {
                    p = Count++;
                    EnsureCapacity(Count);
                    heap[p] = v;
                    gain[p] = g;
                    pos[v] = p;
                    SiftUp(p);
                } else {
                    int old = gain[p];
                    gain[p] = g;
                    if (g > old) SiftUp(p);
                    else if (g < old) SiftDown(p);
                }
            }

            public void Remove(int v)
            {
                int p = pos[v];
                if (p < 0) return;
                pos[v] = -1;
                int lastIdx = --Count;
                if (p < lastIdx) {
                    int lv = heap[lastIdx];
                    int lg = gain[lastIdx];
                    heap[p] = lv;
                    gain[p] = lg;
                    pos[lv] = p;
                    SiftUp(p);
                    SiftDown(pos[lv]);
                }
            }

            public int Pop()
            {
                int top = heap[0];
                pos[top] = -1;
                int lastIdx = --Count;
                if (Count > 0) {
                    int lv = heap[lastIdx];
                    heap[0] = lv;
                    gain[0] = gain[lastIdx];
                    pos[lv] = 0;
                    SiftDown(0);
                }
                return top;
            }

            void SiftUp(int p)
            {
                int v = heap[p], gv = gain[p];
                while (p > 0) {
                    int parent = (p - 1) >> 1;
                    int pv = heap[parent], gp = gain[parent];
                    if (gv < gp || (gv == gp && v > pv)) break;
                    heap[p] = pv;
                    gain[p] = gp;
                    pos[pv] = p;
                    p = parent;
                }
                heap[p] = v;
                gain[p] = gv;
                pos[v] = p;
            }

            void SiftDown(int p)
            {
                int v = heap[p], gv = gain[p];
                while (true) {
                    int c = (p << 1) + 1;
                    if (c >= Count) break;
                    if (c + 1 < Count) {
                        int g0 = gain[c], g1 = gain[c + 1];
                        if (g1 > g0 || (g1 == g0 && heap[c + 1] < heap[c])) c++;
                    }
                    int cv = heap[c], gc = gain[c];
                    if (gc < gv || (gc == gv && cv > v)) break;
                    heap[p] = cv;
                    gain[p] = gc;
                    pos[cv] = p;
                    p = c;
                }
                heap[p] = v;
                gain[p] = gv;
                pos[v] = p;
            }
        }
    }
}
