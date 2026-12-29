using System;
using System.Collections.Generic;
using g3;

namespace TerrainTilesBenchmark
{
    public static class HashUtil
    {
        const ulong Offset = 14695981039346656037UL;
        const ulong Prime = 1099511628211UL;

        public static ulong HashMesh(DMesh3 mesh)
        {
            ulong h = Offset;
            h = MixInt(h, mesh.VertexCount);
            h = MixInt(h, mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices())
            {
                Vector3d v = mesh.GetVertex(vid);
                h = MixInt(h, vid);
                h = MixDouble(h, v.x);
                h = MixDouble(h, v.y);
                h = MixDouble(h, v.z);
            }
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                h = MixInt(h, tid);
                h = MixInt(h, t.a);
                h = MixInt(h, t.b);
                h = MixInt(h, t.c);
            }
            return h;
        }

        public static ulong HashSeam(IReadOnlyList<int> indices)
        {
            ulong h = Offset;
            h = MixInt(h, indices.Count);
            for (int i = 0; i < indices.Count; ++i)
                h = MixInt(h, indices[i]);
            return h;
        }

        public static ulong MixInt(ulong h, int v)
        {
            uint u = unchecked((uint)v);
            for (int b = 0; b < 4; ++b)
            {
                h ^= (byte)(u & 0xFF);
                h *= Prime;
                u >>= 8;
            }
            return h;
        }

        public static ulong MixDouble(ulong h, double v)
        {
            ulong u = unchecked((ulong)BitConverter.DoubleToInt64Bits(v));
            for (int b = 0; b < 8; ++b)
            {
                h ^= (byte)(u & 0xFF);
                h *= Prime;
                u >>= 8;
            }
            return h;
        }

        public static ulong Combine(ulong a, ulong b)
        {
            for (int i = 0; i < 8; ++i)
            {
                a ^= (byte)(b & 0xFF);
                a *= Prime;
                b >>= 8;
            }
            return a;
        }
    }
}
