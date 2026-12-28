using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using g3;

namespace gs
{
    /// <summary>
    /// What SolidBooleanPipeline keeps by itself (RepairOnRefusalRemember) of the repairs with RepairOnRefusal, so that a Union, an Intersection and a Difference of the same meshes repair each
    /// input once without a SolidBooleanRepairCache of the caller.
    /// The link to a mesh is weak: what is kept for it goes when nobody else holds the mesh. While it lives, at most Capacity meshes have something kept (the oldest goes first).
    /// Nothing stale is used: a mesh is known again only if its Timestamp, its counts and a hash of everything a repair reads (positions, triangles, groups, colors, normals, UVs) are the
    /// same, so a change through a raw buffer, which no Timestamp counts, is seen too
    /// </summary>
    internal sealed class SolidBooleanRepairMemory
    {
        /// <summary> the one of all pipelines </summary>
        internal static readonly SolidBooleanRepairMemory Shared = new SolidBooleanRepairMemory();

        /// <summary> how many meshes have something kept: the two inputs of a few booleans. An input that is read on one side (SolidBooleanPipeline.DoubledPartsMode) needs two, itself and its copy </summary>
        internal const int Capacity = 8;

        sealed class Held
        {
            public Contents State;
            public readonly SolidBooleanRepairCache Cache = new SolidBooleanRepairCache(1);     // (holds the mesh; the table still lets both go together)
        }

        readonly ConditionalWeakTable<DMesh3, Held> table = new ConditionalWeakTable<DMesh3, Held>();
        readonly List<WeakReference<DMesh3>> order = new List<WeakReference<DMesh3>>();     // (the meshes of the table, the oldest first)

        /// <summary> what is kept for the mesh as it is now, null if nothing </summary>
        internal SolidBooleanRepairCache Of(DMesh3 mesh)
        {
            Held h;
            lock (order)
                if (!table.TryGetValue(mesh, out h))
                    return null;
            if (h.State.Equals(new Contents(mesh)))
                return h.Cache;
            lock (order)
                if (table.TryGetValue(mesh, out Held now) && now == h)
                    forget(mesh);
            return null;
        }

        /// <summary> the place for what is to be kept for the mesh as it is now </summary>
        internal SolidBooleanRepairCache For(DMesh3 mesh)
        {
            var state = new Contents(mesh);
            lock (order) {
                if (table.TryGetValue(mesh, out Held h) && h.State.Equals(state))
                    return h.Cache;
                forget(mesh);
                h = new Held { State = state };
                table.Add(mesh, h);
                order.Add(new WeakReference<DMesh3>(mesh));
                while (order.Count > Capacity) {
                    if (order[0].TryGetTarget(out DMesh3 oldest))
                        table.Remove(oldest);
                    order.RemoveAt(0);
                }
                return h.Cache;
            }
        }

        // (called with the lock; the entries of meshes that are gone go too)
        void forget(DMesh3 mesh)
        {
            table.Remove(mesh);
            order.RemoveAll(w => !w.TryGetTarget(out DMesh3 m) || ReferenceEquals(m, mesh));
        }

        // everything of a mesh that a repair or its copy can depend on. The hash is a 64-bit mix, not cryptographic: it guards against a change by another part of the program, not against a
        // caller that builds a collision (SelfIntersectionCertificate)
        struct Contents : IEquatable<Contents>
        {
            readonly int timestamp, vertices, triangles, maxVertexID, maxTriangleID, components;
            readonly ulong hash;

            public Contents(DMesh3 mesh)
            {
                timestamp = mesh.Timestamp;
                vertices = mesh.VertexCount;
                triangles = mesh.TriangleCount;
                maxVertexID = mesh.MaxVertexID;
                maxTriangleID = mesh.MaxTriangleID;
                bool normals = mesh.HasVertexNormals, colors = mesh.HasVertexColors, uvs = mesh.HasVertexUVs, groups = mesh.HasTriangleGroups;
                components = (normals ? 1 : 0) | (colors ? 2 : 0) | (uvs ? 4 : 0) | (groups ? 8 : 0);
                ulong h = 0x9E3779B97F4A7C15UL;
                for (int vid = 0; vid < maxVertexID; ++vid) {
                    if (!mesh.IsVertex(vid))
                        continue;
                    Vector3d p = mesh.GetVertex(vid);
                    h = mix(h, (ulong)vid);
                    h = mix(h, bits(p.x));
                    h = mix(h, bits(p.y));
                    h = mix(h, bits(p.z));
                    if (normals)
                        h = mix(h, mesh.GetVertexNormal(vid));
                    if (colors)
                        h = mix(h, mesh.GetVertexColor(vid));
                    if (uvs) {
                        Vector2f uv = mesh.GetVertexUV(vid);
                        h = mix(mix(h, bits(uv.x)), bits(uv.y));
                    }
                }
                for (int tid = 0; tid < maxTriangleID; ++tid) {
                    if (!mesh.IsTriangle(tid))
                        continue;
                    Index3i t = mesh.GetTriangle(tid);
                    h = mix(h, (ulong)tid);
                    h = mix(h, ((ulong)(uint)t.a << 32) | (uint)t.b);
                    h = mix(h, (uint)t.c);
                    if (groups)
                        h = mix(h, (uint)mesh.GetTriangleGroup(tid));
                }
                hash = h;
            }

            public bool Equals(Contents o)
            {
                return timestamp == o.timestamp && vertices == o.vertices && triangles == o.triangles && maxVertexID == o.maxVertexID && maxTriangleID == o.maxTriangleID
                    && components == o.components && hash == o.hash;
            }

            static ulong bits(double x) { return (ulong)BitConverter.DoubleToInt64Bits(x); }
            static ulong mix(ulong h, Vector3f v) { return mix(mix(mix(h, bits(v.x)), bits(v.y)), bits(v.z)); }
            static ulong mix(ulong h, ulong x) { return SelfIntersectionCertificate.mix(h, x); }
        }
    }
}
