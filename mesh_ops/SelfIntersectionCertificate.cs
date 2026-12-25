using System;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// A certificate that a mesh has no self-intersections (#2273, EMBER lever 2 of docs/internal/plans/boolean-ember-lever-2.md): the
    /// arrangement of an ExactMeshBoolean can then skip the join of that operand with itself. Internal and issued only by the
    /// library for a mesh it has just checked itself: SolidBooleanPipeline issues one for its result after the final check
    /// (Report.Clean: MeshRobustRepair.NotCleanReason is empty, so the mesh is closed, has no degenerate triangle and no pair of
    /// triangles that intersects or touches beyond the vertices they share). There is no way for a caller to state that a mesh is clean.
    ///
    /// The certificate is bound to the mesh object and to its contents: the mesh's Timestamp and ShapeTimestamp, its counts and maxima of
    /// ids, and two hashes of the vertex coordinates (bit patterns, by id) and of the triangles (by id). IsValid computes all of it again
    /// (O(n), a small part of the self-join it replaces) and is false for any mesh that differs: an edit through a DMesh3 method changes
    /// the timestamps, an edit through a raw buffer or the same sequence of edits that restores the timestamps changes the hashes; a copy
    /// of a mesh is another object and has no certificate. The hashes are 64-bit mixes, not cryptographic: they guard against a mesh that
    /// is edited by accident or by another part of the program, not against a caller that builds a collision.
    /// </summary>
    internal static class SelfIntersectionCertificate
    {
        sealed class Stamp
        {
            public int Timestamp, ShapeTimestamp, VertexCount, TriangleCount, MaxVertexID, MaxTriangleID;
            public ulong VertexHash, TriangleHash;
        }

        static readonly ConditionalWeakTable<DMesh3, Stamp> table = new ConditionalWeakTable<DMesh3, Stamp>();

        /// <summary>
        /// tests and benchmarks: false switches the use of certificates off on the calling thread (a mesh is then never taken as certified there),
        /// to compare the two paths; the setting is per thread, so a test that switches it does not change what another test running at the same
        /// time does
        /// </summary>
        internal static bool Enabled { get { return !disabled; } set { disabled = !value; } }
        [ThreadStatic] static bool disabled;

        /// <summary> the number of valid certificates found by IsValid and of those that were found invalid, for tests </summary>
        internal static long Hits, Misses;

        /// <summary>
        /// Certifies the mesh as it is now. The caller has checked that it has no self-intersections (SolidBooleanPipeline: Report.Clean of the
        /// final check) and must not change it afterwards (a change is detected, and then the certificate is not used)
        /// </summary>
        internal static void Issue(DMesh3 mesh)
        {
            if (mesh == null)
                return;
            Stamp s = stamp_of(mesh);
            // (Remove then Add is not atomic: two issuers on one mesh would make Add throw; AddOrUpdate is missing on netstandard2.0)
            lock (table) {
                table.Remove(mesh);
                table.Add(mesh, s);
            }
        }

        /// <summary> per mesh of the list: IsValid; null if none is </summary>
        internal static bool[] ValidOf(System.Collections.Generic.IList<DMesh3> meshes)
        {
            bool[] valid = null;
            for (int i = 0; i < meshes.Count; ++i)
                if (IsValid(meshes[i])) {
                    if (valid == null)
                        valid = new bool[meshes.Count];
                    valid[i] = true;
                }
            return valid;
        }

        /// <summary> removes the certificate of the mesh, if it has one </summary>
        internal static void Revoke(DMesh3 mesh)
        {
            if (mesh != null)
                table.Remove(mesh);
        }

        /// <summary> true if the mesh has a certificate and is, in everything the stamp covers, the mesh that was certified </summary>
        internal static bool IsValid(DMesh3 mesh)
        {
            if (Enabled == false || mesh == null)
                return false;
            Stamp s;
            if (table.TryGetValue(mesh, out s) == false)
                return false;
            Stamp now = stamp_of(mesh);
            bool same = now.Timestamp == s.Timestamp && now.ShapeTimestamp == s.ShapeTimestamp && now.VertexCount == s.VertexCount
                && now.TriangleCount == s.TriangleCount && now.MaxVertexID == s.MaxVertexID && now.MaxTriangleID == s.MaxTriangleID
                && now.VertexHash == s.VertexHash && now.TriangleHash == s.TriangleHash;
            if (same)
                System.Threading.Interlocked.Increment(ref Hits);
            else
                System.Threading.Interlocked.Increment(ref Misses);
            return same;
        }

        static Stamp stamp_of(DMesh3 mesh)
        {
            var s = new Stamp {
                Timestamp = mesh.Timestamp, ShapeTimestamp = mesh.ShapeTimestamp,
                VertexCount = mesh.VertexCount, TriangleCount = mesh.TriangleCount,
                MaxVertexID = mesh.MaxVertexID, MaxTriangleID = mesh.MaxTriangleID
            };
            ulong hv = 0x9E3779B97F4A7C15UL, ht = 0xC2B2AE3D27D4EB4FUL;
            for (int vid = 0; vid < mesh.MaxVertexID; ++vid) {
                if (mesh.IsVertex(vid) == false)
                    continue;
                Vector3d p = mesh.GetVertex(vid);
                hv = mix(hv, (ulong)vid);
                hv = mix(hv, (ulong)BitConverter.DoubleToInt64Bits(p.x));
                hv = mix(hv, (ulong)BitConverter.DoubleToInt64Bits(p.y));
                hv = mix(hv, (ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            for (int tid = 0; tid < mesh.MaxTriangleID; ++tid) {
                if (mesh.IsTriangle(tid) == false)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                ht = mix(ht, (ulong)tid);
                ht = mix(ht, ((ulong)(uint)t.a << 32) | (uint)t.b);
                ht = mix(ht, (ulong)(uint)t.c);
            }
            s.VertexHash = hv;
            s.TriangleHash = ht;
            return s;
        }

        // a 64-bit mixing step (SplitMix64's finalizer on the sum), order dependent
        internal static ulong mix(ulong h, ulong x)
        {
            ulong z = h + 0x9E3779B97F4A7C15UL + x * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }
    }
}
