using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        // RejectInvertingPasses: the closed components of a mesh by the sign of their signed volume
        sealed class ComponentSigns
        {
            public Index2i Counts;          // components with a positive (a) and a negative (b) volume
            public double Volume, AbsVolume;    // the sum of the signed volumes of the closed components, and of their absolute values
            public sbyte[] VertexSign;      // per vertex id: the sign of its closed component (0: open, no volume, no vertex)
        }

        // the state before the pass
        sealed class InversionSnapshot
        {
            public DMesh3 Mesh;
            public MeshConstraints Constraints;
            public ComponentSigns Signs;
            public int[] Parts;        // (PartOfVertex)
        }

        // the signs after the last guarded pass, valid while mesh.Timestamp is unchanged (saves one count per pass)
        ComponentSigns signsCached;
        int signsTimestamp = -1;

        double volumeRatio = 1, volumeFirst;      // the ratio so far, and the volume it is relative to
        ComponentSigns volumeLast;                // the volumes after the last pass: a pass that starts with others follows a change by the caller
        // volumeRatio stands for something: 0 no pass measured yet, 1 yes, -1 the first pass (or one after a change by the caller) started with closed components whose volumes cancel each other
        int volumeMeasured;

        void count_volume(ComponentSigns before, ComponentSigns after)
        {
            // eg two equal parts with opposite orientation: the sum is rounding, so a ratio of it says nothing. (Not asked between two passes: the volume of
            // a thin shell that collapses comes close to zero too, and that is a loss)
            bool cancels = Math.Abs(before.Volume) < 1e-3 * before.AbsVolume;
            if (volumeMeasured == 0) {
                volumeMeasured = cancels ? -1 : 1;
                volumeFirst = before.Volume;
            } else if (volumeMeasured > 0 && ReferenceEquals(before, volumeLast) == false) {
                if (cancels || volumeRatio == 0)
                    volumeMeasured = -1;
                else
                    volumeFirst = before.Volume / volumeRatio;
            }
            volumeLast = after;
            if (volumeMeasured > 0)
                volumeRatio = after.Volume / volumeFirst;
        }

        // the projection passes that a mode makes after its last guarded pass belong to the remesh as well (RemesherPro.SharpEdgeReprojectionRemesh):
        // the volumes before them (null: not measured), those of the last guarded pass if the mesh is still as it left it
        private protected object begin_unguarded_volume()
        {
            if (RejectInvertingPasses == false)
                return null;
            update_component_signs();
            return (signsCached.Counts.a == 0 && signsCached.Counts.b == 0) ? null : signsCached;
        }

        private protected void end_unguarded_volume(object before)
        {
            if (before == null)
                return;
            update_component_signs();
            count_volume((ComponentSigns)before, signsCached);
        }

        void update_component_signs()
        {
            if (signsCached != null && mesh.Timestamp == signsTimestamp)
                return;
            signsCached = compute_component_signs(mesh, null, null, out _);
            signsTimestamp = mesh.Timestamp;
        }

        /// <summary>
        /// status: the volume of the closed components after the passes so far, divided by that before the first one (cavities count negative; #3454). A by-product of
        /// RejectInvertingPasses, so it takes no extra time. Passes that were undone and changes of the mesh by the caller between two passes do not count, a
        /// cancelled pass is not measured. NaN before the first pass (or if CheckedPasses took every pass back), without a closed component that has a volume, if the volumes of the components cancel (opposite orientations), and with RejectInvertingPasses off.
        /// It is one number for the whole mesh: a small part that is lost beside a large one hardly changes it (RemeshLoss and GuardedRemesh compare each part).
        /// </summary>
        public double ClosedVolumeRatio { get { return volumeMeasured > 0 ? volumeRatio : double.NaN; } }

        /// <summary>
        /// status: ClosedVolumeRatio differs from 1 by more than RemeshLoss.MaxVolumeChange (25 %), eg because thin walls were eaten from their rims: keep features and
        /// borders (MeshConstraintUtil.PreserveBoundaryAndFeatures), or use GuardedRemesh.Remesh. False does not say that nothing is lost.
        /// </summary>
        public bool LostVolume { get { return Math.Abs(ClosedVolumeRatio - 1) > gs.RemeshLoss.MaxVolumeChange; } }

        // during a guarded pass: the vertex ids that a collapse removed (by id, up to the MaxVertexID before the pass). The
        // mesh reuses a removed id for a vertex that a later split makes, possibly on another component, so such an id no
        // longer stands for the vertex it was before the pass and does not vote in end_inversion_guard (#1801). Null outside one
        bool[] guardRemovedVertices;

        /// <summary> RejectInvertingPasses: snapshot of the mesh before a pass, or null (off, or no closed component with a volume) </summary>
        protected object begin_inversion_guard()
        {
            guardRemovedVertices = null;
            if (RejectInvertingPasses == false)
                return null;
            update_component_signs();
            if (signsCached.Counts.a == 0 && signsCached.Counts.b == 0)
                return null;
            guardRemovedVertices = new bool[mesh.MaxVertexID];
            return new InversionSnapshot() {
                Mesh = new DMesh3(mesh), Constraints = constraints?.Copy(), Signs = signsCached,
                Parts = (int[])PartOfVertex?.Clone()
            };
        }

        /// <summary> RejectInvertingPasses: restore the snapshot if the pass turned a closed component inside out. Returns true if it did </summary>
        protected bool end_inversion_guard(object guard)
        {
            var snapshot = guard as InversionSnapshot;
            bool[] removed = guardRemovedVertices;
            guardRemovedVertices = null;
            if (snapshot == null)
                return false;
            ComponentSigns signs = compute_component_signs(mesh, snapshot.Signs.VertexSign, removed, out bool componentChanged);
            if (componentChanged == false && signs.Counts.a == snapshot.Signs.Counts.a && signs.Counts.b == snapshot.Signs.Counts.b) {
                count_volume(snapshot.Signs, signs);
                signsCached = signs;
                signsTimestamp = mesh.Timestamp;
                return false;
            }
            count_volume(snapshot.Signs, snapshot.Signs);       // (undone: nothing is lost)
            mesh.Copy(snapshot.Mesh);
            signsCached = snapshot.Signs;
            signsTimestamp = mesh.Timestamp;
            if (constraints != null)
                constraints.CopyFrom(snapshot.Constraints);
            PartOfVertex = snapshot.Parts;
            ModifiedEdgesLastPass = 0;
            InvertingPassesRejected++;
            OnPassRolledBack();
            return true;
        }

        /// <summary> called after RejectInvertingPasses restored the mesh (subclasses reset their state that refers to ids) </summary>
        protected virtual void OnPassRolledBack()
        {
        }

        /// <summary>
        /// The number of closed components (connected through edges, without a boundary edge) of mesh with a positive
        /// (a) and a negative (b) signed volume; a volume within 1e-9 area^1.5 of zero counts as neither.
        /// </summary>
        internal static Index2i ClosedComponentSigns(DMesh3 mesh)
        {
            return compute_component_signs(mesh, null, null, out _).Counts;
        }

        // The signs of the closed components. With before (VertexSign of an earlier state), componentChanged is true
        // if a closed component has another sign than most of its vertices had before (by id): catches two components that
        // change sign in opposite directions in the same pass, which leaves the counts unchanged. The ids in removed (true:
        // removed since that state, so possibly reused by a new vertex elsewhere) do not vote; without removed a reused id
        // votes with its old sign, which outvoted a coarse component whose new vertices took the ids of a dense one (#1801)
        static ComponentSigns compute_component_signs(DMesh3 mesh, sbyte[] before, bool[] removed, out bool componentChanged)
        {
            // the buffers directly: this runs twice per pass
            DVector<int> edges = mesh.EdgesBuffer, tris = mesh.TrianglesBuffer;
            DVector<double> verts = mesh.VerticesBuffer;
            RefCountVector edgesRef = mesh.EdgesRefCounts, trisRef = mesh.TrianglesRefCounts;
            int NT = mesh.MaxTriangleID, NE = mesh.MaxEdgeID;
            int[] parent = new int[NT];
            for (int t = 0; t < NT; ++t)
                parent[t] = t;
            int find(int t) {
                while (parent[t] != t) {
                    parent[t] = parent[parent[t]];
                    t = parent[t];
                }
                return t;
            }
            var open = new List<int>();
            for (int eid = 0; eid < NE; ++eid) {
                if (edgesRef.isValidUnsafe(eid) == false)
                    continue;
                int ta = edges[4 * eid + 2], tb = edges[4 * eid + 3];
                if (tb == DMesh3.InvalidID) {
                    open.Add(ta);
                } else {
                    int ra = find(ta), rb = find(tb);
                    if (ra != rb)
                        parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
                }
            }
            bool[] isOpen = new bool[NT];
            foreach (int t in open)
                isOpen[find(t)] = true;

            // relative to a vertex of the component (the lowest triangle's first one), so a translation of the
            // mesh changes the volume only by rounding
            int[] origin = new int[NT];
            double[] volume = new double[NT], area = new double[NT];
            long[] votes = (before != null) ? new long[NT] : null;
            for (int t = 0; t < NT; ++t)
                origin[t] = -1;
            for (int t = 0; t < NT; ++t) {
                if (trisRef.isValidUnsafe(t) == false)
                    continue;
                int r = find(t);
                if (isOpen[r])
                    continue;
                int va = tris[3 * t], vb = tris[3 * t + 1], vc = tris[3 * t + 2];
                if (origin[r] < 0)
                    origin[r] = va;
                int o = 3 * origin[r];
                double ox = verts[o], oy = verts[o + 1], oz = verts[o + 2];
                Vector3d a = new Vector3d(verts[3 * va] - ox, verts[3 * va + 1] - oy, verts[3 * va + 2] - oz);
                Vector3d b = new Vector3d(verts[3 * vb] - ox, verts[3 * vb + 1] - oy, verts[3 * vb + 2] - oz);
                Vector3d c = new Vector3d(verts[3 * vc] - ox, verts[3 * vc + 1] - oy, verts[3 * vc + 2] - oz);
                volume[r] += a.Dot(b.Cross(c));
                area[r] += (b - a).Cross(c - a).Length;
                if (votes != null) {
                    if (va < before.Length && (removed == null || va >= removed.Length || removed[va] == false)) votes[r] += before[va];
                    if (vb < before.Length && (removed == null || vb >= removed.Length || removed[vb] == false)) votes[r] += before[vb];
                    if (vc < before.Length && (removed == null || vc >= removed.Length || removed[vc] == false)) votes[r] += before[vc];
                }
            }
            int nPositive = 0, nNegative = 0;
            double total = 0, totalAbs = 0;
            sbyte[] sign = new sbyte[NT];
            componentChanged = false;
            for (int r = 0; r < NT; ++r) {
                if (origin[r] < 0)
                    continue;
                double V = volume[r] / 6, A = area[r] / 2, tol = 1e-9 * A * Math.Sqrt(A);
                total += V;
                totalAbs += Math.Abs(V);
                if (V > tol) { nPositive++; sign[r] = 1; }
                else if (V < -tol) { nNegative++; sign[r] = -1; }
                if (votes != null && votes[r] != 0 && Math.Sign(votes[r]) != sign[r])
                    componentChanged = true;
            }
            var result = new ComponentSigns() { Counts = new Index2i(nPositive, nNegative), Volume = total, AbsVolume = totalAbs, VertexSign = new sbyte[mesh.MaxVertexID] };
            for (int t = 0; t < NT; ++t) {
                if (trisRef.isValidUnsafe(t) == false)
                    continue;
                int r = find(t);
                if (isOpen[r])
                    continue;
                result.VertexSign[tris[3 * t]] = result.VertexSign[tris[3 * t + 1]] = result.VertexSign[tris[3 * t + 2]] = sign[r];
            }
            return result;
        }


        // subclasses can override these to implement custom behavior...
    }
}
