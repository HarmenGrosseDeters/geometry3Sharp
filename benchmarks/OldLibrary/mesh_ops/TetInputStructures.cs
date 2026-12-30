using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The search structures of one input mesh, built when first asked for and kept while the mesh stays the same: MeshTetrahedralization.Compute() wraps, meshes and measures the same
    /// input up to three times. They depend on the mesh alone, so the results are those of new ones. One thread at a time.
    /// </summary>
    internal sealed class TetInputStructures
    {
        DMesh3 mesh; int stamp; DMeshAABBTree3 tree; AlphaWrapOracle oracle;
        bool solidKnown; DMesh3 solid; string noSolid;
        DMesh3[] sides;
        TetMesh3 distancesTo; List<(double distance, int v)> distances;
        internal bool Keep = true;                  // (tests: false = new structures each time)
        internal int Built;                         // (tests: trees, oracles and lists of distances)

        void use(DMesh3 m)
        {
            if (Keep && ReferenceEquals(m, mesh) && m.Timestamp == stamp) return;
            mesh = m; stamp = m.Timestamp; tree = null; oracle = null; distancesTo = null; distances = null; solidKnown = false; solid = null; noSolid = null; sides = null;
        }

        /// <summary> the box tree of m (with its winding number table, once that was asked for) </summary>
        public DMeshAABBTree3 Tree(DMesh3 m) 
        {
            use(m);
            if (tree == null) { tree = new DMeshAABBTree3(m, autoBuild: true); ++Built; }
            return tree;
        }

        /// <summary> the oracle of the alpha wrap for m; make is called for a new mesh </summary>
        public AlphaWrapOracle Oracle(DMesh3 m, Func<AlphaWrapOracle> make) 
        {
            use(m);
            if (oracle == null) { oracle = make(); ++Built; }
            return oracle;
        }

        /// <summary> the distance of every used vertex of m to the surface of result, in the order of the vertices; null: a vertex without a nearest triangle </summary>
        public List<(double distance, int v)> Distances(DMesh3 m, TetMesh3 result, DMesh3 boundary)
        {
            use(m);
            if (!ReferenceEquals(result, distancesTo)) { distances = TetMeshFidelity.VertexDistances(m, boundary); distancesTo = result; ++Built; }
            return distances;
        }

        /// <summary> the solid of m (TetMeshFidelity.SolidOf), null with the reason if there is none; false: cancelled </summary>
        public bool Solid(DMesh3 m, Func<bool> cancel, out DMesh3 result, out string why)
        {
            use(m);
            if (!solidKnown) {
                if (!TetMeshFidelity.SolidOf(m, cancel, out solid, out noSolid)) { result = null; why = null; return false; }
                solidKnown = true; ++Built;
            }
            result = solid; why = noSolid; return true;
        }
        /// <summary> the solid of m, found elsewhere (SolidOf) </summary>
        public void TakeSolid(DMesh3 m, DMesh3 found, string why) { use(m); solid = found; noSolid = why; solidKnown = true; ++Built; }

        /// <summary> where the winding number of m is positive and where it is negative (TetMeshFidelity.SidesOf); null: cancelled </summary>
        public DMesh3[] Sides(DMesh3 m, Func<bool> cancel) { use(m); if (sides == null && (sides = TetMeshFidelity.SidesOf(m, cancel)) != null) ++Built; return sides; }
        /// <summary> those, found elsewhere </summary>
        public void TakeSides(DMesh3 m, DMesh3[] found) { use(m); sides = found; ++Built; }
    }
}
