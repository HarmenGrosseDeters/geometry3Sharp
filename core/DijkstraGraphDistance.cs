using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Diagnostics;

namespace g3
{
    /// <summary>
    /// Compute Dijkstra shortest-path algorithm on a graph. 
    /// Computation is index-based, but can use sparse data
    /// structures if the index space will be sparse.
    /// 
    /// Construction is somewhat complicated, but see shortcut static
    /// methods at end of file for common construction cases:
    ///   - MeshVertices(mesh) - compute on vertices of mesh
    ///   - MeshVertices(mesh) - compute on vertices of mesh
    /// 
    /// </summary>
    public class DijkstraGraphDistance
    {
        public const float InvalidValue = float.MaxValue;

        /// <summary>
        /// if you enable this, then you can call GetOrder()
        /// </summary>
        public bool TrackOrder = false;


        class GraphNode : DynamicPriorityQueueNode, IEquatable<GraphNode>
        {
            public int id;
            public GraphNode parent;
            public bool frozen;

            public bool Equals(GraphNode other)
            {
                return id == other.id;
            }
        }

        DynamicPriorityQueue<GraphNode> SparseQueue;
        SparseObjectList<GraphNode> SparseNodes;
        MemoryPool<GraphNode> SparseNodePool;


        struct GraphNodeStruct : IEquatable<GraphNodeStruct>
        {
            public int id;
            public int parent;
            public bool frozen;
            public float distance;

            public GraphNodeStruct(int id, int parent, float distance)
            {
                this.id = id; this.parent = parent; this.distance = distance; frozen = false;
            }

            public bool Equals(GraphNodeStruct other)
            {
                return id == other.id;
            }
            public static readonly GraphNodeStruct Zero = new GraphNodeStruct() { id = -1, parent = -1, distance = InvalidValue, frozen = false };
        }


        IndexPriorityQueue DenseQueue;
        GraphNodeStruct[] DenseNodes;

        Func<int,bool> NodeFilterF;
        Func<int, int, float> NodeDistanceF;
        Func<int, IEnumerable<int>> NeighboursF;

        // maybe should be sparse array?
        List<int> Seeds;
        Dictionary<int,float> SeedDistances;     // the seed distance of each id in Seeds, to start over
        float max_value;

        int max_id;
        float max_frozen = float.MinValue;     // largest distance of a computed (frozen) node
        // a seed added after a run is nearer than a computed node: the next run starts over
        bool restart_pending;

        List<int> order;

        // Terminating node frozen by ComputeToNode whose neighbours have not yet been relaxed.
        // Relaxing lazily at the start of the next Compute* keeps ComputeToNode's callback log
        // identical to upstream while allowing resumption (R66).
        GraphNode pending_relax_sparse;
        int pending_relax_dense = -1;

        /// <summary>
        /// Constructor configures the graph as well. Graph is not specified
        /// explicitly, is provided via functions, for maximum flexibility.
        /// 
        /// nMaxID: one more than the largest ID that will be added (IDs are 0 to nMaxID-1), eg mesh.MaxVertexID
        /// bSparse: is ID space large but sparse? this will save memory
        /// nodeFilterF: restrict to a subset of nodes (eg if you want to filter neighbours but not change neighboursF
        /// nodeDistanceF: must return (symmetric) distance between two nodes a and b
        /// neighboursF: return enumeration of neighbours of a
        /// seeds: although Vector2d, are actually pairs (id, seedvalue)   (or use AddSeed later)
        /// </summary>
        public DijkstraGraphDistance(int nMaxID, bool bSparse,
            Func<int,bool> nodeFilterF,
            Func<int, int, float> nodeDistanceF,
            Func<int, IEnumerable<int>> neighboursF,
            IEnumerable<Vector2d> seeds = null                // these are pairs (index, seedval)
            )
        {
            NodeFilterF = nodeFilterF;
            NodeDistanceF = nodeDistanceF;
            NeighboursF = neighboursF;
            max_id = nMaxID;

            if (bSparse) {
                SparseQueue = new DynamicPriorityQueue<GraphNode>();
                SparseNodes = new SparseObjectList<GraphNode>(nMaxID, 0);
                SparseNodePool = new MemoryPool<GraphNode>();
            } else {
                DenseQueue = new IndexPriorityQueue(nMaxID);
                DenseNodes = new GraphNodeStruct[nMaxID];
            }

            Seeds = new List<int>();
            SeedDistances = new Dictionary<int,float>();
            max_value = float.MinValue;
            if (seeds != null) {
                foreach (var v in seeds)
                    AddSeed(MathUtil.ToIntSaturating(v.x), (float)v.y);
            }
        }


        /// <summary>
        /// shortcut to construct graph for mesh vertices
        /// </summary>
        public static DijkstraGraphDistance MeshVertices(DMesh3 mesh, bool bSparse = false)
        {
            return (bSparse) ?
                new DijkstraGraphDistance( mesh.MaxVertexID, true,
                (id) => { return mesh.IsVertex(id); },
                (a, b) => { return (float)mesh.GetVertex(a).Distance(mesh.GetVertex(b)); },
                mesh.VtxVerticesItr, null) 
            :  new DijkstraGraphDistance( mesh.MaxVertexID, false,
                (id) => { return true; },
                (a, b) => { return (float)mesh.GetVertex(a).Distance(mesh.GetVertex(b)); },
                mesh.VtxVerticesItr, null);
        }



		/// <summary>
		/// shortcut to construct graph for mesh triangles
		/// </summary>
		public static DijkstraGraphDistance MeshTriangles(DMesh3 mesh, bool bSparse = false)
		{
			Func<int, int, float> tri_dist_f = (a, b) => {
				return (float)mesh.GetTriCentroid(a).Distance(mesh.GetTriCentroid(b));
			};

			return (bSparse) ?
				new DijkstraGraphDistance(mesh.MaxTriangleID, true,
				(id) => { return mesh.IsTriangle(id); }, tri_dist_f,
				mesh.TriTrianglesItr, null)
			: new DijkstraGraphDistance(mesh.MaxTriangleID, false,
				(id) => { return true; }, tri_dist_f,
				mesh.TriTrianglesItr, null);
		}



        /// <summary>
        /// reset internal data structures/etc
        /// </summary>
        public void Reset()
        {
            clear_search();
            Seeds = new List<int>();
            SeedDistances = new Dictionary<int,float>();
        }


        // remove all nodes and results; the seeds are kept
        void clear_search()
        {
            if ( SparseNodes != null ) {
                SparseQueue.Clear();
                SparseNodes.Clear();
                SparseNodePool.ReturnAll();

            } else {
                DenseQueue.Clear(false);
                Array.Clear(DenseNodes, 0, DenseNodes.Length);
            }

            order = null;
            max_value = float.MinValue;
            max_frozen = float.MinValue;
            restart_pending = false;
            pending_relax_sparse = null;
            pending_relax_dense = -1;
        }


        /// <summary>
        /// Add seed point as id/distance pair.
        /// If <paramref name="id"/> is already queued as a seed, keeps the smaller distance without adding a duplicate
        /// seed entry. In sparse mode, re-seeding a frozen node at a distance greater than or equal to its frozen
        /// distance is a no-op; a smaller distance throws <see cref="ArgumentException"/>. In dense mode, any frozen
        /// node throws <see cref="ArgumentException"/>. In both modes, a node already queued as a neighbour throws
        /// <see cref="ArgumentException"/>.
        ///
        /// A seed can be added after a run that stopped early. If it is nearer than a node that was already computed,
        /// the next Compute call computes all distances again from all seeds (until then the results of the run
        /// before can still be read).
        /// </summary>
        public void AddSeed(int id, float seed_dist)
        {
            // after a run to the end, a new seed that the filter accepts is not joined to any computed node (the
            // neighbours of a computed node are computed or queued), so it cannot change a computed distance
            bool stopped_early = pending_relax_sparse != null || pending_relax_dense != -1
                || (SparseNodes != null ? SparseQueue.Count : DenseQueue.Count) > 0;
            if (SparseNodes != null) {
                GraphNode g = SparseNodes[id];
                if (g != null) {
                    if (g.frozen) {
                        if (seed_dist < g.priority)
                            throw new ArgumentException("DijkstraGraphDistance.AddSeed: node is already frozen", nameof(id));
                        return;
                    }
                    if (SparseQueue.Count > 0 && SparseQueue.Contains(g)) {
                        if (g.parent != null)
                            throw new ArgumentException("DijkstraGraphDistance.AddSeed: node is already queued as a neighbour", nameof(id));
                        if (seed_dist < g.priority) {
                            SparseQueue.Update(g, seed_dist);
                            lower_seed(id, seed_dist);
                        }
                        return;
                    }
                }
            } else {
                GraphNodeStruct g = DenseNodes[id];
                if (g.frozen)
                    throw new ArgumentException("DijkstraGraphDistance.AddSeed: node is already frozen", nameof(id));
                if (DenseQueue.Contains(id)) {
                    if (g.parent != -1)
                        throw new ArgumentException("DijkstraGraphDistance.AddSeed: node is already queued as a neighbour", nameof(id));
                    if (seed_dist < g.distance) {
                        g.distance = seed_dist;
                        DenseNodes[id] = g;
                        DenseQueue.Update(id, seed_dist);
                        lower_seed(id, seed_dist);
                    }
                    return;
                }
            }
            enqueue_seed(id, seed_dist);
            Seeds.Add(id);
            SeedDistances[id] = seed_dist;
            if (seed_dist < max_frozen && (stopped_early || NodeFilterF(id) == false))
                restart_pending = true;
        }
        void lower_seed(int id, float seed_dist)
        {
            SeedDistances[id] = seed_dist;
            if (seed_dist < max_frozen)
                restart_pending = true;
        }
        void enqueue_seed(int id, float seed_dist)
        {
            if (SparseNodes != null)
                SparseQueue.Enqueue(get_node(id), seed_dist);
            else
                enqueue_node_dense(id, seed_dist, -1);
        }
        public bool IsSeed(int id)
        {
            return Seeds.Contains(id);
        }


        // start of every Compute call
        void begin_run()
        {
            if (restart_pending) {
                clear_search();
                foreach (int id in Seeds)
                    enqueue_seed(id, SeedDistances[id]);
            }
            if (TrackOrder == true)
                order = new List<int>();
        }


        void flush_pending_relax()
        {
            if (pending_relax_sparse != null) {
                GraphNode g = pending_relax_sparse;
                pending_relax_sparse = null;
                update_neighbours_sparse(g);
            } else if (pending_relax_dense != -1) {
                int id = pending_relax_dense;
                pending_relax_dense = -1;
                update_neighbours_dense(id);
            }
        }


        /// <summary>
        /// Compute distances from seeds to all other ids.
        /// </summary>
        public void Compute()
        {
            begin_run();
            flush_pending_relax();

            if (SparseNodes != null)
                Compute_Sparse();
            else
                Compute_Dense();
        }
        protected void Compute_Sparse()
        {
            while (SparseQueue.Count > 0) {
                GraphNode g = SparseQueue.Dequeue();
                max_value = Math.Max(g.priority, max_value);
                freeze_sparse(g);
                update_neighbours_sparse(g);
            }
        }
        protected void Compute_Dense()
        {
            while (DenseQueue.Count > 0) {
                float idx_priority = DenseQueue.FirstPriority;
                max_value = Math.Max(idx_priority, max_value);
                int idx = DenseQueue.Dequeue();
                freeze_dense(idx, idx_priority);
                update_neighbours_dense(idx);
            }
        }


        /// <summary>
        /// Compute distances that are less/equal to fMaxDistance from the seeds
        /// Terminates early, so Queue may not be empty
        /// </summary>
        public void ComputeToMaxDistance(float fMaxDistance)
        {
            begin_run();
            flush_pending_relax();

            if (SparseNodes != null)
                ComputeToMaxDistance_Sparse(fMaxDistance);
            else
                ComputeToMaxDistance_Dense(fMaxDistance);
        }
        protected void ComputeToMaxDistance_Sparse(float fMaxDistance)
        {
            while (SparseQueue.Count > 0) {
                // look at the first node before taking it: a node beyond the limit stays queued, so a later
                // call with a larger limit continues (as the dense version)
                float first_priority = SparseQueue.FirstPriority;
                max_value = Math.Max(first_priority, max_value);
                if (first_priority > fMaxDistance)
                    return;
                GraphNode g = SparseQueue.Dequeue();
                freeze_sparse(g);
                update_neighbours_sparse(g);
            }
        }
        protected void ComputeToMaxDistance_Dense(float fMaxDistance)
        {
            while (DenseQueue.Count > 0) {
                float idx_priority = DenseQueue.FirstPriority;
                max_value = Math.Max(idx_priority, max_value);
                if (idx_priority > fMaxDistance)
                    return;
                int idx = DenseQueue.Dequeue();
                freeze_dense(idx, idx_priority);
                update_neighbours_dense(idx);
            }
        }




        /// <summary>
        /// Compute distances until node_id is frozen, or (optional) max distance is reached
        /// Terminates early, so Queue may not be empty
        /// [TODO] can reimplement this w/ internal call to ComputeToNode(func) ?
        /// </summary>
        public void ComputeToNode(int node_id, float fMaxDistance = InvalidValue)
        {
            begin_run();
            if (is_frozen(node_id))
                return;
            flush_pending_relax();

            if (SparseNodes != null)
                ComputeToNode_Sparse(node_id, fMaxDistance);
            else
                ComputeToNode_Dense(node_id, fMaxDistance);
        }
        protected void ComputeToNode_Sparse(int node_id, float fMaxDistance)
        {
            while (SparseQueue.Count > 0) {
                // look at the first node before taking it: a node beyond the limit stays queued, so a later
                // call with a larger limit continues (as the dense version)
                float first_priority = SparseQueue.FirstPriority;
                max_value = Math.Max(first_priority, max_value);
                if (first_priority > fMaxDistance)
                    return;
                GraphNode g = SparseQueue.Dequeue();
                freeze_sparse(g);
                if (g.id == node_id) {
                    pending_relax_sparse = g;
                    return;
                }
                update_neighbours_sparse(g);
            }
        }
        protected void ComputeToNode_Dense(int node_id, float fMaxDistance)
        {
            while (DenseQueue.Count > 0) {
                float idx_priority = DenseQueue.FirstPriority;
                max_value = Math.Max(idx_priority, max_value);
                if (idx_priority > fMaxDistance)
                    return;
                int idx = DenseQueue.Dequeue();
                freeze_dense(idx, idx_priority);
                if (idx == node_id) {
                    pending_relax_dense = idx;
                    return;
                }
                update_neighbours_dense(idx);
            }
        }







        /// <summary>
        /// Compute distances until node_id is frozen, or (optional) max distance is reached
        /// Terminates early, so Queue may not be empty
        /// </summary>
        public int ComputeToNode(Func<int, bool> terminatingNodeF, float fMaxDistance = InvalidValue)
        {
            begin_run();
            flush_pending_relax();

            if (SparseNodes != null)
                return ComputeToNode_Sparse(terminatingNodeF, fMaxDistance);
            else
                return ComputeToNode_Dense(terminatingNodeF, fMaxDistance);
        }
        protected int ComputeToNode_Sparse(Func<int, bool> terminatingNodeF, float fMaxDistance)
        {
            while (SparseQueue.Count > 0) {
                float first_priority = SparseQueue.FirstPriority;
                max_value = Math.Max(first_priority, max_value);
                if (first_priority > fMaxDistance)
                    return -1;
                GraphNode g = SparseQueue.Dequeue();
                freeze_sparse(g);
                if (terminatingNodeF(g.id)) {
                    pending_relax_sparse = g;
                    return g.id;
                }
                update_neighbours_sparse(g);
            }
            return -1;
        }
        protected int ComputeToNode_Dense(Func<int, bool> terminatingNodeF, float fMaxDistance)
        {
            while (DenseQueue.Count > 0) {
                float idx_priority = DenseQueue.FirstPriority;
                max_value = Math.Max(idx_priority, max_value);
                if (idx_priority > fMaxDistance)
                    return -1;
                int idx = DenseQueue.Dequeue();
                freeze_dense(idx, idx_priority);
                if (terminatingNodeF(idx)) {
                    pending_relax_dense = idx;
                    return idx;
                }
                update_neighbours_dense(idx);
            }
            return -1;
        }







        /// <summary>
        /// The largest distance the search has looked at: after a run to the end the largest computed distance,
        /// after a run stopped by fMaxDistance the distance of the first node beyond the limit.
        /// float.MinValue before the first run and after Reset().
        /// </summary>
        public float MaxDistance {
            get { return max_value; }
        }


        /// <summary>
        /// Get the computed distance at node id. returns InvalidValue if node was not computed.
        /// </summary>
        public float GetDistance(int id)
        {
            if (SparseNodes != null) {
                GraphNode g = SparseNodes[id];
                if (g == null || g.frozen == false)
                    return InvalidValue;
                return g.priority;
            } else {
                GraphNodeStruct g = DenseNodes[id];
                return (g.frozen) ? g.distance : InvalidValue;
            }
        }



        /// <summary>
        /// Get (internal) list of frozen nodes in increasing distance-order.
        /// Requries that TrackOrder=true before Compute call.
        /// </summary>
        public List<int> GetOrder()
        {
            if (TrackOrder == false)
                throw new InvalidOperationException("DijkstraGraphDistance.GetOrder: Must set TrackOrder = true");
            return order;
        }



        /// <summary>
        /// Walk from node fromv back to the (graph-)nearest seed point.
        /// </summary>
        public bool GetPathToSeed(int fromv, List<int> path)
        {
            if ( SparseNodes != null ) {
                GraphNode g = SparseNodes[fromv];     // not get_node(): asking must not create the node
                if (g == null || g.frozen == false)
                    return false;
                path.Add(fromv);
                while (g.parent != null) {
                    path.Add(g.parent.id);
                    g = g.parent;
                }
                return true;
            } else {
                GraphNodeStruct g = DenseNodes[fromv];
                if (g.frozen == false)
                    return false;
                path.Add(fromv);
                while ( g.parent != -1 ) {
                    path.Add(g.parent);
                    g = DenseNodes[g.parent];
                }
                return true;
            }
        }




        /*
         * Internals below here
         */



        bool is_frozen(int id)
        {
            if (id < 0 || id >= max_id)
                return false;
            if (SparseNodes == null)
                return DenseNodes[id].frozen;
            GraphNode g = SparseNodes[id];
            return g != null && g.frozen;
        }


        void freeze_sparse(GraphNode g)
        {
            g.frozen = true;
            max_frozen = Math.Max(max_frozen, g.priority);
            if (TrackOrder)
                order.Add(g.id);
        }


        void freeze_dense(int id, float distance)
        {
            GraphNodeStruct g = DenseNodes[id];
            g.frozen = true;
            g.distance = distance;
            DenseNodes[id] = g;
            max_frozen = Math.Max(max_frozen, distance);
            if (TrackOrder)
                order.Add(id);
        }


        GraphNode get_node(int id)
        {
            GraphNode g = SparseNodes[id];
            if (g == null) {
                //g = new GraphNode() { id = id, parent = null, frozen = false };
                g = SparseNodePool.Allocate();
                g.id = id; g.parent = null; g.frozen = false;
                SparseNodes[id] = g;
            }
            return g;
        }



        void update_neighbours_sparse(GraphNode parent)
        {
            float cur_dist = parent.priority;
            foreach (int nbr_id in NeighboursF(parent.id)) {
                if (NodeFilterF(nbr_id) == false)
                    continue;

                GraphNode nbr = get_node(nbr_id);
                if (nbr.frozen)
                    continue;

                float nbr_dist = NodeDistanceF(parent.id, nbr_id) + cur_dist;
                if (nbr_dist == InvalidValue)
                    continue;

                if (SparseQueue.Contains(nbr)) {
                    if (nbr_dist < nbr.priority) {
                        nbr.parent = parent;
                        SparseQueue.Update(nbr, nbr_dist);
                    }
                } else {
                    nbr.parent = parent;
                    SparseQueue.Enqueue(nbr, nbr_dist);
                }
            }
        }




        void enqueue_node_dense(int id, float dist, int parent_id)
        {
            GraphNodeStruct g = new GraphNodeStruct(id, parent_id, dist);
            DenseNodes[id] = g;
            DenseQueue.Insert(id, dist);
        }

        void update_neighbours_dense(int parent_id)
        {
            GraphNodeStruct g = DenseNodes[parent_id];
            float cur_dist = g.distance;
            foreach (int nbr_id in NeighboursF(parent_id)) {
                if (NodeFilterF(nbr_id) == false)
                    continue;

                GraphNodeStruct nbr = DenseNodes[nbr_id];
                if (nbr.frozen)
                    continue;

                float nbr_dist = NodeDistanceF(parent_id, nbr_id) + cur_dist;
                if (nbr_dist == InvalidValue)
                    continue;

                if (DenseQueue.Contains(nbr_id)) {
                    if (nbr_dist < nbr.distance) {
                        nbr.parent = parent_id;
                        nbr.distance = nbr_dist;
                        DenseQueue.Update(nbr_id, nbr_dist);
                        DenseNodes[nbr_id] = nbr;
                    }
                } else {
                    enqueue_node_dense(nbr_id, nbr_dist, parent_id);
                }
            }
        }



    }
}
