using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{


    /// <summary>
    /// Hash Grid for 2D segments. You provide the 'segment' type. If you have an indexable
    /// set of segments this can just be int, or can be more complex segment data structure
    /// (but be careful w/ structs...)
    /// 
    /// Segments are stored in the grid cell that contains the segment center. We keep track
    /// of the extent of the *longest* segment that has been added. The search radius for
    /// distance queries is expanded by this extent. 
    /// 
    /// So, distance queries **ARE NOT EFFICIENT** if you even one very long segment.
    /// [TODO] make a multi-level hash
    /// 
    /// Does not actually store 2D segments. So, to remove a segment
    /// you must also know it's 2D center, so we can look up the cell coordinates.
    /// Hence, to 'update' a segment, you need to know both it's old and new 2D centers.
    /// </summary>
    public class SegmentHashGrid2d<T>
    {
        Dictionary<Vector2i, List<T>> Hash;
        ScaleGridIndexer2 Indexer;
        double MaxExtent;
        T invalidValue;

        SpinLock spinlock;

        /// <summary>
        /// "invalid" value will be returned by queries if no valid result is found (eg bounded-distance query)
        /// </summary>
        public SegmentHashGrid2d(double cellSize, T invalidValue)
        {
            Hash = new Dictionary<Vector2i, List<T>>();
            Indexer = new ScaleGridIndexer2() { CellSize = cellSize };
            MaxExtent = 0;
            spinlock = new SpinLock();
            this.invalidValue = invalidValue;
        }


        /// <summary>
        /// Insert segment at position. This function is thread-safe, uses a SpinLock internally
        /// </summary>
        public void InsertSegment(T value, Vector2d center, double extent)
        {
            Vector2i idx = Indexer.ToGrid(center);
            bool lockTaken = false;
            try {
                spinlock.Enter(ref lockTaken);
                if (extent > MaxExtent)
                    MaxExtent = extent;
                HashGridCells.Insert(Hash, idx, value);
            } finally {
                if (lockTaken)
                    spinlock.Exit();
            }
        }

        /// <summary>
        /// Insert segment without locking / thread-safety
        /// </summary>
        public void InsertSegmentUnsafe(T value, Vector2d center, double extent)
        {
            Vector2i idx = Indexer.ToGrid(center);
            if (extent > MaxExtent)
                MaxExtent = extent;
            HashGridCells.Insert(Hash, idx, value);
        }


        /// <summary>
        /// Remove segment. This function is thread-safe, uses a SpinLock internally
        /// </summary>
        public bool RemoveSegment(T value, Vector2d center)
        {
            Vector2i idx = Indexer.ToGrid(center);
            bool lockTaken = false;
            try {
                spinlock.Enter(ref lockTaken);
                return HashGridCells.Remove(Hash, idx, value);
            } finally {
                if (lockTaken)
                    spinlock.Exit();
            }
        }

        /// <summary>
        /// Remove segment without locking / thread-safety
        /// </summary>
        public bool RemoveSegmentUnsafe(T value, Vector2d center)
        {
            Vector2i idx = Indexer.ToGrid(center);
            return HashGridCells.Remove(Hash, idx, value);
        }


        /// <summary>
        /// Move segment from old to new position. This function is thread-safe, uses a SpinLock internally
        /// </summary>
        public void UpdateSegment(T value, Vector2d old_center, Vector2d new_center, double new_extent)
        {
            bool lockTaken = false;
            try {
                spinlock.Enter(ref lockTaken);
                UpdateSegmentUnsafe(value, old_center, new_center, new_extent);
            } finally {
                if (lockTaken)
                    spinlock.Exit();
            }
        }


        /// <summary>
        /// Move segment from old to new position without locking / thread-safety
        /// </summary>
        public void UpdateSegmentUnsafe(T value, Vector2d old_center, Vector2d new_center, double new_extent)
        {
            if (new_extent > MaxExtent)
                MaxExtent = new_extent;
            Vector2i old_idx = Indexer.ToGrid(old_center);
            Vector2i new_idx = Indexer.ToGrid(new_center);
            if (old_idx == new_idx)
                return;
            bool ok = HashGridCells.Remove(Hash, old_idx, value);
            Util.gDevAssert(ok);
            HashGridCells.Insert(Hash, new_idx, value);
            return;
        }


        /// <summary>
        /// Find nearest segment in grid, within radius, without locking / thread-safety
        /// You must provided distF which returns distance between query_pt and the segment argument
        /// You can ignore specific segments via ignoreF lambda - return true to ignore 
        /// Return value is pair (nearest_index,min_dist) or (invalidValue,double.MaxValue)
        /// </summary>
        public KeyValuePair<T, double> FindNearestInRadius(Vector2d query_pt, double radius, Func<T, double> distF, Func<T, bool> ignoreF = null)
        {
            double search_dist = radius + MaxExtent;
            bool inRange = HashGridCells.Range(query_pt - search_dist * Vector2d.One, query_pt + search_dist * Vector2d.One, Indexer.CellSize, out Vector2i min_idx, out Vector2i max_idx);
            return HashGridCells.FindNearest(Hash, inRange, min_idx, max_idx, radius, distF, ignoreF, invalidValue);
        }





        /// <summary>
        /// Variant of FindNearestInRadius that works with squared-distances.
        /// Return value is pair (nearest_index,min_dist) or (invalidValue,double.MaxValue)
        /// </summary>
        public KeyValuePair<T, double> FindNearestInSquaredRadius(Vector2d query_pt, double radiusSqr, Func<T, double> distSqrF, Func<T, bool> ignoreF = null)
        {
            double search_dist = Math.Sqrt(radiusSqr) + MaxExtent;
            bool inRange = HashGridCells.Range(query_pt - search_dist * Vector2d.One, query_pt + search_dist * Vector2d.One, Indexer.CellSize, out Vector2i min_idx, out Vector2i max_idx);
            return HashGridCells.FindNearest(Hash, inRange, min_idx, max_idx, radiusSqr, distSqrF, ignoreF, invalidValue);
        }
    }
}
