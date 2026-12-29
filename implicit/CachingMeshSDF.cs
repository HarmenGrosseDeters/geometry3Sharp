// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;



namespace g3
{

    /// <summary>
    /// [RMS] this is variant of MeshSignedDistanceGrid that does lazy evaluation of actual distances,
    /// using mesh spatial data structure. This is much faster if we are doing continuation-method
    /// marching cubes as only values on surface will be computed!
    /// 
    /// 
    /// 
    /// Compute discretely-sampled (ie gridded) signed distance field for a mesh
    /// The basic approach is, first compute exact distances in a narrow band, and then
    /// extend out to rest of grid using fast "sweeping" (ie like a distance transform).
    /// The resulting unsigned grid is then signed using ray-intersection counting, which
    /// is also computed on the grid, so no BVH is necessary
    /// 
    /// If you set ComputeMode to NarrowBandOnly, result is a narrow-band signed distance field.
    /// This is quite a bit faster as the sweeping is the most computationally-intensive step.
    /// 
    /// Caveats:
    ///  - the "narrow band" is based on triangle bounding boxes, so it is not necessarily
    ///    that "narrow" if you have large triangles on a diagonal to grid axes
    /// 
    /// 
    /// Potential optimizations:
    ///  - Often we have a spatial data structure that would allow faster computation of the
    ///    narrow-band distances (which become quite expensive if we want a wider band!)
    ///    Not clear how to take advantage of this though. Perhaps we could have a binary
    ///    grid that, in first pass, we set bits inside triangle bboxes to 1? Or perhaps
    ///    same as current code, but we use spatial-dist, and so for each ijk we only compute once?
    ///    (then have to test for computed value at each cell of each triangle...)
    ///    
    /// 
    /// This code is based on the C++ implementation found at https://github.com/christopherbatty/SDFGen
    /// Original license was public domain. 
    /// Permission granted by Christopher Batty to include C# port under Boost license.
    /// </summary>
    public class CachingMeshSDF
    {
        public DMesh3 Mesh;
        public DMeshAABBTree3 Spatial;
        public float CellSize;

        // Bounds of grid will be expanded this much in positive and negative directions.
        // Useful for if you want field to extend outwards.
        public Vector3d ExpandBounds = Vector3d.Zero;

        // max distance away from surface that we might need to evaluate
        public float MaxOffsetDistance = 0;

        // Most of this parallelizes very well, makes a huge speed difference
        public bool UseParallel = true;

        // should we try to compute signs? if not, grid remains unsigned
        public bool ComputeSigns = true;

        // What counts as "inside" the mesh. Crossing count does not use triangle
        // orientation, so inverted faces are fine, but overlapping shells or self intersections
        // will be filled using even/odd rules (as seen along X axis...)
        // Parity count is basically mesh winding number, handles overlap shells and
        // self-intersections, but inverted shells are 'subtracted', and inverted faces are a disaster.
        // Both modes handle internal cavities, neither handles open sheets.
        public enum InsideModes
        {
            CrossingCount = 0,
            ParityCount = 1
        }
        public InsideModes InsideMode = InsideModes.ParityCount;

        // Implementation computes the triangle closest to each grid cell, can
        // return this grid if desired (only reason not to is avoid hanging onto memory)
        public bool WantClosestTriGrid = false;

        // grid of per-cell crossing or parity counts
        public bool WantIntersectionsGrid = false;

        /// <summary> if this function returns true, we should abort calculation </summary>
        public Func<bool> CancelF = () => { return false; };


        public bool DebugPrint = false;


        // computed results
        Vector3d grid_origin;
        DenseGrid3f grid;
        DenseGrid3i closest_tri_grid;
        DenseGrid3i intersections_grid;

        public CachingMeshSDF(DMesh3 mesh, double cellSize, DMeshAABBTree3 spatial)
        {
            Mesh = mesh;
            CellSize = (float)cellSize;
            Spatial = spatial;
        }


        float UpperBoundDistance;
        double MaxDistQueryDist;


        public void Initialize()
        {
            if (Mesh.VertexCount == 0)      // the grid is sized from the bounds, which are Empty
                throw new ArgumentException("CachingMeshSDF.Initialize: mesh is empty");
            // the grids of an earlier run (this one may not compute them, or be cancelled)
            closest_tri_grid = null;
            intersections_grid = null;

            // figure out origin & dimensions
            AxisAlignedBox3d bounds = Mesh.CachedBounds;

            float fBufferWidth = (float)Math.Max(4*CellSize, 2*MaxOffsetDistance + 2*CellSize);
            // (the origin and the sample positions are doubles: upstream computed them in float, up to 0.25 off at UTM
            // coordinates; GridOrigin is the origin rounded to float, GridOriginD the exact one)
            Vector3d origin = bounds.Min - (double)fBufferWidth * Vector3d.One - ExpandBounds;
            Vector3i dims = SamplingGridSize.Dimensions(origin, bounds.Max + (double)fBufferWidth * Vector3d.One + ExpandBounds, CellSize);
            if (dims.x < 0)
                throw new ArgumentException("CachingMeshSDF.Initialize: the cell size and the mesh bounds must be finite and give a grid that fits in an array");
            int ni = dims.x, nj = dims.y, nk = dims.z;
            grid_origin = origin;

            UpperBoundDistance = (float)(((double)ni+nj+nk) * CellSize);
            grid = new DenseGrid3f(ni, nj, nk, UpperBoundDistance);

            MaxDistQueryDist = MaxOffsetDistance + (2*CellSize*MathUtil.SqrtTwo);

            // closest triangle id for each grid cell
            if ( WantClosestTriGrid )
                closest_tri_grid = new DenseGrid3i(ni, nj, nk, -1);

            // intersection_count(i,j,k) is # of tri intersections in (i-1,i]x{j}x{k}
            DenseGrid3i intersection_count = new DenseGrid3i(ni, nj, nk, 0);


            if (ComputeSigns == true) {
                compute_intersections(grid_origin, CellSize, ni, nj, nk, intersection_count);
                if (CancelF())
                    return;

                // then figure out signs (inside/outside) from intersection counts
                compute_signs(ni, nj, nk, grid, intersection_count);
                if (CancelF())
                    return;

                if (WantIntersectionsGrid)
                    intersections_grid = intersection_count;
            }
        }


        public float GetValue(Vector3i idx)
        {
            float f = grid[idx];
            if ( f == UpperBoundDistance || f == -UpperBoundDistance ) {
                Vector3d p = cell_center(idx);

                float sign = Math.Sign(f);

                double dsqr;
                int near_tid = Spatial.FindNearestTriangle(p, out dsqr, MaxDistQueryDist);
                //int near_tid = Spatial.FindNearestTriangle(p, out dsqr);
                if ( near_tid == DMesh3.InvalidID ) {
                    // relative nudge, an absolute +0.0001 is lost in float precision for |f| >= 2048
                    f *= 1.0001f;
                } else {
                    f = sign * (float)Math.Sqrt(dsqr);
                }

                grid[idx] = f;
                if (closest_tri_grid != null)
                    closest_tri_grid[idx] = near_tid;
            }
            return f;
        }








        public Vector3i Dimensions {
            get { return new Vector3i(grid.ni, grid.nj, grid.nk); }
        }

        /// <summary>
        /// SDF grid available after calling Compute()
        /// </summary>
        public DenseGrid3f Grid {
            get { return grid; }
        }

        /// <summary>
        /// Origin of the SDF grid, in same coordinates as mesh
        /// </summary>
        public Vector3f GridOrigin {
            get { return (Vector3f)grid_origin; }
        }

        /// <summary>
        /// Origin of the grid (position of sample [0,0,0]) in double precision: sample (i,j,k) is at
        /// GridOriginD + CellSize*(i,j,k). GridOrigin is this rounded to float (up to 0.25 off at UTM coordinates).
        /// </summary>
        public Vector3d GridOriginD {
            get { return grid_origin; }
        }


        public DenseGrid3i ClosestTriGrid {
            get {
                if ( WantClosestTriGrid == false)
                    throw new Exception("Set WantClosestTriGrid=true to return this value");
                return closest_tri_grid;
            }
        }
        public DenseGrid3i IntersectionsGrid {
            get {
                if (WantIntersectionsGrid == false)
                    throw new Exception("Set WantIntersectionsGrid=true to return this value");
                return intersections_grid;
            }
        }


        public float this[int i, int j, int k] {
            get { return grid[i, j, k]; }
        }
        public float this[Vector3i idx] {
            get { return grid[idx.x, idx.y, idx.z]; }
        }

        public Vector3f CellCenter(int i, int j, int k) {
            return (Vector3f)cell_center(new Vector3i(i, j, k));
        }
        Vector3d cell_center(Vector3i ijk)
        {
            return new Vector3d((double)ijk.x * CellSize + grid_origin[0],
                                (double)ijk.y * CellSize + grid_origin[1],
                                (double)ijk.z * CellSize + grid_origin[2]);
        }


        




        // fill the intersection grid w/ number of intersections in each cell
        void compute_intersections(Vector3d origin, float dx, int ni, int nj, int nk, DenseGrid3i intersection_count)
        {
            GridRowCrossings.Count(Mesh, origin, dx, ni, nj, nk, InsideMode == InsideModes.ParityCount, UseParallel, CancelF, intersection_count);
        }





        // iterate through each x-row of grid and set unsigned distances to be negative
        // inside the mesh, based on the intersection_counts
        void compute_signs(int ni, int nj, int nk, DenseGrid3f distances, DenseGrid3i intersection_counts)
        {
            GridRowCrossings.NegateInside(intersection_counts, ni, nj, nk, InsideMode == InsideModes.ParityCount, UseParallel, CancelF, distances);
        }

        



        // calculate twice signed area of triangle (0,0)-(x1,y1)-(x2,y2)
        // return an SOS-determined sign (-1, +1, or 0 only if it's a truly degenerate triangle)
        static public int orientation(double x1, double y1, double x2, double y2, out double twice_signed_area)
        {
            return GridRowCrossings.Orientation(x1, y1, x2, y2, out twice_signed_area);
        }


        // robust test of (x0,y0) in the triangle (x1,y1)-(x2,y2)-(x3,y3)
        // if true is returned, the barycentric coordinates are set in a,b,c.
        static public bool point_in_triangle_2d(double x0, double y0,
                                         double x1, double y1, double x2, double y2, double x3, double y3,
                                         out double a, out double b, out double c)
        {
            return GridRowCrossings.PointInTriangle(x0, y0, x1, y1, x2, y2, x3, y3, out a, out b, out c) != 0;
        }

    }












    /// <summary>
    /// Tri-linear interpolant for a 3D dense grid. Supports grid translation
    /// via GridOrigin, but does not support scaling or rotation. If you need those,
    /// you can wrap this in something that does the xform.
    /// </summary>
	public class CachingMeshSDFImplicit : BoundedImplicitFunction3d
    {
        public CachingMeshSDF SDF;
        public double CellSize;
        public Vector3d GridOrigin;

        // value to return if query point is outside grid (in an SDF
        // outside is usually positive). Need to do math with this value,
        // so don't use double.MaxValue or square will overflow
        public double Outside = Math.Sqrt(Math.Sqrt(double.MaxValue));

        public CachingMeshSDFImplicit(CachingMeshSDF sdf)
        {
            SDF = sdf;
            GridOrigin = sdf.GridOriginD;
            CellSize = sdf.CellSize;
        }

        public AxisAlignedBox3d Bounds()
        {
            if (SDF.Grid.ni <= 0 || SDF.Grid.nj <= 0 || SDF.Grid.nk <= 0)
                return AxisAlignedBox3d.Empty;
            return new AxisAlignedBox3d(
                GridOrigin.x, GridOrigin.y, GridOrigin.z,
                GridOrigin.x + CellSize * (SDF.Grid.ni - 1),
                GridOrigin.y + CellSize * (SDF.Grid.nj - 1),
                GridOrigin.z + CellSize * (SDF.Grid.nk - 1));
        }


        public double Value(ref Vector3d pt)
        {
            if (!TrilinearCell.Find(pt, GridOrigin, CellSize, SDF.Grid.ni, SDF.Grid.nj, SDF.Grid.nk, out TrilinearCell c))
                return Outside;
            get_value_pair(c.x0, c.y0, c.z0, out double fV000, out double fV100);
            get_value_pair(c.x0, c.y0, c.z1, out double fV001, out double fV101);
            get_value_pair(c.x0, c.y1, c.z0, out double fV010, out double fV110);
            get_value_pair(c.x0, c.y1, c.z1, out double fV011, out double fV111);
            return c.Value(fV000, fV100, fV001, fV101, fV010, fV110, fV011, fV111);
        }


        void get_value_pair(int i, int j, int k, out double a, out double b)
        {
            a = SDF.GetValue(new Vector3i(i,j,k));
            b = SDF.GetValue(new Vector3i(Math.Min(i + 1, SDF.Grid.ni - 1), j, k));
        }



        /// <summary> Gradient of the interpolant; zero outside the sampled region, on a max face the derivative of the last cell (as in Value) </summary>
        public Vector3d Gradient(ref Vector3d pt)
        {
            if (!TrilinearCell.Find(pt, GridOrigin, CellSize, SDF.Grid.ni, SDF.Grid.nj, SDF.Grid.nk, out TrilinearCell c))
                return Vector3d.Zero;
            get_value_pair(c.x0, c.y0, c.z0, out double fV000, out double fV100);
            get_value_pair(c.x0, c.y1, c.z0, out double fV010, out double fV110);
            get_value_pair(c.x0, c.y0, c.z1, out double fV001, out double fV101);
            get_value_pair(c.x0, c.y1, c.z1, out double fV011, out double fV111);
            return c.Gradient(fV000, fV100, fV001, fV101, fV010, fV110, fV011, fV111, CellSize);
        }

    }



}
