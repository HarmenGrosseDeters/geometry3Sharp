// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
	public class PointSetHashtable
	{
		IPointSet Points;
		DSparseGrid3<PointList> Grid;
		ShiftGridIndexer3 indexF;

		Vector3d Origin;
		double CellSize;
		bool single_cell;

		public PointSetHashtable(IPointSet points)
		{
			this.Points = points;
		}


		public void Build(int maxAxisSubdivs = 64) {
			AxisAlignedBox3d bounds = BoundsUtil.Bounds(Points);
			double cellsize = bounds.MaxDim / (double)maxAxisSubdivs;
			Build(cellsize, bounds.Min);
		}

		public void Build(double cellSize, Vector3d origin) {
			Origin = origin;
			CellSize = cellSize;
			single_cell = (cellSize == 0);
			indexF = new ShiftGridIndexer3(Origin, CellSize);

			Grid = new DSparseGrid3<PointList>(new PointList());

			if (single_cell) {
				PointList cell = null;
				foreach (int vid in Points.VertexIndices()) {
					if (cell == null)
						cell = Grid.Get(Vector3i.Zero);
					cell.Add(vid);
				}
				return;
			}

			foreach ( int vid in Points.VertexIndices() ) {
				Vector3d v = Points.GetVertex(vid);
				Vector3i idx = indexF.ToGrid(v);
                PointList cell = Grid.Get(idx);
				cell.Add(vid);
			}
		}



		// Cells of the size asked for, or finer ones when many points share few cells (one detailed part in a large scene):
		// a query visits every point of its cell. Cells stay several times wider than the ball, so that a query rarely needs
		// neighbours. Only crowded sets are refined: elsewhere the cells, and with them the order of the points found, stay
		// as asked. The steps are powers of two, so that a scaled copy gets the same cells.
		internal void BuildForBalls(double cellSize, Vector3d origin, double radius) {
			Build(cellSize, origin);
			asked = indexF;
			Refinements = 0;
			for (int level = 0; level < MaxRefinements && cellSize > 0 && cellSize / RefineStep >= MinCellsPerRadius * radius && is_crowded(); ++level) {
				cellSize /= RefineStep;
				Build(cellSize, origin);
				++Refinements;
			}
		}
		ShiftGridIndexer3 asked;		// the cells asked for
		internal int Refinements { get; private set; }		// (tests) how many times the cells were made finer

		// FindInBall, with the points in the order in which the cells asked for give them: the own cell, then its neighbours, each by index. The caller's result can depend on it
		internal bool FindInBallInOrder(Vector3d pt, double r, int[] buffer, out int count) {
			if (FindInBall(pt, r, buffer, out count) == false)
				return false;
			if (Refinements > 0 && count > 1) {
				Vector3i own = asked.ToGrid(pt);
				var keys = new long[count];
				for (int i = 0; i < count; ++i) {
					Vector3i offset = asked.ToGrid(Points.GetVertex(buffer[i])) - own;
					long cell = offset == Vector3i.Zero ? 0 : 1 + Array.IndexOf(gIndices.GridOffsets26, offset);
					keys[i] = (cell << 32) | (uint)buffer[i];
				}
				Array.Sort(keys);
				for (int i = 0; i < count; ++i)
					buffer[i] = (int)(uint)keys[i];
			}
			return true;
		}
		const double RefineStep = 8;
		const double MinCellsPerRadius = 4;
		const int MaxRefinements = 6;		// 256 * 8^6 cells along an axis still fit an int
		const double CrowdedMeanVisits = 256;

		bool is_crowded() {
			double visits = 0, points = 0;
			foreach (var entry in Grid.Allocated()) {
				double n = entry.Value.Count;
				points += n;
				visits += n * n;
			}
			return visits > CrowdedMeanVisits * points;
		}


		public bool FindInBall(Vector3d pt, double r, int[] buffer, out int buffer_count ) {
			buffer_count = 0;

			if (single_cell) {
				if (!(r > 0))
					return true;
				const double MinNormal = 2.2250738585072014e-308; // 2^-1022 (netstandard2.0 / net48 compatible)
				double singleR2 = r * r;
				PointList cell = Grid.Get(Vector3i.Zero, false);
				if (cell != null) {
					foreach (int vid in cell) {
						Vector3d v = Points.GetVertex(vid);
						bool inside;
						if (singleR2 < MinNormal) {
							double dx = (pt.x - v.x) / r;
							double dy = (pt.y - v.y) / r;
							double dz = (pt.z - v.z) / r;
							inside = (dx * dx + dy * dy + dz * dz) < 1.0;
						} else if (double.IsInfinity(singleR2)) {
							double dx = pt.x / r - v.x / r;
							double dy = pt.y / r - v.y / r;
							double dz = pt.z / r - v.z / r;
							inside = (dx * dx + dy * dy + dz * dz) < 1.0;
						} else {
							inside = pt.DistanceSquared(v) < singleR2;
						}
						if (inside) {
							if (buffer_count == buffer.Length)
								return false;
							buffer[buffer_count++] = vid;
						}
					}
				}
				return true;
			}

            double halfCell = CellSize * 0.5;
			Vector3i idx = indexF.ToGrid(pt);
            Vector3d center = indexF.FromGrid(idx) + halfCell * Vector3d.One;

			if (r > CellSize)
				throw new ArgumentException("PointSetHashtable.FindInBall: large radius unsupported");

			double r2 = r * r;

			// check all in this cell
			PointList center_cell = Grid.Get(idx, false);
			if (center_cell != null) {
				foreach (int vid in center_cell) {
					if (pt.DistanceSquared(Points.GetVertex(vid)) < r2) {
						if (buffer_count == buffer.Length)
							return false;
						buffer[buffer_count++] = vid;
					}
				}
			}

			// if we are close enough to cell border we need to check nbrs
			// [TODO] could iterate over fewer cells here, if r is bounded by CellSize,
            // then we should only ever need to look at 3, depending on which octant we are in.
			if ( (pt-center).MaxAbs + r > halfCell ) {
				for (int ci = 0; ci < 26; ++ci) {
					Vector3i ioffset = gIndices.GridOffsets26[ci];

                    // if we are within r from face, we need to look into it
                    Vector3d ptToFaceCenter = new Vector3d(
                        center.x + halfCell * ioffset.x - pt.x,
                        center.y + halfCell * ioffset.y - pt.y,
                        center.z + halfCell * ioffset.z - pt.z);
                    if (ptToFaceCenter.MinAbs > r)
                        continue;

					PointList ncell = Grid.Get(idx + ioffset, false);
					if ( ncell != null ) {
						foreach (int vid in ncell) {
							if (pt.DistanceSquared(Points.GetVertex(vid)) < r2) {
								if (buffer_count == buffer.Length)
									return false;
								buffer[buffer_count++] = vid;
							}
						}						
					}
				}
			}

			return true;
		}






		public class PointList : List<int>, IGridElement3 {
			public IGridElement3 CreateNewGridElement(bool bCopy) {
				var list = new PointList();
				if (bCopy)
					list.AddRange(this);
				return list;
			}
		}

	}
}
