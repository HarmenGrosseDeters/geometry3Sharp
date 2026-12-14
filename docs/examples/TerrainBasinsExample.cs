using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Terrain basins: which depressions of a terrain hold water at a level, where they spill, and how much they hold
    /// (<see cref="TerrainBasins"/>). A plane at a level also cuts the depressions that a rim separates from the water; the basin tree does not.
    /// </summary>
    public static class TerrainBasinsExample
    {
        /// <summary>
        /// Two pits (floors 5 and 3) behind a ridge of height 6, inside a rim of height 10. At level 4 only the pit with floor 3 holds water; above
        /// the ridge (level 6) the two pits are one lake, which is the parent node of both leaves in the basin tree.
        /// </summary>
        public static TerrainBasins TwoPits(out int leftPit, out int rightPit)
        {
            // profile along x (columns 0..8), constant along y (rows 0..4); rows 0 and 4 and columns 0 and 8 are the rim
            double[] profile = { 10, 5, 5, 6, 3, 3, 10, 10, 10 };
            var m = new DMesh3();
            int nx = profile.Length, ny = 5;
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    bool rim = j == 0 || j == ny - 1 || i == 0 || i == nx - 1;
                    m.AppendVertex(new Vector3d(i, j, rim ? 10.0 : profile[i]));
                }
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int a = j * nx + i, b = a + 1, c = a + nx + 1, d = a + nx;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                }
            var basins = new TerrainBasins { Terrain = m };
            basins.Compute();
            leftPit = basins.NodeAtLevel(1 * nx + 1, 5.5);     // a vertex of the left pit, just above its floor
            rightPit = basins.NodeAtLevel(1 * nx + 4, 3.5);    // a vertex of the right pit, just above its floor
            return basins;
        }
    }
}
