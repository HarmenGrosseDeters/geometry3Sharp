using g3;

namespace g3.Examples
{
    /// <summary>Breaking a closed solid into pieces that fit back together, small where it was hit.</summary>
    public static class SolidFractureExample
    {
        /// <summary>Breaks a box with 30 seeds around a point on one of its faces.</summary>
        public static SolidFracture BreakABox()
        {
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 1))
            }.Generate().MakeDMesh();

            var seeds = SolidFracture.ImpactSeeds(box, new Vector3d(1, 0, 0), 3.0, 30, 1);
            var fracture = new SolidFracture(box, seeds) { Roughness = 0.03, RoughnessSize = 0.2 };
            fracture.Compute();
            // fracture.Pieces[i].Mesh is closed; triangles of group fracture.InteriorGroup are the new surfaces
            return fracture;
        }
    }
}
