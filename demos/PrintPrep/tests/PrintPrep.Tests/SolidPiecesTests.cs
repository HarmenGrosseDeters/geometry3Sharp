using g3;
using gs;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using Xunit;

namespace PrintPrep.Tests;

public class SolidPiecesTests
{
    private static DMesh3 Box(double size, Vector3d at = default) =>
        new TrivialBox3Generator { Box = new Box3d(at, new Vector3d(size / 2, size / 2, size / 2)), NoSharedVertices = false }.Generate().MakeDMesh();

    private static DMesh3 Without(DMesh3 mesh, Func<Vector3d, Vector3d, bool> gone)
    {
        foreach (int t in mesh.TriangleIndices().Where(t => gone(mesh.GetTriCentroid(t), mesh.GetTriNormal(t))).ToArray()) mesh.RemoveTriangle(t);
        return mesh;
    }

    private static DMesh3 With(DMesh3 mesh, DMesh3 more)
    {
        MeshEditor.Append(mesh, more);
        return mesh;
    }

    private static DMesh3 Sphere(Func<Vector3d, bool> gone) => Without(CanaryGenerators.CreateIcosphere(10, 4, Vector3d.Zero), (c, _) => gone(c));

    private static DMesh3 Pane(double half, double z)
    {
        var pane = new DMesh3();
        int a = pane.AppendVertex(new Vector3d(-half, -half, z)), b = pane.AppendVertex(new Vector3d(half, -half, z)), c = pane.AppendVertex(new Vector3d(half, half, z)), d = pane.AppendVertex(new Vector3d(-half, half, z));
        pane.AppendTriangle(a, b, c);
        pane.AppendTriangle(a, c, d);
        return pane;
    }

    private static DMesh3 Tilted(DMesh3 mesh, double degrees)
    {
        MeshTransforms.Rotate(mesh, Vector3d.Zero, new Quaterniond(Vector3d.AxisX, degrees));
        return mesh;
    }

    // ten flat dishes beside each other, 1 high and 100 wide in all
    private static DMesh3 LowBowls()
    {
        var all = new DMesh3();
        for (int i = 0; i < 10; i++)
        {
            DMesh3 bowl = Sphere(c => c.z > -8.8);
            MeshTransforms.Translate(bowl, new Vector3d(10 * i, 0, 0));
            MeshEditor.Append(all, bowl);
        }
        return all;
    }

    // every triangle has its own vertices, as in a glTF file
    private static DMesh3 Loose(DMesh3 mesh, bool turned)
    {
        var loose = new DMesh3();
        foreach (int t in mesh.TriangleIndices())
        {
            int added = loose.AppendTriangle(loose.AppendVertex(mesh.GetTriVertex(t, 0)), loose.AppendVertex(mesh.GetTriVertex(t, 1)), loose.AppendVertex(mesh.GetTriVertex(t, 2)));
            if (turned && t % 3 == 0) loose.ReverseTriOrientation(added);
        }
        return loose;
    }

    [Theory]
    [InlineData("box", true)]
    [InlineData("box, repeated vertices", true)]
    [InlineData("box, turned triangles", true)]
    [InlineData("box, no bottom", true)]
    [InlineData("box, no bottom, tilted 0.5 degrees", true)]
    [InlineData("box, no bottom, tilted 3 degrees", false)]
    [InlineData("box, no top", false)]               // the repair would add a sixth of the surface
    [InlineData("sphere, small hole", true)]
    [InlineData("bowl", false)]                      // a bent sheet: what closes it is far from it
    [InlineData("box beside a pane", false)]         // the repair would lose the pane
    [InlineData("box under a pane", true)]           // near enough to count as kept
    [InlineData("box in a box, no top", false)]
    [InlineData("pane over a crack", true)]
    [InlineData("low bowls", false)]                 // open upwards, on the bed: no opening is the bottom
    [InlineData("two boxes", true)]
    [InlineData("pane", false)]
    public void WhatIsVisibleIsNearASolidPiece(string shape, bool holds)
    {
        DMesh3 mesh = shape switch
        {
            "box, repeated vertices" => Loose(Box(20), false),
            "box, turned triangles" => Loose(Box(20), true),
            "box, no bottom" => Without(Box(20), (_, n) => n.z < -0.9),
            "box, no bottom, tilted 0.5 degrees" => Tilted(Without(Box(20), (_, n) => n.z < -0.9), 0.5),
            "box, no bottom, tilted 3 degrees" => Tilted(Without(Box(20), (_, n) => n.z < -0.9), 3),
            "box, no top" => Without(Box(20), (_, n) => n.z > 0.9),
            "sphere, small hole" => Sphere(c => c.z > 9.6),
            "bowl" => Sphere(c => c.z > -2),
            "box beside a pane" => With(Box(20), Pane(10, 14)),
            "box under a pane" => With(Box(20), Pane(10, 10.1)),
            "box in a box, no top" => With(Without(Box(20), (_, n) => n.z > 0.9), Box(5)),
            "pane over a crack" => With(Without(Box(20), (c, n) => n.z > 0.9 && c.x > 0), Pane(9.9, 10.1)),
            "low bowls" => LowBowls(),
            "two boxes" => With(Box(20), Box(5, new Vector3d(30, 0, 0))),
            "pane" => Pane(10, 0),
            _ => Box(20)
        };
        foreach (double scale in new[] { 1, 1 / 1024.0, 1024 })
        {
            var scaled = new DMesh3(mesh);
            MeshTransforms.Scale(scaled, scale);
            Assert.Equal(holds, SolidPieces.HoldTheFile(scaled));
        }
    }
}
