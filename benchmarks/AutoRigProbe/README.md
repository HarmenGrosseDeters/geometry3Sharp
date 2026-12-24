# AutoRigProbe (spike, issue #3714)

Finds the joints of a humanoid figure from its surface. Not library API.

    dotnet run -c Release -- figure.obj [figure.joints]

`figure.joints` (the known answer, `Name x y z` per line) gives the error per joint as a share of the height, next to a
baseline that only scales a human template into the bounding box. x right, y forward, z up. No meshes are committed.
