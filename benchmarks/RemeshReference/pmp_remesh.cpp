// Black-box reference for the Remesher (#2229): pmp-library (MIT) uniform remeshing, public API only. Not part of the library, built on the runner by
// .github/workflows/remesh-pmp-reference.yml. Usage: pmp_remesh <in.obj> <out.obj> <edge_length> [iterations] [feature_angle_degrees]
// The recipe matches the Remesher recipe of benchmarks/RealDataModulesThingi: 10 passes, projection onto the input, creases of 30 degrees kept.
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <pmp/algorithms/features.h>
#include <pmp/algorithms/remeshing.h>
#include <pmp/io/io.h>
#include <pmp/surface_mesh.h>

int main(int argc, char** argv)
{
    if (argc < 4) { std::cerr << "usage: pmp_remesh in out edge [iterations] [feature_angle]\n"; return 1; }
    try {
        pmp::SurfaceMesh mesh;
        pmp::read(mesh, argv[1]);
        double edge = std::atof(argv[3]);
        unsigned iterations = argc > 4 ? static_cast<unsigned>(std::atoi(argv[4])) : 10u;
        double angle = argc > 5 ? std::atof(argv[5]) : 30.0;
        auto t0 = std::chrono::steady_clock::now();
        pmp::detect_features(mesh, angle);
        pmp::uniform_remeshing(mesh, edge, iterations, true);
        auto t1 = std::chrono::steady_clock::now();
        pmp::write(mesh, argv[2]);
        std::cout << "pmp_ms " << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "pmp error: " << e.what() << "\n";
        return 2;
    }
}
