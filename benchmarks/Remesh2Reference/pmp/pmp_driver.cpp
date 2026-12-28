// Black-box driver of the PMP library (https://github.com/pmp-library/pmp-library, MIT) for the Remesh 2.0 reference comparison
// (benchmarks/Remesh2Reference, workflow remesh2-reference). It calls the public API only (read, write, uniform_remeshing,
// decimate; pmp/io/io.h, pmp/algorithms/remeshing.h, pmp/algorithms/decimation.h of the pinned release) with default options.
// The source of the PMP library is not read for its algorithms and nothing of it is copied here.
//
// Usage: pmp_driver in.obj out.obj remesh <edge length>      isotropic remeshing, 10 iterations, projection on (the defaults)
//        pmp_driver in.obj out.obj decimate <vertex count>   decimation to that number of vertices (no further constraints)
// Prints one JSON line: tool, mode, status (ok, failed), ms (the call alone), triangles.
#include <pmp/algorithms/decimation.h>
#include <pmp/algorithms/features.h>
#include <pmp/algorithms/remeshing.h>
#include <pmp/io/io.h>
#include <pmp/surface_mesh.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

int main(int argc, char** argv) {
    if (argc < 5) { std::fprintf(stderr, "usage: pmp_driver in.obj out.obj <remesh|decimate> <value>\n"); return 1; }
    std::string mode = argv[3];
    double value = std::atof(argv[4]);
    try {
        pmp::SurfaceMesh mesh;
        pmp::read(mesh, argv[1]);
        auto t0 = std::chrono::steady_clock::now();
        if (mode == "remesh" || mode == "remesh_features") {
            if (mode == "remesh_features") {      // borders and edges sharper than 30 degrees kept, as our recipes keep them
                pmp::detect_boundary(mesh);
                pmp::detect_features(mesh, 30);
            }
            pmp::uniform_remeshing(mesh, (pmp::Scalar)value);
        }
        else
            pmp::decimate(mesh, (size_t)value);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        mesh.garbage_collection();
        pmp::write(mesh, argv[2]);
        std::printf("{\"tool\":\"pmp\",\"mode\":\"%s\",\"status\":\"ok\",\"ms\":%.3f,\"triangles\":%zu}\n", mode.c_str(), ms, (size_t)mesh.n_faces());
    } catch (const std::exception& e) {
        std::string m = e.what();
        for (char& c : m) if (c == '"' || c == '\\' || c == '\n') c = ' ';
        std::printf("{\"tool\":\"pmp\",\"mode\":\"%s\",\"status\":\"failed\",\"error\":\"%s\"}\n", mode.c_str(), m.c_str());
    }
    return 0;
}
