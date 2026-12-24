// runs Zombie's walk on stars on a problem file written by WalkOnStarsProbe; times each geometric query
#include <zombie/zombie.h>
#include <oneapi/tbb/global_control.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>
using Clock = std::chrono::steady_clock;
static std::atomic<long long> ns[3], calls[3];
struct Timer { int k; Clock::time_point t = Clock::now(); ~Timer() { ns[k] += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t).count(); calls[k]++; } };

int main(int argc, char** argv)
{
    if (argc < 5) { std::fprintf(stderr, "zdriver problem walks threads profile [sphere]\n"); return 1; }
    int walks = std::atoi(argv[2]), threads = std::atoi(argv[3]); bool profile = std::atoi(argv[4]) != 0;
    bool sphere = false, flip = false, linear = false; float lmin = 0, lrange = 1; for (int i = 5; i < argc; i++) { std::string a = argv[i]; sphere |= a == "sphere"; flip |= a == "flip"; if (a == "linear") { linear = true; lmin = std::atof(argv[i + 1]); lrange = std::atof(argv[i + 2]); } }
    const zombie::Vector<3> dir = zombie::Vector<3>(1, 1, 1).normalized();
    std::vector<zombie::Vector<3>> src; double smin = 0, srange = 1;     // point sources of alternating sign (file in SOURCES)
    if (const char* f = std::getenv("SOURCES")) { std::ifstream s(f); s >> smin >> srange; double x, y, z; while (s >> x >> y >> z) src.emplace_back(x, y, z); }
    oneapi::tbb::global_control limit(oneapi::tbb::global_control::max_allowed_parallelism, threads);
    std::ifstream in(argv[1]);
    int nv, nt, np; in >> nv >> nt >> np;
    std::vector<zombie::Vector<3>> positions(nv);
    for (auto& p : positions) { double x, y, z; in >> x >> y >> z; p = zombie::Vector<3>(x, y, z); }
    std::vector<zombie::Vectori<3>> dIdx, nIdx; std::vector<float> dValue; std::vector<int> dLabel;
    for (int i = 0; i < nt; i++) { int a, b, c, label; in >> a >> b >> c >> label;
        if (flip) std::swap(b, c);
        if (label < 0) nIdx.emplace_back(a, b, c); else { dIdx.emplace_back(a, b, c); dLabel.push_back(label); } }
    std::vector<zombie::Vector<3>> pts(np); std::vector<double> ref(np);
    for (int i = 0; i < np; i++) { double x, y, z; in >> x >> y >> z >> ref[i]; pts[i] = zombie::Vector<3>(x, y, z); }

    // only the vertices each part uses
    auto part = [&](std::vector<zombie::Vectori<3>>& idx, std::vector<zombie::Vector<3>>& out) {
        std::vector<int> map(nv, -1);
        for (auto& t : idx) for (int j = 0; j < 3; j++) { if (map[t[j]] < 0) { map[t[j]] = out.size(); out.push_back(positions[t[j]]); } t[j] = map[t[j]]; }
    };
    std::vector<zombie::Vector<3>> dPos, nPos; part(dIdx, dPos); part(nIdx, nPos);
    auto bbox = zombie::computeBoundingBox<3>(positions, false, 1.0f);
    float scale = 0.5f * (bbox.second - bbox.first).norm();
    float eps = (std::getenv("EPS") ? std::atof(std::getenv("EPS")) : 0.001f) * scale;

    // fixed value by position: 0 and 1 at the two ends (the midpoint of the fixed parts separates them), or the sphere case
    zombie::Vector<3> c0 = zombie::Vector<3>::Zero(), c1 = c0; int n0 = 0, n1 = 0;
    for (size_t i = 0; i < dIdx.size(); i++) for (int j = 0; j < 3; j++) { if (dLabel[i] == 0) { c0 += dPos[dIdx[i][j]]; n0++; } else { c1 += dPos[dIdx[i][j]]; n1++; } }
    if (!sphere) { c0 /= n0; c1 /= n1; }

    auto t0 = Clock::now();
    zombie::FcpwDirichletBoundaryHandler<3> dHandler; zombie::FcpwNeumannBoundaryHandler<3> nHandler;
    zombie::GeometricQueries<3> queries(true, bbox.first, bbox.second);
    dHandler.buildAccelerationStructure(dPos, dIdx, true, true, false);
    zombie::populateGeometricQueriesForDirichletBoundary<3>(dHandler, queries);
    if (!nIdx.empty()) {
    auto ignore = zombie::getIgnoreCandidateSilhouetteCallback(false);
    nHandler.buildAccelerationStructure(nPos, nIdx, ignore, true, true, false);
    zombie::populateGeometricQueriesForNeumannBoundary<3>(nHandler, zombie::getBranchTraversalWeightCallback(), queries);
    }
    if (profile) {
        auto closest = queries.computeDistToAbsorbingBoundary;
        queries.computeDistToAbsorbingBoundary = [closest](const zombie::Vector<3>& x, bool s) { Timer t{0}; return closest(x, s); };
        auto star = queries.computeStarRadiusForReflectingBoundary;
        queries.computeStarRadiusForReflectingBoundary = [star](const zombie::Vector<3>& x, float a, float b, float p, bool f) { Timer t{1}; return star(x, a, b, p, f); };
        auto ray = queries.intersectReflectingBoundary;
        queries.intersectReflectingBoundary = [ray](const zombie::Vector<3>& o, const zombie::Vector<3>& n, const zombie::Vector<3>& d, float tm, bool on, zombie::IntersectionPoint<3>& i) { Timer t{2}; return ray(o, n, d, tm, on, i); };
    }

    zombie::PDE<float, 3> pde;
    float fsign = std::getenv("NEGFLUX") ? -1.0f : 1.0f;
    pde.source = [](const zombie::Vector<3>&) { return 0.0f; };
    pde.dirichlet = [&](const zombie::Vector<3>& x, bool) -> float {
        if (!src.empty()) { double u = 0; for (size_t i = 0; i < src.size(); i++) u += (i % 2 ? -1.0 : 1.0) / (x - src[i]).norm(); return (u - smin) / srange; }
        if (linear) return (dir.dot(x) - lmin) / lrange;
        if (sphere) { float r = x.norm(); return (x[0] * (1 + 0.5f / (r * r * r)) + 2.125f) / 4.25f; }
        return (x - c0).dot(c1 - c0) > 0.5f * (c1 - c0).squaredNorm() ? 1.0f : 0.0f;
    };
    pde.robin = [&](const zombie::Vector<3>&, const zombie::Vector<3>& n, bool) -> float { return linear ? fsign * dir.dot(n) / lrange : 0.0f; };
    pde.robinCoeff = [](const zombie::Vector<3>&, const zombie::Vector<3>&, bool) { return 0.0f; };
    pde.hasReflectingBoundaryConditions = [](const zombie::Vector<3>&) { return false; };

    zombie::WalkSettings settings(eps, eps, 1000000, false);
    std::vector<zombie::SamplePoint<float, 3>> samples; std::vector<zombie::SampleStatistics<float, 3>> stats;
    for (auto& p : pts) {
        float dd = queries.computeDistToAbsorbingBoundary(p, false), dn = queries.computeDistToReflectingBoundary(p, false);
        samples.emplace_back(p, zombie::Vector<3>::Zero(), zombie::SampleType::InDomain, zombie::EstimationQuantity::Solution, 1.0f, dd, dn);
    }
    for (int k = 0; k < 3; k++) { ns[k] = 0; calls[k] = 0; }
    zombie::WalkOnStars<float, 3> wost(queries);
    wost.solve(pde, settings, std::vector<int>(np, walks), samples, stats, false, {});
    double seconds = std::chrono::duration<double>(Clock::now() - t0).count();

    double sum2 = 0, mx = 0, len = 0; int within = 0; long long done = 0;
    for (int i = 0; i < np; i++) { double e = std::fabs(stats[i].getEstimatedSolution() - ref[i]); sum2 += e * e; mx = std::max(mx, e); within += e <= 0.02; len += stats[i].getMeanWalkLength() / np; }
    std::printf("zombie: walks %d rms %.2f %% max %.2f %% within2 %d/%d | steps/walk %.0f | %.2f s (%.2f core-us/step)", walks, 100 * std::sqrt(sum2 / np), 100 * mx, within, np, len, seconds, 1e6 * seconds * threads / (len * walks * np));
    if (profile) std::printf(" | us per call: closest %.2f silhouette %.2f ray %.2f, calls %lld %lld %lld", ns[0] / 1e3 / calls[0], ns[1] / 1e3 / calls[1], ns[2] / 1e3 / calls[2], (long long)calls[0], (long long)calls[1], (long long)calls[2]);
    std::printf("\n");
}
