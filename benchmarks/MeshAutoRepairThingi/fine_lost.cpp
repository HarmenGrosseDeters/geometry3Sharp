// Probe (#4098): small visible details of the input that the result lacks. Own code, uses the readers and trees of judge_autorepair.cpp.
// fine_lost <in.g3ar> <out.g3ar>: every triangle of the input gets at least one point, large ones one per 1/60,000 of the area. A point counts if it is farther than
// 0.2 % of the diagonal from the result and seen from outside (64 directions, both sides asked). Points nearer than 1 % of the diagonal to each other form a cluster.
#define main judge_main
#include "judge_autorepair.cpp"
#undef main
#include <map>
#include <array>
int main(int argc, char** argv) {
    if (argc != 3) return 2;
    Mesh In, Out;
    std::string err;
    if (!read_g3ar(argv[1], In, err) || !read_g3ar(argv[2], Out, err)) return 3;
    TriBvh bi, bo;
    bi.build(In);
    bo.build(Out);
    Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    double total = 0;
    std::vector<double> area(In.F.size());
    for (size_t t = 0; t < In.F.size(); ++t) {
        const Vec3 &a = In.V[In.F[t].a], &b = In.V[In.F[t].b], &c = In.V[In.F[t].c];
        area[t] = 0.5 * norm(cross(b - a, c - a));
        total += area[t];
        for (const Vec3* p : {&a, &b, &c}) {
            lo = {std::min(lo.x, p->x), std::min(lo.y, p->y), std::min(lo.z, p->z)};
            hi = {std::max(hi.x, p->x), std::max(hi.y, p->y), std::max(hi.z, p->z)};
        }
    }
    double D = norm(hi - lo);
    if (!(total > 0) || !(D > 0)) return 4;
    std::vector<Vec3> dirs;
    for (int i = 0; i < 64; ++i) {
        double z = 1.0 - 2.0 * (i + 0.5) / 64.0, r = std::sqrt(1.0 - z * z), f = 2.39996322972865332 * i;
        dirs.push_back({r * std::cos(f), r * std::sin(f), z});
    }
    struct Pt { Vec3 p, n; double w, d; int sides; bool check; };
    std::vector<Pt> pts;
    SplitMix64 rng(0x46494e45ULL);
    for (size_t t = 0; t < In.F.size(); ++t) {
        if (!(area[t] > 0)) continue;
        const Vec3 &a = In.V[In.F[t].a], &b = In.V[In.F[t].b], &c = In.V[In.F[t].c];
        int k = std::max(1, static_cast<int>(std::ceil(area[t] / total * 60000)));
        Vec3 n = cross(b - a, c - a) * (0.5 / area[t]);
        for (int i = 0; i < k; ++i) {
            double r1 = std::sqrt(rng.next_unit()), r2 = rng.next_unit();
            if (k == 1) { r1 = 2.0 / 3; r2 = 0.5; }
            pts.push_back({a * (1 - r1) + b * (r1 * (1 - r2)) + c * (r1 * r2), n, area[t] / k, 0, 0, false});
        }
    }
    parallel_for(pts.size(), 64, [&](size_t i, int) {
        Pt& q = pts[i];
        q.d = std::sqrt(bo.nearest_dist2(q.p)) / D;
        q.check = i % 16 == 0;      // (the seen area is estimated from every 16th point)
        if (q.d <= 0.002 && !q.check) return;
        for (int s = 0; s < 2; ++s) {
            double sign = s ? -1 : 1;
            for (const Vec3& d : dirs)
                if (sign * dot(d, q.n) > 0 && !bi.ray_hits(q.p + q.n * (sign * 1e-6 * D), d)) { q.sides++; break; }
        }
    });
    double all = 0, seen = 0, lost2 = 0, lost5 = 0, far = 0;
    std::vector<int> L;
    for (size_t i = 0; i < pts.size(); ++i) {
        const Pt& q = pts[i];
        if (q.check) { all += q.w; if (q.sides) seen += q.w; }
        if (q.sides && q.d > 0.002) { L.push_back(static_cast<int>(i)); lost2 += q.w; far = std::max(far, q.d); if (q.d > 0.005) lost5 += q.w; }
    }
    double vis = all > 0 ? seen / all * total : 0;
    // clusters over a grid of 1 % of the diagonal
    std::map<std::array<long, 3>, std::vector<int>> cells;
    double h = 0.01 * D;
    auto key = [&](const Vec3& p) { return std::array<long, 3>{static_cast<long>(std::floor((p.x - lo.x) / h)), static_cast<long>(std::floor((p.y - lo.y) / h)), static_cast<long>(std::floor((p.z - lo.z) / h))}; };
    for (int i : L) cells[key(pts[i].p)].push_back(i);
    std::map<std::array<long, 3>, int> id;
    struct C { double w = 0, two = 0, far = 0; Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300}; int n = 0; };
    std::vector<C> cs;
    for (auto& e : cells) {
        if (id.count(e.first)) continue;
        std::vector<std::array<long, 3>> st{e.first};
        id[e.first] = static_cast<int>(cs.size());
        cs.push_back({});
        C& c = cs.back();
        while (!st.empty()) {
            auto k = st.back(); st.pop_back();
            for (int i : cells[k]) {
                const Pt& q = pts[i];
                c.w += q.w; c.n++; if (q.sides == 2) c.two += q.w; c.far = std::max(c.far, q.d);
                c.lo = {std::min(c.lo.x, q.p.x), std::min(c.lo.y, q.p.y), std::min(c.lo.z, q.p.z)};
                c.hi = {std::max(c.hi.x, q.p.x), std::max(c.hi.y, q.p.y), std::max(c.hi.z, q.p.z)};
            }
            for (long x = -1; x <= 1; ++x) for (long y = -1; y <= 1; ++y) for (long z = -1; z <= 1; ++z) {
                std::array<long, 3> m{k[0] + x, k[1] + y, k[2] + z};
                if (cells.count(m) && !id.count(m)) { id[m] = id[e.first]; st.push_back(m); }
            }
        }
    }
    std::sort(cs.begin(), cs.end(), [](const C& a, const C& b) { return a.w * a.far > b.w * b.far; });
    std::printf("{\"fine_points\":%zu,\"fine_lost_02\":%.6g,\"fine_lost_05\":%.6g,\"fine_max\":%.6g,\"fine_clusters\":%zu,\"fine_top\":[", pts.size(), vis > 0 ? lost2 / vis : 0, vis > 0 ? lost5 / vis : 0, far, cs.size());
    for (size_t i = 0; i < cs.size() && i < 5; ++i)
        std::printf("%s{\"share\":%.4g,\"far\":%.4g,\"size\":%.4g,\"two\":%.3g,\"n\":%d}", i ? "," : "", vis > 0 ? cs[i].w / vis : 0, cs[i].far, norm(cs[i].hi - cs[i].lo) / D, cs[i].w > 0 ? cs[i].two / cs[i].w : 0, cs[i].n);
    std::printf("]}\n");
    return 0;
}
