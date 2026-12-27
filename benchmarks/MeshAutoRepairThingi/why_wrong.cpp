// Facts about why a repair result is not right (#4098, comment 8123903311): the largest regions of lost and of added surface and what the input is like there. Numbers only, no geometry.
// usage: why_wrong <in.g3ar> <out.g3ar | none>      Corners of the input are one where their positions are equal. Lengths are in percent of the input's diagonal.
#include <functional>
#include <map>
#include <tuple>
#define main judge_main
#include "judge_autorepair.cpp"
#undef main

static Mesh weld(const Mesh& M) {
    auto less = [&](int a, int b) { return std::tie(M.V[a].x, M.V[a].y, M.V[a].z) < std::tie(M.V[b].x, M.V[b].y, M.V[b].z); };
    std::vector<int> order(M.V.size()), at(M.V.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    std::sort(order.begin(), order.end(), less);
    Mesh W;
    for (size_t i = 0; i < order.size(); ++i) {
        if (i == 0 || less(order[i - 1], order[i])) W.V.push_back(M.V[order[i]]);
        at[order[i]] = static_cast<int>(W.V.size()) - 1;
    }
    for (const Tri& t : M.F) {
        Tri w = {at[t.a], at[t.b], at[t.c]};
        if (w.a != w.b && w.b != w.c && w.c != w.a) W.F.push_back(w);
    }
    return W;
}

struct Sample {
    Vec3 p, n;
    int tri;
    bool two;               // seen from both sides
    double far;             // distance to the other mesh
    double w[2];            // winding number of the input 0.3 % of the diagonal beside it, on both sides
    double rim, thick;      // distance to the nearest open edge; to the next surface of the input behind it (the smaller of both sides)
};

static double median(std::vector<double> v) {
    if (v.empty()) return -1.0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

static double ray_nearest(const Mesh& M, const Vec3& o, const Vec3& d) {
    double best = 1e300;
    for (const Tri& t : M.F) {
        Vec3 e1 = M.V[t.b] - M.V[t.a], e2 = M.V[t.c] - M.V[t.a], h = cross(d, e2);
        double det = dot(e1, h);
        if (det == 0.0) continue;
        Vec3 s = o - M.V[t.a];
        double u = dot(s, h) / det;
        if (u < 0.0 || u > 1.0) continue;
        Vec3 q = cross(s, e1);
        double v = dot(d, q) / det, r = dot(e2, q) / det;
        if (v >= 0.0 && u + v <= 1.0 && r > 0.0) best = std::min(best, r);
    }
    return best;
}

static std::vector<std::vector<int>> groups(const std::vector<Sample>& S, double link) {
    std::vector<int> up(S.size());
    for (size_t i = 0; i < up.size(); ++i) up[i] = static_cast<int>(i);
    std::function<int(int)> top = [&](int i) { while (up[i] != i) i = up[i] = up[up[i]]; return i; };
    for (size_t i = 0; i < S.size(); ++i)
        for (size_t j = 0; j < i; ++j)
            if (norm2(S[i].p - S[j].p) < link * link) up[top(static_cast<int>(i))] = top(static_cast<int>(j));
    std::map<int, std::vector<int>> g;
    for (size_t i = 0; i < S.size(); ++i) g[top(static_cast<int>(i))].push_back(static_cast<int>(i));
    std::vector<std::vector<int>> r;
    for (auto& e : g) r.push_back(e.second);
    std::stable_sort(r.begin(), r.end(), [](const std::vector<int>& a, const std::vector<int>& b) { return a.size() > b.size(); });
    return r;
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    Mesh Raw, Out;
    std::string err;
    const bool none = std::string(argv[2]) == "none";
    if (!read_g3ar(argv[1], Raw, err) || (!none && !read_g3ar(argv[2], Out, err))) { std::fprintf(stderr, "read error\n"); return 3; }
    Mesh In = weld(Raw);
    if (In.F.empty()) return 3;
    MeshReport ri = analyze_mesh(In, 1);
    const double diag = ri.diag, pc = 100.0 / diag;
    TriBvh bi, bo;
    bi.build(In);
    const bool out = !none && !Out.F.empty();
    if (out) bo.build(Out);

    std::map<std::pair<int, int>, int> uses;
    for (const Tri& t : In.F) for (auto e : {std::pair<int, int>{t.a, t.b}, {t.b, t.c}, {t.c, t.a}}) uses[std::minmax(e.first, e.second)]++;
    std::vector<std::pair<Vec3, Vec3>> rims;
    for (const auto& e : uses) if (e.second == 1) rims.push_back({In.V[e.first.first], In.V[e.first.second]});
    auto rim = [&](const Vec3& p) { double b = 1e300; for (const auto& e : rims) b = std::min(b, point_seg_dist2(p, e.first, e.second)); return rims.empty() ? -1.0 : std::sqrt(b); };
    double closedArea = 0.0;
    int closedParts = 0;
    for (int c = 0; c < ri.comp_count; ++c) if (ri.comp_closed[c]) { ++closedParts; closedArea += ri.comp_area[c]; }

    auto pick = [&](const Mesh& M, const std::vector<double>& cdf, SplitMix64& rng) {
        size_t k = std::min(M.F.size() - 1, static_cast<size_t>(std::upper_bound(cdf.begin(), cdf.end(), rng.next_unit() * cdf.back()) - cdf.begin()));
        const Tri& t = M.F[k];
        double r1 = std::sqrt(rng.next_unit()), r2 = rng.next_unit();
        Sample s{};
        s.tri = static_cast<int>(k);
        s.p = M.V[t.a] * (1.0 - r1) + M.V[t.b] * (r1 * (1.0 - r2)) + M.V[t.c] * (r1 * r2);
        Vec3 n = cross(M.V[t.b] - M.V[t.a], M.V[t.c] - M.V[t.a]);
        double l = norm(n);
        s.n = l > 0.0 ? n * (1.0 / l) : Vec3{0.0, 0.0, 0.0};
        return s;
    };
    auto cdfOf = [](const Mesh& M) { std::vector<double> c; double a = 0.0; for (const Tri& t : M.F) c.push_back(a += 0.5 * norm(cross(M.V[t.b] - M.V[t.a], M.V[t.c] - M.V[t.a]))); return c; };
    std::vector<Vec3> dirs;
    for (int i = 0; i < 64; ++i) { double z = 1.0 - 2.0 * (i + 0.5) / 64.0, r = std::sqrt(1.0 - z * z), f = 2.39996322972865332 * i; dirs.push_back({r * std::cos(f), r * std::sin(f), z}); }

    // the input's visible surface, and what of it is lost
    std::vector<double> cdf = cdfOf(In);
    SplitMix64 rng(0x57485957524f4e47ULL);
    std::vector<Sample> all;
    for (int i = 0; i < 6000; ++i) all.push_back(pick(In, cdf, rng));
    std::vector<int> seen(all.size(), 0);
    parallel_for(all.size(), 8, [&](size_t i, int) {
        Sample& s = all[i];
        if (norm2(s.n) == 0.0) return;
        for (double sign : {1.0, -1.0})
            for (const Vec3& d : dirs) if (sign * dot(d, s.n) > 0.0 && !bi.ray_hits(s.p + s.n * (sign * 1e-6 * diag), d)) { seen[i]++; break; }
        s.two = seen[i] == 2;
        s.far = out ? std::sqrt(bo.nearest_dist2(s.p)) : 0.0;
    });
    int vis = 0, two = 0;
    std::vector<Sample> lost;
    for (size_t i = 0; i < all.size(); ++i) if (seen[i]) { ++vis; two += seen[i] == 2; if (all[i].far > 0.01 * diag) lost.push_back(all[i]); }
    const double lostShare = vis ? static_cast<double>(lost.size()) / vis : 0.0;
    std::printf("input: %zu triangles, %d parts, %d of them closed with %.1f %% of the area; %zu open edges of %zu; visible surface %.1f %% of all surface, %.1f %% of the visible is seen from both sides\n",
                In.F.size(), ri.comp_count, closedParts, 100.0 * closedArea / ri.area, rims.size(), uses.size(), 100.0 * vis / all.size(), vis ? 100.0 * two / vis : 0.0);

    // the box: how clear is what is solid?
    Box3 b = ri.bbox;
    const int N = 4000;
    std::vector<double> wi(N), wo(N);
    std::vector<Vec3> q;
    for (int i = 0; i < N; ++i) q.push_back({b.lo[0] + rng.next_unit() * (b.hi[0] - b.lo[0]), b.lo[1] + rng.next_unit() * (b.hi[1] - b.lo[1]), b.lo[2] + rng.next_unit() * (b.hi[2] - b.lo[2])});
    parallel_for(q.size(), 4, [&](size_t i, int) { wi[i] = mesh_winding_number(In, q[i]); wo[i] = out ? mesh_winding_number(Out, q[i]) : 0.0; });
    int inside = 0, unclear = 0, turned = 0, several = 0, so = 0, gone = 0, extra = 0, extraUnclear = 0;
    for (int i = 0; i < N; ++i) {
        const double a = std::fabs(wi[i]);
        const bool o = wo[i] > 0.5;
        inside += a > 0.8; unclear += a > 0.2 && a <= 0.8; turned += wi[i] < -0.5; several += a > 1.5; so += o;
        gone += a > 0.8 && !o; extra += a < 0.2 && o; extraUnclear += a >= 0.2 && a <= 0.8 && o;
    }
    std::printf("box: %.2f %% clearly inside the input, %.2f %% unclear (winding number 0.2 to 0.8), %.2f %% inside out, %.2f %% inside several bodies\n", 100.0 * inside / N, 100.0 * unclear / N, 100.0 * turned / N, 100.0 * several / N);
    if (!out) { std::printf("result: none\n"); return 0; }
    MeshReport ro = analyze_mesh(Out, 1);
    std::printf("result: %zu triangles, %d closed bodies, solid in %.2f %% of the box; clearly inside the input but empty in the result %.2f %%, clearly outside but solid %.2f %%, unclear and solid %.2f %%\n",
                Out.F.size(), ro.comp_count, 100.0 * so / N, 100.0 * gone / N, 100.0 * extra / N, 100.0 * extraUnclear / N);

    auto show = [&](std::vector<Sample>& S, const char* what, double share, bool input) {
        std::vector<std::vector<int>> g = groups(S, 0.05 * diag);
        std::printf("%s: %.2f %% of the %s surface is more than 1 %% away, in %zu regions\n", what, 100.0 * share, input ? "visible" : "result's", S.empty() ? size_t(0) : g.size());
        for (size_t k = 0; k < g.size() && k < 5; ++k) {
            std::vector<int> m = g[k];
            const size_t all_n = m.size();
            Box3 box = Box3::empty();
            std::vector<double> far;
            for (int i : m) { box.expand(S[i].p); far.push_back(S[i].far * pc); }
            const size_t step = (m.size() + 59) / 60;
            std::vector<int> few;
            for (size_t i = 0; i < m.size(); i += step) few.push_back(m[i]);
            parallel_for(few.size(), 1, [&](size_t i, int) {
                Sample& s = S[few[i]];
                for (int e : {0, 1}) s.w[e] = std::fabs(mesh_winding_number(In, s.p + s.n * ((e ? -0.003 : 0.003) * diag)));
                s.rim = rim(s.p);
                s.thick = input ? std::min(ray_nearest(In, s.p + s.n * (1e-6 * diag), s.n), ray_nearest(In, s.p - s.n * (1e-6 * diag), s.n * -1.0)) : 0.0;
            });
            int one = 0, neither = 0, both = 0, t2 = 0;
            std::vector<double> rm, th, w;
            std::map<int, int> parts;
            for (int i : few) {
                const Sample& s = S[i];
                const int solid = (s.w[0] > 0.5) + (s.w[1] > 0.5);
                one += solid == 1; neither += solid == 0; both += solid == 2; t2 += s.two;
                rm.push_back(s.rim < 0 ? -1 : s.rim * pc); th.push_back(std::min(100.0, s.thick * pc)); w.push_back(std::max(s.w[0], s.w[1]));
                if (input) parts[ri.comp_of[s.tri]]++;
            }
            double e[3] = {(box.hi[0] - box.lo[0]) * pc, (box.hi[1] - box.lo[1]) * pc, (box.hi[2] - box.lo[2]) * pc};
            std::sort(e, e + 3);
            const double f = 100.0 / few.size();
            std::printf("  region %zu: %.2f %% of the surface, box %.1f x %.1f x %.1f, away %.1f (median), next open edge %.2f; input is solid on one side %.0f %%, on none %.0f %%, on both %.0f %%, larger winding number %.2f",
                        k + 1, 100.0 * share * all_n / S.size(), e[2], e[1], e[0], median(far), median(rm), f * one, f * neither, f * both, median(w));
            if (input) {
                auto p = std::max_element(parts.begin(), parts.end(), [](const std::pair<const int, int>& a, const std::pair<const int, int>& b) { return a.second < b.second; });
                double pd = norm(Vec3{ri.comp_box[p->first].hi[0] - ri.comp_box[p->first].lo[0], ri.comp_box[p->first].hi[1] - ri.comp_box[p->first].lo[1], ri.comp_box[p->first].hi[2] - ri.comp_box[p->first].lo[2]}) * pc;
                std::printf(", seen from both sides %.0f %%, next surface behind %.2f; from %zu parts, mostly a%s part of size %.1f with %.2f %% of all area", f * t2, median(th), parts.size(), ri.comp_closed[p->first] ? " closed" : "n open", pd, 100.0 * ri.comp_area[p->first] / ri.area);
            }
            std::printf("\n");
        }
    };
    show(lost, "lost", lostShare, true);
    std::vector<double> co = cdfOf(Out);
    std::vector<Sample> add;
    std::vector<Sample> os;
    for (int i = 0; i < 6000; ++i) os.push_back(pick(Out, co, rng));
    parallel_for(os.size(), 8, [&](size_t i, int) { os[i].far = std::sqrt(bi.nearest_dist2(os[i].p)); });
    for (const Sample& s : os) if (s.far > 0.01 * diag) add.push_back(s);
    show(add, "added", static_cast<double>(add.size()) / os.size(), false);
    return 0;
}
