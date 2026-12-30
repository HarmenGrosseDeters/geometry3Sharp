// Shape of a repair result against the file as given, for open files too (#3248). Included by judge_autorepair.cpp, inside its namespace: own code, no library.
//
// No single solid is assumed. Measured apart: surface of the file that is lost (or lies inside the result), for the whole file and for every part of it; surface of the result
// that the file does not have; space that is clearly empty in the file and solid in the result; and the opposite. "Clearly" uses winding numbers of at most 1/4 and at least 3/4.
// A sample counts only if it is seen from outside (one of 64 directions is free). All lengths are shares of the diagonal of the file's box. Random numbers are fixed, and no
// result depends on the threads.

struct FastWinding {     // sums of one dipole per node of the tree (Barill et al. 2018, first order), exact triangles near the point
    const TriBvh* t = nullptr;
    std::vector<Vec3> n, c;
    std::vector<double> r;
    void build(const TriBvh& b) {
        t = &b;
        n.assign(b.nodes.size(), {0, 0, 0});
        c.assign(b.nodes.size(), {0, 0, 0});
        r.assign(b.nodes.size(), 0.0);
        std::vector<double> area(b.nodes.size(), 0.0);
        for (size_t k = b.nodes.size(); k-- > 0;) {     // (children come after their parent)
            const auto& nd = b.nodes[k];
            if (nd.count > 0)
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    const Tri& f = b.mesh->F[b.tids[i]];
                    const Vec3 &p = b.mesh->V[f.a], &q = b.mesh->V[f.b], &s = b.mesh->V[f.c];
                    Vec3 m = 0.5 * cross(q - p, s - p);
                    double a = norm(m);
                    n[k] = n[k] + m;
                    c[k] = c[k] + (a / 3.0) * (p + q + s);
                    area[k] += a;
                }
            else
                for (int h : {nd.left, nd.right}) {
                    n[k] = n[k] + n[h];
                    c[k] = c[k] + area[h] * c[h];
                    area[k] += area[h];
                }
            const Box3& x = nd.box;
            Vec3 mid{0.5 * (x.lo[0] + x.hi[0]), 0.5 * (x.lo[1] + x.hi[1]), 0.5 * (x.lo[2] + x.hi[2])};
            c[k] = area[k] > 0.0 ? (1.0 / area[k]) * c[k] : mid;
            r[k] = norm(c[k] - mid) + 0.5 * x.diag();
        }
    }
    double at(const Vec3& q) const {
        if (t->nodes.empty()) return 0.0;
        double w = 0.0;
        std::vector<int> stack{0};
        while (!stack.empty()) {
            int k = stack.back();
            stack.pop_back();
            const auto& nd = t->nodes[k];
            Vec3 d = c[k] - q;
            double l = norm(d);
            if (l > 2.5 * r[k]) {
                w += dot(n[k], d) / (l * l * l);
            } else if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    const Tri& f = t->mesh->F[t->tids[i]];
                    w += tri_solid_angle(q, t->mesh->V[f.a], t->mesh->V[f.b], t->mesh->V[f.c]);
                }
            } else {
                stack.push_back(nd.left);
                stack.push_back(nd.right);
            }
        }
        return w / (4.0 * 3.14159265358979323846);
    }
};

struct SurfaceSample {
    Vec3 p, n;
    int part = 0;
    bool seen = false, inside = false, front = false;     // front: seen from the side that the file calls outside
    double dist = 0.0;
};

struct OpenShape {
    static constexpr int kSurface = 20000, kPerPart = 200, kVolume = 60000, kMaxParts = 1000;
    double diag = 0.0;
    std::vector<Vec3> dirs;

    static Vec3 tri_sample(const Mesh& M, const Tri& t, SplitMix64& g) {
        double u = std::sqrt(g.next_unit()), v = g.next_unit();
        return M.V[t.a] * (1.0 - u) + M.V[t.b] * (u * (1.0 - v)) + M.V[t.c] * (u * v);
    }
    static void draw(const Mesh& M, const std::vector<int>& tids, int count, int part, SplitMix64& g, std::vector<SurfaceSample>& out) {
        std::vector<double> cdf;
        double acc = 0.0;
        for (int t : tids) {
            const Tri& f = M.F[t];
            acc += 0.5 * norm(cross(M.V[f.b] - M.V[f.a], M.V[f.c] - M.V[f.a]));
            cdf.push_back(acc);
        }
        if (!(acc > 0.0)) return;
        for (int i = 0; i < count; ++i) {
            size_t k = std::min(tids.size() - 1, static_cast<size_t>(std::upper_bound(cdf.begin(), cdf.end(), g.next_unit() * acc) - cdf.begin()));
            const Tri& f = M.F[tids[k]];
            Vec3 n = cross(M.V[f.b] - M.V[f.a], M.V[f.c] - M.V[f.a]);
            double l = norm(n);
            if (!(l > 0.0)) continue;
            SurfaceSample s;
            s.p = tri_sample(M, f, g);
            s.n = (1.0 / l) * n;
            s.part = part;
            out.push_back(s);
        }
    }
    void measure(std::vector<SurfaceSample>& S, const TriBvh& own, const TriBvh& other, const FastWinding& wo) const {
        parallel_for(S.size(), 16, [&](size_t i, int) {
            SurfaceSample& s = S[i];
            for (const Vec3& d : dirs) {
                double k = dot(d, s.n);
                if (std::fabs(k) < 0.02) continue;
                if (!own.ray_hits(s.p + s.n * ((k > 0 ? 1e-6 : -1e-6) * diag), d)) {
                    s.seen = true;
                    if (k > 0) {
                        s.front = true;
                        break;
                    }
                }
            }
            if (!s.seen) return;
            s.dist = std::sqrt(other.nearest_dist2(s.p)) / diag;
            s.inside = s.dist > 1e-4 && std::fabs(wo.at(s.p)) >= 0.5;
        });
    }
    // the diagonal of the largest group of far samples, where two samples closer than 1 % belong together
    double largest_group(const std::vector<SurfaceSample>& S, double tol, int inside, bool front = false) const {
        std::vector<Vec3> q;
        for (const auto& s : S)
            if (s.seen && s.dist > tol && (inside < 0 || s.inside == (inside == 1)) && (!front || s.front)) q.push_back(s.p);
        double cell = 0.01 * diag, best = 0.0;
        std::map<std::tuple<long, long, long>, std::vector<int>> grid;
        auto key = [&](const Vec3& p) { return std::make_tuple(std::lround(std::floor(p.x / cell)), std::lround(std::floor(p.y / cell)), std::lround(std::floor(p.z / cell))); };
        for (size_t i = 0; i < q.size(); ++i) grid[key(q[i])].push_back(static_cast<int>(i));
        std::vector<char> done(q.size(), 0);
        for (size_t i = 0; i < q.size(); ++i) {
            if (done[i]) continue;
            std::vector<int> stack{static_cast<int>(i)};
            done[i] = 1;
            Vec3 lo = q[i], hi = q[i];
            int count = 0;
            while (!stack.empty()) {
                int k = stack.back();
                stack.pop_back();
                count++;
                const Vec3& p = q[k];
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
                auto [a, b, c] = key(p);
                for (long x = a - 1; x <= a + 1; ++x)
                    for (long y = b - 1; y <= b + 1; ++y)
                        for (long z = c - 1; z <= c + 1; ++z) {
                            auto it = grid.find({x, y, z});
                            if (it == grid.end()) continue;
                            for (int m : it->second)
                                if (!done[m] && norm2(q[m] - p) <= cell * cell) {
                                    done[m] = 1;
                                    stack.push_back(m);
                                }
                        }
            }
            if (count >= 3) best = std::max(best, norm(hi - lo) / diag);
        }
        return best;
    }
};

// parts: triangles joined by corners at the same place (1e-6 of the diagonal)
static std::vector<std::vector<int>> parts_of(const Mesh& M, double diag) {
    std::map<std::tuple<long long, long long, long long>, int> at;
    std::vector<int> id(M.V.size()), up;
    for (size_t i = 0; i < M.V.size(); ++i) {
        double g = 1e-6 * diag;
        auto r = at.emplace(std::make_tuple(std::llround(M.V[i].x / g), std::llround(M.V[i].y / g), std::llround(M.V[i].z / g)), static_cast<int>(up.size()));
        if (r.second) up.push_back(static_cast<int>(up.size()));
        id[i] = r.first->second;
    }
    auto root = [&](int a) {
        while (up[a] != a) a = up[a] = up[up[a]];
        return a;
    };
    for (const Tri& t : M.F) {
        up[root(id[t.b])] = root(id[t.a]);
        up[root(id[t.c])] = root(id[t.a]);
    }
    std::map<int, std::vector<int>> g;
    for (size_t t = 0; t < M.F.size(); ++t) g[root(id[M.F[t].a])].push_back(static_cast<int>(t));
    std::vector<std::vector<int>> out;
    for (auto& [k, v] : g) out.push_back(std::move(v));
    return out;
}

static int run_open(const Mesh& In, const Mesh& Out) {
    OpenShape o;
    Box3 bi = Box3::empty(), bo = Box3::empty();
    for (size_t t = 0; t < In.F.size(); ++t) bi.expand(tri_box(In, static_cast<int>(t)));
    for (size_t t = 0; t < Out.F.size(); ++t) bo.expand(tri_box(Out, static_cast<int>(t)));
    o.diag = bi.diag();
    if (!(o.diag > 0.0) || Out.F.empty()) {
        std::printf("{\"error\":\"nothing to compare\"}\n");
        return 0;
    }
    for (int i = 0; i < 64; ++i) {
        double z = 1.0 - 2.0 * (i + 0.5) / 64.0, r = std::sqrt(1.0 - z * z), f = 2.39996322972865332 * i;
        o.dirs.push_back({r * std::cos(f), r * std::sin(f), z});
    }
    TriBvh ti, to;
    ti.build(In);
    to.build(Out);
    FastWinding wi, wo;
    wi.build(ti);
    wo.build(to);
    SplitMix64 g(0x4f50454e4a554447ULL);

    // 1. surface of the file: all of it, then every part alone
    std::vector<int> all(In.F.size());
    std::iota(all.begin(), all.end(), 0);
    std::vector<SurfaceSample> S, P, R;
    OpenShape::draw(In, all, OpenShape::kSurface, 0, g, S);
    o.measure(S, ti, to, wo);
    auto share = [](const std::vector<SurfaceSample>& s, double tol, int inside) {
        size_t seen = 0, far = 0;
        for (const auto& x : s) {
            seen += x.seen;
            far += x.seen && x.dist > tol && (inside < 0 || x.inside == (inside == 1));
        }
        return seen ? far / static_cast<double>(seen) : 0.0;
    };
    size_t seen = 0;
    for (const auto& x : S) seen += x.seen;
    std::printf("{\"seen\":%.5f", S.empty() ? 0.0 : seen / static_cast<double>(S.size()));
    const std::pair<const char*, double> tol[] = {{"1", 1e-3}, {"2", 2e-3}, {"5", 5e-3}, {"10", 1e-2}};     // (names: thousandths of the diagonal)
    for (auto [n, t] : tol) std::printf(",\"lost_%s\":%.5f,\"buried_%s\":%.5f,\"lost_%s_ext\":%.4f,\"buried_%s_ext\":%.4f", n, share(S, t, 0), n, share(S, t, 1), n, o.largest_group(S, t, 0), n, o.largest_group(S, t, 1));

    size_t fronts = 0;
    for (const auto& x : S) fronts += x.front;
    std::printf(",\"front\":%.5f", seen ? fronts / static_cast<double>(seen) : 0.0);
    for (auto [n, t] : tol) std::printf(",\"buried_front_%s_ext\":%.4f", n, o.largest_group(S, t, 1, true));

    std::vector<std::vector<int>> parts = parts_of(In, o.diag);
    std::vector<std::pair<double, int>> size;
    for (size_t k = 0; k < parts.size(); ++k) {
        Box3 b = Box3::empty();
        for (int t : parts[k]) b.expand(tri_box(In, t));
        size.push_back({-b.diag() / o.diag, static_cast<int>(k)});
    }
    std::sort(size.begin(), size.end());
    if (size.size() > OpenShape::kMaxParts) size.resize(OpenShape::kMaxParts);
    for (size_t k = 0; k < size.size(); ++k) OpenShape::draw(In, parts[size[k].second], OpenShape::kPerPart, static_cast<int>(k), g, P);
    o.measure(P, ti, to, wo);
    struct Count { int all = 0, seen = 0, far[4] = {0, 0, 0, 0}; };
    std::vector<Count> c(size.size());
    for (const auto& x : P) {
        Count& q = c[x.part];
        q.all++;
        q.seen += x.seen;
        for (int k = 0; k < 4; ++k) q.far[k] += x.seen && x.dist > tol[k].second;
    }
    std::printf(",\"parts\":%zu", parts.size());
    for (int k = 0; k < 4; ++k) {       // the largest part that loses half or more of what is seen of it, and the number of such parts
        double ext = 0.0;
        int count = 0;
        for (size_t i = 0; i < c.size(); ++i)
            if (c[i].seen >= 10 && 2 * c[i].far[k] >= c[i].seen) {
                ext = std::max(ext, -size[i].first);
                count++;
            }
        std::printf(",\"part_%s_ext\":%.4f,\"part_%s_count\":%d", tol[k].first, ext, tol[k].first, count);
    }

    // 2. surface of the result that the file does not have
    all.resize(Out.F.size());
    std::iota(all.begin(), all.end(), 0);
    OpenShape::draw(Out, all, OpenShape::kSurface, 0, g, R);
    o.measure(R, to, ti, wi);
    for (auto [n, t] : tol) std::printf(",\"new_%s\":%.5f,\"new_%s_ext\":%.4f", n, share(R, t, -1), n, o.largest_group(R, t, -1));

    // ... and which side of the file's surface lies behind it: the outer side (an empty space was closed) or the inner side (a solid was closed)
    auto outer_sides = [&](const Vec3& p, const Vec3* n) {      // share of the rays (into the half space against n) that first meet an outer side
        int hit = 0, outer = 0;
        for (const Vec3& d : o.dirs) {
            if (n && dot(d, *n) > -0.1) continue;
            int t = -1;
            if (!ti.ray_hits(p, d, &t)) continue;
            const Tri& f = In.F[t];
            hit++;
            outer += dot(cross(In.V[f.b] - In.V[f.a], In.V[f.c] - In.V[f.a]), d) < 0.0;
        }
        return hit ? outer / static_cast<double>(hit) : -1.0;
    };
    parallel_for(R.size(), 16, [&](size_t i, int) { R[i].front = R[i].seen && R[i].dist > 1e-3 && outer_sides(R[i].p - R[i].n * (1e-6 * o.diag), &R[i].n) > 0.5; });
    for (auto [n, t] : tol) std::printf(",\"new_outer_%s_ext\":%.4f", n, o.largest_group(R, t, -1, true));

    // 3. solid and empty space
    Box3 b = bi;
    b.expand(bo);
    std::vector<Vec3> q(OpenShape::kVolume);
    for (auto& p : q) {
        double x = g.next_unit(), y = g.next_unit(), z = g.next_unit();
        p = {b.lo[0] + x * (b.hi[0] - b.lo[0]), b.lo[1] + y * (b.hi[1] - b.lo[1]), b.lo[2] + z * (b.hi[2] - b.lo[2])};
    }
    std::vector<unsigned char> kind(q.size(), 0), outer(q.size(), 0);     // 1 solid in the result, 2 clearly solid in the file, 4 clearly empty, 8 unclear, 16 no way out in 60 of 64 directions, 32 near the surface
    parallel_for(q.size(), 16, [&](size_t i, int) {
        double w = std::fabs(wi.at(q[i]));
        bool r = std::fabs(wo.at(q[i])) >= 0.5;
        unsigned char k = static_cast<unsigned char>((r ? 1 : 0) | (w >= 0.75 ? 2 : w <= 0.25 ? 4 : 8));
        if (r != (w >= 0.75)) {
            int hit = 0;
            for (const Vec3& d : o.dirs) hit += ti.ray_hits(q[i], d);
            if (hit >= 60) k |= 16;
            if (ti.nearest_dist2(q[i]) < 0.005 * 0.005 * o.diag * o.diag) k |= 32;
            outer[i] = outer_sides(q[i], nullptr) > 0.5;
        }
        kind[i] = k;
    });
    size_t res = 0, sol = 0, hollow = 0, open = 0, closed = 0, unclear = 0, against = 0;
    for (size_t i = 0; i < kind.size(); ++i) {
        unsigned char k = kind[i];
        res += k & 1;
        sol += (k & 2) != 0;
        if (k & 32) continue;
        hollow += (k & 2) && !(k & 1);
        open += (k & 1) && (k & 4) && !(k & 16);
        closed += (k & 1) && (k & 4) && (k & 16);
        unclear += (k & 1) && (k & 8);
        against += (k & 1) && !(k & 2) && outer[i];
    }
    double nr = std::max<size_t>(1, res), ns = std::max<size_t>(1, sol);
    std::printf(",\"result_points\":%zu,\"solid_points\":%zu,\"hollowed\":%.5f,\"filled_open\":%.5f,\"filled_closed\":%.5f,\"filled_unclear\":%.5f,\"filled_outer\":%.5f}\n", res, sol, hollow / ns, open / nr, closed / nr, unclear / nr, against / nr);
    return 0;
}
