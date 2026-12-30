// Second version of the check for files without a known answer (#3248): two questions, is the outside right and did the inside change. No random points, distances with
// bounds, and every size is a share of the diagonal of the object that a place belongs to. Included by judge_autorepair.cpp after judge_open.h; judge_bounds.py gives the verdict.
// An object is a set of parts whose boxes overlap. A place is a connected set of surface (or space) beyond the tolerance of 0.5 %.

// The part of a surface that lies farther than a tolerance from another one, with bounds in place of random points: a piece whose centre has the distance d and whose corners
// lie within r of it is near if d + r <= tol and far if d - r > tol, because the distance changes by no more than the way. Everything else is halved until r < tol / 2.
// That rest counts by its centre and its area is reported (`open`).
struct Piece {
    Vec3 p, n;
    double r = 0.0, area = 0.0;
    int tri = 0;
    bool seen = false, inside = false, front = false;
};

struct FarSurface {
    std::vector<Piece> far;
    double area = 0.0, open = 0.0;
};

static FarSurface far_surface(const Mesh& M, const std::vector<int>& tids, const TriBvh& other, double tol, double diag) {
    struct Local { std::vector<Piece> far; double area = 0.0, open = 0.0; };
    std::vector<Local> part(tids.size() / 256 + 1);
    parallel_for(part.size(), 1, [&](size_t w, int) {
        Local& l = part[w];
        std::vector<std::array<Vec3, 3>> stack;
        for (size_t k = w * 256; k < std::min(tids.size(), (w + 1) * 256); ++k) {
            const int t = tids[k];
            stack.push_back({M.V[M.F[t].a], M.V[M.F[t].b], M.V[M.F[t].c]});
            while (!stack.empty()) {
                std::array<Vec3, 3> q = stack.back();
                stack.pop_back();
                Vec3 c = (q[0] + q[1] + q[2]) * (1.0 / 3.0), n = cross(q[1] - q[0], q[2] - q[0]);
                double r = std::max({norm(q[0] - c), norm(q[1] - c), norm(q[2] - c)}), d = std::sqrt(other.nearest_dist2(c)), a = 0.5 * norm(n);
                bool nearby = d + r <= tol, away = d - r > tol, small = r < 0.5 * tol;
                if (nearby || small || (away && r <= 0.005 * diag)) {
                    l.area += a;
                    if (!nearby && !away) l.open += a;
                    if (away || (!nearby && d > tol)) {
                        Piece x;
                        x.p = c;
                        x.n = a > 0.0 ? n * (0.5 / a) : Vec3{0.0, 0.0, 0.0};
                        x.r = r;
                        x.area = a;
                        x.tri = t;
                        l.far.push_back(x);
                    }
                    continue;
                }
                int e = 0;
                for (int i = 1; i < 3; ++i)
                    if (norm2(q[(i + 1) % 3] - q[i]) > norm2(q[(e + 1) % 3] - q[e])) e = i;
                Vec3 m = (q[e] + q[(e + 1) % 3]) * 0.5;
                stack.push_back({q[e], m, q[(e + 2) % 3]});
                stack.push_back({m, q[(e + 1) % 3], q[(e + 2) % 3]});
            }
        }
    });
    FarSurface f;
    for (Local& l : part) {
        f.far.insert(f.far.end(), l.far.begin(), l.far.end());
        f.area += l.area;
        f.open += l.open;
    }
    return f;
}

// groups of pieces that touch; returns for every group its diagonal, area and pieces
struct Place {
    double size = 0.0, area = 0.0;
    std::vector<int> pieces;
};

static std::vector<Place> places_of(const std::vector<Piece>& P, const std::vector<int>& use, double diag) {
    double cell = 0.0101 * diag;        // (twice the largest radius)
    std::map<std::tuple<long, long, long>, std::vector<int>> grid;
    auto key = [&](const Vec3& p) { return std::make_tuple(std::lround(std::floor(p.x / cell)), std::lround(std::floor(p.y / cell)), std::lround(std::floor(p.z / cell))); };
    for (int i : use) grid[key(P[i].p)].push_back(i);
    std::vector<Place> out;
    std::vector<char> done(P.size(), 0);
    for (int i : use) {
        if (done[i]) continue;
        Place g;
        g.pieces.push_back(i);
        done[i] = 1;
        Vec3 lo = P[i].p, hi = P[i].p;
        for (size_t at = 0; at < g.pieces.size(); ++at) {
            const Piece& a = P[g.pieces[at]];
            g.area += a.area;
            lo = {std::min(lo.x, a.p.x - a.r), std::min(lo.y, a.p.y - a.r), std::min(lo.z, a.p.z - a.r)};
            hi = {std::max(hi.x, a.p.x + a.r), std::max(hi.y, a.p.y + a.r), std::max(hi.z, a.p.z + a.r)};
            auto [x, y, z] = key(a.p);
            for (long u = x - 1; u <= x + 1; ++u)
                for (long v = y - 1; v <= y + 1; ++v)
                    for (long w = z - 1; w <= z + 1; ++w) {
                        auto it = grid.find({u, v, w});
                        if (it == grid.end()) continue;
                        std::vector<int> left;
                        for (int m : it->second) {
                            double reach = a.r + P[m].r;
                            if (done[m]) continue;
                            if (norm2(P[m].p - a.p) <= reach * reach) {
                                done[m] = 1;
                                g.pieces.push_back(m);
                            } else {
                                left.push_back(m);
                            }
                        }
                        it->second.swap(left);
                    }
        }
        g.size = norm(hi - lo) / diag;
        out.push_back(std::move(g));
    }
    return out;
}

static int run_bounds(const Mesh& In, const Mesh& Out) {
    constexpr double kTol = 0.005;
    constexpr int kCells = 80;      // of the grid for the inside, along the diagonal of an object
    if (In.F.empty() || Out.F.empty()) {
        std::printf("{\"error\":\"nothing to compare\"}\n");
        return 0;
    }
    Box3 all = Box3::empty();
    for (size_t t = 0; t < In.F.size(); ++t) all.expand(tri_box(In, static_cast<int>(t)));
    OpenShape o;
    o.diag = all.diag();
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

    // objects
    struct Object { Box3 box; std::vector<int> in, out; };
    std::vector<Object> obj;
    for (auto& p : parts_of(In, o.diag)) {
        Object x{Box3::empty(), p, {}};
        for (int t : p) x.box.expand(tri_box(In, t));
        obj.push_back(std::move(x));
    }
    for (bool again = true; again;) {
        again = false;
        for (size_t i = 0; i < obj.size(); ++i)
            for (size_t j = i + 1; j < obj.size();) {
                if (!obj[i].box.overlaps(obj[j].box)) {
                    ++j;
                    continue;
                }
                obj[i].box.expand(obj[j].box);
                obj[i].in.insert(obj[i].in.end(), obj[j].in.begin(), obj[j].in.end());
                obj[j] = std::move(obj.back());
                obj.pop_back();
                again = true;
            }
    }
    for (size_t t = 0; t < Out.F.size(); ++t) {       // a triangle of the result belongs to the object whose box is nearest, the smaller one if there are two
        const Tri& f = Out.F[t];
        Vec3 c = (Out.V[f.a] + Out.V[f.b] + Out.V[f.c]) * (1.0 / 3.0);
        size_t best = 0;
        std::pair<double, double> at{std::numeric_limits<double>::infinity(), 0.0};
        for (size_t i = 0; i < obj.size(); ++i) {
            std::pair<double, double> d{obj[i].box.dist2_point(c), obj[i].box.diag()};
            if (d < at) {
                at = d;
                best = i;
            }
        }
        obj[best].out.push_back(static_cast<int>(t));
    }

    auto outer_sides = [&](const Vec3& p, const Vec3& n) {      // share of the rays into the half space against n that first meet a side of the file that points outward
        int hit = 0, outer = 0, t = -1;
        for (const Vec3& d : o.dirs) {
            if (dot(d, n) > -0.1 || !ti.ray_hits(p, d, &t)) continue;
            const Tri& f = In.F[t];
            hit++;
            outer += dot(cross(In.V[f.b] - In.V[f.a], In.V[f.c] - In.V[f.a]), d) < 0.0;
        }
        return hit ? outer / static_cast<double>(hit) : 0.0;
    };
    auto look = [&](std::vector<Piece>& P, const TriBvh& own) {
        parallel_for(P.size(), 16, [&](size_t i, int) {
            Piece& x = P[i];
            for (const Vec3& d : o.dirs) {
                double k = dot(d, x.n);
                if (std::fabs(k) < 0.02 || own.ray_hits(x.p + x.n * ((k > 0 ? 1e-6 : -1e-6) * o.diag), d)) continue;
                x.seen = true;
                if (k > 0) {
                    x.front = true;
                    break;
                }
            }
        });
    };

    // 1. how much of the surface that can be seen points outward
    double seen = 0.0, front = 0.0;
    {
        std::vector<Piece> P(In.F.size());
        for (size_t t = 0; t < In.F.size(); ++t) {
            const Tri& f = In.F[t];
            Vec3 n = cross(In.V[f.b] - In.V[f.a], In.V[f.c] - In.V[f.a]);
            P[t].area = 0.5 * norm(n);
            P[t].p = (In.V[f.a] + In.V[f.b] + In.V[f.c]) * (1.0 / 3.0);
            if (P[t].area > 0.0) P[t].n = n * (0.5 / P[t].area);
        }
        look(P, ti);
        for (const Piece& x : P) {
            seen += x.seen ? x.area : 0.0;
            front += x.front ? x.area : 0.0;
        }
    }

    double lost = 0.0, buried = 0.0, lid = 0.0, added = 0.0, emptied = 0.0, filled = 0.0, open = 0.0, area = 0.0;
    size_t pieces = 0;
    for (const Object& x : obj) {
        const double d = x.box.diag();
        if (!(d > 1e-4 * o.diag)) continue;
        // 2., 4. surface of the file, 3. surface of the result
        FarSurface f = far_surface(In, x.in, to, kTol * d, d), h = far_surface(Out, x.out, ti, kTol * d, d);
        look(f.far, ti);
        look(h.far, to);
        open += f.open + h.open;
        area += f.area + h.area;
        pieces += f.far.size() + h.far.size();
        parallel_for(f.far.size(), 16, [&](size_t i, int) { if (f.far[i].seen) f.far[i].inside = std::fabs(wo.at(f.far[i].p)) >= 0.5; });
        parallel_for(h.far.size(), 16, [&](size_t i, int) { h.far[i].front = h.far[i].seen && outer_sides(h.far[i].p - h.far[i].n * (1e-6 * o.diag), h.far[i].n) > 0.5; });
        auto top = [&](const std::vector<Piece>& P, auto ok) {
            std::vector<int> u;
            for (size_t i = 0; i < P.size(); ++i)
                if (P[i].seen && ok(P[i])) u.push_back(static_cast<int>(i));
            double best = 0.0;
            for (const Place& g : places_of(P, u, d)) best = std::max(best, g.size);
            return best;
        };
        lost = std::max(lost, top(f.far, [](const Piece& q) { return !q.inside; }));
        buried = std::max(buried, top(f.far, [](const Piece& q) { return q.inside && q.front; }));
        added = std::max(added, top(h.far, [](const Piece&) { return true; }));
        lid = std::max(lid, top(h.far, [](const Piece& q) { return q.front; }));

        // 5. space that the file says is clearly solid or clearly empty, and the result says the opposite
        const double c = d / kCells;
        int n[3];
        for (int k = 0; k < 3; ++k) n[k] = static_cast<int>((x.box.hi[k] - x.box.lo[k]) / c) + 3;
        std::vector<signed char> diff(static_cast<size_t>(n[0]) * n[1] * n[2], 0);
        parallel_for(diff.size(), 64, [&](size_t i, int) {
            int a = static_cast<int>(i % n[0]), b = static_cast<int>(i / n[0] % n[1]), e = static_cast<int>(i / n[0] / n[1]);
            Vec3 p{x.box.lo[0] + (a - 0.63) * c, x.box.lo[1] + (b - 0.59) * c, x.box.lo[2] + (e - 0.57) * c};
            double w = std::fabs(wi.at(p));
            bool solid = std::fabs(wo.at(p)) >= 0.5;
            if (solid ? w > 0.25 : w < 0.75) return;
            if (ti.nearest_dist2(p) > kTol * kTol * d * d) diff[i] = solid ? 1 : -1;
        });
        for (size_t s = 0; s < diff.size(); ++s) {
            if (!diff[s]) continue;
            const signed char kind = diff[s];
            std::vector<size_t> stack{s};
            diff[s] = 0;
            int lo[3] = {n[0], n[1], n[2]}, hi[3] = {-1, -1, -1};
            while (!stack.empty()) {
                size_t i = stack.back();
                stack.pop_back();
                int q[3] = {static_cast<int>(i % n[0]), static_cast<int>(i / n[0] % n[1]), static_cast<int>(i / n[0] / n[1])};
                size_t step = 1;
                for (int k = 0; k < 3; ++k) {
                    lo[k] = std::min(lo[k], q[k]);
                    hi[k] = std::max(hi[k], q[k]);
                    for (int w = -1; w <= 1; w += 2)
                        if (q[k] + w >= 0 && q[k] + w < n[k] && diff[i + w * static_cast<long>(step)] == kind) {
                            diff[i + w * static_cast<long>(step)] = 0;
                            stack.push_back(i + w * static_cast<long>(step));
                        }
                    step *= n[k];
                }
            }
            Vec3 e{hi[0] - lo[0] + 1.0, hi[1] - lo[1] + 1.0, hi[2] - lo[2] + 1.0};
            double& m = kind > 0 ? filled : emptied;
            m = std::max(m, c * norm(e) / d);
        }
    }
    std::printf("{\"objects\":%zu,\"front\":%.5f,\"lost\":%.5f,\"buried\":%.5f,\"added\":%.5f,\"lid\":%.5f,\"emptied\":%.5f,\"filled\":%.5f,\"open\":%.5f,\"pieces\":%zu}\n", obj.size(), seen > 0.0 ? front / seen : 0.0, lost, buried, added, lid,
                emptied, filled, open / std::max(area, 1e-300), pieces);
    return 0;
}
