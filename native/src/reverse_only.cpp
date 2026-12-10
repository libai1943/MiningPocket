#include "../include/core.hpp"
namespace mp {
namespace {
// Every interface has zero curvature and every executable primitive is reverse.
// Gear and cusp choices therefore do not belong to this search's state space.
struct ReverseNode {
    Pose q;
    int parent = -1;
    Path move;
    double g = 0;
};
struct ReverseEntry {
    double f;
    int id;
    std::uint64_t seq;
};
struct ReverseGreater {
    bool operator()(const ReverseEntry &a, const ReverseEntry &b) const {
        return a.f > b.f || (a.f == b.f && a.seq > b.seq);
    }
};
std::string reverseKey(Pose q) {
    int ang = int(std::llround(q.t / (5 * pi / 180))) % 72;
    if (ang < 0)
        ang += 72;
    return std::to_string(std::llround(q.x)) + "," + std::to_string(std::llround(q.y)) +
           "," + std::to_string(ang);
}
Path reverseTrace(const std::vector<ReverseNode> &nodes, int id) {
    std::vector<int> ids;
    while (nodes[id].parent >= 0) {
        ids.push_back(id);
        id = nodes[id].parent;
    }
    Path p;
    for (auto it = ids.rbegin(); it != ids.rend(); ++it)
        p = cat(std::move(p), nodes[*it].move);
    return p;
}
bool reverseClosure(const Scene &s, World &w, const Options &o, Pose q, Pose a,
                    const Path &pre, Result &r) {
    Scope scope(pre.empty() ? "zero_direct" : "zero_search_closure");
    auto candidates = connect(a, q, {s.truck.R, 1.3 * s.truck.R, 1.7 * s.truck.R}, {4, 8});
    int accepted = 0;
    for (const auto &p : candidates) {
        deadline();
        Path exec = invert(p);
        if (!w.check(q, exec, 0, true))
            continue;
        Path all = cat(cat(pre, exec), Path{{s.tail, 0, 0, -1}});
        if (accept(s, w, all, r, pre.empty() ? "I-direct" : "I-reverse-search", true)) {
            if (++accepted >= o.zeroCandidates || o.diagnosticFirstOnly)
                break;
        }
    }
    return r.success;
}
struct ReverseDeadline {
    double saved;
    explicit ReverseDeadline(double seconds) : saved(ctx ? ctx->stopAt : inf) {
        if (ctx)
            ctx->stopAt = std::min(saved, ctx->elapsed() + seconds);
    }
    ~ReverseDeadline() {
        if (ctx)
            ctx->stopAt = saved;
    }
};
} // namespace

bool reverseOnly(const Scene &s, World &w, const Options &o, double searchSeconds, Result &r) {
    Scope scope("zero_branch");
    const Pose a = advance(s.goal, {s.tail, 0, 0, 1});
    try {
        if (reverseClosure(s, w, o, s.start, a, {}, r))
            return true;
    } catch (Timeout &) {
        if (!r.success)
            throw;
        return true;
    }
    if (searchSeconds <= 0)
        return false;
    ReverseDeadline limit(searchSeconds);
    try {
        Scope searchScope("zero_search");
        Grid grid(w, a);
        std::vector<ReverseNode> nodes(1);
        nodes[0].q = s.start;
        std::priority_queue<ReverseEntry, std::vector<ReverseEntry>, ReverseGreater> heap;
        std::uint64_t seq = 0;
        heap.push({distance(s.start, a), 0, seq++});
        std::unordered_map<std::string, double> seen;
        seen[reverseKey(s.start)] = 0;
        while (!heap.empty() && nodes.size() < size_t(o.maxNodes)) {
            deadline();
            int id = heap.top().id;
            heap.pop();
            ReverseNode n = nodes[id];
            if (seen[reverseKey(n.q)] < n.g - 1e-8)
                continue;
            ++r.expanded;
            // The root's complete direct catalogue was already considered above.
            if (r.expanded % 10 == 0 &&
                reverseClosure(s, w, o, n.q, a, reverseTrace(nodes, id), r))
                return true;
            for (double len : {4., 8., 12.})
                for (double side : {-1., -.5, 0., .5, 1.}) {
                    deadline();
                    Path p = side == 0 ? Path{{len, 0, 0, -1}}
                                       : prefix(-1, side < 0 ? -1 : 1, len,
                                                s.truck.R / std::abs(side));
                    Pose q = endpoint(n.q, p);
                    double g = n.g + 1.35 * len;
                    std::string k = reverseKey(q);
                    auto it = seen.find(k);
                    if (it != seen.end() && it->second <= g + 1e-8)
                        continue;
                    if (!w.check(n.q, p, 0, true))
                        continue;
                    double h = std::max({distance(q, a),
                                         s.truck.R * std::abs(wrap(q.t - a.t)), grid.at(q, a)});
                    int idx = int(nodes.size());
                    nodes.push_back({q, id, p, g});
                    seen[k] = g;
                    heap.push({g + h, idx, seq++});
                }
        }
    } catch (Timeout &) {
        r.reason = r.success ? "budget_with_incumbent" : "branch_I_budget";
    }
    return r.success;
}
} // namespace mp
