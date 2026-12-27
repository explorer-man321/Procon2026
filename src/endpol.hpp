// endPol (Params.endPol bit 1): end-of-day post-pass on a complete day plan (lists of actions), run on every candidate after the
// search and before the rollouts. Ideas from the open NAPROCK solvers (reports/naprock_prep/HOC_DOI_THU_CHI_TIET_20261215.md,
// group D), our own code:
//  D2 fill a patrol's final wait with one more spot (repeated over the rounds: Kabuto "terminal wait fill")
//  D1 end a vehicle's day elsewhere: from a cut after its last useful action, the fastest path to a spot or to another
//     vehicle's end cell, then wait; a patrol also together with a refueler (Kabuto "overnight")
//  D3 send a refueler that ends the day waiting to the end cells of one or two patrols (Sendai "supplier tail")
// Every trial is replayed by the exact simulator (the planner's board: strict fuel) and is kept only if today's new brands,
// brands and servings are each at least the input plan's. Trials are ranked by today's objective + wA x network A of the end
// state on days with two days after them. Without A: the last day runs only D2 (today's score must rise); the day before the
// last runs only D3 (patrol end cells unchanged, no patrol ends with less fuel, the summed squared fuel deficit falls).
#pragma once
#include "planner.hpp"
#include "mang_a.hpp"

namespace alpha {

struct EndPolStats {
    int sims = 0, valid = 0;
    int acc[3] = {0, 0, 0};  // accepted changes: D2 fill, D1 relocation, D3 refueler tail
    double dA = 0;           // summed A gain of the accepted changes (planner units)
};

struct EndPol {
    const Board& B;
    const DayInput& D;
    const History& H;
    const MangA* mA;     // null or !ok: no A today
    double wA;           // planner units per unit of A
    double wNB, wB, wS;  // today's weights: new match brand, brand, serving
    double margin;       // A gain (planner units) a change must bring when today's score does not rise
    int fillK;           // D2: nearest spots tried per patrol
    double tEnd;
    int S, n;
    bool lastDay, aDay;
    EndPolStats st;

    struct Tree { std::vector<int> pc, pd, tk, fu; };
    std::unordered_map<int, Tree> trees[2];
    std::unordered_map<std::string, double> aCache;

    EndPol(const Board& b, const DayInput& d, const History& h, const MangA* m, double wa, double wnb, double wb, double ws,
           double mg, int fk, double te)
        : B(b), D(d), H(h), mA(m), wA(wa), wNB(wnb), wB(wb), wS(ws), margin(mg), fillK(fk), tEnd(te) {
        S = D.steps; n = (int)D.agents.size();
        lastDay = D.day + 1 >= (int)B.daySteps.size();
        aDay = mA && mA->ok;
    }

    // ---- paths: Dijkstra from a cell, mode 0 lexicographic (ticks, fuel), mode 1 (fuel, ticks); costs of the departure cell
    const Tree& tree(int src, int m) {
        auto it = trees[m].find(src);
        if (it != trees[m].end()) return it->second;
        Tree& t = trees[m][src];
        const int N = B.N;
        t.pc.assign(N, -1); t.pd.assign(N, -1); t.tk.assign(N, INT_MAX); t.fu.assign(N, INT_MAX);
        std::vector<int64_t> key(N, INT64_MAX);
        typedef std::pair<int64_t, int> QE;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        key[src] = 0; t.tk[src] = 0; t.fu[src] = 0; pq.push({0, src});
        while (!pq.empty()) {
            auto [k, u] = pq.top(); pq.pop();
            if (k != key[u]) continue;
            const int st = Board::stepCost(B.cell[u], D.road[u]), fu = Board::fuelCost(B.cell[u]);
            const int64_t w = m == 0 ? (int64_t)st * 65536 + fu : (int64_t)fu * 65536 + st;
            for (int dd = 0; dd < 6; ++dd) {
                int q = B.nb[u][dd];
                if (q < 0 || k + w >= key[q]) continue;
                key[q] = k + w; t.pc[q] = u; t.pd[q] = dd; t.tk[q] = t.tk[u] + st; t.fu[q] = t.fu[u] + fu;
                pq.push({key[q], q});
            }
        }
        return t;
    }
    // directions of the mode-m path src -> dst, appended to out; false if unreachable
    bool pathTo(int src, int dst, int m, std::vector<int>& out, int& ticks) {
        const Tree& t = tree(src, m);
        if (t.tk[dst] == INT_MAX) return false;
        ticks = t.tk[dst];
        std::vector<int> rev;
        for (int c = dst; c != src; c = t.pc[c]) rev.push_back(t.pd[c]);
        out.insert(out.end(), rev.rbegin(), rev.rend());
        return true;
    }

    // ---- action timelines
    struct TL { std::vector<int> t0, t1, from, to; std::vector<char> mv; };
    void timeline(int i, const std::vector<int>& acts, TL& o) const {
        o = TL();
        int pos = D.agents[i].pos, t = 0;
        for (int c : acts) {
            if (c < 0) { o.t0.push_back(t); o.t1.push_back(t - c); o.from.push_back(pos); o.to.push_back(pos); o.mv.push_back(0); t -= c; continue; }
            int q = B.nb[pos][c];
            int cost = Board::stepCost(B.cell[pos], D.road[pos]);
            o.t0.push_back(t); o.t1.push_back(t + cost); o.from.push_back(pos); o.to.push_back(q); o.mv.push_back(1);
            t += cost; pos = q;
        }
    }
    // the actions up to tick tc (a wait across tc is cut; false inside a move); pos = the cell at tc
    static bool prefix(const std::vector<int>& acts, const TL& tl, int tc, std::vector<int>& out, int& pos, int startPos) {
        out.clear(); pos = startPos;
        for (size_t k = 0; k < acts.size(); ++k) {
            if (tl.t1[k] <= tc) { out.push_back(acts[k]); pos = tl.to[k]; continue; }
            if (tl.t0[k] < tc) {
                if (tl.mv[k]) return false;
                out.push_back(-(tc - tl.t0[k]));
                pos = tl.from[k];
            }
            break;
        }
        return true;
    }
    // start of the final wait (S if the plan ends on a move)
    static int finalWaitStart(const std::vector<int>& acts, const TL& tl, int S) {
        if (acts.empty()) return 0;
        return acts.back() < 0 ? tl.t0.back() : S;
    }
    static void padTo(std::vector<int>& a, int used, int S) { if (used < S) a.push_back(-(S - used)); }

    // ---- scoring
    double today(const DayResult& r) const { return wNB * r.newMatchBrands + wB * r.dayBrands + wS * r.dayServings; }
    double aVal(const DayResult& r) {
        if (!aDay) return 0;
        std::string k;
        k.reserve(r.endAgents.size() * 8 + 4);
        for (auto& a : r.endAgents) { k += std::to_string(a.pos); k += ','; k += std::to_string(a.fuel); k += ';'; }
        k += std::to_string(r.dayBrands);
        auto it = aCache.find(k);
        if (it != aCache.end()) return it->second;
        double v = mA->value(r.endAgents, r.dayBrands);
        v = std::isfinite(v) ? wA * v : 0;
        aCache[k] = v;
        return v;
    }
    static double defSq(const DayResult& r, int lim) {
        double s = 0;
        for (auto& a : r.endAgents) if (a.kind == PATROL) { double d = lim - a.fuel; s += d * d; }
        return s;
    }

    // ---- state of the pass
    std::vector<std::vector<int>> cur;
    DayResult curR, orig;
    double curT = 0, curA = 0;

    bool keepsToday(const DayResult& r) const {
        return r.newMatchBrands >= orig.newMatchBrands && r.dayBrands >= orig.dayBrands && r.dayServings >= orig.dayServings;
    }
    // trial plans of one change are compared with the current plan; the best one is applied by the caller
    struct Best { bool have = false; std::vector<std::vector<int>> acts; DayResult r; double gain = 0, T = 0, A = 0; };
    void consider(const std::vector<std::vector<int>>& acts, Best& bst, bool sendaiRule) {
        if (nowSec() >= tEnd) return;
        ++st.sims;
        DayResult r = simulateDay(B, D, acts, H);
        if (!r.valid) return;
        ++st.valid;
        if (!keepsToday(r)) return;
        double T = today(r), dT = T - curT, A = 0, gain;
        if (sendaiRule) {
            for (int i = 0; i < n; ++i)
                if (D.agents[i].kind == PATROL && (r.endAgents[i].pos != curR.endAgents[i].pos || r.endAgents[i].fuel < curR.endAgents[i].fuel))
                    return;
            if (dT < -1e-9) return;
            gain = dT + 1e-3 * (defSq(curR, B.fuelLimit) - defSq(r, B.fuelLimit));
            if (gain <= 1e-9) return;
        } else if (aDay) {
            A = aVal(r);
            gain = dT + (A - curA);
            if (gain <= (dT > 1e-9 ? 1e-9 : margin)) return;
        } else {
            gain = dT;
            if (gain <= 1e-9) return;
        }
        if (!bst.have || gain > bst.gain) { bst.have = true; bst.acts = acts; bst.r = r; bst.gain = gain; bst.T = T; bst.A = A; }
    }
    bool apply(Best& bst, int kind) {
        if (!bst.have) return false;
        st.acc[kind]++;
        if (aDay) st.dA += bst.A - curA;
        cur = std::move(bst.acts); curR = bst.r; curT = bst.T; curA = aDay ? bst.A : 0;
        return true;
    }

    // a trial: agent i's actions up to tc, then the mode-m path to goal, then wait. false if it does not fit
    bool tail(int i, int tc, int goal, int m, std::vector<int>& out, int* arrive = nullptr) {
        TL tl; timeline(i, cur[i], tl);
        int pos;
        if (!prefix(cur[i], tl, tc, out, pos, D.agents[i].pos)) return false;
        int tk = 0;
        if (goal != pos && !pathTo(pos, goal, m, out, tk)) return false;
        if (tc + tk > S) return false;
        if (arrive) *arrive = tc + tk;
        padTo(out, tc + tk, S);
        return true;
    }

    // D2: one more spot after the final wait of each patrol
    bool fill() {
        bool any = false;
        for (int i = 0; i < n && nowSec() < tEnd; ++i) {
            if (D.agents[i].kind != PATROL) continue;
            TL tl; timeline(i, cur[i], tl);
            int tw = finalWaitStart(cur[i], tl, S);
            if (tw >= S) continue;
            int pos = curR.endAgents[i].pos;
            std::vector<char> seen(B.spots.size(), 0);
            { int k = B.spotAt[D.agents[i].pos]; if (k >= 0) seen[k] = 1; }
            for (size_t q = 0; q < cur[i].size(); ++q) if (tl.mv[q]) { int k = B.spotAt[tl.to[q]]; if (k >= 0) seen[k] = 1; }
            const Tree& t0 = tree(pos, 0);
            std::vector<std::pair<int, int>> cs;
            for (size_t k = 0; k < B.spots.size(); ++k) {
                int c = B.spots[k].pos;
                if (seen[k] || B.spots[k].stock <= 0 || t0.tk[c] == INT_MAX || tw + t0.tk[c] > S) continue;
                cs.push_back({t0.tk[c], (int)k});
            }
            std::sort(cs.begin(), cs.end());
            if ((int)cs.size() > fillK) cs.resize(fillK);
            Best bst;
            for (auto& [tk, k] : cs) {
                for (int m = 0; m < 2; ++m) {
                    auto acts = cur;
                    if (!tail(i, tw, B.spots[k].pos, m, acts[i])) continue;
                    int before = st.valid;
                    consider(acts, bst, false);
                    if (st.valid > before) break;  // the fastest path was feasible: no need for the fuel-cheapest one
                }
            }
            any |= apply(bst, 0);
        }
        return any;
    }

    // D1: end the day elsewhere (alone, or a patrol together with a refueler)
    bool relocate() {
        bool any = false;
        std::vector<int> goals;
        for (auto& s : B.spots) goals.push_back(s.pos);
        for (auto& a : curR.endAgents) goals.push_back(a.pos);
        std::sort(goals.begin(), goals.end());
        goals.erase(std::unique(goals.begin(), goals.end()), goals.end());
        for (int i = 0; i < n && nowSec() < tEnd; ++i) {
            TL tl; timeline(i, cur[i], tl);
            std::vector<int> cuts;
            int tw = finalWaitStart(cur[i], tl, S);
            if (tw < S) cuts.push_back(tw);
            if (D.agents[i].kind == PATROL) {  // right after the last arrival at a spot
                for (int q = (int)cur[i].size() - 1; q >= 0; --q)
                    if (tl.mv[q] && B.spotAt[tl.to[q]] >= 0) { if (tl.t1[q] < tw) cuts.push_back(tl.t1[q]); break; }
            }
            if (S - 8 > 0) cuts.push_back(S - 8);
            std::sort(cuts.begin(), cuts.end(), std::greater<int>());  // latest first: fewer reachable goals, today kept more often
            cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());
            Best bst;
            const bool pat = D.agents[i].kind == PATROL;
            for (int tc : cuts) {
                for (int g : goals) {
                    if (nowSec() >= tEnd) break;
                    if (g == curR.endAgents[i].pos) continue;
                    for (int m = 0; m < (pat ? 2 : 1); ++m) {
                        auto acts = cur;
                        if (!tail(i, tc, g, m, acts[i])) break;
                        int before = st.valid;
                        consider(acts, bst, false);
                        if (st.valid > before) break;
                    }
                    if (!pat) continue;
                    for (int q = 0; q < n; ++q) {  // with a refueler from the start of its final wait
                        if (D.agents[q].kind != REFUEL || curR.endAgents[q].pos == g) continue;
                        TL tq; timeline(q, cur[q], tq);
                        int tr = finalWaitStart(cur[q], tq, S);
                        if (tr >= S) continue;
                        auto acts = cur;
                        if (!tail(i, tc, g, 0, acts[i]) || !tail(q, tr, g, 0, acts[q])) continue;
                        consider(acts, bst, false);
                    }
                }
            }
            any |= apply(bst, 1);
        }
        return any;
    }

    // D3: a refueler that ends the day waiting goes to the end cell of one patrol, or of two in turn (it waits for the first)
    bool refuelTail() {
        bool any = false;
        const bool sendai = !aDay;
        for (int q = 0; q < n && nowSec() < tEnd; ++q) {
            if (D.agents[q].kind != REFUEL) continue;
            TL tq; timeline(q, cur[q], tq);
            int tr = finalWaitStart(cur[q], tq, S);
            if (tr >= S) continue;
            std::vector<int> tg, arr;  // patrols short of fuel, their end cells' arrival ticks
            for (int i = 0; i < n; ++i) {
                if (D.agents[i].kind != PATROL || curR.endAgents[i].fuel >= B.fuelLimit) continue;
                if (curR.endAgents[i].pos == curR.endAgents[q].pos) continue;
                TL ti; timeline(i, cur[i], ti);
                tg.push_back(i); arr.push_back(std::max(1, finalWaitStart(cur[i], ti, S)));
            }
            Best bst;
            for (size_t a = 0; a < tg.size(); ++a) {
                for (int b = -1; b < (int)tg.size(); ++b) {
                    if (nowSec() >= tEnd) break;
                    if (b == (int)a) continue;
                    auto acts = cur;
                    int t1 = 0;
                    if (!tail(q, tr, curR.endAgents[tg[a]].pos, 0, acts[q], &t1)) continue;
                    if (b >= 0) {  // wait at the first patrol's end cell until it is there, then the second one
                        auto& v = acts[q];
                        if (!v.empty() && v.back() < 0) v.pop_back();
                        int dep = std::max(t1, arr[a]);
                        if (dep >= S) continue;
                        if (dep > t1) v.push_back(-(dep - t1));
                        int tk = 0;
                        if (!pathTo(curR.endAgents[tg[a]].pos, curR.endAgents[tg[b]].pos, 0, v, tk) || dep + tk > S) continue;
                        padTo(v, dep + tk, S);
                    }
                    consider(acts, bst, sendai);
                }
            }
            any |= apply(bst, 2);
        }
        return any;
    }

    // the planner's dusk fuel-shortfall penalty (Evaluator::evalInto) of an end state, with cell paths instead of key legs
    double termPen(const DayResult& r, const Params& P, bool fuelCap, int nextSteps) {
        if (nextSteps <= 0) return 0;
        const int lim = B.fuelLimit;
        const double need = std::min<double>(lim, nextSteps * P.fuelPerStep);
        double pen = 0;
        for (int i = 0; i < n; ++i) {
            if (D.agents[i].kind != PATROL) continue;
            const int pos = r.endAgents[i].pos, f0 = r.endAgents[i].fuel;
            int f = f0;
            for (int q = 0; q < n; ++q) if (D.agents[q].kind == REFUEL && r.endAgents[q].pos == pos) f = lim;
            const double sh = std::max(0.0, need - f) / std::max(1.0, need);
            double full = P.wFuelShort;
            if (P.fsMode == 1) full = P.wFuelShort / 100.0 * P.fsK * P.wServ * P.fsStepVal * nextSteps;
            double p = full * sh;
            if (fuelCap && p > 0) {
                int det = INT_MAX;
                const Tree& tf = tree(pos, 1);
                const Tree& tt = tree(pos, 0);
                for (int q = 0; q < n; ++q) {
                    if (D.agents[q].kind != REFUEL) continue;
                    const int c = r.endAgents[q].pos;
                    if (tf.fu[c] <= f0) det = std::min(det, tt.tk[c]);
                }
                if (det < INT_MAX) p = std::min(p, P.wServ * P.fuelDetourRate * det);
            }
            pen += p;
        }
        return pen;
    }

    // run the pass on (acts, res); returns true if the plan changed
    bool run(std::vector<std::vector<int>>& acts, DayResult& res, int rounds = 3) {
        cur = acts; curR = res; orig = res;
        curT = today(res); curA = aDay ? aVal(res) : 0;
        bool changed = false;
        for (int r = 0; r < rounds && nowSec() < tEnd; ++r) {
            bool imp = false;
            if (aDay || lastDay) imp |= fill();
            if (aDay) imp |= relocate();
            if (!lastDay) imp |= refuelTail();
            changed |= imp;
            if (!imp) break;
        }
        if (changed) { acts = cur; res = curR; }
        return changed;
    }
};

}  // namespace alpha
