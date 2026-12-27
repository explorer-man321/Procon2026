// Simulated-annealing / ALNS search over patrol spot sequences and refuel rendezvous (today only).
#pragma once
#include "planner.hpp"
#include "mang_a.hpp"

namespace alpha {

// M3 (SPEC_07): elite pool shared by the threads of one day search. Scores are base-objective scores (only base-objective
// threads push). Keeps the K best plans that differ by >= 3 (patrol, spot) day-0 visit pairs.
struct ElitePool {
    std::mutex mu;
    vector<Sol> sols;
    vector<double> sc;
    int K = 8;
    long pushes = 0, accepted = 0;
    static void visitSet(const Sol& s, int nS, vector<char>& m) {
        m.assign(s.pr.size() * (size_t)std::max(1, nS), 0);
        for (size_t i = 0; i < s.pr.size(); ++i)
            for (const WP& w : s.pr[i]) {
                if (w.key < nS) m[i * nS + w.key] = 1;
            }
    }
    static int dist(const vector<char>& a, const vector<char>& b) {
        int d = 0;
        for (size_t q = 0; q < a.size() && q < b.size(); ++q) d += a[q] != b[q];
        return d;
    }
    void push(const Sol& s, double score, int nS) {
        std::lock_guard<std::mutex> lk(mu);
        ++pushes;
        vector<char> ms, mo;
        visitSet(s, nS, ms);
        for (size_t q = 0; q < sols.size(); ++q) {
            visitSet(sols[q], nS, mo);
            if (dist(ms, mo) < 3) {
                if (score > sc[q] + 1e-9) { sols[q] = s; sc[q] = score; ++accepted; }
                return;
            }
        }
        if ((int)sols.size() < K) { sols.push_back(s); sc.push_back(score); ++accepted; return; }
        int w = 0;
        for (int q = 1; q < (int)sc.size(); ++q) if (sc[q] < sc[w]) w = q;
        if (score > sc[w] + 1e-9) { sols[w] = s; sc[w] = score; ++accepted; }
    }
    // a random member (or the one most different from `ref` when ref is given), false if empty
    bool pick(Rng& rng, Sol& out, const Sol* ref, int nS) {
        std::lock_guard<std::mutex> lk(mu);
        if (sols.empty()) return false;
        if (!ref) { out = sols[rng.nextInt(sols.size())]; return true; }
        vector<char> mr, mo;
        visitSet(*ref, nS, mr);
        int bq = 0, bd = -1;
        for (size_t q = 0; q < sols.size(); ++q) { visitSet(sols[q], nS, mo); int d = dist(mr, mo); if (d > bd) { bd = d; bq = q; } }
        out = sols[bq];
        return true;
    }
    bool pickBest(Sol& out, double& score) {
        std::lock_guard<std::mutex> lk(mu);
        if (sols.empty()) return false;
        int b = 0;
        for (int q = 1; q < (int)sc.size(); ++q) if (sc[q] > sc[b]) b = q;
        out = sols[b]; score = sc[b];
        return true;
    }
    bool pickTwo(Rng& rng, Sol& a, Sol& b) {
        std::lock_guard<std::mutex> lk(mu);
        if (sols.size() < 2) return false;
        int x = rng.nextInt(sols.size()), y = rng.nextInt(sols.size() - 1);
        if (y >= x) ++y;
        a = sols[x]; b = sols[y];
        return true;
    }
    double bestScore() {
        std::lock_guard<std::mutex> lk(mu);
        double b = -1e300;
        for (double v : sc) b = std::max(b, v);
        return b;
    }
};

struct Searcher {
    const Ctx& C;
    Evaluator E;
    Rng rng;
    Sol cur, best;
    EvalRes curR, bestR;
    long iters = 0, accepted = 0;
    // telemetry (ALPHA_STATS): counters only, no effect on the search
    static const int NMV = 17;  // insert remove relocate replace swap 2opt legvar insMeet remMeet refMove moveMeet oropt tail cover stop rescue station
    long mvTry[NMV] = {}, mvAcc[NMV] = {}, mvBest[NMV] = {};
    int lastMv = 0;
    double tBest = 0;
    bool telCurve = false;                       // record the anytime curve (time, brands, servings) of best
    vector<std::array<double, 3>> curve;
    void curvePoint(bool force) {
        if (!telCurve || !bestR.ok) return;
        double t = nowSec();
        if (!force && !curve.empty() && t - curve.back()[0] < 0.1) {
            if (curve.size() >= 2 && curve.back()[1] == bestR.brands && curve.back()[2] == bestR.serv) return;
            curve.back() = {t, (double)bestR.brands, (double)bestR.serv};  // keep the latest value inside a 0.1 s bin
            return;
        }
        curve.push_back({t, (double)bestR.brands, (double)bestR.serv});
    }
    static int mvCat(int mv) {
        return mv >= 106 ? 12 : mv >= 100 ? 11 : mv < 22 ? 0 : mv < 36 ? 1 : mv < 50 ? 2 : mv < 58 ? 3 : mv < 66 ? 4
             : mv < 72 ? 5 : mv < 76 ? 6 : mv < 86 ? 7 : mv < 92 ? 8 : mv < 96 ? 9 : 10;
    }

    Searcher(const Ctx& c, uint64_t seed) : C(c), E(&c), rng(seed) { cur = emptySol(); }

    // network A in the ALNS (aMode bit 2): rounds are accepted and the thread best kept by score + maW x A(end state);
    // the elite pool keeps the plain score
    const MangA* ma = nullptr;
    double maW = 0;
    long maN = 0;
    vector<Agent> maEnd;
    double aOf(const Sol& s, const EvalRes& r) {
        if (!ma || !r.ok) return 0;
        E.eval(s); E.endAgents(maEnd); ++maN;
        const double v = ma->value(maEnd, r.brands);
        return std::isfinite(v) ? maW * v : 0;
    }

    Sol emptySol() const {
        Sol s;
        s.pr.assign(C.nP, {});
        s.rr.assign(C.nR, {});
        return s;
    }

    // ---------- helpers ----------
    int keyBefore(const Sol& s, int i, int p) const {
        return p > 0 ? s.pr[i][p - 1].key : C.pStartKey[i];
    }
    int keyFrom(const Sol& s, int i, int p) const {
        return p < (int)s.pr[i].size() ? s.pr[i][p].key : -1;
    }
    int bestInsPos(const Sol& s, int i, int k, int lo, int hi, int* deltaOut = nullptr) {
        int bp = lo, bd = INT_MAX;
        for (int p = lo; p <= hi; ++p) {
            int a = keyBefore(s, i, p);
            int nx = keyFrom(s, i, p);
            int d = C.L(0, a, k).t + (nx >= 0 ? C.L(0, k, nx).t - C.L(0, a, nx).t : 0);
            if (d < bd) { bd = d; bp = p; }
        }
        if (deltaOut) *deltaOut = bd;
        return bp;
    }
    int matchedRef(const Sol& s, int i, int w) const {
        int r = s.pr[i][w].ref;
        if (r < 0) return -1;
        int ord = 0;
        for (int q = 0; q < w; ++q) if (s.pr[i][q].ref == r) ++ord;
        const auto& rr = s.rr[r];
        for (int j = 0; j < (int)rr.size(); ++j) if (rr[j].pat == i) { if (ord == 0) return j; --ord; }
        return -1;
    }
    void erasePatrolWP(Sol& s, int i, int w) {
        if (s.pr[i][w].ref >= 0) {
            int j = matchedRef(s, i, w);
            int r = s.pr[i][w].ref;
            if (j >= 0) s.rr[r].erase(s.rr[r].begin() + j);
        }
        s.pr[i].erase(s.pr[i].begin() + w);
    }
    int randWP(const vector<WP>& r) { return r.empty() ? -1 : rng.nextInt(r.size()); }
    // insert meeting: patrol i before index p at key k with refueler r.
    bool insertMeeting(Sol& s, const EvalRes& er, int i, int p, int k, int r, bool asNewWP) {
        int ord = 0;
        for (int q = 0; q < p; ++q) if (s.pr[i][q].ref == r) ++ord;
        const auto& rr = s.rr[r];
        int lo = 0, hi = rr.size();
        int seen = 0;
        for (int j = 0; j < (int)rr.size(); ++j) if (rr[j].pat == i) {
            if (seen == ord - 1) lo = j + 1;
            if (seen == ord) { hi = j; break; }
            ++seen;
        }
        if (lo > hi) return false;
        int tEst = 0;
        for (int q = 0; q < p && q < (int)s.pr[i].size(); ++q) {
            if (er.ok && i + 1 < (int)er.pOff.size() && er.pOff[i] + q < er.pOff[i + 1]) tEst = std::max(tEst, er.pArr[er.pOff[i] + q]);
        }
        int pos = hi;
        if (er.ok && r + 1 < (int)er.rOff.size())
            for (int j = lo; j < hi; ++j) {
                int fl = er.rOff[r] + j;
                if (fl < er.rOff[r + 1] && er.rArr[fl] >= 0 && er.rArr[fl] > tEst) { pos = j; break; }
            }
        s.rr[r].insert(s.rr[r].begin() + pos, RW{k, i, 0});
        if (asNewWP) s.pr[i].insert(s.pr[i].begin() + p, WP{k, r, 0});
        else s.pr[i][p].ref = r;
        return true;
    }


    // ---------- refueler stops = runs of consecutive waypoints of one refueler on the same key ----------
    // patrol waypoint index matched with refueler r's waypoint j (inverse of matchedRef), -1 if none
    int matchedPat(const Sol& s, int r, int j) const {
        int i = s.rr[r][j].pat;
        if (i < 0) return -1;
        int ord = 0;
        for (int q = 0; q < j; ++q) if (s.rr[r][q].pat == i) ++ord;
        for (int w = 0; w < (int)s.pr[i].size(); ++w)
            if (s.pr[i][w].ref == r) { if (ord == 0) return w; --ord; }
        return -1;
    }
    // a random day-0 stop [a, b] of refueler r with >= minPat meetings; false if none
    bool pickStop(const Sol& s, int r, int minPat, int& a, int& b) {
        int st[128][2], n = 0, e = (int)s.rr[r].size();
        const auto& rr = s.rr[r];
        for (int j = 0; j < e && n < 128;) {
            int k = j, np = 0;
            while (k + 1 < e && rr[k + 1].key == rr[j].key) ++k;
            for (int q = j; q <= k; ++q) if (rr[q].pat >= 0) ++np;
            if (np >= minPat) { st[n][0] = j; st[n][1] = k; ++n; }
            j = k + 1;
        }
        if (n == 0) return false;
        int x = rng.nextInt(n);
        a = st[x][0]; b = st[x][1];
        return true;
    }
    // move refueler r's waypoint j (and its patrol side) to key k; a meeting held at a spot keeps the spot visit half of the
    // time (the meeting becomes a new waypoint right before or after it, whichever detours less)
    void setMeetKey(Sol& s, int r, int j, int k) {
        int w = matchedPat(s, r, j);
        s.rr[r][j].key = k;
        if (w < 0) return;
        int i = s.rr[r][j].pat;
        auto& pr = s.pr[i];
        int old = pr[w].key;
        if (old == k) return;
        if (old < C.nS && rng.nextInt(2)) {
            int a = keyBefore(s, i, w), nx = keyFrom(s, i, w + 1);
            int dB = C.L(0, a, k).t + C.L(0, k, old).t - C.L(0, a, old).t;
            int dA = C.L(0, old, k).t + (nx >= 0 ? C.L(0, k, nx).t - C.L(0, old, nx).t : 0);
            pr[w].ref = -1;
            pr.insert(pr.begin() + (dB <= dA ? w : w + 1), WP{k, r, 0});
        } else pr[w].key = k;
    }
    // drop refueler r's meeting waypoint j and its patrol side (a spot visit stays as a plain visit)
    void dropMeetRW(Sol& s, int r, int j) {
        int w = matchedPat(s, r, j);
        if (w >= 0) {
            int i = s.rr[r][j].pat;
            if (s.pr[i][w].key < C.nS) s.pr[i][w].ref = -1;
            else s.pr[i].erase(s.pr[i].begin() + w);
        }
        s.rr[r].erase(s.rr[r].begin() + j);
    }
    // stop moves (stopMode 2): relocate a stop, merge two consecutive stops, split a patrol off a stop, attach a patrol to a stop
    bool stopMove(Sol& s) {
        const int nR = C.nR;
        int r = rng.nextInt(nR);
        auto& rr = s.rr[r];
        int kind = rng.nextInt(4), a, b;
        if (kind == 0) {  // relocate
            if (!pickStop(s, r, 1, a, b)) return false;
            int k, m = rng.nextInt(3);
            if (m == 0) k = rng.nextInt(C.K);
            else {
                int js[64], nj = 0;
                for (int q = a; q <= b && nj < 64; ++q) if (rr[q].pat >= 0) js[nj++] = q;
                int j = js[rng.nextInt(nj)], w = matchedPat(s, r, j);
                if (w < 0) return false;
                k = m == 1 ? keyBefore(s, rr[j].pat, w) : keyFrom(s, rr[j].pat, w + 1);
            }
            if (k < 0 || k == rr[a].key) return false;
            for (int q = a; q <= b; ++q) setMeetKey(s, r, q, k);
            return true;
        }
        if (kind == 1) {  // merge with the next stop
            if (!pickStop(s, r, 1, a, b)) return false;
            int e = (int)s.rr[r].size(), c = b + 1;
            if (c >= e) return false;
            while (c + 1 < e && rr[c + 1].key == rr[b + 1].key) ++c;
            bool first = rng.nextInt(2);
            int k = first ? rr[a].key : rr[b + 1].key;
            for (int q = first ? b + 1 : a; q <= (first ? c : b); ++q) setMeetKey(s, r, q, k);
            for (int q = c; q > a; --q) {  // a patrol met twice at the merged stop keeps its first meeting
                int i = rr[q].pat;
                if (i < 0) continue;
                bool dup = false;
                for (int x = a; x < q && !dup; ++x) dup = rr[x].pat == i;
                if (dup) dropMeetRW(s, r, q);
            }
            return true;
        }
        if (kind == 2) {  // split one patrol off a stop to a key next to its meeting, as a stop right before / after
            if (!pickStop(s, r, 2, a, b)) return false;
            int js[64], nj = 0;
            for (int q = a; q <= b && nj < 64; ++q) if (rr[q].pat >= 0) js[nj++] = q;
            int j = js[rng.nextInt(nj)];
            bool l2 = false;
            if (l2) {  // L2: the latest-arriving patrol of the stop is met on its way, after the others
                int bt = -1;
                for (int x = 0; x < nj; ++x) {
                    int w2 = matchedPat(s, r, js[x]), pi = rr[js[x]].pat;
                    if (w2 < 0 || curR.pOff.size() <= (size_t)pi + 1) continue;
                    int fl = curR.pOff[pi] + w2;
                    if (fl < curR.pOff[pi + 1] && curR.pArr[fl] > bt) { bt = curR.pArr[fl]; j = js[x]; }
                }
            }
            int i = rr[j].pat, w = matchedPat(s, r, j);
            if (w < 0) return false;
            for (int q = a; q <= b; ++q) if (q != j && rr[q].pat == i) return false;
            int k = (l2 || rng.nextInt(2)) ? keyBefore(s, i, w) : keyFrom(s, i, w + 1);
            if (k < 0 || k == rr[a].key) return false;
            RW x = rr[j];
            rr.erase(rr.begin() + j);
            int jj = l2 ? b : rng.nextInt(2) ? a : b;  // b = one past the stop's end after the erase
            rr.insert(rr.begin() + jj, x);
            setMeetKey(s, r, jj, k);
            return true;
        }
        // attach: a patrol not served at the stop gets a meeting there (half of the time it gives up another meeting first)
        if (!pickStop(s, r, 1, a, b)) return false;
        int i = rng.nextInt(C.nP);
        for (int q = a; q <= b; ++q) if (rr[q].pat == i) return false;
        int k = rr[a].key;
        if (rng.nextInt(2)) {
            int ms[64][2], nm = 0;
            for (int r2 = 0; r2 < nR; ++r2)
                for (int j = 0; j < (int)s.rr[r2].size() && nm < 64; ++j)
                    if (s.rr[r2][j].pat == i && !(r2 == r && j >= a && j <= b)) { ms[nm][0] = r2; ms[nm][1] = j; ++nm; }
            if (nm > 0) {
                int x = rng.nextInt(nm);
                if (ms[x][0] == r && ms[x][1] < a) { --a; --b; }
                dropMeetRW(s, ms[x][0], ms[x][1]);
            }
        }
        int jj = b + 1, ordB = 0;
        for (int q = 0; q < jj; ++q) if (rr[q].pat == i) ++ordB;
        auto& pr = s.pr[i];
        int lo = 0, hi = (int)s.pr[i].size(), seen = 0;
        for (int w = 0; w < (int)pr.size(); ++w)
            if (pr[w].ref == r) {
                if (seen == ordB - 1) lo = w + 1;
                if (seen == ordB) { hi = std::min(hi, w); break; }
                ++seen;
            }
        if (lo > hi) return false;
        int p = bestInsPos(s, i, k, lo, hi);
        pr.insert(pr.begin() + p, WP{k, r, 0});
        rr.insert(rr.begin() + jj, RW{k, i, 0});
        return true;
    }


    // station move (docs/THIET_KE_M2.md 7.1): consolidate 1-3 consecutive day-0 stops of a refueler into one station at the key
    // c minimizing  sum over the served patrols of d(prev_i, c) + d(c, next_i) - d(prev_i, next_i)  plus half the refueler's
    // own detour d(rPrev, c) + d(c, rNext) - d(rPrev, rNext)  (fastest legs; prev/next = the patrol's / refueler's neighbour
    // keys around the meeting); best key 2/3 of the time, else one of the 3 best. A patrol met twice keeps its first meeting.
    bool stationMove(Sol& s) {
        int r = rng.nextInt(C.nR);
        auto& rr = s.rr[r];
        int e = (int)s.rr[r].size();
        int st[128][2], n = 0;
        for (int j = 0; j < e && n < 128;) {
            int k = j;
            while (k + 1 < e && rr[k + 1].key == rr[j].key) ++k;
            st[n][0] = j; st[n][1] = k; ++n;
            j = k + 1;
        }
        if (n == 0) return false;
        int x = rng.nextInt(n), len = 1 + rng.nextInt(3);
        int a = st[x][0], b = st[std::min(n - 1, x + len - 1)][1];
        int pa[64], pn[64], np = 0;
        for (int q = a; q <= b && np < 64; ++q) {
            int i = rr[q].pat;
            if (i < 0) continue;
            int w = matchedPat(s, r, q);
            if (w < 0) continue;
            pa[np] = keyBefore(s, i, w); pn[np] = keyFrom(s, i, w + 1);
            ++np;
        }
        if (np == 0) return false;
        int rPrev = a > 0 ? rr[a - 1].key : C.rStartKey[r], rNext = b + 1 < e ? rr[b + 1].key : -1;
        int bk[3], bd[3], nb = 0;
        for (int k = 0; k < C.K; ++k) {
            long d = 0;
            for (int q = 0; q < np; ++q) {
                const Leg& l1 = C.L(0, pa[q], k);
                if (l1.t >= (1 << 20)) { d = LONG_MAX / 4; break; }
                d += l1.t + (pn[q] >= 0 ? C.L(0, k, pn[q]).t - C.L(0, pa[q], pn[q]).t : 0);
            }
            if (d >= LONG_MAX / 4) continue;
            const Leg& lr = C.L(0, rPrev, k);
            if (lr.t >= (1 << 20)) continue;
            d += (lr.t + (rNext >= 0 ? C.L(0, k, rNext).t - C.L(0, rPrev, rNext).t : 0)) / 2;
            int di = (int)std::min<long>(d, INT_MAX / 2);
            if (nb == 3 && di >= bd[2]) continue;
            int q = nb < 3 ? nb++ : 2;
            bk[q] = k; bd[q] = di;
            for (; q > 0 && bd[q] < bd[q - 1]; --q) { std::swap(bd[q], bd[q - 1]); std::swap(bk[q], bk[q - 1]); }
        }
        if (nb == 0) return false;
        int c = bk[rng.nextInt(3) ? 0 : rng.nextInt(nb)];
        bool changed = false;
        for (int q = b; q >= a; --q) if (rr[q].pat < 0 && rr[q].key != c) { rr.erase(rr.begin() + q); --b; changed = true; }
        for (int q = a; q <= b; ++q) if (rr[q].key != c) { setMeetKey(s, r, q, c); changed = true; }
        for (int q = b; q > a; --q) {  // a patrol met twice at the station keeps its first meeting
            int i = rr[q].pat;
            if (i < 0) continue;
            bool dup = false;
            for (int y = a; y < q && !dup; ++y) dup = rr[y].pat == i;
            if (dup) { dropMeetRW(s, r, q); changed = true; }
        }
        return changed;
    }

    // ---------- moves ----------
    bool mutate(Sol& s) {
        int nP = C.nP, nR = C.nR;
        if (nP == 0) return false;
        int mv = rng.nextInt(C.P.extraMoves ? 112 : 100);
        lastMv = mvCat(mv);
        if (nR > 0 && rng.nextInt(1000) < C.P.stopMv) { lastMv = 14; return stopMove(s); }
        if (C.P.stationMv > 0 && nR > 0 && rng.nextInt(1000) < C.P.stationMv) { lastMv = 16; return stationMove(s); }
        int i = rng.nextInt(nP);
        auto& r = s.pr[i];
        if (mv >= 100 && mv < 106) {  // or-opt: move a segment of 1-3 plain visits within the route
            int len = 1 + rng.nextInt(3);
            if ((int)r.size() < len + 1) return false;
            int a = rng.nextInt(r.size() - len + 1);
            for (int q = a; q < a + len; ++q) if (r[q].ref >= 0) return false;
            vector<WP> seg(r.begin() + a, r.begin() + a + len);
            r.erase(r.begin() + a, r.begin() + a + len);
            int lo = 0, hi = (int)s.pr[i].size();
            if (rng.nextInt(2)) std::reverse(seg.begin(), seg.end());
            // best position by delta of inserting the segment
            int bp = lo, bd = INT_MAX;
            for (int p = lo; p <= hi; ++p) {
                int x = keyBefore(s, i, p), nx = keyFrom(s, i, p);
                int d = C.L(0, x, seg.front().key).t + (nx >= 0 ? C.L(0, seg.back().key, nx).t - C.L(0, x, nx).t : 0);
                if (p == a) d += 1;  // discourage the identity move
                if (d < bd) { bd = d; bp = p; }
            }
            r.insert(r.begin() + bp, seg.begin(), seg.end());
            return true;
        } else if (mv >= 106) {  // exchange route tails between two patrols (day-0 parts, no meetings)
            int j = rng.nextInt(nP);
            if (j == i) return false;
            auto& r2 = s.pr[j];
            int b1 = (int)s.pr[i].size(), b2 = (int)s.pr[j].size();
            int c1 = rng.nextInt(b1 + 1), c2 = rng.nextInt(b2 + 1);
            for (int q = c1; q < b1; ++q) if (r[q].ref >= 0) return false;
            for (int q = c2; q < b2; ++q) if (r2[q].ref >= 0) return false;
            vector<WP> t1(r.begin() + c1, r.begin() + b1), t2(r2.begin() + c2, r2.begin() + b2);
            if (t1.empty() && t2.empty()) return false;
            r.erase(r.begin() + c1, r.begin() + b1);
            r.insert(r.begin() + c1, t2.begin(), t2.end());
            r2.erase(r2.begin() + c2, r2.begin() + b2);
            r2.insert(r2.begin() + c2, t1.begin(), t1.end());
            return true;
        }
        if (mv >= 100) return false;
        if (mv < 22) {  // insert a spot
            int sp = rng.nextInt(C.nS);
            int lo = 0, hi = (int)s.pr[i].size();
            for (int q = lo; q < hi; ++q) if (r[q].key == sp) return false;
            int p = (rng.nextInt(4) == 0) ? lo + rng.nextInt(hi - lo + 1) : bestInsPos(s, i, sp, lo, hi);
            r.insert(r.begin() + p, WP{sp, -1, 0});
            return true;
        } else if (mv < 36) {  // remove a waypoint
            int w = randWP(r);
            if (w < 0) return false;
            erasePatrolWP(s, i, w);
            return true;
        } else if (mv < 50) {  // relocate a plain visit
            int w = randWP(r);
            if (w < 0 || r[w].ref >= 0) return false;
            WP x = r[w];
            r.erase(r.begin() + w);
            int j = rng.nextInt(nP);
            int lo = 0, hi = (int)s.pr[j].size();
            for (int q = lo; q < hi; ++q) if (s.pr[j][q].key == x.key) return true;  // pure removal
            int p = bestInsPos(s, j, x.key, lo, hi);
            s.pr[j].insert(s.pr[j].begin() + p, x);
            return true;
        } else if (mv < 58) {  // replace a visit by another spot (often same brand)
            int w = randWP(r);
            if (w < 0 || r[w].ref >= 0 || r[w].key >= C.nS) return false;
            int sp;
            if (rng.nextInt(2)) {
                int br = C.B->spots[r[w].key].brand;
                int cands[64], nc = 0;
                for (int q = 0; q < C.nS && nc < 64; ++q) if (q != r[w].key && C.B->spots[q].brand == br) cands[nc++] = q;
                if (nc == 0) return false;
                sp = cands[rng.nextInt(nc)];
            } else sp = rng.nextInt(C.nS);
            r[w].key = sp;
            return true;
        } else if (mv < 66) {  // swap two plain visits (any patrols)
            int j = rng.nextInt(nP);
            int a = randWP(r), b = randWP(s.pr[j]);
            if (a < 0 || b < 0) return false;
            if (r[a].ref >= 0 || s.pr[j][b].ref >= 0) return false;
            std::swap(r[a].key, s.pr[j][b].key);
            return true;
        } else if (mv < 72) {  // 2-opt within route (no meetings/breaks inside)
            if (r.size() < 3) return false;
            int a = rng.nextInt(r.size()), b = rng.nextInt(r.size());
            if (a > b) std::swap(a, b);
            if (b - a < 1) return false;
            for (int q = a; q <= b; ++q) if (r[q].ref >= 0) return false;
            std::reverse(r.begin() + a, r.begin() + b + 1);
            return true;
        } else if (mv < 76) {  // change leg variant (patrol or refueler)
            if (nR > 0 && rng.nextInt(4) == 0) {
                auto& rr = s.rr[rng.nextInt(nR)];
                if (rr.empty()) return false;
                int j = rng.nextInt(rr.size());
                rr[j].var = rng.nextInt(C.nv);
                return true;
            }
            int w = randWP(r);
            if (w < 0) return false;
            r[w].var = rng.nextInt(C.nv);
            return true;
        } else if (mv < 86) {  // insert meeting
            if (nR == 0) return false;
            int rf = rng.nextInt(nR);
            int p = rng.nextInt(r.size() + 1);
            int mode = rng.nextInt(3);
            if (mode == 0 && p < (int)r.size() && r[p].ref < 0)
                return insertMeeting(s, curR, i, p, r[p].key, rf, false);
            int k = (mode == 1) ? keyBefore(s, i, p) : rng.nextInt(C.K);
            return insertMeeting(s, curR, i, p, k, rf, true);
        } else if (mv < 92) {  // remove meeting
            int ms[256], nm = 0;
            for (int w = 0; w < (int)r.size() && nm < 256; ++w) if (r[w].ref >= 0) ms[nm++] = w;
            if (nm == 0) return false;
            int w = ms[rng.nextInt(nm)];
            int j = matchedRef(s, i, w);
            if (j >= 0) s.rr[r[w].ref].erase(s.rr[r[w].ref].begin() + j);
            if (rng.nextInt(2) || r[w].key >= C.nS) r.erase(r.begin() + w);
            else r[w].ref = -1;
            return true;
        } else if (mv < 96) {  // refueler free move add/remove
            if (nR == 0) return false;
            int rf = rng.nextInt(nR);
            auto& rr = s.rr[rf];
            if (rng.nextInt(2) && !rr.empty()) {
                int j = rng.nextInt(rr.size());
                if (rr[j].pat >= 0) return false;
                rr.erase(rr.begin() + j);
            } else {
                int j = rng.nextInt(rr.size() + 1);
                rr.insert(rr.begin() + j, RW{rng.nextInt(C.K), -1, 0});
            }
            return true;
        } else {  // move meeting location
            int ms[256], nm = 0;
            for (int w = 0; w < (int)r.size() && nm < 256; ++w) if (r[w].ref >= 0) ms[nm++] = w;
            if (nm == 0) return false;
            int w = ms[rng.nextInt(nm)];
            int j = matchedRef(s, i, w);
            int k = rng.nextInt(2) ? keyBefore(s, i, w) : rng.nextInt(C.K);
            r[w].key = k;
            if (j >= 0) s.rr[r[w].ref][j].key = k;
            return true;
        }
    }

    double deadline = 1e18;
    double lastRepair = -1e9;      // M1 telemetry / rate limit
    long nRepair = 0, nRepairWin = 0, nPull = 0;
    // publishing improving plans while annealing (day mode streams them to the server): called with the thread's best
    // at most every pubGap seconds, only when it improved since the last call
    std::function<void(const Sol&)> pub;
    double pubGap = 0.5, lastPub = 0;
    bool pubDirty = false;
    // with periodic publishing (pubGap > 0), plans at today's upper bound still go out at once (ubFreeze)
    std::function<void(const Sol&)> pubNow;
    bool nowDirty = false;

    // cheap constructive heuristic (no full evaluation): brand coverage first, then fill each patrol by
    // cheapest insertion under the step budget (fastest-path times, ignoring fuel)
    void fastGreedy() {
        int nP = C.nP, S = C.S;
        vector<vector<int>> rt(nP);
        vector<int> tm(nP, 0);
        auto routeTime = [&](int i) {
            int t = 0, a = C.pStartKey[i];
            for (int k : rt[i]) { t += C.L(0, a, k).t; a = k; }
            return t;
        };
        // start from current day-0 part of cur
        for (int i = 0; i < nP; ++i) {
            for (auto& w : cur.pr[i]) { if (w.ref < 0 && w.key < C.nS) rt[i].push_back(w.key); }
            tm[i] = routeTime(i);
        }
        auto bestIns = [&](int i, int k, int& pos) {
            int bd = INT_MAX; pos = 0;
            int a = C.pStartKey[i];
            for (int p = 0; p <= (int)rt[i].size(); ++p) {
                int d = C.L(0, a, k).t + (p < (int)rt[i].size() ? C.L(0, k, rt[i][p]).t - C.L(0, a, rt[i][p]).t : 0);
                if (d < bd) { bd = d; pos = p; }
                if (p < (int)rt[i].size()) a = rt[i][p];
            }
            return bd;
        };
        vector<char> brandCov(std::max(1, C.B->nBrands), 0);
        for (int i = 0; i < nP; ++i) {
            int sp = C.B->spotAt[C.keyCell[C.pStartKey[i]]];
            if (sp >= 0) brandCov[C.B->spots[sp].brand] = 1;
            for (int k : rt[i]) brandCov[C.B->spots[k].brand] = 1;
        }
        // phase A: cover brands (new-to-match brands first)
        for (int pass = 0; pass < 2; ++pass) {
            while (nowSec() < deadline) {
                int bd = INT_MAX, bi = -1, bk = -1, bp = 0;
                for (int k = 0; k < C.nS; ++k) {
                    int br = C.B->spots[k].brand;
                    if (brandCov[br]) continue;
                    if (pass == 0 && C.matchBrands[br]) continue;
                    for (int i = 0; i < nP; ++i) {
                        int p, d = bestIns(i, k, p);
                        if (tm[i] + d > S) continue;
                        if (d < bd) { bd = d; bi = i; bk = k; bp = p; }
                    }
                }
                if (bi < 0) break;
                rt[bi].insert(rt[bi].begin() + bp, bk);
                tm[bi] = routeTime(bi);
                brandCov[C.B->spots[bk].brand] = 1;
            }
        }
        // phase B: fill
        for (int i = 0; i < nP; ++i) {
            vector<char> in(C.nS, 0);
            for (int k : rt[i]) in[k] = 1;
            while (nowSec() < deadline) {
                int bd = INT_MAX, bk = -1, bp = 0;
                for (int k = 0; k < C.nS; ++k) {
                    if (in[k]) continue;
                    int p, d = bestIns(i, k, p);
                    if (tm[i] + d <= S && d < bd) { bd = d; bk = k; bp = p; }
                }
                if (bk < 0) break;
                rt[i].insert(rt[i].begin() + bp, bk);
                tm[i] += bd; in[bk] = 1;
            }
        }
        Sol s = emptySol();
        for (int i = 0; i < nP; ++i) {
            vector<WP> v;
            for (int k : rt[i]) v.push_back(WP{k, -1, 0});
            s.pr[i].insert(s.pr[i].begin(), v.begin(), v.end());
        }
        // keep the refuelers' and tomorrow parts of cur when they exist
        for (int r = 0; r < C.nR; ++r) {
            vector<RW> keep;
            for (auto& w : cur.rr[r]) if (w.pat < 0) keep.push_back(w);
            s.rr[r].insert(s.rr[r].begin(), keep.begin(), keep.end());
        }
        EvalRes r = E.eval(s);
        if (r.ok && (!curR.ok || r.score > curR.score)) { cur = s; curR = r; }
        if (canBest(r) && (!bestR.ok || r.score > bestR.score)) { best = s; bestR = r; }
    }






    // ---------- soft constraints (M1), feasible-only best, repair ----------
    bool canBest(const EvalRes& r) const { return r.ok && (!C.P.soft || r.feas); }
    static double viol(const EvalRes& r) { return r.fuelDef * 1000.0 + r.stepOver; }  // fuel first, then steps

    // Held-Karp on each run of 3..12 plain visits between refuel meetings of patrol i: order with the fewest fastest-path
    // steps from the key before the run to the meeting after it (open end if none)
    void hkReorder(Sol& u, int i) {
        auto& r = u.pr[i];
        const int b = (int)u.pr[i].size();
        thread_local vector<int> dp, par;
        int s = 0;
        while (s < b) {
            if (r[s].ref >= 0) { ++s; continue; }
            int e = s;
            while (e < b && r[e].ref < 0) ++e;
            const int n = e - s;
            if (n >= 3 && n <= 12) {
                const int a = keyBefore(u, i, s), z = (e < b) ? r[e].key : -1;
                const int full = 1 << n;
                dp.assign((size_t)full * n, INT_MAX / 2);
                par.assign((size_t)full * n, -1);
                for (int j = 0; j < n; ++j) dp[(size_t)(1 << j) * n + j] = C.L(0, a, r[s + j].key).t;
                for (int m = 1; m < full; ++m)
                    for (int j = 0; j < n; ++j) {
                        int v = dp[(size_t)m * n + j];
                        if (!(m >> j & 1) || v >= INT_MAX / 2) continue;
                        for (int k = 0; k < n; ++k) {
                            if (m >> k & 1) continue;
                            int nm = m | (1 << k), nv = v + C.L(0, r[s + j].key, r[s + k].key).t;
                            if (nv < dp[(size_t)nm * n + k]) { dp[(size_t)nm * n + k] = nv; par[(size_t)nm * n + k] = j; }
                        }
                    }
                int bj = 0, bv = INT_MAX;
                for (int j = 0; j < n; ++j) {
                    int v = dp[(size_t)(full - 1) * n + j] + (z >= 0 ? C.L(0, r[s + j].key, z).t : 0);
                    if (v < bv) { bv = v; bj = j; }
                }
                vector<WP> seg;
                for (int m = full - 1, j = bj; j >= 0;) { seg.push_back(r[s + j]); int pj = par[(size_t)m * n + j]; m ^= 1 << j; j = pj; }
                std::reverse(seg.begin(), seg.end());
                for (int q = 0; q < n; ++q) r[s + q] = seg[q];
            }
            s = e;
        }
    }
    // remove refueler r's waypoint j (a meeting also loses its patrol side: meeting-only waypoints go, visits stay)
    void eraseRefWP(Sol& u, int r, int j) {
        int pat = u.rr[r][j].pat;
        if (pat >= 0)
            for (int w = 0; w < (int)u.pr[pat].size(); ++w)
                if (u.pr[pat][w].ref == r && matchedRef(u, pat, w) == j) {
                    if (u.pr[pat][w].key >= C.nS) u.pr[pat].erase(u.pr[pat].begin() + w); else u.pr[pat][w].ref = -1;
                    break;
                }
        u.rr[r].erase(u.rr[r].begin() + j);
    }
    // make u feasible: Held-Karp on violating patrols, then repeatedly the change that lowers the violation most (a refuel
    // meeting before the first fuel deficit, dropping a visit of the violating patrol, dropping a refueler's last waypoint)
    EvalRes repair(Sol& u, double tEnd) {
        EvalRes r = E.eval(u);
        if (!r.ok || r.feas) return r;
        {
            Sol t = u;
            for (int i = 0; i < C.nP; ++i) if (r.negAt[i] >= 0 || r.overAt[i] >= 0) hkReorder(t, i);
            EvalRes q = E.eval(t);
            if (q.ok && (viol(q) < viol(r) || (viol(q) == viol(r) && q.score > r.score))) { u = t; r = q; }
        }
        for (int guard = 0; guard < 60 && r.ok && !r.feas && nowSec() < tEnd; ++guard) {
            int pi = -1;
            bool fuel = false;
            for (int i = 0; i < C.nP && pi < 0; ++i) if (r.negAt[i] >= 0) { pi = i; fuel = true; }
            for (int i = 0; i < C.nP && pi < 0; ++i) if (r.overAt[i] >= 0) pi = i;
            Sol bs; EvalRes br; bool found = false;
            double bv = viol(r) - 1e-9, bsc = -1e300;
            auto consider = [&](Sol& t) {
                EvalRes q = E.eval(t);
                if (!q.ok) return;
                double v = viol(q);
                if (v < bv - 1e-9 || (std::fabs(v - bv) <= 1e-9 && found && q.score > bsc)) { bv = v; bsc = q.score; bs = t; br = q; found = true; }
            };
            if (pi >= 0 && fuel && C.nR > 0) {
                int w = r.negAt[pi], lo = 0;
                for (int q = w - 1; q >= 0; --q) if (u.pr[pi][q].ref >= 0) { lo = q + 1; break; }
                for (int rf = 0; rf < C.nR; ++rf)
                    for (int q = lo; q <= w && q < (int)u.pr[pi].size(); ++q) {
                        Sol t = u;
                        if (insertMeeting(t, r, pi, q, keyBefore(t, pi, q), rf, true)) consider(t);
                        if (u.pr[pi][q].ref < 0) { Sol t2 = u; if (insertMeeting(t2, r, pi, q, t2.pr[pi][q].key, rf, false)) consider(t2); }
                    }
            }
            if (pi >= 0)
                for (int q = 0; q < (int)u.pr[pi].size(); ++q) {
                    if (u.pr[pi][q].ref >= 0) continue;
                    Sol t = u; erasePatrolWP(t, pi, q); consider(t);
                }
            for (int rf = 0; rf < C.nR; ++rf) {  // refueler overruns (or no patrol choice helped)
                int j = (int)u.rr[rf].size() - 1;
                if (j >= 0) { Sol t = u; eraseRefWP(t, rf, j); consider(t); }
            }
            if (!found) break;
            u = bs; r = br;
        }
        return r;
    }
    // soft mode: the thread must hold a feasible best before it publishes anything
    void ensureFeasibleBest(double tEnd) {
        if (!C.P.soft || bestR.ok) return;
        Sol t = cur;
        EvalRes r = repair(t, tEnd);
        if (r.ok && r.feas) { best = t; bestR = r; return; }
        Sol e = emptySol();
        EvalRes re = E.eval(e);
        if (re.ok && re.feas) { best = e; bestR = re; }
    }

    // greedy refuel meetings at one fixed key (station): insert WP{hub, r} as a new waypoint at the position that raises the
    // score most, while it does
    EvalRes stationMeet(Sol& u, int r, int hub, double tEnd) {
        EvalRes R = E.eval(u);
        for (int guard = 0; guard < 16 && R.ok && nowSec() < tEnd; ++guard) {
            double bsc = R.score; Sol bs; bool f = false;
            for (int i = 0; i < C.nP; ++i) {
                int b = (int)u.pr[i].size();
                for (int q = 0; q <= b; ++q) {
                    Sol t = u;
                    if (!insertMeeting(t, R, i, q, hub, r, true)) continue;
                    EvalRes r2 = E.eval(t);
                    if (r2.ok && r2.score > bsc + 1e-9) { bsc = r2.score; bs = t; f = true; }
                }
            }
            if (!f) break;
            u = bs; R = E.eval(u);
        }
        return R;
    }

    void setStart(const Sol& s) {
        EvalRes r = E.eval(s);
        if (!r.ok) return;
        if (canBest(r) && (!bestR.ok || r.score > bestR.score)) { best = s; bestR = r; }
        if (!curR.ok || r.score > curR.score) { cur = s; curR = r; }
    }

    // remove waypoints that were never executed (keeps breaks)
    void prune(Sol& s) {
        EvalRes r = E.eval(s);
        if (!r.ok) return;
        for (int i = C.nP - 1; i >= 0; --i)
            for (int w = (int)s.pr[i].size() - 1; w >= 0; --w)
                if (r.pArr[r.pOff[i] + w] < 0) {
                    Sol t = s;
                    erasePatrolWP(t, i, w);
                    EvalRes r2 = E.eval(t);
                    if (r2.ok && r2.score >= r.score - 1e-9) { s = t; r = r2; }
                }
    }

    // deterministic local search on best: or-opt (segments of 1-3 plain visits to any position of any patrol,
    // both orientations) and 2-opt within a route, first improvement, until no move improves or time is up

    // ---------- ALNS (M3, specs/SPEC_07_M3_ALNS.md) ----------
    ElitePool* pool = nullptr;  // base-objective threads when M3 is on (SA threads push, ALNS threads push and pull)
    bool poolDirty = false;
    double lastPoolPush = 0;
    // telemetry: per level (0 medium, 1 strong, 2 extreme) and per operator
    long m3It[3] = {}, m3Feas[3] = {}, m3Acc[3] = {}, m3Best[3] = {};
    long m3Spin = 0;
    long m3OpTry[11] = {}, m3OpBest[11] = {};
    long m3Pull = 0;
    double m3Time[3] = {};
    long m3PrN[3] = {}, m3PrRec[3] = {}, m3PrExc[3] = {};
    double m3PrMax[3] = {0, 0, 0};
    static int m3Level(int op) { return op <= 5 ? 0 : (op <= 7 || op == 10) ? 1 : 2; }
    static const int M3NOP = 11;

    struct Vis { int i, w, key; };
    void day0Visits(const Sol& s, vector<Vis>& v) const {
        v.clear();
        for (int i = 0; i < C.nP; ++i) {
            const int b = (int)s.pr[i].size();
            for (int w = 0; w < b; ++w) {
                const WP& x = s.pr[i][w];
                if (x.ref < 0 && x.key < C.nS) v.push_back({i, w, x.key});
            }
        }
    }
    void routeCentroid(const Sol& s, int i, double& x, double& y) const {
        const int W = std::max(1, C.B->W);
        int c = C.keyCell[C.pStartKey[i]];
        double sx = c % W, sy = c / W;
        int n = 1;
        for (const WP& w : s.pr[i]) {
            int cc = C.keyCell[w.key];
            sx += cc % W; sy += cc / W; ++n;
        }
        x = sx / n; y = sy / n;
    }

    // DESTROY (section 5). Plain day-0 visits only (D1-D6, P2) — refuel meetings stay as anchors; D7 also drops one
    // refueler's day-0 meetings. Removed spots go to `freed`. False when the operator does not apply.
    bool m3Destroy(Sol& u, const EvalRes& ur, int op, int level, vector<int>& freed) {
        vector<Vis> v;
        day0Visits(u, v);
        const int n = v.size();
        const Board& b = *C.B;
        auto qOf = [&]() {
            double lo = level == 0 ? C.P.m3QMin : C.P.m3QMax, hi = level == 0 ? C.P.m3QMax : C.P.m3QStrong;
            int q = (int)std::lround(n * (lo + (hi - lo) * rng.nextD()));
            return std::min(n, std::max(level == 0 ? 3 : 6, q));
        };
        vector<char> sel(n, 0);
        int cnt = 0;
        auto take = [&](int k) { if (!sel[k]) { sel[k] = 1; ++cnt; } };
        if (op != 7 && n == 0) return false;
        switch (op) {
        case 0: {  // random (control)
            int q = qOf();
            for (int g = 0; cnt < q && g < 8 * n; ++g) take(rng.nextInt(n));
            break;
        }
        case 1: {  // whole route of one patrol (+ nearest when short)
            int k0 = v[rng.nextInt(n)].i;
            double x0, y0;
            routeCentroid(u, k0, x0, y0);
            vector<std::pair<double, int>> ord;
            for (int i = 0; i < C.nP; ++i)
                if (i != k0) { double x, y; routeCentroid(u, i, x, y); ord.push_back({(x - x0) * (x - x0) + (y - y0) * (y - y0), i}); }
            std::sort(ord.begin(), ord.end());
            vector<char> pk(C.nP, 0);
            pk[k0] = 1;
            for (int k = 0; k < n; ++k) if (pk[v[k].i]) take(k);
            int q = qOf();
            for (size_t t = 0; t < ord.size() && cnt < q; ++t)
                for (int k = 0; k < n; ++k) if (v[k].i == ord[t].second) take(k);
            break;
        }
        case 2: {  // region: the q visits (any patrol) nearest to a random visited spot
            int c = v[rng.nextInt(n)].key, q = qOf();
            vector<std::pair<int, int>> ord;
            for (int k = 0; k < n; ++k) ord.push_back({std::min(C.L(0, c, v[k].key).t, 1 << 20) + rng.nextInt(3), k});
            std::sort(ord.begin(), ord.end());
            for (int t = 0; t < q; ++t) take(ord[t].second);
            break;
        }
        case 3: {  // brand: every visit of random brands
            int q = qOf();
            vector<int> brs;
            for (auto& x : v) brs.push_back(b.spots[x.key].brand);
            std::sort(brs.begin(), brs.end());
            brs.erase(std::unique(brs.begin(), brs.end()), brs.end());
            for (int t = (int)brs.size() - 1; t > 0; --t) std::swap(brs[t], brs[rng.nextInt(t + 1)]);
            for (int br : brs) {
                if (cnt >= q) break;
                for (int k = 0; k < n; ++k) if (b.spots[v[k].key].brand == br) take(k);
            }
            break;
        }
        case 4: {  // worst: lowest estimated contribution (value - steps saved), randomized (y^3)
            int q = qOf();
            vector<int> brCnt(std::max(1, b.nBrands), 0);
            for (auto& x : v) brCnt[b.spots[x.key].brand]++;
            vector<std::pair<double, int>> ord;
            for (int k = 0; k < n; ++k) {
                int a = keyBefore(u, v[k].i, v[k].w), nx = keyFrom(u, v[k].i, v[k].w + 1), key = v[k].key;
                double save = C.L(0, a, key).t + (nx >= 0 ? C.L(0, key, nx).t - C.L(0, a, nx).t : 0);
                int br = b.spots[key].brand;
                double val = brCnt[br] == 1 ? C.P.wBrand * (C.matchBrands[br] ? 1.0 : C.P.coverNew) : C.P.wServ;
                ord.push_back({val - save * C.P.fpStepServ * C.P.wServ, k});
            }
            std::sort(ord.begin(), ord.end());
            for (int g = 0; cnt < q && g < 8 * n; ++g) take(ord[(int)(std::pow(rng.nextD(), 3.0) * ord.size()) % ord.size()].second);
            break;
        }
        case 5: {  // related (Shaw): distance + other brand + arrival time difference to a seed visit
            int q = qOf(), s0 = rng.nextInt(n);
            auto arr = [&](int k) {
                if (!ur.ok || v[k].i + 1 >= (int)ur.pOff.size()) return 0;
                int f = ur.pOff[v[k].i] + v[k].w;
                return f < ur.pOff[v[k].i + 1] ? std::max(0, ur.pArr[f]) : 0;
            };
            int bs0 = b.spots[v[s0].key].brand, a0 = arr(s0);
            vector<std::pair<double, int>> ord;
            for (int k = 0; k < n; ++k)
                ord.push_back({std::min(C.L(0, v[s0].key, v[k].key).t, 1 << 20) + 15.0 * (b.spots[v[k].key].brand != bs0) +
                               0.5 * std::abs(arr(k) - a0) + rng.nextInt(3), k});
            std::sort(ord.begin(), ord.end());
            for (int t = 0; t < q; ++t) take(ord[t].second);
            break;
        }
        default: return false;
        }
        if (cnt == 0) return false;
        vector<Vis> del;
        for (int k = 0; k < n; ++k) if (sel[k]) { del.push_back(v[k]); freed.push_back(v[k].key); }
        std::sort(del.begin(), del.end(), [](const Vis& a, const Vis& c) { return a.i != c.i ? a.i < c.i : a.w > c.w; });
        for (auto& x : del) u.pr[x.i].erase(u.pr[x.i].begin() + x.w);
        return true;
    }

    // S station frame (op 10, strong): one refueler stops moving around and waits all day at one central key; every
    // patrol keeps its visits and gets its meetings re-inserted there greedily (stationMeet). Candidate hubs: the 10 keys
    // with the smallest summed fastest steps to all spots, plus the refueler's current meeting keys.
    vector<int> m3Hubs;
    bool m3Station(Sol& u, double tEnd) {
        if (C.nR == 0) return false;
        if (m3Hubs.empty()) {
            vector<std::pair<double, int>> hk;
            for (int k = 0; k < C.K; ++k) {
                double sum = 0;
                for (int sp = 0; sp < C.nS; ++sp) sum += std::min(C.L(0, k, sp).t, 1 << 16);
                hk.push_back({sum, k});
            }
            std::sort(hk.begin(), hk.end());
            for (int q = 0; q < 10 && q < (int)hk.size(); ++q) m3Hubs.push_back(hk[q].second);
        }
        int r = rng.nextInt(C.nR);
        vector<int> cand = m3Hubs;
        for (int j = 0; j < (int)u.rr[r].size(); ++j) if (u.rr[r][j].pat >= 0) cand.push_back(u.rr[r][j].key);
        int hub = cand[rng.nextInt(cand.size())];
        u.rr[r].erase(u.rr[r].begin(), u.rr[r].begin() + (int)u.rr[r].size());
        for (int i = 0; i < C.nP; ++i) {
            int bI = (int)u.pr[i].size();
            for (int w = bI - 1; w >= 0; --w) {
                if (u.pr[i][w].ref != r) continue;
                if (u.pr[i][w].key >= C.nS) u.pr[i].erase(u.pr[i].begin() + w); else u.pr[i][w].ref = -1;
            }
        }
        u.rr[r].insert(u.rr[r].begin(), RW{hub, -1, 0});
        stationMeet(u, r, hub, tEnd);
        return true;
    }


    // X crossover: two pool plans; a random line through the spots' centroid; each patrol takes its day-0 route from the
    // parent of its side (route centroid in A); the majority parent is the base (its refuelers kept), routes taken from the
    // other parent lose their meetings (repair adds new ones)
    bool m3Cross(Sol& u) {
        Sol A, Bs;
        if (!pool || !pool->pickTwo(rng, A, Bs)) return false;
        if ((int)A.pr.size() != C.nP || (int)Bs.pr.size() != C.nP || (int)A.rr.size() != C.nR || (int)Bs.rr.size() != C.nR) return false;
        const int W = std::max(1, C.B->W);
        double cx = 0, cy = 0;
        for (int sp = 0; sp < C.nS; ++sp) { int c = C.B->spots[sp].pos; cx += c % W; cy += c / W; }
        cx /= std::max(1, C.nS); cy /= std::max(1, C.nS);
        double th = rng.nextD() * 6.283185307179586, ct = std::cos(th), st = std::sin(th);
        vector<char> side(C.nP, 0);
        int nA = 0;
        for (int i = 0; i < C.nP; ++i) {
            double x, y;
            routeCentroid(A, i, x, y);
            side[i] = ((x - cx) * ct + (y - cy) * st) >= 0;
            nA += side[i];
        }
        if (nA == 0 || nA == C.nP) return false;
        const bool baseA = nA * 2 >= C.nP;
        u = baseA ? A : Bs;
        const Sol& Q = baseA ? Bs : A;
        for (int i = 0; i < C.nP; ++i) {
            bool fromQ = baseA ? !side[i] : side[i];
            if (!fromQ) continue;
            for (int r = 0; r < C.nR; ++r)
                for (int j = (int)u.rr[r].size() - 1; j >= 0; --j) if (u.rr[r][j].pat == i) u.rr[r].erase(u.rr[r].begin() + j);
            vector<WP> nr;
            for (const WP& x : Q.pr[i]) {
                if (x.ref >= 0) { if (x.key < C.nS) nr.push_back(WP{x.key, -1, x.var}); }
                else nr.push_back(x);
            }
            u.pr[i] = nr;
        }
        return true;
    }

    // ---- REPAIR (section 6) ----
    // value of patrol i visiting spot sp today, given the coverage of the last E.eval (E.cnt) and patrol memberships
    double m3Val(int sp, int i, const vector<char>& brToday, const vector<char>& inPat) const {
        if (inPat[(size_t)i * C.nS + sp]) return 0;
        const Spot& s = C.B->spots[sp];
        if (s.stock <= 0) return 0;
        double v = 0;
        if (!brToday[s.brand]) v += C.P.wBrand * (C.matchBrands[s.brand] ? 1.0 : C.P.coverNew);
        if (E.cnt[sp] < s.stock) v += C.P.wServ;
        return v;
    }
    void m3Cover(const Sol& u, vector<char>& brToday, vector<char>& inPat) {  // call right after E.eval(u)
        brToday.assign(std::max(1, C.B->nBrands), 0);
        for (int q = 0; q < C.nS; ++q) if (E.cnt[q] > 0) brToday[C.B->spots[q].brand] = 1;
        inPat.assign((size_t)C.nP * std::max(1, C.nS), 0);
        for (int i = 0; i < C.nP; ++i) {
            const int b = (int)u.pr[i].size();
            for (int w = 0; w < b; ++w) if (u.pr[i][w].key < C.nS) inPat[(size_t)i * C.nS + u.pr[i][w].key] = 1;
        }
    }
    struct InsC { double key; int sp, i, p; };
    // cheapest-insertion candidates (fastest-path step delta, no simulation), ranked by step cost minus value; top m
    void m3Cands(const Sol& u, const vector<int>& spots, int m, vector<InsC>& out) {
        E.eval(u);
        vector<char> brToday, inPat;
        m3Cover(u, brToday, inPat);
        out.clear();
        for (int sp : spots)
            for (int i = 0; i < C.nP; ++i) {
                double val = m3Val(sp, i, brToday, inPat);
                if (val <= 0) continue;
                int lo = 0, hi = (int)u.pr[i].size(), d;
                int p = bestInsPos(u, i, sp, lo, hi, &d);
                if (d >= (1 << 19)) continue;
                out.push_back({d * C.P.fpStepServ * C.P.wServ - val + 0.3 * C.P.wServ * rng.nextD(), sp, i, p});
            }
        if ((int)out.size() > m) {
            std::partial_sort(out.begin(), out.begin() + m, out.end(), [](const InsC& a, const InsC& b) { return a.key < b.key; });
            out.resize(m);
        } else std::sort(out.begin(), out.end(), [](const InsC& a, const InsC& b) { return a.key < b.key; });
    }
    // insert spot sp into patrol i at p; when the result lacks fuel, also try a refuel meeting at up to 4 positions before
    // the new visit (after the patrol's previous meeting) with each refueler. Best feasible-first result -> (out, outR)
    bool m3InsertFuel(const Sol& u, int sp, int i, int p, Sol& out, EvalRes& outR) {
        Sol t = u;
        t.pr[i].insert(t.pr[i].begin() + p, WP{sp, -1, 0});
        EvalRes r = E.eval(t);
        if (!r.ok) return false;
        out = t; outR = r;
        if (r.feas || C.nR == 0) return true;
        int lo = 0;
        for (int q = p - 1; q >= 0; --q) if (t.pr[i][q].ref >= 0) { lo = q + 1; break; }
        for (int rf = 0; rf < C.nR; ++rf)
            for (int q = std::max(lo, p - 3); q <= p; ++q) {
                Sol t2 = t;
                if (!insertMeeting(t2, r, i, q, keyBefore(t2, i, q), rf, true)) continue;
                EvalRes r2 = E.eval(t2);
                if (r2.ok && ((r2.feas && !outR.feas) || (r2.feas == outR.feas && r2.score > outR.score))) { out = t2; outR = r2; }
            }
        return true;
    }
    // S0: brands not covered today in regret order (never-eaten brands first), top-3 placements simulated
    EvalRes m3Brands(Sol& u, EvalRes R, double tEnd) {
        const Board& b = *C.B;
        vector<char> skip(std::max(1, b.nBrands), 0);
        for (int guard = 0; guard <= b.nBrands && nowSec() < tEnd; ++guard) {
            R = E.eval(u);
            if (!R.ok) return R;
            vector<char> brToday, inPat;
            m3Cover(u, brToday, inPat);
            struct Opt { int d, sp, i, p; };
            int bestBr = -1;
            double bestPri = -1e300;
            vector<Opt> bestOpts;
            for (int br : b.brandIds) {
                if (brToday[br] || skip[br]) continue;
                vector<Opt> opts;
                for (int sp = 0; sp < C.nS; ++sp) {
                    if (b.spots[sp].brand != br || b.spots[sp].stock <= 0) continue;
                    for (int i = 0; i < C.nP; ++i) {
                        int lo = 0, hi = (int)u.pr[i].size(), d;
                        int p = bestInsPos(u, i, sp, lo, hi, &d);
                        if (d < (1 << 19)) opts.push_back({d, sp, i, p});
                    }
                }
                if (opts.empty()) { skip[br] = 1; continue; }
                std::sort(opts.begin(), opts.end(), [](const Opt& a, const Opt& c) { return a.d < c.d; });
                double regret = opts.size() > 1 ? opts[1].d - opts[0].d : 1e6;
                double pri = (C.matchBrands[br] ? 0.0 : 1e9) + regret + rng.nextD();
                if (pri > bestPri) { bestPri = pri; bestBr = br; opts.resize(std::min<size_t>(3, opts.size())); bestOpts = opts; }
            }
            if (bestBr < 0) break;
            Sol bs; EvalRes bR; bool f = false;
            for (auto& o : bestOpts) {
                Sol t; EvalRes r;
                if (!m3InsertFuel(u, o.sp, o.i, o.p, t, r)) continue;
                if (r.score > R.score + 1e-9 && (!f || r.score > bR.score)) { bs = t; bR = r; f = true; }
            }
            if (f) { u = bs; R = bR; } else skip[bestBr] = 1;
        }
        return E.eval(u);
    }
    // greedy fill (medium repair): repeatedly simulate the top-m candidates, keep the best improving one
    EvalRes m3Fill(Sol& u, EvalRes R, const vector<int>& spots, int m, double tEnd) {
        vector<InsC> cs;
        for (int guard = 0; guard < 4 * std::max(1, C.nS) && nowSec() < tEnd; ++guard) {
            m3Cands(u, spots, m, cs);
            if (cs.empty()) break;
            Sol bs; EvalRes bR; bool f = false;
            for (auto& c : cs) {
                Sol t; EvalRes r;
                if (!m3InsertFuel(u, c.sp, c.i, c.p, t, r)) continue;
                if (r.score > R.score + 1e-9 && (!f || r.score > bR.score)) { bs = t; bR = r; f = true; }
            }
            if (!f) break;
            u = bs; R = bR;
        }
        return R;
    }
    // beam fill (strong repair): B partial plans, each expanded by its top-3 candidate insertions; returns the 2 best
    vector<std::pair<Sol, EvalRes>> m3BeamFill(const Sol& u0, const EvalRes& R0, const vector<int>& spots, int B, double tEnd) {
        struct BS { Sol s; EvalRes r; bool done; };
        vector<BS> beam{{u0, R0, false}};
        vector<InsC> cs;
        for (int guard = 0; guard < 4 * std::max(1, C.nS) && nowSec() < tEnd; ++guard) {
            bool grew = false;
            vector<BS> nxt;
            for (auto& m : beam) {
                if (m.done) { nxt.push_back(m); continue; }
                m3Cands(m.s, spots, 3, cs);
                bool g = false;
                for (auto& c : cs) {
                    Sol t; EvalRes r;
                    if (!m3InsertFuel(m.s, c.sp, c.i, c.p, t, r)) continue;
                    if (r.score > m.r.score + 1e-9) { nxt.push_back({t, r, false}); g = true; }
                }
                if (!g) { m.done = true; nxt.push_back(m); } else grew = true;
            }
            std::sort(nxt.begin(), nxt.end(), [](const BS& a, const BS& b) { return a.r.score > b.r.score; });
            beam.clear();
            for (auto& x : nxt) {  // keep distinct scores (cheap diversity) up to B
                if ((int)beam.size() >= B) break;
                if (!beam.empty() && std::fabs(beam.back().r.score - x.r.score) < 1e-9) continue;
                beam.push_back(x);
            }
            if (!grew) break;
        }
        vector<std::pair<Sol, EvalRes>> out;
        for (size_t q = 0; q < beam.size() && q < 2; ++q) out.push_back({beam[q].s, beam[q].r});
        return out;
    }
    // S2: Held-Karp reorder of every patrol, kept if better
    EvalRes m3Reorder(Sol& u, EvalRes R) {
        Sol t = u;
        for (int i = 0; i < C.nP; ++i) hkReorder(t, i);
        EvalRes r = E.eval(t);
        if (r.ok && r.score > R.score + 1e-9) { u = t; R = r; }
        return R;
    }
    // S4: short SA at a fixed low temperature with M2's moves; u becomes its best feasible state (or the walker's end)
    EvalRes m3Polish(Sol& u, EvalRes R, long its, double T, double tEnd) {
        std::swap(cur, u); std::swap(curR, R);  // mutate() reads cur / curR

        Sol bS = cur; EvalRes bR = curR;
        bool haveB = canBest(curR);
        Sol nxt; EvalRes r;
        for (long k = 0; k < its; ++k) {
            if ((k & 255) == 0 && nowSec() >= tEnd) break;
            nxt = cur;
            if (!mutate(nxt)) continue;
            E.evalInto(nxt, r);
            if (!r.ok) continue;
            double d = r.score - curR.score;
            if (d >= 0 || rng.nextD() < std::exp(d / T)) {
                std::swap(cur, nxt); std::swap(curR, r);
                if (canBest(curR) && (!haveB || curR.score > bR.score + 1e-9)) { bS = cur; bR = curR; haveB = true; }
            }
        }
        std::swap(cur, u); std::swap(curR, R);

        if (haveB) { u = bS; R = bR; }
        return R;
    }
    // one destroy + repair + polish round from `base`; false if the operator did not apply or nothing valid came out
    bool m3Round(int level, int op, const Sol& base, const EvalRes& baseR, double tEnd, Sol& out, EvalRes& outR) {
        Sol u; EvalRes R;
        vector<int> freed;
        if (op == 9) { if (!m3Cross(u)) return false; R = E.eval(u); if (!R.ok) return false; }
        else if (op == 10) { u = base; if (!m3Station(u, tEnd)) return false; R = E.eval(u); if (!R.ok) return false; }
        else {
            u = base;
            if (!m3Destroy(u, baseR, op, level, freed)) return false;
            R = E.eval(u);
            if (!R.ok) return false;
        }
        vector<int> spots;
        if (level == 0) {
            spots = freed;
            for (int t = 0; t < 12 && C.nS > 0; ++t) spots.push_back(rng.nextInt(C.nS));
            std::sort(spots.begin(), spots.end());
            spots.erase(std::unique(spots.begin(), spots.end()), spots.end());
        } else { spots.resize(C.nS); std::iota(spots.begin(), spots.end(), 0); }
        R = m3Brands(u, R, tEnd);
        if (!R.ok) return false;
        vector<std::pair<Sol, EvalRes>> fin;
        if (level == 0) { R = m3Fill(u, R, spots, 4, tEnd); fin.push_back({u, R}); }
        else fin = m3BeamFill(u, R, spots, level == 2 ? 2 * C.P.m3Beam : C.P.m3Beam, tEnd);
        const long pol = level == 0 ? C.P.m3Pol1 : level == 1 ? C.P.m3Pol2 : C.P.m3Pol3;
        bool have = false;
        for (auto& f : fin) {
            Sol s = f.first; EvalRes r = f.second;
            if (!r.ok) continue;
            r = m3Reorder(s, r);
            if (r.ok && !r.feas) r = repair(s, std::min(tEnd, nowSec() + 0.03));
            if (!r.ok) continue;
            r = m3Polish(s, r, pol, C.P.m3PolT * C.P.T1, tEnd);
            if (!r.ok) continue;
            bool better = !have || (canBest(r) && !canBest(outR)) || (canBest(r) == canBest(outR) && r.score > outR.score);
            if (better) { out = s; outR = r; have = true; }
        }
        return have;
    }
    // operator choice inside a level: roulette on adaptive weights (op 0 = fixed 2 % control share of medium rounds)
    int m3PickOp(int level, const double* w) {
        if (level == 0 && (C.P.m3Ops & 1) && rng.nextInt(50) == 0) return 0;
        double tot = 0;
        for (int k = 1; k < M3NOP; ++k) if (m3Level(k) == level && (C.P.m3Ops >> k & 1)) tot += w[k];
        if (tot <= 0) return -1;
        double x = rng.nextD() * tot;
        for (int k = 1; k < M3NOP; ++k) if (m3Level(k) == level && (C.P.m3Ops >> k & 1)) { x -= w[k]; if (x <= 0) return k; }
        for (int k = M3NOP - 1; k >= 1; --k) if (m3Level(k) == level && (C.P.m3Ops >> k & 1)) return k;
        return -1;
    }
    bool m3LevelOn(int level) const {
        if (!(C.P.m3Lvl >> level & 1)) return false;
        for (int k = 1; k < M3NOP; ++k) if (m3Level(k) == level && (C.P.m3Ops >> k & 1)) return true;
        return level == 0 && (C.P.m3Ops & 1);
    }
    void m3Publish(double t) {
        if (pub && pubDirty && t - lastPub >= pubGap) { pub(best); lastPub = t; pubDirty = false; }
        if (pubNow && nowDirty) { pubNow(best); nowDirty = false; }
        if (pool && poolDirty && t - lastPoolPush >= 0.5) { pool->push(best, bestR.score, C.nS); lastPoolPush = t; poolDirty = false; }
    }
    void m3NewBest(const Sol& s, const EvalRes& r) {
        best = s; bestR = r; tBest = nowSec(); curvePoint(false);
        pubDirty = true; nowDirty = true;
        if (pool) poolDirty = true;
    }

    // M3 main loop (sections 5.3, 7): escalating levels, SA-like acceptance after polish, adaptive operator weights,
    // elite pool (pull the SA threads' best once at 15 % of the time, restart from the most different plan when stuck)
    void alns(double tEnd) {
        const double tStart = nowSec(), span = std::max(1e-3, tEnd - tStart);
        double w[M3NOP], sc[M3NOP] = {};
        int nu[M3NOP] = {};
        for (int k = 0; k < M3NOP; ++k) w[k] = 5.0;
        long stall = 0;
        int extremeFail = 0;
        bool pulled = false;
        const bool on0 = m3LevelOn(0), on1 = m3LevelOn(1), on2 = m3LevelOn(2);
        if (!on0 && !on1 && !on2) { anneal(tEnd); return; }
        if (!curR.ok) curR = E.eval(cur);
        double curA = aOf(cur, curR), bestA = aOf(best, bestR);   // 0 without network A
        while (true) {
            double t = nowSec();
            if (t >= tEnd - 0.002) break;
            m3Publish(t);
            if (!pulled && pool && t - tStart > 0.15 * span) {
                pulled = true;
                Sol g; double gs;
                if (pool->pickBest(g, gs)) {
                    EvalRes gr = E.eval(g);
                    const double ga = aOf(g, gr);
                    if (gr.ok && gr.score + ga > curR.score + curA + 1e-9) {
                        cur = g; curR = gr; curA = ga; ++m3Pull;
                        if (canBest(gr) && gr.score + ga > bestR.score + bestA + 1e-9) {
                            best = g; bestR = gr; bestA = ga; tBest = nowSec(); pubDirty = nowDirty = true;
                        }
                    }
                }
            }
            int level = 0;
            if (on2 && stall >= C.P.m3Esc2) level = 2;
            else if (on1 && stall >= C.P.m3Esc1 && rng.nextInt(2)) level = 1;
            if (level == 0 && !on0) level = on1 ? 1 : 2;
            if (level == 2 && !pool) level = on1 ? 1 : 0;  // crossover needs the pool; team repartition alone is still fine
            int op = m3PickOp(level, w);
            if (op < 0) { ++stall; if (stall > 100000) break; continue; }
            const double tr0 = nowSec();
            Sol nu_s; EvalRes nu_r;
            bool ok = m3Round(level, op, cur, curR, tEnd, nu_s, nu_r);
            ++m3OpTry[op]; ++m3It[level];
            m3Time[level] += nowSec() - tr0;
            if (!ok) {  // SPEC_08: a failed extreme round (crossover without 2 distinct elites) used to spin here forever
                ++stall;
                if (level == 2) { stall = C.P.m3Esc1; ++m3Spin; }
                continue;
            }
            if (canBest(nu_r)) ++m3Feas[level];
            const double nuA = aOf(nu_s, nu_r);
            double T = C.P.m3T0 * std::pow(C.P.m3T1 / C.P.m3T0, std::min(1.0, (nowSec() - tStart) / span)) * C.P.wServ;
            double d = nu_r.score + nuA - curR.score - curA;
            bool acc = d >= 0 || rng.nextD() < std::exp(d / std::max(1e-9, T));
            if (level == 2 && canBest(nu_r) && nu_r.score + nuA >= bestR.score + bestA - 2 * C.P.wServ) acc = true;  // really move to the new region
            double reward = 0;
            if (canBest(nu_r) && (!bestR.ok || nu_r.score + nuA > bestR.score + bestA + 1e-9)) {
                m3NewBest(nu_s, nu_r); bestA = nuA;
                ++m3Best[level]; ++m3OpBest[op];
                reward = 33; stall = 0; extremeFail = 0;
            } else {
                ++stall;
                if (level == 2) {  // one extreme round, then back to the strong / medium band
                    stall = C.P.m3Esc1;
                    if (++extremeFail >= 2 && pool) {
                        Sol g;
                        if (pool->pick(rng, g, &best, C.nS)) { EvalRes gr = E.eval(g); if (gr.ok) { cur = g; curR = gr; curA = aOf(g, gr); ++m3Pull; } }
                        extremeFail = 0;
                        acc = false;
                    }
                }
            }
            if (acc) {
                if (reward == 0) reward = d > 1e-9 ? 9 : 13;
                cur = nu_s; curR = nu_r; curA = nuA; ++m3Acc[level];
            }
            sc[op] += reward; ++nu[op];
            if (nu[op] >= 50) { w[op] = std::max(0.2, 0.9 * w[op] + 0.1 * sc[op] / nu[op]); sc[op] = 0; nu[op] = 0; }
        }
        m3Publish(1e18);
    }

    void anneal(double tEnd, double T0o = -1) {
        double T0 = T0o > 0 ? T0o : C.P.T0, T1 = C.P.T1;
        double tStart = nowSec();
        double span = std::max(1e-3, tEnd - tStart);
        double T = T0;
        long lastImp = 0;
        const bool soft = C.P.soft;
        long winAcc = 0, winInf = 0;
        Sol nxt;
        EvalRes r;
        while (true) {
            if ((iters & 63) == 0) {
                double t = nowSec();
                if (t >= tEnd) break;
                if (pub && pubDirty && t - lastPub >= pubGap) { pub(best); lastPub = t; pubDirty = false; }
                if (pubNow && nowDirty) { pubNow(best); nowDirty = false; }
                if (pool && poolDirty && t - lastPoolPush >= 2.0) { pool->push(best, bestR.score, C.nS); lastPoolPush = t; poolDirty = false; }
                double fr = (t - tStart) / span;
                T = T0 * std::pow(T1 / T0, fr);
            }
            ++iters;
            nxt = cur;
            bool okm = mutate(nxt);
            ++mvTry[lastMv];
            if (!okm) continue;
            E.evalInto(nxt, r);
            if (!r.ok) continue;
            double d = r.score - curR.score;
            if (d >= 0 || rng.nextD() < std::exp(d / T)) {
                std::swap(cur, nxt); std::swap(curR, r); ++accepted;
                ++mvAcc[lastMv];
                if (soft) { ++winAcc; if (!curR.feas) ++winInf; }
                if (curR.score > bestR.score + 1e-9) {
                    if (canBest(curR)) {
                        best = cur; bestR = curR; lastImp = iters; ++mvBest[lastMv]; tBest = nowSec(); curvePoint(false); pubDirty = true; nowDirty = true;
                        if (pool) poolDirty = true;
                    }
                    else if (nowSec() - lastRepair >= C.P.softRepairGap) {  // M1: an infeasible state above the best: repair a copy
                        lastRepair = nowSec(); ++nRepair;
                        Sol t = cur;
                        EvalRes tr = repair(t, std::min(tEnd, lastRepair + 0.05));
                        if (tr.ok && tr.feas && tr.score > bestR.score + 1e-9) {
                            best = t; bestR = tr; lastImp = iters; ++mvBest[lastMv]; ++nRepairWin; tBest = nowSec(); curvePoint(false);
                            pubDirty = true; nowDirty = true;
                        }
                    }
                }
            }
            if (soft && (iters & 4095) == 0 && winAcc >= 64) {  // M1: steer the share of infeasible accepted states
                double fr = (double)winInf / winAcc;
                if (fr > 0.9 && !curR.feas) {  // stuck behind the wall from the infeasible side: pull the state back
                    Sol t = cur;
                    EvalRes tr = repair(t, std::min(tEnd, nowSec() + 0.05));
                    if (tr.ok && tr.feas) { cur = t; curR = tr; }
                    else if (bestR.ok) { cur = best; curR = E.eval(cur); }
                    if (curR.ok && curR.feas && curR.score > bestR.score + 1e-9) { best = cur; bestR = curR; pubDirty = nowDirty = true; }
                    winAcc = winInf = 0;
                    ++nPull;
                    // M1b: the wall is too cheap to keep the search on the feasible side; raise the penalties (before M1b
                    // this branch skipped the update, so lambda stayed at lamF0 while a new brand is worth 1e6)
                    E.lamF = std::min(1e8, E.lamF * 1.5);
                    E.lamS = std::min(1e8, E.lamS * 1.5);
                    curR = E.eval(cur);
                    continue;
                }
                double f = fr > C.P.softTarget + 0.05 ? 1.25 : (fr < C.P.softTarget - 0.05 ? 0.8 : 1.0);
                if (f != 1.0) {
                    E.lamF = std::min(1e8, std::max(5.0, E.lamF * f));
                    E.lamS = std::min(1e8, std::max(2.0, E.lamS * f));
                    curR = E.eval(cur);
                }
                winAcc = winInf = 0;
            }
            if (iters - lastImp > 20000 && rng.nextInt(1000) == 0) { cur = best; curR = bestR; lastImp = iters; }
        }
    }
};

}  // namespace alpha
