// Team alpha HEXUDON day planner: exact leg primitives + simulated-annealing route search.
#pragma once
#include <bits/stdc++.h>
#include "game.hpp"

namespace alpha {
using namespace hx;
using std::vector;

inline double nowSec() {
    static const auto T0 = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count();
}

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ULL + 12345) {}
    uint64_t next() { s ^= s << 7; s ^= s >> 9; return s; }
    int nextInt(int n) { return (int)(next() % (uint64_t)n); }
    double nextD() { return (next() >> 11) * (1.0 / 9007199254740992.0); }
};

// Tunable weights and switches (score units: brand 1000, serving wServ). parseParams (solve.cpp) sets them by name;
// flags removed in the cleanup are listed in LICH_SU.md.
struct Params {
    // ---- planner objective
    double wNewBrand = 1e6;   // per brand never eaten in the match (TC1)
    double wBrand = 1000;     // per brand eaten today (TC2)
    double wServ = 5;         // per serving (TC3)
    double wTime = 0.02;      // per step of patrol busy time (compact plans)
    double wRoad = 0.15;      // per road agent-tick we create (divided by the number of teams)
    double wFuelShort = 100;  // dusk fuel shortfall of a patrol for tomorrow: full penalty (fsMode 0) or multiplier in % (fsMode 1)
    int fsMode = 1;           // 1: a full shortfall costs fsK patrol-days of tomorrow, (wFuelShort / 100) x fsK x wServ x fsStepVal x
                              // tomorrow's steps; 0: it costs wFuelShort on every map
    double fsK = 0.7;         // fsMode 1: patrol-days lost by a full shortfall
    double fsStepVal = 0.11;  // fsMode 1: servings one patrol step is worth
    double fuelPerStep = 0.6; // assumed fuel burn per step tomorrow (shortfall = need - fuel at dusk)
    double fuelDetourRate = 0.05;  // the shortfall costs at most this many servings per detour step to a reachable refueler
    double fuelCapShort = 0.85;    // ... only when tomorrow has >= this share of the median day length
    double fpStepServ = 0.13; // servings per patrol step (ALNS insertion cost)
    double coverNew = 5.0;    // ALNS: value multiplier of a brand never eaten in the match
    double wJam = 0.0;        // per expected extra step tomorrow caused by our road ticks today (portfolio / pa presets turn it on)
    double wJam2 = 0.6;       // weight of the day-after-tomorrow part of wJam
    double jamLegs = 1.3;     // expected legs per spot tomorrow (road-cell importance)
    int jamNN = 5;            // nearest spots per spot used for road-cell importance
    // ---- simulated annealing
    double T0 = 5, T1 = 0.3;  // start / end temperature, servings (x wServ)
    int warm = 1;             // start from yesterday's plan for today (rollout plan)
    int extraMoves = 1;       // or-opt and route-tail exchange moves
    int soft = 1;             // M1 soft constraints: a leg short of fuel or past the day's steps does not end the route; the plan pays
                              // lamF per missing fuel unit + lamS per step over. Only feasible plans become best (infeasible ones that
                              // score higher are repaired). The penalties adapt so about softTarget of accepted states are infeasible
    double lamF0 = 100;       // initial penalty per missing fuel unit
    double lamS0 = 50;        // initial penalty per step over the day
    double softTarget = 0.25; // share of infeasible accepted states the adaptation aims at
    double softRepairGap = 0.002;  // seconds between two repair attempts of one thread
    int stopMv = 80;          // per mille of moves that edit refueler stops (relocate / merge / split / attach)
    int stopCells = 40;       // extra meeting cells: the N non-key cells on most fastest paths between spots
    int stationMv = 40;       // per mille of moves that merge 1-3 stops of a refueler at the key with the least summed detour
    // ---- threads: objective portfolio, preset family pa, ALNS
    int portfolio = 2;        // some threads search with variant objectives (portfolioParams in solve.cpp)
    double portShare = 0.875; // share of the threads on variant objectives
    int pa = 1;               // on days with a tomorrow: rollouts on, and the variant threads run 6 presets of the tomorrow-facing
                              // weights (paParams) instead of the portfolio; the final pick uses the base objective + rollout days
    double m3Share = 0.5;     // share of the search threads running ALNS instead of SA (M3)
    int m3Esc1 = 60, m3Esc2 = 200;  // ALNS stall (rounds without a new thread best) that unlocks strong / extreme destroys
    double m3QMin = 0.15, m3QMax = 0.35, m3QStrong = 0.60;  // destroy size (share of today's visits): medium [min,max], strong [max,strong]
    int m3Beam = 8;           // beam width of the strong repair (extreme: 2x)
    int m3Pol1 = 2000, m3Pol2 = 5000, m3Pol3 = 15000;  // SA polish steps after a repair, per level
    double m3PolT = 1.0;      // polish temperature, x T1
    double m3T0 = 3, m3T1 = 0.3;  // ALNS acceptance temperature, servings (x wServ), geometric over the thread's time
    int m3PoolSA = 1;         // SA threads on the base objective push their best into the elite pool
    int m3Ops = 1599;         // destroy operators, bits: 0 random, 1 patrol, 2 region, 3 brand, 4 worst, 5 related (medium);
                              // 10 station frame (strong); 9 crossover (extreme). Bits 6-8 were removed (LICH_SU.md)
    int m3Lvl = 7;            // levels in use, bits: 1 medium, 2 strong, 4 extreme
    // ---- rollouts: candidates are judged on today + simulated tomorrow (+ day after)
    int roll = 2;             // 0 off, 1 = tomorrow, 2 = tomorrow + the day after
    double rollFrac = 0.25;   // share of the day budget for rollouts
    double rollGamma = 1.0;   // weight of the rollout days
    double rollServW = 0.6;   // weight of rollout-day servings relative to today's
    // ---- network A (mang_a.hpp): learned value of the next two days from a plan's end state, in brands; adds aLam x wBrand x A
    double aLam = 1;          // 0 off. A2 on by default since 15/12/2026 (G2c + interleaved confirmation, NHAT_KY_AB.md)
    int aMode = 2;            // bits: 1 the final pick between candidates (and their submission values), 2 ALNS acceptance / thread best
    // ---- endPol (endpol.hpp): end-of-day post-pass on every candidate before the rollouts (fill / relocate / refueler tail)
    int endPol = 0;           // bits: 1 the post-pass, 2 no road-tick penalty on the last day (no tomorrow to jam)
    double endFrac = 0.05;    // share of the day budget for the post-pass, taken from the search
    double endMax = 3.0;      // ... at most this many seconds
    double endLam = 1.0;      // weight of network A in the post-pass, x wBrand
    double endEps = 0.02;     // A gain (brands) a change must bring when today's score does not rise
    int endFillK = 8;         // fill: nearest spots tried per patrol
    double selRollServW = 0.3;  // the same weight inside vehicle-selection simulations
    int rollMinThreads = 4;   // with fewer real threads, rollVirt time-sliced searches give the candidates
    int rollVirt = 4;
    int rollAdaptive = 1;     // rollouts only on day 0, after a brand deficit, or before an unusually short day (pa = 1 overrides)
    double rollVirtMinSec = 0.8;  // time-sliced rollouts only with at least this budget
    double rollMinSec = 1.0;
    // ---- day mode: what is written for the client to submit (the server keeps the last submission; TC4 = its time)
    double pubGap = 0.1;      // each search thread writes its best plan at most every pubGap s (if the policy accepts it)
    int subPolicy = 2;        // 0 = write every plan better on today's (TC1,TC2,TC3); 1 = only if today's score is higher and the planner
                              // value not lower, or the planner value is higher by >= subTheta; 2 = as 1, judged against the best value seen
    double subTheta = 2.0;    // servings (x wServ) of planner value that justify a resubmission without a gain today
    int ubFreeze = 2;         // once the plan on disk reaches today's upper bound: 2 = later plans only for a gain >= ubTheta2;
                              // 1 = never write again after ubGrace s; 0 = off
    double ubGrace = 1.0;     // ubFreeze 1: seconds after the day start in which a plan at the bound may still replace the one on disk
    double ubTheta = 0.5;     // ... if its planner value is higher by >= ubTheta servings
    double ubTheta2 = 20.0;   // ubFreeze 2: gain (servings x wServ, days after today) for replacing a plan at the bound
    // ---- vehicle selection (selectTypes in solve.cpp: each agent as the single refueler, pairs, then a refueler ladder)
    double selDtMax = 30.0;   // cap on simulated seconds per day in the selection simulations
    int selUpMax = 3;         // ladder: at most this many refuelers
    double selPosZ = 2, selPosSe2 = 1.0, selPosSe3 = 2.0;  // a single replaces the incumbent only with a paired mean gain > selPosZ
                                                          // standard errors (SE floored at selPosSe2 for TC2, selPosSe3 for TC3)
    double selF1 = 0.5, selF2 = 0.80;  // end of phase 1 (singles) / phase 2 (pairs) as a share of the selection time
    double selTc1Guard = 0.85;  // a pair that wins short-sim TC1 is confirmed only if its TC2 >= selTc1Guard x the incumbent's
    double selUpBias = 4.0;   // TC2 margin for one more refueler (ladder and its paired confirmation)
    double selPairTc3 = 0.15; // TC2 saturated: a second refueler is taken when it keeps TC2 and raises TC3 by this share
    double selSatTol = 2.0;   // TC2 within this of TC1 x days counts as saturated
};

static const int NV = 3;  // path variants per leg: 0 fastest, 1 balanced (steps + fuel), 2 fuel-cheapest.
                          // Variants are ordered: a higher index never needs more fuel nor fewer steps (eval falls back upward)

struct Leg { int t = 0, f = 0, road = 0; int spOff = 0, spCnt = 0; int rcOff = 0, rcCnt = 0; };

struct WP { int key; int ref; int var; };  // patrol waypoint: ref=-1 plain visit, else refueler index
struct RW { int key; int pat; int var = 0; };  // refueler waypoint: pat=-1 pure move, else patrol index; var = path variant

struct Sol {
    vector<vector<WP>> pr;  // per patrol
    vector<vector<RW>> rr;  // per refueler
};

// candidate stop cells = the n cells (not keys, not adjacent to a key or to a chosen cell) crossed by the most
// fastest paths between two spots (step costs with today's road status; Dijkstra from every spot with parent pointers)
inline vector<int> stopCellPick(const Board& b, const vector<int8_t>& road, const vector<int>& keyOf, int n) {
    const int N = b.N, nS = b.spots.size();
    vector<long> cnt(N, 0);
    vector<int> dist(N), par(N);
    for (int a = 0; a < nS; ++a) {
        std::fill(dist.begin(), dist.end(), INT_MAX);
        std::fill(par.begin(), par.end(), -1);
        int src = b.spots[a].pos;
        dist[src] = 0;
        std::priority_queue<std::pair<int, int>, vector<std::pair<int, int>>, std::greater<>> pq;
        pq.push({0, src});
        while (!pq.empty()) {
            auto [d, p] = pq.top(); pq.pop();
            if (d != dist[p]) continue;
            int w = Board::stepCost(b.cell[p], road[p]);
            for (int q : b.nb[p]) if (q >= 0 && d + w < dist[q]) { dist[q] = d + w; par[q] = p; pq.push({dist[q], q}); }
        }
        for (int z = a + 1; z < nS; ++z) {
            int c = b.spots[z].pos;
            if (dist[c] == INT_MAX) continue;
            for (int x = par[c]; x >= 0 && x != src; x = par[x]) cnt[x]++;
        }
    }
    vector<int> ord;
    for (int c = 0; c < N; ++c) if (cnt[c] > 0 && keyOf[c] < 0) ord.push_back(c);
    std::sort(ord.begin(), ord.end(), [&](int x, int y) { return cnt[x] != cnt[y] ? cnt[x] > cnt[y] : x < y; });
    vector<char> blocked(N, 0);
    for (int c = 0; c < N; ++c) if (keyOf[c] >= 0) { blocked[c] = 1; for (int q : b.nb[c]) if (q >= 0) blocked[q] = 1; }
    vector<int> out;
    for (int c : ord) {
        if ((int)out.size() >= n) break;
        if (blocked[c]) continue;
        out.push_back(c);
        blocked[c] = 1;
        for (int q : b.nb[c]) if (q >= 0) blocked[q] = 1;
    }
    return out;
}

struct Ctx {
    const Board* B = nullptr;
    int S = 0, day = 0, nDays = 0;
    vector<int8_t> road;
    vector<Agent> ag;
    vector<int> pid, rid;  // agent indices of patrols / refuelers
    int nP = 0, nR = 0;
    int nS = 0, K = 0;
    vector<int> keyCell, keyOfCell;
    vector<int> pStartKey, rStartKey;
    vector<int> pStartFuel;
    vector<char> matchBrands;  // brand -> already collected in match
    vector<Leg> leg;           // [v][a][b]
    vector<int> legSpots;
    vector<int> legRc, legRt;     // road cells (compressed index) on a leg and our ticks there
    // road congestion model: our ticks today on road cell r -> penalty jamPen[r*JX + min(x,JX-1)]
    static const int JX = 24;
    vector<int> roadIdx, roadCells;
    vector<double> jamPen;
    vector<int> own1, own2;       // our own road ticks per cell yesterday / the day before (empty = unknown)
    bool jamOn = false;
    vector<vector<int>> par[NV];  // [srcKey][cell] prev cell (tree variants only: all for nv 3; 0 and 4 for nv 5)
    int nv = 3;                   // path variants per leg: 0 fastest, 1 balanced (steps + fuel), 2 fuel-cheapest
    int nextSteps = 0;            // steps of the day after the planning horizon (0 if none)
    bool fuelCap = false;
    Params P;

    int firstCost(int key) const { int x = keyCell[key]; return Board::stepCost(B->cell[x], road[x]); }  // steps a move out of this cell takes
    const Leg& L(int v, int a, int b) const { return leg[((size_t)v * K + a) * K + b]; }

    void build(const Board& b, int dayIdx, const vector<Agent>& agents, const vector<int8_t>& roadStatus,
               const vector<char>& mb, const vector<int>& extraKeys = {}) {
        B = &b; day = dayIdx; nDays = (int)b.daySteps.size();
        S = b.daySteps[std::min(dayIdx, nDays - 1)];
        nextSteps = (dayIdx + 1 < nDays) ? b.daySteps[dayIdx + 1] : 0;
        {
            vector<int> ds(b.daySteps.begin(), b.daySteps.end());
            std::sort(ds.begin(), ds.end());
            double med = ds.empty() ? 0.0 : (ds.size() % 2 ? ds[ds.size() / 2] : 0.5 * (ds[ds.size() / 2 - 1] + ds[ds.size() / 2]));
            fuelCap = nextSteps > 0 && nextSteps >= P.fuelCapShort * med;
        }
        road = roadStatus; ag = agents;
        pid.clear(); rid.clear();
        for (int i = 0; i < (int)ag.size(); ++i) (ag[i].kind == PATROL ? pid : rid).push_back(i);
        nP = pid.size(); nR = rid.size();
        nS = b.spots.size();
        keyCell.clear(); keyOfCell.assign(b.N, -1);
        auto addKey = [&](int c) { if (keyOfCell[c] < 0) { keyOfCell[c] = keyCell.size(); keyCell.push_back(c); } return keyOfCell[c]; };
        for (int s = 0; s < nS; ++s) addKey(b.spots[s].pos);
        pStartKey.clear(); rStartKey.clear(); pStartFuel.clear();
        for (int i : pid) { pStartKey.push_back(addKey(ag[i].pos)); pStartFuel.push_back(ag[i].fuel); }
        for (int i : rid) rStartKey.push_back(addKey(ag[i].pos));
        for (int c : extraKeys) addKey(c);
        if (P.stopCells > 0) for (int c : stopCellPick(b, roadStatus, keyOfCell, P.stopCells)) addKey(c);
        K = keyCell.size();
        matchBrands = mb; matchBrands.resize(std::max<int>(b.nBrands, mb.size()), 0);
        // patrol start fuel: refuel at t=0 if co-located with refueler
        for (int p = 0; p < nP; ++p)
            for (int r = 0; r < nR; ++r) if (rStartKey[r] == pStartKey[p]) pStartFuel[p] = b.fuelLimit;
        roadIdx.assign(b.N, -1); roadCells.clear();
        for (int c = 0; c < b.N; ++c) if (b.cell[c] == ROAD) { roadIdx[c] = roadCells.size(); roadCells.push_back(c); }
        computeLegs();
        computeJam();
    }



    static int extraSteps(int st) { return st == 0 ? 0 : (st == 1 ? 1 : 3); }
    // per road cell: expected traversals tomorrow (importance) x extra steps our ticks cause tomorrow / day after
    void computeJam() {
        const Board& b = *B;
        jamOn = P.wJam > 0 && nextSteps > 0 && !roadCells.empty();
        if (!jamOn) { jamPen.clear(); return; }
        int R = roadCells.size();
        // importance: fastest paths (all roads smooth) between each spot and its nearest spots
        vector<double> imp(R, 0.0);
        {
            vector<int8_t> smooth(b.N, 0);
            int pairs = 0;
            vector<int> dist(b.N), par(b.N);
            for (int a = 0; a < nS; ++a) {
                std::fill(dist.begin(), dist.end(), INT_MAX);
                int src = b.spots[a].pos;
                dist[src] = 0; par[src] = -1;
                typedef std::pair<int, int> QE;
                std::priority_queue<QE, vector<QE>, std::greater<QE>> pq;
                pq.push({0, src});
                while (!pq.empty()) {
                    auto [d, p] = pq.top(); pq.pop();
                    if (d != dist[p]) continue;
                    int w = Board::stepCost(b.cell[p], 0) * 8 + Board::fuelCost(b.cell[p]);
                    for (int dd = 0; dd < 6; ++dd) {
                        int q = b.nb[p][dd];
                        if (q >= 0 && d + w < dist[q]) { dist[q] = d + w; par[q] = p; pq.push({dist[q], q}); }
                    }
                }
                vector<std::pair<int, int>> nn;
                for (int c = 0; c < nS; ++c) if (c != a && dist[b.spots[c].pos] < INT_MAX) nn.push_back({dist[b.spots[c].pos], c});
                std::sort(nn.begin(), nn.end());
                for (int k = 0; k < (int)nn.size() && k < P.jamNN; ++k) {
                    ++pairs;
                    for (int c = b.spots[nn[k].second].pos; c != src; c = par[c]) {
                        int p = par[c];
                        if (roadIdx[p] >= 0) imp[roadIdx[p]] += 1.0;
                    }
                }
            }
            double scale = pairs > 0 ? (double)nS * P.jamLegs / pairs : 0;
            for (auto& x : imp) x *= scale;
            if (getenv("ALPHA_DEBUG")) {
                double sm = 0, mx = 0; int nz = 0;
                for (double x : imp) { sm += x; mx = std::max(mx, x); nz += x > 0; }
                std::fprintf(stderr, "jam imp: sum %.1f max %.2f nonzero %d/%d pairs %d\n", sm, mx, nz, (int)imp.size(), pairs);
            }
        }
        int Pl = std::max(1, b.players);
        auto dayW = [&](int dd) -> double {
            return dd >= nDays ? 0.0 : 1.0;
        };
        double w1 = dayW(day + 1), w2 = P.wJam2 * dayW(day + 2);
        if (w1 + w2 <= 0) { jamOn = false; jamPen.clear(); return; }
        jamPen.assign((size_t)R * JX, 0.0);
        for (int r = 0; r < R; ++r) {
            int c = roadCells[r];
            int o1 = own1.empty() ? 0 : own1[c], o2 = own2.empty() ? 0 : own2[c];
            int lo = road[c] == 0 ? 0 : (road[c] == 1 ? b.busyThr : b.jamThr);
            double oth = std::max(0.0, (double)lo * Pl - o1 - o2);  // others' ticks over two days (lower bound)
            double base1 = o1 + oth, base2 = oth;
            int s10 = b.roadStatusFromTraffic(base1 / Pl), s20 = b.roadStatusFromTraffic(base2 / Pl);
            for (int x = 0; x < JX; ++x) {
                int s1 = b.roadStatusFromTraffic((base1 + x) / Pl), s2 = b.roadStatusFromTraffic((base2 + x) / Pl);
                double e = w1 * (extraSteps(s1) - extraSteps(s10)) + w2 * (extraSteps(s2) - extraSteps(s20));
                jamPen[(size_t)r * JX + x] = P.wJam * imp[r] * e;
            }
        }
    }


    int stepC(int c) const { return Board::stepCost(B->cell[c], road[c]); }
    int fuelC(int c) const { return Board::fuelCost(B->cell[c]); }

    void computeLegs() {
        const Board& b = *B;
        int N = b.N;
        leg.assign((size_t)nv * K * K, Leg());
        legSpots.clear(); legRc.clear(); legRt.clear();
        vector<int64_t> dist(N);
        vector<int> tt(N), ff(N), rd(N);
        for (int v = 0; v < nv; ++v) {
            par[v].assign(K, vector<int>());
            for (int a = 0; a < K; ++a) {
                vector<int>& pr = par[v][a];
                pr.assign(N, -1);
                std::fill(dist.begin(), dist.end(), INT64_MAX);
                int src = keyCell[a];
                dist[src] = 0; tt[src] = 0; ff[src] = 0; rd[src] = 0;
                typedef std::pair<int64_t, int> QE;
                std::priority_queue<QE, vector<QE>, std::greater<QE>> pq;
                pq.push({0, src});
                while (!pq.empty()) {
                    auto [d, p] = pq.top(); pq.pop();
                    if (d != dist[p]) continue;
                    int st = stepC(p), fu = fuelC(p);
                    int64_t w;
                    if (v == 0) w = (int64_t)st * 65536 + fu;
                    else if (v == 1) w = (int64_t)(st + fu) * 65536 + st;
                    else w = (int64_t)fu * 65536 + st;  // fuel-cheapest
                    for (int dd = 0; dd < 6; ++dd) {
                        int q = b.nb[p][dd];
                        if (q < 0) continue;
                        if (d + w < dist[q]) {
                            dist[q] = d + w; pr[q] = p;
                            tt[q] = tt[p] + st; ff[q] = ff[p] + fu; rd[q] = rd[p] + (b.cell[p] == ROAD ? st : 0);
                            pq.push({dist[q], q});
                        }
                    }
                }
                for (int bk = 0; bk < K; ++bk) {
                    int dst = keyCell[bk];
                    Leg& l = leg[((size_t)v * K + a) * K + bk];
                    if (dist[dst] == INT64_MAX) { l.t = 1 << 20; l.f = 1 << 20; continue; }
                    l.t = tt[dst]; l.f = ff[dst]; l.road = rd[dst];
                    l.spOff = legSpots.size();
                    for (int c = dst; c != src; c = pr[c]) if (b.spotAt[c] >= 0) legSpots.push_back(b.spotAt[c]);
                    l.spCnt = legSpots.size() - l.spOff;
                    l.rcOff = legRc.size();
                    for (int c = dst; c != src; c = pr[c]) {
                        int p = pr[c];
                        if (b.cell[p] == ROAD) { legRc.push_back(roadIdx[p]); legRt.push_back(stepC(p)); }
                    }
                    l.rcCnt = legRc.size() - l.rcOff;
                }
            }
        }
    }

    // direction list for path from key a to key b with variant v
    void pathDirs(int v, int a, int bk, vector<int>& out) const {
        vector<int> cells;
        int src = keyCell[a];
        for (int c = keyCell[bk]; c != src; c = par[v][a][c]) cells.push_back(c);
        cells.push_back(src);
        std::reverse(cells.begin(), cells.end());
        for (size_t i = 0; i + 1 < cells.size(); ++i) {
            int p = cells[i], q = cells[i + 1], dir = -1;
            for (int d = 0; d < 6; ++d) if (B->nb[p][d] == q) dir = d;
            out.push_back(dir);
        }
    }
};

// timeline segment for action generation
struct Seg { int from, to, var, depart, set = 0; };  // set: variant stored in the plan (var may fall back to a cheaper one)

struct EvalRes {
    double score = -1e18;
    bool ok = false;
    int newBrands = 0, brands = 0, serv = 0;     // today
    double fuelDef = 0, stepOver = 0;            // M1 soft mode: fuel missing, steps over the day (0 when hard / feasible)
    bool feas = true;                            // M1: no soft violation
    vector<int> negAt, overAt;                   // M1: per patrol, first waypoint index with a fuel deficit / step overrun (-1)
    vector<int> pArr;          // arrival time per patrol waypoint (flattened via offsets), -1 not executed
    vector<int> pOff;
    vector<int> rArr, rOff;
};

struct Evaluator {
    const Ctx* C;
    vector<int> seenStamp; int stamp = 1;
    vector<int> cnt;  // [day*nS + sp]
    vector<int> brandSeen;
    vector<int> pIdx, pT, pF, pK, pAlive, pPendArr, pPendFuel, pPendVar;
    vector<int> rIdx, rT, rK, rAlive, rPendArr;
    vector<int> pMeetOrd, rMatch, patArrAt, refArrAt, refStopArr;  // refStopArr: refueler arrival at the stop of a waypoint (stopMode)
    double busyTime = 0; int roadTicks = 0;
    vector<char> today;
    vector<int> jx, jst, jtouch; int jstamp = 0;
    double jamCost = 0;
    inline void addJam(const Leg& l) {
        const Ctx& c = *C;
        for (int q = 0; q < l.rcCnt; ++q) {
            int r = c.legRc[l.rcOff + q];
            if (jst[r] != jstamp) { jst[r] = jstamp; jx[r] = 0; jtouch.push_back(r); }
            jx[r] += c.legRt[l.rcOff + q];
        }
    }
    double lamF = 100, lamS = 50;  // M1 soft penalties (per thread, adapted by the searcher)
    explicit Evaluator(const Ctx* c) : C(c) { lamF = c->P.lamF0; lamS = c->P.lamS0; }

    static constexpr int UNK = -1, NEVER = INT_MAX / 2;

    EvalRes eval(const Sol& s, vector<vector<Seg>>* psegs = nullptr, vector<vector<Seg>>* rsegs = nullptr) {
        EvalRes R;
        evalInto(s, R, psegs, rsegs);
        return R;
    }
    void evalInto(const Sol& s, EvalRes& R, vector<vector<Seg>>* psegs = nullptr, vector<vector<Seg>>* rsegs = nullptr) {
        const Ctx& c = *C;
        const Board& b = *c.B;
        const int nP = c.nP, nR = c.nR, nS = c.nS;
        R.ok = false; R.score = -1e18;
        R.pOff.assign(nP + 1, 0);
        for (int i = 0; i < nP; ++i) R.pOff[i + 1] = R.pOff[i] + s.pr[i].size();
        R.rOff.assign(nR + 1, 0);
        for (int r = 0; r < nR; ++r) R.rOff[r + 1] = R.rOff[r] + s.rr[r].size();
        R.pArr.assign(R.pOff[nP], -1);
        R.rArr.assign(R.rOff[nR], -1);
        pMeetOrd.assign(R.pOff[nP], -1);
        rMatch.assign(R.rOff[nR], -1);
        for (int r = 0; r < nR; ++r) {
            const auto& rr = s.rr[r];
            for (int i = 0; i < nP; ++i) {
                int ri = 0;
                for (int w = 0; w < (int)s.pr[i].size(); ++w) {
                    if (s.pr[i][w].ref != r) continue;
                    while (ri < (int)rr.size() && rr[ri].pat != i) ++ri;
                    if (ri >= (int)rr.size()) break;
                    pMeetOrd[R.pOff[i] + w] = ri;
                    rMatch[R.rOff[r] + ri] = w;
                    ++ri;
                }
            }
        }
        patArrAt.assign(R.pOff[nP], UNK);
        refArrAt.assign(R.rOff[nR], UNK);
        const bool stopM = true;
        if (stopM) refStopArr.assign(R.rOff[nR], UNK);
        if ((int)seenStamp.size() < nP * nS) seenStamp.assign(nP * nS, 0);
        ++stamp;
        cnt.assign(nS, 0);
        pIdx.assign(nP, 0); pT.assign(nP, 0); pF.assign(nP, 0); pK.assign(nP, 0); pAlive.assign(nP, 1);
        pPendArr.assign(nP, -1); pPendFuel.assign(nP, 0); pPendVar.assign(nP, 0);
        rIdx.assign(nR, 0); rT.assign(nR, 0); rK.assign(nR, 0); rAlive.assign(nR, 1); rPendArr.assign(nR, -1);
        busyTime = 0; roadTicks = 0;
        const bool soft = c.P.soft;  // M1
        R.fuelDef = 0; R.stepOver = 0; R.feas = true;
        if (soft) { R.negAt.assign(nP, -1); R.overAt.assign(nP, -1); }
        const bool jam = c.jamOn;
        if (jam) {
            if (jst.size() != c.roadCells.size()) { jst.assign(c.roadCells.size(), 0); jx.assign(c.roadCells.size(), 0); }
            ++jstamp; jtouch.clear();
        }
        if (psegs) psegs->assign(nP, {});
        if (rsegs) rsegs->assign(nR, {});
        auto visit = [&](int i, int sp) {
            int& st = seenStamp[i * nS + sp];
            if (st == stamp) return;
            st = stamp; cnt[sp]++;
        };
        for (int i = 0; i < nP; ++i) {
            pK[i] = c.pStartKey[i]; pF[i] = c.pStartFuel[i];
            int sp = b.spotAt[c.keyCell[pK[i]]];
            if (sp >= 0) visit(i, sp);
        }
        for (int r = 0; r < nR; ++r) rK[r] = c.rStartKey[r];
        bool progress = true;
        while (progress) {
            progress = false;
            for (int i = 0; i < nP; ++i) {
                const auto& route = s.pr[i];
                while (pIdx[i] < (int)route.size()) {
                    int w = pIdx[i];
                    const WP& wp = route[w];
                    int flat = R.pOff[i] + w;
                    const int lim = c.S;
                    if (pAlive[i] && pPendArr[i] < 0) {
                        int chosen = -1;
                        for (int vv = wp.var; vv < c.nv; ++vv) {
                            const Leg& l = c.L(vv, pK[i], wp.key);
                            if (l.f <= pF[i] && pT[i] + l.t <= lim) { chosen = vv; break; }
                        }
                        if (chosen < 0 && soft) {  // M1: drive on, pick the variant with the cheapest violation
                            double bv = 1e300;
                            for (int vv = 0; vv < c.nv; ++vv) {
                                const Leg& l = c.L(vv, pK[i], wp.key);
                                if (l.t >= (1 << 20)) continue;
                                double v = lamF * (std::max(0, -(pF[i] - l.f)) - std::max(0, -pF[i])) +
                                           lamS * std::max(0, pT[i] + l.t - std::max(lim, pT[i])) + 1e-3 * l.t;
                                if (v < bv) { bv = v; chosen = vv; }
                            }
                            if (chosen >= 0) {
                                const Leg& l = c.L(chosen, pK[i], wp.key);
                                int dneg = std::max(0, -(pF[i] - l.f)) - std::max(0, -pF[i]);
                                int ov = std::max(0, pT[i] + l.t - std::max(lim, pT[i]));
                                if (dneg > 0) { R.fuelDef += dneg; if (R.negAt[i] < 0) R.negAt[i] = w; }
                                if (ov > 0) { R.stepOver += ov; if (R.overAt[i] < 0) R.overAt[i] = w; }
                            }
                        }
                        if (chosen < 0) pAlive[i] = 0;
                        else {
                            const Leg& l = c.L(chosen, pK[i], wp.key);
                            pPendArr[i] = pT[i] + l.t; pPendFuel[i] = pF[i] - l.f; pPendVar[i] = chosen;
                        }
                    }
                    int ro = (wp.ref >= 0) ? pMeetOrd[flat] : -1;
                    if (!pAlive[i]) {  // skip waypoint
                        if (ro >= 0 && patArrAt[flat] == UNK) patArrAt[flat] = NEVER;
                        pIdx[i]++; progress = true; continue;
                    }
                    int arr = pPendArr[i], depart = arr;
                    bool refuel = false;
                    if (ro >= 0) {
                        if (patArrAt[flat] == UNK) progress = true;
                        patArrAt[flat] = arr;
                        int ra = (stopM ? refStopArr : refArrAt)[R.rOff[wp.ref] + ro];
                        if (ra == UNK) break;
                        if (ra != NEVER && ra <= lim) { depart = std::max(arr, ra); refuel = true; }
                    }
                    const Leg& l = c.L(pPendVar[i], pK[i], wp.key);
                    if (psegs) (*psegs)[i].push_back({pK[i], wp.key, pPendVar[i], pT[i], wp.var});
                    busyTime += l.t; roadTicks += l.road;
                    if (jam) addJam(l);
                    for (int q = 0; q < l.spCnt; ++q) visit(i, c.legSpots[l.spOff + q]);
                    pK[i] = wp.key; pF[i] = refuel ? b.fuelLimit : pPendFuel[i];
                    if (depart > lim && !(soft && arr > lim)) depart = lim;  // M1: an overrunning patrol keeps its late time
                    pT[i] = depart; R.pArr[flat] = arr;
                    pPendArr[i] = -1; pIdx[i]++;
                    progress = true;
                }
            }
            for (int r = 0; r < nR; ++r) {
                const auto& route = s.rr[r];
                while (rIdx[r] < (int)route.size()) {
                    int w = rIdx[r];
                    const RW& rw = route[w];
                    int flat = R.rOff[r] + w;
                    const int lim = c.S;
                    if (rAlive[r] && rPendArr[r] < 0) {
                        const Leg& l = c.L(rw.var, rK[r], rw.key);
                        if (rT[r] + l.t > lim && !(soft && l.t < (1 << 20))) rAlive[r] = 0;
                        else {
                            if (rT[r] + l.t > lim) R.stepOver += rT[r] + l.t - std::max(lim, rT[r]);  // M1
                            rPendArr[r] = rT[r] + l.t;
                        }
                    }
                    int pw = (rw.pat >= 0) ? rMatch[flat] : -1;
                    if (!rAlive[r]) {
                        if (pw >= 0 && refArrAt[flat] == UNK) refArrAt[flat] = NEVER;
                        if (stopM && refStopArr[flat] == UNK) refStopArr[flat] = NEVER;
                        rIdx[r]++; progress = true; continue;
                    }
                    int arr = rPendArr[r], depart = arr;
                    if (pw >= 0) {
                        if (refArrAt[flat] == UNK) progress = true;
                        refArrAt[flat] = arr;
                        if (stopM && refStopArr[flat] == UNK)  // first waypoint of a stop: the whole stop knows the arrival
                            for (int k = w; k < (int)route.size() && route[k].key == rw.key; ++k)
                                if (refStopArr[R.rOff[r] + k] == UNK) { refStopArr[R.rOff[r] + k] = arr; progress = true; }
                        int pa = patArrAt[R.pOff[rw.pat] + pw];
                        if (pa == UNK) break;
                        if (pa != NEVER && (pa <= lim || soft)) depart = std::max(arr, pa);
                    }
                    const Leg& l = c.L(rw.var, rK[r], rw.key);
                    if (rsegs) (*rsegs)[r].push_back({rK[r], rw.key, rw.var, rT[r]});
                    roadTicks += l.road;
                    if (jam) addJam(l);
                    if (depart > lim && !soft) depart = lim;
                    else if (soft && depart > lim) R.stepOver += depart - std::max(lim, arr);  // M1: waiting past the day
                    rK[r] = rw.key; rT[r] = depart; R.rArr[flat] = arr;
                    rPendArr[r] = -1; rIdx[r]++;
                    progress = true;
                }
            }
        }
        for (int i = 0; i < nP; ++i) if (pIdx[i] < (int)s.pr[i].size()) { R.ok = false; R.score = -1e18; return; }
        for (int r = 0; r < nR; ++r) if (rIdx[r] < (int)s.rr[r].size()) { R.ok = false; R.score = -1e18; return; }
        R.ok = true;
        const Params& P = c.P;
        brandSeen.assign(std::max(1, b.nBrands), 0);
        double sc = 0;
        {
            int serv = 0, brands = 0, nb = 0;
            for (int sp = 0; sp < nS; ++sp) if (cnt[sp] > 0) serv += std::min(cnt[sp], b.spots[sp].stock);
            today.assign(b.nBrands, 0);
            for (int sp = 0; sp < nS; ++sp) if (cnt[sp] > 0) today[b.spots[sp].brand] = 1;
            for (int br = 0; br < b.nBrands; ++br) if (today[br]) {
                ++brands;
                if (!c.matchBrands[br]) ++nb;
                brandSeen[br] = 1;
            }
            sc += P.wNewBrand * nb + P.wBrand * brands + P.wServ * serv;
            R.brands = brands; R.newBrands = nb; R.serv = serv;
        }
        sc -= P.wTime * busyTime + ((c.nextSteps == 0 && (P.endPol & 2)) ? 0.0 : P.wRoad * roadTicks);
        if (soft) {  // M1
            R.feas = R.fuelDef <= 0 && R.stepOver <= 0;
            sc -= lamF * R.fuelDef + lamS * R.stepOver;
        }
        jamCost = 0;
        if (jam) {
            for (int r : jtouch) jamCost += c.jamPen[(size_t)r * Ctx::JX + std::min(jx[r], Ctx::JX - 1)];
            sc -= jamCost;
        }
        if (c.nextSteps > 0) {
            double need = std::min<double>(b.fuelLimit, c.nextSteps * P.fuelPerStep);
            for (int i = 0; i < nP; ++i) {
                int f = pF[i];
                for (int r = 0; r < nR; ++r) if (rK[r] == pK[i]) f = b.fuelLimit;
                double sh = std::max(0.0, need - f) / std::max(1.0, need);
                double full = P.wFuelShort;
                if (P.fsMode == 1) full = P.wFuelShort / 100.0 * P.fsK * P.wServ * P.fsStepVal * c.nextSteps;
                double pen = full * sh;
                if (c.fuelCap && pen > 0) {  // shortfall = a detour tomorrow when a refueler is reachable with the fuel left
                    int det = INT_MAX;
                    for (int r = 0; r < nR; ++r)
                        if (c.L(c.nv - 1, pK[i], rK[r]).f <= pF[i]) det = std::min(det, c.L(0, pK[i], rK[r]).t);
                    if (det < INT_MAX) pen = std::min(pen, P.wServ * P.fuelDetourRate * det);
                }
                sc -= pen;
            }
        }
        R.score = sc;
    }

    // agents at the end of the last evaluated plan, in agent order (no refuel applied on a shared end cell). Fuel is clamped
    // at 0: soft mode (M1) also scores plans that run dry, which the simulator never ends with
    void endAgents(vector<Agent>& out) const {
        const Ctx& c = *C;
        out.assign(c.pid.size() + c.rid.size(), Agent{0, 0, 0});
        for (size_t i = 0; i < c.pid.size(); ++i) out[c.pid[i]] = Agent{PATROL, c.keyCell[pK[i]], std::max(0, pF[i])};
        for (size_t r = 0; r < c.rid.size(); ++r) out[c.rid[r]] = Agent{REFUEL, c.keyCell[rK[r]], 0};
    }
};

}  // namespace alpha
