// HEXUDON core model + exact tick simulator (rules in docs/RULES.md).
#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include "json.hpp"

namespace hx {

enum Terrain : int8_t { PLAIN = 0, ROAD = 1, MOUNTAIN = 2, POND = 3 };
enum Kind : int8_t { PATROL = 0, REFUEL = 1 };

struct Spot { int pos, brand, stock; };

struct Board {
    int H = 0, W = 0, N = 0;
    std::vector<int8_t> cell;            // terrain per cell
    std::vector<Spot> spots;
    std::vector<int> spotAt;             // cell -> spot index or -1
    int nBrands = 0;                     // max brand id + 1
    std::vector<int> brandIds;           // distinct brand ids present
    std::vector<int> startPos;           // initial agent positions
    int fuelLimit = 0, players = 1, busyThr = 0, jamThr = 0;
    bool jpFuel = false, jpRoad = false;  // Japanese rules (practice server 14/12/2026): fuel checked when a move completes; road use counted after the moves of a step
    std::vector<int> daySteps;
    std::vector<double> daySeconds;
    double startsAt = 0;
    std::vector<std::array<int, 6>> nb;  // neighbor by direction, -1 if outside/pond

    // even-r layout (even rows shifted right). dirs: 0 UL,1 UR,2 R,3 LR,4 LL,5 L
    int neighborRaw(int pos, int d) const {
        static const int ED[6][2] = {{-1, 0}, {-1, 1}, {0, 1}, {1, 1}, {1, 0}, {0, -1}};
        static const int OD[6][2] = {{-1, -1}, {-1, 0}, {0, 1}, {1, 0}, {1, -1}, {0, -1}};
        int r = pos / W, c = pos % W;
        const int(*D)[2] = (r % 2 == 0) ? ED : OD;
        int nr = r + D[d][0], nc = c + D[d][1];
        if (nr < 0 || nr >= H || nc < 0 || nc >= W) return -1;
        return nr * W + nc;
    }
    void build() {
        N = H * W;
        nb.assign(N, {-1, -1, -1, -1, -1, -1});
        for (int p = 0; p < N; ++p)
            for (int d = 0; d < 6; ++d) {
                int q = neighborRaw(p, d);
                if (q >= 0 && cell[q] != POND) nb[p][d] = q;
            }
        spotAt.assign(N, -1);
        nBrands = 0;
        std::vector<char> seen;
        for (size_t i = 0; i < spots.size(); ++i) {
            spotAt[spots[i].pos] = (int)i;
            nBrands = std::max(nBrands, spots[i].brand + 1);
        }
        seen.assign(nBrands, 0);
        brandIds.clear();
        for (auto& s : spots) if (!seen[s.brand]) { seen[s.brand] = 1; brandIds.push_back(s.brand); }
        std::sort(brandIds.begin(), brandIds.end());
    }
    // steps to LEAVE cell p given road status (0 smooth,1 busy,2 jam)
    static int stepCost(int8_t terr, int roadStatus) {
        if (terr == PLAIN) return 2;
        if (terr == MOUNTAIN) return 3;
        if (terr == ROAD) return roadStatus == 0 ? 1 : (roadStatus == 1 ? 2 : 4);
        return 1 << 20;
    }
    static int fuelCost(int8_t terr) { return terr == PLAIN ? 1 : 2; }
    int roadStatusFromTraffic(double traffic) const {
        if (traffic < busyThr) return 0;
        if (traffic < jamThr) return 1;
        return 2;
    }

    static Board fromJson(const js::Value& raw) {
        const js::Value& v = js::unwrap(raw);
        Board b;
        const auto& m = v["map"];
        b.H = (int)m["height"].i(); b.W = (int)m["width"].i();
        b.cell.resize(b.H * b.W);
        for (int r = 0; r < b.H; ++r)
            for (int c = 0; c < b.W; ++c) b.cell[r * b.W + c] = (int8_t)m["cells"][r][c].i();
        for (auto& s : v["spots"].a) b.spots.push_back({(int)s["pos"].i(), (int)s["brand"].i(), (int)s["stocks"].i()});
        for (auto& a : v["agents"].a) b.startPos.push_back((int)a.i());
        b.fuelLimit = (int)v["fuelLimits"].i();
        b.players = std::max(1, (int)v["players"].i());
        b.busyThr = (int)v["busyThreshold"].i();
        b.jamThr = (int)v["jammedThreshold"].i();
        for (auto& x : v["daySteps"].a) b.daySteps.push_back((int)x.i());
        for (auto& x : v["daySeconds"].a) b.daySeconds.push_back(x.d());
        b.startsAt = v["startsAt"].d();
        b.build();
        return b;
    }
};

struct Agent { int kind, pos, fuel; };

struct DayInput {
    int day = 0, steps = 0;
    std::vector<Agent> agents;
    std::vector<int8_t> road;   // per cell road status (0/1/2), only meaningful on roads
    std::vector<int> own1, own2;  // own road agent-ticks per cell on day-1 and day-2 (empty = unknown/zero)
    std::vector<double> othersNext;  // offline oracle only: other teams' traffic share in tomorrow's status (/players; empty = unknown)
    bool lateFuel = false;            // NP-B: fuel checked when the move completes (how Sendai / KabutoEbi read the Japanese rules)
};

// Match-level history needed for scoring.
struct History {
    std::vector<char> matchBrands;   // brand id -> collected in match
    int dailySum = 0;
    int servings = 0;
};

struct Score {
    int matchBrands = 0, dailySum = 0, servings = 0;
    bool operator<(const Score& o) const {
        if (matchBrands != o.matchBrands) return matchBrands < o.matchBrands;
        if (dailySum != o.dailySum) return dailySum < o.dailySum;
        return servings < o.servings;
    }
    bool operator==(const Score& o) const { return matchBrands == o.matchBrands && dailySum == o.dailySum && servings == o.servings; }
};

struct DayResult {
    bool valid = false;
    std::string error;
    std::vector<Agent> endAgents;
    int dayBrands = 0, dayServings = 0, newMatchBrands = 0;
    Score score;                      // cumulative after this day
    std::vector<int> roadCount;       // per cell: agent-ticks spent on road cells (own team)
    History histAfter;
};

struct Frame { std::vector<int> pos, fuel; int servings; };

struct SimOptions {
    bool recordFrames = false;
};

// Exact simulator. Rules (verified against server replays, see tools/simcheck):
//  * a move command starting at tick t from cell p takes stepCost(p) ticks; the agent is displayed at p
//    until arrival at tick t+cost. Fuel need (by terrain of p) must be <= fuel at departure; it is
//    deducted at arrival.
//  * at every tick boundary t in [0,S] (after arrivals), any patrol sharing a displayed cell with a
//    refueler gets fuel = limit.
//  * on arrival (and at day start) a patrol collects at a spot on its first visit of the day if stock>0.
//  * traffic: every tick, each agent (both kinds) displayed on a road cell adds 1 to that cell.
inline DayResult simulateDay(const Board& B, const DayInput& D, const std::vector<std::vector<int>>& acts,
                             const History& hist, std::vector<Frame>* frames = nullptr) {
    DayResult R;
    R.endAgents = D.agents;
    const int n = (int)D.agents.size();
    if ((int)acts.size() != n) { R.error = "agent count mismatch"; return R; }
    struct Seg { int start, end, from, to; bool move; };
    std::vector<std::vector<Seg>> segs(n);
    for (int i = 0; i < n; ++i) {
        int pos = D.agents[i].pos, t = 0;
        for (int c : acts[i]) {
            if (c <= -1) { segs[i].push_back({t, t - c, pos, pos, false}); t -= c; continue; }
            if (c > 5) { R.error = "bad command"; return R; }
            int q = B.nb[pos][c];
            if (q < 0) { R.error = "agent " + std::to_string(i) + " moves outside/pond"; return R; }
            int cost = Board::stepCost(B.cell[pos], D.road[pos]);
            segs[i].push_back({t, t + cost, pos, q, true});
            t += cost; pos = q;
        }
        if (t != D.steps) { R.error = "agent " + std::to_string(i) + " uses " + std::to_string(t) + " steps, need " + std::to_string(D.steps); return R; }
    }
    std::vector<int> pos(n), fuel(n), si(n, 0), pend(n, 0);
    for (int i = 0; i < n; ++i) { pos[i] = D.agents[i].pos; fuel[i] = D.agents[i].kind == PATROL ? D.agents[i].fuel : 0; }
    std::vector<int> stock(B.spots.size());
    for (size_t k = 0; k < B.spots.size(); ++k) stock[k] = B.spots[k].stock;
    std::vector<std::vector<char>> visited(n, std::vector<char>(B.spots.size(), 0));
    std::vector<char> dayBrand(std::max(1, B.nBrands), 0);
    History h = hist;
    if ((int)h.matchBrands.size() < B.nBrands) h.matchBrands.resize(B.nBrands, 0);
    int servings = 0, newBrands = 0;
    R.roadCount.assign(B.N, 0);

    auto collect = [&](int i) {
        if (D.agents[i].kind != PATROL) return;
        int k = B.spotAt[pos[i]];
        if (k < 0 || visited[i][k]) return;
        visited[i][k] = 1;
        if (stock[k] <= 0) return;
        --stock[k]; ++servings;
        int br = B.spots[k].brand;
        dayBrand[br] = 1;
        if (!h.matchBrands[br]) { h.matchBrands[br] = 1; ++newBrands; }
    };
    auto refuel = [&]() {
        for (int j = 0; j < n; ++j) if (D.agents[j].kind == REFUEL)
            for (int i = 0; i < n; ++i) if (D.agents[i].kind == PATROL && pos[i] == pos[j]) fuel[i] = B.fuelLimit;
    };
    auto snap = [&]() { if (frames) frames->push_back({pos, fuel, servings}); };

    refuel();
    snap();                      // server frame 0 shows the state before day-start collection
    for (int i = 0; i < n; ++i) collect(i);
    for (int t = 0; t < D.steps; ++t) {
        for (int i = 0; i < n; ++i) {
            if (si[i] >= (int)segs[i].size()) continue;
            const Seg& s = segs[i][si[i]];
            if (s.start == t && s.move && D.agents[i].kind == PATROL) {
                int need = Board::fuelCost(B.cell[s.from]);
                if (fuel[i] < need && !D.lateFuel && !B.jpFuel) { R.error = "agent " + std::to_string(i) + " out of fuel at tick " + std::to_string(t); return R; }
                pend[i] = need;
            }
        }
        if (!B.jpRoad) for (int i = 0; i < n; ++i) if (B.cell[pos[i]] == ROAD) R.roadCount[pos[i]]++;
        for (int i = 0; i < n; ++i) {
            if (si[i] >= (int)segs[i].size()) continue;
            const Seg& s = segs[i][si[i]];
            if (s.end != t + 1) continue;
            if (s.move && D.agents[i].kind == PATROL) {
                if (fuel[i] < pend[i]) { R.error = "agent " + std::to_string(i) + " out of fuel on arrival at tick " + std::to_string(t + 1); return R; }
                fuel[i] -= pend[i]; pend[i] = 0;
            }
            pos[i] = s.to; ++si[i];
            if (s.move) collect(i);
        }
        if (B.jpRoad) for (int i = 0; i < n; ++i) if (B.cell[pos[i]] == ROAD) R.roadCount[pos[i]]++;
        refuel();
        snap();
    }
    int db = 0; for (char c : dayBrand) db += c;
    h.dailySum += db; h.servings += servings;
    R.valid = true;
    for (int i = 0; i < n; ++i) R.endAgents[i] = {D.agents[i].kind, pos[i], D.agents[i].kind == PATROL ? fuel[i] : 0};
    R.dayBrands = db; R.dayServings = servings; R.newMatchBrands = newBrands;
    int mb = 0; for (char c : h.matchBrands) mb += c;
    R.score = {mb, h.dailySum, h.servings};
    R.histAfter = h;
    return R;
}

}  // namespace hx
