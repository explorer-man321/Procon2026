#include <atomic>
// Team alpha HEXUDON solver entry point.
#include <unistd.h>
#include <queue>
#include <climits>
#include <sys/stat.h>
#include "search.hpp"
#include "endpol.hpp"

using namespace alpha;
using std::string;
using std::vector;

// ---------------- telemetry (ALPHA_STATS=<file>: one JSON line per select/day call; no effect on the search)
static FILE* g_stats = nullptr;
static double g_t0 = 0;
static string jnum(double x) {
    if (!std::isfinite(x)) return "null";
    char b[64];
    std::snprintf(b, sizeof b, "%.10g", x);
    return b;
}
static string jarr(const long* v, int n) {
    string s = "[";
    for (int i = 0; i < n; ++i) { if (i) s += ","; s += std::to_string(v[i]); }
    return s + "]";
}
static void statsWrite(const string& line) {
    if (!g_stats) return;
    std::fputs(line.c_str(), g_stats);
    std::fputc('\n', g_stats);
    std::fflush(g_stats);
}

static void writeAtomic(const string& path, const string& content) {
    string tmp = path + ".tmp." + std::to_string(getpid());
    {
        std::ofstream f(tmp, std::ios::trunc);
        f << content;
        f.flush();
        if (!f) return;
    }
    std::rename(tmp.c_str(), path.c_str());
}

static string actsJson(const vector<vector<int>>& acts) {
    string s = "{\"actions\":[";
    for (size_t i = 0; i < acts.size(); ++i) {
        if (i) s += ",";
        s += "[";
        for (size_t j = 0; j < acts[i].size(); ++j) { if (j) s += ","; s += std::to_string(acts[i][j]); }
        s += "]";
    }
    return s + "]}";
}

static js::Value withAgents(const js::Value& cfgRaw) {
    js::Value v = js::unwrap(cfgRaw);
    if (!v.has("agents") || v["agents"].t != js::Value::Arr) {
        const js::Value& t = v["teams"];
        if (t.t == js::Value::Arr && !t.a.empty() && t.a[0].has("agents")) {
            v.o.emplace_back("agents", t.a[0]["agents"]);
        }
    }
    return v;
}

// plan for a future day expressed in cells/agent indices (survives key renumbering)
struct CellPlan {
    int day = -1;
    vector<vector<std::array<int, 3>>> a;  // per agent: (cell, partner agent idx or -1, var)
    bool empty() const { return day < 0; }
};

// ---------------- day planning ----------------
struct PlanOut {
    vector<vector<int>> acts;
    DayResult res;
    double evalScore = 0;
    long iters = 0;
    CellPlan next, self;
    bool deficit = false;    // chosen plan or its rollouts miss a brand on some day
    int rollOkS = INT_MAX;   // shortest rollout day the chosen plan's rollouts covered completely
    string tel;              // telemetry fragment (main call only)
    // submission policy: every candidate's actions and planner value (today exact + rollout days if rolled)
    vector<vector<vector<int>>> cActs;
    vector<double> cVal;
    int pick = -1;
};

static vector<vector<int>> buildActions(const Ctx& C, const Sol& s, Evaluator& E) {
    vector<vector<Seg>> ps, rs;
    E.eval(s, &ps, &rs);
    int n = C.ag.size();
    vector<vector<int>> acts(n);
    auto emit = [&](vector<int>& a, int startKey, const vector<Seg>& segs) {
        int t = 0;
        for (auto& g : segs) {
            if (g.depart > t) { a.push_back(-(g.depart - t)); t = g.depart; }
            if (g.from == g.to) continue;
            C.pathDirs(g.var, g.from, g.to, a);
            t += C.L(g.var, g.from, g.to).t;
        }
        if (t < C.S) a.push_back(-(C.S - t));
        (void)startKey;
    };
    for (int i = 0; i < C.nP; ++i) emit(acts[C.pid[i]], C.pStartKey[i], ps[i]);
    for (int r = 0; r < C.nR; ++r) emit(acts[C.rid[r]], C.rStartKey[r], rs[r]);
    return acts;
}

static bool scoreBetter(const DayResult& a, const DayResult& b) {
    if (!b.valid) return a.valid;
    if (!a.valid) return false;
    return b.score < a.score;
}


static vector<int> planCells(const CellPlan& cp) {
    vector<int> v;
    for (auto& ag : cp.a) for (auto& x : ag) v.push_back(x[0]);
    return v;
}

static bool solFromPlan(const Ctx& C, const CellPlan& cp, Sol& s) {
    if (cp.day != C.day || cp.a.size() != C.ag.size()) return false;
    vector<int> pIdx(C.ag.size(), -1), rIdx(C.ag.size(), -1);
    for (int i = 0; i < C.nP; ++i) pIdx[C.pid[i]] = i;
    for (int r = 0; r < C.nR; ++r) rIdx[C.rid[r]] = r;
    s.pr.assign(C.nP, {});
    s.rr.assign(C.nR, {});
    for (size_t a = 0; a < cp.a.size(); ++a) {
        for (auto& x : cp.a[a]) {
            if (x[0] < 0 || x[0] >= C.B->N) return false;
            int k = C.keyOfCell[x[0]];
            if (k < 0) return false;
            if (pIdx[a] >= 0) {
                int ref = (x[1] >= 0 && x[1] < (int)C.ag.size()) ? rIdx[x[1]] : -1;
                s.pr[pIdx[a]].push_back(WP{k, ref, std::max(0, std::min(C.nv - 1, x[2]))});
            } else if (rIdx[a] >= 0) {
                int pat = (x[1] >= 0 && x[1] < (int)C.ag.size()) ? pIdx[x[1]] : -1;
                s.rr[rIdx[a]].push_back(RW{k, pat, std::max(0, std::min(C.nv - 1, x[2]))});
            }
        }
    }
    return true;
}

static string planToText(const CellPlan& cp) {
    std::ostringstream o;
    o << cp.day << " " << cp.a.size() << "\n";
    for (auto& ag : cp.a) {
        o << ag.size();
        for (auto& x : ag) o << " " << x[0] << " " << x[1] << " " << x[2];
        o << "\n";
    }
    return o.str();
}

static CellPlan planFromText(const string& path) {
    CellPlan cp;
    std::ifstream f(path);
    if (!f) return cp;
    int d, n;
    if (!(f >> d >> n) || n < 0 || n > 64) return cp;
    cp.a.assign(n, {});
    for (int i = 0; i < n; ++i) {
        int m;
        if (!(f >> m) || m < 0 || m > 4096) return CellPlan();
        for (int j = 0; j < m; ++j) {
            std::array<int, 3> x;
            if (!(f >> x[0] >> x[1] >> x[2])) return CellPlan();
            cp.a[i].push_back(x);
        }
    }
    cp.day = d;
    return cp;
}

struct DayProblem {
    const Board* B;
    int day;
    vector<Agent> agents;
    vector<int8_t> road;
    History hist;
    vector<int> own1, own2;  // our road ticks per cell on day-1 / day-2 (empty = unknown)
    int risk = 0;            // a brand deficit was seen on an earlier day (adaptive portfolio)
    int sOk = INT_MAX;       // shortest earlier day on which every brand was collected (adaptive rollouts)
};

// today's waypoint plan (day-0 part) as a CellPlan for day C.day (warm start for the real planning of that day)
static CellPlan todayPlan(const Ctx& C, const Sol& s) {
    CellPlan cp;
    cp.day = C.day;
    cp.a.assign(C.ag.size(), {});
    for (int i = 0; i < C.nP; ++i)
        for (auto& w : s.pr[i]) { cp.a[C.pid[i]].push_back({C.keyCell[w.key], w.ref >= 0 ? C.rid[w.ref] : -1, w.var}); }
    for (int r = 0; r < C.nR; ++r)
        for (auto& w : s.rr[r]) { cp.a[C.rid[r]].push_back({C.keyCell[w.key], w.pat >= 0 ? C.pid[w.pat] : -1, w.var}); }
    return cp;
}

// parameter portfolio for multi-thread search: thread t searches with variant t % 8 (0 = the given params)
static Params portfolioParams(const Params& P, int t) {
    Params Q = P;
    switch (t % 8) {
        case 1: Q.wJam = std::max(Q.wJam, 1.0); break;
        case 2: Q.wFuelShort = 400; Q.fuelPerStep = 1.0; Q.fsMode = 0; break;
        case 3: Q.wJam = std::max(Q.wJam, 0.3); break;
        case 4: Q.wTime = 0.1; break;
        case 5: Q.wJam = std::max(Q.wJam, 3.0); break;
        case 6: Q.wJam = std::max(Q.wJam, 1.0); Q.wFuelShort = 400; Q.fuelPerStep = 1.0; Q.fsMode = 0; break;
        case 7: Q.wFuelShort = 0; Q.fsMode = 0; break;
        default: break;
    }
    return Q;
}

// pa = 1: preset k = 1..6 of the SA portfolio, every day that has a tomorrow. The judge prices tomorrow with the
// base terminal penalty + rollouts (servings x rollServW), so presets more reckless than the base would only win by search luck:
// the fuel presets go from the base towards caution, plus the no-penalty and jam variants already in the risk-day portfolio.
static Params paParams(const Params& P, int k) {
    Params Q = P;
    switch (k) {
        case 1: if (P.fsMode == 1) Q.fsK = P.fsK * 2; else Q.wFuelShort = P.wFuelShort * 2; break;  // penalty x2
        case 2: Q.fsMode = 0; Q.wFuelShort = 100; break;                                             // fsMode 0 penalty
        case 3: Q.fsMode = 0; Q.wFuelShort = 400; Q.fuelPerStep = 1.0; break;
        case 4: Q.fsMode = 0; Q.wFuelShort = 0; break;                                               // no fuel penalty
        case 5: Q.wJam = std::max(Q.wJam, 1.0); break;
        case 6: Q.wJam = std::max(Q.wJam, 3.0); break;
        default: break;
    }
    return Q;
}

struct Cand {
    vector<vector<int>> acts;
    DayResult res;
    double evalScore = -1e18;  // under the base params
    CellPlan self;
    double roll = 0;
    int rollMinB = INT_MAX;    // fewest brands on a rollout day
    int rollMinS = INT_MAX;    // shortest rollout day
    int tid = -1;              // thread whose best this is
    CellPlan rollPlan;         // tomorrow's plan found by the rollout (warm start)
    double aV = 0;             // aLam x wBrand x network A of the end state (aMode bit 1; 0 when off or undefined)
    EndPolStats ep;            // endPol post-pass on this candidate
};

// tomorrow's road status if we execute `todayCnt` today (others' share: lower bound from today's status)
static vector<int8_t> predictRoad(const Board& B, const vector<int8_t>& road, const vector<int>& own1, const vector<int>& own2,
                                  const vector<int>& todayCnt) {
    vector<int8_t> out(B.N, 0);
    int Pl = std::max(1, B.players);
    for (int c = 0; c < B.N; ++c) {
        if (B.cell[c] != ROAD) continue;
        int o1 = own1.empty() ? 0 : own1[c], o2 = own2.empty() ? 0 : own2[c];
        int lo = road[c] == 0 ? 0 : (road[c] == 1 ? B.busyThr : B.jamThr);
        double oth = std::max(0.0, (double)lo * Pl - o1 - o2);
        out[c] = (int8_t)B.roadStatusFromTraffic((todayCnt[c] + o1 + oth) / Pl);
    }
    return out;
}

static void dayUpperBound(const Board& B, const DayInput& D, int& ubB, int& ubS);

// Dijkstra over step costs with a fixed road status: dist[c] = ticks to reach c from src (INT_MAX if unreachable or > maxT);
// prevCell/prevDir (optional) = last move of a shortest path
static void cellTimes(const Board& B, const vector<int8_t>& road, int src, int maxT, vector<int>& dist,
                      vector<int>* prevCell = nullptr, vector<int>* prevDir = nullptr) {
    dist.assign(B.N, INT_MAX);
    if (prevCell) prevCell->assign(B.N, -1);
    if (prevDir) prevDir->assign(B.N, -1);
    std::priority_queue<std::pair<int, int>, vector<std::pair<int, int>>, std::greater<std::pair<int, int>>> pq;
    dist[src] = 0; pq.push({0, src});
    while (!pq.empty()) {
        auto [du, u] = pq.top(); pq.pop();
        if (du != dist[u]) continue;
        int cost = Board::stepCost(B.cell[u], road[u]);
        for (int c = 0; c < 6; ++c) {
            int q = B.nb[u][c];
            if (q < 0) continue;
            int nd = du + cost;
            if (nd <= maxT && nd < dist[q]) {
                dist[q] = nd;
                if (prevCell) (*prevCell)[q] = u;
                if (prevDir) (*prevDir)[q] = c;
                pq.push({nd, q});
            }
        }
    }
}

// onImprove(actions, force, planner value under the base params or NAN)
static PlanOut planDay(const DayProblem& pr, double deadline, int threads, const Params& P, uint64_t seed,
                       std::function<void(const vector<vector<int>>&, bool, double)> onImprove = nullptr,
                       const CellPlan* warm = nullptr,
                       std::function<bool(vector<vector<int>>&, double&)> diskPeek = nullptr) {
    const Board& B = *pr.B;
    int n = pr.agents.size();
    int S = B.daySteps[pr.day];
    DayInput D;
    D.day = pr.day; D.steps = S; D.agents = pr.agents; D.road = pr.road;
    int ubB = INT_MAX, ubS = 0;  // ubFreeze: search threads publish their best as soon as it reaches today's upper bound
    if (P.ubFreeze && onImprove) dayUpperBound(B, D, ubB, ubS);  // (pubGap > 0, for SearchEngine::pubNow)
    PlanOut out;
    out.acts.assign(n, vector<int>{-S});
    out.res = simulateDay(B, D, out.acts, pr.hist);
    threads = std::max(1, threads);
    double t0 = nowSec();
    int nDays = B.daySteps.size();
    // adaptive rollouts: only on day 0, after a deficit, or when one of the next two days is shorter than every
    // day we already covered completely
    const bool paOn = P.pa > 0 && P.roll > 0 && P.portfolio > 0;  // off inside rollouts (roll = portfolio = 0 there)
    bool needRoll = paOn || P.rollAdaptive == 0 || pr.risk || pr.day == 0 ||
                    (pr.day + 1 < nDays && B.daySteps[pr.day + 1] < pr.sOk) ||
                    (pr.day + 2 < nDays && B.daySteps[pr.day + 2] < pr.sOk);
    bool roll = P.roll > 0 && needRoll && pr.day + 1 < nDays &&
                ((threads >= P.rollMinThreads && (deadline - t0) >= P.rollMinSec) ||
                 (P.rollVirt >= 2 && (deadline - t0) >= P.rollVirtMinSec));
    // virtual threads: with few real threads, rollouts need several candidates -> time-sliced searches
    int V = threads;
    if (roll && threads < P.rollMinThreads) V = std::max(threads, P.rollVirt);
    int perT = (V + threads - 1) / threads;
    bool portOn = paOn ? roll : (P.portfolio == 1 || (P.portfolio == 2 && pr.risk));  // pa: presets only when the rollouts judge
    int nPort = (portOn && V >= 2) ? std::min(V, paOn ? 7 : 8) : 1;
    vector<int> extra;
    if (warm && !warm->empty()) extra = planCells(*warm);
    vector<Ctx> Cs(nPort);
    for (int k = 0; k < nPort; ++k) {
        Ctx& C = Cs[k];
        if (k == 0) {
            C.P = P;
            C.P.wRoad = C.P.wRoad / std::max(1, B.players);  // our share of tomorrow's traffic is 1/players
            C.own1 = pr.own1; C.own2 = pr.own2;
            C.build(B, pr.day, pr.agents, pr.road, pr.hist.matchBrands, extra);
        } else {  // same legs, other objective weights
            C = Cs[0];
            C.P = paOn ? paParams(P, k) : portfolioParams(P, k);
            C.P.wRoad = C.P.wRoad / std::max(1, B.players);
            C.computeJam();
        }
    }
    const Ctx& C0 = Cs[0];
    if (C0.nP == 0) return out;
    Sol warmSol;
    bool haveWarm = warm && solFromPlan(C0, *warm, warmSol);
    const bool endOn = (P.endPol & 1) != 0;  // end-of-day post-pass (endpol.hpp): its time comes out of the search
    const double endT = endOn ? std::min(P.endMax, P.endFrac * (deadline - t0)) : 0.0;
    double searchEnd = (roll ? t0 + (deadline - t0) * (1.0 - P.rollFrac) : deadline) - endT;
    vector<Sol> bests(V);
    vector<long> its(V, 0);
    std::mutex telMu;
    vector<string> telThreads;
    // M3: the last nM3 threads run ALNS on the base objective; base-objective threads share an elite pool
    const int nM3 = (P.m3Share > 0 && V >= 2) ? std::min(V - 1, std::max(1, (int)std::lround(V * P.m3Share))) : 0;
    ElitePool m3pool;
    // network A: value of the next two days from an end state (defined when two days follow today)
    MangA mA;
    const bool aOn = P.aLam > 0 && P.aMode > 0;
    if (aOn || endOn) mA.init(B, pr.road, pr.day);
    const double aW = P.aLam * P.wBrand;
    auto worker = [&](int tid) {
        int m = tid / threads;  // job index on this real thread
        double myEnd = t0 + (searchEnd - t0) * (m + 1) / perT;
        // the first (1 - portShare) of the threads search with the base objective, the rest cycle the variants
        int nBase = nPort > 1 ? std::max(1, (int)std::lround(V * (1.0 - P.portShare))) : V;
        const bool m3T = nM3 > 0 && tid >= V - nM3;
        const Ctx& C = (m3T || tid < nBase || nPort == 1) ? Cs[0] : Cs[1 + (tid - nBase) % (nPort - 1)];
        Searcher se(C, seed * 1000 + tid + 1);
        se.deadline = myEnd;
        if (nM3 > 0 && &C == &Cs[0] && (m3T || P.m3PoolSA)) se.pool = &m3pool;
        if (m3T && (P.aMode & 2) && mA.ok) { se.ma = &mA; se.maW = aW; }
        if (haveWarm) se.setStart(warmSol);
        se.curR = se.E.eval(se.cur);
        double telStart = se.curR.ok ? se.curR.score : NAN;
        se.fastGreedy();
        if (C.P.soft) se.ensureFeasibleBest(t0 + (myEnd - t0) * 0.15);  // M1: publish only feasible plans
        double telInit = se.bestR.ok ? se.bestR.score : NAN, telT0 = nowSec();
        se.tBest = telT0;
        se.telCurve = g_stats && onImprove;
        se.curvePoint(true);
        if (tid == 0 && onImprove) {
            Evaluator E(&C), Eb(&Cs[0]);
            onImprove(buildActions(C, se.best, E), false, Eb.eval(se.best).score);
        }
        if (onImprove && P.pubGap > 0) {
            se.pubGap = P.pubGap; se.lastPub = nowSec();
            se.pub = [&C, &Cs, &onImprove](const Sol& s) {
                Evaluator E(&C), Eb(&Cs[0]);
                onImprove(buildActions(C, s, E), false, Eb.eval(s).score);
            };
            if (ubS > 0) se.pubNow = [&C, &Cs, &onImprove, ubB, ubS](const Sol& s) {  // at the bound: no waiting for pubGap
                Evaluator E(&C);
                EvalRes r = E.eval(s);
                if (r.brands < ubB || r.serv < ubS) return;
                Evaluator Eb(&Cs[0]);
                onImprove(buildActions(C, s, E), false, Eb.eval(s).score);
            };
        } else if (onImprove && ubS > 0) {
            se.pubGap = 0; se.lastPub = nowSec();
            se.pub = [&C, &Cs, &onImprove, ubB, ubS](const Sol& s) {
                Evaluator E(&C);
                EvalRes r = E.eval(s);
                if (r.brands < ubB || r.serv < ubS) return;
                Evaluator Eb(&Cs[0]);
                onImprove(buildActions(C, s, E), false, Eb.eval(s).score);
            };
        }
        if (m3T) se.alns(myEnd);
        else se.anneal(myEnd);
        if (g_stats && onImprove) {
            int variant = (m3T || tid < nBase || nPort == 1) ? 0 : 1 + (tid - nBase) % (nPort - 1);
            string js = "{\"tid\":" + std::to_string(tid) + ",\"var\":" + std::to_string(variant) +
                        ",\"iters\":" + std::to_string(se.iters) + ",\"acc\":" + std::to_string(se.accepted) +
                        ",\"start\":" + jnum(telStart) + ",\"init\":" + jnum(telInit) + ",\"best\":" + jnum(se.bestR.score) +
                        ",\"t_from\":" + jnum(telT0 - t0) + ",\"t_best\":" + jnum(se.tBest - t0) + ",\"t_end\":" + jnum(myEnd - t0) +
                        ",\"mv_try\":" + jarr(se.mvTry, Searcher::NMV) + ",\"mv_acc\":" + jarr(se.mvAcc, Searcher::NMV) +
                        ",\"mv_best\":" + jarr(se.mvBest, Searcher::NMV) +
                        ",\"rep\":[" + std::to_string(se.nRepair) + "," + std::to_string(se.nRepairWin) + "," + std::to_string(se.nPull) + "],\"maN\":" +
                        std::to_string(se.maN) + ",\"lam\":[" +
                        jnum(se.E.lamF) + "," + jnum(se.E.lamS) + "]";
            if (m3T) {
                auto la = [](const long* a, int n) { string x = "["; for (int q = 0; q < n; ++q) x += (q ? "," : "") + std::to_string(a[q]); return x + "]"; };
                js += ",\"m3\":{\"it\":" + la(se.m3It, 3) + ",\"feas\":" + la(se.m3Feas, 3) + ",\"acc\":" + la(se.m3Acc, 3) +
                      ",\"best\":" + la(se.m3Best, 3) + ",\"opTry\":" + la(se.m3OpTry, 11) + ",\"opBest\":" + la(se.m3OpBest, 11) +
                      ",\"time\":[" + jnum(se.m3Time[0]) + "," + jnum(se.m3Time[1]) + "," + jnum(se.m3Time[2]) + "],\"pull\":" + std::to_string(se.m3Pull) + ",\"spin\":" + std::to_string(se.m3Spin) +
                      ",\"prN\":" + la(se.m3PrN, 3) + ",\"prRec\":" + la(se.m3PrRec, 3) + ",\"prExc\":" + la(se.m3PrExc, 3) +
                      ",\"prMax\":[" + jnum(se.m3PrMax[0]) + "," + jnum(se.m3PrMax[1]) + "," + jnum(se.m3PrMax[2]) + "]}";
            }
            se.curvePoint(true);
            js += ",\"curve\":[";
            for (size_t q = 0; q < se.curve.size(); ++q)
                js += (q ? ",[" : "[") + jnum(se.curve[q][0] - t0) + "," + jnum(se.curve[q][1]) + "," + jnum(se.curve[q][2]) + "]";
            js += "]}";
            std::lock_guard<std::mutex> lk(telMu);
            telThreads.push_back(js);
        }
        se.prune(se.best);
        bests[tid] = se.best;
        its[tid] = se.iters;
    };
    {
        auto runT = [&](int t) { for (int j = t; j < V; j += threads) worker(j); };
        vector<std::thread> th;
        for (int t = 1; t < threads; ++t) th.emplace_back(runT, t);
        runT(0);
        for (auto& t : th) t.join();
    }
    // objective variant of a thread (same mapping as the worker; -1 = the plan on disk counts as base)
    auto varOf = [&](int tid) {
        if (tid < 0 || nPort == 1) return 0;
        const int nb = std::max(1, (int)std::lround(V * (1.0 - P.portShare)));
        return ((nM3 > 0 && tid >= V - nM3) || tid < nb) ? 0 : 1 + (tid - nb) % (nPort - 1);
    };
    // candidates: every thread's best, scored under the base params (corrected to the exact simulator)
    Evaluator E(&C0);
    vector<Cand> cands;
    for (int t = 0; t < V; ++t) {
        out.iters += its[t];
        Cand c;
        c.tid = t;
        c.acts = buildActions(C0, bests[t], E);
        c.res = simulateDay(B, D, c.acts, pr.hist);
        if (!c.res.valid) { std::fprintf(stderr, "WARN invalid plan from thread %d: %s\n", t, c.res.error.c_str()); continue; }
        EvalRes er = E.eval(bests[t]);
        if (getenv("ALPHA_DEBUG") && aOn) {   // the end state network A sees in the ALNS vs the simulator's
            vector<Agent> ea; E.endAgents(ea);
            for (size_t q = 0; q < ea.size() && q < c.res.endAgents.size(); ++q)
                if (ea[q].pos != c.res.endAgents[q].pos || ea[q].fuel != c.res.endAgents[q].fuel)
                    std::fprintf(stderr, "AEND day %d thread %d agent %zu eval %d/%d sim %d/%d\n", pr.day, t, q, ea[q].pos, ea[q].fuel,
                                 c.res.endAgents[q].pos, c.res.endAgents[q].fuel);
        }
        if (getenv("ALPHA_DEBUG")) {
            std::fprintf(stderr, "day %d thread %d jamCost %.1f roadTicks %d score %.1f\n", pr.day, t, E.jamCost, E.roadTicks, er.score);
            if (er.brands != c.res.dayBrands || er.serv != c.res.dayServings)
                std::fprintf(stderr, "MISMATCH day %d eval b%d s%d exact b%d s%d\n", pr.day, er.brands, er.serv, c.res.dayBrands, c.res.dayServings);
        }
        c.evalScore = er.score - C0.P.wNewBrand * (er.newBrands - c.res.newMatchBrands) - C0.P.wBrand * (er.brands - c.res.dayBrands) -
                      C0.P.wServ * (er.serv - c.res.dayServings);
        c.self = todayPlan(C0, bests[t]);
        bool dup = false;
        for (auto& o : cands) if (o.acts == c.acts) { dup = true; break; }
        if (!dup) cands.push_back(std::move(c));
    }
    if (cands.empty()) return out;
    if (roll && diskPeek && (P.subPolicy >= 2 || P.ubFreeze >= 2)) {  // the plan on disk is a rollout candidate too, so the final pick and
        vector<vector<int>> da; double dv = NAN;   // the disk are compared on today + rollout days
        if (diskPeek(da, dv)) {
            bool dup = false;
            for (auto& o : cands) if (o.acts == da) { dup = true; break; }
            if (!dup) {
                Cand c;
                c.acts = da; c.tid = -1;
                c.res = simulateDay(B, D, da, pr.hist);
                c.evalScore = std::isnan(dv) ? -1e18 : dv;
                if (c.res.valid) cands.push_back(std::move(c));
            }
        }
    }
    if (endOn) {  // end-of-day post-pass on every candidate, one candidate per thread at a time
        const double eEnd = std::min(deadline, nowSec() + endT);
        const int nc = cands.size();
        const int nextSteps = pr.day + 1 < nDays ? B.daySteps[pr.day + 1] : 0;
        std::atomic<int> nx{0};
        auto ew = [&]() {
            for (int j; (j = nx++) < nc && nowSec() < eEnd;) {
                Cand& c = cands[j];
                EndPol ep(B, D, pr.hist, mA.ok ? &mA : nullptr, P.endLam * P.wBrand, C0.P.wNewBrand, C0.P.wBrand, C0.P.wServ,
                          P.endEps * P.wBrand, P.endFillK, eEnd);
                const double pen0 = ep.termPen(c.res, C0.P, C0.fuelCap, nextSteps), tod0 = ep.today(c.res);
                if (ep.run(c.acts, c.res))  // today's exact objective and the dusk fuel penalty follow the new end state
                    c.evalScore += ep.today(c.res) - tod0 - (ep.termPen(c.res, C0.P, C0.fuelCap, nextSteps) - pen0);
                c.ep = ep.st;
                if (getenv("ALPHA_DEBUG"))
                    std::fprintf(stderr, "ENDPOL day %d cand %d sims %d valid %d acc %d/%d/%d dA %.1f today %d/%d\n", pr.day, j, ep.st.sims,
                                 ep.st.valid, ep.st.acc[0], ep.st.acc[1], ep.st.acc[2], ep.st.dA, c.res.dayBrands, c.res.dayServings);
            }
        };
        vector<std::thread> th;
        for (int t = 1; t < std::min(threads, nc); ++t) th.emplace_back(ew);
        ew();
        for (auto& t : th) t.join();
        vector<Cand> uq;  // two candidates can become equal
        for (auto& c : cands) {
            bool dup = false;
            for (auto& o : uq) if (o.acts == c.acts) { dup = true; break; }
            if (!dup) uq.push_back(std::move(c));
        }
        cands = std::move(uq);
    }
    if (roll && onImprove) {  // safety: the best candidate by today's objective is on disk before the rollouts
        int bj = 0;
        for (int j = 1; j < (int)cands.size(); ++j) if (cands[j].evalScore > cands[bj].evalScore) bj = j;
        onImprove(cands[bj].acts, true, cands[bj].evalScore);
    }
    if (aOn && (P.aMode & 1) && mA.ok && cands.size() >= 2)
        for (auto& c : cands) { const double a = mA.value(c.res.endAgents, c.res.dayBrands); c.aV = std::isfinite(a) ? aW * a : 0; }
    int pick = 0;
    if (roll && cands.size() >= 2) {
        // rollouts: plan tomorrow (one thread each) from every candidate's end state; pick by today + tomorrow
        Params Pr = P;
        Pr.roll = 0; Pr.portfolio = 0; Pr.aMode = 0; Pr.endPol &= 2;
        double rollEnd = deadline, rollStart = nowSec();
        int nc = cands.size(), perR = (nc + threads - 1) / threads;
        auto rworker = [&](int tid) {
            for (int j = tid, m = 0; j < nc; j += threads, ++m) {
                double myEnd = rollStart + (rollEnd - rollStart) * (m + 1) / perR;
                Cand& c = cands[j];
                DayProblem p1;
                p1.B = &B; p1.day = pr.day + 1; p1.agents = c.res.endAgents; p1.hist = c.res.histAfter;
                p1.road = predictRoad(B, pr.road, pr.own1, pr.own2, c.res.roadCount);
                p1.own1 = c.res.roadCount; p1.own2 = pr.own1;
                double dl = myEnd;
                if (P.roll >= 2 && pr.day + 2 < nDays) dl = nowSec() + (myEnd - nowSec()) * 0.5;
                PlanOut po1 = planDay(p1, dl, 1, Pr, seed * 31 + 1000 + j, nullptr, nullptr);
                // brands of the rollout days count fully; their servings (noisy) with weight rollServW
                auto addDay = [&](const DayResult& r, double g, int dd) {
                    c.roll += g * (P.wNewBrand * r.newMatchBrands + P.wBrand * r.dayBrands + P.rollServW * P.wServ * r.dayServings);
                    c.rollMinB = std::min(c.rollMinB, r.dayBrands);
                    c.rollMinS = std::min(c.rollMinS, B.daySteps[dd]);
                };
                c.roll = 0;
                if (po1.res.valid) addDay(po1.res, 1.0, pr.day + 1);
                c.rollPlan = po1.self;
                if (P.roll >= 2 && pr.day + 2 < nDays && po1.res.valid) {
                    DayProblem p2;
                    p2.B = &B; p2.day = pr.day + 2; p2.agents = po1.res.endAgents; p2.hist = po1.res.histAfter;
                    p2.road = predictRoad(B, p1.road, p1.own1, p1.own2, po1.res.roadCount);
                    p2.own1 = po1.res.roadCount; p2.own2 = p1.own1;
                    PlanOut po2 = planDay(p2, myEnd, 1, Pr, seed * 31 + 2000 + j, nullptr, nullptr);
                    if (po2.res.valid) addDay(po2.res, P.rollGamma, pr.day + 2);
                }
                (void)tid;
            }
        };
        vector<std::thread> th;
        for (int t = 1; t < std::min<int>(threads, nc); ++t) th.emplace_back(rworker, t);
        rworker(0);
        for (auto& t : th) t.join();
        double bv = -1e300;
        for (int j = 0; j < (int)cands.size(); ++j) {
            double v = cands[j].evalScore + cands[j].roll + cands[j].aV;  // today's planner objective (exact) + rollout days + A
            if (getenv("ALPHA_DEBUG"))
                std::fprintf(stderr, "day %d cand %d today %d/%d roll %.1f a %.1f total %.1f\n", pr.day, j, cands[j].res.dayBrands,
                             cands[j].res.dayServings, cands[j].roll, cands[j].aV, v);
            if (v > bv) { bv = v; pick = j; }
        }
    } else {
        for (int j = 1; j < (int)cands.size(); ++j) {
            if (cands[j].evalScore + cands[j].aV > cands[pick].evalScore + cands[pick].aV) pick = j;
        }
    }
    if (g_stats && onImprove) {
        int tb = 0;
        for (int j = 1; j < (int)cands.size(); ++j) if (cands[j].evalScore > cands[tb].evalScore) tb = j;
        string cs = "[";
        for (int j = 0; j < (int)cands.size(); ++j) {
            const Cand& q = cands[j];
            int fmin = INT_MAX; long fsum = 0, np = 0;
            for (auto& ag : q.res.endAgents) if (ag.kind == PATROL) { fmin = std::min(fmin, ag.fuel); fsum += ag.fuel; ++np; }
            cs += string(j ? "," : "") + "{\"tid\":" + std::to_string(q.tid) + ",\"var\":" + std::to_string(varOf(q.tid)) +
                  ",\"b\":" + std::to_string(q.res.dayBrands) + ",\"s\":" + std::to_string(q.res.dayServings) +
                  ",\"eval\":" + jnum(q.evalScore) + ",\"roll\":" + jnum(q.roll) + ",\"a\":" + jnum(q.aV) +
                  ",\"ep\":[" + std::to_string(q.ep.acc[0]) + "," + std::to_string(q.ep.acc[1]) + "," + std::to_string(q.ep.acc[2]) + "," +
                  std::to_string(q.ep.sims) + "," + jnum(q.ep.dA) + "]" +
                  ",\"rollMinB\":" + (q.rollMinB == INT_MAX ? string("null") : std::to_string(q.rollMinB)) +
                  ",\"endFuelMin\":" + (np ? std::to_string(fmin) : string("null")) + ",\"endFuelSum\":" + std::to_string(fsum) + "}";
        }
        cs += "]";
        string th = "[";
        for (size_t j = 0; j < telThreads.size(); ++j) th += (j ? "," : "") + telThreads[j];
        th += "]";
        int nRd[3] = {0, 0, 0};
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) nRd[std::min(2, std::max(0, (int)pr.road[c]))]++;
        out.tel = "\"roadSt\":[" + std::to_string(nRd[0]) + "," + std::to_string(nRd[1]) + "," + std::to_string(nRd[2]) + "]," +
                  "\"roll\":" + std::to_string((int)roll) + ",\"needRoll\":" + std::to_string((int)needRoll) +
                  ",\"risk\":" + std::to_string(pr.risk) + ",\"sOk\":" + (pr.sOk == INT_MAX ? string("null") : std::to_string(pr.sOk)) +
                  ",\"portOn\":" + std::to_string((int)portOn) + ",\"nPort\":" + std::to_string(nPort) + ",\"V\":" + std::to_string(V) +
                  ",\"pa\":" + std::to_string((int)paOn) +
                  ",\"threads\":" + std::to_string(threads) + ",\"warm\":" + std::to_string((int)haveWarm) +
                  ",\"searchEnd\":" + jnum(searchEnd - t0) + ",\"deadline\":" + jnum(deadline - t0) +
                  ",\"pick\":" + std::to_string(pick) + ",\"todayBest\":" + std::to_string(tb) +
                  ",\"cands\":" + cs + ",\"thr\":" + th;
    }
    Cand& c = cands[pick];
    int maxB = B.brandIds.size();
    out.deficit = c.res.dayBrands < maxB || (c.rollMinB != INT_MAX && c.rollMinB < maxB);
    if (c.rollMinB != INT_MAX && c.rollMinB >= maxB) out.rollOkS = c.rollMinS;
    out.res = c.res; out.acts = c.acts; out.evalScore = c.evalScore;
    if (roll) out.next = c.rollPlan;
    out.self = c.self;
    out.pick = pick;
    for (auto& q : cands) { out.cActs.push_back(q.acts); out.cVal.push_back(q.evalScore + (roll && cands.size() >= 2 ? q.roll : 0.0) + q.aV); }
    return out;
}

// ---------------- argument parsing ----------------
struct Args {
    string mode, config, input, output, state;
    double time = 5;
    int threads = 1;
    double dayTime = 1.0;
    string types;
    int seed = 1, nref = -1;
    string teamsSpec;
    bool verbose = false;
    string params;
};

static Args parseArgs(int argc, char** argv) {
    Args a;
    if (argc > 1) a.mode = argv[1];
    for (int i = 2; i < argc; ++i) {
        string k = argv[i];
        auto nxt = [&]() { return i + 1 < argc ? string(argv[++i]) : string(); };
        if (k == "--config") a.config = nxt();
        else if (k == "--input") a.input = nxt();
        else if (k == "--output") a.output = nxt();
        else if (k == "--state") a.state = nxt();
        else if (k == "--time") a.time = atof(nxt().c_str());
        else if (k == "--threads") a.threads = atoi(nxt().c_str());
        else if (k == "--daytime") a.dayTime = atof(nxt().c_str());
        else if (k == "--types") a.types = nxt();
        else if (k == "--seed") a.seed = atoi(nxt().c_str());
        else if (k == "--nref") a.nref = atoi(nxt().c_str());
        else if (k == "--teams") a.teamsSpec = nxt();
        else if (k == "-v") a.verbose = true;
        else if (k == "--params") a.params = nxt();
    }
    return a;
}

static Params parseParams(const string& s) {
    Params P;
    std::stringstream ss(s);
    string tok;
    while (std::getline(ss, tok, ',')) {
        auto eq = tok.find('=');
        if (eq == string::npos) continue;
        string k = tok.substr(0, eq);
        double v = atof(tok.substr(eq + 1).c_str());
        if (k == "wServ") P.wServ = v;
        else if (k == "wTime") P.wTime = v;
        else if (k == "wRoad") P.wRoad = v;
        else if (k == "wFuelShort") P.wFuelShort = v;
        else if (k == "fsMode") P.fsMode = (int)v;
        else if (k == "fsK") P.fsK = v;
        else if (k == "fsStepVal") P.fsStepVal = v;
        else if (k == "pa") P.pa = (int)v;
        else if (k == "fuelPerStep") P.fuelPerStep = v;
        else if (k == "fuelDetourRate") P.fuelDetourRate = v;
        else if (k == "fuelCapShort") P.fuelCapShort = v;
        else if (k == "fpStepServ") P.fpStepServ = v;
        else if (k == "T0") P.T0 = v;
        else if (k == "warm") P.warm = (int)v;
        else if (k == "extraMoves") P.extraMoves = (int)v;
        else if (k == "T1") P.T1 = v;
        else if (k == "wJam") P.wJam = v;
        else if (k == "wJam2") P.wJam2 = v;
        else if (k == "jamLegs") P.jamLegs = v;
        else if (k == "jamNN") P.jamNN = (int)v;
        else if (k == "roll") P.roll = (int)v;
        else if (k == "rollFrac") P.rollFrac = v;
        else if (k == "rollGamma") P.rollGamma = v;
        else if (k == "rollServW") P.rollServW = v;
        else if (k == "aLam") P.aLam = v;
        else if (k == "aMode") P.aMode = (int)v;
        else if (k == "endPol") P.endPol = (int)v;
        else if (k == "endFrac") P.endFrac = v;
        else if (k == "endMax") P.endMax = v;
        else if (k == "endLam") P.endLam = v;
        else if (k == "endEps") P.endEps = v;
        else if (k == "endFillK") P.endFillK = (int)v;
        else if (k == "selRollServW") P.selRollServW = v;
        else if (k == "rollMinThreads") P.rollMinThreads = (int)v;
        else if (k == "rollMinSec") P.rollMinSec = v;
        else if (k == "portfolio") P.portfolio = (int)v;
        else if (k == "rollVirt") P.rollVirt = (int)v;
        else if (k == "rollAdaptive") P.rollAdaptive = (int)v;
        else if (k == "rollVirtMinSec") P.rollVirtMinSec = v;
        else if (k == "stopMv") P.stopMv = (int)v;
        else if (k == "stopCells") P.stopCells = (int)v;
        else if (k == "stationMv") P.stationMv = (int)v;
        else if (k == "soft") P.soft = (int)v;
        else if (k == "lamF0") P.lamF0 = v;
        else if (k == "lamS0") P.lamS0 = v;
        else if (k == "softTarget") P.softTarget = v;
        else if (k == "softRepairGap") P.softRepairGap = v;
        else if (k == "selPairTc3") P.selPairTc3 = v;
        else if (k == "selPosZ") P.selPosZ = v;
        else if (k == "selF1") P.selF1 = v;
        else if (k == "selF2") P.selF2 = v;
        else if (k == "selPosSe2") P.selPosSe2 = v;
        else if (k == "selPosSe3") P.selPosSe3 = v;
        else if (k == "selUpMax") P.selUpMax = (int)v;
        else if (k == "selTc1Guard") P.selTc1Guard = v;
        else if (k == "selUpBias") P.selUpBias = v;
        else if (k == "selSatTol") P.selSatTol = v;
        else if (k == "portShare") P.portShare = v;
        else if (k == "m3Share") P.m3Share = v;
        else if (k == "m3Esc1") P.m3Esc1 = (int)v;
        else if (k == "m3Esc2") P.m3Esc2 = (int)v;
        else if (k == "m3QMin") P.m3QMin = v;
        else if (k == "m3QMax") P.m3QMax = v;
        else if (k == "m3QStrong") P.m3QStrong = v;
        else if (k == "m3Beam") P.m3Beam = (int)v;
        else if (k == "m3Pol1") P.m3Pol1 = (int)v;
        else if (k == "m3Pol2") P.m3Pol2 = (int)v;
        else if (k == "m3Pol3") P.m3Pol3 = (int)v;
        else if (k == "m3PolT") P.m3PolT = v;
        else if (k == "m3T0") P.m3T0 = v;
        else if (k == "m3T1") P.m3T1 = v;
        else if (k == "m3PoolSA") P.m3PoolSA = (int)v;
        else if (k == "m3Ops") { P.m3Ops = (int)v; if (P.m3Ops & 0x1C0) throw std::runtime_error("m3Ops bits 6-8 removed"); }
        else if (k == "m3Lvl") P.m3Lvl = (int)v;
        else if (k == "pubGap") P.pubGap = v;
        else if (k == "subPolicy") P.subPolicy = (int)v;
        else if (k == "subTheta") P.subTheta = v;
        else if (k == "ubFreeze") P.ubFreeze = (int)v;
        else if (k == "ubGrace") P.ubGrace = v;
        else if (k == "ubTheta") P.ubTheta = v;
        else if (k == "ubTheta2") P.ubTheta2 = v;
        else if (k == "selDtMax") P.selDtMax = v;
        else if (k == "coverNew") P.coverNew = v;
        else if (k == "nref" || k == "dt" || k == "ego" || k == "opp" || k == "types" || k == "solo" || k == "sv") {}  // team keys (parseTeams)
        else if (k == "jpRoad" && v == 1) {}  // Japanese road counting is the only planner rule now (old spelling)
        else throw std::runtime_error("unknown param '" + k + "' (removed flags: see LICH_SU.md, src_np keeps them)");
    }
    return P;
}

static double budgetEnd(double t) {
    double margin = std::max(0.15, std::min(0.05 * t, 0.7));
    return std::max(0.05, t - margin);
}

// ---------------- type selection ----------------
static vector<int> heuristicTypes(const Board& B, int nRef) {
    int n = B.startPos.size();
    vector<int> types(n, 0);
    if (nRef <= 0 || n < 2) return types;
    // choose refuelers: most central starts (min sum of BFS steps to spots)
    vector<std::pair<long, int>> cand;
    for (int i = 0; i < n; ++i) {
        vector<int> d(B.N, INT_MAX);
        std::deque<int> q; d[B.startPos[i]] = 0; q.push_back(B.startPos[i]);
        while (!q.empty()) { int p = q.front(); q.pop_front(); for (int k = 0; k < 6; ++k) { int r = B.nb[p][k]; if (r >= 0 && d[r] == INT_MAX) { d[r] = d[p] + 1; q.push_back(r); } } }
        long sum = 0; for (auto& s : B.spots) sum += (d[s.pos] == INT_MAX ? 1000 : d[s.pos]);
        cand.push_back({sum, i});
    }
    std::sort(cand.begin(), cand.end());
    for (int k = 0; k < nRef && k < n - 1; ++k) types[cand[k].second] = 1;
    return types;
}

static int defaultRefCount(const Board& B) {
    int n = B.startPos.size();
    if (n <= 3) return 1;
    (void)n;
    return 1;  // measured: 1 refueler beats 2-3 even with 8 agents on practice maps
}

// ---------------- offline match (single team, players as in config) ----------------
static string g_cfgText;  // raw config JSON (match mode), for ALPHA_DUMP
// ---------------- answer on disk (what the client submits) ----------------
// The client submits every new answer and the server keeps the last one; TC4 = time of that last submission.
// policy 0: write a plan that beats the disk by today's (TC1,TC2,TC3), any forced plan, and the final pick.
// policy 1/2: write only when truly better (see Params::subPolicy). Used by day mode (with a file) and by offline
// matches (no file), so full-match runs execute exactly the plan that would be on the server.
// upper bound of today's (brands, servings): a patrol can collect at spot k only if it can reach k within today's
// steps (Dijkstra on step costs with today's road status; fuel ignored, so the bound stays valid); each patrol collects
// once per spot and day, a spot serves at most its stock.
static void dayUpperBound(const Board& B, const DayInput& D, int& ubB, int& ubS) {
    const int nS = (int)B.spots.size();
    vector<int> reach(nS, 0), dist;
    for (auto& ag : D.agents) {
        if (ag.kind != PATROL) continue;
        cellTimes(B, D.road, ag.pos, D.steps, dist);
        for (int k = 0; k < nS; ++k) if (dist[B.spots[k].pos] <= D.steps) ++reach[k];
    }
    vector<char> has(std::max(1, B.nBrands), 0);
    ubS = 0;
    for (int k = 0; k < nS; ++k) {
        if (B.spots[k].stock <= 0 || reach[k] == 0) continue;
        ubS += std::min(B.spots[k].stock, reach[k]);
        has[B.spots[k].brand] = 1;
    }
    ubB = (int)std::count(has.begin(), has.end(), 1);
}

struct AnswerDisk {
    const Board& B;
    DayInput D;
    History h;
    int policy;
    double theta;
    double tol;               // Params::subTol (x wServ): loss of planner value allowed for a TC1-3 gain today
    string path;
    double t0;
    std::mutex mu;
    DayResult best;
    vector<vector<int>> acts;
    double val = NAN;         // planner value of the plan on disk (base params), NAN if unknown
    double bestSeen = NAN;    // policy 2: best planner value offered so far (a TC1-3 gain may cost at most theta below it)
    vector<int> roadCount;    // road ticks of the plan on disk
    double tLast = 0;         // time of the last write, from t0
    int nWrites = 0;
    string timeline;          // (time from t0, brands, servings) of every write
    int ubB = 0, ubS = 0;     // today's upper bound (dayUpperBound)
    int freeze = 0;           // Params::ubFreeze
    double grace = 0, ubTh = 0, ubTh2 = 0;
    double tHit = -1;         // time of the first write that reached the bound (-1 = never)
    int nPost = 0;            // writes after the first one at the bound
    double gainPost = 0;      // sum of the value gains of those writes
    string postTel;           // [time, gain] of each of those writes
    bool atUB(const DayResult& r) const { return ubS > 0 && r.dayBrands >= ubB && r.dayServings >= ubS; }
    // ubFreeze: true when the plan on disk is final (at the bound); within the grace a better-valued plan at the bound
    // may still replace it
    bool frozen(const vector<vector<int>>& a, const DayResult& r, double v) {
        if (!freeze || nWrites == 0 || !atUB(best)) return false;
        if (freeze >= 2) {  // no time window: only a clear gain for the days after justifies a resubmission
            if (atUB(r) && a != acts && !std::isnan(v) && !std::isnan(val) && v >= val + ubTh2) put(a, r, v);
            return true;
        }
        if (nowSec() - t0 < grace && atUB(r) && a != acts && !std::isnan(v) && !std::isnan(val) && v >= val + ubTh) put(a, r, v);
        return true;
    }
    AnswerDisk(const Board& b, const DayInput& d, const History& hh, const Params& P, const string& p, double tz)
        : B(b), D(d), h(hh), policy(P.subPolicy), theta(P.subTheta * P.wServ), tol(0), path(p), t0(tz) {
        dayUpperBound(B, D, ubB, ubS);
        freeze = P.ubFreeze; grace = P.ubGrace; ubTh = P.ubTheta * P.wServ; ubTh2 = P.ubTheta2 * P.wServ;
        acts.assign(D.agents.size(), vector<int>{-D.steps});
        best = simulateDay(B, D, acts, h);
        roadCount = best.roadCount;
        if (!path.empty()) writeAtomic(path, actsJson(acts));  // immediate fallback: everyone waits
    }
    void put(const vector<vector<int>>& a, const DayResult& r, double v) {
        if (tHit >= 0) {
            ++nPost;
            double g = (!std::isnan(v) && !std::isnan(val)) ? v - val : NAN;
            if (!std::isnan(g)) gainPost += g;
            postTel += (postTel.empty() ? "[" : ",[") + jnum(nowSec() - t0) + "," + jnum(g) + "]";
        }
        best = r; acts = a; val = v; roadCount = r.roadCount;
        if (!path.empty()) writeAtomic(path, actsJson(a));
        tLast = nowSec() - t0; ++nWrites;
        if (tHit < 0 && atUB(r)) tHit = tLast;
        timeline += (timeline.empty() ? "[[" : ",[") + jnum(tLast) + "," + std::to_string(r.dayBrands) + "," + std::to_string(r.dayServings) + "]";
    }
    // truly better (policy 1): higher today's key without losing more than theta of planner value, or planner value +theta
    bool worth(const DayResult& r, double v, double vDisk, double vRef) const {
        bool known = !std::isnan(v) && !std::isnan(vDisk);
        if (scoreBetter(r, best)) return !known || v >= std::max(vDisk, std::isnan(vRef) ? vDisk : vRef) - tol;
        return known && v >= vDisk + theta;
    }
    void offer(const vector<vector<int>>& a, bool force, double v) {
        DayResult r = simulateDay(B, D, a, h);
        std::lock_guard<std::mutex> lk(mu);
        if (!r.valid) return;
        if (frozen(a, r, v)) return;
        if (policy == 0) { if (force || scoreBetter(r, best)) put(a, r, v); return; }
        if (a == acts) return;
        double ref = policy >= 2 ? bestSeen : NAN;
        if (!std::isnan(v) && (std::isnan(bestSeen) || v > bestSeen)) bestSeen = v;
        if (!best.valid || worth(r, v, val, ref)) put(a, r, v);
    }
    bool peek(vector<vector<int>>& a, double& v) {
        std::lock_guard<std::mutex> lk(mu);
        if (!best.valid) return false;
        a = acts; v = val;
        return true;
    }
    void final(const PlanOut& po) {
        DayResult r = simulateDay(B, D, po.acts, h);
        std::lock_guard<std::mutex> lk(mu);
        if (!r.valid) return;
        if (freeze >= 2 && nWrites > 0 && atUB(best)) {  // the final pick vs the disk plan on today + rollout days if both rolled
            if (!atUB(r) || po.acts == acts) return;
            int j = -1;
            for (size_t q = 0; q < po.cActs.size(); ++q) if (po.cActs[q] == acts) { j = (int)q; break; }
            if (j >= 0 && po.pick >= 0) { if (po.cVal[po.pick] >= po.cVal[j] + ubTh2) put(po.acts, r, val + (po.cVal[po.pick] - po.cVal[j])); }
            else if (!std::isnan(val) && po.evalScore >= val + ubTh2) put(po.acts, r, po.evalScore);
            return;
        }
        if (frozen(po.acts, r, po.evalScore)) return;
        if (policy == 0) { put(po.acts, r, po.evalScore); return; }
        if (po.acts == acts) return;
        if (!best.valid) { put(po.acts, r, po.evalScore); return; }
        // compare on the same footing: both rollout candidates -> today + rollout days; else today's planner value
        int j = -1;
        for (size_t q = 0; q < po.cActs.size(); ++q) if (po.cActs[q] == acts) { j = (int)q; break; }
        if (j >= 0 && po.pick >= 0) { if (worth(r, po.cVal[po.pick], po.cVal[j], NAN)) put(po.acts, r, po.evalScore); }
        else if (worth(r, po.evalScore, val, policy >= 2 ? bestSeen : NAN)) put(po.acts, r, po.evalScore);
    }
};

struct MatchOut { Score score; vector<int> dayBrands, dayServ; bool allValid = true; };

// telemetry: patrols at dusk that are short of fuel for the next day (fuel < min(F, next steps x fuelPerStep)), not on a
// refueler's cell, and reach no refueler with the fuel they have (fuel cost by departure terrain). 0 on the last day.
static int countStranded(const Board& B, const vector<Agent>& end, int nextSteps, double fuelPerStep) {
    if (nextSteps <= 0) return 0;
    vector<int> refPos;
    for (auto& a : end) if (a.kind != PATROL) refPos.push_back(a.pos);
    if (refPos.empty()) return 0;
    const double need = std::min<double>(B.fuelLimit, nextSteps * fuelPerStep);
    vector<char> isRef(B.N, 0);
    for (int p : refPos) isRef[p] = 1;
    vector<int> dist(B.N);
    int cnt = 0;
    for (auto& a : end) {
        if (a.kind != PATROL || isRef[a.pos] || a.fuel >= need) continue;
        std::fill(dist.begin(), dist.end(), INT_MAX);
        typedef std::pair<int, int> QE;
        std::priority_queue<QE, vector<QE>, std::greater<QE>> pq;
        dist[a.pos] = 0; pq.push({0, a.pos});
        bool reach = false;
        while (!pq.empty() && !reach) {
            auto [d, p] = pq.top(); pq.pop();
            if (d != dist[p]) continue;
            if (isRef[p]) { reach = true; break; }
            int w = Board::fuelCost(B.cell[p]);
            if (d + w > a.fuel) continue;
            for (int q : B.nb[p]) if (q >= 0 && d + w < dist[q]) { dist[q] = d + w; pq.push({dist[q], q}); }
        }
        if (!reach) ++cnt;
    }
    return cnt;
}

static MatchOut runMatch(const Board& B, const vector<int>& types, double dayTime, int threads, const Params& P,
                         int seed, bool verbose) {
    MatchOut mo;
    int n = types.size();
    vector<Agent> ag(n);
    for (int i = 0; i < n; ++i) ag[i] = {types[i], B.startPos[i], types[i] == PATROL ? B.fuelLimit : 0};
    History h; h.matchBrands.assign(B.nBrands, 0);
    vector<int> cnt1(B.N, 0), cnt2(B.N, 0);
    CellPlan warm;
    int riskFlag = 0, sOk = INT_MAX;
    int nd = B.daySteps.size();
    if (getenv("ALPHA_DAYS")) nd = std::min(nd, atoi(getenv("ALPHA_DAYS")));
    for (int d = 0; d < nd; ++d) {
        DayProblem pr;
        pr.B = &B; pr.day = d; pr.agents = ag; pr.hist = h;
        pr.own1 = cnt1; pr.own2 = cnt2;
        pr.risk = riskFlag; pr.sOk = sOk;
        pr.road.assign(B.N, 0);
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD)
            pr.road[c] = B.roadStatusFromTraffic((double)(cnt1[c] + cnt2[c]) / B.players);
        double t0 = nowSec();
        if (getenv("ALPHA_DUMP") && !g_cfgText.empty()) {
            // write this day's arena input (players as in the config, no others) for offline day experiments
            std::ostringstream o;
            o << "{\"config\":" << g_cfgText << ",\"day\":{\"day\":" << d << ",\"agents\":[";
            for (int i = 0; i < n; ++i) o << (i ? "," : "") << "{\"kind\":" << ag[i].kind << ",\"pos\":" << ag[i].pos << ",\"fuel\":" << ag[i].fuel << "}";
            o << "],\"traffics\":[";
            bool first = true;
            for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) { o << (first ? "" : ",") << "{\"pos\":" << c << ",\"status\":" << (int)pr.road[c] << "}"; first = false; }
            o << "]},\"history\":{\"match_brands\":[";
            first = true;
            for (int b = 0; b < (int)h.matchBrands.size(); ++b) if (h.matchBrands[b]) { o << (first ? "" : ",") << b; first = false; }
            o << "],\"daily_sum\":" << h.dailySum << ",\"servings\":" << h.servings << "},\"others\":[]}";
            writeAtomic(string(getenv("ALPHA_DUMP")) + "/day" + std::to_string(d) + ".json", o.str());
            std::ostringstream rd;
            rd << "day " << d - 1 << " " << B.N << "\n";
            for (int c = 0; c < B.N; ++c) rd << c << " " << cnt1[c] << " " << cnt2[c] << "\n";
            writeAtomic(string(getenv("ALPHA_DUMP")) + "/road" + std::to_string(d) + ".txt", rd.str());
        }
        DayInput D; D.day = d; D.steps = B.daySteps[d]; D.agents = ag; D.road = pr.road;
        std::unique_ptr<AnswerDisk> disk;
        std::function<void(const vector<vector<int>>&, bool, double)> telHook = nullptr;
        if (P.subPolicy >= 1 || P.ubFreeze) {  // the executed plan is the last one the submission policy would have written
            disk.reset(new AnswerDisk(B, D, h, P, string(), t0));
            AnswerDisk* dp = disk.get();
            telHook = [dp](const vector<vector<int>>& a, bool f, double v) { dp->offer(a, f, v); };
        } else if (g_stats && verbose) telHook = [](const vector<vector<int>>&, bool, double) {};  // telemetry only (no-op)
        std::function<bool(vector<vector<int>>&, double&)> peek = nullptr;
        if (disk) { AnswerDisk* dp = disk.get(); peek = [dp](vector<vector<int>>& a, double& v) { return dp->peek(a, v); }; }
        PlanOut po = planDay(pr, t0 + dayTime, threads, P, seed * 7919 + d, telHook, P.warm ? &warm : nullptr, peek);
        if (disk) { disk->final(po); po.acts = disk->acts; }
        warm = po.next;
        if (po.deficit) riskFlag = 1;
        if (d >= 1 && po.res.valid && po.res.dayBrands >= (int)B.brandIds.size()) sOk = std::min(sOk, B.daySteps[d]);
        double el = nowSec() - t0;
        if (!po.res.valid) { mo.allValid = false; if (verbose) std::fprintf(stderr, "day %d INVALID\n", d); }
        DayResult r = simulateDay(B, D, po.acts, h);
        if (!r.valid) { mo.allValid = false; vector<vector<int>> w(n, vector<int>{-D.steps}); r = simulateDay(B, D, w, h); }
        if (g_stats && verbose) {
            int fmin = INT_MAX; long fsum = 0;
            for (auto& x : r.endAgents) if (x.kind == PATROL) { fmin = std::min(fmin, x.fuel); fsum += x.fuel; }
            statsWrite("{\"mode\":\"match_day\",\"day\":" + std::to_string(d) + ",\"S\":" + std::to_string(D.steps) +
                       ",\"dayTime\":" + jnum(dayTime) + ",\"brands\":" + std::to_string(r.dayBrands) + ",\"serv\":" +
                       std::to_string(r.dayServings) + ",\"newBrands\":" + std::to_string(r.newMatchBrands) +
                       ",\"valid\":" + std::to_string((int)r.valid) + ",\"iters\":" + std::to_string(po.iters) +
                       ",\"deficit\":" + std::to_string((int)po.deficit) + ",\"endFuelMin\":" + (fmin == INT_MAX ? string("null") : std::to_string(fmin)) +
                       ",\"endFuelSum\":" + std::to_string(fsum) +
                       ",\"strand\":" + std::to_string(countStranded(B, r.endAgents, d + 1 < (int)B.daySteps.size() ? B.daySteps[d + 1] : 0, P.fuelPerStep)) +
                       (disk ? ",\"tLast\":" + jnum(disk->tLast) + ",\"nWrites\":" + std::to_string(disk->nWrites) +
                               ",\"ubB\":" + std::to_string(disk->ubB) + ",\"ubS\":" + std::to_string(disk->ubS) +
                               ",\"ubHit\":" + std::to_string((int)disk->atUB(disk->best)) + ",\"tHit\":" + jnum(disk->tHit) +
                               ",\"nPost\":" + std::to_string(disk->nPost) + ",\"gainPost\":" + jnum(disk->gainPost) +
                               ",\"post\":" + ("[" + disk->postTel + "]") : string("")) +
                       (po.tel.empty() ? string("") : "," + po.tel) + "}");
        }
        cnt2 = cnt1; cnt1 = r.roadCount;
        h = r.histAfter; ag = r.endAgents;
        mo.dayBrands.push_back(r.dayBrands); mo.dayServ.push_back(r.dayServings);
        if (verbose) {
            std::fprintf(stderr, "day %d steps %d: brands %d serv %d | match %d/%d sum %d serv %d | iters %ld %.2fs | fuel",
                         d, D.steps, r.dayBrands, r.dayServings, r.score.matchBrands, (int)B.brandIds.size(),
                         r.score.dailySum, r.score.servings, po.iters, el);
            for (auto& a : ag) if (a.kind == PATROL) std::fprintf(stderr, " %d", a.fuel);
            { int nb = 0, nj = 0, rt = 0; for (int c = 0; c < B.N; ++c) { nb += pr.road[c] == 1; nj += pr.road[c] == 2; rt += r.roadCount[c]; }
              std::fprintf(stderr, " | road busy %d jam %d ticks %d", nb, nj, rt); }
            std::fprintf(stderr, " | waits");
            for (auto& ac : po.acts) { int w = 0; for (int x : ac) if (x < 0) w -= x; std::fprintf(stderr, " %d", w); }
            std::fprintf(stderr, "\n");
        }
        mo.score = r.score;
    }
    return mo;
}


// ---------------- offline multi-team league (shared road traffic) ----------------
// ego: plans after every other team has played, with all threads (spec key "ego=1"; "opp=0" is accepted for old scripts)
struct TeamSpec { string kind = "alpha"; Params P; int nref = -1; double dt = -1; string name; bool ego = false; string types; string sv; bool solo = false; };

static vector<TeamSpec> parseTeams(const string& s) {
    vector<TeamSpec> out;
    std::stringstream ss(s);
    string tok;
    while (std::getline(ss, tok, ';')) {
        if (tok.empty()) continue;
        TeamSpec t;
        t.name = tok;
        auto c = tok.find(':');
        t.kind = tok.substr(0, c);
        string rest = (c == string::npos) ? "" : tok.substr(c + 1);
        if (t.kind != "ext") t.P = parseParams(rest);
        std::stringstream rs(rest);
        string kv;
        while (std::getline(rs, kv, ',')) {
            auto eq = kv.find('=');
            if (eq == string::npos) continue;
            if (kv.substr(0, eq) == "nref") t.nref = atoi(kv.substr(eq + 1).c_str());
            if (kv.substr(0, eq) == "dt") t.dt = atof(kv.substr(eq + 1).c_str());
            if (kv.substr(0, eq) == "ego") t.ego = atoi(kv.substr(eq + 1).c_str()) != 0;
            if (kv.substr(0, eq) == "opp") {   // old spelling of ego; the simulated-opponent modes 1/2 were removed (see LICH_SU.md)
                if (atoi(kv.substr(eq + 1).c_str()) != 0) throw std::runtime_error("opp=1/2 removed; use src_np");
                t.ego = true;
            }
            if (kv.substr(0, eq) == "types") t.types = kv.substr(eq + 1);
            if (kv.substr(0, eq) == "solo") t.solo = atoi(kv.substr(eq + 1).c_str()) != 0;  // ext: plans alone on the machine (multi-threaded outside solver)
            if (kv.substr(0, eq) == "sv") t.sv = kv.substr(eq + 1);                        // ext: solver id passed to $NP_EXT_CMD
        }
        out.push_back(t);
    }
    return out;
}

// jammer: park every agent on the busiest road cells (by last-day total counts) reachable today
static vector<vector<int>> jamPlan(const Board& B, const vector<Agent>& ag, const vector<int8_t>& road, int S,
                                   const vector<int>& lastCnt, Rng& rng) {
    int n = ag.size();
    vector<vector<int>> acts(n);
    vector<int> roads;
    for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) roads.push_back(c);
    std::sort(roads.begin(), roads.end(), [&](int x, int y) { return lastCnt[x] != lastCnt[y] ? lastCnt[x] > lastCnt[y] : x < y; });
    vector<char> taken(B.N, 0);
    for (int i = 0; i < n; ++i) {
        // dijkstra by time
        vector<int> dist(B.N, INT_MAX), par(B.N, -1);
        std::priority_queue<std::pair<int, int>, vector<std::pair<int, int>>, std::greater<>> pq;
        dist[ag[i].pos] = 0; pq.push({0, ag[i].pos});
        while (!pq.empty()) {
            auto [d, p] = pq.top(); pq.pop();
            if (d != dist[p]) continue;
            int st = Board::stepCost(B.cell[p], road[p]);
            for (int k = 0; k < 6; ++k) { int q = B.nb[p][k]; if (q >= 0 && d + st < dist[q]) { dist[q] = d + st; par[q] = p; pq.push({dist[q], q}); } }
        }
        int target = -1;
        int lim = std::min<int>(roads.size(), 40);
        for (int t = 0; t < lim; ++t) {
            int c = roads[(lastCnt[roads[0]] == 0) ? rng.nextInt(roads.size()) : t];
            if (taken[c] || dist[c] > S / 2) continue;
            int fuelNeed = 0;
            for (int x = c; x != ag[i].pos; x = par[x]) fuelNeed += Board::fuelCost(B.cell[par[x]]);
            if (ag[i].kind == PATROL && fuelNeed > ag[i].fuel) continue;
            target = c; break;
        }
        if (target < 0) { acts[i] = {-S}; continue; }
        taken[target] = 1;
        vector<int> cells;
        for (int x = target; x != ag[i].pos; x = par[x]) cells.push_back(x);
        cells.push_back(ag[i].pos);
        std::reverse(cells.begin(), cells.end());
        int t = 0;
        for (size_t k = 0; k + 1 < cells.size(); ++k) {
            for (int d = 0; d < 6; ++d) if (B.nb[cells[k]][d] == cells[k + 1]) { acts[i].push_back(d); break; }
            t += Board::stepCost(B.cell[cells[k]], road[cells[k]]);
        }
        if (t < S) acts[i].push_back(-(S - t));
    }
    return acts;
}

// NP-B: outside solver as an opponent. $NP_EXT_CMD <solver> <dir> <day> <ms> <seed> reads <dir>/day.json, writes <dir>/acts.json
static vector<vector<int>> extPlan(const Board& B, const string& sv, const string& dir, int day, int ms, uint64_t seed,
                                   const vector<Agent>& ag, const vector<int8_t>& road, const vector<vector<Agent>>& dawn, int me) {
    {
        auto put = [&](std::ofstream& f, const vector<Agent>& v) {
            for (size_t i = 0; i < v.size(); ++i)
                f << (i ? "," : "") << "{\"kind\":" << v[i].kind << ",\"pos\":" << v[i].pos << ",\"fuel\":" << (v[i].kind == PATROL ? v[i].fuel : B.fuelLimit) << "}";
        };
        std::ofstream f(dir + "/day.json");
        f << "{\"endsAt\":0,\"day\":" << day << ",\"agents\":[";
        put(f, ag);
        f << "],\"others\":[";
        for (int q = 0, id = 0; q < (int)dawn.size(); ++q) if (q != me) { f << (id ? "," : "") << "{\"id\":" << id << ",\"agents\":["; put(f, dawn[q]); f << "]}"; ++id; }
        f << "],\"traffics\":[";
        bool first = true;
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) { f << (first ? "" : ",") << "{\"pos\":" << c << ",\"status\":" << (int)road[c] << "}"; first = false; }
        f << "]}";
    }
    std::remove((dir + "/acts.json").c_str());
    const char* cmd = getenv("NP_EXT_CMD");
    if (!cmd) throw std::runtime_error("NP_EXT_CMD not set");
    std::ostringstream o;
    o << cmd << " " << sv << " " << dir << " " << day << " " << ms << " " << seed;
    int rc = std::system(o.str().c_str());
    vector<vector<int>> acts;
    if (rc != 0) return acts;
    js::Value v = js::parseFile(dir + "/acts.json");
    for (auto& r : v.a) { vector<int> x; for (auto& q : r.a) x.push_back((int)q.n); acts.push_back(x); }
    return acts;
}


// the rules our planner uses: Japanese road counting (after the moves of a step); fuel checked at departure, which is stricter than
// the Japanese rule (checked on arrival), so every plan is legal on the real server. (early=2 = Japanese fuel was measured and dropped.)
static void plannerRules(Board& B) { B.jpRoad = true; B.jpFuel = false; }

static int modeLeague(const Args& a) {
    js::Value cfg = withAgents(js::parseFile(a.config));
    Board B = Board::fromJson(cfg);
    vector<TeamSpec> teams = parseTeams(a.teamsSpec);
    int T = teams.size();
    B.players = T;
    B.jpFuel = B.jpRoad = true;   // the referee follows the Japanese rules
    Board Bp = B;
    plannerRules(Bp);
    int n = B.startPos.size();
    struct TS { vector<int> types; vector<Agent> ag; History h; CellPlan warm; bool allValid = true; double maxT = 0; vector<int> o1, o2; int risk = 0; int sOk = INT_MAX; };
    vector<TS> st(T);
    vector<int> extFail(T, 0);
    auto extDir = [&](int k) { const char* r = getenv("NP_EXT_ROOT"); return string(r ? r : ".") + "/t" + std::to_string(k); };
    for (int k = 0; k < T; ++k) {
        auto& t = st[k];
        if (teams[k].kind == "jam") { t.types.assign(n, 1); t.types[0] = 0; }
        else t.types = heuristicTypes(B, teams[k].nref >= 0 ? teams[k].nref : defaultRefCount(B));
        if ((int)teams[k].types.size() == n) for (int i = 0; i < n; ++i) t.types[i] = teams[k].types[i] - '0';
        if (teams[k].kind == "ext") {
            js::Value v = js::parseFile(extDir(k) + "/kinds.json");
            if ((int)v.a.size() != n) throw std::runtime_error("bad kinds.json of team " + std::to_string(k));
            for (int i = 0; i < n; ++i) t.types[i] = (int)v.a[i].n == 1 ? REFUEL : PATROL;
        }
        t.ag.resize(n);
        for (int i = 0; i < n; ++i) t.ag[i] = {t.types[i], B.startPos[i], t.types[i] == PATROL ? B.fuelLimit : 0};
        t.h.matchBrands.assign(B.nBrands, 0);
    }
    vector<int> cnt1(B.N, 0), cnt2(B.N, 0);
    Rng rng(a.seed);
    for (int d = 0; d < (int)B.daySteps.size(); ++d) {
        int S = B.daySteps[d];
        vector<int8_t> road(B.N, 0);
        int nBusy = 0, nJam = 0;
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) {
            road[c] = B.roadStatusFromTraffic((double)(cnt1[c] + cnt2[c]) / B.players);
            nBusy += road[c] == 1; nJam += road[c] == 2;
        }
        vector<int> newCnt(B.N, 0);
        // the state every team sees at dawn; other teams plan first, in parallel, one thread each; egos last, all threads
        vector<vector<Agent>> dawn(T);
        for (int k = 0; k < T; ++k) dawn[k] = st[k].ag;
        vector<vector<vector<int>>> acts(T);
        auto planOne = [&](int k, int thr, double t0) {
            auto& t = st[k];
            if (teams[k].kind == "alpha") {
                DayProblem pr; pr.B = &Bp; pr.day = d; pr.agents = t.ag; pr.road = road; pr.hist = t.h;
                pr.own1 = t.o1; pr.own2 = t.o2; pr.risk = t.risk; pr.sOk = t.sOk;
                double dt = teams[k].dt > 0 ? teams[k].dt : a.dayTime;
                PlanOut po = planDay(pr, t0 + dt, thr, teams[k].P, a.seed * 131 + d * 17 + k, nullptr,
                                     teams[k].P.warm ? &t.warm : nullptr);
                t.warm = po.next;
                if (po.deficit) t.risk = 1;
                if (d >= 1 && po.res.valid && po.res.dayBrands >= (int)B.brandIds.size()) t.sOk = std::min(t.sOk, S);
                acts[k] = po.acts;
            } else if (teams[k].kind == "ext") {
                double dt = teams[k].dt > 0 ? teams[k].dt : a.dayTime;
                acts[k] = extPlan(B, teams[k].sv, extDir(k), d, (int)(dt * 1000), a.seed * 131 + d * 17 + k, t.ag, road, dawn, k);
                if ((int)acts[k].size() != n) { ++extFail[k]; acts[k].assign(n, vector<int>{-S}); }
            } else if (teams[k].kind != "jam") acts[k].assign(n, vector<int>{-S});
        };
        auto play = [&](int k) {
            auto& t = st[k];
            DayInput D; D.day = d; D.steps = S; D.agents = t.ag; D.road = road; D.lateFuel = teams[k].kind == "ext";
            DayResult r = simulateDay(B, D, acts[k], t.h);
            if (!r.valid) {
                std::printf("INVALID team %d day %d: %s\n", k, d, r.error.c_str());
                if (teams[k].kind == "ext") { int q = std::system(("cp -r " + extDir(k) + " " + extDir(k) + "_bad_d" + std::to_string(d)).c_str()); (void)q; }
                t.allValid = false; r = simulateDay(B, D, vector<vector<int>>(n, vector<int>{-S}), t.h);
            }
            for (int c = 0; c < B.N; ++c) newCnt[c] += r.roadCount[c];
            t.o2 = t.o1; t.o1 = r.roadCount;
            t.h = r.histAfter; t.ag = r.endAgents;
        };
        {
            vector<int> L;
            for (int k = 0; k < T; ++k) if (!teams[k].ego && teams[k].kind != "jam" && !teams[k].solo) L.push_back(k);
            std::atomic<int> nx{0};
            auto w = [&]() { for (int i; (i = nx++) < (int)L.size();) { double q = nowSec(); planOne(L[i], 1, q); st[L[i]].maxT = std::max(st[L[i]].maxT, nowSec() - q); } };
            vector<std::thread> th;
            for (int i = 1; i < std::min<int>(a.threads, L.size()); ++i) th.emplace_back(w);
            w();
            for (auto& x : th) x.join();
            for (int k = 0; k < T; ++k) if (teams[k].solo) { double q = nowSec(); planOne(k, 1, q); st[k].maxT = std::max(st[k].maxT, nowSec() - q); }
            for (int k = 0; k < T; ++k) if (!teams[k].ego) { if (teams[k].kind == "jam") acts[k] = jamPlan(B, st[k].ag, road, S, cnt1, rng); play(k); }
        }
        for (int k = 0; k < T; ++k) if (teams[k].ego) {
            double t0 = nowSec();
            planOne(k, a.threads, t0);
            st[k].maxT = std::max(st[k].maxT, nowSec() - t0);
            {   // accuracy of tomorrow's road forecast, given the plan really played
                DayInput D; D.day = d; D.steps = S; D.agents = st[k].ag; D.road = road;
                DayResult r = simulateDay(B, D, acts[k], st[k].h);
                vector<int8_t> f = predictRoad(B, road, st[k].o1, st[k].o2, r.roadCount);
                int ok = 0, nr = 0, cg = 0;
                for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) {
                    int tr = B.roadStatusFromTraffic((double)(newCnt[c] + r.roadCount[c] + cnt1[c]) / B.players);
                    ++nr; ok += tr == f[c]; cg += tr > 0;
                }
                std::printf("ROAD day %d ok %d of %d congested %d\n", d, ok, nr, cg);
            }
            play(k);
        }
        cnt2 = cnt1; cnt1 = newCnt;
        if (a.verbose) {
            std::fprintf(stderr, "day %d S=%d busy %d jam %d |", d, S, nBusy, nJam);
            for (int k = 0; k < T; ++k) {
                int mb = 0; for (char c : st[k].h.matchBrands) mb += c;
                std::fprintf(stderr, " %d/%d/%d", mb, st[k].h.dailySum, st[k].h.servings);
            }
            std::fprintf(stderr, "\n");
        }
    }
    vector<int> order(T);
    std::iota(order.begin(), order.end(), 0);
    auto sc = [&](int k) { Score s; for (char c : st[k].h.matchBrands) s.matchBrands += c; s.dailySum = st[k].h.dailySum; s.servings = st[k].h.servings; return s; };
    std::stable_sort(order.begin(), order.end(), [&](int x, int y) { return sc(y) < sc(x); });
    for (int rk = 0; rk < T; ++rk) {
        int k = order[rk];
        Score s = sc(k);
        std::printf("LEAGUE rank %d team %d %s brands %d daily %d serv %d valid %d\n", rk + 1, k, teams[k].name.c_str(),
                    s.matchBrands, s.dailySum, s.servings, (int)st[k].allValid);
        if (teams[k].kind == "ext") std::printf("EXT team %d fail %d maxT %.2f\n", k, extFail[k], st[k].maxT);
        if (teams[k].ego) std::printf("EGO team %d maxT %.2f\n", k, st[k].maxT);
    }
    return 0;
}

// Network A, labels: --input has one line per day {"day","me":[agents],"teams":[[agents]],"acts":[[plan]],"traffics"} of one match, all days in order.
// For every day with two days after it: end states of --nref distinct plans found from our dawn state, each rolled out over the next two days
// (env NA_K times, --time s per day) on the REAL roads: other teams' true moves + our own use. NA_T2 > 0: a second set with NA_T2 s.
static int modeEnda(const Args& a) {
    Board B = Board::fromJson(withAgents(js::parseFile(a.config)));
    Board Bo = B; Bo.jpFuel = Bo.jpRoad = true;   // referee of the recorded moves
    B.jpRoad = true;                              // our planner (opp=0,jpRoad=1)
    js::Value in = js::parseFile(a.input);
    auto envd = [](const char* k, double v) { const char* s = getenv(k); return s ? atof(s) : v; };
    const int K = (int)envd("NA_K", 8), K2 = (int)envd("NA_K2", 4), EV = std::max(1, (int)envd("NA_EVERY2", 4)), NC = a.nref > 0 ? a.nref : 12;
    const double tc = envd("NA_TC", 1.0), T2 = envd("NA_T2", 0);
    const int nd = B.daySteps.size(), nr = in.a.size(), n = B.startPos.size();
    if (nr != nd) throw std::runtime_error("need every day of the match");
    vector<vector<int>> oth(nd, vector<int>(B.N, 0));
    vector<vector<int8_t>> road(nd, vector<int8_t>(B.N, 0));
    vector<vector<Agent>> me(nd);
    auto rd = [&](const js::Value& v) { vector<Agent> g; for (auto& x : v.a) { int kd = (int)x["kind"].i(); g.push_back({kd, (int)x["pos"].i(), kd == PATROL ? (int)x["fuel"].i() : 0}); } return g; };
    History h0; h0.matchBrands.assign(std::max(1, B.nBrands), 0);
    for (int d = 0; d < nd; ++d) {
        auto& rec = in.a[d];
        if ((int)rec["day"].i() != d) throw std::runtime_error("days out of order");
        for (auto& t : rec["traffics"].a) road[d][(int)t["pos"].i()] = (int8_t)t["status"].i();
        me[d] = rd(rec["me"]);
        for (size_t k = 0; k < rec["teams"].a.size(); ++k) {
            DayInput D; D.day = d; D.steps = B.daySteps[d]; D.road = road[d]; D.agents = rd(rec["teams"].a[k]);
            vector<vector<int>> ac;
            for (auto& r : rec["acts"].a[k].a) { vector<int> y; for (auto& q : r.a) y.push_back((int)q.n); ac.push_back(y); }
            DayResult r = simulateDay(Bo, D, ac, h0);
            if (!r.valid) { std::fprintf(stderr, "invalid day %d team %zu: %s\n", d, k, r.error.c_str()); r = simulateDay(Bo, D, vector<vector<int>>(n, vector<int>{-D.steps}), h0); }
            for (int c = 0; c < B.N; ++c) oth[d][c] += r.roadCount[c];
        }
    }
    auto status = [&](const vector<int>& x, const vector<int>& y, const vector<int>& u, const vector<int>& v) {
        vector<int8_t> s(B.N, 0);
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) s[c] = (int8_t)B.roadStatusFromTraffic((double)(x[c] + y[c] + u[c] + v[c]) / B.players);
        return s;
    };
    auto rs = [&](const vector<int8_t>& s) { string o; for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) o += char('0' + s[c]); return o; };
    const vector<int> zero(B.N, 0);
    vector<vector<int>> own(nd, zero);   // our real road use of each day, if recorded ("own": {cell: ticks})
    bool hasOwn = true;
    for (int d = 0; d < nd; ++d) { if (!in.a[d].has("own")) { hasOwn = false; continue; } for (auto& kv : in.a[d]["own"].o) own[d][atoi(kv.first.c_str())] = (int)kv.second.i(); }
    Params Q = parseParams(a.params); Q.pa = 0; Q.roll = 0; Q.portfolio = 0; Q.subPolicy = 0;
    for (int d = 0; d + 2 < nd; ++d) {
        History h; h.matchBrands.assign(std::max(1, B.nBrands), d > 0);   // brands eaten before today are not recorded: assume all from day 1 on
        if (in.a[d].has("mb")) { h.matchBrands.assign(std::max(1, B.nBrands), 0); for (auto& x : in.a[d]["mb"].a) h.matchBrands[(int)x.i()] = 1; }
        const vector<int>& o1 = d > 0 ? own[d - 1] : zero; const vector<int>& o2 = d > 1 ? own[d - 2] : zero;
        DayInput D; D.day = d; D.steps = B.daySteps[d]; D.agents = me[d]; D.road = road[d];
        struct C { vector<vector<int>> ac; DayResult r; double ev; };
        vector<C> cs;
        for (int call = 0; call < 2; ++call) {   // the search portfolio, every thread's best; values under the base objective
            Params P = Q; P.portfolio = 1;
            DayProblem p; p.B = &B; p.day = d; p.agents = me[d]; p.road = road[d]; p.hist = h; p.own1 = o1; p.own2 = o2;
            PlanOut po = planDay(p, nowSec() + tc, a.threads, P, (uint64_t)a.seed * 7919 + d * 31 + call * 101 + 3, nullptr, nullptr);
            for (size_t j = 0; j < po.cActs.size() && (int)cs.size() < (call ? NC : NC / 2); ++j) {
                DayResult r = simulateDay(B, D, po.cActs[j], h);
                bool dup = !r.valid;
                for (auto& q : cs) if (!dup) {   // same end state and same road use = same label
                    bool same = q.r.roadCount == r.roadCount && q.r.dayBrands == r.dayBrands && q.r.dayServings == r.dayServings;
                    for (int i = 0; i < n && same; ++i) same = q.r.endAgents[i].pos == r.endAgents[i].pos && q.r.endAgents[i].fuel == r.endAgents[i].fuel;
                    dup = same;
                }
                if (!dup) cs.push_back({po.cActs[j], r, po.cVal[j]});
            }
        }
        const int nc = cs.size();
        const bool two = T2 > 0 && d % EV == a.seed % EV;
        const int J1 = nc * K, J = J1 + (two ? nc * K2 : 0);
        vector<std::array<int, 4>> lab(J, {-1, -1, -1, -1});
        std::atomic<int> nx{0};
        auto w = [&]() {
            for (int j; (j = nx++) < J;) {
                const bool lng = j >= J1;
                const int c = lng ? (j - J1) % nc : j % nc, s = lng ? 1000 + (j - J1) / nc : j / nc;
                const double tt = lng ? T2 : a.time;
                DayProblem p; p.B = &B; p.day = d + 1; p.agents = cs[c].r.endAgents; p.hist = cs[c].r.histAfter;
                p.own1 = cs[c].r.roadCount; p.own2 = o1;
                p.road = status(oth[d], d > 0 ? oth[d - 1] : zero, p.own1, o1);
                PlanOut q1 = planDay(p, nowSec() + tt, 1, Q, (uint64_t)a.seed * 104729 + d * 7919 + c * 131 + s * 17 + 11, nullptr, nullptr);
                if (!q1.res.valid) continue;
                DayProblem p2; p2.B = &B; p2.day = d + 2; p2.agents = q1.res.endAgents; p2.hist = q1.res.histAfter;
                p2.own1 = q1.res.roadCount; p2.own2 = cs[c].r.roadCount;
                p2.road = status(oth[d + 1], oth[d], p2.own1, p2.own2);
                PlanOut q2 = planDay(p2, nowSec() + tt, 1, Q, (uint64_t)a.seed * 104729 + d * 7919 + c * 131 + s * 17 + 500011, nullptr, nullptr);
                if (!q2.res.valid) continue;
                lab[j] = {q1.res.dayBrands, q1.res.dayServings, q2.res.dayBrands, q2.res.dayServings};
            }
        };
        vector<std::thread> th;
        for (int t = 1; t < a.threads; ++t) th.emplace_back(w);
        w();
        for (auto& t : th) t.join();
        string o = "{\"day\":" + std::to_string(d) + ",\"road\":\"" + rs(road[d]) + "\",\"cands\":[";
        for (int c = 0; c < nc; ++c) {
            auto& q = cs[c];
            o += string(c ? "," : "") + "{\"b\":" + std::to_string(q.r.dayBrands) + ",\"s\":" + std::to_string(q.r.dayServings) + ",\"nb\":" + std::to_string(q.r.newMatchBrands) +
                 ",\"ev\":" + jnum(q.ev) + ",\"end\":[";
            for (int i = 0; i < n; ++i) o += string(i ? ",[" : "[") + std::to_string(q.r.endAgents[i].kind) + "," + std::to_string(q.r.endAgents[i].pos) + "," + std::to_string(q.r.endAgents[i].fuel) + "]";
            // what the solver knows at dusk (its simple forecast, no own history here) and the real roads of tomorrow
            o += "],\"pred\":\"" + rs(hasOwn ? predictRoad(B, road[d], o1, o2, q.r.roadCount) : predictRoad(B, road[d], {}, {}, q.r.roadCount)) + "\",\"true\":\"" + rs(status(oth[d], d > 0 ? oth[d - 1] : zero, q.r.roadCount, o1)) + "\",\"lab\":[";
            auto put = [&](int from, int k) { for (int s = 0; s < k; ++s) { auto& l = lab[from + s * nc + c]; o += string(s ? "," : "") + "[" + std::to_string(l[0]) + "," + std::to_string(l[1]) + "," + std::to_string(l[2]) + "," + std::to_string(l[3]) + "]"; } };
            put(0, K);
            o += "],\"lab2\":[";
            if (two) put(J1, K2);
            o += "]}";
        }
        std::puts((o + "]}").c_str()); std::fflush(stdout);
    }
    return 0;
}

// Network A, training matches: our solver against players-1 quick variants of itself; one line per day in the format read by modeEnda
static int modePlay(const Args& a) {
    Board B = Board::fromJson(withAgents(js::parseFile(a.config)));
    B.jpRoad = true;
    const int T = B.players, n = B.startPos.size(), nd = B.daySteps.size();
    Rng rng(a.seed);
    auto rnd = [&](int m) { return (int)(rng.next() % (uint64_t)m); };
    Params Q; Q.pa = 0; Q.roll = 0; Q.portfolio = 0; Q.subPolicy = 0;
    struct TS { vector<Agent> ag; History h; vector<int> o1, o2; Params P; double dt; DayResult r; vector<vector<int>> ac; };
    vector<TS> st(T);
    const int rmax = std::max(1, n / 2);
    for (int k = 0; k < T; ++k) {
        auto& t = st[k];
        vector<int> ty = heuristicTypes(B, k ? 1 + rnd(rmax) : (rnd(8) ? 1 : 2));
        if (rnd(2)) for (int i = n - 1; i > 0; --i) std::swap(ty[i], ty[rnd(i + 1)]);
        for (int i = 0; i < n; ++i) t.ag.push_back({ty[i], B.startPos[i], ty[i] == PATROL ? B.fuelLimit : 0});
        t.h.matchBrands.assign(std::max(1, B.nBrands), 0); t.o1.assign(B.N, 0); t.o2 = t.o1;
        t.P = portfolioParams(Q, rnd(8)); t.dt = a.time * (0.4 + 0.2 * rnd(7));
    }
    vector<int> c1(B.N, 0), c2(B.N, 0);
    auto ags = [&](const vector<Agent>& v) { string o = "["; for (size_t i = 0; i < v.size(); ++i) o += string(i ? "," : "") + "{\"kind\":" + std::to_string(v[i].kind) + ",\"pos\":" + std::to_string(v[i].pos) + ",\"fuel\":" + std::to_string(v[i].fuel) + "}"; return o + "]"; };
    for (int d = 0; d < nd; ++d) {
        vector<int8_t> road(B.N, 0);
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD) road[c] = (int8_t)B.roadStatusFromTraffic((double)(c1[c] + c2[c]) / B.players);
        auto plan = [&](int k) {
            auto& t = st[k];
            DayProblem p; p.B = &B; p.day = d; p.agents = t.ag; p.road = road; p.hist = t.h; p.own1 = t.o1; p.own2 = t.o2;
            Params P = t.P; if (k == 0) { P = Q; P.portfolio = 1; }
            PlanOut po = planDay(p, nowSec() + (k ? t.dt : a.dayTime), k ? 1 : a.threads, P, (uint64_t)a.seed * 7919 + d * 131 + k, nullptr, nullptr);
            t.ac = po.acts;
            if (k == 0 && !po.cActs.empty() && rnd(3) == 0) t.ac = po.cActs[rnd(po.cActs.size())];   // variety of dawn states
            DayInput D; D.day = d; D.steps = B.daySteps[d]; D.agents = t.ag; D.road = road;
            t.r = simulateDay(B, D, t.ac, t.h);
            if (!t.r.valid) { std::fprintf(stderr, "invalid team %d day %d: %s\n", k, d, t.r.error.c_str()); t.ac.assign(n, vector<int>{-D.steps}); t.r = simulateDay(B, D, t.ac, t.h); }
        };
        std::atomic<int> nx{1};
        auto w = [&]() { for (int k; (k = nx++) < T;) plan(k); };
        vector<std::thread> th;
        for (int t = 1; t < a.threads; ++t) th.emplace_back(w);
        w();
        for (auto& t : th) t.join();
        plan(0);
        string o = "{\"day\":" + std::to_string(d) + ",\"me\":" + ags(st[0].ag) + ",\"teams\":[", ac = "],\"acts\":[";
        for (int k = 1; k < T; ++k) { o += (k > 1 ? "," : "") + ags(st[k].ag); const string q = actsJson(st[k].ac); ac += (k > 1 ? "," : "") + q.substr(11, q.size() - 12); }
        o += ac + "],\"traffics\":["; bool f = true;
        for (int c = 0; c < B.N; ++c) if (B.cell[c] == ROAD && road[c]) { o += string(f ? "" : ",") + "{\"pos\":" + std::to_string(c) + ",\"status\":" + std::to_string(road[c]) + "}"; f = false; }
        o += "],\"own\":{"; f = true;
        for (int c = 0; c < B.N; ++c) if (st[0].r.roadCount[c]) { o += string(f ? "\"" : ",\"") + std::to_string(c) + "\":" + std::to_string(st[0].r.roadCount[c]); f = false; }
        o += "},\"mb\":["; f = true;
        for (int b = 0; b < B.nBrands; ++b) if (st[0].h.matchBrands[b]) { o += string(f ? "" : ",") + std::to_string(b); f = false; }
        std::puts((o + "]}").c_str());
        c2 = c1; c1.assign(B.N, 0);
        for (auto& t : st) { for (int c = 0; c < B.N; ++c) c1[c] += t.r.roadCount[c]; t.o2 = t.o1; t.o1 = t.r.roadCount; t.h = t.r.histAfter; t.ag = t.r.endAgents; }
    }
    return 0;
}

// ---------------- modes ----------------
static string typesJson(const vector<int>& t) {
    string s = "{\"types\":[";
    for (size_t i = 0; i < t.size(); ++i) { if (i) s += ","; s += std::to_string(t[i]); }
    return s + "]}";
}

// added to the seeds of the selection's quick simulations. 0 in select mode; match mode (experiments) sets
// it from --seed, so runs with different seeds sample the selection's randomness instead of all sharing seed 1.
static int g_selSalt = 0;

static vector<int> selectTypes(const Board& B, const Params& P, int threads, double tEnd,
                               std::function<void(const vector<int>&)> emit) {
    int n = B.startPos.size();
    vector<int> best(n, 0);
    if (n >= 2) best = heuristicTypes(B, getenv("ALPHA_NREF") ? atoi(getenv("ALPHA_NREF")) : defaultRefCount(B));  // ALPHA_NREF: tools only
    emit(best);
    if (n < 2 || getenv("ALPHA_NOSIM")) return best;
    threads = std::max(1, threads);
    int D = B.daySteps.size();
    auto evalCands = [&](const vector<vector<int>>& cands, double until, const vector<int>* seeds = nullptr) -> vector<MatchOut> {
        vector<MatchOut> res(cands.size());
        double avail = until - nowSec();
        int waves = (cands.size() + threads - 1) / threads;
        double dt = avail / std::max(1, waves * D) * 0.8;
        if (dt < 0.015) return {};
        dt = std::min(dt, P.selDtMax);
        std::atomic<int> nextJob(0);
        auto work = [&]() {
            while (true) {
                int j = nextJob++;
                if (j >= (int)cands.size()) break;
                Params Ps = P; Ps.fsMode = 0; Ps.pa = 0; Ps.rollServW = P.selRollServW;  // selection simulations: fsMode 0 penalty, no pa presets
                Ps.portfolio = 0; Ps.subPolicy = 0; Ps.ubFreeze = 0;  // quick simulations: plain single-thread search (no submission policy)
                Ps.aMode = 0; Ps.endPol &= 2;                         // nor network A, nor the end-of-day post-pass
                res[j] = runMatch(B, cands[j], dt, 1, Ps, (seeds ? (*seeds)[j] : 1) + g_selSalt, false);
            }
        };
        vector<std::thread> th;
        for (int t = 1; t < std::min<int>(threads, cands.size()); ++t) th.emplace_back(work);
        work();
        for (auto& t : th) t.join();
        return res;
    };
    // SS = replicate mean of a candidate's quick simulations; with one replicate (seed 1) it is exactly the legacy score
    struct SS { double b = 0, d = 0, s = 0; };
    vector<vector<Score>> lastReps;  // per-candidate replicate scores of the last evalRep (common seeds 1 + 7919 r)
    auto evalRep = [&](const vector<vector<int>>& cands, double until, int k) -> vector<SS> {
        vector<vector<int>> ex; vector<int> sd;
        for (auto& c : cands) for (int r = 0; r < k; ++r) { ex.push_back(c); sd.push_back(1 + 7919 * r); }
        vector<MatchOut> m = evalCands(ex, until, &sd);
        vector<SS> res;
        lastReps.clear();
        if (m.empty()) return res;
        res.assign(cands.size(), SS());
        lastReps.assign(cands.size(), {});
        for (size_t c = 0; c < cands.size(); ++c) {
            for (int r = 0; r < k; ++r) { const Score& x = m[c * k + r].score; res[c].b += x.matchBrands; res[c].d += x.dailySum; res[c].s += x.servings; lastReps[c].push_back(x); }
            res[c].b /= k; res[c].d /= k; res[c].s /= k;
        }
        return res;
    };
    // +1 when candidate x beats y on the paired replicates by > z SE (lexicographic TC1, TC2, TC3), -1 when y beats x,
    // 0 = no evidence either way. SE floors keep 2-4 replicates from looking certain.
    auto pairedCmp = [&](const vector<Score>& x, const vector<Score>& y, double z) -> int {
        const size_t k = std::min(x.size(), y.size());
        if (k < 2) return 0;
        auto test = [&](int f, double floorSe) -> int {
            double m = 0, v = 0;
            vector<double> dd(k);
            for (size_t r = 0; r < k; ++r) {
                const Score &a = x[r], &b = y[r];
                dd[r] = f == 0 ? a.matchBrands - b.matchBrands : f == 1 ? a.dailySum - b.dailySum : a.servings - b.servings;
                m += dd[r];
            }
            m /= k;
            for (double q : dd) v += (q - m) * (q - m);
            const double se = std::max(floorSe, std::sqrt(v / (k - 1) / k));
            if (m > z * se) return 1;
            if (m < -z * se) return -1;
            return 0;
        };
        int t = test(0, 0.25);
        if (t) return t;
        t = test(1, P.selPosSe2);
        if (t) return t;
        return test(2, P.selPosSe3);
    };
    auto kOf = [&](size_t nc) { return std::max(1, threads / std::max(1, (int)nc)); };
    auto better = [](const SS& x, const SS& y) {
        if (x.b != y.b) return x.b > y.b;
        if (x.d != y.d) return x.d > y.d;
        return x.s > y.s;
    };
    auto nRef = [](const vector<int>& t) { int c = 0; for (int x : t) c += x; return c; };
    string telPairs = "[";  // telemetry: [second refueler index, TC1, TC2, TC3] of each pair candidate
    int satPick = -1;  // telemetry: pair taken by the saturated-TC2 rule
    // the refueler ladder needs the last part of the selection time (only maps with n >= 6)
    const bool upOn = n >= 6;
    const double fP1 = P.selF1, fP2 = P.selF2, fConf = 1.0;
    // phase 1: each agent as the single refueler
    vector<vector<int>> c1;
    for (int i = 0; i < n; ++i) { vector<int> t(n, 0); t[i] = 1; c1.push_back(t); }
    c1.push_back(vector<int>(n, 0));  // no refueler at all (short matches / big tanks)
    double now0 = nowSec();
    double phase1End = (n >= 4) ? now0 + (tEnd - now0) * fP1 : tEnd;
    const int k1 = kOf(c1.size());
    vector<SS> r1 = evalRep(c1, phase1End, k1);
    if (r1.empty()) return best;
    // incumbent = heuristic choice; a candidate must beat it clearly (simulation is noisy)
    int bi = 0;
    for (int i = 0; i < (int)c1.size(); ++i) if (c1[i] == best) bi = i;
    auto clearly = [&](const SS& x, const SS& y) {
        if (x.b != y.b) return x.b > y.b;
        if (x.d != y.d) return x.d > y.d + 1;
        return x.s > y.s * 1.03 + 2;
    };
    string telPos;
    if (P.selPosZ > 0 && k1 >= 2 && lastReps.size() == c1.size()) {  // change position only on paired evidence
        const int inc0 = bi;
        int win = -1;
        for (int i = 0; i < (int)c1.size(); ++i) {
            if (i == inc0 || pairedCmp(lastReps[i], lastReps[inc0], P.selPosZ) <= 0) continue;
            if (win < 0 || better(r1[i], r1[win])) win = i;
        }
        if (win >= 0) bi = win;
        telPos = ",\"pos\":[" + std::to_string(inc0) + "," + std::to_string(win) + "," + std::to_string(k1) + "]";
    } else {
        for (int i = 0; i < (int)c1.size(); ++i) if (i != bi && clearly(r1[i], r1[bi])) bi = i;
    }
    SS bestRes = r1[bi];
    best = c1[bi];
    emit(best);
    string telUp;
    vector<int> ord(n);
    std::iota(ord.begin(), ord.end(), 0);
    std::sort(ord.begin(), ord.end(), [&](int x, int y) { return better(r1[x], r1[y]); });
    if (n >= 4) {
        // phase 2: add a second refueler (best single + the next-best singles)
        vector<int> ord2 = ord;
        if (bi == n) ord2.clear();
        vector<vector<int>> c2;
        for (int k = 1; k < (int)ord2.size() && (int)c2.size() < std::max(1, threads); ++k) { vector<int> t = best; t[ord2[k]] = 1; c2.push_back(t); }
        double phase2End = now0 + (tEnd - now0) * fP2;  // the rest confirms a TC1 switch
        const int k2 = kOf(c2.size());
        vector<SS> r2 = evalRep(c2, phase2End, k2);
        for (size_t j = 0; j < r2.size(); ++j) {
            int k2i = -1;
            for (int q = 0; q < n; ++q) if (c2[j][q] && !c1[bi < n ? bi : 0][q] && q != bi) k2i = q;
            telPairs += string(telPairs.size() > 1 ? "," : "") + "[" + std::to_string(k2i) + "," + jnum(r2[j].b) + "," +
                        jnum(r2[j].d) + "," + jnum(r2[j].s) + "]";
        }
        SS single = bestRes;
        bool took = false;
        double maxTc1Single = 0;  // a pair's TC1 gain must beat every single (one noisy single sim is not evidence)
        for (auto& x : r1) maxTc1Single = std::max(maxTc1Single, x.b);
        for (size_t j = 0; j < r2.size(); ++j)
            if (r2[j].b >= bestRes.b && r2[j].d > bestRes.d + 2) { bestRes = r2[j]; best = c2[j]; took = true; }
        // a pair whose quick simulation beats every single on TC1 is re-run against the incumbent single with
        // K paired seeds (common random numbers); switch only if its mean TC1 is higher by >= 0.5
        int jb = -1;
        if (!took)
            for (size_t j = 0; j < r2.size(); ++j)
                if (r2[j].b > maxTc1Single && (jb < 0 || better(r2[j], r2[jb])) &&
                    !(P.selTc1Guard > 0 && r2[j].d < P.selTc1Guard * bestRes.d))  // TC2 collapse => short-sim TC1 artefact
                    jb = (int)j;
        if (jb >= 0) {
            int K = std::max(2, threads / 2);
            vector<vector<int>> c3; vector<int> sd;
            vector<int> grp;  // 0 = incumbent, 1 = TC1 pair
            for (int k = 0; k < K; ++k) { c3.push_back(best); sd.push_back(1001 + k); grp.push_back(0); }
            for (int k = 0; k < K; ++k) { c3.push_back(c2[jb]); sd.push_back(1001 + k); grp.push_back(1); }
            vector<MatchOut> r3 = evalCands(c3, now0 + (tEnd - now0) * fConf, &sd);
            if (r3.size() == c3.size()) {
                double mB[2] = {0, 0}, mD[2] = {0, 0};
                for (size_t q = 0; q < r3.size(); ++q) { mB[grp[q]] += r3[q].score.matchBrands; mD[grp[q]] += r3[q].score.dailySum; }
                for (int g = 0; g < 2; ++g) { mB[g] /= K; mD[g] /= K; }
                if (getenv("ALPHA_DEBUG"))
                    std::fprintf(stderr, "confirm (K=%d): incumbent %.2f/%.1f pair %.2f/%.1f\n", K, mB[0], mD[0], mB[1], mD[1]);
                // a pair switches on mean TC1 >= +0.5
                if (mB[1] >= mB[0] + 0.5) { bestRes = r2[jb]; best = c2[jb]; took = true; satPick = 100 + jb; }
            }
        }
        // saturated TC2: TC3 decides between one and two refuelers (as it already does between singles)
        if (!took && P.selPairTc3 > 0 && single.d >= single.b * D - P.selSatTol) {
            int pick = -1;
            for (size_t j = 0; j < r2.size(); ++j)
                if (r2[j].b >= single.b && r2[j].d >= single.d &&
                    r2[j].s > single.s * (1.0 + P.selPairTc3) &&
                    (pick < 0 || r2[j].s > r2[pick].s))
                    pick = (int)j;
            if (pick >= 0) { bestRes = r2[pick]; best = c2[pick]; satPick = pick; }
        }
        emit(best);
    }
    // refueler ladder. With >= 2 refuelers chosen, try one more (each non-refueler, best singles first) against
    // the current choice at the same per-day time; a quick-sim winner (TC1 kept, TC2 > +selUpBias) is confirmed with K
    // paired seeds (mean TC1 kept and mean TC2 >= +selUpBias, or mean TC1 >= +0.5). Up to min(n / 2, selUpMax) refuelers.
    if (upOn) {
        telUp = ",\"up\":[";
        int cnt = nRef(best);
        bool firstUp = true;
        const int upLim = P.selUpMax > 0 ? std::min(n / 2, P.selUpMax) : n / 2;
        while (cnt >= 2 && cnt + 1 <= upLim) {
            double now = nowSec();
            if (tEnd - now < 0.2) break;
            double W = (tEnd - now) * ((cnt + 2 <= upLim) ? 0.6 : 1.0);
            vector<vector<int>> c4{best};
            for (int q : ord) if (q < n && !best[q] && (int)c4.size() < threads) { vector<int> t = best; t[q] = 1; c4.push_back(t); }
            if (c4.size() < 2) break;
            const int k4 = kOf(c4.size());
            vector<SS> r4 = evalRep(c4, now + W * 0.5, k4);
            if (r4.empty()) break;
            int ju = -1;
            for (size_t j = 1; j < r4.size(); ++j)
                if (r4[j].b >= r4[0].b && r4[j].d > r4[0].d + P.selUpBias && (ju < 0 || better(r4[j], r4[ju]))) ju = (int)j;
            string step = string(firstUp ? "" : ",") + "{\"R\":" + std::to_string(cnt + 1) + ",\"base\":[" + jnum(r4[0].b) + "," + jnum(r4[0].d) +
                          "," + jnum(r4[0].s) + "],\"cand\":" + std::to_string(ju);
            firstUp = false;
            bool up = false;
            if (ju > 0) {
                int K = std::max(2, threads / 2);
                vector<vector<int>> c5; vector<int> sd, grp;
                for (int k = 0; k < K; ++k) { c5.push_back(best); sd.push_back(2001 + k); grp.push_back(0); }
                for (int k = 0; k < K; ++k) { c5.push_back(c4[ju]); sd.push_back(2001 + k); grp.push_back(1); }
                vector<MatchOut> r5 = evalCands(c5, now + W, &sd);
                if (r5.size() == c5.size()) {
                    double mB[2] = {0, 0}, mD[2] = {0, 0}, mS[2] = {0, 0};
                    for (size_t q = 0; q < r5.size(); ++q) { mB[grp[q]] += r5[q].score.matchBrands; mD[grp[q]] += r5[q].score.dailySum; mS[grp[q]] += r5[q].score.servings; }
                    for (int g = 0; g < 2; ++g) { mB[g] /= K; mD[g] /= K; mS[g] /= K; }
                    up = mB[1] >= mB[0] + 0.5 || (mB[1] >= mB[0] - 1e-9 && mD[1] >= mD[0] + P.selUpBias);
                    step += ",\"quick\":[" + jnum(r4[ju].b) + "," + jnum(r4[ju].d) + "," + jnum(r4[ju].s) + "],\"conf\":[" + jnum(mB[0]) + "," +
                            jnum(mD[0]) + "," + jnum(mB[1]) + "," + jnum(mD[1]) + "]";
                }
            }
            step += ",\"took\":" + std::to_string((int)up) + "}";
            telUp += step;
            if (!up) break;
            best = c4[ju]; ++cnt;
            emit(best);
        }
        telUp += "]";
    }
    if (getenv("ALPHA_DEBUG")) {
        for (int i = 0; i <= n; ++i) std::fprintf(stderr, "ref %d: %.2f/%.2f/%.2f\n", i, r1[i].b, r1[i].d, r1[i].s);
    }
    if (g_stats) {
        auto sc = [](const SS& m) { return "[" + jnum(m.b) + "," + jnum(m.d) + "," + jnum(m.s) + "]"; };
        string c1s = "[", ch = "[";
        for (size_t i = 0; i < r1.size(); ++i) c1s += (i ? "," : "") + sc(r1[i]);
        for (size_t i = 0; i < best.size(); ++i) ch += (i ? "," : "") + std::to_string(best[i]);
        statsWrite("{\"mode\":\"select\",\"n\":" + std::to_string(n) + ",\"single\":" + c1s + "],\"pairs\":" + telPairs +
                   "],\"chosen\":" + ch + "],\"incumbent\":" + std::to_string(bi) + ",\"satPick\":" + std::to_string(satPick) +
                   ",\"rep\":[" + std::to_string(k1) + "]" + telPos + telUp +
                   ",\"t\":" + jnum(nowSec() - g_t0) + "}");
    }
    return best;
}

static int modeSelect(const Args& a) {
    double tEnd = budgetEnd(a.time);
    js::Value cfg = withAgents(js::parseFile(a.config));
    Board B = Board::fromJson(cfg);
    Params P = parseParams(a.params);
    plannerRules(B);
    selectTypes(B, P, a.threads, tEnd, [&](const vector<int>& t) { writeAtomic(a.output, typesJson(t)); });
    return 0;
}

// our own road ticks of the last two days, kept in the state dir: "day N" then "cell ticksDay ticksDayMinus1" lines
static void readOwnRoad(const string& path, int day, int N, vector<int>& own1, vector<int>& own2) {
    own1.clear(); own2.clear();
    std::ifstream f(path);
    if (!f) return;
    string tag; int d, m;
    if (!(f >> tag >> d >> m) || tag != "day" || m < 0 || m > N) return;
    vector<int> a(N, 0), b(N, 0);
    for (int i = 0; i < m; ++i) {
        int c, x, y;
        if (!(f >> c >> x >> y) || c < 0 || c >= N) return;
        a[c] = x; b[c] = y;
    }
    if (d == day - 1) { own1 = a; own2 = b; }
    else if (d == day - 2) { own1.assign(N, 0); own2 = a; }
}

static void writeOwnRoad(const string& path, int day, const vector<int>& today, const vector<int>& own1) {
    std::ostringstream o;
    int m = 0;
    for (size_t c = 0; c < today.size(); ++c) if (today[c] || (c < own1.size() && own1[c])) ++m;
    o << "day " << day << " " << m << "\n";
    for (size_t c = 0; c < today.size(); ++c) {
        int y = c < own1.size() ? own1[c] : 0;
        if (today[c] || y) o << c << " " << today[c] << " " << y << "\n";
    }
    writeAtomic(path, o.str());
}

static int modeDay(const Args& a) {
    double tEnd = budgetEnd(a.time);
    js::Value in = js::parseFile(a.input);
    js::Value cfg = withAgents(in["config"]);
    Board B = Board::fromJson(cfg);
    const js::Value& dv = in["day"];
    int day = (int)dv["day"].i();
    if (day < 0) day = 0;
    if (day >= (int)B.daySteps.size()) day = B.daySteps.size() - 1;
    int S = B.daySteps[day];
    vector<Agent> ag;
    for (auto& x : dv["agents"].a) ag.push_back({(int)x["kind"].i(), (int)x["pos"].i(), (int)x["fuel"].i()});
    DayProblem pr;
    pr.B = &B; pr.day = day; pr.agents = ag;
    pr.road.assign(B.N, 0);
    for (auto& t : dv["traffics"].a) {
        int p = (int)t["pos"].i();
        if (p >= 0 && p < B.N) pr.road[p] = (int8_t)t["status"].i();
    }
    pr.hist.matchBrands.assign(std::max(1, B.nBrands), 0);
    const js::Value& hv = in["history"];
    for (auto& x : hv["match_brands"].a) { int br = (int)x.i(); if (br >= 0 && br < B.nBrands) pr.hist.matchBrands[br] = 1; }
    pr.hist.dailySum = (int)hv["daily_sum"].i();
    pr.hist.servings = (int)hv["servings"].i();
    Params P = parseParams(a.params);
    plannerRules(B);
    DayInput D; D.day = day; D.steps = S; D.agents = ag; D.road = pr.road;
    // the answer on disk (immediate fallback: everyone waits); times are from process start (g_t0)
    AnswerDisk disk(B, D, pr.hist, P, a.output, g_t0);
    auto onImp = [&](const vector<vector<int>>& acts, bool force, double v) { disk.offer(acts, force, v); };
    CellPlan warm;
    string planPath = a.state.empty() ? string() : a.state + "/alpha_plan.txt";
    string roadPath = a.state.empty() ? string() : a.state + "/alpha_road.txt";
    if (!planPath.empty() && P.warm) warm = planFromText(planPath);
    if (!roadPath.empty()) readOwnRoad(roadPath, day, B.N, pr.own1, pr.own2);
    string riskPath = a.state.empty() ? string() : a.state + "/alpha_risk.txt";
    if (!riskPath.empty()) {
        std::ifstream f(riskPath);
        int x = 0, y = INT_MAX;
        if (f >> x) { pr.risk = x ? 1 : 0; if (f >> y && y > 0) pr.sOk = y; }
    }
    uint64_t aseed = getenv("ARENA_SEED") ? (uint64_t)atoll(getenv("ARENA_SEED")) : 0;
    auto peek = [&](vector<vector<int>>& da, double& dv) { return disk.peek(da, dv); };
    PlanOut po = planDay(pr, tEnd, std::max(1, a.threads), P, (uint64_t)day * 31 + 7 + aseed * 1009, onImp, &warm, peek);
    disk.final(po);
    // telemetry and the risk flag describe the plan left on disk (= the plan the client submits last)
    DayResult r = simulateDay(B, D, disk.acts, pr.hist);
    if (!planPath.empty()) writeAtomic(planPath, planToText(po.next));
    if (!roadPath.empty()) writeOwnRoad(roadPath, day, disk.roadCount, pr.own1);
    if (!riskPath.empty()) {
        int risk = (po.deficit || pr.risk) ? 1 : 0;
        int sOk = pr.sOk;
        if (day >= 1 && r.valid && r.dayBrands >= (int)B.brandIds.size()) sOk = std::min(sOk, S);
        writeAtomic(riskPath, std::to_string(risk) + " " + std::to_string(sOk) + "\n");
    }
    if (g_stats) {
        int fmin = INT_MAX; long fsum = 0;
        for (auto& ag : r.endAgents) if (ag.kind == PATROL) { fmin = std::min(fmin, ag.fuel); fsum += ag.fuel; }
        statsWrite("{\"mode\":\"day\",\"day\":" + std::to_string(day) + ",\"S\":" + std::to_string(S) +
                   ",\"budget\":" + jnum(a.time) + ",\"tEnd\":" + jnum(tEnd - g_t0) + ",\"tDone\":" + jnum(nowSec() - g_t0) +
                   ",\"brands\":" + std::to_string(r.dayBrands) + ",\"serv\":" + std::to_string(r.dayServings) +
                   ",\"newBrands\":" + std::to_string(r.newMatchBrands) + ",\"valid\":" + std::to_string((int)r.valid) +
                   ",\"iters\":" + std::to_string(po.iters) + ",\"deficit\":" + std::to_string((int)po.deficit) +
                   ",\"endFuelMin\":" + (fmin == INT_MAX ? string("null") : std::to_string(fmin)) + ",\"endFuelSum\":" + std::to_string(fsum) +
                   ",\"strand\":" + std::to_string(countStranded(B, r.endAgents, day + 1 < (int)B.daySteps.size() ? B.daySteps[day + 1] : 0, P.fuelPerStep)) +
                   ",\"matchBrandsIn\":" + std::to_string((int)std::count(pr.hist.matchBrands.begin(), pr.hist.matchBrands.end(), 1)) +
                   ",\"tLast\":" + jnum(disk.tLast) + ",\"nWrites\":" + std::to_string(disk.nWrites) + ",\"subPolicy\":" + std::to_string(P.subPolicy) +
                   ",\"ubB\":" + std::to_string(disk.ubB) + ",\"ubS\":" + std::to_string(disk.ubS) + ",\"ubHit\":" + std::to_string((int)disk.atUB(disk.best)) +
                   ",\"tHit\":" + jnum(disk.tHit) + ",\"ubFreeze\":" + std::to_string(P.ubFreeze) +
                   ",\"nPost\":" + std::to_string(disk.nPost) + ",\"gainPost\":" + jnum(disk.gainPost) +
                   ",\"timeline\":" + (disk.timeline.empty() ? string("[]") : disk.timeline + "]") + (po.tel.empty() ? string("") : "," + po.tel) + "}");
    }
    if (getenv("ALPHA_REPORT")) std::fprintf(stderr, "DAYRESULT day %d brands %d serv %d valid %d t %.2f\n", day, r.dayBrands, r.dayServings, (int)r.valid, nowSec());
    return 0;
}

// network A parity test: {"config", "states": [{"day", "road" (status per road cell in cell order: string of digits or list), "end": [[kind, pos, fuel]..],
// "b"}]} -> one JSON line per state: value, raw features
static int modeMangA(const Args& a) {
    js::Value in = js::parseFile(a.input);
    Board B = Board::fromJson(withAgents(in["config"]));
    MangA A;
    int lastDay = -1; vector<int8_t> lastRoad;
    for (auto& st : in["states"].a) {
        int d = (int)st["day"].i();
        vector<int8_t> road(B.N, 0);
        const js::Value& rv = st["road"];   // the training logs store one digit per road cell in a string
        size_t q = 0, nq = rv.t == js::Value::Str ? rv.s.size() : rv.a.size();
        for (int c = 0; c < B.N; ++c)
            if (B.cell[c] == ROAD && q < nq) { road[c] = (int8_t)(rv.t == js::Value::Str ? rv.s[q] - '0' : (int)rv.a[q].i()); ++q; }
        if (d != lastDay || road != lastRoad) { A.init(B, road, d); lastDay = d; lastRoad = road; }
        vector<Agent> end;
        for (auto& x : st["end"].a) end.push_back({(int)x.a[0].i(), (int)x.a[1].i(), (int)x.a[2].i()});
        float V[MangA::MAXP][MangA::NV], G[MangA::NG];
        bool ok = A.features(end, (int)st["b"].i(), V, G);
        string o = "{\"ok\":" + std::to_string((int)ok) + ",\"v\":" + (ok ? jnum(MangA::net(V, G)) : string("null")) + ",\"V\":[";
        for (int i = 0; ok && i < MangA::MAXP; ++i) for (int k = 0; k < MangA::NV; ++k) o += string(i + k ? "," : "") + jnum(V[i][k]);
        o += "],\"G\":[";
        for (int k = 0; ok && k < MangA::NG; ++k) o += string(k ? "," : "") + jnum(G[k]);
        std::printf("%s]}\n", o.c_str());
    }
    return 0;
}

static int modeMatch(const Args& a) {
    { std::ifstream f(a.config); std::stringstream ss; ss << f.rdbuf(); g_cfgText = ss.str(); }
    js::Value cfg = withAgents(js::parseFile(a.config));
    Board B = Board::fromJson(cfg);
    if (getenv("ALPHA_INF_FUEL")) B.fuelLimit = 100000;
    vector<int> types;
    if (a.types.rfind("sim", 0) == 0) {
        double st = a.types.size() > 3 ? atof(a.types.c_str() + 3) : 10.0;
        if (!getenv("ALPHA_SEL_FIXED_SEED")) g_selSalt = (a.seed - 1) * 7919;
        types = selectTypes(B, parseParams(a.params), a.threads, nowSec() + st, [](const vector<int>&) {});
        std::fprintf(stderr, "types:");
        for (int x : types) std::fprintf(stderr, " %d", x);
        std::fprintf(stderr, "\n");
    } else if (!a.types.empty()) {
        for (char c : a.types) if (c == '0' || c == '1') types.push_back(c - '0');
    } else types = heuristicTypes(B, a.nref >= 0 ? a.nref : defaultRefCount(B));
    Params P = parseParams(a.params);
    plannerRules(B);
    MatchOut mo = runMatch(B, types, a.dayTime, a.threads, P, a.seed, true);
    std::printf("RESULT brands %d dailySum %d servings %d valid %d\n", mo.score.matchBrands, mo.score.dailySum,
                mo.score.servings, (int)mo.allValid);
    return 0;
}

int main(int argc, char** argv) {
    g_t0 = nowSec();
    if (const char* sp = getenv("ALPHA_STATS")) g_stats = std::fopen(sp, "a");
    Args a = parseArgs(argc, argv);
    {   // optional parameter overrides next to the executable (offline variant teams); --params wins
        string exe = argv[0];
        auto sl = exe.rfind('/');
        string dir = sl == string::npos ? string(".") : exe.substr(0, sl);
        std::ifstream f(dir + "/alpha_params.txt");
        string line;
        if (f && std::getline(f, line) && !line.empty()) a.params = line + (a.params.empty() ? "" : "," + a.params);
    }
    if (a.mode == "select" || a.mode == "day") {
        // hard watchdog: the output file always holds a valid answer, so exiting is safe
        double hard = std::max(0.1, a.time - 0.05);
        std::thread([hard]() {
            while (nowSec() < hard) std::this_thread::sleep_for(std::chrono::milliseconds(5));
            std::fflush(stdout);
            _exit(0);
        }).detach();
    }
    try {
        if (a.mode == "select") return modeSelect(a);
        if (a.mode == "day") return modeDay(a);
        if (a.mode == "match") return modeMatch(a);
        if (a.mode == "mang_a") return modeMangA(a);
        if (a.mode == "league") return modeLeague(a);
        if (a.mode == "enda") return modeEnda(a);
        if (a.mode == "play") return modePlay(a);
        std::fprintf(stderr, "usage: solve select|day|match ...\n");
        return 2;
    } catch (std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
