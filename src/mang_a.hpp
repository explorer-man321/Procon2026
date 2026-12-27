// Network A: value of the next two days (brands + 0.003 x servings, centred per day) from a plan's end-of-day state.
// Trained in reports/naprock_prep/mang_a_20261215 (gate G1 passed 15/12/2026). Features follow scripts/np_mang_a_dt.py line by
// line (parity test: scripts/np_mang_a_khop.py); the value is the mean of the 5 networks in mang_a_w.hpp. Only defined on days
// with two days after them (init sets ok = false otherwise).
#pragma once
#include <bits/stdc++.h>
#include "game.hpp"
#include "mang_a_w.hpp"

namespace alpha {
using namespace hx;

struct MangA {
    static constexpr double INF = 1e6;
    static const int NV = 22, NG = 26, MAXP = 8, H = 64;
    const Board* B = nullptr;
    bool ok = false;
    int day = 0, nDays = 0, S1 = 0, S2 = 0, nB = 0, nS = 0, W = 1, fl = 1;
    double roadfr = 0;
    std::vector<int> sp, br;                   // spot cells (config order), dense brand index of each spot (sorted brand ids)
    std::vector<std::vector<int>> bm;          // spots of each brand, in spot order
    std::vector<long> cost, fc;                // step / fuel cost of leaving a cell (dawn road status)
    std::vector<std::vector<double>> ds, fu;   // [spot][cell]: steps / fuel from the cell to the spot
    std::vector<std::vector<double>> db, fb;   // [brand][cell]: steps to the brand's nearest spot (first in spot order), fuel of it
    std::vector<double> SS, SF;                // [k * nS + j]: spot k -> spot j
    mutable std::mutex mu;
    mutable std::map<int, std::pair<std::vector<double>, std::vector<double>>> rc;  // reverse search from a refueler cell

    // steps and fuel from every cell to src, lexicographic (steps, fuel), as rev() in np_mang_a_dt.py
    void rev(int src, std::vector<double>& d, std::vector<double>& f) const {
        const int N = B->N;
        const long I = (long)INF;
        std::vector<long> dd(N, I), ff(N, I);
        typedef std::tuple<long, long, int> QE;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> h;
        dd[src] = ff[src] = 0; h.push(QE(0, 0, src));
        while (!h.empty()) {
            auto [x, y, u] = h.top(); h.pop();
            if (std::make_pair(x, y) > std::make_pair(dd[u], ff[u])) continue;
            for (int k = 0; k < 6; ++k) {
                int v = B->nb[u][k];
                if (v < 0) continue;
                std::pair<long, long> nx(x + cost[v], y + fc[v]);
                if (nx < std::make_pair(dd[v], ff[v])) { dd[v] = nx.first; ff[v] = nx.second; h.push(QE(nx.first, nx.second, v)); }
            }
        }
        d.assign(dd.begin(), dd.end()); f.assign(ff.begin(), ff.end());
    }

    void init(const Board& b, const std::vector<int8_t>& road, int d) {
        ok = false; B = &b; day = d; nDays = (int)b.daySteps.size();
        rc.clear();
        if (d < 0 || d + 2 >= nDays || b.spots.empty()) return;
        S1 = b.daySteps[d + 1]; S2 = b.daySteps[d + 2]; W = std::max(1, b.W); fl = std::max(1, b.fuelLimit);
        nS = (int)b.spots.size();
        std::vector<int> ids;
        for (auto& s : b.spots) ids.push_back(s.brand);
        std::sort(ids.begin(), ids.end()); ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        nB = (int)ids.size();
        sp.clear(); br.clear(); bm.assign(nB, {});
        for (int k = 0; k < nS; ++k) {
            sp.push_back(b.spots[k].pos);
            br.push_back((int)(std::lower_bound(ids.begin(), ids.end(), b.spots[k].brand) - ids.begin()));
            bm[br[k]].push_back(k);
        }
        cost.assign(b.N, (long)INF); fc.assign(b.N, 2);
        int nr = 0, busy = 0;
        for (int p = 0; p < b.N; ++p) {
            const int t = b.cell[p];
            fc[p] = t == PLAIN ? 1 : 2;
            if (t == PLAIN) cost[p] = 2;
            else if (t == MOUNTAIN) cost[p] = 3;
            else if (t == ROAD) {
                int st = p < (int)road.size() ? std::min(2, std::max(0, (int)road[p])) : 0;
                cost[p] = st == 0 ? 1 : st == 1 ? 2 : 4;
                ++nr; busy += st > 0;
            }
        }
        roadfr = nr ? (double)busy / nr : 0.0;
        ds.assign(nS, {}); fu.assign(nS, {});
        for (int k = 0; k < nS; ++k) rev(sp[k], ds[k], fu[k]);
        SS.assign((size_t)nS * nS, 0); SF.assign((size_t)nS * nS, 0);
        for (int k = 0; k < nS; ++k)
            for (int j = 0; j < nS; ++j) { SS[(size_t)k * nS + j] = ds[j][sp[k]]; SF[(size_t)k * nS + j] = fu[j][sp[k]]; }
        db.assign(nB, std::vector<double>(b.N, 0)); fb.assign(nB, std::vector<double>(b.N, 0));
        for (int q = 0; q < nB; ++q)
            for (int p = 0; p < b.N; ++p) {
                int a = bm[q][0];
                for (int m : bm[q]) if (ds[m][p] < ds[a][p]) a = m;
                db[q][p] = ds[a][p]; fb[q][p] = fu[a][p];
            }
        ok = true;
    }

    const std::pair<std::vector<double>, std::vector<double>>& refRev(int p) const {
        std::lock_guard<std::mutex> lk(mu);
        auto it = rc.find(p);
        if (it != rc.end()) return it->second;
        auto& e = rc[p];
        rev(p, e.first, e.second);
        return e;
    }

    // greedy() of np_mang_a_dt.py: repeatedly append the cheapest not-yet-eaten brand to the end of one patrol's route
    void greedy(const std::vector<int>& pos, const std::vector<double>& fuel, int S, bool wf, double& g, double& u) const {
        const int n = (int)pos.size();
        std::vector<double> t(n, 0), f(fuel), cur((size_t)n * nS), cf((size_t)n * nS);
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < nS; ++k) { cur[(size_t)i * nS + k] = ds[k][pos[i]]; cf[(size_t)i * nS + k] = fu[k][pos[i]]; }
        std::vector<char> got(nB, 0);
        double used = 0;
        for (int it = 0; it < nB; ++it) {
            double bv = 0; int bi = -1, bk = -1;
            for (int i = 0; i < n; ++i)
                for (int k = 0; k < nS; ++k) {
                    const double cu = cur[(size_t)i * nS + k], c = t[i] + cu;
                    bool bad = c > S || got[br[k]];
                    if (wf) bad = bad || cf[(size_t)i * nS + k] > f[i];
                    const double v = bad ? 1e9 : c * .5 + cu;
                    if (bi < 0 || v < bv) { bv = v; bi = i; bk = k; }
                }
            if (bv >= 1e9) break;
            const double cu = cur[(size_t)bi * nS + bk];
            t[bi] += cu; f[bi] -= cf[(size_t)bi * nS + bk]; got[br[bk]] = 1; used += cu;
            for (int k = 0; k < nS; ++k) { cur[(size_t)bi * nS + k] = SS[(size_t)bk * nS + k]; cf[(size_t)bi * nS + k] = SF[(size_t)bk * nS + k]; }
        }
        int gs = 0;
        for (char x : got) gs += x;
        g = gs; u = used / ((double)S * std::max(1, n));
    }

    // raw features (as stored in the .npz: float32), V[MAXP][NV] (rows past the patrols are zero), G[NG]; false if undefined
    bool features(const std::vector<Agent>& end, int todayBrands, float V[MAXP][NV], float G[NG]) const {
        if (!ok) return false;
        std::vector<int> pp, ref; std::vector<double> ff;
        for (auto& a : end) { if (a.kind == PATROL) { pp.push_back(a.pos); ff.push_back(a.fuel); } else ref.push_back(a.pos); }
        const int n = (int)pp.size();
        if (n == 0 || n > MAXP) return false;
        for (int p : pp) if (p < 0 || p >= B->N) return false;
        std::vector<const std::pair<std::vector<double>, std::vector<double>>*> R;
        for (int p : ref) { if (p < 0 || p >= B->N) return false; R.push_back(&refRev(p)); }
        std::vector<double> M((size_t)n * nB), FB((size_t)n * nB), rdmin(n), rf(n);
        for (int i = 0; i < n; ++i) {
            for (int q = 0; q < nB; ++q) { M[(size_t)i * nB + q] = db[q][pp[i]] / S1; FB[(size_t)i * nB + q] = fb[q][pp[i]]; }
            double m = 2.0, mf = INF;
            if (!R.empty()) {
                m = 1e300;
                for (auto* r : R) m = std::min(m, std::min(2.0, r->first[pp[i]] / S1));
                for (auto* r : R) mf = std::min(mf, r->second[pp[i]]);
            }
            rdmin[i] = m; rf[i] = mf;
        }
        std::memset(V, 0, sizeof(float) * MAXP * NV);
        std::vector<double> q(nB), mfv(nB);
        for (int i = 0; i < n; ++i) {
            const double f = ff[i], *Mi = &M[(size_t)i * nB], *Fi = &FB[(size_t)i * nB];
            for (int b = 0; b < nB; ++b) q[b] = std::min(Mi[b], 2.0);
            std::sort(q.begin(), q.end());
            int c25 = 0, c5 = 0, c1 = 0, c5o = 0, c1o = 0;
            double e1 = 0, e2 = 0, ex = 0;
            for (int b = 0; b < nB; ++b) {
                const bool okb = Fi[b] <= f;
                c25 += Mi[b] < .25; c5 += Mi[b] < .5; c1 += Mi[b] < 1; c5o += Mi[b] < .5 && okb; c1o += Mi[b] < 1 && okb;
                mfv[b] = std::min(okb ? Mi[b] : 2.0, 2.0);
                e1 += std::exp(-Mi[b] * 4);
                double om = 2.0;
                if (n > 1) { om = 1e300; for (int j = 0; j < n; ++j) if (j != i) om = std::min(om, M[(size_t)j * nB + b]); }
                ex += std::min(std::max(0.0, om - Mi[b]), 1.0);
            }
            std::sort(mfv.begin(), mfv.end());
            for (int b = 0; b < nB; ++b) e2 += std::exp(-mfv[b] * 4);
            int md = 99;
            bool any = false;
            for (int j = 0; j < n; ++j) if (j != i) {
                int dv = std::abs(pp[i] / W - pp[j] / W) + std::abs(pp[i] % W - pp[j] % W);
                md = any ? std::min(md, dv) : dv; any = true;
            }
            const double row[NV] = {1, f / fl, std::min(f / S1, 2.0), (double)(f <= 2), f / (S1 + S2), q[0], q[std::min(1, nB - 1)],
                                    q[std::min(3, nB - 1)], q[std::min(6, nB - 1)], (double)c25 / nB, (double)c5 / nB, (double)c1 / nB,
                                    (double)c5o / nB, (double)c1o / nB, e1 / nB, e2 / nB, ex / nB, rdmin[i], (double)(rf[i] <= f),
                                    std::min(2.0, md / 10.0), (double)(B->spotAt[pp[i]] >= 0), (double)(B->cell[pp[i]] == ROAD)};
            for (int k = 0; k < NV; ++k) V[i][k] = (float)row[k];
        }
        std::vector<double> near(nB), nf(nB);
        for (int b = 0; b < nB; ++b) {
            double a = 1e300, c = 1e300;
            for (int i = 0; i < n; ++i) {
                const double m = M[(size_t)i * nB + b];
                a = std::min(a, m);
                c = std::min(c, FB[(size_t)i * nB + b] <= ff[i] ? m : 2.0);
            }
            near[b] = std::min(a, 2.0); nf[b] = std::min(c, 2.0);
        }
        std::sort(near.begin(), near.end()); std::sort(nf.begin(), nf.end());
        double g1, u1, g2, u2, g3, u3;
        greedy(pp, ff, S1, false, g1, u1);
        greedy(pp, ff, S1, true, g2, u2);
        std::vector<double> fr(n);
        for (int i = 0; i < n; ++i) fr[i] = rdmin[i] < .5 ? fl : ff[i];
        greedy(pp, fr, S1, true, g3, u3);
        std::vector<double> cur(nS);   // tree joining the brands from the patrols (nearest spot of each brand each time)
        for (int k = 0; k < nS; ++k) { double m = 1e300; for (int p : pp) m = std::min(m, ds[k][p]); cur[k] = m; }
        std::vector<char> got(nB, 0);
        double tree = 0; int half = 0;
        for (int it = 0; it < nB; ++it) {
            int k = 0; double bx = 0;
            for (int j = 0; j < nS; ++j) { const double x = got[br[j]] ? 1e9 : cur[j]; if (j == 0 || x < bx) { bx = x; k = j; } }
            tree += bx; got[br[k]] = 1; half += tree <= .6 * S1 * n;
            for (int j = 0; j < nS; ++j) cur[j] = std::min(cur[j], SS[(size_t)k * nS + j]);
        }
        double Fm = 0, Fmin = 1e300, Fq = 0, fs = 0;
        for (int i = 0; i < n; ++i) { const double F = ff[i] / fl; Fm += F; Fmin = std::min(Fmin, F); Fq += F < .25; fs += ff[i]; }
        double nm = 0, nfm = 0;
        for (int b = 0; b < nB; ++b) { nm += near[b]; nfm += nf[b]; }
        const double g[NG] = {n / 8.0, ref.size() / 4.0, nB / 32.0, S1 / 100.0, S2 / 100.0, (nDays - day) / 8.0, day / 8.0, roadfr,
                              Fm / n, Fmin, Fq / n, fs / (n * (double)(S1 + S2)), nm / nB, near[nB - 1], near[(int)(.75 * (nB - 1))],
                              nfm / nB, nf[nB - 1], g1 / nB, u1, g2 / nB, u2, g3 / nB, u3, std::min(4.0, tree / ((double)S1 * n)),
                              (double)half / nB, (double)todayBrands / nB};
        for (int k = 0; k < NG; ++k) G[k] = (float)g[k];
        return true;
    }

    // ensemble mean of the 5 networks on raw features (normalisation of each network, eval mode). Weights are [in][out], so the
    // inner loops run over the outputs; the team part of the first layer is shared by the patrols
    static double net(const float V[MAXP][NV], const float G[NG]) {
        constexpr int NX = H + NG;
        double acc = 0;
        for (int m = 0; m < mang_a_w::NNET; ++m) {
            const mang_a_w::Net& w = mang_a_w::NETS[m];
            float gn[NG], vn[NV], base[H], h1[H], h2[H], sum[H] = {}, k1[H], k2[H];
            for (int k = 0; k < NG; ++k) gn[k] = std::min(6.0f, std::max(-6.0f, (G[k] - w.mg[k]) / w.sg[k]));
            for (int o = 0; o < H; ++o) base[o] = w.e0b[o];
            for (int c = 0; c < NG; ++c) { const float x = gn[c], *r = w.e0w + (NV + c) * H; for (int o = 0; o < H; ++o) base[o] += r[o] * x; }
            for (int i = 0; i < MAXP; ++i) {
                if (!(V[i][0] > 0)) continue;   // absent patrol: masked out
                for (int k = 0; k < NV; ++k) vn[k] = std::min(6.0f, std::max(-6.0f, (V[i][k] - w.mv[k]) / w.sv[k]));
                for (int o = 0; o < H; ++o) h1[o] = base[o];
                for (int c = 0; c < NV; ++c) { const float x = vn[c], *r = w.e0w + c * H; for (int o = 0; o < H; ++o) h1[o] += r[o] * x; }
                for (int o = 0; o < H; ++o) { h1[o] = h1[o] > 0 ? h1[o] : 0; h2[o] = w.e2b[o]; }
                for (int c = 0; c < H; ++c) { const float x = h1[c], *r = w.e2w + c * H; for (int o = 0; o < H; ++o) h2[o] += r[o] * x; }
                for (int o = 0; o < H; ++o) sum[o] += h2[o] > 0 ? h2[o] : 0;
            }
            for (int o = 0; o < H; ++o) k1[o] = w.f0b[o];
            for (int c = 0; c < NX; ++c) {
                const float x = c < H ? sum[c] / 4 : gn[c - H], *r = w.f0w + c * H;
                for (int o = 0; o < H; ++o) k1[o] += r[o] * x;
            }
            for (int o = 0; o < H; ++o) { k1[o] = k1[o] > 0 ? k1[o] : 0; k2[o] = w.f3b[o]; }
            for (int c = 0; c < H; ++c) { const float x = k1[c], *r = w.f3w + c * H; for (int o = 0; o < H; ++o) k2[o] += r[o] * x; }
            float s = w.f5b[0];
            for (int c = 0; c < H; ++c) s += w.f5w[c] * (k2[c] > 0 ? k2[c] : 0);
            acc += s;
        }
        return acc / mang_a_w::NNET;
    }

    // value of an end-of-day state (NaN when undefined: no two days after today, no patrol, more than 8 patrols)
    double value(const std::vector<Agent>& end, int todayBrands) const {
        float V[MAXP][NV], G[NG];
        if (!features(end, todayBrands, V, G)) return NAN;
        return net(V, G);
    }
};

}  // namespace alpha
