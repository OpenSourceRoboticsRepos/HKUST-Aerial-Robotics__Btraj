// Minimal MOSEK 8.1 C-API shim backed by OSQP (open-source QP solver).
// Implements only the MSK_* calls used by Btraj's src/trajectory_generator.cpp,
// with the original signatures from the bundled third_party/mosek/include/mosek.h,
// so the upstream code links against this library (libmosek64.so) unchanged
// and no MOSEK license is needed.
//
// Problem form (MOSEK):  min 0.5 x'Qx   s.t.  blc <= A x <= buc,  blx <= x <= bux
//   Q given as lower-triangular triplets (putqobj), A row-wise (putarow).
// OSQP form:             min 0.5 x'Px + q'x  s.t.  l <= [A; I] x <= u
#include "mosek.h"
#include <osqp.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <map>
#include <vector>
#include <utility>

namespace {
const double INF = 1e30;
struct Task {
  int ncon = 0, nvar = 0;
  std::vector<double> blc, buc, blx, bux;
  std::vector<std::vector<std::pair<int,double>>> Arows;   // row -> (col, value)
  std::map<std::pair<int,int>, double> Q;   // (row<=col upper) -> value
  std::vector<double> x;
  double obj = 0.0;
  MSKsolstae solsta = MSK_SOL_STA_UNKNOWN;
  int iters = 0; double solve_time = 0.0; char status[64] = "not solved";
};
void bounds(MSKboundkeye bk, double bl, double bu, double &l, double &u) {
  switch (bk) {
    case MSK_BK_FR: l = -INF; u = INF; break;
    case MSK_BK_LO: l = bl;   u = INF; break;
    case MSK_BK_UP: l = -INF; u = bu;  break;
    case MSK_BK_FX: l = bl;   u = bl;  break;
    default:        l = bl;   u = bu;  break;  // MSK_BK_RA
  }
}
// build CSC from (row,col)->val map with given number of columns
void toCSC(const std::map<std::pair<int,int>, double> &m, int nrow, int ncol,
           std::vector<c_float> &val, std::vector<c_int> &ind, std::vector<c_int> &ptr) {
  std::vector<std::vector<std::pair<int,double>>> cols(ncol);
  for (auto &e : m) cols[e.first.second].push_back({e.first.first, e.second});
  ptr.assign(ncol + 1, 0);
  for (int j = 0; j < ncol; ++j) {
    for (auto &p : cols[j]) { ind.push_back(p.first); val.push_back(p.second); }
    ptr[j + 1] = (c_int)ind.size();
  }
  (void)nrow;
}
}  // namespace

extern "C" {

MSKrescodee MSKAPI MSK_makeenv(MSKenv_t *env, MSKCONST char *) { *env = (MSKenv_t)new int(0); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_deleteenv(MSKenv_t *env) { if (env && *env) { delete (int*)*env; *env = NULL; } return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_maketask(MSKenv_t, MSKint32t, MSKint32t, MSKtask_t *task) { *task = (MSKtask_t)new Task(); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_deletetask(MSKtask_t *task) { if (task && *task) { delete (Task*)*task; *task = NULL; } return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putintparam(MSKtask_t, MSKiparame, MSKint32t) { return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putdouparam(MSKtask_t, MSKdparame, MSKrealt) { return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putobjsense(MSKtask_t, MSKobjsensee) { return MSK_RES_OK; }  // only minimize is used
MSKrescodee MSKAPI MSK_linkfunctotaskstream(MSKtask_t, MSKstreamtypee, MSKuserhandle_t, MSKstreamfunc) { return MSK_RES_OK; }

MSKrescodee MSKAPI MSK_appendcons(MSKtask_t t, MSKint32t num) {
  Task *T = (Task*)t; T->ncon += num; T->Arows.resize(T->ncon); T->blc.resize(T->ncon, -INF); T->buc.resize(T->ncon, INF); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_appendvars(MSKtask_t t, MSKint32t num) {
  // MOSEK: new variables are fixed at zero until bounds are given
  Task *T = (Task*)t; T->nvar += num; T->blx.resize(T->nvar, 0.0); T->bux.resize(T->nvar, 0.0); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putvarbound(MSKtask_t t, MSKint32t j, MSKboundkeye bk, MSKrealt bl, MSKrealt bu) {
  Task *T = (Task*)t; if (j < 0 || j >= T->nvar) return MSK_RES_ERR_INDEX; bounds(bk, bl, bu, T->blx[j], T->bux[j]); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putconbound(MSKtask_t t, MSKint32t i, MSKboundkeye bk, MSKrealt bl, MSKrealt bu) {
  Task *T = (Task*)t; if (i < 0 || i >= T->ncon) return MSK_RES_ERR_INDEX; bounds(bk, bl, bu, T->blc[i], T->buc[i]); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putarow(MSKtask_t t, MSKint32t i, MSKint32t nzi, MSKCONST MSKint32t *subi, MSKCONST MSKrealt *vali) {
  Task *T = (Task*)t; if (i < 0 || i >= T->ncon) return MSK_RES_ERR_INDEX;
  T->Arows[i].clear();
  for (int k = 0; k < nzi; ++k) T->Arows[i].push_back({subi[k], vali[k]});
  return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_putqobj(MSKtask_t t, MSKint32t n, MSKCONST MSKint32t *qi, MSKCONST MSKint32t *qj, MSKCONST MSKrealt *qv) {
  Task *T = (Task*)t; T->Q.clear();
  for (int k = 0; k < n; ++k) {           // lower-triangular input -> upper-triangular for OSQP
    int r = qi[k], c = qj[k]; if (r > c) std::swap(r, c);
    T->Q[{r, c}] = qv[k];                 // MOSEK semantics: later duplicates overwrite
  }
  return MSK_RES_OK; }

MSKrescodee MSKAPI MSK_optimizetrm(MSKtask_t t, MSKrescodee *trmcode) {
  Task *T = (Task*)t; const int n = T->nvar, mc = T->ncon, m = mc + n;
  // A_osqp = [A; I]
  std::map<std::pair<int,int>, double> Aall;
  for (int i = 0; i < mc; ++i) for (auto &e : T->Arows[i]) Aall[{i, e.first}] += e.second;
  for (int j = 0; j < n; ++j) Aall[{mc + j, j}] += 1.0;
  std::vector<c_float> Pv, Av; std::vector<c_int> Pi, Pp, Ai, Ap;
  toCSC(T->Q, n, n, Pv, Pi, Pp); toCSC(Aall, m, n, Av, Ai, Ap);
  std::vector<c_float> q(n, 0.0), l(m), u(m);
  for (int i = 0; i < mc; ++i) { l[i] = std::max(T->blc[i], -OSQP_INFTY); u[i] = std::min(T->buc[i], OSQP_INFTY); }
  for (int j = 0; j < n; ++j)  { l[mc+j] = std::max(T->blx[j], -OSQP_INFTY); u[mc+j] = std::min(T->bux[j], OSQP_INFTY); }

  OSQPData data;
  data.n = n; data.m = m;
  data.P = csc_matrix(n, n, (c_int)Pv.size(), Pv.data(), Pi.data(), Pp.data());
  data.A = csc_matrix(m, n, (c_int)Av.size(), Av.data(), Ai.data(), Ap.data());
  data.q = q.data(); data.l = l.data(); data.u = u.data();
  // Tolerances: default 1e-5 (MOSEK was run with 1e-4 by the upstream code).
  // If OSQP stalls (max iterations), continue warm-started with looser tolerances.
  OSQPSettings settings; osqp_set_default_settings(&settings);
  settings.verbose = 0; settings.polish = 1; settings.polish_refine_iter = 10;
  settings.eps_abs = getenv("SHIM_EPS") ? atof(getenv("SHIM_EPS")) : 1e-5;
  settings.eps_rel = settings.eps_abs;
  settings.max_iter = 20000;
  OSQPWorkspace *work = NULL;
  c_int err = osqp_setup(&work, &data, &settings);
  if (err || !work) { c_free(data.P); c_free(data.A); *trmcode = MSK_RES_ERR_UNKNOWN; return MSK_RES_ERR_UNKNOWN; }
  osqp_solve(work);
  double total_time = work->info->run_time; int total_iter = (int)work->info->iter; int retries = 0;
  double eps = settings.eps_abs;
  while (work->info->status_val == OSQP_MAX_ITER_REACHED && eps < 1e-3) {
    eps *= 10.0; ++retries;
    osqp_update_eps_abs(work, eps); osqp_update_eps_rel(work, eps);
    osqp_solve(work);
    total_time += work->info->run_time; total_iter += (int)work->info->iter;
  }
  c_int st = work->info->status_val;
  T->iters = total_iter; T->solve_time = total_time;
  snprintf(T->status, sizeof(T->status), "%s%s%s", work->info->status, work->info->status_polish == 1 ? " (polished)" : "",
           retries ? (eps >= 1e-3 ? " (eps 1e-3)" : eps >= 1e-4 ? " (eps 1e-4)" : " (retry)") : "");
  if (st == OSQP_SOLVED) T->solsta = MSK_SOL_STA_OPTIMAL;
  else if (st == OSQP_SOLVED_INACCURATE) T->solsta = MSK_SOL_STA_NEAR_OPTIMAL;
  else if (st == OSQP_PRIMAL_INFEASIBLE || st == OSQP_PRIMAL_INFEASIBLE_INACCURATE) T->solsta = MSK_SOL_STA_PRIM_INFEAS_CER;
  else if (st == OSQP_DUAL_INFEASIBLE || st == OSQP_DUAL_INFEASIBLE_INACCURATE) T->solsta = MSK_SOL_STA_DUAL_INFEAS_CER;
  else T->solsta = MSK_SOL_STA_UNKNOWN;
  T->x.assign(work->solution->x, work->solution->x + n);
  T->obj = work->info->obj_val;
  osqp_cleanup(work); c_free(data.P); c_free(data.A);
  *trmcode = MSK_RES_OK;
  return MSK_RES_OK;
}
MSKrescodee MSKAPI MSK_solutionsummary(MSKtask_t t, MSKstreamtypee) {
  Task *T = (Task*)t;
  printf("[mosek_osqp_shim] OSQP: vars=%d cons=%d status=%s iter=%d obj=%.6g osqp_time=%.4fs\n",
         T->nvar, T->ncon, T->status, T->iters, T->obj, T->solve_time);
  fflush(stdout); return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_getsolsta(MSKtask_t t, MSKsoltypee, MSKsolstae *s) { *s = ((Task*)t)->solsta; return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_getxx(MSKtask_t t, MSKsoltypee, MSKrealt *xx) {
  Task *T = (Task*)t; for (size_t j = 0; j < T->x.size(); ++j) xx[j] = T->x[j]; return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_getprimalobj(MSKtask_t t, MSKsoltypee, MSKrealt *o) { *o = ((Task*)t)->obj; return MSK_RES_OK; }
MSKrescodee MSKAPI MSK_getcodedesc(MSKrescodee code, char *symname, char *str) {
  snprintf(symname, MSK_MAX_STR_LEN, "MSK_RES_%d", (int)code);
  snprintf(str, MSK_MAX_STR_LEN, "error from mosek_osqp_shim (code %d)", (int)code); return MSK_RES_OK; }

}  // extern "C"
