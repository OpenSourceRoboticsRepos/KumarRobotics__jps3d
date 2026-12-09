// OSRR replication benchmark for jps3d (Liu et al., RA-L 2017).
// For each map: JPS vs A* (same JPSPlanner, use_jps=true/false), repeated runs,
// median wall time, path cost equality, number of closed (expanded) nodes,
// path collision check; then Safe Flight Corridor (SFC) generation with
// DecompUtil's EllipsoidDecomp on the JPS path, checking that each path
// segment lies inside its polyhedron and that no obstacle voxel centre lies
// strictly inside any polyhedron.
//
// Usage: jps_bench <data_dir>
#include <decomp_util/ellipsoid_decomp.h>   // must come first: superset of jps3d data_type.h (same include guard)
// jps_basis/data_utils.h not included: it redefines DecompUtil's data_utils.h templates (no common guard)
#include <jps_planner/jps_planner/jps_planner.h>
#include "read_map.hpp"
#include <algorithm>
#include <chrono>
#include <random>
#include <string>

using namespace JPS;
typedef std::chrono::steady_clock Clock;
static double ms_since(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
static double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
template <int Dim> static double path_len(const vec_Vecf<Dim>& p) {
  double d = 0;
  for (size_t i = 1; i < p.size(); i++) d += (p[i] - p[i - 1]).norm();
  return d;
}
// dense sampling of every segment; any sample in an occupied/outside cell -> collision
template <int Dim>
static bool path_free(MapUtil<Dim>& m, const vec_Vecf<Dim>& p) {
  for (size_t i = 1; i < p.size(); i++) {
    const double L = (p[i] - p[i - 1]).norm();
    const int n = std::max(1, (int)std::ceil(L / (m.getRes() * 0.1)));
    for (int k = 0; k <= n; k++) {
      Vecf<Dim> q = p[i - 1] + (p[i] - p[i - 1]) * (double)k / n;
      if (!m.isFree(m.floatToInt(q))) return false;
    }
  }
  return true;
}

// exact check of a raw JPS/A* grid path: every segment must be a straight grid line
// (axis or diagonal) and every traversed cell must be free
template <int Dim>
static bool grid_path_free(MapUtil<Dim>& m, const vec_Vecf<Dim>& p) {
  for (size_t i = 1; i < p.size(); i++) {
    Veci<Dim> a = m.floatToInt(p[i - 1]), b = m.floatToInt(p[i]);
    Veci<Dim> d = b - a, st;
    int n = d.cwiseAbs().maxCoeff();
    for (int k = 0; k < Dim; k++) {
      if (d(k) != 0 && std::abs(d(k)) != n) return false;
      st(k) = d(k) > 0 ? 1 : (d(k) < 0 ? -1 : 0);
    }
    for (int k = 0; k <= n; k++) if (!m.isFree(Veci<Dim>(a + st * k))) return false;
  }
  return true;
}
// library semantics used by getPath() itself (MapUtil::isBlocked ray trace, cells >= 100)
template <int Dim>
static bool lib_path_free(MapUtil<Dim>& m, const vec_Vecf<Dim>& p) {
  for (size_t i = 1; i < p.size(); i++) if (m.isBlocked(p[i - 1], p[i])) return false;
  return true;
}
template <int Dim>
static double min_obs_dist(const vec_Vecf<Dim>& obs, const vec_Vecf<Dim>& p) {
  double best = 1e9;
  for (size_t i = 1; i < p.size(); i++) {
    Vecf<Dim> a = p[i - 1], ab = p[i] - p[i - 1];
    double L2 = std::max(1e-12, ab.squaredNorm());
    for (const auto& o : obs) {
      double t = std::min(1.0, std::max(0.0, (o - a).dot(ab) / L2));
      best = std::min(best, (a + ab * t - o).norm());
    }
  }
  return best;
}

static int g_fail = 0;
#define CHECK(cond, msg) do { bool _c = (cond); printf("  [%s] %s\n", _c ? "ok" : "FAIL", msg); if (!_c) g_fail++; } while (0)

template <int Dim>
static void run_case(const std::string& name, const Vecf<Dim>& ori, const Veci<Dim>& dim,
                     const std::vector<signed char>& data, double res,
                     const Vecf<Dim>& start, const Vecf<Dim>& goal, int reps,
                     bool expect_speedup, double bbox) {
  // MapUtil::isBlocked() (used by JPSPlanner::getPath() to shortcut waypoints) only treats
  // cells >= 100 as obstacles, but test/read_map.hpp stores occupied cells as 1. Use the
  // ROS occupancy convention (100) so getPath() is meaningful; see check_reader_issue().
  std::vector<signed char> data100(data);
  for (auto& c : data100) c = c > 0 ? 100 : 0;
  auto map_util = std::make_shared<MapUtil<Dim>>();
  map_util->setMap(ori, dim, data100, res);
  long ncells = 1; for (int i = 0; i < Dim; i++) ncells *= dim(i);
  long nocc = 0; for (auto c : data) nocc += c > 0;
  printf("\n=== %s (%dD, dim %s, %ld cells, %.1f%% occupied, res %.3g m) ===\n", name.c_str(), Dim,
         [&] { std::string s; for (int i = 0; i < Dim; i++) s += (i ? "x" : "") + std::to_string(dim(i)); return s; }().c_str(),
         ncells, 100.0 * nocc / ncells, res);

  JPSPlanner<Dim> planner(false);
  planner.setMapUtil(map_util);
  planner.updateMap();

  std::vector<double> tj, ta;
  bool vj = false, va = false;
  vec_Vecf<Dim> pj, pa, pj_simpl;
  size_t cj = 0, ca = 0;
  for (int r = 0; r < reps; r++) {
    auto t0 = Clock::now();
    vj = planner.plan(start, goal, 1, true);
    tj.push_back(ms_since(t0));
    pj = planner.getRawPath(); pj_simpl = planner.getPath(); cj = planner.getCloseSet().size();
    t0 = Clock::now();
    va = planner.plan(start, goal, 1, false);
    ta.push_back(ms_since(t0));
    pa = planner.getRawPath(); ca = planner.getCloseSet().size();
  }
  const double lj = path_len<Dim>(pj), la = path_len<Dim>(pa);
  printf("  JPS : valid=%d  median %.3f ms (min %.3f, %d runs)  cost %.6f  closed nodes %zu  waypoints %zu\n",
         vj, median(tj), *std::min_element(tj.begin(), tj.end()), reps, lj, cj, pj.size());
  printf("  A*  : valid=%d  median %.3f ms (min %.3f, %d runs)  cost %.6f  closed nodes %zu  waypoints %zu\n",
         va, median(ta), *std::min_element(ta.begin(), ta.end()), reps, la, ca, pa.size());
  const double speedup = median(ta) / std::max(1e-6, median(tj));
  printf("  A*/JPS time ratio: %.1fx\n", speedup);
  printf("BENCH,%s,%dD,%ld,%.6f,%.6f,%.4f,%.4f,%zu,%zu,%.2f\n", name.c_str(), Dim, ncells, lj, la,
         median(tj), median(ta), cj, ca, speedup);
  CHECK(vj && va, "both planners found a path");
  CHECK(std::abs(lj - la) < 1e-6 * std::max(1.0, la), "JPS cost == A* cost (both optimal on the grid)");
  CHECK(grid_path_free<Dim>(*map_util, pj) && grid_path_free<Dim>(*map_util, pa), "JPS and A* raw paths are valid grid paths through free cells");
  if (expect_speedup) CHECK(speedup > 1.0, "JPS faster than A*");
  CHECK(vj && lib_path_free<Dim>(*map_util, pj_simpl), "simplified JPS path (getPath) not blocked (library ray trace)");
  printf("  info: simplified path vs dense sampling (0.1 res, corners count as hits): %s\n",
         path_free<Dim>(*map_util, pj_simpl) ? "free" : "touches occupied cells (corner grazing)");
  if (!vj) return;
  vec_Vecf<Dim> obs = map_util->getCloud();
  const double dmin = min_obs_dist<Dim>(obs, pj_simpl);
  printf("  info: min distance obstacle-centre to simplified path: %.4f m (%.2f res)\n", dmin, dmin / res);
  if (dmin < 1e-6) { CHECK(false, "SFC skipped: obstacle centre on path (DecompUtil would loop forever)"); return; }

  // ---- Safe Flight Corridor on the (simplified) JPS path ----
  // Default constructor (no global bounding box), as in sikang/DecompROS test_path_decomp_3d:
  // the 3-D add_global_bbox() of DecompUtil b0836c7 adds the lower Y face at y_max with normal
  // -y, which makes every 3-D polyhedron empty (see check_decomp_bbox_issue()).
  EllipsoidDecomp<Dim> decomp;
  decomp.set_obs(obs);
  decomp.set_local_bbox(Vecf<Dim>::Constant(bbox));
  std::vector<double> ts;
  for (int r = 0; r < std::max(1, reps / 2); r++) {
    auto t0 = Clock::now();
    decomp.dilate(pj_simpl);
    ts.push_back(ms_since(t0));
  }
  const auto polys = decomp.get_polyhedrons();
  bool seg_inside = true; int n_obs_inside = 0, n_out = 0; double max_viol = -1e9;
  for (size_t i = 0; i < polys.size(); i++) {
    for (int k = 0; k <= 20; k++) {
      Vecf<Dim> q = pj_simpl[i] + (pj_simpl[i + 1] - pj_simpl[i]) * k / 20.0;
      if (!polys[i].inside(q)) seg_inside = false;
      for (const auto& h : polys[i].hyperplanes()) max_viol = std::max(max_viol, h.signed_dist(q));
      if (!polys[i].inside(q)) n_out++;
    }
    for (const auto& o : obs) {
      bool in = true;
      for (const auto& h : polys[i].hyperplanes())
        if (h.signed_dist(o) > -1e-6) { in = false; break; }
      if (in) n_obs_inside++;
    }
  }
  size_t nh = 0; for (const auto& p : polys) nh += p.hyperplanes().size();
  printf("  SFC : %zu waypoints -> %zu polyhedra (%.1f faces avg), %zu obstacle points, decomposition median %.3f ms\n",
         pj_simpl.size(), polys.size(), polys.empty() ? 0.0 : (double)nh / polys.size(), obs.size(), median(ts));
  printf("  info: path samples outside their polyhedron: %d of %zu, max violation %.4g m\n", n_out, polys.size() * 21, max_viol);
  printf("SFC,%s,%zu,%zu,%.4f,%d,%d\n", name.c_str(), polys.size(), obs.size(), median(ts), seg_inside, n_obs_inside);
  CHECK(seg_inside, "every JPS segment lies inside its corridor polyhedron");
  CHECK(n_obs_inside == 0, "no obstacle point strictly inside any polyhedron");
}

template <int Dim>
static void run_yaml(const std::string& file, int reps, bool expect_speedup, double bbox, double shift = 0.0) {
  MapReader<Veci<Dim>, Vecf<Dim>> reader(file, false);
  if (!reader.exist()) { printf("cannot read %s\n", file.c_str()); g_fail++; return; }
  Vecf<Dim> s, g;
  for (int i = 0; i < Dim; i++) { s(i) = reader.start(i) + shift * reader.resolution(); g(i) = reader.goal(i) + shift * reader.resolution(); }
  std::string name = file.substr(file.find_last_of('/') + 1);
  if (shift != 0.0) name += "(start/goal+0.5res)";
  run_case<Dim>(name, reader.origin(), reader.dim(), reader.data(), reader.resolution(), s, g, reps, expect_speedup, bbox);
}

// synthetic 3-D "forest + floating boxes" map like the paper's cluttered environments
static void run_synthetic3d(const std::string& name, int nx, int ny, int nz, double res, int npillars,
                            int nboxes, unsigned seed, int reps) {
  std::vector<signed char> d(nx * ny * nz, 0);
  std::mt19937 rng(seed);
  auto set = [&](int x, int y, int z) { if (x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz) d[x + nx * y + nx * ny * z] = 1; };
  std::uniform_int_distribution<int> ux(0, nx - 1), uy(0, ny - 1), uz(0, nz - 1);
  const int pr = std::max(1, (int)std::round(0.3 / res));  // pillar half-width 0.3 m
  for (int k = 0; k < npillars; k++) {
    int cx = ux(rng), cy = uy(rng);
    for (int x = cx - pr; x <= cx + pr; x++) for (int y = cy - pr; y <= cy + pr; y++) for (int z = 0; z < nz; z++) set(x, y, z);
  }
  const int br = std::max(1, (int)std::round(0.5 / res));  // floating box half-size 0.5 m
  for (int k = 0; k < nboxes; k++) {
    int cx = ux(rng), cy = uy(rng), cz = uz(rng);
    for (int x = cx - br; x <= cx + br; x++) for (int y = cy - br; y <= cy + br; y++) for (int z = cz - br; z <= cz + br; z++) set(x, y, z);
  }
  // keep 1 m free around start and goal
  const int fr = (int)std::round(1.0 / res);
  for (int x = 0; x < fr; x++) for (int y = 0; y < fr; y++) for (int z = 0; z < nz; z++) {
    d[x + nx * y + nx * ny * z] = 0; d[(nx - 1 - x) + nx * (ny - 1 - y) + nx * ny * z] = 0; }
  Vec3f ori(0, 0, 0);
  Vec3f s(0.5 * fr * res, 0.5 * fr * res, 0.5 * nz * res);
  Vec3f g(nx * res - 0.5 * fr * res, ny * res - 0.5 * fr * res, 0.5 * nz * res);
  run_case<3>(name, ori, Vec3i(nx, ny, nz), d, res, s, g, reps, true, 2.0);
}

static void run_synthetic2d(const std::string& name, int nx, int ny, double res, int nboxes, unsigned seed, int reps) {
  std::vector<signed char> d(nx * ny, 0);
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> ux(0, nx - 1), uy(0, ny - 1);
  const int br = (int)std::round(0.5 / res);
  for (int k = 0; k < nboxes; k++) {
    int cx = ux(rng), cy = uy(rng);
    for (int x = std::max(0, cx - br); x <= std::min(nx - 1, cx + br); x++)
      for (int y = std::max(0, cy - br); y <= std::min(ny - 1, cy + br); y++) d[x + nx * y] = 1;
  }
  const int fr = (int)std::round(1.0 / res);
  for (int x = 0; x < fr; x++) for (int y = 0; y < fr; y++) { d[x + nx * y] = 0; d[(nx - 1 - x) + nx * (ny - 1 - y)] = 0; }
  Vec2f s(0.5 * fr * res, 0.5 * fr * res), g(nx * res - 0.5 * fr * res, ny * res - 0.5 * fr * res);
  run_case<2>(name, Vec2f(0, 0), Vec2i(nx, ny), d, res, s, g, reps, true, 2.0);
}

// Documents an upstream issue: with occupied cells = 1 (as read by test/read_map.hpp),
// getPath() shortcuts straight through obstacles.
static void check_reader_issue(const std::string& file) {
  MapReader<Vec2i, Vec2f> r(file, false);
  auto m = std::make_shared<OccMapUtil>();
  m->setMap(r.origin(), r.dim(), r.data(), r.resolution());
  JPSPlanner2D p(false); p.setMapUtil(m); p.updateMap();
  p.plan(Vec2f(r.start(0), r.start(1)), Vec2f(r.goal(0), r.goal(1)), 1, true);
  const auto path = p.getPath();
  printf("[known issue] %s with occupied=1 (read_map.hpp): getPath() has %zu waypoints, collision-free=%d\n",
         file.substr(file.find_last_of('/') + 1).c_str(), path.size(), (int)path_free<2>(*m, path));
}

// Documents a DecompUtil issue: EllipsoidDecomp3D(origin, dim) (global bbox) yields polyhedra
// that do not contain their own path segment.
static void check_decomp_bbox_issue() {
  vec_Vec3f path{Vec3f(1, 1, 1), Vec3f(3, 2, 1.5)};
  vec_Vec3f obs{Vec3f(2, 3, 1), Vec3f(2, 0, 1)};
  EllipsoidDecomp3D with_bbox(Vec3f(0, 0, 0), Vec3f(5, 5, 5)), without;
  with_bbox.set_obs(obs); with_bbox.set_local_bbox(Vec3f(2, 2, 2)); with_bbox.dilate(path);
  without.set_obs(obs); without.set_local_bbox(Vec3f(2, 2, 2)); without.dilate(path);
  Vec3f mid = (path[0] + path[1]) / 2;
  printf("[known issue] DecompUtil 3-D global bbox: segment midpoint inside polyhedron with bbox=%d, without=%d\n",
         (int)with_bbox.get_polyhedrons()[0].inside(mid), (int)without.get_polyhedrons()[0].inside(mid));
}

int main(int argc, char** argv) {
  setvbuf(stdout, NULL, _IOLBF, 0);
  std::string dir = argc > 1 ? argv[1] : "/jps3d/data";
  check_decomp_bbox_issue();
  check_reader_issue(dir + "/corridor.yaml");
  check_reader_issue(dir + "/simple.yaml");
  // shipped maps
  run_yaml<2>(dir + "/corridor.yaml", 21, true, 2.0);
  run_yaml<2>(dir + "/simple.yaml", 101, false, 2.0);   // tiny map: timing not meaningful
  // simple3d.yaml as shipped puts start/goal on voxel corners (0,0,0)/(4,4,4); since upstream
  // commit 519604a ("shift the voxel by half resolution") floatToInt maps (0,0,0) to cell -1,
  // so test_planner_3d reports "start is outside!" (ctest still passes: exit code 0).
  // We plan from the corresponding voxel centres instead.
  run_yaml<3>(dir + "/simple3d.yaml", 101, false, 2.0, 0.5); // 5x5x5 map: timing not meaningful
  // synthetic maps (fixed seeds)
  run_synthetic2d("random2d_40x40m_0.05", 800, 800, 0.05, 400, 1, 7);
  run_synthetic3d("forest3d_20x20x4m_0.1", 200, 200, 40, 0.1, 60, 40, 2, 5);
  run_synthetic3d("forest3d_30x30x5m_0.1", 300, 300, 50, 0.1, 150, 120, 3, 3);
  printf("\n[bench] %s (%d failed checks)\n", g_fail ? "FAIL" : "PASS", g_fail);
  return g_fail ? 1 : 0;
}
