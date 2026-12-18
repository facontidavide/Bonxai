// Differential tests of Bonxai::fcl_util against brute force, an analytic oracle and, when octomap
// is there, fcl::OcTree.
#include <gtest/gtest.h>
#ifdef BONXAI_TEST_WITH_OCTOMAP
#include <octomap/octomap.h>
#endif

#include <chrono>
#include <random>
#include <set>

#include "bonxai_map/fcl_collision.hpp"

using namespace Bonxai;
using D = double;

namespace {
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point a) {
  return std::chrono::duration<double, std::milli>(Clock::now() - a).count();
}

// distance from point p to the cube of cell c (analytic)
double distPointCube(const Eigen::Vector3d& p, CoordT c, double res) {
  double s = 0;
  for (int i = 0; i < 3; ++i) {
    double lo = c[i] * res, hi = (c[i] + 1) * res;  // CoordT::operator[] non-const
    double d = std::max({lo - p[i], 0.0, p[i] - hi});
    s += d * d;
  }
  return std::sqrt(s);
}

struct Scene {
  double res;
  VoxelGrid<EmptyVoxel> grid;
  std::vector<CoordT> cells;
  Scene(double r)
      : res(r),
        grid(r) {}
  void add(const CoordT& c) {
    if (grid.createAccessor().setCellOn(c))
      return;
    cells.push_back(c);
  }
};

// a scene crossing zero in every axis: random blobs, a wall, a floor, single cells far away
Scene makeScene(double res, int seed, int n_random) {
  Scene s(res);
  std::mt19937 rng(seed);
  auto acc = s.grid.createAccessor();
  auto put = [&](int x, int y, int z) {
    if (!acc.setCellOn({x, y, z}))
      s.cells.push_back({x, y, z});
  };
  int span = int(3.0 / res);
  for (int i = 0; i < n_random; ++i)
    put(int(rng() % (2 * span)) - span, int(rng() % (2 * span)) - span,
        int(rng() % (2 * span)) - span);
  for (int x = -span; x < span; ++x)
    for (int y = -span; y < span; ++y) put(x, y, -span);  // floor
  for (int y = -span; y < span; ++y)
    for (int z = -span; z < 0; ++z) put(span / 2, y, z);  // wall
  put(1000000, -1000000, 7);
  put(-(1 << 29), 3, 3);
  return s;
}

struct Shapes {
  std::vector<std::shared_ptr<fcl::CollisionGeometry<D>>> g;
  Shapes() {
    g.push_back(std::make_shared<fcl::Sphered>(0.31));
    g.push_back(std::make_shared<fcl::Boxd>(0.5, 0.2, 0.9));
    g.push_back(std::make_shared<fcl::Capsuled>(0.2, 0.8));
    g.push_back(std::make_shared<fcl::Cylinderd>(0.25, 0.7));
  }
};

fcl::Transform3<D> randomPose(std::mt19937& rng, double res, bool on_borders) {
  std::uniform_real_distribution<double> u(-3.2, 3.2), a(-1, 1);
  fcl::Transform3<D> tf = fcl::Transform3<D>::Identity();
  Eigen::Vector3d t(u(rng), u(rng), u(rng));
  if (on_borders)
    for (int i = 0; i < 3; ++i) t[i] = std::round(t[i] / res) * res;  // exactly k*res
  tf.translation() = t;
  Eigen::Quaterniond q(a(rng), a(rng), a(rng), a(rng));
  q.normalize();
  if (on_borders && (rng() & 1))
    q = Eigen::Quaterniond::Identity();  // axis aligned: faces exactly on cell borders
  tf.linear() = q.toRotationMatrix();
  return tf;
}

bool brute(const Scene& s, const fcl::CollisionObject<D>& obj) {
  fcl::Boxd cube(s.res, s.res, s.res);
  fcl::CollisionRequest<D> req;
  for (auto c : s.cells) {
    fcl::CollisionResult<D> r;
    fcl::collide(
        &cube, fcl_util::CellTransform<D>(c, s.res), obj.collisionGeometry().get(),
        obj.getTransform(), req, r);
    if (r.isCollision())
      return true;
  }
  return false;
}
double bruteDist(const Scene& s, const fcl::CollisionObject<D>& obj) {
  fcl::Boxd cube(s.res, s.res, s.res);
  fcl::DistanceRequest<D> req;
  double best = 1e30;
  for (auto c : s.cells) {
    fcl::DistanceResult<D> r;
    fcl::distance(
        &cube, fcl_util::CellTransform<D>(c, s.res), obj.collisionGeometry().get(),
        obj.getTransform(), req, r);
    best = std::min(best, r.min_distance);
  }
  return std::max(best, 0.0);
}
}  // namespace

TEST(FclCollide, MatchesBruteForceOnEveryShape) {
  for (double res : {0.1, 0.25}) {
    Scene s = makeScene(res, 1, 800);
    Shapes shapes;
    std::mt19937 rng(5);
    long total = 0, hit = 0, mismatch = 0;
    for (auto& g : shapes.g)
      for (int i = 0; i < 1500; ++i) {
        fcl::CollisionObject<D> obj(g, randomPose(rng, res, i % 3 == 0));
        bool a = fcl_util::Collide<D>(s.grid, obj);
        bool b = brute(s, obj);
        total++;
        hit += b;
        mismatch += a != b;
      }
    printf(
        "res %.2f: %ld queries (%ld collide), mismatches vs brute force %ld\n", res, total, hit,
        mismatch);
    EXPECT_EQ(mismatch, 0);
    EXPECT_GT(hit, total / 10);
    EXPECT_LT(hit, total * 9 / 10);
  }
}

TEST(FclCollide, SphereMatchesAnalyticOracleAndFalsePositiveBound) {
  const double res = 0.1;
  Scene s = makeScene(res, 2, 600);
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> u(-3.2, 3.2);
  long total = 0, wrong = 0, near = 0;
  double max_fp = 0, min_fn = 1e30;
  for (int i = 0; i < 6000; ++i) {
    double r = 0.05 + 0.4 * (rng() % 1000) / 1000.0;
    auto sph = std::make_shared<fcl::Sphered>(r);
    fcl::Transform3<D> tf = fcl::Transform3<D>::Identity();
    Eigen::Vector3d c(u(rng), u(rng), u(rng));
    if (i % 3 == 0)
      for (int k = 0; k < 3; ++k) c[k] = std::round(c[k] / res) * res;
    tf.translation() = c;
    double oracle = 1e30;
    for (auto cell : s.cells) oracle = std::min(oracle, distPointCube(c, cell, res));
    double gap = oracle - r;  // > 0: no contact
    fcl::CollisionObject<D> obj(sph, tf);
    bool got = fcl_util::Collide<D>(s.grid, obj);
    total++;
    if (std::abs(gap) < 1e-6) {
      near++;
      continue;
    }  // touching within FCL's tolerance
    if (got != (gap < 0)) {
      wrong++;
      if (wrong < 5)
        printf("  wrong: gap %.3e got %d\n", gap, got);
    }
    if (got && gap > 0)
      max_fp = std::max(max_fp, gap);
    if (!got && gap < 0)
      min_fn = std::min(min_fn, -gap);
  }
  printf(
      "sphere: %ld queries, %ld within 1e-6 of touching skipped, %ld wrong; largest false positive "
      "gap %.3e, largest false negative depth %.3e\n",
      total, near, wrong, max_fp, min_fn == 1e30 ? 0.0 : min_fn);
  EXPECT_EQ(wrong, 0);
}

TEST(FclCollide, BoxMatchesSeparatingAxisOracle) {
  const double res = 0.1;
  Scene s = makeScene(res, 3, 600);
  std::mt19937 rng(10);
  long wrong = 0, total = 0, skipped = 0;
  for (int i = 0; i < 3000; ++i) {
    Eigen::Vector3d he(
        0.05 + 0.3 * (rng() % 100) / 100, 0.05 + 0.3 * (rng() % 100) / 100,
        0.05 + 0.3 * (rng() % 100) / 100);
    auto box = std::make_shared<fcl::Boxd>(2 * he.x(), 2 * he.y(), 2 * he.z());
    auto tf = randomPose(rng, res, i % 3 == 0);
    // SAT over 15 axes for OBB vs AABB cube, with the margin as signed gap: max over axes of
    // separation
    auto gapOf = [&](const CoordT& c) {
      Eigen::Vector3d ctr((c.x + .5) * res, (c.y + .5) * res, (c.z + .5) * res),
          d = tf.translation() - ctr;
      Eigen::Matrix3d R = tf.linear();
      double h = res / 2;
      double best = -1e30;
      std::vector<Eigen::Vector3d> axes;
      for (int k = 0; k < 3; ++k) {
        Eigen::Vector3d e = Eigen::Vector3d::Unit(k);
        axes.push_back(e);
        axes.push_back(R.col(k));
        for (int m = 0; m < 3; ++m) axes.push_back(e.cross(R.col(m)));
      }
      for (auto& ax : axes) {
        double n = ax.norm();
        if (n < 1e-9)
          continue;
        Eigen::Vector3d a = ax / n;
        double ra = h * (std::abs(a.x()) + std::abs(a.y()) + std::abs(a.z()));
        double rb = he.x() * std::abs(R.col(0).dot(a)) + he.y() * std::abs(R.col(1).dot(a)) +
                    he.z() * std::abs(R.col(2).dot(a));
        best = std::max(best, std::abs(d.dot(a)) - ra - rb);
      }
      return best;  // <0 overlap, >0 separated (a lower bound on the distance)
    };
    double mingap = 1e30;
    for (auto c : s.cells) mingap = std::min(mingap, gapOf(c));
    fcl::CollisionObject<D> obj(box, tf);
    bool got = fcl_util::Collide<D>(s.grid, obj);
    total++;
    if (std::abs(mingap) < 1e-6) {
      skipped++;
      continue;
    }
    if (got != (mingap < 0)) {
      wrong++;
      if (wrong < 5)
        printf("  wrong: gap %.3e got %d\n", mingap, got);
    }
  }
  printf(
      "box vs SAT oracle: %ld queries, %ld touching skipped, %ld wrong\n", total, skipped, wrong);
  EXPECT_EQ(wrong, 0);
}

TEST(FclDistance, MatchesBruteForceAndAnalyticSphere) {
  const double res = 0.1;
  Scene s = makeScene(res, 4, 300);
  Shapes shapes;
  std::mt19937 rng(12);
  double worst = 0;
  long n = 0;
  for (auto& g : shapes.g)
    for (int i = 0; i < 150; ++i) {
      fcl::CollisionObject<D> obj(g, randomPose(rng, res, i % 3 == 0));
      double a = fcl_util::Distance<D>(s.grid, obj, 100.0);
      double b = std::min(bruteDist(s, obj), 100.0);
      worst = std::max(worst, std::abs(a - b));
      n++;
    }
  printf("distance vs brute force: %ld queries, worst abs difference %.3e\n", n, worst);
  EXPECT_LT(worst, 1e-9);
  double worst_s = 0;
  for (int i = 0; i < 400; ++i) {
    double r = 0.1 + 0.2 * (rng() % 100) / 100;
    auto sph = std::make_shared<fcl::Sphered>(r);
    fcl::Transform3<D> tf = fcl::Transform3<D>::Identity();
    std::uniform_real_distribution<double> u(-3.5, 3.5);
    Eigen::Vector3d c(u(rng), u(rng), u(rng));
    tf.translation() = c;
    double oracle = 1e30;
    for (auto cell : s.cells) oracle = std::min(oracle, distPointCube(c, cell, res));
    oracle = std::max(0.0, oracle - r);
    fcl::CollisionObject<D> obj(sph, tf);
    worst_s = std::max(
        worst_s, std::abs(fcl_util::Distance<D>(s.grid, obj, 100.0) - std::min(oracle, 100.0)));
  }
  printf("sphere distance vs analytic: worst abs difference %.3e\n", worst_s);
  EXPECT_LT(worst_s, 1e-6);
}

TEST(FclCollide, EmptyGridAndFarObjects) {
  VoxelGrid<EmptyVoxel> g(0.1);
  auto sph = std::make_shared<fcl::Sphered>(1.0);
  fcl::CollisionObject<D> o(sph, fcl::Transform3<D>::Identity());
  EXPECT_FALSE(fcl_util::Collide<D>(g, o));
  EXPECT_EQ(fcl_util::Distance<D>(g, o, 5.0), 5.0);
  g.createAccessor().setCellOn({0, 0, 0});
  EXPECT_TRUE(fcl_util::Collide<D>(g, o));
  fcl::Transform3<D> far = fcl::Transform3<D>::Identity();
  far.translation() << 1e6, 0, 0;
  fcl::CollisionObject<D> o2(sph, far);
  EXPECT_FALSE(fcl_util::Collide<D>(g, o2));
  EXPECT_NEAR(
      fcl_util::Distance<D>(g, o2, 2e6), 1e6 - 1.0 - 0.0,
      0.2);  // nearest cube corner at (0.1,0.1,0.1)
}

TEST(FclCollide, ProbabilisticPredicate) {
  struct Cell {
    float p;
  };
  VoxelGrid<Cell> g(0.1);
  auto a = g.createAccessor();
  a.setValue({0, 0, 0}, {0.2f});   // free
  a.setValue({20, 0, 0}, {0.9f});  // occupied
  auto occ = [](const Cell& c) { return c.p > 0.5f; };
  auto sph = std::make_shared<fcl::Sphered>(0.05);
  fcl::Transform3<D> t = fcl::Transform3<D>::Identity();
  t.translation() << 0.05, 0.05, 0.05;
  EXPECT_FALSE(fcl_util::Collide<D>(g, fcl::CollisionObject<D>(sph, t), occ));
  t.translation() << 2.05, 0.05, 0.05;
  EXPECT_TRUE(fcl_util::Collide<D>(g, fcl::CollisionObject<D>(sph, t), occ));
}

#ifdef BONXAI_TEST_WITH_OCTOMAP
// ---- speed: Bonxai walk, fcl::OcTree, and brute force on a smaller map ----
TEST(FclSpeed, AgainstOcTreeAndBruteForce) {
  const double res = 0.05;
  // a floor, a wall and 60 boxes of 8 cells: a surface map, no scattered noise
  Scene s = makeScene(res, 6, 0);
  {
    std::mt19937 g(5);
    for (int b = 0; b < 60; ++b) {
      CoordT o{int(g() % 100) - 50, int(g() % 100) - 50, int(g() % 40) - 60};
      for (int x = 0; x < 8; ++x)
        for (int y = 0; y < 8; ++y)
          for (int z = 0; z < 8; ++z) s.add({o.x + x, o.y + y, o.z + z});
    }
  }
  auto ot = std::make_shared<octomap::OcTree>(res);
  for (auto c : s.cells)
    ot->updateNode(
        octomap::point3d(float((c.x + .5) * res), float((c.y + .5) * res), float((c.z + .5) * res)),
        true);
  ot->updateInnerOccupancy();
  fcl::OcTree<D> oct_geom(ot);
  auto octg = std::shared_ptr<fcl::CollisionGeometry<D>>(&oct_geom, [](auto*) {});
  fcl::CollisionObject<D> oct_obj(octg, fcl::Transform3<D>::Identity());
  Shapes shapes;
  std::mt19937 rng(77);
  std::vector<fcl::CollisionObject<D>> objs;
  for (int i = 0; i < 2000; ++i)
    objs.emplace_back(shapes.g[i % 4], randomPose(rng, res, i % 3 == 0));
  size_t n_cells = s.cells.size();
  auto t0 = Clock::now();
  long hb = 0;
  std::vector<char> rb;
  for (auto& o : objs) {
    bool h = fcl_util::Collide<D>(s.grid, o);
    rb.push_back(h);
    hb += h;
  }
  double t_b = ms(t0);
  t0 = Clock::now();
  long ho = 0, disagree = 0;
  size_t k = 0;
  fcl::CollisionRequest<D> req;
  for (auto& o : objs) {
    fcl::CollisionResult<D> r;
    fcl::collide(
        &oct_geom, fcl::Transform3<D>::Identity(), o.collisionGeometry().get(), o.getTransform(),
        req, r);
    ho += r.isCollision();
    disagree += (r.isCollision() != bool(rb[k++]));
  }
  double t_o = ms(t0);
  // who is right when they differ? the brute force over every cell
  long ocree_wrong = 0, bonxai_wrong = 0;
  for (size_t i = 0, shown = 0; i < objs.size(); ++i) {
    fcl::CollisionResult<D> r;
    fcl::collide(
        &oct_geom, fcl::Transform3<D>::Identity(), objs[i].collisionGeometry().get(),
        objs[i].getTransform(), req, r);
    if (r.isCollision() != bool(rb[i])) {
      bool truth = brute(s, objs[i]);
      (truth == bool(rb[i]) ? ocree_wrong : bonxai_wrong)++;
      if (shown++ < 3)
        printf(
            "  query %zu: bonxai %d, fcl::OcTree %d, brute force %d\n", i, int(rb[i]),
            int(r.isCollision()), int(truth));
    }
  }
  printf(
      "  of the disagreements, fcl::OcTree is wrong in %ld and Bonxai in %ld\n", ocree_wrong,
      bonxai_wrong);
  // brute force on the same map, fewer queries
  t0 = Clock::now();
  long bad = 0;
  for (int i = 0; i < 40; ++i) bad += brute(s, objs[i]) != bool(rb[i]);
  double t_f = ms(t0) / 40 * 2000;
  printf(
      "%zu cells, 2000 queries: Bonxai %.1f ms (%ld hits), fcl::OcTree %.1f ms (%ld hits, %ld "
      "disagree with Bonxai), brute force ~%.0f ms (extrapolated from 40, %ld disagree)\n",
      n_cells, t_b, hb, t_o, ho, disagree, t_f, bad);
  EXPECT_EQ(bonxai_wrong, 0);
  EXPECT_EQ(bad, 0);
}
#endif  // BONXAI_TEST_WITH_OCTOMAP

// getAABB() is FCL's cached box: after setTransform() without computeAABB() it is the box of the
// old pose. The queries compute the box themselves, so a sphere moved onto an occupied cell
// collides, and its distance is 0.
TEST(FclCollide, MovedObjectWithoutComputeAABB) {
  VoxelGrid<EmptyVoxel> g(0.1);
  g.createAccessor().setCellOn({50, 0, 0});  // cube [5.0, 5.1] x [0, 0.1] x [0, 0.1]
  auto sph = std::make_shared<fcl::Sphered>(0.2);
  fcl::CollisionObject<D> o(sph, fcl::Transform3<D>::Identity());
  fcl::Transform3<D> t = fcl::Transform3<D>::Identity();
  t.translation() << 5.05, 0.05, 0.05;
  o.setTransform(t);  // no computeAABB()
  EXPECT_TRUE(fcl_util::Collide<D>(g, o));
  EXPECT_EQ(fcl_util::Distance<D>(g, o, 10.0), 0.0);
  // rotated too: the box of the bounding sphere
  t.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  o.setTransform(t);
  EXPECT_TRUE(fcl_util::Collide<D>(g, o));
  // and moved away again: no collision, and the distance of the sphere to the cube
  t.translation() << 0.05, 0.05, 0.05;
  o.setTransform(t);
  EXPECT_FALSE(fcl_util::Collide<D>(g, o));
  EXPECT_NEAR(fcl_util::Distance<D>(g, o, 10.0), 4.95 - 0.2, 1e-9);
}
