#include <gtest/gtest.h>

#include <cmath>

#include "pso_autotuner/pso.hpp"

using namespace psotune;

TEST(ParticleSwarm, ConstrictionCoefficientsMatchClercKennedy) {
    ParticleSwarm pso({{0, 1}});
    EXPECT_NEAR(pso.inertia(), 0.7298, 1e-4);
    EXPECT_NEAR(pso.c1(), 1.4962, 1e-4);
    EXPECT_NEAR(pso.c2(), 1.4962, 1e-4);
}

TEST(ParticleSwarm, FindsMinimumOfShiftedQuadratic) {
    PsoOptions o;
    o.swarm_size = 20;
    o.max_iterations = 60;
    ParticleSwarm pso({{-5, 5}, {-5, 5}, {-5, 5}}, o);
    const auto best = pso.minimize([](const std::vector<double>& x) {
        return std::pow(x[0] - 1.5, 2) + std::pow(x[1] + 2.0, 2) + std::pow(x[2] - 0.25, 2);
    });
    EXPECT_NEAR(best.position[0], 1.5, 1e-3);
    EXPECT_NEAR(best.position[1], -2.0, 1e-3);
    EXPECT_NEAR(best.position[2], 0.25, 1e-3);
    EXPECT_LT(best.cost, 1e-5);
}

TEST(ParticleSwarm, FindsMinimumOnTheBoundary) {
    // Unconstrained minimum at (-3, 8) lies outside; the answer is the corner.
    ParticleSwarm pso({{0, 5}, {0, 5}});
    const auto best = pso.minimize([](const std::vector<double>& x) {
        return std::pow(x[0] + 3, 2) + std::pow(x[1] - 8, 2);
    });
    EXPECT_NEAR(best.position[0], 0.0, 1e-6);
    EXPECT_NEAR(best.position[1], 5.0, 1e-6);
}

TEST(ParticleSwarm, KeepsEveryCandidateInsideBounds) {
    PsoOptions o;
    o.max_iterations = 20;
    ParticleSwarm pso({{-1, 2}, {10, 11}}, o);
    pso.minimize([](const std::vector<double>& x) { return -x[0] - x[1]; });
    for (const auto& r : pso.records()) {
        EXPECT_GE(r.position[0], -1.0);
        EXPECT_LE(r.position[0], 2.0);
        EXPECT_GE(r.position[1], 10.0);
        EXPECT_LE(r.position[1], 11.0);
    }
}

TEST(ParticleSwarm, BestCostNeverGetsWorse) {
    ParticleSwarm pso({{-10, 10}, {-10, 10}});
    pso.minimize([](const std::vector<double>& x) { return std::abs(x[0]) + std::abs(x[1] - 3); });
    const auto& h = pso.best_history();
    ASSERT_EQ(h.size(), 31u);  // initial population + 30 iterations
    for (std::size_t k = 1; k < h.size(); ++k) EXPECT_LE(h[k].cost, h[k - 1].cost);
}

TEST(ParticleSwarm, AvoidsInfiniteCostRegion) {
    // Anything with x > 1 is "unstable" and gets +inf; the best is at x = 1.
    PsoOptions o;
    o.max_iterations = 40;
    ParticleSwarm pso({{0, 4}}, o);
    const auto best = pso.minimize([](const std::vector<double>& x) {
        return x[0] > 1.0 ? std::numeric_limits<double>::infinity() : -x[0];
    });
    EXPECT_LE(best.position[0], 1.0);
    EXPECT_GT(best.position[0], 0.99);
}

TEST(ParticleSwarm, SameSeedGivesSameResult) {
    auto f = [](const std::vector<double>& x) { return std::sin(3 * x[0]) + x[1] * x[1]; };
    ParticleSwarm a({{-2, 2}, {-2, 2}}), b({{-2, 2}, {-2, 2}});
    const auto ra = a.minimize(f);
    const auto rb = b.minimize(f);
    EXPECT_EQ(ra.position, rb.position);
    EXPECT_EQ(ra.cost, rb.cost);
}

TEST(ParticleSwarm, RejectsBadBounds) {
    EXPECT_THROW(ParticleSwarm({{1, 1}}), std::invalid_argument);
    EXPECT_THROW(ParticleSwarm({}), std::invalid_argument);
}
