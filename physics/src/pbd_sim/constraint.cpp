#include "toy_physics/pbd_sim/constraint.hpp"

#include "toy_physics/common/check.hpp"

#include <algorithm>
#include <cmath>

namespace toy_physics::pbd {

void DistanceConstraint::Solve(std::span<Particle> particles, real h) {
    TOY_ASSERT(m_p1_index < particles.size());
    TOY_ASSERT(m_p2_index < particles.size());
    TOY_ASSERT(h > 0);

    Particle& p1 = particles[m_p1_index];
    Particle& p2 = particles[m_p2_index];

    const Vector3 d = p1.m_position - p2.m_position;
    const real len = d.norm();
    if (IsRealApproxEq<real>(len, 0)) {
        return;
    }

    const Vector3 n = d / len;
    const real c = len - m_dist;

    const real w1 = p1.m_inv_mass;
    const real w2 = p2.m_inv_mass;
    const real w_sum = w1 + w2;
    if (IsRealApproxEq<real>(w_sum, 0)) {
        return;
    }

    const real alpha_bar = m_compliance / (h * h);

    const real dlambda = (-c - alpha_bar * m_lambda) / (w_sum + alpha_bar);
    m_lambda += dlambda;

    // dC/dp1 = n, dC/dp2 = -n.
    p1.m_position += w1 * n * dlambda;
    p2.m_position -= w2 * n * dlambda;
}

void DihedralConstraint::Solve(std::span<Particle> particles, real h) {
    TOY_ASSERT(m_p1_index < particles.size());
    TOY_ASSERT(m_p2_index < particles.size());
    TOY_ASSERT(m_p3_index < particles.size());
    TOY_ASSERT(m_p4_index < particles.size());
    TOY_ASSERT(h > 0);

    Particle& p1 = particles[m_p1_index];
    Particle& p2 = particles[m_p2_index];
    Particle& p3 = particles[m_p3_index];
    Particle& p4 = particles[m_p4_index];

    // Translate so that p1 is at the origin, as in the paper's appendix.
    const Vector3 r2 = p2.m_position - p1.m_position;
    const Vector3 r3 = p3.m_position - p1.m_position;
    const Vector3 r4 = p4.m_position - p1.m_position;

    const Vector3 c1 = r2.cross(r3);
    const Vector3 c2 = r2.cross(r4);
    const real len1 = c1.norm();
    const real len2 = c2.norm();
    if (len1 < kREAL_EPSILON || len2 < kREAL_EPSILON) {
        return;
    }

    const Vector3 n1 = c1 / len1;
    const Vector3 n2 = c2 / len2;

    // d = n1 . n2. Clamp away from +/-1 where acos and the gradient blow up.
    const real d =
        std::clamp(n1.dot(n2), real{-1} + real{1e-6}, real{1} - real{1e-6});
    const real c = std::acos(d) - m_phi0;

    const real one_minus_d2 = std::max(real{1e-8}, real{1} - d * d);
    const real inv_sqrt = real{1} / std::sqrt(one_minus_d2);

    // Gradient vectors from the paper's appendix (with p1 at the origin).
    const Vector3 q3 = (r2.cross(n2) + (n1.cross(r2)) * d) / len1;
    const Vector3 q4 = (r2.cross(n1) + (n2.cross(r2)) * d) / len2;
    const Vector3 q2 = -(r3.cross(n2) + (n1.cross(r3)) * d) / len1 -
                       (r4.cross(n1) + (n2.cross(r4)) * d) / len2;
    const Vector3 q1 = -q2 - q3 - q4;

    const real w1 = p1.m_inv_mass;
    const real w2 = p2.m_inv_mass;
    const real w3 = p3.m_inv_mass;
    const real w4 = p4.m_inv_mass;

    const real sum_wq2 = w1 * q1.squaredNorm() + w2 * q2.squaredNorm() +
                         w3 * q3.squaredNorm() + w4 * q4.squaredNorm();
    if (IsRealApproxEq<real>(sum_wq2, 0)) {
        return;
    }

    const real alpha_tilde = m_compliance / (h * h);
    const real denom = sum_wq2 * inv_sqrt * inv_sqrt + alpha_tilde;
    if (IsRealApproxEq<real>(denom, 0)) {
        return;
    }

    const real dlambda = (-c - alpha_tilde * m_lambda) / denom;
    m_lambda += dlambda;

    // dC/dp_i = q_i / sqrt(1 - d^2), so dp_i = w_i * q_i * dlambda / sqrt(...).
    const real scale = inv_sqrt * dlambda;
    p1.m_position += w1 * q1 * scale;
    p2.m_position += w2 * q2 * scale;
    p3.m_position += w3 * q3 * scale;
    p4.m_position += w4 * q4 * scale;
}

void SphereCollisionConstraint::Solve(std::span<Particle> particles, real h) {
    TOY_ASSERT(m_particle_index < particles.size());
    TOY_ASSERT(h > 0);
    (void)h;

    Particle& p = particles[m_particle_index];
    if (p.m_inv_mass == 0) {
        return;
    }

    const Vector3 d = p.m_position - m_center;
    const real len = d.norm();
    if (len >= m_radius) {
        return;
    }

    Vector3 n;
    if (len < kREAL_EPSILON) {
        // Degenerate: pick an arbitrary direction.
        n = Vector3{0, 1, 0};
    } else {
        n = d / len;
    }

    p.m_position = m_center + n * m_radius;
}

void VolumeConstraint::Solve(std::span<Particle> particles, real h) {
    TOY_ASSERT(m_p1_index < particles.size());
    TOY_ASSERT(m_p2_index < particles.size());
    TOY_ASSERT(m_p3_index < particles.size());
    TOY_ASSERT(m_p4_index < particles.size());
    TOY_ASSERT(h > 0);

    Particle& p1 = particles[m_p1_index];
    Particle& p2 = particles[m_p2_index];
    Particle& p3 = particles[m_p3_index];
    Particle& p4 = particles[m_p4_index];

    const Vector3 a = p2.m_position - p1.m_position;
    const Vector3 b = p3.m_position - p1.m_position;
    const Vector3 c = p4.m_position - p1.m_position;

    const real volume = (real{1} / real{6}) * a.dot(b.cross(c));
    const real constraint = volume - m_rest_volume;

    const Vector3 g2 = (real{1} / real{6}) * b.cross(c);
    const Vector3 g3 = (real{1} / real{6}) * c.cross(a);
    const Vector3 g4 = (real{1} / real{6}) * a.cross(b);
    const Vector3 g1 = -g2 - g3 - g4;

    const real w1 = p1.m_inv_mass;
    const real w2 = p2.m_inv_mass;
    const real w3 = p3.m_inv_mass;
    const real w4 = p4.m_inv_mass;

    const real sum_wg2 = w1 * g1.squaredNorm() + w2 * g2.squaredNorm() +
                         w3 * g3.squaredNorm() + w4 * g4.squaredNorm();
    if (sum_wg2 <= real{0}) {
        return;
    }

    const real alpha_tilde = m_compliance / (h * h);
    const real denom = sum_wg2 + alpha_tilde;
    if (denom < kREAL_EPSILON) {
        return;
    }

    const real dlambda =
        (-constraint - alpha_tilde * m_lambda) / denom;
    m_lambda += dlambda;

    p1.m_position += w1 * g1 * dlambda;
    p2.m_position += w2 * g2 * dlambda;
    p3.m_position += w3 * g3 * dlambda;
    p4.m_position += w4 * g4 * dlambda;
}

void PlaneCollisionConstraint::Solve(std::span<Particle> particles, real h) {
    TOY_ASSERT(m_particle_index < particles.size());
    TOY_ASSERT(h > 0);
    (void)h;

    Particle& p = particles[m_particle_index];
    if (p.m_inv_mass == 0) {
        return;
    }

    const real c = m_normal.dot(p.m_position) - m_offset;
    if (c >= 0) {
        return;
    }

    p.m_position -= c * m_normal;
}

}  // namespace toy_physics::pbd
