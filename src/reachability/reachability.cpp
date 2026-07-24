#include "astrodyn/reachability/reachability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>

namespace astrodyn {
namespace {

constexpr double SOFTENING_M = 1.0;

Vec2 safe_unit(Vec2 v) {
    const double n = norm(v);
    if (n <= 1e-12) return {1.0, 0.0};
    return v / n;
}

Vec2 rotate(Vec2 v, double angle_rad) {
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}

Vec2 interpolate_ephemeris_position(const ReachBody2D& b, double t_s) {
    if (b.ephemeris_states.empty() || b.ephemeris_dt_s <= 0.0) return b.state.r_m;
    if (t_s <= 0.0) return b.ephemeris_states.front().r_m;
    const double f = t_s / b.ephemeris_dt_s;
    const std::size_t i = static_cast<std::size_t>(std::floor(f));
    if (i + 1 >= b.ephemeris_states.size()) return b.ephemeris_states.back().r_m;
    const double a = f - static_cast<double>(i);
    return (1.0 - a) * b.ephemeris_states[i].r_m + a * b.ephemeris_states[i + 1].r_m;
}

Vec2 interpolate_ephemeris_velocity(const ReachBody2D& b, double t_s) {
    if (b.ephemeris_states.empty() || b.ephemeris_dt_s <= 0.0) return b.state.v_m_s;
    if (t_s <= 0.0) return b.ephemeris_states.front().v_m_s;
    const double f = t_s / b.ephemeris_dt_s;
    const std::size_t i = static_cast<std::size_t>(std::floor(f));
    if (i + 1 >= b.ephemeris_states.size()) return b.ephemeris_states.back().v_m_s;
    const double a = f - static_cast<double>(i);
    return (1.0 - a) * b.ephemeris_states[i].v_m_s + a * b.ephemeris_states[i + 1].v_m_s;
}

Vec2 body_position_at(const ReachBody2D& b, double t_s) {
    if (!b.ephemeris_states.empty()) return interpolate_ephemeris_position(b, t_s);
    if (b.fixed) return b.state.r_m;
    return b.state.r_m + t_s * b.state.v_m_s;
}

Vec2 body_velocity_at(const ReachBody2D& b, double t_s) {
    if (!b.ephemeris_states.empty()) return interpolate_ephemeris_velocity(b, t_s);
    return b.fixed ? Vec2{0.0, 0.0} : b.state.v_m_s;
}

Vec2 referenced_position(const ReachabilityProblem2D& problem, const ReachTargetConstraint2D& target, double t_s) {
    if (target.position_reference_body_index >= 0 && target.position_reference_body_index < static_cast<int>(problem.bodies.size())) {
        return body_position_at(problem.bodies[target.position_reference_body_index], t_s) + target.position_m;
    }
    return target.position_m;
}

Vec2 referenced_velocity(const ReachabilityProblem2D& problem, const ReachTargetConstraint2D& target, double t_s) {
    if (target.velocity_reference_body_index >= 0 && target.velocity_reference_body_index < static_cast<int>(problem.bodies.size())) {
        return body_velocity_at(problem.bodies[target.velocity_reference_body_index], t_s) + target.velocity_m_s;
    }
    return target.velocity_m_s;
}

double gravitational_potential_specific(const std::vector<ReachBody2D>& bodies, const Vec2& r_m, double t_s) {
    double phi = 0.0;
    for (const auto& body : bodies) {
        if (!body.gravity_enabled || body.mu_m3_s2 <= 0.0) continue;
        const double d = std::max(1.0, norm(r_m - body_position_at(body, t_s)));
        phi -= body.mu_m3_s2 / d;
    }
    return phi;
}

int strongest_reach_body_index_at_time(const std::vector<ReachBody2D>& bodies, const Vec2& position_m, double t_s) {
    int best = -1;
    double best_a = 0.0;
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        const auto& b = bodies[i];
        if (!b.gravity_enabled || b.mu_m3_s2 <= 0.0) continue;
        const double r2 = std::max(1.0, norm2(position_m - body_position_at(b, t_s)));
        const double a = b.mu_m3_s2 / r2;
        if (a > best_a) { best_a = a; best = i; }
    }
    return best;
}

int event_count(const ReachPath2D& path, ReachEventKind kind) {
    int n = 0;
    for (const auto& e : path.events) if (e.kind == kind) ++n;
    return n;
}

Vec2 accel_from_bodies(const std::vector<ReachBody2D>& bodies, const Vec2& r_m, double t_s) {
    Vec2 a{0.0, 0.0};
    for (const auto& body : bodies) {
        if (!body.gravity_enabled || body.mu_m3_s2 <= 0.0) continue;
        const Vec2 dr = body_position_at(body, t_s) - r_m;
        const double r2 = norm2(dr) + SOFTENING_M * SOFTENING_M;
        const double r = std::sqrt(r2);
        a += (body.mu_m3_s2 / (r2 * r)) * dr;
    }
    return a;
}

Vec2 accel_from_body_states(const std::vector<ReachBody2D>& bodies, const std::vector<State2D>& states, int subject_index) {
    Vec2 a{0.0, 0.0};
    const Vec2 r_m = states[static_cast<std::size_t>(subject_index)].r_m;
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        if (i == subject_index) continue;
        const auto& body = bodies[static_cast<std::size_t>(i)];
        if (!body.gravity_enabled || body.mu_m3_s2 <= 0.0) continue;
        const Vec2 dr = states[static_cast<std::size_t>(i)].r_m - r_m;
        const double r2 = norm2(dr) + SOFTENING_M * SOFTENING_M;
        const double r = std::sqrt(r2);
        a += (body.mu_m3_s2 / (r2 * r)) * dr;
    }
    return a;
}

void precompute_body_ephemerides(ReachabilityProblem2D& problem, double max_time_s, double requested_dt_s) {
    if (problem.bodies.empty()) return;
    const double ephem_dt = std::clamp(std::max(30.0, requested_dt_s), 30.0, 1800.0);
    const int steps = static_cast<int>(std::ceil(std::max(0.0, max_time_s) / ephem_dt));
    if (steps <= 0) return;

    std::vector<State2D> states;
    states.reserve(problem.bodies.size());
    for (const auto& b : problem.bodies) states.push_back(b.state);
    for (auto& b : problem.bodies) {
        b.ephemeris_states.clear();
        b.ephemeris_states.reserve(static_cast<std::size_t>(steps + 1));
        b.ephemeris_dt_s = ephem_dt;
        b.ephemeris_states.push_back(b.state);
    }

    for (int step = 0; step < steps; ++step) {
        std::vector<Vec2> a0(states.size(), Vec2{0.0, 0.0});
        for (int i = 0; i < static_cast<int>(states.size()); ++i) {
            if (problem.bodies[static_cast<std::size_t>(i)].fixed) continue;
            a0[static_cast<std::size_t>(i)] = accel_from_body_states(problem.bodies, states, i);
        }

        std::vector<State2D> predicted = states;
        for (int i = 0; i < static_cast<int>(states.size()); ++i) {
            if (problem.bodies[static_cast<std::size_t>(i)].fixed) continue;
            predicted[static_cast<std::size_t>(i)].r_m = states[static_cast<std::size_t>(i)].r_m + states[static_cast<std::size_t>(i)].v_m_s * ephem_dt + 0.5 * a0[static_cast<std::size_t>(i)] * ephem_dt * ephem_dt;
        }

        std::vector<Vec2> a1(states.size(), Vec2{0.0, 0.0});
        for (int i = 0; i < static_cast<int>(states.size()); ++i) {
            if (problem.bodies[static_cast<std::size_t>(i)].fixed) continue;
            a1[static_cast<std::size_t>(i)] = accel_from_body_states(problem.bodies, predicted, i);
        }

        for (int i = 0; i < static_cast<int>(states.size()); ++i) {
            if (!problem.bodies[static_cast<std::size_t>(i)].fixed) {
                predicted[static_cast<std::size_t>(i)].v_m_s = states[static_cast<std::size_t>(i)].v_m_s + 0.5 * (a0[static_cast<std::size_t>(i)] + a1[static_cast<std::size_t>(i)]) * ephem_dt;
            }
            states[static_cast<std::size_t>(i)] = predicted[static_cast<std::size_t>(i)];
            problem.bodies[static_cast<std::size_t>(i)].ephemeris_states.push_back(states[static_cast<std::size_t>(i)]);
        }
    }
}

State2D controlled_verlet_step(
    const std::vector<ReachBody2D>& bodies,
    const State2D& s,
    double t_s,
    double dt_s,
    Vec2 control_accel_m_s2
) {
    // Large search dt values are useful for UI speed, but they are dangerous
    // for gravity near Earth/Moon and for finite burns. Internally substep the
    // physics so dt is a display/search-cadence knob, not a "teleport through
    // gravity wells" knob.
    constexpr double MAX_INTERNAL_DT_S = 180.0;
    if (dt_s > MAX_INTERNAL_DT_S) {
        const int n = std::max(1, static_cast<int>(std::ceil(dt_s / MAX_INTERNAL_DT_S)));
        const double h = dt_s / static_cast<double>(n);
        State2D cur = s;
        double tt = t_s;
        for (int i = 0; i < n; ++i) {
            const Vec2 a0 = accel_from_bodies(bodies, cur.r_m, tt) + control_accel_m_s2;
            State2D out = cur;
            out.r_m = cur.r_m + cur.v_m_s * h + 0.5 * a0 * h * h;
            const Vec2 a1 = accel_from_bodies(bodies, out.r_m, tt + h) + control_accel_m_s2;
            out.v_m_s = cur.v_m_s + 0.5 * (a0 + a1) * h;
            cur = out;
            tt += h;
        }
        return cur;
    }

    const Vec2 a0 = accel_from_bodies(bodies, s.r_m, t_s) + control_accel_m_s2;
    State2D out = s;
    out.r_m = s.r_m + s.v_m_s * dt_s + 0.5 * a0 * dt_s * dt_s;
    const Vec2 a1 = accel_from_bodies(bodies, out.r_m, t_s + dt_s) + control_accel_m_s2;
    out.v_m_s = s.v_m_s + 0.5 * (a0 + a1) * dt_s;
    return out;
}

bool is_control_candidate(const SpaceObject& obj) {
    return obj.kind() == SpaceObjectKind::SpaceCraft || obj.kind() == SpaceObjectKind::TestParticle;
}

Vec2 prograde(const State2D& s) { return safe_unit(s.v_m_s); }
Vec2 retrograde(const State2D& s) { return -1.0 * safe_unit(s.v_m_s); }

bool hits_waypoint(const State2D& s, const ReachWaypoint2D& wp) {
    if (norm(s.r_m - wp.position_m) > wp.position_tolerance_m) return false;
    if (wp.require_velocity && norm(s.v_m_s - wp.velocity_m_s) > wp.velocity_tolerance_m_s) return false;
    return true;
}

bool target_hit(const ReachabilityProblem2D& problem, const State2D& s, const ReachTargetConstraint2D& target, double t_s) {
    const Vec2 desired_r = referenced_position(problem, target, t_s);
    const Vec2 desired_v = referenced_velocity(problem, target, t_s);
    if (norm(s.r_m - desired_r) > target.position_tolerance_m) return false;
    if (target.require_velocity && norm(s.v_m_s - desired_v) > target.velocity_tolerance_m_s) return false;
    return true;
}

bool has_event(const ReachPath2D& path, ReachEventKind kind, int body_index = -9999) {
    for (const auto& e : path.events) {
        if (e.kind != kind) continue;
        if (body_index != -9999 && e.body_index != body_index) continue;
        return true;
    }
    return false;
}

bool mandatory_waypoints_satisfied(const ReachPath2D& path, const ReachConstraints2D& constraints) {
    for (const auto& wp : constraints.waypoints) {
        if (!wp.required) continue;
        bool hit = false;
        for (const auto& e : path.events) {
            if (e.kind == ReachEventKind::WaypointHit && e.label == wp.name) {
                hit = true;
                break;
            }
        }
        if (!hit) return false;
    }
    return true;
}

double metric_value(const ReachPath2D& p, ReachRankMetric2D metric) {
    switch (metric) {
        case ReachRankMetric2D::MissDistance: return p.miss_distance_m;
        case ReachRankMetric2D::ArrivalRelativeSpeed: return p.final_relative_speed_m_s;
        case ReachRankMetric2D::DeltaVUsed: return p.delta_v_used_m_s;
        case ReachRankMetric2D::PropellantUsed: return p.propellant_used_kg;
        case ReachRankMetric2D::TimeOfFlight: return p.time_s;
        case ReachRankMetric2D::BurnCount: return static_cast<double>(p.maneuvers.size());
        case ReachRankMetric2D::FlybyCount: return static_cast<double>(event_count(p, ReachEventKind::Flyby));
        case ReachRankMetric2D::CloseApproachCount: return static_cast<double>(event_count(p, ReachEventKind::CloseApproach));
        case ReachRankMetric2D::TemporaryCaptureCount: return static_cast<double>(event_count(p, ReachEventKind::TemporaryCapture));
        case ReachRankMetric2D::GatewayRegionCount: return static_cast<double>(event_count(p, ReachEventKind::GatewayRegion));
    }
    return 0.0;
}

double metric_normalizer(const ReachConstraints2D& constraints, ReachRankMetric2D metric) {
    switch (metric) {
        case ReachRankMetric2D::MissDistance: return std::max(1.0, constraints.target.position_tolerance_m);
        case ReachRankMetric2D::ArrivalRelativeSpeed: return std::max(1.0, constraints.target.velocity_tolerance_m_s);
        case ReachRankMetric2D::DeltaVUsed: return std::max(1.0, constraints.max_delta_v_m_s);
        case ReachRankMetric2D::PropellantUsed: return 1.0;
        case ReachRankMetric2D::TimeOfFlight: return std::max(1.0, constraints.max_time_s);
        case ReachRankMetric2D::BurnCount: return 10.0;
        case ReachRankMetric2D::FlybyCount:
        case ReachRankMetric2D::CloseApproachCount:
        case ReachRankMetric2D::TemporaryCaptureCount:
        case ReachRankMetric2D::GatewayRegionCount: return 1.0;
    }
    return 1.0;
}

std::vector<ReachRankCriterion2D> default_rank_criteria() {
    return {
        {ReachRankMetric2D::MissDistance, true, 1.0},
        {ReachRankMetric2D::ArrivalRelativeSpeed, true, 1.0},
        {ReachRankMetric2D::DeltaVUsed, true, 1.0},
        {ReachRankMetric2D::TimeOfFlight, true, 1.0},
        {ReachRankMetric2D::BurnCount, true, 1.0}
    };
}

double score_path(const ReachPath2D& p, const ReachabilitySearchConfig2D& config) {
    const auto criteria = config.rank_criteria.empty() ? default_rank_criteria() : config.rank_criteria;
    double s = 0.0;
    double tier = 1.0e9;
    for (const auto& c : criteria) {
        double v = metric_value(p, c.metric) / metric_normalizer(config.constraints, c.metric);
        if (!c.ascending) v = -v;
        s += tier * c.weight * v;
        tier /= 1000.0;
    }
    return s;
}

bool compare_paths_by_rank(const ReachPath2D& a, const ReachPath2D& b, const ReachabilitySearchConfig2D& config) {
    const auto criteria = config.rank_criteria.empty() ? default_rank_criteria() : config.rank_criteria;
    for (const auto& c : criteria) {
        const double av = metric_value(a, c.metric);
        const double bv = metric_value(b, c.metric);
        const double scale = std::max(1.0, metric_normalizer(config.constraints, c.metric));
        if (std::abs(av - bv) <= 1e-9 * scale) continue;
        return c.ascending ? av < bv : av > bv;
    }
    return a.id < b.id;
}

void push_sample_if_needed(ReachPath2D& path, const State2D& s, double t_s, double record_interval_s) {
    if (path.samples.empty() || t_s - path.samples.back().time_s >= record_interval_s) {
        path.samples.push_back({t_s, s});
    }
}

Vec2 random_unit(std::mt19937& rng) {
    std::uniform_real_distribution<double> angle(0.0, 2.0 * M_PI);
    const double a = angle(rng);
    return {std::cos(a), std::sin(a)};
}

struct OrbitalEnergyOpportunity2D {
    double factor = 1.0;
    bool is_useful_window = false;
    bool near_apse = false;
    bool deep_well = false;
    bool high_speed = false;
    bool near_periapsis_like = false;
};

OrbitalEnergyOpportunity2D orbital_energy_opportunity(
    const ReachabilityProblem2D& problem,
    const State2D& s,
    double t_s
) {
    OrbitalEnergyOpportunity2D out;
    const int bi = strongest_reach_body_index_at_time(problem.bodies, s.r_m, t_s);
    if (bi < 0) return out;

    const ReachBody2D& body = problem.bodies[bi];
    const Vec2 rel_r = s.r_m - body_position_at(body, t_s);
    const Vec2 rel_v = s.v_m_s - body_velocity_at(body, t_s);
    const double r = std::max(1.0, norm(rel_r));
    const double speed = norm(rel_v);
    const double escape = body.mu_m3_s2 > 0.0 ? std::sqrt(2.0 * body.mu_m3_s2 / r) : 0.0;
    const double circular = body.mu_m3_s2 > 0.0 ? std::sqrt(body.mu_m3_s2 / r) : 0.0;
    const double radial_speed = dot(rel_r, rel_v) / r;

    // "Oberth/orbital-energy" here intentionally covers both kinds of useful
    // along-track energy burns:
    //   - periapsis/deep gravity-well burns, where a pro/retro Δv has large
    //     energy leverage;
    //   - apoapsis burns, where pro/retro changes periapsis/recircularizes or
    //     reshapes the ellipse.
    const double altitude = body.radius_m > 1.0 ? r - body.radius_m : r;
    const double close_scale = body.radius_m > 1.0 ? std::max(1.0, body.radius_m) : r;
    const double close_factor = body.radius_m > 1.0 ? std::clamp(1.0 - altitude / (2.5 * close_scale), 0.0, 1.0) : 0.0;
    const double speed_fraction = escape > 1.0 ? std::clamp(speed / escape, 0.0, 1.5) : 0.0;
    const bool near_apse = speed > 1.0 && std::abs(radial_speed) < 0.12 * std::max(1.0, speed);
    const bool high_speed = escape > 1.0 && speed_fraction > 0.45;
    const bool deep_well = close_factor > 0.20;

    // Periapsis-like: near an apse while relatively fast/deep in the well.
    const bool peri_like = near_apse && (deep_well || speed > 0.80 * circular);
    // Apoapsis-like: near an apse even when speed is lower; useful for changing
    // periapsis/recircularization, but less of a pure Oberth boost.
    const bool apo_like = near_apse && !peri_like;

    out.near_apse = near_apse;
    out.deep_well = deep_well;
    out.high_speed = high_speed;
    out.near_periapsis_like = peri_like;
    out.is_useful_window = peri_like || apo_like || (deep_well && high_speed);

    double factor = 1.0;
    if (deep_well) factor += 1.35 * close_factor;
    if (high_speed) factor += 1.15 * speed_fraction;
    if (peri_like) factor += 1.25;
    else if (apo_like) factor += 0.55;
    out.factor = std::clamp(factor, 1.0, 5.0);
    return out;
}

double oberth_context_factor(
    const ReachabilityProblem2D& problem,
    const State2D& s,
    double t_s
) {
    return orbital_energy_opportunity(problem, s, t_s).factor;
}

ReachOrbitalEnergyBurnMode2D effective_orbital_energy_mode(const ReachSprayPolicy2D& policy) {
    // New code should use orbital_energy_burn_mode. This fallback preserves old
    // behavior for configs built before the enum existed.
    if (!policy.oberth_biased_burns && policy.orbital_energy_burn_mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased) {
        return ReachOrbitalEnergyBurnMode2D::None;
    }
    return policy.orbital_energy_burn_mode;
}

bool allow_burn_now_by_orbital_energy_mode(
    const ReachabilityProblem2D& problem,
    const ReachSprayPolicy2D& policy,
    const State2D& s,
    double t_s
) {
    const auto mode = effective_orbital_energy_mode(policy);
    if (mode == ReachOrbitalEnergyBurnMode2D::None || mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased) return true;
    return orbital_energy_opportunity(problem, s, t_s).is_useful_window;
}


Vec2 raw_spray_direction(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    const State2D& s,
    double t_s,
    std::mt19937& rng
) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::normal_distribution<double> narrow_turn(0.0, 0.10);
    std::normal_distribution<double> medium_turn(0.0, 0.35);
    std::normal_distribution<double> wide_turn(0.0, 1.10);

    Vec2 reference_velocity = s.v_m_s;
    const int bi = strongest_reach_body_index_at_time(problem.bodies, s.r_m, t_s);
    if (bi >= 0) reference_velocity = s.v_m_s - body_velocity_at(problem.bodies[bi], t_s);

    if (norm(reference_velocity) <= 1e-9) return random_unit(rng);
    const Vec2 pro = safe_unit(reference_velocity);
    const Vec2 retro = -1.0 * pro;
    const Vec2 normal = perpendicular_ccw(pro);

    // Default: burn along orbital energy directions only. This avoids the old
    // radial spray and makes Hohmann-like/eccentric-orbit families show up.
    if (config.policy.prograde_retrograde_only) {
        const bool choose_pro = u(rng) < 0.68;
        return rotate(choose_pro ? pro : retro, narrow_turn(rng));
    }

    const auto mode = effective_orbital_energy_mode(config.policy);
    const bool energy_biased = mode != ReachOrbitalEnergyBurnMode2D::None;
    const double r = u(rng);
    if (energy_biased) {
        if (r < 0.64) return rotate(pro, medium_turn(rng));
        if (r < 0.90) return rotate(retro, medium_turn(rng));
        if (r < 0.97) return rotate((u(rng) < 0.5 ? normal : -1.0 * normal), medium_turn(rng));
        return rotate(pro, wide_turn(rng));
    }

    // Fully random exploration still leans along-track, but no route family is
    // guaranteed. The GUI label warns that disabling pro/retro-only may miss
    // otherwise-obvious prograde/retrograde families by random chance.
    if (r < 0.38) return rotate(pro, wide_turn(rng));
    if (r < 0.64) return rotate(retro, wide_turn(rng));
    if (r < 0.82) return rotate((u(rng) < 0.5 ? normal : -1.0 * normal), wide_turn(rng));
    return random_unit(rng);
}


Vec2 biased_burn_direction(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    const State2D& s,
    double t_s,
    std::mt19937& rng
) {
    return raw_spray_direction(problem, config, s, t_s, rng);
}

ReachPath2D make_path_from_state(std::uint64_t id, const State2D& s, double prop_kg) {
    ReachPath2D p;
    p.id = id;
    p.final_state = s;
    p.remaining_propellant_kg = prop_kg;
    p.samples.push_back({0.0, s});
    return p;
}

void update_miss_metrics(const ReachabilityProblem2D& problem, ReachPath2D& path, const ReachTargetConstraint2D& target) {
    const Vec2 desired_r = referenced_position(problem, target, path.time_s);
    const Vec2 desired_v = referenced_velocity(problem, target, path.time_s);
    path.miss_distance_m = norm(path.final_state.r_m - desired_r);
    path.final_relative_speed_m_s = norm(path.final_state.v_m_s - desired_v);
    if (path.miss_distance_m < path.closest_target_distance_m) {
        path.closest_target_distance_m = path.miss_distance_m;
        path.closest_target_relative_speed_m_s = path.final_relative_speed_m_s;
    }
    for (int i = 0; i < static_cast<int>(problem.bodies.size()); ++i) {
        const auto& b = problem.bodies[i];
        if (b.radius_m <= 0.0) continue;
        const double alt = norm(path.final_state.r_m - body_position_at(b, path.time_s)) - b.radius_m;
        if (alt < path.closest_body_altitude_m) {
            path.closest_body_altitude_m = alt;
            path.closest_body_index = i;
        }
    }
}

double propellant_for_dv(double wet_mass_kg, double isp_s, double dv_m_s) {
    if (wet_mass_kg <= 0.0 || isp_s <= 0.0 || dv_m_s <= 0.0) return 0.0;
    const double mf = wet_mass_kg / std::exp(dv_m_s / (isp_s * G0_M_S2));
    return std::max(0.0, wet_mass_kg - mf);
}

double clamp_dv_to_budget(const ReachabilityProblem2D& problem, const ReachPath2D& path, const ReachabilitySearchConfig2D& config, double requested_dv_m_s) {
    const double search_budget = std::max(0.0, config.constraints.max_delta_v_m_s * std::max(1.0, config.policy.search_delta_v_budget_multiplier));
    const double dv_left = std::max(0.0, search_budget - path.delta_v_used_m_s);
    double allowed = std::min(requested_dv_m_s, dv_left);
    if (problem.isp_s > 0.0 && problem.dry_mass_kg > 0.0 && path.remaining_propellant_kg > 0.0) {
        const double wet = problem.dry_mass_kg + path.remaining_propellant_kg;
        const double max_prop_dv = problem.isp_s * G0_M_S2 * std::log(wet / problem.dry_mass_kg);
        allowed = std::min(allowed, std::max(0.0, max_prop_dv));
    }
    return std::max(0.0, allowed);
}

void consume_delta_v(ReachPath2D& path, const ReachabilityProblem2D& problem, double achieved_dv_m_s) {
    if (achieved_dv_m_s <= 0.0) return;
    const double wet = std::max(1.0, problem.dry_mass_kg + path.remaining_propellant_kg);
    const double used = std::min(path.remaining_propellant_kg, propellant_for_dv(wet, problem.isp_s, achieved_dv_m_s));
    path.remaining_propellant_kg = std::max(0.0, path.remaining_propellant_kg - used);
    path.propellant_used_kg += used;
    path.delta_v_used_m_s += achieved_dv_m_s;
}

bool violates_altitude(const ReachabilityProblem2D& problem, const State2D& s, double t_s, double min_altitude_m, int& body_index, double& altitude_m) {
    for (int i = 0; i < static_cast<int>(problem.bodies.size()); ++i) {
        const auto& b = problem.bodies[i];
        if (b.radius_m <= 0.0) continue;
        altitude_m = norm(s.r_m - body_position_at(b, t_s)) - b.radius_m;
        if (altitude_m < min_altitude_m) {
            body_index = i;
            return true;
        }
    }
    return false;
}

void detect_events(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    ReachPath2D& path,
    const State2D& prev,
    const State2D& cur,
    double t_s
) {
    for (int i = 0; i < static_cast<int>(problem.bodies.size()); ++i) {
        const auto& b = problem.bodies[i];
        const Vec2 bp = body_position_at(b, t_s);
        const double d = norm(cur.r_m - bp);
        if (b.radius_m > 0.0 && d < b.radius_m + config.constraints.min_altitude_m) {
            if (!has_event(path, ReachEventKind::Impact, i)) {
                path.events.push_back({ReachEventKind::Impact, b.name, t_s, cur, i, d - b.radius_m});
            }
            path.impact_body_index = i;
            path.impact_altitude_m = d - b.radius_m;
        }

        const double close_radius = std::max(5.0 * b.radius_m, 0.02 * AU_M);
        if (b.radius_m > 0.0 && d < close_radius && !has_event(path, ReachEventKind::CloseApproach, i)) {
            const double prev_d = norm(prev.r_m - body_position_at(b, std::max(0.0, t_s - config.dt_s)));
            if (d < prev_d) path.events.push_back({ReachEventKind::CloseApproach, b.name, t_s, cur, i, d});
        }
    }

    if (config.constraints.required_flyby.enabled) {
        const int bi = config.constraints.required_flyby.body_index;
        if (bi >= 0 && bi < static_cast<int>(problem.bodies.size())) {
            const auto& b = problem.bodies[bi];
            const double d = norm(cur.r_m - body_position_at(b, t_s));
            const double alt = d - b.radius_m;
            if (d < config.constraints.required_flyby.max_radius_m && alt > config.constraints.required_flyby.min_altitude_m) {
                if (!has_event(path, ReachEventKind::Flyby, bi)) {
                    path.events.push_back({ReachEventKind::Flyby, b.name, t_s, cur, bi, alt});
                }
            }
        }
    }

    for (const auto& wp : config.constraints.waypoints) {
        if (hits_waypoint(cur, wp)) {
            bool already = false;
            for (const auto& e : path.events) if (e.kind == ReachEventKind::WaypointHit && e.label == wp.name) already = true;
            if (!already) path.events.push_back({ReachEventKind::WaypointHit, wp.name, t_s, cur, -1, norm(cur.r_m - wp.position_m)});
        }
    }

    if (target_hit(problem, cur, config.constraints.target, t_s)) {
        if (!has_event(path, ReachEventKind::TargetHit)) {
            path.events.push_back({ReachEventKind::TargetHit, "target", t_s, cur, -1, norm(cur.r_m - referenced_position(problem, config.constraints.target, t_s))});
        }
    }

    if (config.policy.cr3bp_gateway_bias && problem.bodies.size() >= 2) {
        const Vec2 a = body_position_at(problem.bodies[0], t_s);
        const Vec2 b = body_position_at(problem.bodies[1], t_s);
        const Vec2 l1ish = a + 0.85 * (b - a);
        if (norm(cur.r_m - l1ish) < 0.08 * norm(b - a) && !has_event(path, ReachEventKind::GatewayRegion)) {
            path.events.push_back({ReachEventKind::GatewayRegion, "L1/L2 gateway region", t_s, cur, 1, norm(cur.r_m - l1ish)});
        }
    }

    if (config.constraints.require_temporary_capture || config.policy.weak_capture_bias) {
        int bi = config.constraints.temporary_capture_body_index;
        if (bi < 0 && problem.bodies.size() > 1) bi = 1;
        if (bi >= 0 && bi < static_cast<int>(problem.bodies.size())) {
            const auto& cap_body = problem.bodies[bi];
            const Vec2 rel_r = cur.r_m - body_position_at(cap_body, t_s);
            const Vec2 rel_v = cur.v_m_s - body_velocity_at(cap_body, t_s);
            const double e = 0.5 * norm2(rel_v) - cap_body.mu_m3_s2 / std::max(1.0, norm(rel_r));
            const double d = norm(rel_r);
            if (e < 0.0 && d < std::max(15.0 * problem.bodies[bi].radius_m, 0.12 * AU_M) && !has_event(path, ReachEventKind::TemporaryCapture, bi)) {
                path.events.push_back({ReachEventKind::TemporaryCapture, problem.bodies[bi].name, t_s, cur, bi, e});
            }
        }
    }
}

bool should_keep_success(const ReachabilityProblem2D& problem, const ReachPath2D& path, const ReachabilitySearchConfig2D& config) {
    if (!target_hit(problem, path.final_state, config.constraints.target, path.time_s)) return false;
    if (!mandatory_waypoints_satisfied(path, config.constraints)) return false;
    if (config.constraints.required_flyby.enabled && !has_event(path, ReachEventKind::Flyby, config.constraints.required_flyby.body_index)) return false;
    if (config.constraints.require_temporary_capture && !has_event(path, ReachEventKind::TemporaryCapture, config.constraints.temporary_capture_body_index)) return false;
    if (path.remaining_propellant_kg < config.constraints.propellant_reserve_kg) return false;
    if (path.delta_v_used_m_s > config.constraints.max_delta_v_m_s + 1e-6) return false;
    if (has_event(path, ReachEventKind::Impact)) return false;

    // Raw spray mode has no hidden named-route filters. Target, waypoint, flyby,
    // capture, fuel, and time constraints are still honored when explicitly set.
    return true;
}

bool should_rank_post_target_success(const ReachPath2D& path, const ReachabilitySearchConfig2D& config) {
    if (path.target_hit_time_s < 0.0) return false;
    if (path.time_s - path.target_hit_time_s < std::max(0.0, config.constraints.post_target_analysis_time_s)) return false;
    if (!mandatory_waypoints_satisfied(path, config.constraints)) return false;
    if (config.constraints.required_flyby.enabled && !has_event(path, ReachEventKind::Flyby, config.constraints.required_flyby.body_index)) return false;
    if (config.constraints.require_temporary_capture && !has_event(path, ReachEventKind::TemporaryCapture, config.constraints.temporary_capture_body_index)) return false;
    if (path.remaining_propellant_kg < config.constraints.propellant_reserve_kg) return false;
    if (path.delta_v_used_m_s > config.constraints.max_delta_v_m_s + 1e-6) return false;
    if (has_event(path, ReachEventKind::Impact)) return false;
    return true;
}

void add_limited_state(std::vector<State2D>& out, const State2D& s, std::size_t limit) {
    if (out.size() < limit) out.push_back(s);
}

void add_limited_point(
    std::vector<LiveTracerPoint2D>& out,
    const ReachPath2D& path,
    const State2D& s,
    std::size_t limit,
    bool continuous_thrusting = false,
    bool impulse_fired = false
) {
    if (out.size() >= limit) return;
    out.push_back({path.id, s, path.time_s, path.delta_v_used_m_s, path.remaining_propellant_kg, continuous_thrusting, impulse_fired});
}

void add_limited_path_preview(std::vector<ReachPath2D>& out, const ReachPath2D& path, std::size_t limit) {
    if (out.size() >= limit) return;
    ReachPath2D preview = path;
    // Keep previews lightweight enough for GUI callbacks.
    if (preview.samples.size() > 240) {
        std::vector<ReachSample2D> slim;
        slim.reserve(241);
        const std::size_t stride = std::max<std::size_t>(1, preview.samples.size() / 240);
        for (std::size_t i = 0; i < preview.samples.size(); i += stride) slim.push_back(preview.samples[i]);
        if (slim.empty() || slim.back().time_s != preview.samples.back().time_s) slim.push_back(preview.samples.back());
        preview.samples = std::move(slim);
    }
    out.push_back(std::move(preview));
}

std::vector<PhaseGridDisplayPoint2D> make_phase_grid_display_points(
    const std::unordered_map<PhaseGridCellKey2D, PhaseGridCellStats2D, PhaseGridCellHasher2D>& cells,
    const ReachGridConfig2D& grid,
    std::size_t limit
) {
    std::vector<PhaseGridDisplayPoint2D> out;
    out.reserve(std::min<std::size_t>(limit, cells.size()));
    std::size_t stride = 1;
    if (limit > 0 && cells.size() > limit) stride = std::max<std::size_t>(1, cells.size() / limit);
    std::size_t i = 0;
    for (const auto& kv : cells) {
        if (limit == 0 || out.size() >= limit) break;
        if ((i++ % stride) != 0) continue;
        const auto& k = kv.first;
        const auto& c = kv.second;
        PhaseGridDisplayPoint2D pt;
        pt.state_center.r_m = {(static_cast<double>(k.ix) + 0.5) * grid.cell_x_m, (static_cast<double>(k.iy) + 0.5) * grid.cell_y_m};
        pt.state_center.v_m_s = {(static_cast<double>(k.ivx) + 0.5) * grid.cell_vx_m_s, (static_cast<double>(k.ivy) + 0.5) * grid.cell_vy_m_s};
        pt.time_s = (static_cast<double>(k.it) + 0.5) * grid.cell_time_s;
        pt.remaining_delta_v_m_s = (static_cast<double>(k.ifuel) + 0.5) * grid.cell_fuel_m_s;
        pt.count = c.count;
        pt.pruned_count = c.pruned_count;
        pt.offspring_spawned = c.offspring_spawned;
        pt.best_score = c.best_score;
        out.push_back(pt);
    }
    return out;
}

State2D make_initial_tracer_state(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    std::size_t tracer_index,
    std::mt19937& rng,
    std::uniform_real_distribution<double>& anomaly_dist,
    std::normal_distribution<double>& pos_noise,
    std::normal_distribution<double>& vel_noise
) {
    (void)anomaly_dist;
    (void)pos_noise;
    (void)vel_noise;

    State2D s = problem.initial_state;
    const int central = problem.central_body_hint_index >= 0
        ? problem.central_body_hint_index
        : strongest_reach_body_index_at_time(problem.bodies, problem.initial_state.r_m, 0.0);

    Vec2 origin_r{0.0, 0.0};
    Vec2 origin_v{0.0, 0.0};
    if (central >= 0 && central < static_cast<int>(problem.bodies.size())) {
        origin_r = body_position_at(problem.bodies[static_cast<std::size_t>(central)], 0.0);
        origin_v = body_velocity_at(problem.bodies[static_cast<std::size_t>(central)], 0.0);
    }

    Vec2 rel_r0 = problem.initial_state.r_m - origin_r;
    Vec2 rel_v0 = problem.initial_state.v_m_s - origin_v;
    if (norm(rel_r0) <= 1.0) rel_r0 = {1.0, 0.0};
    Vec2 radial = safe_unit(rel_r0);
    Vec2 tangent = norm(rel_v0) > 1e-9 ? safe_unit(rel_v0) : perpendicular_ccw(radial);
    if (dot(tangent, perpendicular_ccw(radial)) < 0.0) tangent = -1.0 * tangent;

    if (config.policy.initial_set_mode == ReachInitialSetMode2D::OrbitEverywhere
        || config.policy.initial_set_mode == ReachInitialSetMode2D::OrbitEverywhereWithVelocitySpread
        || config.policy.sample_along_source_orbit) {
        constexpr double GOLDEN = 2.39996322972865332;
        const double theta = GOLDEN * static_cast<double>(tracer_index);
        rel_r0 = rotate(rel_r0, theta);
        rel_v0 = rotate(rel_v0, theta);
        radial = safe_unit(rel_r0);
        tangent = norm(rel_v0) > 1e-9 ? safe_unit(rel_v0) : perpendicular_ccw(radial);
        if (dot(tangent, perpendicular_ccw(radial)) < 0.0) tangent = -1.0 * tangent;
        s.r_m = origin_r + rel_r0;
        s.v_m_s = origin_v + rel_v0;
    }

    constexpr double GOLDEN = 2.39996322972865332;
    const double a = GOLDEN * static_cast<double>(tracer_index);
    const double radius_frac = std::sqrt((static_cast<double>((tracer_index % 97) + 1)) / 97.0);
    const Vec2 disk{std::cos(a) * radius_frac, std::sin(a) * radius_frac};
    const double pos_scale = std::max(0.0, config.policy.initial_position_noise_m);
    const double vel_scale = std::max(0.0, config.policy.initial_velocity_noise_m_s);

    std::normal_distribution<double> radial_pos(0.0, pos_scale * 0.25);
    std::normal_distribution<double> tangential_pos(0.0, pos_scale * 0.25);
    s.r_m += pos_scale * (disk.x * radial + 0.25 * disk.y * tangent)
           + radial_pos(rng) * radial + tangential_pos(rng) * tangent;

    const bool velocity_spread = config.policy.apply_initial_velocity_perturbations
        || config.policy.initial_set_mode == ReachInitialSetMode2D::OrbitEverywhereWithVelocitySpread;
    if (velocity_spread && vel_scale > 0.0) {
        std::normal_distribution<double> radial_vel(0.0, vel_scale * 0.25);
        std::normal_distribution<double> tangential_vel(0.0, vel_scale * 0.25);
        s.v_m_s += vel_scale * (0.35 * disk.x * tangent + disk.y * radial)
               + tangential_vel(rng) * tangent + radial_vel(rng) * radial;
    }
    return s;
}

struct RuntimeTracer2D {
    ReachPath2D path;
    Vec2 thrust_dir{1.0, 0.0};
    double hold_remaining_s = 0.0;
    bool thrusting = false;

    // High-impulse finite-burn arc state. This replaces instantaneous kicks:
    // a tracer starts a random high-thrust burn, thrusts for a random duration,
    // and consumes delta-v over time.
    Vec2 high_impulse_dir{1.0, 0.0};
    double high_impulse_remaining_s = 0.0;
    double high_impulse_accel_m_s2 = 0.0;

    // Target hit continuation state. A route is ranked only after it survives a
    // short post-arrival window, so obvious crash paths do not masquerade as
    // successful lunar-arrival paths.
    bool target_reached = false;
    bool success_ranked = false;
    double target_reached_time_s = -1.0;

    std::vector<ReachRouteSeedManeuver2D> seed_maneuvers;
    std::size_t next_seed_maneuver = 0;
};

struct BoundaryFrontierKey2D {
    int angle_bin = 0;
    int velocity_angle_bin = 0;
    bool operator==(const BoundaryFrontierKey2D& o) const {
        return angle_bin == o.angle_bin && velocity_angle_bin == o.velocity_angle_bin;
    }
};

struct BoundaryFrontierHasher2D {
    std::size_t operator()(const BoundaryFrontierKey2D& k) const {
        std::size_t h = 1469598103934665603ull;
        auto mix = [&](int v) {
            std::uint64_t x = static_cast<std::uint64_t>(v) + 0x9e3779b97f4a7c15ull;
            h ^= x; h *= 1099511628211ull;
        };
        mix(k.angle_bin); mix(k.velocity_angle_bin);
        return h;
    }
};

struct BoundaryFrontierStats2D {
    double best_progress_m = -std::numeric_limits<double>::infinity();
    std::uint64_t best_path_id = 0;
    int kept_count = 0;
    int pruned_count = 0;
};

bool mode_has_impulses(ReachControlMode2D mode) {
    return mode == ReachControlMode2D::ImpulsiveSpray || mode == ReachControlMode2D::MixedImpulseAndContinuous;
}

bool mode_has_continuous(ReachControlMode2D mode) {
    return mode == ReachControlMode2D::ContinuousThrust || mode == ReachControlMode2D::MixedImpulseAndContinuous;
}

double remaining_delta_v_for_path(const ReachabilitySearchConfig2D& config, const ReachPath2D& path) {
    return std::max(0.0, config.constraints.max_delta_v_m_s - path.delta_v_used_m_s);
}

ReachPruningMode2D effective_pruning_mode(const ReachabilitySearchConfig2D& config) {
    if (config.grid.pruning_mode != ReachPruningMode2D::PriorityAwareAuto) return config.grid.pruning_mode;
    const auto criteria = config.rank_criteria.empty() ? default_rank_criteria() : config.rank_criteria;
    if (!criteria.empty() && criteria.front().metric == ReachRankMetric2D::TimeOfFlight && criteria.front().ascending) {
        if (mode_has_continuous(config.policy.control_mode)) return ReachPruningMode2D::ContinuousBoundary;
        return ReachPruningMode2D::ResourceDominance;
    }
    if (!criteria.empty() && (criteria.front().metric == ReachRankMetric2D::DeltaVUsed || criteria.front().metric == ReachRankMetric2D::PropellantUsed)) {
        return ReachPruningMode2D::ResourceDominance;
    }
    return ReachPruningMode2D::RawDensity;
}

double effective_max_impulse_m_s(const ReachSprayPolicy2D& policy) {
    double m = std::max(0.0, policy.max_impulse_m_s);
    for (const auto& e : policy.engine_profiles) {
        if (e.enabled) m = std::max(m, e.max_impulse_packet_m_s);
    }
    return m;
}

double effective_continuous_accel_m_s2(const ReachSprayPolicy2D& policy) {
    double a = std::max(0.0, policy.continuous_thrust_accel_m_s2);
    for (const auto& e : policy.engine_profiles) {
        if (e.enabled) a += std::max(0.0, e.continuous_accel_m_s2) * std::clamp(e.duty_cycle, 0.0, 1.0);
    }
    return a;
}

double sample_thrust_hold_s(const ReachSprayPolicy2D& policy, std::mt19937& rng) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    switch (policy.thrust_arc_mode) {
        case ReachThrustArcMode2D::RandomFiniteArcs:
            return std::max(1.0, policy.thrust_direction_hold_s * (0.35 + 1.4 * u(rng)));
        case ReachThrustArcMode2D::LongFiniteArcs: {
            const double lo = std::max(1.0, policy.long_arc_min_s);
            const double hi = std::max(lo, policy.long_arc_max_s);
            return lo + (hi - lo) * u(rng);
        }
        case ReachThrustArcMode2D::FullContinuous:
            return std::max(1.0, policy.full_continuous_retarget_s);
        case ReachThrustArcMode2D::PulseTrain:
            return std::max(1.0, policy.thrust_direction_hold_s * (0.05 + 0.20 * u(rng)));
    }
    return std::max(1.0, policy.thrust_direction_hold_s);
}

bool choose_thrusting(const ReachSprayPolicy2D& policy, double thrust_prob, std::mt19937& rng) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    switch (policy.thrust_arc_mode) {
        case ReachThrustArcMode2D::FullContinuous:
            return true;
        case ReachThrustArcMode2D::LongFiniteArcs:
            return u(rng) < std::min(0.995, std::max(thrust_prob, 0.88));
        case ReachThrustArcMode2D::PulseTrain:
            return u(rng) < std::min(0.95, thrust_prob) && u(rng) > std::min(0.85, policy.thrust_coast_probability + 0.25);
        case ReachThrustArcMode2D::RandomFiniteArcs:
            return (u(rng) < thrust_prob) && (u(rng) > policy.thrust_coast_probability);
    }
    return false;
}

ReachPhaseGridFrame2D active_phase_frame(const ReachGridConfig2D& grid, double t_s) {
    for (const auto& leg : grid.leg_phase_frames) {
        if (t_s >= leg.start_time_s && t_s < leg.end_time_s) return leg.frame;
    }
    return grid.phase_frame;
}

State2D transform_for_phase_grid(
    const ReachabilityProblem2D& problem,
    const State2D& state,
    double t_s,
    const ReachPhaseGridFrame2D& frame
) {
    if (frame.mode == ReachPhaseGridFrameMode2D::Inertial) return state;

    if (frame.primary_body_index < 0 || frame.primary_body_index >= static_cast<int>(problem.bodies.size())) return state;
    const auto& primary = problem.bodies[frame.primary_body_index];
    State2D out = state;
    const Vec2 pr = body_position_at(primary, t_s);
    const Vec2 pv = body_velocity_at(primary, t_s);
    out.r_m = state.r_m - pr;
    out.v_m_s = state.v_m_s - pv;

    if (frame.mode == ReachPhaseGridFrameMode2D::BodyPairRotating
        && frame.secondary_body_index >= 0
        && frame.secondary_body_index < static_cast<int>(problem.bodies.size())
        && frame.secondary_body_index != frame.primary_body_index) {
        const auto& secondary = problem.bodies[frame.secondary_body_index];
        const Vec2 br = body_position_at(secondary, t_s) - pr;
        const Vec2 bv = body_velocity_at(secondary, t_s) - pv;
        const double br2 = std::max(1.0, norm2(br));
        const double omega = cross_z(br, bv) / br2;
        const Vec2 ex = safe_unit(br);
        const Vec2 ey = perpendicular_ccw(ex);
        const Vec2 rel_v_rot = out.v_m_s - omega * perpendicular_ccw(out.r_m);
        out.r_m = {dot(out.r_m, ex), dot(out.r_m, ey)};
        out.v_m_s = {dot(rel_v_rot, ex), dot(rel_v_rot, ey)};
    }
    return out;
}

PhaseGridCellKey2D make_phase_grid_key_in_config_frame(
    const ReachabilityProblem2D& problem,
    const State2D& state,
    double time_s,
    double remaining_delta_v_m_s,
    const ReachGridConfig2D& grid
) {
    const State2D framed = transform_for_phase_grid(problem, state, time_s, active_phase_frame(grid, time_s));
    return make_phase_grid_key(framed, time_s, remaining_delta_v_m_s, grid);
}

double pruning_score_for_mode(const ReachPath2D& path, const ReachabilitySearchConfig2D& config, ReachPruningMode2D mode) {
    switch (mode) {
        case ReachPruningMode2D::RawDensity:
            // Raw density mode intentionally has no target bias. The cell
            // occupancy limit itself is the pruning rule.
            return 0.0;
        case ReachPruningMode2D::ResourceDominance: {
            const double rem = remaining_delta_v_for_path(config, path) / std::max(1.0, config.constraints.max_delta_v_m_s);
            const double t = path.time_s / std::max(1.0, config.constraints.max_time_s);
            const double burns = static_cast<double>(path.maneuvers.size()) / 10.0;
            // Lower is better: keep more remaining Δv, then lower time, then fewer burns.
            return -1000.0 * rem + t + 1.0e-3 * burns;
        }
        case ReachPruningMode2D::ContinuousBoundary:
            // The true keep/prune decision for boundary mode is handled by
            // the boundary frontier map. This score is only for display stats.
            return -norm(path.final_state.r_m);
        case ReachPruningMode2D::PriorityAwareAuto:
            return pruning_score_for_mode(path, config, effective_pruning_mode(config));
        case ReachPruningMode2D::MissionScore:
            return score_path(path, config);
    }
    return 0.0;
}

int wrapped_bin(double angle_rad, int bins) {
    bins = std::max(1, bins);
    double a = std::fmod(angle_rad + M_PI, 2.0 * M_PI);
    if (a < 0.0) a += 2.0 * M_PI;
    int b = static_cast<int>(std::floor(a / (2.0 * M_PI) * bins));
    if (b >= bins) b = bins - 1;
    return b;
}

BoundaryFrontierKey2D make_boundary_key(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    const State2D& s
) {
    const Vec2 rel = s.r_m - problem.initial_state.r_m;
    const Vec2 vrel = s.v_m_s - problem.initial_state.v_m_s;
    return {
        wrapped_bin(std::atan2(rel.y, rel.x), config.grid.boundary.angular_bins),
        wrapped_bin(std::atan2(vrel.y, vrel.x), config.grid.boundary.velocity_angle_bins)
    };
}

double boundary_progress_m(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    const State2D& s,
    double t_s
) {
    const Vec2 rel = s.r_m - problem.initial_state.r_m;
    if (config.grid.boundary.use_target_axis_projection) {
        const Vec2 target = referenced_position(problem, config.constraints.target, t_s);
        const Vec2 axis = safe_unit(target - problem.initial_state.r_m);
        return dot(rel, axis);
    }
    return norm(rel);
}

} // namespace

std::size_t PhaseGridCellHasher2D::operator()(const PhaseGridCellKey2D& k) const {
    std::size_t h = 1469598103934665603ull;
    auto mix = [&](long long v) {
        std::uint64_t x = static_cast<std::uint64_t>(v) + 0x9e3779b97f4a7c15ull;
        h ^= x;
        h *= 1099511628211ull;
    };
    mix(k.ix); mix(k.iy); mix(k.ivx); mix(k.ivy); mix(k.it); mix(k.ifuel);
    return h;
}

ReachabilityProblem2D make_reachability_problem_from_universe(const Universe& universe, int spacecraft_index) {
    ReachabilityProblem2D p;
    if (spacecraft_index < 0 || spacecraft_index >= static_cast<int>(universe.objects().size())) {
        throw std::runtime_error("Invalid spacecraft index for reachability problem");
    }

    std::vector<int> universe_to_reach(universe.objects().size(), -1);
    for (int i = 0; i < static_cast<int>(universe.objects().size()); ++i) {
        const auto& obj = *universe.objects()[i];
        if (obj.gravitationalParameter() <= 0.0 && !obj.isGravityEnabled()) continue;
        ReachBody2D b;
        b.name = obj.name();
        b.mu_m3_s2 = obj.gravitationalParameter();
        b.radius_m = obj.radiusM();
        b.state = {obj.position(), obj.velocity(), obj.massKg()};
        b.fixed = !obj.isDynamic();
        b.gravity_enabled = obj.isGravityEnabled();
        universe_to_reach[static_cast<std::size_t>(i)] = static_cast<int>(p.bodies.size());
        p.bodies.push_back(b);
    }

    const SpaceObject& sc = *universe.objects()[spacecraft_index];
    p.initial_state = {sc.position(), sc.velocity(), sc.massKg()};
    p.spacecraft_source_index = spacecraft_index;
    const int universe_central = universe.strongestGravitySourceIndexFor(spacecraft_index);
    if (universe_central >= 0 && universe_central < static_cast<int>(universe_to_reach.size())) {
        p.central_body_hint_index = universe_to_reach[static_cast<std::size_t>(universe_central)];
    }

    // Generic spacecraft assumption for tracer clones. The search budget comes
    // from config.constraints.max_delta_v_m_s; these mass/Isp values are used to
    // convert that budget into propellant accounting.
    p.dry_mass_kg = std::max(1.0, 0.70 * sc.massKg());
    p.propellant_mass_kg = std::max(1.0, 0.30 * sc.massKg());
    p.isp_s = 348.0; // upper-stage-like chemical Isp, configurable later
    p.max_thrust_N = std::max(0.0, sc.massKg() * std::max(0.0, sc.continuousBurnAccelerationMps2()));
    return p;
}

void precompute_reach_body_ephemerides(ReachabilityProblem2D& problem, double max_time_s, double dt_s) {
    precompute_body_ephemerides(problem, max_time_s, dt_s);
}

Vec2 reach_body_position_at(const ReachBody2D& body, double t_s) {
    return body_position_at(body, t_s);
}

Vec2 reach_body_velocity_at(const ReachBody2D& body, double t_s) {
    return body_velocity_at(body, t_s);
}

PhaseGridCellKey2D make_phase_grid_key(const State2D& state, double time_s, double remaining_delta_v_m_s, const ReachGridConfig2D& grid) {
    auto bin = [](double v, double w) -> long long {
        if (w <= 0.0) return 0;
        return static_cast<long long>(std::floor(v / w));
    };
    return {
        bin(state.r_m.x, grid.cell_x_m),
        bin(state.r_m.y, grid.cell_y_m),
        bin(state.v_m_s.x, grid.cell_vx_m_s),
        bin(state.v_m_s.y, grid.cell_vy_m_s),
        grid.include_time_in_density_key ? bin(time_s, grid.cell_time_s) : 0,
        grid.include_remaining_dv_in_density_key ? bin(remaining_delta_v_m_s, grid.cell_fuel_m_s) : 0
    };
}


TrajectoryActionKind2D infer_action_kind(const ReachManeuver2D& m) {
    if (m.reason.find("continuous") != std::string::npos || m.reason.find("finite") != std::string::npos) {
        return TrajectoryActionKind2D::FiniteBurn;
    }
    if (m.reason.find("capture") != std::string::npos) return TrajectoryActionKind2D::Capture;
    if (m.reason.find("correction") != std::string::npos || m.reason.find("replay") != std::string::npos) {
        return TrajectoryActionKind2D::Correction;
    }
    return TrajectoryActionKind2D::ImpulsiveBurn;
}

bool dominates_solution(const TrajectorySolution2D& a, const TrajectorySolution2D& b) {
    const bool no_worse = a.delta_v_used_m_s <= b.delta_v_used_m_s + 1e-9
        && a.time_of_flight_s <= b.time_of_flight_s + 1e-9
        && a.arrival_position_error_m <= b.arrival_position_error_m + 1e-6
        && a.arrival_relative_speed_m_s <= b.arrival_relative_speed_m_s + 1e-6;
    const bool strictly_better = a.delta_v_used_m_s < b.delta_v_used_m_s - 1e-9
        || a.time_of_flight_s < b.time_of_flight_s - 1e-9
        || a.arrival_position_error_m < b.arrival_position_error_m - 1e-6
        || a.arrival_relative_speed_m_s < b.arrival_relative_speed_m_s - 1e-6;
    return no_worse && strictly_better;
}

TrajectorySearchSummary2D build_search_summary(
    const ReachabilitySearchResult2D& legacy,
    const ReachabilityProblem2D& problem
) {
    TrajectorySearchSummary2D out;
    out.candidates_propagated = legacy.final_live_frame.total_spawned;
    out.candidates_pruned = legacy.pruned_paths.size();
    out.feasible_candidates = legacy.ranked_paths.size();
    out.solutions.reserve(legacy.ranked_paths.size());

    for (const auto& path : legacy.ranked_paths) {
        TrajectorySolution2D sol;
        sol.id = path.id;
        sol.final_state = path.final_state;
        sol.time_of_flight_s = path.time_s;
        sol.delta_v_used_m_s = path.delta_v_used_m_s;
        sol.propellant_used_kg = path.propellant_used_kg;
        sol.arrival_position_error_m = path.miss_distance_m;
        sol.arrival_relative_speed_m_s = path.final_relative_speed_m_s;
        sol.feasible = path.success;
        sol.family_hint = path.classification;
        sol.provenance.generators = {"adaptive tracer exploration", "sparse phase-space grid"};
        sol.provenance.active_biases = {
            reach_orbital_energy_burn_mode_name(legacy.config.policy.orbital_energy_burn_mode),
            reach_search_focus_name(legacy.config.search_focus)
        };
        sol.provenance.fidelity = "exploration";
        sol.provenance.optimistic_assumptions_used = legacy.config.policy.search_delta_v_budget_multiplier > 1.0;

        sol.trajectory.reserve(path.samples.size());
        for (const auto& sample : path.samples) {
            sol.trajectory.push_back({sample.time_s, sample.state, 0.0});
        }
        if (sol.trajectory.empty()) sol.trajectory.push_back({path.time_s, path.final_state, 0.0});

        sol.actions.reserve(path.maneuvers.size());
        for (const auto& m : path.maneuvers) {
            TrajectoryAction2D a;
            a.kind = infer_action_kind(m);
            a.start_time_s = m.time_s;
            a.delta_v_m_s = m.delta_v_m_s;
            a.delta_v_magnitude_m_s = m.magnitude_m_s;
            a.label = m.reason;
            sol.actions.push_back(a);
        }

        const auto& c = legacy.config.constraints;
        sol.constraints.push_back({"maximum time", sol.time_of_flight_s, c.max_time_s,
            (c.max_time_s - sol.time_of_flight_s) / std::max(1.0, c.max_time_s), sol.time_of_flight_s <= c.max_time_s, true});
        sol.constraints.push_back({"maximum delta-v", sol.delta_v_used_m_s, c.max_delta_v_m_s,
            (c.max_delta_v_m_s - sol.delta_v_used_m_s) / std::max(1.0, c.max_delta_v_m_s), sol.delta_v_used_m_s <= c.max_delta_v_m_s, true});
        sol.constraints.push_back({"arrival position", sol.arrival_position_error_m, c.target.position_tolerance_m,
            (c.target.position_tolerance_m - sol.arrival_position_error_m) / std::max(1.0, c.target.position_tolerance_m),
            sol.arrival_position_error_m <= c.target.position_tolerance_m, true});
        if (c.target.require_velocity) {
            sol.constraints.push_back({"arrival relative speed", sol.arrival_relative_speed_m_s, c.target.velocity_tolerance_m_s,
                (c.target.velocity_tolerance_m_s - sol.arrival_relative_speed_m_s) / std::max(1.0, c.target.velocity_tolerance_m_s),
                sol.arrival_relative_speed_m_s <= c.target.velocity_tolerance_m_s, true});
        }

        sol.objectives = {
            {"delta-v", sol.delta_v_used_m_s, true},
            {"time of flight", sol.time_of_flight_s, true},
            {"arrival position error", sol.arrival_position_error_m, true},
            {"arrival relative speed", sol.arrival_relative_speed_m_s, true}
        };
        out.solutions.push_back(std::move(sol));
    }

    for (std::size_t i = 0; i < out.solutions.size(); ++i) {
        bool dominated = false;
        for (std::size_t j = 0; j < out.solutions.size() && !dominated; ++j) {
            if (i != j && dominates_solution(out.solutions[j], out.solutions[i])) dominated = true;
        }
        out.solutions[i].pareto_nondominated = !dominated;
    }

    std::unordered_map<std::string, std::size_t> family_by_name;
    for (std::size_t i = 0; i < out.solutions.size(); ++i) {
        const std::string name = out.solutions[i].family_hint.empty() ? "unclassified" : out.solutions[i].family_hint;
        auto it = family_by_name.find(name);
        if (it == family_by_name.end()) {
            TrajectoryFamily2D family;
            family.id = static_cast<std::uint64_t>(out.families.size() + 1);
            family.name = name;
            family.description = "Search-discovered family grouped by encounter and maneuver behavior.";
            family.representative_solution_index = i;
            family.solution_indices.push_back(i);
            family.distinguishing_features = {name};
            family_by_name[name] = out.families.size();
            out.families.push_back(std::move(family));
        } else {
            auto& family = out.families[it->second];
            family.solution_indices.push_back(i);
            const auto& current = out.solutions[family.representative_solution_index];
            const auto& candidate = out.solutions[i];
            if (candidate.pareto_nondominated && !current.pareto_nondominated) family.representative_solution_index = i;
            else if (candidate.delta_v_used_m_s < current.delta_v_used_m_s) family.representative_solution_index = i;
        }
    }

    if (out.solutions.empty()) out.warnings.push_back("No feasible trajectory witness was found; this is not proof of unreachability.");
    if (problem.bodies.empty()) out.warnings.push_back("Search problem had no gravitating bodies.");
    return out;
}

ReachabilitySearchResult2D run_reachability_search(const ReachabilityProblem2D& input_problem, const ReachabilitySearchConfig2D& config, ReachLiveCallback2D live_callback) {
    ReachabilitySearchResult2D result;
    result.config = config;

    ReachabilityProblem2D problem = input_problem;
    precompute_body_ephemerides(problem, config.constraints.max_time_s, config.dt_s);

    std::mt19937 rng(config.policy.seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const bool refine = config.refinement.enabled || config.search_focus == ReachSearchFocus2D::ExploreNearbySelectedRoute;
    std::normal_distribution<double> pos_noise(0.0, refine ? std::max(1.0, config.refinement.initial_position_sigma_m)
                                                            : std::max(0.0, config.policy.initial_position_noise_m));
    std::normal_distribution<double> vel_noise(0.0, refine ? std::max(0.01, config.refinement.initial_velocity_sigma_m_s)
                                                            : std::max(0.0, config.policy.initial_velocity_noise_m_s));
    std::uniform_real_distribution<double> anomaly_dist(0.0, 2.0 * M_PI);
    std::normal_distribution<double> burn_time_noise(0.0, std::max(0.0, config.refinement.maneuver_time_sigma_s));
    std::normal_distribution<double> burn_mag_noise(1.0, std::max(0.0, config.refinement.maneuver_magnitude_sigma_fraction));
    std::normal_distribution<double> burn_dir_noise(0.0, std::max(0.0, config.refinement.maneuver_direction_sigma_rad));
    std::uniform_real_distribution<double> impulse_dist(0.10, 1.0);

    std::vector<RuntimeTracer2D> live;
    live.reserve(config.initial_tracers * 2);
    std::uint64_t next_id = 1;

    for (std::size_t i = 0; i < config.initial_tracers; ++i) {
        State2D s = refine
            ? config.refinement.seed_initial_state
            : make_initial_tracer_state(problem, config, i, rng, anomaly_dist, pos_noise, vel_noise);

        if (refine) {
            s.r_m += {pos_noise(rng), pos_noise(rng)};
            s.v_m_s += {vel_noise(rng), vel_noise(rng)};
        }
        RuntimeTracer2D tr;
        tr.path = make_path_from_state(next_id++, s, problem.propellant_mass_kg);
        tr.thrust_dir = biased_burn_direction(problem, config, s, 0.0, rng);
        tr.hold_remaining_s = sample_thrust_hold_s(config.policy, rng);
        tr.thrusting = choose_thrusting(config.policy, config.policy.thrust_probability_per_step, rng);
        if (refine) {
            for (const auto& m : config.refinement.maneuvers) {
                ReachRouteSeedManeuver2D sm = m;
                sm.time_s = std::max(0.0, m.time_s + burn_time_noise(rng));
                const double scale = std::max(0.02, burn_mag_noise(rng));
                sm.delta_v_m_s = scale * rotate(m.delta_v_m_s, burn_dir_noise(rng));
                sm.magnitude_m_s = norm(sm.delta_v_m_s);
                tr.seed_maneuvers.push_back(sm);
            }
            std::sort(tr.seed_maneuvers.begin(), tr.seed_maneuvers.end(), [](const auto& a, const auto& b){ return a.time_s < b.time_s; });
        }
        live.push_back(tr);
    }

    const int max_steps = static_cast<int>(std::ceil(config.constraints.max_time_s / std::max(1.0, config.dt_s)));
    LiveTracerFrame2D last_frame;
    last_frame.total_spawned = live.size();
    std::unordered_map<BoundaryFrontierKey2D, BoundaryFrontierStats2D, BoundaryFrontierHasher2D> boundary_frontier;

    for (int step = 0; step < max_steps && !live.empty(); ++step) {
        if (config.should_cancel && config.should_cancel()) break;
        const double t = step * config.dt_s;
        const double step_dt_s = std::min(config.dt_s, std::max(0.0, config.constraints.max_time_s - t));
        if (step_dt_s <= 0.0) break;
        std::vector<RuntimeTracer2D> next;
        next.reserve(std::min<std::size_t>(config.grid.max_live_tracers, live.size() * 2));
        LiveTracerFrame2D frame;
        frame.time_s = t;
        frame.total_spawned = last_frame.total_spawned;

        for (auto tracer : live) {
            if (config.should_cancel && config.should_cancel()) break;
            ReachPath2D& path = tracer.path;
            State2D prev = path.final_state;
            State2D cur = prev;
            bool pruned = false;
            bool continuous_active_this_step = false;
            bool impulse_fired_this_step = false;
            Vec2 control_accel{0.0, 0.0};

            double remaining_dv = std::max(0.0, config.constraints.max_delta_v_m_s - path.delta_v_used_m_s);

            // Nearby-route exploration: replay a perturbed version of the selected
            // route's burn schedule, while still allowing a small amount of new local
            // exploration. This answers "how flexible is this path plan?"
            while (refine && tracer.next_seed_maneuver < tracer.seed_maneuvers.size()
                   && tracer.seed_maneuvers[tracer.next_seed_maneuver].time_s <= t
                   && remaining_dv > 1.0) {
                const auto& sm = tracer.seed_maneuvers[tracer.next_seed_maneuver++];
                const double requested = sm.magnitude_m_s;
                const double dv_mag = clamp_dv_to_budget(problem, path, config, requested);
                if (dv_mag > 1e-9) {
                    const Vec2 dir = safe_unit(sm.delta_v_m_s);
                    const Vec2 dv = dv_mag * dir;
                    cur.v_m_s += dv;
                    consume_delta_v(path, problem, dv_mag);
                    if (path.maneuvers.size() < 160) path.maneuvers.push_back({t, dv, dv_mag, "nearby route replay"});
                    if (path.events.size() < 256) path.events.push_back({ReachEventKind::Burn, "nearby route replay", t, cur, -1, dv_mag});
                }
                remaining_dv = std::max(0.0, config.constraints.max_delta_v_m_s - path.delta_v_used_m_s);
            }

            // Random high-impulse finite burns. These used to be instantaneous
            // velocity jumps; now they are modeled as short high-thrust arcs so
            // the trajectory bends during the burn and remains physically easier
            // to inspect. Timing can be random, orbital-energy biased, or
            // orbital-energy-only depending on the GUI setting.
            if (mode_has_impulses(config.policy.control_mode) && remaining_dv > 1.0 && config.policy.random_burns) {
                if (tracer.high_impulse_remaining_s <= 0.0) {
                    double prob = config.policy.burn_probability_per_step;
                    const auto energy = orbital_energy_opportunity(problem, cur, t);
                    const auto energy_mode = effective_orbital_energy_mode(config.policy);
                    if (energy_mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased) prob *= energy.factor;
                    if (energy_mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyOnly && !energy.is_useful_window) prob = 0.0;
                    if (refine) prob *= std::clamp(config.refinement.extra_random_burn_probability_scale, 0.0, 1.0);
                    if (u(rng) < std::min(0.85, prob)) {
                        std::uniform_real_distribution<double> dur_dist(
                            std::max(1.0, config.policy.high_impulse_min_burn_s),
                            std::max(std::max(1.0, config.policy.high_impulse_min_burn_s), config.policy.high_impulse_max_burn_s));
                        const double accel = std::max(0.0, config.policy.high_impulse_accel_m_s2);
                        const double raw_duration = dur_dist(rng);
                        const double factor = energy_mode == ReachOrbitalEnergyBurnMode2D::None ? 1.0 : energy.factor;
                        const double requested_total = std::min(effective_max_impulse_m_s(config.policy) * impulse_dist(rng) * factor,
                                                                accel * raw_duration);
                        const double allowed_total = clamp_dv_to_budget(problem, path, config, requested_total);
                        if (allowed_total > 1e-9 && accel > 1e-12) {
                            tracer.high_impulse_dir = biased_burn_direction(problem, config, cur, t, rng);
                            tracer.high_impulse_accel_m_s2 = accel;
                            tracer.high_impulse_remaining_s = std::max(1.0, allowed_total / accel);
                        }
                    }
                }

                if (tracer.high_impulse_remaining_s > 0.0 && remaining_dv > 1.0) {
                    const double active_dt = std::min(step_dt_s, tracer.high_impulse_remaining_s);
                    const double requested_dv = tracer.high_impulse_accel_m_s2 * active_dt;
                    const double achieved_dv = clamp_dv_to_budget(problem, path, config, requested_dv);
                    if (achieved_dv > 1e-9 && step_dt_s > 0.0) {
                        control_accel += (achieved_dv / step_dt_s) * safe_unit(tracer.high_impulse_dir);
                        consume_delta_v(path, problem, achieved_dv);
                        tracer.high_impulse_remaining_s = std::max(0.0, tracer.high_impulse_remaining_s - active_dt);
                        ++frame.impulse_burns_this_frame;
                        impulse_fired_this_step = true;
                        if (path.maneuvers.size() < 160 && (path.maneuvers.empty() || t - path.maneuvers.back().time_s >= 60.0)) {
                            const Vec2 dv = achieved_dv * safe_unit(tracer.high_impulse_dir);
                            path.maneuvers.push_back({t, dv, achieved_dv, "high-impulse finite burn"});
                            if (path.events.size() < 256) path.events.push_back({ReachEventKind::Burn, "high-impulse finite burn", t, cur, -1, achieved_dv});
                        }
                    } else {
                        tracer.high_impulse_remaining_s = 0.0;
                    }
                }
            }

            // Continuous-thrust spray. This is the important fix: tracers now act like
            // fuel-limited spacecraft, not passive particles with occasional tiny kicks.
            remaining_dv = std::max(0.0, config.constraints.max_delta_v_m_s - path.delta_v_used_m_s);
            if (mode_has_continuous(config.policy.control_mode) && remaining_dv > 0.25) {
                tracer.hold_remaining_s -= step_dt_s;
                if (tracer.hold_remaining_s <= 0.0) {
                    tracer.thrust_dir = raw_spray_direction(problem, config, cur, t, rng);
                    tracer.hold_remaining_s = sample_thrust_hold_s(config.policy, rng);
                    double thrust_prob = config.policy.thrust_probability_per_step;
                    const auto energy = orbital_energy_opportunity(problem, cur, t);
                    const auto energy_mode = effective_orbital_energy_mode(config.policy);
                    if (energy_mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased) thrust_prob = std::min(0.96, thrust_prob * (0.65 + 0.25 * energy.factor));
                    if (energy_mode == ReachOrbitalEnergyBurnMode2D::OrbitalEnergyOnly && !energy.is_useful_window && config.policy.thrust_arc_mode != ReachThrustArcMode2D::FullContinuous) thrust_prob = 0.0;
                    tracer.thrusting = choose_thrusting(config.policy, thrust_prob, rng);
                }

                if (tracer.thrusting) {
                    double accel = effective_continuous_accel_m_s2(config.policy);
                    if (problem.max_thrust_N > 0.0) {
                        const double wet = std::max(1.0, problem.dry_mass_kg + path.remaining_propellant_kg);
                        accel = std::min(accel, problem.max_thrust_N / wet);
                    }
                    const double requested_dv = accel * step_dt_s;
                    const double achieved_dv = clamp_dv_to_budget(problem, path, config, requested_dv);
                    if (achieved_dv > 1e-9 && step_dt_s > 0.0) {
                        control_accel += (achieved_dv / step_dt_s) * safe_unit(tracer.thrust_dir);
                        consume_delta_v(path, problem, achieved_dv);
                        ++frame.continuous_burns_this_frame;
                        continuous_active_this_step = true;
                        if (path.maneuvers.size() < 96 && (path.maneuvers.empty() || t - path.maneuvers.back().time_s >= config.policy.thrust_direction_hold_s * 0.8)) {
                            path.maneuvers.push_back({t, achieved_dv * safe_unit(tracer.thrust_dir), achieved_dv, "continuous thrust spray"});
                        }
                    }
                }
            }

            if (path.remaining_propellant_kg <= config.constraints.propellant_reserve_kg && path.delta_v_used_m_s >= config.constraints.max_delta_v_m_s - 1e-6) {
                if (!has_event(path, ReachEventKind::FuelDepleted)) path.events.push_back({ReachEventKind::FuelDepleted, "fuel/dv depleted", t, cur, -1, path.remaining_propellant_kg});
            }

            cur = controlled_verlet_step(problem.bodies, cur, t, step_dt_s, control_accel);
            path.time_s = t + step_dt_s;
            path.final_state = cur;

            detect_events(problem, config, path, prev, cur, path.time_s);
            push_sample_if_needed(path, cur, path.time_s, config.record_interval_s);
            update_miss_metrics(problem, path, config.constraints.target);

            int bad_body = -1;
            double bad_alt = 0.0;
            if (violates_altitude(problem, cur, path.time_s, config.constraints.min_altitude_m, bad_body, bad_alt)) {
                if (path.events.size() < 256) path.events.push_back({ReachEventKind::ConstraintViolation, "minimum altitude", path.time_s, cur, bad_body, bad_alt});
                pruned = true;
            }
            const double search_dv_budget = config.constraints.max_delta_v_m_s * std::max(1.0, config.policy.search_delta_v_budget_multiplier);
            if (path.delta_v_used_m_s > search_dv_budget + 1e-6) pruned = true;

            if (!pruned && !tracer.target_reached && target_hit(problem, cur, config.constraints.target, path.time_s)) {
                tracer.target_reached = true;
                tracer.target_reached_time_s = path.time_s;
                path.target_hit_time_s = path.time_s;
                if (!has_event(path, ReachEventKind::TargetHit)) {
                    path.events.push_back({ReachEventKind::TargetHit, "target window entered", path.time_s, cur, -1, path.miss_distance_m});
                }
            }

            if (!pruned && tracer.target_reached && !tracer.success_ranked && should_rank_post_target_success(path, config)) {
                path.success = true;
                path.classification = classify_reach_path(path);
                path.score = score_path(path, config);
                result.ranked_paths.push_back(path);
                tracer.success_ranked = true;
                ++frame.successes_this_frame;
                add_limited_state(frame.success_states, cur, config.max_success_states_per_frame);
                add_limited_point(frame.success_points, path, cur, config.max_success_states_per_frame, continuous_active_this_step, impulse_fired_this_step);
                continue;
            }

            remaining_dv = std::max(0.0, config.constraints.max_delta_v_m_s - path.delta_v_used_m_s);
            const auto key = make_phase_grid_key_in_config_frame(problem, cur, path.time_s, remaining_dv, config.grid);
            auto& cell = result.occupied_cells[key];
            const bool underpopulated_cell = cell.count <= config.policy.underpopulated_cell_spawn_threshold;
            const ReachPruningMode2D prune_mode = effective_pruning_mode(config);

            if (prune_mode == ReachPruningMode2D::ContinuousBoundary) {
                // Brain-Truffle continuous-firing boundary approximation: keep
                // the expanding frontier of the reachable blob in coarse
                // phase/heading sectors; prune interior samples. This is only
                // intended for continuous or mixed continuous-thrust searches.
                const auto bk = make_boundary_key(problem, config, cur);
                auto& front = boundary_frontier[bk];
                const double progress = boundary_progress_m(problem, config, cur, path.time_s);
                const double thickness = std::max(0.0, config.grid.boundary.boundary_thickness_m);
                const bool advances_frontier = progress > front.best_progress_m + 1e-9;
                const bool near_frontier = progress >= front.best_progress_m - thickness;
                const bool above_min_progress = progress >= config.grid.boundary.min_progress_m;

                if (!above_min_progress || (!advances_frontier && !near_frontier)) {
                    pruned = true;
                    cell.pruned_count += 1;
                    front.pruned_count += 1;
                    ++frame.boundary_pruned_this_frame;
                } else {
                    cell.count += 1;
                    ++front.kept_count;
                    ++frame.boundary_kept_this_frame;
                    const double display_score = -progress;
                    if (advances_frontier || display_score < cell.best_score) {
                        front.best_progress_m = std::max(front.best_progress_m, progress);
                        front.best_path_id = path.id;
                        cell.best_score = display_score;
                        cell.best_path_id = path.id;
                    }
                }
            } else {
                const double cell_score = pruning_score_for_mode(path, config, prune_mode);
                if (cell.count >= config.grid.max_tracers_per_cell) {
                    if (prune_mode == ReachPruningMode2D::RawDensity) {
                        pruned = true;
                        cell.pruned_count += 1;
                    } else if (cell_score >= cell.best_score) {
                        pruned = true;
                        cell.pruned_count += 1;
                    } else {
                        cell.count += 1;
                        cell.best_score = cell_score;
                        cell.best_path_id = path.id;
                    }
                } else {
                    cell.count += 1;
                    if (cell_score < cell.best_score) {
                        cell.best_score = cell_score;
                        cell.best_path_id = path.id;
                    }
                }
            }

            if (pruned) {
                ++frame.pruned_this_frame;
                path.pruned = true;
                add_limited_state(frame.pruned_states, cur, config.max_pruned_states_per_frame);
                add_limited_point(frame.pruned_points, path, cur, config.max_pruned_states_per_frame, continuous_active_this_step, impulse_fired_this_step);
                if (config.keep_failed_paths && result.pruned_paths.size() < config.max_failed_paths_kept) result.pruned_paths.push_back(path);
                continue;
            }

            add_limited_state(frame.live_states, cur, config.max_live_states_per_frame);
            add_limited_point(frame.live_points, path, cur, config.max_live_states_per_frame, continuous_active_this_step, impulse_fired_this_step);
            add_limited_path_preview(frame.live_path_previews, path, config.max_live_path_previews_per_frame);
            next.push_back(tracer);

            // Statistical resampling: clone a promising tracer with a fresh future
            // control decision. This is the practical replacement for dense 4D
            // probability transport: tracers explore, sparse phase cells regulate
            // density, and under-filled/gappy cells spawn descendants.
            const bool gap_fill_spawn = config.policy.spawn_offspring_to_fill_phase_gaps && underpopulated_cell;
            const bool random_spawn = u(rng) < config.policy.offspring_probability;
            if (config.policy.offspring_count > 0 && next.size() < config.grid.max_live_tracers && (gap_fill_spawn || random_spawn)) {
                auto cell_it = result.occupied_cells.find(key);
                for (int c = 0; c < config.policy.offspring_count && next.size() < config.grid.max_live_tracers; ++c) {
                    RuntimeTracer2D child = tracer;
                    child.path.id = next_id++;
                    std::normal_distribution<double> turn_noise(0.0, std::max(0.0, config.policy.offspring_direction_sigma_rad));
                    child.thrust_dir = rotate(raw_spray_direction(problem, config, child.path.final_state, t, rng), turn_noise(rng));
                    child.hold_remaining_s = 0.0;
                    child.thrusting = true;
                    next.push_back(child);
                    ++frame.total_spawned;
                    ++frame.offspring_spawned_this_frame;
                    if (cell_it != result.occupied_cells.end()) cell_it->second.offspring_spawned += 1;
                }
            }
        }

        if (config.should_cancel && config.should_cancel()) {
            live = std::move(next);
            last_frame = frame;
            break;
        }

        if (next.size() > config.grid.max_live_tracers) {
            std::nth_element(next.begin(), next.begin() + static_cast<long>(config.grid.max_live_tracers), next.end(), [&](const RuntimeTracer2D& a, const RuntimeTracer2D& b){
                return compare_paths_by_rank(a.path, b.path, config);
            });
            next.resize(config.grid.max_live_tracers);
        }

        live = std::move(next);
        frame.active_tracers = live.size();
        frame.occupied_cells = result.occupied_cells.size();
        frame.phase_grid_points = make_phase_grid_display_points(result.occupied_cells, config.grid, config.max_phase_grid_points_per_frame);
        last_frame = frame;
        const int stride = std::max(1, config.live_callback_stride_steps);
        if (live_callback && (step % stride == 0 || step == max_steps - 1)) live_callback(frame);
    }

    // If a ray reached the target near the end of the search but did not get a
    // full post-arrival window before max_time_s, still keep it if it never hit
    // a body. The route table will show the shorter post-arrival duration.
    for (auto& tr : live) {
        if (tr.target_reached && !tr.success_ranked && !has_event(tr.path, ReachEventKind::Impact)) {
            tr.path.success = true;
            tr.path.classification = classify_reach_path(tr.path);
            tr.path.score = score_path(tr.path, config);
            result.ranked_paths.push_back(tr.path);
            tr.success_ranked = true;
        }
    }

    for (auto& p : result.ranked_paths) {
        update_miss_metrics(problem, p, config.constraints.target);
        p.score = score_path(p, config);
        p.classification = classify_reach_path(p);
    }
    std::sort(result.ranked_paths.begin(), result.ranked_paths.end(), [&](const ReachPath2D& a, const ReachPath2D& b){ return compare_paths_by_rank(a, b, config); });
    if (result.ranked_paths.size() > config.max_ranked_paths) result.ranked_paths.resize(config.max_ranked_paths);
    result.final_live_frame = last_frame;
    result.search_summary = build_search_summary(result, problem);
    return result;
}

std::string reach_control_mode_name(ReachControlMode2D mode) {
    switch (mode) {
        case ReachControlMode2D::CoastOnly: return "coast-only";
        case ReachControlMode2D::ImpulsiveSpray: return "random high-thrust finite burns";
        case ReachControlMode2D::ContinuousThrust: return "full continuous thrust";
        case ReachControlMode2D::MixedImpulseAndContinuous: return "mixed high-thrust + continuous (hidden)";
    }
    return "unknown";
}

std::string reach_thrust_arc_mode_name(ReachThrustArcMode2D mode) {
    switch (mode) {
        case ReachThrustArcMode2D::RandomFiniteArcs: return "random finite arcs";
        case ReachThrustArcMode2D::LongFiniteArcs: return "long finite arcs";
        case ReachThrustArcMode2D::FullContinuous: return "full continuous";
        case ReachThrustArcMode2D::PulseTrain: return "pulse train";
    }
    return "unknown";
}

std::string reach_orbital_energy_burn_mode_name(ReachOrbitalEnergyBurnMode2D mode) {
    switch (mode) {
        case ReachOrbitalEnergyBurnMode2D::None: return "random timing / no orbital-energy gate";
        case ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased: return "orbital-energy biased timing";
        case ReachOrbitalEnergyBurnMode2D::OrbitalEnergyOnly: return "orbital-energy windows only";
    }
    return "unknown";
}

std::string reach_pruning_mode_name(ReachPruningMode2D mode) {
    switch (mode) {
        case ReachPruningMode2D::RawDensity: return "raw 4D density";
        case ReachPruningMode2D::ResourceDominance: return "resource dominance";
        case ReachPruningMode2D::ContinuousBoundary: return "continuous boundary tracing";
        case ReachPruningMode2D::PriorityAwareAuto: return "priority-aware auto";
        case ReachPruningMode2D::MissionScore: return "mission-score pruning";
    }
    return "unknown";
}

std::string reach_phase_grid_frame_mode_name(ReachPhaseGridFrameMode2D mode) {
    switch (mode) {
        case ReachPhaseGridFrameMode2D::Inertial: return "inertial";
        case ReachPhaseGridFrameMode2D::BodyRelativeInertial: return "body-relative inertial";
        case ReachPhaseGridFrameMode2D::BodyPairRotating: return "body-pair rotating";
    }
    return "unknown";
}

std::string reach_initial_set_mode_name(ReachInitialSetMode2D mode) {
    switch (mode) {
        case ReachInitialSetMode2D::CurrentStateCloud: return "current-state cloud";
        case ReachInitialSetMode2D::OrbitEverywhere: return "orbit everywhere";
        case ReachInitialSetMode2D::OrbitEverywhereWithVelocitySpread: return "orbit everywhere + velocity spread";
        case ReachInitialSetMode2D::DeltaVRingsFromCurrentState: return "delta-v rings from current state";
    }
    return "unknown";
}

std::string reach_search_focus_name(ReachSearchFocus2D mode) {
    switch (mode) {
        case ReachSearchFocus2D::BroadDiscovery: return "broad discovery";
        case ReachSearchFocus2D::RequireFlybyOnly: return "flyby-required only";
        case ReachSearchFocus2D::BallisticCaptureOnly: return "ballistic/weak-capture only";
        case ReachSearchFocus2D::GatewayManifoldOnly: return "gateway/manifold-seeded only";
        case ReachSearchFocus2D::LambertSeeded: return "Lambert-like seeded";
        case ReachSearchFocus2D::ExploreNearbySelectedRoute: return "explore nearby selected route";
    }
    return "unknown";
}

std::string reach_rank_metric_name(ReachRankMetric2D metric) {
    switch (metric) {
        case ReachRankMetric2D::MissDistance: return "miss distance";
        case ReachRankMetric2D::ArrivalRelativeSpeed: return "arrival relative speed";
        case ReachRankMetric2D::DeltaVUsed: return "delta-v used";
        case ReachRankMetric2D::PropellantUsed: return "propellant used";
        case ReachRankMetric2D::TimeOfFlight: return "time of flight";
        case ReachRankMetric2D::BurnCount: return "burn count";
        case ReachRankMetric2D::FlybyCount: return "flyby count";
        case ReachRankMetric2D::CloseApproachCount: return "close approach count";
        case ReachRankMetric2D::TemporaryCaptureCount: return "temporary capture count";
        case ReachRankMetric2D::GatewayRegionCount: return "gateway region count";
    }
    return "unknown";
}

ReachRouteRefinement2D make_refinement_from_path(const ReachPath2D& path, double position_sigma_m, double velocity_sigma_m_s) {
    ReachRouteRefinement2D r;
    r.enabled = true;
    r.initial_position_sigma_m = position_sigma_m;
    r.initial_velocity_sigma_m_s = velocity_sigma_m_s;
    r.seed_initial_state = path.samples.empty() ? path.final_state : path.samples.front().state;
    r.maneuvers.reserve(path.maneuvers.size());
    for (const auto& m : path.maneuvers) {
        r.maneuvers.push_back({m.time_s, m.delta_v_m_s, m.magnitude_m_s});
    }
    return r;
}

std::string reach_event_kind_name(ReachEventKind kind) {
    switch (kind) {
        case ReachEventKind::Burn: return "Burn";
        case ReachEventKind::WaypointHit: return "WaypointHit";
        case ReachEventKind::TargetHit: return "TargetHit";
        case ReachEventKind::CloseApproach: return "CloseApproach";
        case ReachEventKind::Flyby: return "Flyby";
        case ReachEventKind::GatewayRegion: return "GatewayRegion";
        case ReachEventKind::TemporaryCapture: return "TemporaryCapture";
        case ReachEventKind::Impact: return "Impact";
        case ReachEventKind::FuelDepleted: return "FuelDepleted";
        case ReachEventKind::ConstraintViolation: return "ConstraintViolation";
    }
    return "Unknown";
}

std::string classify_reach_path(const ReachPath2D& path) {
    if (has_event(path, ReachEventKind::Impact)) return "impact / rejected";
    if (has_event(path, ReachEventKind::TemporaryCapture)) return "ballistic/weak-capture-like candidate";
    if (has_event(path, ReachEventKind::GatewayRegion)) return "gateway/manifold-like candidate";
    if (has_event(path, ReachEventKind::Flyby)) return "flyby-assisted candidate";
    if (path.maneuvers.size() >= 3 && path.time_s > 7.0 * 86400.0) return "bi-elliptic / high-apogee multi-burn candidate";
    if (path.maneuvers.size() == 2 && path.time_s > 4.0 * 86400.0) return "Hohmann / two-burn transfer candidate";
    if (path.maneuvers.size() <= 2) return "direct transfer candidate";
    return "multi-burn reachability candidate";
}

double total_specific_potential(const State2D& state, double time_s, const ReachabilityProblem2D& problem) {
    return gravitational_potential_specific(problem.bodies, state.r_m, time_s);
}

double local_specific_orbital_energy_at_time(const State2D& state, double time_s, const ReachabilityProblem2D& problem, int reference_body_index) {
    if (reference_body_index >= 0 && reference_body_index < static_cast<int>(problem.bodies.size())) {
        const auto& b = problem.bodies[reference_body_index];
        const Vec2 rel_r = state.r_m - body_position_at(b, time_s);
        const Vec2 rel_v = state.v_m_s - body_velocity_at(b, time_s);
        return 0.5 * norm2(rel_v) - b.mu_m3_s2 / std::max(1.0, norm(rel_r));
    }
    return 0.5 * norm2(state.v_m_s) + total_specific_potential(state, time_s, problem);
}

ReachDiagnosticPoint2D compute_reach_diagnostic_point(const State2D& state, double time_s, const ReachabilityProblem2D& problem, int reference_body_index) {
    ReachDiagnosticPoint2D d;
    d.time_s = time_s;
    Vec2 rel_r = state.r_m;
    Vec2 rel_v = state.v_m_s;
    if (reference_body_index >= 0 && reference_body_index < static_cast<int>(problem.bodies.size())) {
        const auto& b = problem.bodies[reference_body_index];
        rel_r = state.r_m - body_position_at(b, time_s);
        rel_v = state.v_m_s - body_velocity_at(b, time_s);
    }
    const Vec2 radial = safe_unit(rel_r);
    d.radius_m = norm(rel_r);
    d.speed_m_s = norm(rel_v);
    d.radial_velocity_m_s = dot(rel_v, radial);
    d.potential_J_kg = (reference_body_index >= 0 && reference_body_index < static_cast<int>(problem.bodies.size()))
        ? -problem.bodies[reference_body_index].mu_m3_s2 / std::max(1.0, d.radius_m)
        : total_specific_potential(state, time_s, problem);
    d.specific_energy_J_kg = local_specific_orbital_energy_at_time(state, time_s, problem, reference_body_index);
    d.x_m = rel_r.x; d.y_m = rel_r.y; d.vx_m_s = rel_v.x; d.vy_m_s = rel_v.y;
    return d;
}

std::vector<ReachDiagnosticPoint2D> compute_reach_diagnostics(const ReachPath2D& path, const ReachabilityProblem2D& problem, int reference_body_index) {
    std::vector<ReachDiagnosticPoint2D> out;
    out.reserve(path.samples.size());
    for (const auto& s : path.samples) out.push_back(compute_reach_diagnostic_point(s.state, s.time_s, problem, reference_body_index));
    if (out.empty()) out.push_back(compute_reach_diagnostic_point(path.final_state, path.time_s, problem, reference_body_index));
    return out;
}

double local_two_body_energy(const State2D& spacecraft, const ReachBody2D& body) {
    const Vec2 r = spacecraft.r_m - body.state.r_m;
    const Vec2 v = spacecraft.v_m_s - body.state.v_m_s;
    return 0.5 * norm2(v) - body.mu_m3_s2 / std::max(1.0, norm(r));
}

int strongest_reach_body_index(const std::vector<ReachBody2D>& bodies, const Vec2& position_m) {
    return strongest_reach_body_index_at_time(bodies, position_m, 0.0);
}

} // namespace astrodyn
