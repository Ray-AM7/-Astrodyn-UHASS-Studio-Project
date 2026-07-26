#include "meridian/reachability/reachability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <stdexcept>

namespace meridian { namespace {

constexpr double EPS = 1e-9;
constexpr double PI = 3.141592653589793238462643383279502884;

Vec2 safe_unit(Vec2 v) {
    const double n = norm(v);
    return n < EPS ? Vec2{1.0, 0.0} : v / n;
}
Vec2 rotate(Vec2 v, double a) {
    return {std::cos(a) * v.x - std::sin(a) * v.y,
            std::sin(a) * v.x + std::cos(a) * v.y};
}
Vec2 acceleration(const std::vector<ReachBody2D>& bodies, Vec2 r) {
    Vec2 a{0.0, 0.0};
    for (const auto& b : bodies) {
        if (!b.gravity_enabled || b.mu_m3_s2 <= 0.0) continue;
        const Vec2 d = b.state.r_m - r;
        const double q = norm2(d) + 1.0;
        a += (b.mu_m3_s2 / (q * std::sqrt(q))) * d;
    }
    return a;
}
std::vector<Vec2> body_accelerations(const std::vector<ReachBody2D>& bodies,
                                      const std::vector<Vec2>& positions) {
    const int n = static_cast<int>(bodies.size());
    std::vector<Vec2> out(n, {0.0, 0.0});
    for (int i = 0; i < n; ++i) {
        if (bodies[i].fixed || !bodies[i].affected_by_gravity) continue;
        for (int j = 0; j < n; ++j) {
            if (i == j || !bodies[j].gravity_enabled || bodies[j].mu_m3_s2 <= 0.0) continue;
            const Vec2 d = positions[j] - positions[i];
            const double q = norm2(d) + 1.0;
            out[i] += (bodies[j].mu_m3_s2 / (q * std::sqrt(q))) * d;
        }
    }
    return out;
}

void step_bodies(std::vector<ReachBody2D>& bodies, double dt, PropagationMethod method) {
    const int n = static_cast<int>(bodies.size());
    std::vector<Vec2> r0(n), v0(n);
    for (int i = 0; i < n; ++i) { r0[i]=bodies[i].state.r_m; v0[i]=bodies[i].state.v_m_s; }
    if (method == PropagationMethod::SymplecticEuler) {
        const auto a=body_accelerations(bodies,r0);
        for(int i=0;i<n;++i){if(bodies[i].fixed)continue;v0[i]+=a[i]*dt;r0[i]+=v0[i]*dt;bodies[i].state.r_m=r0[i];bodies[i].state.v_m_s=v0[i];}
        return;
    }
    if (method == PropagationMethod::VelocityVerlet) {
        const auto a0=body_accelerations(bodies,r0);std::vector<Vec2> r1=r0;
        for(int i=0;i<n;++i)if(!bodies[i].fixed)r1[i]=r0[i]+v0[i]*dt+0.5*a0[i]*dt*dt;
        const auto a1=body_accelerations(bodies,r1);
        for(int i=0;i<n;++i){if(bodies[i].fixed)continue;bodies[i].state.r_m=r1[i];bodies[i].state.v_m_s=v0[i]+0.5*(a0[i]+a1[i])*dt;}
        return;
    }
    auto deriv=[&](const std::vector<Vec2>&r,const std::vector<Vec2>&v){std::vector<Vec2>dr(n),dv=body_accelerations(bodies,r);for(int i=0;i<n;++i){if(bodies[i].fixed){dr[i]={0,0};dv[i]={0,0};}else dr[i]=v[i];}return std::pair<std::vector<Vec2>,std::vector<Vec2>>(dr,dv);};
    const auto [k1r,k1v]=deriv(r0,v0);std::vector<Vec2>r2(n),v2(n),r3(n),v3(n),r4(n),v4(n);
    for(int i=0;i<n;++i){r2[i]=r0[i]+0.5*dt*k1r[i];v2[i]=v0[i]+0.5*dt*k1v[i];}
    const auto [k2r,k2v]=deriv(r2,v2);for(int i=0;i<n;++i){r3[i]=r0[i]+0.5*dt*k2r[i];v3[i]=v0[i]+0.5*dt*k2v[i];}
    const auto [k3r,k3v]=deriv(r3,v3);for(int i=0;i<n;++i){r4[i]=r0[i]+dt*k3r[i];v4[i]=v0[i]+dt*k3v[i];}
    const auto [k4r,k4v]=deriv(r4,v4);for(int i=0;i<n;++i){if(bodies[i].fixed)continue;bodies[i].state.r_m=r0[i]+(dt/6.0)*(k1r[i]+2.0*k2r[i]+2.0*k3r[i]+k4r[i]);bodies[i].state.v_m_s=v0[i]+(dt/6.0)*(k1v[i]+2.0*k2v[i]+2.0*k3v[i]+k4v[i]);}
}

std::vector<ReachBody2D> interpolate_bodies(const std::vector<ReachBody2D>&a,const std::vector<ReachBody2D>&b,double u){auto out=a;for(std::size_t i=0;i<out.size()&&i<b.size();++i){out[i].state.r_m=a[i].state.r_m+u*(b[i].state.r_m-a[i].state.r_m);out[i].state.v_m_s=a[i].state.v_m_s+u*(b[i].state.v_m_s-a[i].state.v_m_s);}return out;}

State2D step_state_moving(const std::vector<ReachBody2D>&b0,const std::vector<ReachBody2D>&b1,const State2D&s,double dt,Vec2 control,PropagationMethod method){
    State2D out=s;
    if(method==PropagationMethod::SymplecticEuler){out.v_m_s+=(acceleration(b0,s.r_m)+control)*dt;out.r_m+=out.v_m_s*dt;return out;}
    if(method==PropagationMethod::VelocityVerlet){const Vec2 a0=acceleration(b0,s.r_m)+control;out.r_m=s.r_m+s.v_m_s*dt+0.5*a0*dt*dt;const Vec2 a1=acceleration(b1,out.r_m)+control;out.v_m_s=s.v_m_s+0.5*(a0+a1)*dt;return out;}
    const auto bh=interpolate_bodies(b0,b1,0.5);const Vec2 k1r=s.v_m_s,k1v=acceleration(b0,s.r_m)+control;const Vec2 k2r=s.v_m_s+0.5*dt*k1v,k2v=acceleration(bh,s.r_m+0.5*dt*k1r)+control;const Vec2 k3r=s.v_m_s+0.5*dt*k2v,k3v=acceleration(bh,s.r_m+0.5*dt*k2r)+control;const Vec2 k4r=s.v_m_s+dt*k3v,k4v=acceleration(b1,s.r_m+dt*k3r)+control;out.r_m=s.r_m+(dt/6.0)*(k1r+2.0*k2r+2.0*k3r+k4r);out.v_m_s=s.v_m_s+(dt/6.0)*(k1v+2.0*k2v+2.0*k3v+k4v);return out;
}
double gravity_strength(const ReachBody2D& body, Vec2 r) {
    if (!body.gravity_enabled || body.mu_m3_s2 <= 0.0) return 0.0;
    return body.mu_m3_s2 / std::max(1.0, norm2(r - body.state.r_m));
}

struct GravityInfluenceInfo {
    int strongest = -1;
    int second = -1;
    double strongest_g = 0.0;
    double second_g = 0.0;
    std::vector<double> strengths;
};

GravityInfluenceInfo gravity_influences(const std::vector<ReachBody2D>& bodies, Vec2 r) {
    GravityInfluenceInfo info;
    info.strengths.resize(bodies.size(), 0.0);
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        const double g = gravity_strength(bodies[i], r);
        info.strengths[i] = g;
        if (g > info.strongest_g) {
            info.second = info.strongest;
            info.second_g = info.strongest_g;
            info.strongest = i;
            info.strongest_g = g;
        } else if (g > info.second_g) {
            info.second = i;
            info.second_g = g;
        }
    }
    return info;
}

int strongest_body(const std::vector<ReachBody2D>& bodies, Vec2 r) {
    return gravity_influences(bodies, r).strongest;
}

bool gravity_is_significant(const GravityInfluenceInfo& info, int body_index, double ratio) {
    return body_index >= 0 && body_index < static_cast<int>(info.strengths.size()) &&
           info.strongest_g > 0.0 && info.strengths[body_index] >= std::clamp(ratio, 0.0, 1.0) * info.strongest_g;
}

int active_gravity_body(const ReachabilitySearchConfig2D& c,
                        const std::vector<ReachBody2D>& bodies,
                        Vec2 r,
                        int current,
                        int preferred = -1) {
    const auto info = gravity_influences(bodies, r);
    if (info.strongest < 0) return -1;
    const double significant = std::clamp(c.controls.gravity_significance_ratio, 0.0, 1.0);
    if (current >= 0 && current < static_cast<int>(info.strengths.size()) && info.strengths[current] > 0.0) {
        const double challenger_ratio = info.strongest_g / std::max(info.strengths[current], EPS);
        if (gravity_is_significant(info, current, significant) &&
            challenger_ratio < std::max(1.0, c.controls.gravity_field_switch_ratio))
            return current;
    }
    // The user-selected source-orbit body seeds the initial field, but does
    // not permanently override a genuinely stronger new gravity well.
    if (current < 0 && preferred >= 0 && gravity_is_significant(info, preferred, significant)) return preferred;
    return info.strongest;
}

int valid_reference_body(const ReachabilitySearchConfig2D& c,
                         const std::vector<ReachBody2D>& bodies,
                         const ReachPath2D& p) {
    int preferred = p.reference_body_index;
    if (preferred < 0) preferred = c.tracer_reference_body_index;
    return active_gravity_body(c, bodies, p.final_state.r_m, p.active_gravity_field_index, preferred);
}

ReachRegionResolution2D region_for(const ReachabilitySearchConfig2D& c,
                                   const std::vector<ReachBody2D>& bodies,
                                   Vec2 r) {
    ReachRegionResolution2D out;
    if (!c.regions.empty()) out = c.regions.front();
    const auto info = gravity_influences(bodies, r);
    const double significant = std::clamp(c.controls.gravity_significance_ratio, 0.0, 1.0);
    double nearest_significant = 1e300;
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        if (!gravity_is_significant(info, i, significant)) continue;
        nearest_significant = std::min(nearest_significant, norm(r - bodies[i].state.r_m));
    }
    for (const auto& q : c.regions) {
        if (q.kind == ReachRegionKind2D::Encounter && nearest_significant < q.refinement_radius_m) return q;
        if (q.kind == ReachRegionKind2D::LocalBody && nearest_significant < q.refinement_radius_m) out = q;
        if (q.kind == ReachRegionKind2D::Interplanetary && nearest_significant > q.refinement_radius_m) out = q;
    }
    return out;
}
PhaseGridCellKey2D key_for(const ReachPath2D& p, const ReachRegionResolution2D& r) {
    auto bin = [](double x, double w) { return static_cast<long long>(std::floor(x / std::max(w, EPS))); };
    return {
        bin(p.final_state.r_m.x, r.position_cell_m),
        bin(p.final_state.r_m.y, r.position_cell_m),
        bin(p.final_state.v_m_s.x, r.velocity_cell_m_s),
        bin(p.final_state.v_m_s.y, r.velocity_cell_m_s),
        bin(p.time_s, r.time_cell_s),
        bin(p.remaining_delta_v_m_s, std::max(1.0, r.delta_v_step_m_s))
    };
}

std::pair<Vec2, Vec2> target_state(const ReachTargetConstraint2D& t, const std::vector<ReachBody2D>& bodies) {
    int ref = -1;
    if (t.frame == ReachTargetFrame2D::ReferenceBodyRelative) ref = t.reference_body_index;
    if (t.frame == ReachTargetFrame2D::TargetBodyRelative) ref = t.target_body_index;
    if (ref >= 0 && ref < static_cast<int>(bodies.size())) {
        // A surface-relative target is the whole physical surface, not an
        // offset point. Center-relative targeting retains the user offset.
        const Vec2 position_offset =
            (t.frame == ReachTargetFrame2D::TargetBodyRelative &&
             t.distance_origin == ReachTargetDistanceOrigin2D::BodySurface)
                ? Vec2{0.0, 0.0} : t.position_m;
        return {bodies[ref].state.r_m + position_offset,
                bodies[ref].state.v_m_s + t.velocity_m_s};
    }
    return {t.position_m, t.velocity_m_s};
}

bool target_uses_body_surface(const ReachTargetConstraint2D& t,
                              const std::vector<ReachBody2D>& bodies) {
    return t.frame == ReachTargetFrame2D::TargetBodyRelative &&
           t.distance_origin == ReachTargetDistanceOrigin2D::BodySurface &&
           t.target_body_index >= 0 &&
           t.target_body_index < static_cast<int>(bodies.size()) &&
           bodies[t.target_body_index].radius_m > 0.0;
}

double target_position_error(const ReachTargetConstraint2D& t,
                             const std::vector<ReachBody2D>& bodies,
                             Vec2 tracer_position) {
    const auto [target_r, target_v] = target_state(t, bodies);
    (void)target_v;
    const double center_distance = norm(tracer_position - target_r);
    if (target_uses_body_surface(t, bodies)) {
        return std::max(0.0, center_distance - bodies[t.target_body_index].radius_m);
    }
    return center_distance;
}

double target_intersection_radius(const ReachTargetConstraint2D& t,
                                  const std::vector<ReachBody2D>& bodies) {
    double radius = std::max(0.0, t.position_tolerance_m);
    if (target_uses_body_surface(t, bodies)) radius += bodies[t.target_body_index].radius_m;
    return radius;
}

struct UnitInterval {
    bool valid = false;
    double lo = 0.0;
    double hi = 0.0;
};

UnitInterval inside_sphere_interval(Vec2 p0, Vec2 p1, double radius) {
    const Vec2 d = p1 - p0;
    const double a = dot(d, d);
    const double b = 2.0 * dot(p0, d);
    const double c = dot(p0, p0) - radius * radius;
    if (a <= EPS) return c <= 0.0 ? UnitInterval{true, 0.0, 1.0} : UnitInterval{};
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return c <= 0.0 ? UnitInterval{true, 0.0, 1.0} : UnitInterval{};
    const double root = std::sqrt(std::max(0.0, disc));
    double r0 = (-b - root) / (2.0 * a);
    double r1 = (-b + root) / (2.0 * a);
    if (r0 > r1) std::swap(r0, r1);
    const double lo = std::max(0.0, r0);
    const double hi = std::min(1.0, r1);
    return lo <= hi + EPS ? UnitInterval{true, std::clamp(lo, 0.0, 1.0), std::clamp(hi, 0.0, 1.0)} : UnitInterval{};
}

State2D interpolate_state(const State2D& a, const State2D& b, double u) {
    State2D out = a;
    out.r_m = a.r_m + u * (b.r_m - a.r_m);
    out.v_m_s = a.v_m_s + u * (b.v_m_s - a.v_m_s);
    out.m_kg = a.m_kg + u * (b.m_kg - a.m_kg);
    return out;
}

struct TargetCrossing {
    bool hit = false;
    double u = 1.0;
    State2D state;
    double miss_distance_m = 0.0;
    double relative_speed_m_s = 0.0;
};

TargetCrossing first_target_crossing(const ReachTargetConstraint2D& t,
                                     const std::vector<ReachBody2D>& bodies0,
                                     const std::vector<ReachBody2D>& bodies1,
                                     const State2D& state0,
                                     const State2D& state1) {
    const auto [target_r0, target_v0] = target_state(t, bodies0);
    const auto [target_r1, target_v1] = target_state(t, bodies1);
    UnitInterval position_interval = inside_sphere_interval(state0.r_m - target_r0,
                                                            state1.r_m - target_r1,
                                                            target_intersection_radius(t, bodies0));
    if (!position_interval.valid) return {};
    UnitInterval velocity_interval{true, 0.0, 1.0};
    if (t.require_velocity) {
        velocity_interval = inside_sphere_interval(state0.v_m_s - target_v0,
                                                   state1.v_m_s - target_v1,
                                                   std::max(0.0, t.velocity_tolerance_m_s));
        if (!velocity_interval.valid) return {};
    }
    const double lo = std::max(position_interval.lo, velocity_interval.lo);
    const double hi = std::min(position_interval.hi, velocity_interval.hi);
    if (lo > hi + EPS) return {};
    TargetCrossing out;
    out.hit = true;
    out.u = std::clamp(lo, 0.0, 1.0);
    out.state = interpolate_state(state0, state1, out.u);
    const auto bodies_at_hit = interpolate_bodies(bodies0, bodies1, out.u);
    const auto [target_r, target_v] = target_state(t, bodies_at_hit);
    out.miss_distance_m = target_position_error(t, bodies_at_hit, out.state.r_m);
    out.relative_speed_m_s = norm(out.state.v_m_s - target_v);
    return out;
}

struct ImpactCrossing {
    bool hit = false;
    double u = 1.0;
    int body_index = -1;
    State2D state;
};

ImpactCrossing first_impact_crossing(const std::vector<ReachBody2D>& bodies0,
                                     const std::vector<ReachBody2D>& bodies1,
                                     const State2D& state0,
                                     const State2D& state1,
                                     double min_altitude) {
    ImpactCrossing out;
    for (int i = 0; i < static_cast<int>(bodies0.size()) && i < static_cast<int>(bodies1.size()); ++i) {
        const auto& b0 = bodies0[i];
        if (!b0.collision_enabled || b0.radius_m <= 0.0) continue;
        const UnitInterval interval = inside_sphere_interval(state0.r_m - b0.state.r_m,
                                                             state1.r_m - bodies1[i].state.r_m,
                                                             b0.radius_m + min_altitude);
        if (!interval.valid || interval.lo >= out.u) continue;
        out.hit = true;
        out.u = interval.lo;
        out.body_index = i;
        out.state = interpolate_state(state0, state1, out.u);
    }
    return out;
}

void update_metrics(ReachPath2D& p, const ReachabilitySearchConfig2D& c, const std::vector<ReachBody2D>& bodies) {
    const auto [target_r, target_v] = target_state(c.constraints.target, bodies);
    p.miss_distance_m = target_position_error(c.constraints.target, bodies, p.final_state.r_m);
    p.final_relative_speed_m_s = norm(p.final_state.v_m_s - target_v);
    const bool currently_inside_target = p.miss_distance_m <= c.constraints.target.position_tolerance_m &&
                (!c.constraints.target.require_velocity || p.final_relative_speed_m_s <= c.constraints.target.velocity_tolerance_m_s);
    p.success = p.success || currently_inside_target;
}
bool collision(const std::vector<ReachBody2D>& bodies, const State2D& s, double min_altitude) {
    for (const auto& b : bodies) {
        if (!b.collision_enabled || b.radius_m <= 0.0) continue;
        if (norm(s.r_m - b.state.r_m) <= b.radius_m + min_altitude) return true;
    }
    return false;
}

double normalized_state_distance(const ReachPath2D& a, const ReachPath2D& b, const ReachRegionResolution2D& r) {
    const double dr = norm(a.final_state.r_m - b.final_state.r_m) / std::max(r.position_cell_m, 1.0);
    const double dv = norm(a.final_state.v_m_s - b.final_state.v_m_s) / std::max(r.velocity_cell_m_s, 1.0);
    const double dt = std::abs(a.time_s - b.time_s) / std::max(r.time_cell_s, 1.0);
    const double df = std::abs(a.remaining_delta_v_m_s - b.remaining_delta_v_m_s) / std::max(r.delta_v_step_m_s, 1.0);
    return std::sqrt(dr*dr + dv*dv + 0.25*dt*dt + 0.25*df*df);
}
bool pareto_dominates(const ReachPath2D& a, const ReachPath2D& b, bool require_velocity) {
    const bool no_worse = a.miss_distance_m <= b.miss_distance_m + EPS &&
                          (!require_velocity || a.final_relative_speed_m_s <= b.final_relative_speed_m_s + EPS) &&
                          a.delta_v_used_m_s <= b.delta_v_used_m_s + EPS &&
                          a.time_s <= b.time_s + EPS;
    const bool better = a.miss_distance_m + EPS < b.miss_distance_m ||
                        (require_velocity && a.final_relative_speed_m_s + EPS < b.final_relative_speed_m_s) ||
                        a.delta_v_used_m_s + EPS < b.delta_v_used_m_s ||
                        a.time_s + EPS < b.time_s;
    return no_worse && better;
}

struct OrbitalEventInfo {
    int body_index = -1;
    bool periapsis = false;
    bool apoapsis = false;
    bool periapsis_crossing = false;
    bool apoapsis_crossing = false;
    bool encounter = false;
    bool target_window = false;
    bool gravity_field_changed = false;
    double radial_speed = 0.0;
    double radius_m = 0.0;
    double local_period_s = 86400.0;
    // Smooth 0..1 opportunity measures. They are used only to ramp proposal
    // probability; the stricter booleans above still decide whether an event
    // may spend through the non-event fuel reserve.
    double periapsis_proximity = 0.0;
    double apoapsis_proximity = 0.0;
    double encounter_proximity = 0.0;
    double target_window_proximity = 0.0;
};

OrbitalEventInfo orbital_events(ReachPath2D& p,
                                const ReachabilitySearchConfig2D& c,
                                const std::vector<ReachBody2D>& bodies) {
    OrbitalEventInfo e;
    const int previous_field = p.active_gravity_field_index;
    e.body_index = valid_reference_body(c, bodies, p);
    p.active_gravity_field_index = e.body_index;
    e.gravity_field_changed = previous_field >= 0 && e.body_index >= 0 && previous_field != e.body_index;

    const auto influence = gravity_influences(bodies, p.final_state.r_m);
    const double significance = std::clamp(c.controls.gravity_significance_ratio, 0.0, 1.0);

    if (e.body_index >= 0) {
        const Vec2 rel_r = p.final_state.r_m - bodies[e.body_index].state.r_m;
        const Vec2 rel_v = p.final_state.v_m_s - bodies[e.body_index].state.v_m_s;
        e.radius_m = norm(rel_r);
        e.radial_speed = dot(rel_v, safe_unit(rel_r));
        if (p.radial_speed_initialized) {
            e.periapsis_crossing = p.previous_radial_speed_m_s < 0.0 && e.radial_speed >= 0.0;
            e.apoapsis_crossing = p.previous_radial_speed_m_s > 0.0 && e.radial_speed <= 0.0;
        }
        p.previous_radial_speed_m_s = e.radial_speed;
        p.radial_speed_initialized = true;

        const double mu = bodies[e.body_index].mu_m3_s2;
        const double eps = 0.5 * norm2(rel_v) - mu / std::max(e.radius_m, 1.0);
        const double h = rel_r.x * rel_v.y - rel_r.y * rel_v.x;
        if (mu > 0.0 && eps < 0.0 && std::abs(h) > EPS) {
            const double a = -mu / (2.0 * eps);
            const double ecc2 = std::max(0.0, 1.0 + 2.0 * eps * h * h / (mu * mu));
            const double ecc = std::sqrt(ecc2);
            e.local_period_s = 2.0 * PI * std::sqrt(std::max(1.0, a * a * a / mu));
            if (ecc > 1.0e-3 && ecc < 1.0) {
                const double rp = a * (1.0 - ecc);
                const double ra = a * (1.0 + ecc);
                const double radial_span = std::max(ra - rp, 0.05 * a);
                const double window = std::max(1.0, c.controls.orbital_event_window_fraction * radial_span);
                e.periapsis = e.periapsis_crossing || std::abs(e.radius_m - rp) <= window;
                e.apoapsis = e.apoapsis_crossing || std::abs(e.radius_m - ra) <= window;

                // Gaussian-like, user-adjustable apsis ramps. The ramp is
                // deliberately broader before the event and narrower after it
                // by default. It only adds proposal hazard; the base random
                // proposal process remains active everywhere.
                const double span = std::max(ra - rp, 1.0);
                const double base_width = std::clamp(c.controls.event_ramp_width_fraction, 1.0e-4, 1.0);
                const double sharpness = std::clamp(c.controls.event_ramp_sharpness, 0.5, 12.0);
                const auto ramp = [&](double normalized_distance, bool before_event) {
                    const double side_multiplier = before_event
                        ? std::max(0.05, c.controls.event_ramp_before_multiplier)
                        : std::max(0.05, c.controls.event_ramp_after_multiplier);
                    const double sigma = std::max(1.0e-4, base_width * side_multiplier);
                    const double z = std::max(0.0, normalized_distance) / sigma;
                    return std::exp(-0.5 * std::pow(z, sharpness));
                };
                const double peri_distance = std::abs(e.radius_m - rp) / span;
                const double apo_distance = std::abs(ra - e.radius_m) / span;
                const bool before_periapsis = e.radial_speed < 0.0;
                const bool before_apoapsis = e.radial_speed > 0.0;
                e.periapsis_proximity = ramp(peri_distance, before_periapsis);
                e.apoapsis_proximity = ramp(apo_distance, before_apoapsis);
                if (e.periapsis_crossing) e.periapsis_proximity = 1.0;
                if (e.apoapsis_crossing) e.apoapsis_proximity = 1.0;
            } else {
                // A nearly circular orbit has no distinct useful periapsis or
                // apoapsis window. Only a genuine radial sign crossing counts.
                e.periapsis = e.periapsis_crossing;
                e.apoapsis = e.apoapsis_crossing;
                e.periapsis_proximity = e.periapsis_crossing ? 1.0 : 0.0;
                e.apoapsis_proximity = e.apoapsis_crossing ? 1.0 : 0.0;
            }
        } else {
            e.periapsis = e.periapsis_crossing;
            e.apoapsis = e.apoapsis_crossing;
            e.periapsis_proximity = e.periapsis_crossing ? 1.0 : 0.0;
            e.apoapsis_proximity = e.apoapsis_crossing ? 1.0 : 0.0;
        }
    }

    // An encounter is entry into a different gravity body's meaningful local
    // influence, not simply being close to the body already being orbited.
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        if (i == e.body_index || !gravity_is_significant(influence, i, significance)) continue;
        const double distance = norm(p.final_state.r_m - bodies[i].state.r_m);
        const double threshold = c.spawning.encounter_spawn_radius_multiplier * std::max(1.0, bodies[i].radius_m);
        const double distance_strength = threshold > 0.0
            ? std::clamp((2.0 * threshold - distance) / threshold, 0.0, 1.0)
            : 0.0;
        const double gravity_fraction = influence.strongest_g > 0.0
            ? influence.strengths[i] / influence.strongest_g : 0.0;
        const double influence_strength = significance < 1.0
            ? std::clamp((gravity_fraction - significance) / std::max(1.0 - significance, EPS), 0.0, 1.0)
            : (gravity_fraction >= 1.0 ? 1.0 : 0.0);
        e.encounter_proximity = std::max(e.encounter_proximity,
                                         std::sqrt(distance_strength * influence_strength));
        if (distance <= threshold) e.encounter = true;
    }
    e.encounter = e.encounter || e.gravity_field_changed;
    if (e.gravity_field_changed) e.encounter_proximity = 1.0;

    const auto [target_r, target_v] = target_state(c.constraints.target, bodies);
    const Vec2 rel_target_r = p.final_state.r_m - target_r;
    const Vec2 rel_target_v = p.final_state.v_m_s - target_v;
    const double v2 = norm2(rel_target_v);
    const double horizon = std::max(0.0, c.controls.target_window_horizon_s);
    const double tca = v2 > EPS ? std::clamp(-dot(rel_target_r, rel_target_v) / v2, 0.0, horizon) : 0.0;
    const double predicted_center_miss = norm(rel_target_r + tca * rel_target_v);
    double predicted_error = predicted_center_miss;
    if (c.constraints.target.frame == ReachTargetFrame2D::TargetBodyRelative &&
        c.constraints.target.target_body_index >= 0 &&
        c.constraints.target.target_body_index < static_cast<int>(bodies.size()) &&
        norm(c.constraints.target.position_m) <= EPS) {
        predicted_error = std::max(0.0, predicted_center_miss -
                                        bodies[c.constraints.target.target_body_index].radius_m);
    }
    const double target_window_error = std::max(1.0, c.controls.target_window_distance_multiplier *
                                                      c.constraints.target.position_tolerance_m);
    const double current_target_error = target_position_error(c.constraints.target, bodies, p.final_state.r_m);
    e.target_window = (tca > 0.0 && predicted_error <= target_window_error) ||
                      current_target_error <= target_window_error;
    const double miss_strength = std::clamp(1.0 - predicted_error / target_window_error, 0.0, 1.0);
    const double current_strength = std::clamp(1.0 - current_target_error / target_window_error, 0.0, 1.0);
    const double time_strength = horizon > 0.0 && tca > 0.0
        ? std::clamp(1.0 - tca / horizon, 0.0, 1.0) : (current_strength > 0.0 ? 1.0 : 0.0);
    e.target_window_proximity = std::max(current_strength,
                                         miss_strength * (0.20 + 0.80 * time_strength));
    return e;
}

bool event_guidance_enabled(const ReachabilitySearchConfig2D& c, const OrbitalEventInfo& e) {
    const bool orbital = (c.controls.bias_mode == ReachBiasMode2D::OrbitalEvents ||
                          c.controls.bias_mode == ReachBiasMode2D::Mixed) &&
                         (e.periapsis || e.apoapsis);
    const bool encounter_target = (c.controls.bias_mode == ReachBiasMode2D::EncounterTarget ||
                                   c.controls.bias_mode == ReachBiasMode2D::Mixed) &&
                                  (e.encounter || e.target_window);
    return orbital || encounter_target;
}

bool should_burn_now(const ReachabilitySearchConfig2D& c,
                     ReachPath2D& p,
                     const OrbitalEventInfo& e,
                     double dt,
                     std::mt19937& rng) {
    if (p.remaining_delta_v_m_s <= EPS ||
        p.maneuvers.size() >= static_cast<std::size_t>(c.constraints.max_burns)) return false;
    if (p.time_s - p.last_proposal_time_s < std::max(0.0, c.controls.burn_cooldown_s)) return false;

    std::uniform_real_distribution<double> u(0.0, 1.0);
    const double step = std::abs(dt);
    const double period = std::max(step, e.local_period_s);

    // Interpret the user-facing base probability over one local orbit and
    // convert it into a continuous-time Poisson hazard. This is the floor:
    // event guidance can only add to it and can never reduce it.
    const double base_per_orbit = std::clamp(c.controls.burn_attempt_probability, 0.0, 1.0);
    const double finite_base = std::min(base_per_orbit, 1.0 - 1.0e-12);
    const double base_hazard_per_second = -std::log1p(-finite_base) / period;

    // Combine eligible event opportunities as an additive, non-negative
    // hazard. We use the strongest weighted opportunity so simultaneous event
    // labels do not accidentally multiply the rate without bound.
    double weighted_opportunity = 0.0;
    const auto consider = [&](double proximity, double weight) {
        weighted_opportunity = std::max(weighted_opportunity,
            std::clamp(proximity, 0.0, 1.0) * std::max(0.0, weight));
    };
    if (c.controls.bias_mode == ReachBiasMode2D::OrbitalEvents ||
        c.controls.bias_mode == ReachBiasMode2D::Mixed) {
        consider(e.periapsis_proximity, c.controls.periapsis_probability_multiplier);
        consider(e.apoapsis_proximity, c.controls.apoapsis_probability_multiplier);
    }
    if (c.controls.bias_mode == ReachBiasMode2D::EncounterTarget ||
        c.controls.bias_mode == ReachBiasMode2D::Mixed) {
        consider(e.encounter_proximity, c.controls.encounter_probability_multiplier);
        consider(e.target_window_proximity, c.controls.target_window_probability_multiplier);
    }
    weighted_opportunity = std::clamp(weighted_opportunity, 0.0, 1.0);

    double event_hazard_per_second = 0.0;
    const double event_peak_probability = std::clamp(c.controls.event_guidance_strength, 0.0, 1.0);
    if (weighted_opportunity > 0.0 && event_peak_probability > 0.0) {
        const double finite_event = std::min(event_peak_probability, 1.0 - 1.0e-12);
        // The peak event probability is accumulated over a characteristic
        // ramp duration. The separate ramp-width control shapes proximity; the
        // strict event window remains reserved for fuel-policy decisions.
        const double ramp_duration = std::max(step,
            period * std::max(1.0e-4, c.controls.event_ramp_width_fraction));
        const double peak_hazard = -std::log1p(-finite_event) / ramp_duration;
        event_hazard_per_second = peak_hazard * weighted_opportunity;
    }

    double total_hazard = base_hazard_per_second + event_hazard_per_second;
    if (p.novelty > c.pruning.novelty_state_fraction) total_hazard *= 1.15;
    double probability = 1.0 - std::exp(-std::max(0.0, total_hazard) * step);

    // Exact 100% settings remain deterministic at their respective peaks.
    if (base_per_orbit >= 1.0 - EPS) probability = 1.0;
    if (event_peak_probability >= 1.0 - EPS && weighted_opportunity >= 1.0 - 1.0e-9)
        probability = 1.0;

    const bool fire = u(rng) < std::clamp(probability, 0.0, 1.0);
    if (fire) p.last_proposal_time_s = p.time_s;
    return fire;
}

std::string proposal_reason(const OrbitalEventInfo& event, bool continuous) {
    const char* suffix = continuous ? " continuous-thrust initiation" : " discrete-burn proposal";
    const double best = std::max({event.periapsis_proximity, event.apoapsis_proximity,
                                  event.encounter_proximity, event.target_window_proximity});
    if (best > 0.0) {
        if (best == event.periapsis_proximity) return std::string("periapsis-approach/Oberth") + suffix;
        if (best == event.apoapsis_proximity) return std::string("apoapsis-approach/periapsis-shaping") + suffix;
        if (best == event.encounter_proximity) return std::string("encounter-approach") + suffix;
        return std::string("moving-target approach") + suffix;
    }
    return std::string("exploration") + suffix;
}

std::vector<Vec2> direction_proposals(const ReachabilitySearchConfig2D& c,
                                      const ReachRegionResolution2D& r,
                                      const std::vector<ReachBody2D>& bodies,
                                      const ReachPath2D& p,
                                      const OrbitalEventInfo& e,
                                      int requested,
                                      std::mt19937& rng) {
    requested = std::max(1, requested > 0 ? requested : c.controls.direction_samples);
    const int bi = e.body_index;
    Vec2 rel_r{1.0, 0.0}, rel_v = p.final_state.v_m_s;
    if (bi >= 0) {
        rel_r = p.final_state.r_m - bodies[bi].state.r_m;
        rel_v = p.final_state.v_m_s - bodies[bi].state.v_m_s;
    }
    const Vec2 pro = safe_unit(rel_v);
    const Vec2 retro = -1.0 * pro;
    const Vec2 outward = safe_unit(rel_r);
    const Vec2 inward = -1.0 * outward;
    const auto [target_r, target_v] = target_state(c.constraints.target, bodies);
    (void)target_v;
    const Vec2 toward_target = safe_unit(target_r - p.final_state.r_m);

    if (c.controls.direction_mode == ReachDirectionMode2D::ProgradeRetrogradeOnly ||
        c.controls.prograde_retrograde_only) {
        std::vector<Vec2> dirs;
        if (c.controls.allow_prograde) dirs.push_back(pro);
        if (c.controls.allow_retrograde) dirs.push_back(retro);
        if (dirs.empty()) dirs.push_back(pro);
        return dirs;
    }

    std::vector<Vec2> guided;
    if (e.periapsis || e.apoapsis) {
        // Tangential options exploit the event; radial and target-directed
        // options keep non-Hohmann families available.
        guided = {pro, retro, outward, inward, toward_target};
    } else if (e.encounter) {
        guided = {pro, retro, toward_target, outward, inward};
    } else if (e.target_window) {
        guided = {toward_target, pro, retro, outward, inward};
    }

    std::vector<Vec2> dirs;
    const int guided_quota = event_guidance_enabled(c, e)
        ? std::clamp(static_cast<int>(std::lround(requested * std::clamp(c.controls.heuristic_fraction, 0.0, 1.0))), 1, requested)
        : 0;
    for (const auto& d : guided) {
        if (static_cast<int>(dirs.size()) >= guided_quota) break;
        dirs.push_back(safe_unit(d));
    }

    const double step = std::max(0.1, r.burn_angle_step_deg) * PI / 180.0;
    const int grid_count = std::max(1, static_cast<int>(std::ceil(2.0 * PI / step)));
    std::uniform_int_distribution<int> pick(0, grid_count - 1);
    int attempts = 0;
    while (static_cast<int>(dirs.size()) < requested && attempts++ < 20 * requested) {
        const double theta = pick(rng) * 2.0 * PI / grid_count;
        const Vec2 candidate{std::cos(theta), std::sin(theta)};
        bool duplicate = false;
        for (const auto& q : dirs) if (dot(candidate, safe_unit(q)) > 0.9995) { duplicate = true; break; }
        if (!duplicate) dirs.push_back(candidate);
    }
    if (dirs.empty()) dirs.push_back(pro);
    return dirs;
}

std::vector<double> magnitude_proposals(const ReachabilitySearchConfig2D& c,
                                        const ReachRegionResolution2D& region,
                                        const ReachPath2D& p,
                                        const OrbitalEventInfo& event,
                                        std::mt19937& rng) {
    double step = region.delta_v_step_m_s;
    if (!c.spawning.auto_reduce_local_burn_step && region.kind != ReachRegionKind2D::Global && !c.regions.empty()) {
        step = c.regions.front().delta_v_step_m_s;
    }
    step = std::max(step, EPS);

    double available = p.remaining_delta_v_m_s;
    if (!event_guidance_enabled(c, event)) {
        const double original_budget = p.remaining_delta_v_m_s + p.delta_v_used_m_s;
        const double reserve = std::clamp(c.controls.non_event_delta_v_reserve_fraction, 0.0, 1.0) * original_budget;
        const double spendable_above_reserve = std::max(0.0, p.remaining_delta_v_m_s - reserve);
        const double single_burn_cap = std::clamp(c.controls.non_event_max_burn_fraction, 0.0, 1.0) * original_budget;
        available = std::min(available, std::min(spendable_above_reserve, single_burn_cap));
    }

    const int levels = static_cast<int>(std::floor(available / step + EPS));
    const int minimum_level = std::max(1, static_cast<int>(std::ceil(c.controls.min_delta_v_per_burn_m_s / step - EPS)));
    if (levels < minimum_level) return {};
    std::vector<double> out;
    if (c.spawning.spawn_each_delta_v_step) {
        for (int k = minimum_level; k <= levels; ++k) out.push_back(k * step);
    } else {
        std::uniform_int_distribution<int> pick(minimum_level, levels);
        std::set<int> chosen;
        const int count = std::min(levels - minimum_level + 1, std::max(1, c.spawning.children_per_spawn));
        chosen.insert(minimum_level);
        while (static_cast<int>(chosen.size()) < count) chosen.insert(pick(rng));
        for (int k : chosen) out.push_back(k * step);
    }
    return out;
}


int orbital_direction_sign(const ReachabilitySearchConfig2D& c,
                           const ReachPath2D& p,
                           const std::vector<ReachBody2D>& bodies,
                           int body_index,
                           Vec2 chosen_direction) {
    if (c.controls.direction_mode != ReachDirectionMode2D::ProgradeRetrogradeOnly &&
        !c.controls.prograde_retrograde_only) return 0;
    Vec2 rel_v = p.final_state.v_m_s;
    if (body_index >= 0 && body_index < static_cast<int>(bodies.size()))
        rel_v -= bodies[body_index].state.v_m_s;
    return dot(safe_unit(chosen_direction), safe_unit(rel_v)) >= 0.0 ? 1 : -1;
}

Vec2 continuous_control_direction(const ReachabilitySearchConfig2D& c,
                                  const ReachPath2D& p,
                                  const std::vector<ReachBody2D>& bodies,
                                  int body_index) {
    if (p.continuous_orbital_direction_sign != 0) {
        Vec2 rel_v = p.final_state.v_m_s;
        if (body_index >= 0 && body_index < static_cast<int>(bodies.size()))
            rel_v -= bodies[body_index].state.v_m_s;
        return static_cast<double>(p.continuous_orbital_direction_sign) * safe_unit(rel_v);
    }
    return safe_unit(p.continuous_thrust_direction);
}

std::vector<double> continuous_acceleration_proposals(const ReachabilitySearchConfig2D& c) {
    if (c.controls.lock_continuous_acceleration) {
        return {std::max(0.0, c.controls.continuous_thrust_accel_m_s2)};
    }
    const double lo = std::max(0.0, std::min(c.controls.continuous_accel_min_m_s2,
                                             c.controls.continuous_accel_max_m_s2));
    const double hi = std::max(lo, std::max(c.controls.continuous_accel_min_m_s2,
                                            c.controls.continuous_accel_max_m_s2));
    const double step = std::max(EPS, c.controls.continuous_accel_step_m_s2);
    std::vector<double> out;
    for (double a = lo; a <= hi + 0.5 * step; a += step) out.push_back(std::min(a, hi));
    if (out.empty()) out.push_back(lo);
    return out;
}

struct BoundOrbitGeometry {
    bool valid = false;
    double mu = 0.0;
    double p = 0.0;
    double eccentricity = 0.0;
    double periapsis_angle = 0.0;
    double specific_energy = 0.0;
};

BoundOrbitGeometry bound_orbit_geometry(const State2D& source,
                                         const ReachBody2D& body,
                                         double min_altitude_m) {
    BoundOrbitGeometry g;
    g.mu = body.mu_m3_s2;
    if (g.mu <= 0.0) return g;
    const Vec2 r = source.r_m - body.state.r_m;
    const Vec2 v = source.v_m_s - body.state.v_m_s;
    const double radius = norm(r);
    if (radius <= body.radius_m + min_altitude_m || radius <= EPS) return g;
    const double h = r.x * v.y - r.y * v.x;
    if (std::abs(h) <= EPS) return g;
    g.specific_energy = 0.5 * norm2(v) - g.mu / radius;
    if (!(g.specific_energy < 0.0)) return g;
    const Vec2 evec = (((norm2(v) - g.mu / radius) * r) - dot(r, v) * v) / g.mu;
    g.eccentricity = norm(evec);
    if (!(g.eccentricity < 1.0 - 1e-10)) return g;
    g.p = h * h / g.mu;
    if (!(g.p > 0.0)) return g;
    g.periapsis_angle = g.eccentricity > 1e-8 ? std::atan2(evec.y, evec.x)
                                                  : std::atan2(r.y, r.x);
    const double periapsis = g.p / (1.0 + g.eccentricity);
    if (periapsis <= body.radius_m + min_altitude_m) return g;
    g.valid = true;
    return g;
}

State2D state_on_bound_orbit(const BoundOrbitGeometry& g,
                             const ReachBody2D& body,
                             double true_anomaly) {
    const double denom = 1.0 + g.eccentricity * std::cos(true_anomaly);
    const double radius = g.p / std::max(denom, 1e-12);
    const Vec2 r_pf{radius * std::cos(true_anomaly), radius * std::sin(true_anomaly)};
    const double speed_scale = std::sqrt(g.mu / g.p);
    const Vec2 v_pf{-speed_scale * std::sin(true_anomaly),
                    speed_scale * (g.eccentricity + std::cos(true_anomaly))};
    State2D s;
    s.r_m = body.state.r_m + rotate(r_pf, g.periapsis_angle);
    s.v_m_s = body.state.v_m_s + rotate(v_pf, g.periapsis_angle);
    return s;
}


bool osculating_conic_avoids_body(const State2D& state,
                                   const ReachBody2D& body,
                                   double min_altitude_m) {
    if (body.mu_m3_s2 <= 0.0) return true;
    const Vec2 r = state.r_m - body.state.r_m;
    const Vec2 v = state.v_m_s - body.state.v_m_s;
    const double radius = norm(r);
    const double minimum_radius = body.radius_m + min_altitude_m;
    if (radius <= minimum_radius || radius <= EPS) return false;
    const double h = r.x * v.y - r.y * v.x;
    if (std::abs(h) <= EPS) {
        // A nearly radial state is safe only when it is moving outward.
        return dot(r, v) >= 0.0;
    }
    const Vec2 evec = (((norm2(v) - body.mu_m3_s2 / radius) * r) - dot(r, v) * v) /
                      body.mu_m3_s2;
    const double eccentricity = norm(evec);
    const double p = h * h / body.mu_m3_s2;
    if (!(p > 0.0) || !std::isfinite(eccentricity)) return false;
    const double periapsis = p / std::max(1.0 + eccentricity, EPS);
    return periapsis > minimum_radius;
}

State2D safe_initial_state_variation(const State2D& base,
                                     Vec2 position_delta,
                                     Vec2 velocity_delta,
                                     const ReachBody2D* central_body,
                                     double min_altitude_m) {
    State2D candidate = base;
    candidate.r_m += position_delta;
    candidate.v_m_s += velocity_delta;
    if (!central_body) return candidate;

    // Only constrain a source that is already on a safe bound orbit. This
    // leaves deliberately unbound selected-state searches unchanged.
    if (!bound_orbit_geometry(base, *central_body, min_altitude_m).valid)
        return candidate;
    if (osculating_conic_avoids_body(candidate, *central_body, min_altitude_m))
        return candidate;

    // Pull the requested perturbation back toward the safe source state. A
    // short bisection retains as much variation as possible without creating
    // an initial osculating orbit that intersects the central body.
    double safe_scale = 0.0;
    double unsafe_scale = 1.0;
    for (int iteration = 0; iteration < 36; ++iteration) {
        const double scale = 0.5 * (safe_scale + unsafe_scale);
        State2D test = base;
        test.r_m += scale * position_delta;
        test.v_m_s += scale * velocity_delta;
        if (osculating_conic_avoids_body(test, *central_body, min_altitude_m))
            safe_scale = scale;
        else
            unsafe_scale = scale;
    }
    candidate = base;
    candidate.r_m += safe_scale * position_delta;
    candidate.v_m_s += safe_scale * velocity_delta;
    return candidate;
}

bool initial_action_preserves_safe_orbit(const ReachPath2D& path,
                                         Vec2 equivalent_delta_v,
                                         const std::vector<ReachBody2D>& bodies,
                                         const ReachabilitySearchConfig2D& config) {
    if (!path.maneuvers.empty()) return true;
    int body_index = path.reference_body_index;
    if (body_index < 0 || body_index >= static_cast<int>(bodies.size()))
        body_index = config.tracer_reference_body_index;
    if (body_index < 0 || body_index >= static_cast<int>(bodies.size())) return true;
    const ReachBody2D& body = bodies[body_index];
    if (!bound_orbit_geometry(path.final_state, body, config.constraints.min_altitude_m).valid)
        return true;
    State2D post_action = path.final_state;
    post_action.v_m_s += equivalent_delta_v;
    return osculating_conic_avoids_body(post_action, body, config.constraints.min_altitude_m);
}

Vec2 deterministic_velocity_perturbation(std::size_t i,
                                         std::size_t count,
                                         double max_magnitude) {
    if (i == 0 || count <= 1 || max_magnitude <= 0.0) return {0.0, 0.0};
    constexpr double GOLDEN_ANGLE = 2.39996322972865332;
    const double fraction = static_cast<double>(i) / static_cast<double>(count - 1);
    const double magnitude = max_magnitude * std::sqrt(std::clamp(fraction, 0.0, 1.0));
    const double angle = GOLDEN_ANGLE * static_cast<double>(i);
    return magnitude * Vec2{std::cos(angle), std::sin(angle)};
}

bool energy_locked(const ReachPath2D& p, const ReachabilitySearchConfig2D& c, const std::vector<ReachBody2D>& bodies) {
    if (p.remaining_delta_v_m_s > EPS) return false;
    const int bi = valid_reference_body(c, bodies, p);
    if (bi < 0 || bodies[bi].mu_m3_s2 <= 0.0) return false;
    const Vec2 rr = p.final_state.r_m - bodies[bi].state.r_m;
    const Vec2 vv = p.final_state.v_m_s - bodies[bi].state.v_m_s;
    const double r = norm(rr);
    const double mu = bodies[bi].mu_m3_s2;
    const double eps = 0.5 * norm2(vv) - mu / std::max(r, 1.0);
    if (eps >= 0.0) return false;
    const double a = -mu / (2.0 * eps);
    const double h = rr.x * vv.y - rr.y * vv.x;
    const double ecc2 = std::max(0.0, 1.0 + 2.0 * eps * h * h / (mu * mu));
    const double apo = a * (1.0 + std::sqrt(ecc2));
    const auto [target_r, target_v] = target_state(c.constraints.target, bodies);
    (void)target_v;
    const double target_radius = norm(target_r - bodies[bi].state.r_m);
    return target_radius > apo + c.constraints.target.position_tolerance_m;
}

void density_prune_cell(std::vector<ReachPath2D>& paths,
                        const ReachabilitySearchConfig2D& c,
                        const ReachRegionResolution2D& region,
                        const std::vector<ReachBody2D>& bodies,
                        PhaseGridCellStats2D& stats,
                        std::size_t& pruned_total,
                        std::vector<ReachPath2D>& output,
                        std::vector<ReachPath2D>& terminated) {
    if (!c.pruning.enable_density_evaluation || c.pruning.mode == ReachPruneMode2D::None || static_cast<int>(paths.size()) < c.pruning.cell_density_threshold) {
        for (auto& p : paths) output.push_back(std::move(p));
        return;
    }
    ++stats.density_evaluations;

    // Compute nearest-neighbor novelty before deciding anything.
    for (std::size_t i = 0; i < paths.size(); ++i) {
        double nearest = std::numeric_limits<double>::infinity();
        for (std::size_t j = 0; j < paths.size(); ++j) {
            if (i == j) continue;
            nearest = std::min(nearest, normalized_state_distance(paths[i], paths[j], region));
        }
        paths[i].novelty = std::isfinite(nearest) ? nearest : 1.0;
        paths[i].energy_locked = c.pruning.remove_energy_locked && energy_locked(paths[i], c, bodies);
    }

    // Preserve the local Pareto front independently of density.
    std::vector<bool> pareto(paths.size(), true);
    for (std::size_t i = 0; i < paths.size(); ++i) {
        for (std::size_t j = 0; j < paths.size(); ++j) {
            if (i != j && pareto_dominates(paths[j], paths[i], c.constraints.target.require_velocity)) {
                pareto[i] = false;
                break;
            }
        }
    }

    std::vector<std::size_t> kept_indices;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        auto& p = paths[i];
        const bool premature = (p.time_s - p.birth_time_s) < c.pruning.premature_grace_time_s;
        const bool recent_burn = (p.time_s - p.last_burn_time_s) < c.pruning.recent_burn_grace_time_s;
        const bool novel = p.novelty >= c.pruning.novelty_state_fraction;
        const bool gap = p.gap_filler;
        const bool protected_path = p.success || pareto[i] || premature || recent_burn || novel || gap;
        if (c.pruning.remove_energy_locked && p.energy_locked && !p.success) {
            p.pruned = true;
            p.classification = "energy-locked";
            ++stats.pruned; ++pruned_total;
            terminated.push_back(std::move(p));
            continue;
        }
        if (protected_path) {
            kept_indices.push_back(i);
            continue;
        }

        bool duplicate = false;
        if (c.pruning.remove_duplicates) for (std::size_t k : kept_indices) {
            if (normalized_state_distance(p, paths[k], region) <= c.pruning.duplicate_state_fraction) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            p.pruned = true;
            p.classification = "dense-redundant";
            ++stats.pruned; ++pruned_total;
            terminated.push_back(std::move(p));
        } else {
            kept_indices.push_back(i);
        }
    }
    for (std::size_t i : kept_indices) output.push_back(std::move(paths[i]));
}

void ensure_final_sample(ReachPath2D& p, double epoch_s) {
    // ReachPath2D::time_s is elapsed time from the search epoch, while every
    // ReachSample2D timestamp is an absolute global epoch. Mixing those two
    // conventions makes the last sample jump backward whenever a run starts
    // after t=0, which breaks trajectory-viewer interpolation.
    const double absolute_time_s = epoch_s + p.time_s;
    if (p.samples.empty() || std::abs(p.samples.back().time_s - absolute_time_s) > EPS ||
        norm(p.samples.back().state.r_m - p.final_state.r_m) > 1e-6 ||
        norm(p.samples.back().state.v_m_s - p.final_state.v_m_s) > 1e-9) {
        p.samples.push_back({absolute_time_s, p.final_state, p.remaining_delta_v_m_s, p.thrusted_last_step});
    }
}

void cluster_paths(std::vector<ReachPath2D>& paths, std::vector<ReachCluster2D>& clusters) {
    clusters.clear();
    if (paths.empty()) return;
    const double pos_scale = 5.0e6;
    const double vel_scale = 500.0;
    const double time_scale = 21600.0;
    std::vector<int> labels(paths.size(), -1);
    int next = 0;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        if (labels[i] >= 0) continue;
        labels[i] = next;
        for (std::size_t j = i + 1; j < paths.size(); ++j) {
            const double d = norm(paths[i].final_state.r_m - paths[j].final_state.r_m) / pos_scale +
                             norm(paths[i].final_state.v_m_s - paths[j].final_state.v_m_s) / vel_scale +
                             std::abs(paths[i].time_s - paths[j].time_s) / time_scale;
            if (d < 3.0) labels[j] = next;
        }
        ++next;
    }
    clusters.resize(next);
    for (int i = 0; i < next; ++i) {
        clusters[i].id = i;
        clusters[i].label = "family " + std::to_string(i);
        clusters[i].min_miss_distance_m = 1e300;
        clusters[i].min_relative_speed_m_s = 1e300;
        clusters[i].min_delta_v_m_s = 1e300;
        clusters[i].min_time_s = 1e300;
    }
    for (std::size_t i = 0; i < paths.size(); ++i) {
        paths[i].cluster_id = labels[i];
        paths[i].family_id = labels[i];
        auto& c = clusters[labels[i]];
        c.path_ids.push_back(paths[i].id);
        c.min_miss_distance_m = std::min(c.min_miss_distance_m, paths[i].miss_distance_m);
        c.min_relative_speed_m_s = std::min(c.min_relative_speed_m_s, paths[i].final_relative_speed_m_s);
        c.min_delta_v_m_s = std::min(c.min_delta_v_m_s, paths[i].delta_v_used_m_s);
        c.min_time_s = std::min(c.min_time_s, paths[i].time_s);
    }
}

bool near_miss_order(const ReachPath2D& a, const ReachPath2D& b) {
    if (a.miss_distance_m != b.miss_distance_m) return a.miss_distance_m < b.miss_distance_m;
    if (a.final_relative_speed_m_s != b.final_relative_speed_m_s) return a.final_relative_speed_m_s < b.final_relative_speed_m_s;
    if (a.delta_v_used_m_s != b.delta_v_used_m_s) return a.delta_v_used_m_s < b.delta_v_used_m_s;
    return a.time_s < b.time_s;
}

} // namespace

std::size_t PhaseGridCellHasher2D::operator()(const PhaseGridCellKey2D& k) const {
    std::size_t h = 0;
    auto mix = [&](long long v) { h ^= std::hash<long long>{}(v) + 0x9e3779b9 + (h << 6) + (h >> 2); };
    mix(k.ix); mix(k.iy); mix(k.ivx); mix(k.ivy); mix(k.it); mix(k.ifuel);
    return h;
}

ReachabilityProblem2D make_reachability_problem_from_universe(const Universe& universe, int source_index) {
    ReachabilityProblem2D p;
    p.epoch_s = universe.timeS();
    if (source_index < 0 || source_index >= static_cast<int>(universe.objects().size())) return p;
    for (const auto& o : universe.objects()) {
        ReachBody2D b;
        b.name = o->name();
        b.mu_m3_s2 = o->gravitationalParameter();
        b.radius_m = o->radiusM();
        b.state = {o->position(), o->velocity(), o->massKg()};
        b.fixed = !o->isDynamic();
        b.gravity_enabled = o->isGravityEnabled() && o->gravitationalParameter() > 0.0;
        b.affected_by_gravity = o->isAffectedByGravity();
        // Reachability tracers are ghosts to one another and to template craft.
        // Only physical gravity bodies participate in impact termination.
        b.collision_enabled = o->isCollisionEnabled() && b.gravity_enabled;
        p.bodies.push_back(b);
    }
    const auto& o = *universe.objects()[source_index];
    p.initial_state = {o.position(), o.velocity(), o.massKg()};
    p.spacecraft_source_index = source_index;
    p.central_body_hint_index = universe.strongestGravitySourceIndexFor(source_index);
    p.dry_mass_kg = 0.7 * o.massKg();
    p.propellant_mass_kg = 0.3 * o.massKg();
    return p;
}

ReachabilityProblem2D propagate_problem_to_epoch(const ReachabilityProblem2D& problem,
                                                  double epoch,
                                                  double dt,
                                                  PropagationMethod method) {
    ReachabilityProblem2D p = problem;
    const double delta = epoch - p.epoch_s;
    if (std::abs(delta) <= EPS) { p.epoch_s = epoch; return p; }
    const double sign = delta >= 0.0 ? 1.0 : -1.0;
    double remaining = std::abs(delta);
    while (remaining > EPS) {
        const double h = sign * std::min(std::max(std::abs(dt), 0.01), remaining);
        const auto bodies0 = p.bodies;
        auto bodies1 = p.bodies;
        step_bodies(bodies1, h, method);
        p.initial_state = step_state_moving(bodies0, bodies1, p.initial_state, h, {0.0,0.0}, method);
        p.bodies = std::move(bodies1);
        remaining -= std::abs(h);
    }
    p.epoch_s = epoch;
    return p;
}

ReachabilitySearchResult2D run_reachability_search(const ReachabilityProblem2D& raw,
                                                    const ReachabilitySearchConfig2D& c,
                                                    ReachLiveCallback2D callback,
                                                    const std::atomic_bool* cancel) {
    const double epoch_dt = c.regions.empty() ? 120.0 : c.regions.front().dt_s;
    ReachabilityProblem2D problem = propagate_problem_to_epoch(raw, c.start_time_s, epoch_dt, c.propagation_method);
    ReachabilitySearchResult2D out;
    out.config = c;
    out.start_state = problem.initial_state;
    out.start_bodies = problem.bodies;

    std::mt19937 rng(c.seed);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::vector<ReachPath2D> live;
    std::uint64_t next_id = 1;

    int seed_reference_body = c.tracer_reference_body_index;
    if (seed_reference_body < 0 || seed_reference_body >= static_cast<int>(problem.bodies.size()))
        seed_reference_body = strongest_body(problem.bodies, problem.initial_state.r_m);

    BoundOrbitGeometry source_orbit;
    if (seed_reference_body >= 0)
        source_orbit = bound_orbit_geometry(problem.initial_state, problem.bodies[seed_reference_body], c.constraints.min_altitude_m);
    if (c.spawning.initial_mode == ReachInitialSpawnMode2D::FullReferenceOrbit) {
        if (seed_reference_body < 0)
            throw std::runtime_error("Full-reference-orbit spawning requires a valid central gravity body.");
        if (!source_orbit.valid)
            throw std::runtime_error("The selected tracer source is not on a safe bound osculating orbit around the chosen central gravity body.");
    }

    const ReachRegionResolution2D seed_region = region_for(c, problem.bodies, problem.initial_state.r_m);
    (void)seed_region;
    for (std::size_t i = 0; i < c.spawning.initial_tracers; ++i) {
        ReachPath2D p;
        p.id = next_id++;
        p.final_state = problem.initial_state;
        p.remaining_delta_v_m_s = c.constraints.max_delta_v_m_s;
        p.reference_body_index = seed_reference_body;
        p.continuous_thrust_path = c.controls.mode == ReachSearchMode2D::ContinuousBoundary;
        p.active_gravity_field_index = seed_reference_body;
        p.continuous_gravity_field_index = seed_reference_body;
        const ReachBody2D* seed_central_body =
            seed_reference_body >= 0 && seed_reference_body < static_cast<int>(problem.bodies.size())
                ? &problem.bodies[seed_reference_body] : nullptr;
        if (c.spawning.initial_mode == ReachInitialSpawnMode2D::FullReferenceOrbit) {
            const double f = 2.0 * PI * static_cast<double>(i) / std::max<std::size_t>(1, c.spawning.initial_tracers);
            const State2D orbit_state = state_on_bound_orbit(source_orbit, problem.bodies[seed_reference_body], f);
            const Vec2 velocity_delta = deterministic_velocity_perturbation(
                i, c.spawning.initial_tracers,
                std::max(0.0, c.spawning.full_orbit_velocity_variation_m_s));
            p.final_state = safe_initial_state_variation(
                orbit_state, {0.0, 0.0}, velocity_delta, seed_central_body,
                c.constraints.min_altitude_m);
        } else {
            const Vec2 position_delta = deterministic_velocity_perturbation(
                i, c.spawning.initial_tracers,
                std::max(0.0, c.spawning.selected_position_variation_m));
            const Vec2 velocity_delta = deterministic_velocity_perturbation(
                i, c.spawning.initial_tracers,
                std::max(0.0, c.spawning.selected_velocity_variation_m_s));
            p.final_state = safe_initial_state_variation(
                problem.initial_state, position_delta, velocity_delta, seed_central_body,
                c.constraints.min_altitude_m);
        }
        p.samples.push_back({problem.epoch_s, p.final_state, p.remaining_delta_v_m_s, false});
        update_metrics(p, c, problem.bodies);
        live.push_back(std::move(p));
    }

    std::vector<ReachBody2D> bodies = problem.bodies;
    double elapsed = 0.0;
    std::size_t spawned = live.size();
    std::size_t pruned_total = 0;
    std::size_t terminated_total = 0;
    int step_index = 0;

    while (elapsed < c.constraints.max_time_s && !live.empty()) {
        if (cancel && cancel->load()) break;
        double requested_dt = c.regions.empty() ? 120.0 : c.regions.front().dt_s;
        for (const auto& path : live)
            requested_dt = std::min(requested_dt, region_for(c, bodies, path.final_state.r_m).dt_s);
        const double dt = std::min(std::max(requested_dt, 0.01), c.constraints.max_time_s - elapsed);
        const double step_start = elapsed;
        const double epoch_start = problem.epoch_s + step_start;
        const auto bodies_start = bodies;
        auto bodies_end = bodies;
        step_bodies(bodies_end, dt, c.propagation_method);
        elapsed += dt;
        const double epoch_now = problem.epoch_s + elapsed;

        std::vector<ReachPath2D> candidates;
        candidates.reserve(live.size() * 3);

        auto finish_step = [&](ReachPath2D&& path, bool thrusting_this_step, const State2D& step_initial_state) {
            const bool was_success = path.success;
            const State2D step_end_state = path.final_state;
            path.time_s = elapsed;
            path.thrusted_last_step = thrusting_this_step;
            update_metrics(path, c, bodies_end);

            const TargetCrossing target_hit = first_target_crossing(c.constraints.target,
                                                                    bodies_start,
                                                                    bodies_end,
                                                                    step_initial_state,
                                                                    step_end_state);
            const ImpactCrossing impact_hit = c.pruning.terminate_on_impact
                ? first_impact_crossing(bodies_start, bodies_end, step_initial_state, step_end_state,
                                        c.constraints.min_altitude_m)
                : ImpactCrossing{};
            const bool new_target_hit = !was_success && target_hit.hit;

            if (new_target_hit && c.pruning.terminate_on_target_hit &&
                (!impact_hit.hit || target_hit.u <= impact_hit.u + EPS)) {
                const double hit_time = step_start + target_hit.u * dt;
                const double hit_epoch = problem.epoch_s + hit_time;
                path.final_state = target_hit.state;
                path.time_s = hit_time;
                path.success = true;
                path.miss_distance_m = target_hit.miss_distance_m;
                path.final_relative_speed_m_s = target_hit.relative_speed_m_s;
                if (path.samples.empty() || std::abs(path.samples.back().time_s - hit_epoch) > EPS)
                    path.samples.push_back({hit_epoch, path.final_state, path.remaining_delta_v_m_s, path.thrusted_last_step});
                path.events.push_back({ReachEventKind::TargetHit, "target tolerance crossed", hit_epoch,
                                       path.final_state, c.constraints.target.target_body_index,
                                       path.miss_distance_m});
                out.successful_paths.push_back(std::move(path));
                ++terminated_total;
                return;
            }

            if (impact_hit.hit) {
                if (new_target_hit && target_hit.u <= impact_hit.u + EPS) {
                    path.success = true;
                    path.events.push_back({ReachEventKind::TargetHit, "target tolerance crossed",
                                           problem.epoch_s + step_start + target_hit.u * dt,
                                           target_hit.state, c.constraints.target.target_body_index,
                                           target_hit.miss_distance_m});
                }
                const double hit_time = step_start + impact_hit.u * dt;
                const double hit_epoch = problem.epoch_s + hit_time;
                path.final_state = impact_hit.state;
                path.time_s = hit_time;
                const auto bodies_at_impact = interpolate_bodies(bodies_start, bodies_end, impact_hit.u);
                update_metrics(path, c, bodies_at_impact);
                if (path.samples.empty() || std::abs(path.samples.back().time_s - hit_epoch) > EPS)
                    path.samples.push_back({hit_epoch, path.final_state, path.remaining_delta_v_m_s, path.thrusted_last_step});
                path.events.push_back({ReachEventKind::Impact, "impact / altitude violation", hit_epoch,
                                       path.final_state, impact_hit.body_index, 0.0});
                if (path.success) {
                    path.classification = "target reached before impact";
                    out.successful_paths.push_back(std::move(path));
                } else {
                    path.classification = "impact";
                    out.terminated_paths.push_back(std::move(path));
                }
                ++terminated_total;
                return;
            }

            if (new_target_hit) {
                path.success = true;
                path.miss_distance_m = std::min(path.miss_distance_m, target_hit.miss_distance_m);
                path.final_relative_speed_m_s = target_hit.relative_speed_m_s;
                path.events.push_back({ReachEventKind::TargetHit, "target tolerance crossed",
                                       problem.epoch_s + step_start + target_hit.u * dt,
                                       target_hit.state, c.constraints.target.target_body_index,
                                       target_hit.miss_distance_m});
            }
            if (path.samples.empty() || epoch_now - path.samples.back().time_s >= c.record_interval_s)
                path.samples.push_back({epoch_now, path.final_state, path.remaining_delta_v_m_s, path.thrusted_last_step});
            candidates.push_back(std::move(path));
        };

        for (auto p : live) {
            ReachRegionResolution2D region = region_for(c, bodies_start, p.final_state.r_m);
            OrbitalEventInfo event = orbital_events(p, c, bodies_start);
            if (event.periapsis_crossing) p.events.push_back({ReachEventKind::Periapsis, "periapsis", epoch_start, p.final_state, event.body_index, event.radius_m});
            if (event.apoapsis_crossing) p.events.push_back({ReachEventKind::Apoapsis, "apoapsis", epoch_start, p.final_state, event.body_index, event.radius_m});

            if (c.controls.mode == ReachSearchMode2D::ContinuousBoundary) {
                const bool can_branch = c.spawning.enable_children && p.generation < c.spawning.max_generation;
                const bool start_now = !p.continuous_burn_active && should_burn_now(c, p, event, dt, rng);

                if (!p.continuous_burn_active && !start_now) {
                    const State2D step_initial_state = p.final_state;
                    p.final_state = step_state_moving(bodies_start, bodies_end, p.final_state, dt, {0.0,0.0}, c.propagation_method);
                    finish_step(std::move(p), false, step_initial_state);
                    continue;
                }

                if (!p.continuous_burn_active && start_now && can_branch) {
                    ReachPath2D coast = p;
                    const State2D coast_initial_state = coast.final_state;
                    coast.final_state = step_state_moving(bodies_start, bodies_end, coast.final_state, dt, {0.0,0.0}, c.propagation_method);
                    finish_step(std::move(coast), false, coast_initial_state);

                    const auto dirs = direction_proposals(c, region, bodies_start, p, event, c.controls.direction_samples, rng);
                    const auto accels = continuous_acceleration_proposals(c);
                    for (double a : accels) for (const Vec2& d : dirs) {
                        if (a <= 0.0) continue;
                        const double proposed_dv = std::min(p.remaining_delta_v_m_s, a * dt);
                        if (!initial_action_preserves_safe_orbit(p, proposed_dv * safe_unit(d), bodies_start, c))
                            continue;
                        ReachPath2D ch = p;
                        ch.id = next_id++;
                        ch.parent_id = p.id;
                        ch.generation = p.generation + 1;
                        ch.birth_time_s = step_start;
                        ch.continuous_burn_active = true;
                        ch.continuous_burn_start_time_s = epoch_start;
                        ch.continuous_burn_end_time_s = 1.0e300;
                        ch.continuous_thrust_direction = safe_unit(d);
                        ch.continuous_gravity_field_index = active_gravity_body(c, bodies_start, ch.final_state.r_m,
                                                                                ch.active_gravity_field_index,
                                                                                ch.reference_body_index);
                        ch.active_gravity_field_index = ch.continuous_gravity_field_index;
                        ch.continuous_orbital_direction_sign = orbital_direction_sign(
                            c, ch, bodies_start, ch.continuous_gravity_field_index, d);
                        ch.continuous_thrust_accel_m_s2 = a;
                        ch.maneuvers.push_back({epoch_start, {0.0,0.0}, 0.0, proposal_reason(event, true)});
                        ch.events.push_back({ReachEventKind::Spawn, "continuous-thrust child", epoch_start, ch.final_state, event.body_index, a});
                        const State2D child_initial_state = ch.final_state;
                        const double dv = std::min(ch.remaining_delta_v_m_s, a * dt);
                        const double actual_a = dt > 0.0 ? dv / dt : 0.0;
                        const Vec2 thrust_dir = continuous_control_direction(c, ch, bodies_start, ch.continuous_gravity_field_index);
                        ch.continuous_thrust_direction = thrust_dir;
                        ch.final_state = step_state_moving(bodies_start, bodies_end, ch.final_state, dt, actual_a * thrust_dir, c.propagation_method);
                        ch.delta_v_used_m_s += dv;
                        ch.remaining_delta_v_m_s -= dv;
                        if (ch.remaining_delta_v_m_s <= EPS) {
                            ch.continuous_burn_active = false;
                            ch.continuous_burn_end_time_s = epoch_now;
                            ch.events.push_back({ReachEventKind::FuelDepleted, "continuous Δv budget depleted", epoch_now, ch.final_state, -1, 0.0});
                        }
                        ++spawned;
                        finish_step(std::move(ch), actual_a > 0.0, child_initial_state);
                    }
                    continue;
                }

                if (!p.continuous_burn_active && start_now) {
                    const auto dirs = direction_proposals(c, region, bodies_start, p, event, c.controls.direction_samples, rng);
                    const auto accels = continuous_acceleration_proposals(c);
                    if (!dirs.empty() && !accels.empty()) {
                        const Vec2 proposed_direction = dirs[static_cast<std::size_t>(p.id) % dirs.size()];
                        const double proposed_acceleration = accels[static_cast<std::size_t>(p.id) % accels.size()];
                        const double proposed_dv = std::min(p.remaining_delta_v_m_s, proposed_acceleration * dt);
                        if (initial_action_preserves_safe_orbit(
                                p, proposed_dv * safe_unit(proposed_direction), bodies_start, c)) {
                            p.continuous_burn_active = true;
                            p.continuous_burn_start_time_s = epoch_start;
                            p.continuous_burn_end_time_s = 1.0e300;
                            p.continuous_thrust_direction = proposed_direction;
                            p.continuous_gravity_field_index = active_gravity_body(c, bodies_start, p.final_state.r_m,
                                                                                   p.active_gravity_field_index,
                                                                                   p.reference_body_index);
                            p.active_gravity_field_index = p.continuous_gravity_field_index;
                            p.continuous_orbital_direction_sign = orbital_direction_sign(
                                c, p, bodies_start, p.continuous_gravity_field_index, p.continuous_thrust_direction);
                            p.continuous_thrust_accel_m_s2 = proposed_acceleration;
                            p.maneuvers.push_back({epoch_start, {0.0,0.0}, 0.0, proposal_reason(event, true)});
                        }
                    }
                }

                if (p.continuous_burn_active) {
                    const State2D step_initial_state = p.final_state;
                    const int field = active_gravity_body(c, bodies_start, p.final_state.r_m,
                                                          p.continuous_gravity_field_index,
                                                          p.reference_body_index);
                    bool change_direction = c.controls.continuous_direction_policy == ReachContinuousDirectionPolicy2D::Unrestricted;
                    if (c.controls.continuous_direction_policy == ReachContinuousDirectionPolicy2D::ChangeOnGravityFieldEntry && field != p.continuous_gravity_field_index)
                        change_direction = true;
                    if (change_direction) {
                        const auto dirs = direction_proposals(c, region, bodies_start, p, event, c.controls.direction_samples, rng);
                        if (!dirs.empty()) {
                            p.continuous_thrust_direction = dirs[static_cast<std::size_t>(p.id + step_index) % dirs.size()];
                            p.continuous_orbital_direction_sign = orbital_direction_sign(
                                c, p, bodies_start, field, p.continuous_thrust_direction);
                        }
                        p.continuous_gravity_field_index = field;
                        p.active_gravity_field_index = field;
                    }
                    const double dv = std::min(p.remaining_delta_v_m_s, p.continuous_thrust_accel_m_s2 * dt);
                    const double actual_a = dt > 0.0 ? dv / dt : 0.0;
                    const Vec2 thrust_dir = continuous_control_direction(c, p, bodies_start, field);
                    p.continuous_thrust_direction = thrust_dir;
                    p.final_state = step_state_moving(bodies_start, bodies_end, p.final_state, dt, actual_a * thrust_dir, c.propagation_method);
                    p.delta_v_used_m_s += dv;
                    p.remaining_delta_v_m_s -= dv;
                    if (p.remaining_delta_v_m_s <= EPS) {
                        p.continuous_burn_active = false;
                        p.continuous_burn_end_time_s = epoch_now;
                        p.events.push_back({ReachEventKind::FuelDepleted, "continuous Δv budget depleted", epoch_now, p.final_state, -1, 0.0});
                    }
                    finish_step(std::move(p), actual_a > 0.0, step_initial_state);
                } else {
                    const State2D step_initial_state = p.final_state;
                    p.final_state = step_state_moving(bodies_start, bodies_end, p.final_state, dt, {0.0,0.0}, c.propagation_method);
                    finish_step(std::move(p), false, step_initial_state);
                }
                continue;
            }

            const bool burn_now = should_burn_now(c, p, event, dt, rng);
            const bool can_branch = c.spawning.enable_children && p.generation < c.spawning.max_generation;
            if (can_branch || !burn_now) {
                ReachPath2D coast = p;
                const State2D coast_initial_state = coast.final_state;
                coast.final_state = step_state_moving(bodies_start, bodies_end, coast.final_state, dt, {0.0,0.0}, c.propagation_method);
                finish_step(std::move(coast), false, coast_initial_state);
            }
            if (!burn_now) continue;

            const auto magnitudes = magnitude_proposals(c, region, p, event, rng);
            const auto directions = direction_proposals(c, region, bodies_start, p, event, c.controls.direction_samples, rng);
            if (magnitudes.empty() || directions.empty()) {
                // A proposal may be rejected by the reserve/minimum-step rules.
                // Never delete the only continuation merely because no legal
                // burn action exists at this instant.
                if (!can_branch) {
                    ReachPath2D coast = p;
                    const State2D coast_initial_state = coast.final_state;
                    coast.final_state = step_state_moving(bodies_start, bodies_end, coast.final_state, dt,
                                                          {0.0,0.0}, c.propagation_method);
                    finish_step(std::move(coast), false, coast_initial_state);
                }
                continue;
            }

            if (!can_branch) {
                ReachPath2D burned = p;
                const double dv = magnitudes[static_cast<std::size_t>(uniform(rng) * magnitudes.size()) % magnitudes.size()];
                const Vec2 dir = directions[static_cast<std::size_t>(uniform(rng) * directions.size()) % directions.size()];
                if (!initial_action_preserves_safe_orbit(burned, dv * dir, bodies_start, c)) {
                    ReachPath2D coast = p;
                    const State2D coast_initial_state = coast.final_state;
                    coast.final_state = step_state_moving(bodies_start, bodies_end, coast.final_state, dt,
                                                          {0.0, 0.0}, c.propagation_method);
                    finish_step(std::move(coast), false, coast_initial_state);
                    continue;
                }
                if (burned.samples.empty() || std::abs(burned.samples.back().time_s - epoch_start) > EPS)
                    burned.samples.push_back({epoch_start, burned.final_state, burned.remaining_delta_v_m_s, false});
                burned.final_state.v_m_s += dv * dir;
                burned.delta_v_used_m_s += dv;
                burned.remaining_delta_v_m_s -= dv;
                burned.last_burn_time_s = step_start;
                burned.maneuvers.push_back({epoch_start, dv * dir, dv, proposal_reason(event, false)});
                burned.events.push_back({ReachEventKind::Burn, "discrete burn", epoch_start, burned.final_state, event.body_index, dv});
                burned.samples.push_back({epoch_start, burned.final_state, burned.remaining_delta_v_m_s, true});
                const State2D burned_initial_state = burned.final_state;
                burned.final_state = step_state_moving(bodies_start, bodies_end, burned.final_state, dt, {0.0,0.0}, c.propagation_method);
                finish_step(std::move(burned), true, burned_initial_state);
                continue;
            }

            std::vector<std::pair<double, Vec2>> actions;
            if (c.spawning.spawn_each_delta_v_step) {
                for (double dv : magnitudes) for (const Vec2& dir : directions)
                    actions.push_back({dv, dir});
            } else {
                const int limit = std::max(1, c.spawning.children_per_spawn);
                for (int n = 0; n < limit; ++n) {
                    const double dv = magnitudes[static_cast<std::size_t>(n) % magnitudes.size()];
                    const Vec2 dir = directions[(static_cast<std::size_t>(n) +
                                                 static_cast<std::size_t>(n) / magnitudes.size()) % directions.size()];
                    actions.push_back({dv, dir});
                }
            }
            for (const auto& [dv, dir] : actions) {
                if (!initial_action_preserves_safe_orbit(p, dv * dir, bodies_start, c))
                    continue;
                ReachPath2D ch = p;
                ch.id = next_id++;
                ch.parent_id = p.id;
                ch.generation = p.generation + 1;
                ch.birth_time_s = step_start;
                ch.gap_filler = event.encounter || p.novelty >= c.pruning.novelty_state_fraction;
                if (ch.samples.empty() || std::abs(ch.samples.back().time_s - epoch_start) > EPS)
                    ch.samples.push_back({epoch_start, ch.final_state, ch.remaining_delta_v_m_s, false});
                ch.final_state.v_m_s += dv * dir;
                ch.delta_v_used_m_s += dv;
                ch.remaining_delta_v_m_s -= dv;
                ch.last_burn_time_s = step_start;
                const std::string reason = proposal_reason(event, false);
                ch.maneuvers.push_back({epoch_start, dv * dir, dv, reason});
                ch.events.push_back({ReachEventKind::Spawn, "burn child", epoch_start, ch.final_state, event.body_index, dv});
                ch.events.push_back({ReachEventKind::Burn, reason, epoch_start, ch.final_state, event.body_index, dv});
                ch.samples.push_back({epoch_start, ch.final_state, ch.remaining_delta_v_m_s, true});
                const State2D child_initial_state = ch.final_state;
                ch.final_state = step_state_moving(bodies_start, bodies_end, ch.final_state, dt, {0.0,0.0}, c.propagation_method);
                ++spawned;
                finish_step(std::move(ch), true, child_initial_state);
            }
        }

        bodies = std::move(bodies_end);
        std::unordered_map<PhaseGridCellKey2D, std::vector<ReachPath2D>, PhaseGridCellHasher2D> bins;
        for (auto& p : candidates) {
            const auto rr = region_for(c, bodies, p.final_state.r_m);
            bins[key_for(p, rr)].push_back(std::move(p));
        }
        live.clear();
        std::set<std::tuple<long long,long long,long long>> occupied_position_cells;
        for (const auto& kv : bins) occupied_position_cells.insert({kv.first.ix, kv.first.iy, kv.first.it});
        for (auto& kv : bins) {
            auto& cell_paths = kv.second;
            auto& stats = out.occupied_cells[kv.first];
            stats.count += static_cast<int>(cell_paths.size());
            bool boundary = true;
            if (c.pruning.remove_boundary_interior && c.controls.mode == ReachSearchMode2D::ContinuousBoundary) {
                const auto has = [&](long long x,long long y){return occupied_position_cells.count({x,y,kv.first.it})>0;};
                boundary = !(has(kv.first.ix+1,kv.first.iy) && has(kv.first.ix-1,kv.first.iy) && has(kv.first.ix,kv.first.iy+1) && has(kv.first.ix,kv.first.iy-1));
            }
            if (c.pruning.remove_boundary_interior && c.controls.mode == ReachSearchMode2D::ContinuousBoundary && !boundary) {
                stats.pruned += static_cast<int>(cell_paths.size());
                pruned_total += cell_paths.size();
                for (auto& path : cell_paths) {
                    path.pruned = true;
                    path.classification = "interior-boundary-pruned";
                    path.events.push_back({ReachEventKind::Pruned, "interior of reachable boundary", problem.epoch_s + elapsed, path.final_state, -1, 0.0});
                    out.terminated_paths.push_back(std::move(path));
                }
                continue;
            }
            const auto rr = region_for(c, bodies, cell_paths.front().final_state.r_m);
            density_prune_cell(cell_paths, c, rr, bodies, stats, pruned_total, live, out.terminated_paths);
        }

        if (callback && (!c.calculate_first || step_index % 10 == 0)) {
            LiveTracerFrame2D frame;
            frame.time_s = problem.epoch_s + elapsed;
            frame.progress_01 = std::min(1.0, elapsed / c.constraints.max_time_s);
            frame.stage = c.controls.mode == ReachSearchMode2D::ContinuousBoundary ? "Tracing continuous reachable boundary" : "Exploring discrete-burn reachability";
            frame.total_spawned = spawned;
            frame.total_pruned = pruned_total;
            frame.total_terminated = terminated_total;
            frame.occupied_cells = out.occupied_cells.size();
            frame.delta_v_budget_m_s = c.constraints.max_delta_v_m_s;
            frame.bodies = bodies;
            for (const auto& p : live) {
                frame.live_states.push_back(p.final_state);
                frame.live_burn_counts.push_back(static_cast<int>(p.maneuvers.size()));
                frame.live_remaining_delta_v_m_s.push_back(p.remaining_delta_v_m_s);
                frame.live_thrusting.push_back(p.thrusted_last_step);
                frame.live_thrust_accel_m_s2.push_back(p.thrusted_last_step ? p.continuous_thrust_accel_m_s2 : 0.0);
            }
            for (const auto& p : out.successful_paths) frame.success_states.push_back(p.final_state);
            callback(frame);
            out.final_live_frame = frame;
        }
        ++step_index;
    }

    for (auto& p : live) {
        update_metrics(p, c, bodies);
        p.classification = classify_reach_path(p);
        ensure_final_sample(p, problem.epoch_s);
        if (p.success) out.successful_paths.push_back(std::move(p));
        else out.near_miss_paths.push_back(std::move(p));
    }
    for (auto& p : out.terminated_paths) {
        if (p.classification == "unclassified") p.classification = classify_reach_path(p);
        ensure_final_sample(p, problem.epoch_s);
    }
    for (auto& p : out.successful_paths) ensure_final_sample(p, problem.epoch_s);
    std::sort(out.terminated_paths.begin(), out.terminated_paths.end(), near_miss_order);
    std::sort(out.near_miss_paths.begin(), out.near_miss_paths.end(), near_miss_order);
    if (c.max_saved_near_misses > 0 && out.near_miss_paths.size() > c.max_saved_near_misses) out.near_miss_paths.resize(c.max_saved_near_misses);
    std::sort(out.successful_paths.begin(), out.successful_paths.end(), near_miss_order);
    if (c.max_saved_successes > 0 && out.successful_paths.size() > c.max_saved_successes) out.successful_paths.resize(c.max_saved_successes);
    for (auto& p : out.successful_paths) p.classification = classify_reach_path(p);
    cluster_paths(out.successful_paths, out.clusters);
    out.final_live_frame.progress_01 = 1.0;
    out.final_live_frame.stage = "Complete";
    out.final_live_frame.total_spawned = spawned;
    out.final_live_frame.total_pruned = pruned_total;
    out.final_live_frame.total_terminated = terminated_total;
    out.final_live_frame.delta_v_budget_m_s = c.constraints.max_delta_v_m_s;
    out.final_live_frame.time_s = problem.epoch_s + elapsed;
    out.final_live_frame.bodies = bodies;
    return out;
}

ReachabilitySearchResult2D refine_reachability_paths(const ReachabilityProblem2D& p,
                                                      const ReachabilitySearchConfig2D& base,
                                                      const std::vector<ReachPath2D>& seeds,
                                                      int factor,
                                                      ReachLiveCallback2D callback,
                                                      const std::atomic_bool* cancel) {
    ReachabilitySearchConfig2D c = base;
    c.seed += 991;
    c.spawning.initial_tracers = std::max<std::size_t>(100, seeds.size() * 100);
    c.spawning.children_per_spawn = std::max(2, base.spawning.children_per_spawn + 1);
    for (auto& r : c.regions) {
        r.dt_s /= std::max(1, factor);
        r.position_cell_m /= std::max(1, factor);
        r.velocity_cell_m_s /= std::max(1, factor);
        r.delta_v_step_m_s /= std::max(1, factor);
        r.burn_angle_step_deg /= std::max(1, factor);
    }
    ReachabilityProblem2D q = p;
    if (!seeds.empty()) q.initial_state = seeds.front().samples.empty() ? seeds.front().final_state : seeds.front().samples.front().state;
    auto out = run_reachability_search(q, c, callback, cancel);
    for (auto& x : out.successful_paths) x.refinement_source = "refined x" + std::to_string(factor);
    for (auto& x : out.near_miss_paths) x.refinement_source = "refined x" + std::to_string(factor);
    return out;
}

std::vector<ReachPath2D> nearby_paths(const ReachPath2D& reference,
                                      const std::vector<ReachPath2D>& all,
                                      double radius,
                                      std::size_t limit) {
    std::vector<std::pair<double, const ReachPath2D*>> candidates;
    for (const auto& p : all) {
        const double d = norm(p.final_state.r_m - reference.final_state.r_m) / 1e6 +
                         norm(p.final_state.v_m_s - reference.final_state.v_m_s) / 100.0 +
                         std::abs(p.time_s - reference.time_s) / 3600.0;
        if (d <= radius) candidates.push_back({d, &p});
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<ReachPath2D> out;
    for (std::size_t i = 0; i < std::min(limit, candidates.size()); ++i) out.push_back(*candidates[i].second);
    return out;
}

std::string reach_event_kind_name(ReachEventKind kind) {
    switch (kind) {
        case ReachEventKind::Burn: return "burn";
        case ReachEventKind::Periapsis: return "periapsis";
        case ReachEventKind::Apoapsis: return "apoapsis";
        case ReachEventKind::TargetHit: return "target";
        case ReachEventKind::CloseApproach: return "approach";
        case ReachEventKind::Impact: return "impact";
        case ReachEventKind::FuelDepleted: return "fuel";
        case ReachEventKind::ConstraintViolation: return "constraint";
        case ReachEventKind::Spawn: return "spawn";
        case ReachEventKind::Pruned: return "pruned";
    }
    return "event";
}

std::string classify_reach_path(const ReachPath2D& p) {
    if (p.success) return p.maneuvers.empty() ? "ballistic success" : (p.maneuvers.size() == 1 ? "single-burn success" : "multi-burn success");
    if (p.energy_locked) return "energy-locked";
    if (p.pruned) return "pruned";
    if (p.miss_distance_m < 1e7) return "near miss";
    return "exploratory";
}

} // namespace meridian
