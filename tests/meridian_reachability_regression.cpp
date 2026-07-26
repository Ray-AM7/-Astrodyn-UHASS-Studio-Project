#include "meridian/Presets.hpp"
#include "meridian/reachability/reachability.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace meridian;

static int findObject(const Universe& u, SpaceObjectKind kind) {
    for (int i=0;i<(int)u.objects().size();++i) if (u.objects()[i]->kind()==kind) return i;
    return -1;
}
static int reachBodyIndexByName(const ReachabilityProblem2D& p, const std::string& name) {
    for (int i=0;i<(int)p.bodies.size();++i) if (p.bodies[i].name==name) return i;
    return -1;
}
static double osculatingPeriapsis(const State2D& state, const ReachBody2D& body) {
    const Vec2 r = state.r_m - body.state.r_m;
    const Vec2 v = state.v_m_s - body.state.v_m_s;
    const double radius = norm(r);
    const double h = r.x * v.y - r.y * v.x;
    if (std::abs(h) < 1e-12) return dot(r,v) >= 0.0 ? radius : 0.0;
    const Vec2 evec = (((norm2(v) - body.mu_m3_s2 / radius) * r) - dot(r,v) * v) / body.mu_m3_s2;
    const double p = h*h/body.mu_m3_s2;
    return p/(1.0+norm(evec));
}
static ReachabilitySearchConfig2D baseConfig(int earthIndex) {
    ReachabilitySearchConfig2D c;
    c.seed=7;
    c.tracer_reference_body_index=earthIndex;
    c.spawning.initial_tracers=64;
    c.spawning.selected_position_variation_m=0.0;
    c.spawning.selected_velocity_variation_m_s=0.0;
    c.spawning.full_orbit_velocity_variation_m_s=0.0;
    c.spawning.enable_children=false;
    c.constraints.max_time_s=1200.0;
    c.constraints.max_delta_v_m_s=0.0;
    c.constraints.max_burns=0;
    c.constraints.target.position_m={1e15,1e15};
    c.constraints.target.position_tolerance_m=1.0;
    c.pruning.mode=ReachPruneMode2D::None;
    c.calculate_first=false;
    ReachRegionResolution2D g;
    g.kind=ReachRegionKind2D::Global; g.dt_s=20.0; g.position_cell_m=1e6; g.velocity_cell_m_s=50; g.time_cell_s=60; g.delta_v_step_m_s=20; g.burn_angle_step_deg=30; g.refinement_radius_m=1e12;
    ReachRegionResolution2D l=g; l.kind=ReachRegionKind2D::LocalBody; l.dt_s=10.0; l.refinement_radius_m=1e8;
    ReachRegionResolution2D e=l; e.kind=ReachRegionKind2D::Encounter; e.dt_s=5.0; e.refinement_radius_m=2e7;
    c.regions={g,l,e};
    return c;
}
int main(){
    Universe u; loadEarthMoonPreset(u);
    int sc=findObject(u,SpaceObjectKind::SpaceCraft); assert(sc>=0);
    auto p=make_reachability_problem_from_universe(u,sc);
    int earth=reachBodyIndexByName(p,"Earth"); assert(earth>=0);

    {
        auto c=baseConfig(earth);
        c.spawning.initial_mode=ReachInitialSpawnMode2D::SelectedState;
        auto r=run_reachability_search(p,c);
        const std::size_t total=r.successful_paths.size()+r.near_miss_paths.size()+r.terminated_paths.size();
        assert(total==c.spawning.initial_tracers);
        assert(r.final_live_frame.total_pruned==0);
        assert(r.terminated_paths.empty());
        for(const auto& path:r.near_miss_paths){
            assert(path.samples.size()>=2);
            assert(path.delta_v_used_m_s==0.0);
        }
    }
    {
        auto c=baseConfig(earth);
        c.spawning.initial_mode=ReachInitialSpawnMode2D::FullReferenceOrbit;
        auto r=run_reachability_search(p,c);
        const std::size_t total=r.successful_paths.size()+r.near_miss_paths.size()+r.terminated_paths.size();
        assert(total==c.spawning.initial_tracers);
        assert(r.final_live_frame.total_pruned==0);
        assert(r.terminated_paths.empty());
        const auto& earthEnd=r.final_live_frame.bodies.empty()?p.bodies[earth]:r.final_live_frame.bodies[earth];
        for(const auto& path:r.near_miss_paths){
            const double d=norm(path.final_state.r_m-earthEnd.state.r_m);
            assert(d>6.2e6 && d<9.2e6);
            assert(path.delta_v_used_m_s==0.0);
        }
    }

    {
        auto c=baseConfig(earth);
        c.spawning.initial_mode=ReachInitialSpawnMode2D::SelectedState;
        c.constraints.max_time_s=1800.0;
        c.constraints.max_delta_v_m_s=400.0;
        c.constraints.max_burns=2;
        c.controls.burn_attempt_probability=1.0;
        c.spawning.auto_reduce_local_burn_step=false;
        c.regions[0].delta_v_step_m_s=200.0;
        c.regions[1].delta_v_step_m_s=200.0;
        c.regions[2].delta_v_step_m_s=200.0;
        auto r=run_reachability_search(p,c);
        const std::size_t total=r.successful_paths.size()+r.near_miss_paths.size()+r.terminated_paths.size();
        assert(total==c.spawning.initial_tracers);
        assert(r.final_live_frame.total_pruned==0);
        assert(std::abs(r.final_live_frame.delta_v_budget_m_s - 400.0) < 1.0e-9);
        const auto& earthEnd=r.final_live_frame.bodies[earth];
        for(const auto& path:r.near_miss_paths){
            assert(path.delta_v_used_m_s<=400.0+1e-9);
            const Vec2 rr=path.final_state.r_m-earthEnd.state.r_m;
            const Vec2 vv=path.final_state.v_m_s-earthEnd.state.v_m_s;
            const double eps=0.5*norm2(vv)-earthEnd.mu_m3_s2/norm(rr);
            assert(eps<0.0);
        }
    }
    {
        auto bad=p;
        bad.initial_state.r_m=p.bodies[earth].state.r_m+Vec2{7e6,0};
        bad.initial_state.v_m_s=p.bodies[earth].state.v_m_s+Vec2{0,12000};
        auto c=baseConfig(earth);c.spawning.initial_mode=ReachInitialSpawnMode2D::FullReferenceOrbit;
        bool threw=false;try{(void)run_reachability_search(bad,c);}catch(const std::runtime_error&){threw=true;}
        assert(threw);
    }
    {
        // A coarse step crosses the moving target's tolerance shell before it
        // reaches the physical surface. Success must be recorded at the shell,
        // even though the endpoint of the step lies inside the body.
        ReachabilityProblem2D movingTarget;
        movingTarget.epoch_s = 0.0;
        ReachBody2D moon;
        moon.name = "Moving Moon test body";
        moon.radius_m = 1000.0;
        moon.state = {{0.0, 0.0}, {10.0, 0.0}, 1.0};
        moon.fixed = false;
        moon.gravity_enabled = false;
        moon.affected_by_gravity = false;
        moon.collision_enabled = true;
        movingTarget.bodies.push_back(moon);
        movingTarget.initial_state = {{4000.0, 0.0}, {-90.0, 0.0}, 1.0};

        ReachabilitySearchConfig2D c;
        c.seed = 1;
        c.spawning.initial_mode = ReachInitialSpawnMode2D::SelectedState;
        c.spawning.initial_tracers = 1;
        c.spawning.enable_children = false;
        c.constraints.max_time_s = 40.0;
        c.constraints.max_delta_v_m_s = 0.0;
        c.constraints.max_burns = 0;
        c.constraints.target.frame = ReachTargetFrame2D::TargetBodyRelative;
        c.constraints.target.distance_origin = ReachTargetDistanceOrigin2D::BodySurface;
        c.constraints.target.target_body_index = 0;
        c.constraints.target.position_m = {0.0, 0.0};
        c.constraints.target.velocity_m_s = {0.0, 0.0};
        c.constraints.target.position_tolerance_m = 1000.0;
        c.constraints.target.require_velocity = false;
        c.pruning.mode = ReachPruneMode2D::None;
        c.pruning.enable_density_evaluation = false;
        c.pruning.remove_duplicates = false;
        c.pruning.remove_energy_locked = false;
        c.pruning.remove_boundary_interior = false;
        c.pruning.terminate_on_impact = true;
        c.pruning.terminate_on_target_hit = true;
        ReachRegionResolution2D g;
        g.kind = ReachRegionKind2D::Global;
        g.dt_s = 40.0;
        g.position_cell_m = 1000.0;
        g.velocity_cell_m_s = 100.0;
        g.time_cell_s = 40.0;
        g.delta_v_step_m_s = 10.0;
        g.refinement_radius_m = 1.0e12;
        c.regions = {g};

        auto r = run_reachability_search(movingTarget, c);
        assert(r.successful_paths.size() == 1);
        assert(r.terminated_paths.empty());
        assert(std::abs(r.successful_paths.front().time_s - 20.0) < 1.0e-6);
        assert(std::abs(r.successful_paths.front().miss_distance_m - 1000.0) < 1.0e-6);
        assert(r.successful_paths.front().success);

        c.constraints.target.require_velocity = true;
        c.constraints.target.velocity_tolerance_m_s = 50.0;
        auto velocityRejected = run_reachability_search(movingTarget, c);
        assert(velocityRejected.successful_paths.empty());
        assert(velocityRejected.terminated_paths.size() == 1);
        assert(velocityRejected.terminated_paths.front().classification == "impact");

        c.constraints.target.require_velocity = false;
        c.constraints.target.distance_origin = ReachTargetDistanceOrigin2D::CenterOfGravity;
        c.constraints.target.position_tolerance_m = 1500.0;
        auto centerRelative = run_reachability_search(movingTarget, c);
        assert(centerRelative.successful_paths.size() == 1);
        assert(std::abs(centerRelative.successful_paths.front().time_s - 25.0) < 1.0e-6);
        assert(std::abs(centerRelative.successful_paths.front().miss_distance_m - 1500.0) < 1.0e-6);
    }

    {
        // Large initial-condition dispersions and first-step burn branches may
        // escape, but must not create an osculating conic that intersects the
        // central body when the source begins on a safe LEO.
        auto c = baseConfig(earth);
        c.spawning.initial_mode = ReachInitialSpawnMode2D::SelectedState;
        c.spawning.initial_tracers = 128;
        c.spawning.selected_velocity_variation_m_s = 3500.0;
        c.constraints.max_time_s = 1.0;
        c.regions[0].dt_s = c.regions[1].dt_s = c.regions[2].dt_s = 1.0;
        auto dispersed = run_reachability_search(p, c);
        const auto& startEarth = p.bodies[earth];
        for (const auto& path : dispersed.near_miss_paths) {
            assert(!path.samples.empty());
            assert(osculatingPeriapsis(path.samples.front().state, startEarth) > startEarth.radius_m);
        }

        c.spawning.initial_tracers = 1;
        c.spawning.selected_velocity_variation_m_s = 0.0;
        c.spawning.enable_children = true;
        c.spawning.spawn_each_delta_v_step = true;
        c.constraints.max_delta_v_m_s = 2000.0;
        c.constraints.max_burns = 1;
        c.controls.burn_attempt_probability = 1.0;
        c.controls.non_event_delta_v_reserve_fraction = 0.0;
        c.controls.non_event_max_burn_fraction = 1.0;
        c.controls.direction_mode = ReachDirectionMode2D::AnyDirections;
        c.controls.direction_samples = 16;
        c.regions[0].delta_v_step_m_s = c.regions[1].delta_v_step_m_s = c.regions[2].delta_v_step_m_s = 2000.0;
        auto burned = run_reachability_search(p, c);
        assert(burned.terminated_paths.empty());
        for (const auto& path : burned.near_miss_paths) {
            const auto burn_sample = std::find_if(path.samples.begin(), path.samples.end(),
                                                  [](const ReachSample2D& sample) { return sample.thrusting; });
            const State2D& post_action = burn_sample == path.samples.end()
                ? path.samples.front().state : burn_sample->state;
            assert(osculatingPeriapsis(post_action, startEarth) > startEarth.radius_m);
        }
    }

    {
        // Continuous prograde/retrograde are orbital commands, not inertially
        // frozen vectors. Prograde must add central-body orbital energy and
        // retrograde must remove it while the vehicle moves around the orbit.
        ReachabilityProblem2D simple;
        ReachBody2D central;
        central.name = "Fixed Earth";
        central.mu_m3_s2 = 3.986004418e14;
        central.radius_m = 6.371e6;
        central.state = {{0.0, 0.0}, {0.0, 0.0}, 5.972e24};
        central.fixed = true;
        central.gravity_enabled = true;
        central.affected_by_gravity = false;
        central.collision_enabled = true;
        simple.bodies.push_back(central);
        const double r0 = 7.0e6;
        const double vc = std::sqrt(central.mu_m3_s2 / r0);
        simple.initial_state = {{r0, 0.0}, {0.0, vc}, 1000.0};
        simple.central_body_hint_index = 0;

        auto runDirectional = [&](bool prograde) {
            ReachabilitySearchConfig2D c;
            c.seed = 9;
            c.tracer_reference_body_index = 0;
            c.spawning.initial_tracers = 1;
            c.spawning.enable_children = false;
            c.spawning.selected_position_variation_m = 0.0;
            c.spawning.selected_velocity_variation_m_s = 0.0;
            c.constraints.max_time_s = 1200.0;
            c.constraints.max_delta_v_m_s = 100.0;
            c.constraints.max_burns = 1;
            c.constraints.target.position_m = {1.0e15, 1.0e15};
            c.constraints.target.position_tolerance_m = 1.0;
            c.controls.mode = ReachSearchMode2D::ContinuousBoundary;
            c.controls.bias_mode = ReachBiasMode2D::None;
            c.controls.burn_attempt_probability = 1.0;
            c.controls.direction_mode = ReachDirectionMode2D::ProgradeRetrogradeOnly;
            c.controls.allow_prograde = prograde;
            c.controls.allow_retrograde = !prograde;
            c.controls.lock_continuous_acceleration = true;
            c.controls.continuous_thrust_accel_m_s2 = 0.1;
            c.controls.continuous_direction_policy = ReachContinuousDirectionPolicy2D::LockInitialDirection;
            c.pruning.mode = ReachPruneMode2D::None;
            c.pruning.enable_density_evaluation = false;
            c.pruning.remove_boundary_interior = false;
            ReachRegionResolution2D region;
            region.kind = ReachRegionKind2D::Global;
            region.dt_s = 2.0;
            region.position_cell_m = 1.0e6;
            region.velocity_cell_m_s = 10.0;
            region.delta_v_step_m_s = 10.0;
            region.refinement_radius_m = 1.0e12;
            c.regions = {region};
            auto result = run_reachability_search(simple, c);
            assert(result.near_miss_paths.size() + result.terminated_paths.size() + result.successful_paths.size() == 1);
            if (!result.near_miss_paths.empty()) return result.near_miss_paths.front();
            if (!result.successful_paths.empty()) return result.successful_paths.front();
            return result.terminated_paths.front();
        };
        const auto pro = runDirectional(true);
        const auto retro = runDirectional(false);
        auto energy = [&](const State2D& state) {
            return 0.5 * norm2(state.v_m_s) - central.mu_m3_s2 / norm(state.r_m);
        };
        const double initial = energy(simple.initial_state);
        assert(energy(pro.final_state) > initial);
        assert(energy(retro.final_state) < initial);
        assert(pro.delta_v_used_m_s > 90.0 && pro.delta_v_used_m_s <= 100.0 + 1e-9);
        assert(retro.delta_v_used_m_s > 90.0 && retro.delta_v_used_m_s <= 100.0 + 1e-9);
    }

    {
        // Selected-state seed variations are explicit bounded controls.
        auto c = baseConfig(earth);
        c.spawning.initial_mode = ReachInitialSpawnMode2D::SelectedState;
        c.spawning.initial_tracers = 32;
        c.spawning.selected_position_variation_m = 100.0;
        c.spawning.selected_velocity_variation_m_s = 20.0;
        c.constraints.max_time_s = 1.0;
        c.regions[0].dt_s = c.regions[1].dt_s = c.regions[2].dt_s = 1.0;
        auto r = run_reachability_search(p, c);
        double max_dr = 0.0, max_dv = 0.0;
        for (const auto& path : r.near_miss_paths) {
            assert(!path.samples.empty());
            max_dr = std::max(max_dr, norm(path.samples.front().state.r_m - p.initial_state.r_m));
            max_dv = std::max(max_dv, norm(path.samples.front().state.v_m_s - p.initial_state.v_m_s));
        }
        assert(max_dr > 50.0 && max_dr <= 100.0 + 1e-9);
        assert(max_dv > 10.0 && max_dv <= 20.0 + 1e-9);
    }

    {
        // Random/non-event proposals preserve the configured later-use reserve,
        // while a real periapsis window may intentionally spend through it.
        ReachabilityProblem2D simple;
        ReachBody2D central;
        central.name = "Fixed Earth reserve test";
        central.mu_m3_s2 = 3.986004418e14;
        central.radius_m = 6.371e6;
        central.state = {{0.0, 0.0}, {0.0, 0.0}, 5.972e24};
        central.fixed = true;
        central.gravity_enabled = true;
        central.affected_by_gravity = false;
        central.collision_enabled = true;
        simple.bodies = {central};
        const double r0 = 7.0e6;
        simple.initial_state = {{r0, 0.0}, {0.0, std::sqrt(central.mu_m3_s2 / r0)}, 1000.0};

        ReachabilitySearchConfig2D c;
        c.seed = 11;
        c.tracer_reference_body_index = 0;
        c.spawning.initial_tracers = 1;
        c.spawning.enable_children = false;
        c.spawning.selected_position_variation_m = 0.0;
        c.spawning.selected_velocity_variation_m_s = 0.0;
        c.constraints.max_time_s = 20.0;
        c.constraints.max_delta_v_m_s = 1000.0;
        c.constraints.max_burns = 20;
        c.constraints.target.position_m = {1e15, 1e15};
        c.constraints.target.position_tolerance_m = 1.0;
        c.controls.mode = ReachSearchMode2D::DiscreteBurns;
        c.controls.bias_mode = ReachBiasMode2D::None;
        c.controls.burn_attempt_probability = 1.0;
        c.controls.burn_cooldown_s = 0.0;
        c.controls.non_event_delta_v_reserve_fraction = 0.50;
        c.controls.non_event_max_burn_fraction = 0.10;
        c.controls.direction_mode = ReachDirectionMode2D::ProgradeRetrogradeOnly;
        c.controls.allow_prograde = true;
        c.controls.allow_retrograde = false;
        c.pruning.mode = ReachPruneMode2D::None;
        c.pruning.enable_density_evaluation = false;
        ReachRegionResolution2D region;
        region.kind = ReachRegionKind2D::Global;
        region.dt_s = 2.0;
        region.position_cell_m = 1e6;
        region.velocity_cell_m_s = 100.0;
        region.delta_v_step_m_s = 100.0;
        region.refinement_radius_m = 1e12;
        c.regions = {region};
        auto randomRun = run_reachability_search(simple, c);
        assert(randomRun.near_miss_paths.size() == 1);
        assert(randomRun.near_miss_paths.front().remaining_delta_v_m_s >= 500.0 - 1e-9);
        assert(randomRun.near_miss_paths.front().delta_v_used_m_s <= 500.0 + 1e-9);

        simple.initial_state.v_m_s = {0.0, 9000.0}; // periapsis of an eccentric bound orbit
        c.seed = 12;
        c.constraints.max_time_s = 2.0;
        c.constraints.max_burns = 1;
        c.controls.bias_mode = ReachBiasMode2D::OrbitalEvents;
        c.controls.burn_attempt_probability = 0.0;
        c.controls.event_guidance_strength = 1.0;
        c.controls.non_event_delta_v_reserve_fraction = 0.90;
        c.controls.non_event_max_burn_fraction = 0.05;
        region.delta_v_step_m_s = 500.0;
        c.regions = {region};
        auto eventRun = run_reachability_search(simple, c);
        assert(eventRun.near_miss_paths.size() == 1);
        assert(eventRun.near_miss_paths.front().delta_v_used_m_s >= 500.0 - 1e-9);
    }


    {
        // Event proposal probability must ramp smoothly toward an apsis rather
        // than switching on as one binary window. With the same orbit, seed,
        // and timestep, a periapsis population should propose substantially
        // more burns than a population halfway between the apsides.
        ReachabilityProblem2D orbit;
        ReachBody2D central;
        central.name = "Event-ramp Earth";
        central.mu_m3_s2 = 3.986004418e14;
        central.radius_m = 6.371e6;
        central.state = {{0.0, 0.0}, {0.0, 0.0}, 5.972e24};
        central.fixed = true;
        central.gravity_enabled = true;
        central.affected_by_gravity = false;
        central.collision_enabled = true;
        orbit.bodies = {central};
        orbit.central_body_hint_index = 0;

        const double rp = 7.0e6;
        const double ra = 14.0e6;
        const double a = 0.5 * (rp + ra);
        const double ecc = (ra - rp) / (ra + rp);
        const double semilatus = a * (1.0 - ecc * ecc);
        const double speed_scale = std::sqrt(central.mu_m3_s2 / semilatus);

        ReachabilitySearchConfig2D c;
        c.seed = 1234;
        c.tracer_reference_body_index = 0;
        c.spawning.initial_mode = ReachInitialSpawnMode2D::SelectedState;
        c.spawning.initial_tracers = 2000;
        c.spawning.enable_children = false;
        c.spawning.selected_position_variation_m = 0.0;
        c.spawning.selected_velocity_variation_m_s = 0.0;
        c.constraints.max_time_s = 60.0;
        c.constraints.max_delta_v_m_s = 100.0;
        c.constraints.max_burns = 1;
        c.constraints.target.position_m = {1.0e15, 1.0e15};
        c.constraints.target.position_tolerance_m = 1.0;
        c.controls.mode = ReachSearchMode2D::DiscreteBurns;
        c.controls.bias_mode = ReachBiasMode2D::OrbitalEvents;
        c.controls.burn_attempt_probability = 0.0;
        c.controls.event_guidance_strength = 0.70;
        c.controls.burn_cooldown_s = 0.0;
        c.controls.non_event_delta_v_reserve_fraction = 0.0;
        c.controls.non_event_max_burn_fraction = 1.0;
        c.controls.direction_mode = ReachDirectionMode2D::ProgradeRetrogradeOnly;
        c.controls.allow_prograde = true;
        c.controls.allow_retrograde = false;
        c.pruning.mode = ReachPruneMode2D::None;
        c.pruning.enable_density_evaluation = false;
        c.pruning.remove_duplicates = false;
        c.pruning.remove_energy_locked = false;
        c.pruning.remove_boundary_interior = false;
        c.pruning.terminate_on_impact = false;
        ReachRegionResolution2D region;
        region.kind = ReachRegionKind2D::Global;
        region.dt_s = 60.0;
        region.position_cell_m = 1.0e6;
        region.velocity_cell_m_s = 100.0;
        region.delta_v_step_m_s = 100.0;
        region.refinement_radius_m = 1.0e12;
        c.regions = {region};

        auto countBurns = [&](State2D initial) {
            orbit.initial_state = initial;
            const auto result = run_reachability_search(orbit, c);
            std::size_t burns = 0;
            const auto count = [&](const std::vector<ReachPath2D>& paths) {
                for (const auto& path : paths) if (!path.maneuvers.empty()) ++burns;
            };
            count(result.successful_paths);
            count(result.near_miss_paths);
            count(result.terminated_paths);
            return burns;
        };

        const State2D atPeriapsis{{rp, 0.0},
            {0.0, std::sqrt(central.mu_m3_s2 * (2.0 / rp - 1.0 / a))}, 1000.0};
        const double middleRadius = 0.5 * (rp + ra);
        const double cosf = (semilatus / middleRadius - 1.0) / ecc;
        const double sinf = std::sqrt(std::max(0.0, 1.0 - cosf * cosf));
        const State2D betweenApsides{{middleRadius * cosf, middleRadius * sinf},
            {-speed_scale * sinf, speed_scale * (ecc + cosf)}, 1000.0};

        const std::size_t periBurns = countBurns(atPeriapsis);
        const std::size_t middleBurns = countBurns(betweenApsides);
        assert(periBurns > 0);
        assert(middleBurns > 0);
        assert(periBurns > 3 * middleBurns);

        // Event guidance must be an additive increase above the user-selected
        // base process, never a replacement that can lower it toward zero.
        c.controls.burn_attempt_probability = 0.70;
        c.controls.bias_mode = ReachBiasMode2D::None;
        c.controls.event_guidance_strength = 0.0;
        const std::size_t baseOnlyBurns = countBurns(betweenApsides);
        c.controls.bias_mode = ReachBiasMode2D::OrbitalEvents;
        c.controls.event_guidance_strength = 0.70;
        const std::size_t basePlusEventBurns = countBurns(betweenApsides);
        assert(baseOnlyBurns > 0);
        assert(basePlusEventBurns >= baseOnlyBurns);
    }


    {
        // Replay samples must remain on one absolute global-time axis even
        // when the search begins after t=0. A mixed elapsed-time final sample
        // makes the Trajectory Viewer interpolation jump backward or fail.
        ReachabilityProblem2D delayed;
        delayed.epoch_s = 1000.0;
        delayed.initial_state = {{10.0, 20.0}, {2.0, -1.0}, 1.0};

        ReachabilitySearchConfig2D c;
        c.seed = 99;
        c.start_time_s = 5000.0;
        c.spawning.initial_mode = ReachInitialSpawnMode2D::SelectedState;
        c.spawning.initial_tracers = 1;
        c.spawning.enable_children = false;
        c.spawning.selected_position_variation_m = 0.0;
        c.spawning.selected_velocity_variation_m_s = 0.0;
        c.constraints.max_time_s = 120.0;
        c.constraints.max_delta_v_m_s = 0.0;
        c.constraints.max_burns = 0;
        c.constraints.target.position_m = {1.0e15, 1.0e15};
        c.constraints.target.position_tolerance_m = 1.0;
        c.pruning.mode = ReachPruneMode2D::None;
        c.pruning.enable_density_evaluation = false;
        c.pruning.remove_duplicates = false;
        c.pruning.remove_energy_locked = false;
        c.pruning.remove_boundary_interior = false;
        c.pruning.terminate_on_impact = false;
        ReachRegionResolution2D region;
        region.kind = ReachRegionKind2D::Global;
        region.dt_s = 30.0;
        region.position_cell_m = 1000.0;
        region.velocity_cell_m_s = 10.0;
        region.time_cell_s = 30.0;
        region.delta_v_step_m_s = 1.0;
        region.refinement_radius_m = 1.0e12;
        c.regions = {region};

        const auto result = run_reachability_search(delayed, c);
        assert(result.near_miss_paths.size() == 1);
        const auto& path = result.near_miss_paths.front();
        assert(path.samples.size() >= 2);
        assert(std::abs(path.samples.front().time_s - c.start_time_s) < 1.0e-9);
        for (std::size_t i = 1; i < path.samples.size(); ++i)
            assert(path.samples[i].time_s + 1.0e-9 >= path.samples[i - 1].time_s);
        assert(std::abs(path.samples.back().time_s - (c.start_time_s + path.time_s)) < 1.0e-9);
    }

    std::cout<<"spawn regression ok\n";
}
