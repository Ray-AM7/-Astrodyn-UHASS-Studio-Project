#pragma once

#include "astrodyn/Universe.hpp"
#include "astrodyn/astro.hpp"
#include "astrodyn/state.hpp"
#include "astrodyn/vec2.hpp"
#include "astrodyn/reachability/search_results.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

namespace astrodyn {

struct ReachBody2D {
    std::string name;
    double mu_m3_s2 = 0.0;
    double radius_m = 0.0;
    State2D state;
    bool fixed = false;
    bool gravity_enabled = true;

    // Optional precomputed ephemeris used by reachability searches so moving
    // bodies such as the Moon bend tracers at the same place the GUI draws
    // them. If empty, body_position_at falls back to fixed/linear motion.
    std::vector<State2D> ephemeris_states;
    double ephemeris_dt_s = 0.0;
};

struct ReachWaypoint2D {
    std::string name = "Waypoint";
    Vec2 position_m{0.0, 0.0};
    Vec2 velocity_m_s{0.0, 0.0};
    double position_tolerance_m = 1.0e6;
    double velocity_tolerance_m_s = 1.0e9;
    bool require_velocity = false;
    bool required = false;
};

struct ReachFlybyConstraint2D {
    bool enabled = false;
    int body_index = -1;
    double max_radius_m = 50.0e6;
    double min_altitude_m = 0.0;
};

struct ReachTargetConstraint2D {
    Vec2 position_m{0.0, 0.0};
    Vec2 velocity_m_s{0.0, 0.0};
    double position_tolerance_m = 1.0e6;
    double velocity_tolerance_m_s = 1.0e3;
    bool require_velocity = false;

    // If these are >= 0, GUI-entered target position/velocity are interpreted
    // relative to the selected reference body's current inertial state. This
    // lets the user say, for example, "arrive 0 km from the Moon with 50 m/s
    // Moon-relative velocity" while still propagating in inertial coordinates.
    int position_reference_body_index = -1;
    int velocity_reference_body_index = -1;
};

struct ReachConstraints2D {
    ReachTargetConstraint2D target;
    std::vector<ReachWaypoint2D> waypoints;
    ReachFlybyConstraint2D required_flyby;
    double max_time_s = 3.0 * 86400.0;
    double max_delta_v_m_s = 3200.0;
    double min_altitude_m = 0.0;
    double propellant_reserve_kg = 0.0;
    bool require_temporary_capture = false;
    int temporary_capture_body_index = -1;
    int min_capture_revolutions = 1;

    // Once a ray first enters the target window, keep propagating it for this
    // long before adding it to ranked routes. That makes playback show whether
    // the approach becomes a flyby, safe pass, capture-like loop, or impact,
    // instead of stopping visually at the edge of a wide tolerance sphere.
    double post_target_analysis_time_s = 6.0 * 3600.0;
};

enum class ReachControlMode2D {
    CoastOnly,
    ImpulsiveSpray,
    ContinuousThrust,
    MixedImpulseAndContinuous
};

// Continuous-thrust packets inside the spray engine. This keeps one general
// non-continuous/random tracer engine, but lets its thrust episodes range from
// short finite arcs to long nearly-continuous burns.
enum class ReachThrustArcMode2D {
    RandomFiniteArcs,
    LongFiniteArcs,
    FullContinuous,
    PulseTrain // hidden legacy mode; not exposed in the simplified GUI
};

// How burn timing/direction uses orbital-energy opportunities. This replaces
// the overloaded "Oberth" checkbox with clearer wording: burns can be fully
// random, biased toward periapsis/apoapsis/deep-well opportunities, or only
// allowed at those orbital-energy opportunities.
enum class ReachOrbitalEnergyBurnMode2D {
    None,
    OrbitalEnergyBiased,
    OrbitalEnergyOnly
};

// Coordinate frame used before binning a tracer into the sparse phase grid.
// This is important because "same state" should usually mean same state
// relative to the mission context, such as relative to Earth, Moon, a target,
// or the rotating Earth-Moon line.
enum class ReachPhaseGridFrameMode2D {
    Inertial,
    BodyRelativeInertial,
    BodyPairRotating
};

struct ReachPhaseGridFrame2D {
    ReachPhaseGridFrameMode2D mode = ReachPhaseGridFrameMode2D::Inertial;
    int primary_body_index = -1;
    int secondary_body_index = -1;
};

struct ReachLegPhaseFrame2D {
    std::string name = "leg";
    double start_time_s = 0.0;
    double end_time_s = 1.0e300;
    ReachPhaseGridFrame2D frame;
};

// Lightweight engine-profile scaffold. Today the spray engine uses equivalent
// acceleration / delta-v packet values, but this gives the future GNC layer a
// place to import real thrust curves and select which engines fire.
struct ReachEngineProfile2D {
    std::string name = "generic engine";
    bool enabled = true;
    double continuous_accel_m_s2 = 0.0;
    double max_impulse_packet_m_s = 0.0;
    double isp_s = 0.0;
    double duty_cycle = 1.0;
    double min_burn_s = 1.0;
    double max_burn_s = 3600.0;
};

// How live tracers are culled while the search is still running.
// This is intentionally separate from final route ranking. Final ranking sorts
// successful paths after the fact; pruning changes which paths survive long
// enough to become candidates.
enum class ReachPruningMode2D {
    // Brain-Truffle-style raw sparse-grid limiter: keep up to N tracers per
    // 4D phase-space cell, without target-score bias. This is the default for
    // non-continuous/random spray exploration.
    RawDensity,

    // If two tracers are dynamically similar, prefer the one with more future
    // maneuver authority left, then less elapsed time.
    ResourceDominance,

    // Approximate the continuous-firing boundary-tracing experiment from the
    // video: keep the expanding frontier of a continuous-thrust reachable blob
    // and prune interior samples in coarse sectors. This is a practical sparse
    // boundary approximation, not dense PDE probability transport.
    ContinuousBoundary,

    // Let the user's top final-ranking priority choose the pruning behavior.
    // If time/speed is the top priority and continuous thrust is available,
    // this automatically uses boundary tracing. Otherwise it falls back to
    // density/resource-style pruning so ranking remains post-search.
    PriorityAwareAuto,

    // Old mission-search behavior: target-oriented score while pruning. Useful
    // for fast route finding, but too biased for raw reachability discovery.
    MissionScore
};

// How the initial tracer cloud is generated. Brain Truffle uses different
// launch sets depending on the question: sometimes one current spacecraft,
// sometimes a low orbit "everywhere at once", and sometimes rings of launch
// energy/fire strength. These modes let the GUI expose that explicitly.
enum class ReachInitialSetMode2D {
    CurrentStateCloud,
    OrbitEverywhere,
    OrbitEverywhereWithVelocitySpread,
    DeltaVRingsFromCurrentState
};

// What the search is trying to find. These are hard filters/seed modes,
// separate from soft physics biases.
enum class ReachSearchFocus2D {
    BroadDiscovery,
    RequireFlybyOnly,
    BallisticCaptureOnly,
    GatewayManifoldOnly,
    LambertSeeded,
    ExploreNearbySelectedRoute
};

// Modular route ranking. The order of criteria in rank_criteria is the
// user's priority order; more can be added later without changing the engine.
enum class ReachRankMetric2D {
    MissDistance,
    ArrivalRelativeSpeed,
    DeltaVUsed,
    PropellantUsed,
    TimeOfFlight,
    BurnCount,
    FlybyCount,
    CloseApproachCount,
    TemporaryCaptureCount,
    GatewayRegionCount
};

struct ReachRankCriterion2D {
    ReachRankMetric2D metric = ReachRankMetric2D::MissDistance;
    bool ascending = true;
    double weight = 1.0;
};

struct ReachRouteSeedManeuver2D {
    double time_s = 0.0;
    Vec2 delta_v_m_s{0.0, 0.0};
    double magnitude_m_s = 0.0;
};

struct ReachRouteRefinement2D {
    bool enabled = false;
    State2D seed_initial_state;
    std::vector<ReachRouteSeedManeuver2D> maneuvers;
    double initial_position_sigma_m = 50.0e3;
    double initial_velocity_sigma_m_s = 5.0;
    double maneuver_time_sigma_s = 900.0;
    double maneuver_magnitude_sigma_fraction = 0.15;
    double maneuver_direction_sigma_rad = 0.08;
    double extra_random_burn_probability_scale = 0.35;
};

struct ReachSprayPolicy2D {
    unsigned seed = 42;

    // Raw Brain-Truffle-style tracer control. CoastOnly is only for debugging;
    // the actual reachability sandbox should use impulsive, continuous, or mixed
    // fuel-limited spacecraft tracers.
    ReachControlMode2D control_mode = ReachControlMode2D::MixedImpulseAndContinuous;

    // Initial sampling. Brain Truffle often visualizes many spacecraft "on an
    // orbit everywhere at once" rather than 60k exact duplicates at one phase.
    // The default is therefore orbit-wide; CurrentStateCloud is available when
    // you want a strict local launch cloud from the selected spacecraft state.
    ReachInitialSetMode2D initial_set_mode = ReachInitialSetMode2D::CurrentStateCloud;
    bool sample_along_source_orbit = false; // legacy alias; false forces CurrentStateCloud unless refinement is active
    double initial_position_noise_m = 5.0e3;
    double initial_velocity_noise_m_s = 5.0;
    double initial_phase_velocity_spread_m_s = 35.0;
    int launch_delta_v_ring_count = 6;
    double launch_delta_v_ring_max_m_s = 1200.0;

    // Random high-impulse firings. Despite the legacy "impulse" name, these
    // are now modeled as finite high-thrust burn arcs by default instead of
    // instantaneous velocity teleports. Each arc has a random duration and is
    // limited by the total delta-v budget.
    double burn_probability_per_step = 0.08;
    double max_impulse_m_s = 450.0;
    double high_impulse_accel_m_s2 = 8.0;
    double high_impulse_min_burn_s = 15.0;
    double high_impulse_max_burn_s = 420.0;
    bool random_burns = true;

    // Continuous random thrusting. This is acceleration-based so each tracer can
    // behave like a low-thrust spacecraft without allocating a full vehicle model.
    double thrust_probability_per_step = 0.70;
    double continuous_thrust_accel_m_s2 = 0.003;
    double thrust_direction_hold_s = 1800.0;
    double thrust_coast_probability = 0.18;
    ReachThrustArcMode2D thrust_arc_mode = ReachThrustArcMode2D::RandomFiniteArcs;
    double long_arc_min_s = 3600.0;
    double long_arc_max_s = 21600.0;
    double full_continuous_retarget_s = 7200.0;
    std::vector<ReachEngineProfile2D> engine_profiles;

    // If false, initial rays inherit the reference orbit velocity exactly.
    // This is useful for ballistic checks: the only separation then comes from
    // position perturbations and gravity, not hidden velocity kicks.
    bool apply_initial_velocity_perturbations = true;

    // Orbital-energy burn timing. This covers the useful "Oberth" intuition but
    // labels it more honestly: periapsis/deep-well prograde/retrograde burns are
    // energy-efficient, while apoapsis prograde/retrograde burns are useful for
    // changing periapsis / recircularizing / reshaping the ellipse.
    ReachOrbitalEnergyBurnMode2D orbital_energy_burn_mode = ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased;

    // Default to prograde/retrograde-only so ray families include realistic
    // orbit-energy-changing burns. If disabled, directions are random-ish and a
    // particular prograde/retrograde route family may simply not be sampled.
    bool prograde_retrograde_only = true;

    // Legacy alias kept so old examples still compile. The engine maps true to
    // OrbitalEnergyBiased unless orbital_energy_burn_mode is set explicitly.
    bool oberth_biased_burns = true;

    // Brain-Truffle-style statistical tracer behavior. Offspring are not free
    // state jumps; they clone a live tracer and diversify future controls. The
    // phase-space grid is then used to prune density.
    bool spawn_offspring_to_fill_phase_gaps = false;
    int underpopulated_cell_spawn_threshold = 1;
    double offspring_direction_sigma_rad = 0.45;

    // Optional over-optimistic exploration margin: Brain Truffle mentions
    // cheaply over-expanding the blob during first inspiration, then refining
    // candidates later. Keep this 1.0 for strict budgets; >1.0 explores a
    // superset but still reports actual Δv used.
    double search_delta_v_budget_multiplier = 1.0;

    // Deprecated/hidden knobs kept for source compatibility with older examples.
    // They are ignored by the raw spray engine unless re-enabled in a future phase.
    bool flyby_aimpoint_bias = false;
    bool cr3bp_gateway_bias = false;
    bool weak_capture_bias = false;
    bool lambert_like_seed_bias = false;

    // Statistical branching. Children are copies with new future control choices;
    // all trajectory changes still come from modeled burns/thrust and consume Δv.
    double offspring_probability = 0.0;
    int offspring_count = 0;
};

struct ReachBoundaryTraceConfig2D {
    // Boundary sectors are measured around the initial tracer origin. A tracer
    // is considered part of the current frontier if its outward radial progress
    // is within boundary_thickness_m of the best progress seen in that sector.
    int angular_bins = 180;
    int velocity_angle_bins = 36;
    double boundary_thickness_m = 1.0e6;
    double min_progress_m = 0.0;
    bool use_target_axis_projection = false;
};

struct ReachGridConfig2D {
    double cell_x_m = 1.0e6;
    double cell_y_m = 1.0e6;
    double cell_vx_m_s = 250.0;
    double cell_vy_m_s = 250.0;
    double cell_time_s = 3600.0;
    double cell_fuel_m_s = 100.0;
    int max_tracers_per_cell = 100000;
    std::size_t max_live_tracers = 60000;

    // The core pruning grid is a sparse 4D phase-space grid by default:
    // (x, y, vx, vy). Time/fuel bins can be re-enabled later for specialized
    // studies, but the Brain-Truffle motivation is specifically that position
    // alone is insufficient and dense 4D grids are too expensive.
    bool include_time_in_density_key = false;
    bool include_remaining_dv_in_density_key = false;

    ReachPhaseGridFrame2D phase_frame;
    std::vector<ReachLegPhaseFrame2D> leg_phase_frames;

    ReachPruningMode2D pruning_mode = ReachPruningMode2D::RawDensity;
    ReachBoundaryTraceConfig2D boundary;
};

struct ReachabilitySearchConfig2D {
    std::size_t initial_tracers = 3000;
    double dt_s = 90.0;

    // Optional cooperative cancellation hook used by the Qt UI Stop/Clear buttons.
    // Returning true stops the search at the next safe checkpoint and returns the
    // partial live/result state gathered so far.
    std::function<bool()> should_cancel;
    double record_interval_s = 900.0;

    // Performance/visualization throttles. The engine may simulate many more
    // tracers than it sends to the GUI on each callback.
    int live_callback_stride_steps = 12;
    std::size_t max_live_states_per_frame = 3000;
    std::size_t max_pruned_states_per_frame = 1200;
    std::size_t max_success_states_per_frame = 500;
    std::size_t max_phase_grid_points_per_frame = 4000;
    std::size_t max_live_path_previews_per_frame = 24;
    ReachConstraints2D constraints;
    ReachSprayPolicy2D policy;
    ReachGridConfig2D grid;
    bool keep_failed_paths = true;
    std::size_t max_failed_paths_kept = 20000;
    std::size_t max_ranked_paths = 250;

    ReachSearchFocus2D search_focus = ReachSearchFocus2D::BroadDiscovery;
    std::vector<ReachRankCriterion2D> rank_criteria;
    ReachRouteRefinement2D refinement;
};

struct ReachabilityProblem2D {
    std::vector<ReachBody2D> bodies;
    State2D initial_state;
    int spacecraft_source_index = -1;
    int central_body_hint_index = -1;
    double dry_mass_kg = 0.0;
    double propellant_mass_kg = 0.0;
    double isp_s = 230.0;
    double max_thrust_N = 0.0;
};

enum class ReachEventKind {
    Burn,
    WaypointHit,
    TargetHit,
    CloseApproach,
    Flyby,
    GatewayRegion,
    TemporaryCapture,
    Impact,
    FuelDepleted,
    ConstraintViolation
};

struct ReachEvent2D {
    ReachEventKind kind = ReachEventKind::CloseApproach;
    std::string label;
    double time_s = 0.0;
    State2D state;
    int body_index = -1;
    double metric = 0.0;
};

struct ReachManeuver2D {
    double time_s = 0.0;
    Vec2 delta_v_m_s{0.0, 0.0};
    double magnitude_m_s = 0.0;
    std::string reason;
};

struct ReachSample2D {
    double time_s = 0.0;
    State2D state;
};

struct ReachPath2D {
    std::uint64_t id = 0;
    std::vector<ReachSample2D> samples;
    std::vector<ReachEvent2D> events;
    std::vector<ReachManeuver2D> maneuvers;
    State2D final_state;
    double time_s = 0.0;
    double delta_v_used_m_s = 0.0;
    double propellant_used_kg = 0.0;
    double remaining_propellant_kg = 0.0;
    double miss_distance_m = 0.0;
    double final_relative_speed_m_s = 0.0;
    double closest_target_distance_m = 1.0e300;
    double closest_target_relative_speed_m_s = 1.0e300;
    double target_hit_time_s = -1.0;
    double closest_body_altitude_m = 1.0e300;
    int closest_body_index = -1;
    int impact_body_index = -1;
    double impact_altitude_m = 0.0;
    double score = 0.0;
    bool success = false;
    bool pruned = false;
    std::string classification = "unclassified";
};

struct PhaseGridCellKey2D {
    long long ix = 0, iy = 0, ivx = 0, ivy = 0, it = 0, ifuel = 0;
    bool operator==(const PhaseGridCellKey2D& o) const {
        return ix == o.ix && iy == o.iy && ivx == o.ivx && ivy == o.ivy && it == o.it && ifuel == o.ifuel;
    }
};

struct PhaseGridCellHasher2D {
    std::size_t operator()(const PhaseGridCellKey2D& k) const;
};

struct PhaseGridCellStats2D {
    int count = 0;
    int pruned_count = 0;
    int offspring_spawned = 0;
    std::uint64_t best_path_id = 0;
    double best_score = 1.0e300;
};

struct PhaseGridDisplayPoint2D {
    State2D state_center;
    double time_s = 0.0;
    double remaining_delta_v_m_s = 0.0;
    int count = 0;
    int pruned_count = 0;
    int offspring_spawned = 0;
    double best_score = 0.0;
};

struct LiveTracerPoint2D {
    std::uint64_t path_id = 0;
    State2D state;
    double time_s = 0.0;
    double delta_v_used_m_s = 0.0;
    double remaining_propellant_kg = 0.0;
    bool continuous_thrusting = false;
    bool impulse_fired = false;
};

struct ReachDiagnosticPoint2D {
    double time_s = 0.0;
    double radius_m = 0.0;
    double speed_m_s = 0.0;
    double radial_velocity_m_s = 0.0;
    double potential_J_kg = 0.0;
    double specific_energy_J_kg = 0.0;
    double x_m = 0.0;
    double y_m = 0.0;
    double vx_m_s = 0.0;
    double vy_m_s = 0.0;
};

struct LiveTracerFrame2D {
    double time_s = 0.0;
    std::vector<State2D> live_states;
    std::vector<State2D> pruned_states;
    std::vector<State2D> success_states;
    std::vector<LiveTracerPoint2D> live_points;
    std::vector<LiveTracerPoint2D> pruned_points;
    std::vector<LiveTracerPoint2D> success_points;
    std::vector<PhaseGridDisplayPoint2D> phase_grid_points;
    std::vector<ReachPath2D> live_path_previews;
    std::size_t occupied_cells = 0;
    std::size_t total_spawned = 0;
    std::size_t active_tracers = 0;
    std::size_t pruned_this_frame = 0;
    std::size_t successes_this_frame = 0;
    std::size_t offspring_spawned_this_frame = 0;
    std::size_t impulse_burns_this_frame = 0;
    std::size_t continuous_burns_this_frame = 0;
    std::size_t boundary_kept_this_frame = 0;
    std::size_t boundary_pruned_this_frame = 0;
};

struct ReachabilitySearchResult2D {
    ReachabilitySearchConfig2D config;
    std::vector<ReachPath2D> ranked_paths;
    std::vector<ReachPath2D> pruned_paths;
    std::unordered_map<PhaseGridCellKey2D, PhaseGridCellStats2D, PhaseGridCellHasher2D> occupied_cells;
    LiveTracerFrame2D final_live_frame;

    // New public-facing output. GUI and downstream tools should consume this
    // instead of interpreting raw tracer events/classification strings.
    TrajectorySearchSummary2D search_summary;
};

using ReachLiveCallback2D = std::function<void(const LiveTracerFrame2D&)>;

ReachabilityProblem2D make_reachability_problem_from_universe(
    const Universe& universe,
    int spacecraft_index
);

void precompute_reach_body_ephemerides(
    ReachabilityProblem2D& problem,
    double max_time_s,
    double dt_s
);

// Public helpers for the Qt reachability renderer/diagnostics. They use the
// exact same ephemeris lookup as the ray integrator, so drawn Moon/Earth/etc.
// positions match the gravity-source positions used by every ray.
Vec2 reach_body_position_at(const ReachBody2D& body, double t_s);
Vec2 reach_body_velocity_at(const ReachBody2D& body, double t_s);

ReachabilitySearchResult2D run_reachability_search(
    const ReachabilityProblem2D& problem,
    const ReachabilitySearchConfig2D& config,
    ReachLiveCallback2D live_callback = nullptr
);

PhaseGridCellKey2D make_phase_grid_key(
    const State2D& state,
    double time_s,
    double remaining_delta_v_m_s,
    const ReachGridConfig2D& grid
);

std::string reach_control_mode_name(ReachControlMode2D mode);
std::string reach_thrust_arc_mode_name(ReachThrustArcMode2D mode);
std::string reach_orbital_energy_burn_mode_name(ReachOrbitalEnergyBurnMode2D mode);
std::string reach_pruning_mode_name(ReachPruningMode2D mode);
std::string reach_phase_grid_frame_mode_name(ReachPhaseGridFrameMode2D mode);
std::string reach_initial_set_mode_name(ReachInitialSetMode2D mode);
std::string reach_search_focus_name(ReachSearchFocus2D mode);
std::string reach_rank_metric_name(ReachRankMetric2D metric);
std::string reach_event_kind_name(ReachEventKind kind);
std::string classify_reach_path(const ReachPath2D& path);

ReachRouteRefinement2D make_refinement_from_path(
    const ReachPath2D& path,
    double position_sigma_m = 50.0e3,
    double velocity_sigma_m_s = 5.0
);

std::vector<ReachDiagnosticPoint2D> compute_reach_diagnostics(
    const ReachPath2D& path,
    const ReachabilityProblem2D& problem,
    int reference_body_index = -1
);

ReachDiagnosticPoint2D compute_reach_diagnostic_point(
    const State2D& state,
    double time_s,
    const ReachabilityProblem2D& problem,
    int reference_body_index = -1
);

double total_specific_potential(
    const State2D& state,
    double time_s,
    const ReachabilityProblem2D& problem
);

double local_specific_orbital_energy_at_time(
    const State2D& state,
    double time_s,
    const ReachabilityProblem2D& problem,
    int reference_body_index
);

double local_two_body_energy(
    const State2D& spacecraft,
    const ReachBody2D& body
);

int strongest_reach_body_index(
    const std::vector<ReachBody2D>& bodies,
    const Vec2& position_m
);

} // namespace astrodyn
