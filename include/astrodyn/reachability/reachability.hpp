#pragma once

#include "astrodyn/Universe.hpp"
#include "astrodyn/state.hpp"
#include "astrodyn/vec2.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

namespace astrodyn {

enum class ReachSearchMode2D { DiscreteBurns, ContinuousBoundary };
enum class ReachInitialSpawnMode2D { SelectedState, FullReferenceOrbit };
enum class ReachBiasMode2D { None, OrbitalEvents, EncounterTarget, Mixed };
enum class ReachPruneMode2D { None, DensityEvaluation, BoundaryOnly };
enum class ReachRegionKind2D { Global, Interplanetary, LocalBody, Encounter };
enum class ReachTargetFrame2D { Inertial, ReferenceBodyRelative, TargetBodyRelative };
enum class ReachTargetDistanceOrigin2D { CenterOfGravity, BodySurface };
enum class ReachDirectionMode2D { ProgradeRetrogradeOnly, AnyDirections };
enum class ReachContinuousDirectionPolicy2D { LockInitialDirection, ChangeOnGravityFieldEntry, Unrestricted };

struct ReachBody2D {
    std::string name;
    double mu_m3_s2 = 0.0;
    double radius_m = 0.0;
    State2D state;
    bool fixed = false;
    bool gravity_enabled = true;
    bool affected_by_gravity = true;
    bool collision_enabled = true;
};

struct ReachTargetConstraint2D {
    // In inertial mode these are absolute. In relative modes they are offsets
    // from the chosen moving reference body.
    Vec2 position_m{0.0, 0.0};
    Vec2 velocity_m_s{0.0, 0.0};
    double position_tolerance_m = 1.0e6;
    double velocity_tolerance_m_s = 1.0e3;
    bool require_velocity = false;
    ReachTargetFrame2D frame = ReachTargetFrame2D::Inertial;
    // For target-body-relative constraints, choose whether position
    // tolerance is measured from the body center or from its surface.
    ReachTargetDistanceOrigin2D distance_origin = ReachTargetDistanceOrigin2D::BodySurface;
    int target_body_index = -1;
    int reference_body_index = -1;
};

struct ReachConstraints2D {
    ReachTargetConstraint2D target;
    double max_time_s = 86400.0;
    double max_delta_v_m_s = 500.0;
    double min_altitude_m = 0.0;
    int max_burns = 4;
};

struct ReachRegionResolution2D {
    ReachRegionKind2D kind = ReachRegionKind2D::Global;
    double position_cell_m = 1.0e6;
    double velocity_cell_m_s = 200.0;
    double time_cell_s = 1800.0;
    double dt_s = 120.0;
    double burn_angle_step_deg = 30.0;
    double delta_v_step_m_s = 50.0;
    double refinement_radius_m = 2.0e7;
};

struct ReachSpawnPolicy2D {
    ReachInitialSpawnMode2D initial_mode = ReachInitialSpawnMode2D::SelectedState;
    std::size_t initial_tracers = 500;
    // Maximum deterministic seed-cloud offsets. Selected-state mode uses both;
    // full-orbit mode uses only the full-orbit velocity variation.
    double selected_position_variation_m = 0.0;
    double selected_velocity_variation_m_s = 25.0;
    double full_orbit_velocity_variation_m_s = 25.0;
    bool enable_children = true;
    int children_per_spawn = 3;
    bool spawn_each_delta_v_step = false;
    bool auto_reduce_local_burn_step = true;
    double random_spawn_probability = 0.02;
    // Deferred fields intentionally retained unchanged.
    double sparse_cell_spawn_threshold = 0.35;
    double divergence_spawn_ratio = 2.5;
    double encounter_spawn_radius_multiplier = 25.0;
    int max_generation = 8;
};

struct ReachControlPolicy2D {
    ReachSearchMode2D mode = ReachSearchMode2D::DiscreteBurns;
    ReachBiasMode2D bias_mode = ReachBiasMode2D::Mixed;
    double heuristic_fraction = 0.65;
    double coast_fraction = 0.20;
    double burn_attempt_probability = 0.03;
    double periapsis_probability_multiplier = 1.0;
    double apoapsis_probability_multiplier = 0.9;
    double encounter_probability_multiplier = 0.8;
    double target_window_probability_multiplier = 0.8;
    // Base chance is interpreted as a probability per local reference orbit,
    // then converted to the current propagation step. Event windows use the
    // guidance strength directly, preventing timestep-dependent early fuel use.
    // Base randomness is always retained. Event proximity only adds a
    // non-negative hazard above the base proposal process.
    double event_guidance_strength = 0.65;
    // Strict event window used for reserve-spending eligibility.
    double orbital_event_window_fraction = 0.04;
    // Smooth probability-ramp controls. Width is a fraction of the radial
    // periapsis-to-apoapsis span; before/after multipliers allow the approach
    // side to be broader than the already-passed side.
    double event_ramp_width_fraction = 0.30;
    double event_ramp_sharpness = 2.5;
    double event_ramp_before_multiplier = 1.0;
    double event_ramp_after_multiplier = 0.55;
    double target_window_horizon_s = 21600.0;
    double target_window_distance_multiplier = 5.0;
    double burn_cooldown_s = 300.0;
    // Outside a recognized event window, random exploration preserves this
    // fraction of the original budget and caps each burn to this fraction.
    double non_event_delta_v_reserve_fraction = 0.50;
    double non_event_max_burn_fraction = 0.15;
    // A body's gravity is significant when its acceleration is at least this
    // fraction of the strongest local acceleration. Switching the active well
    // additionally requires the challenger/current ratio below.
    double gravity_significance_ratio = 0.40;
    double gravity_field_switch_ratio = 1.25;
    // Direction choices are shared by discrete and continuous propulsion.
    ReachDirectionMode2D direction_mode = ReachDirectionMode2D::AnyDirections;
    bool allow_prograde = true;
    bool allow_retrograde = true;
    int direction_samples = 16;
    // Retained for backward compatibility with old scenario code. New code
    // should use direction_mode.
    bool prograde_retrograde_only = false;
    double min_delta_v_per_burn_m_s = 0.0;

    // Continuous thrust is inactive until the event-aware burn proposal fires.
    bool lock_continuous_acceleration = true;
    double continuous_thrust_accel_m_s2 = 0.001;
    double continuous_accel_min_m_s2 = 0.0005;
    double continuous_accel_max_m_s2 = 0.002;
    double continuous_accel_step_m_s2 = 0.0005;
    ReachContinuousDirectionPolicy2D continuous_direction_policy = ReachContinuousDirectionPolicy2D::LockInitialDirection;
    // Backward-compatible alias; synchronized from direction_samples by the GUI.
    int continuous_direction_samples = 16;
    // Deferred fields intentionally retained unchanged.
    bool allow_variable_throttle = false;
    int throttle_levels = 3;
};

struct ReachPruningPolicy2D {
    // Each removal mechanism is independently controllable. The old mode is
    // retained only for loading older scenarios.
    ReachPruneMode2D mode = ReachPruneMode2D::DensityEvaluation;
    bool enable_density_evaluation = true;
    bool remove_duplicates = true;
    bool remove_energy_locked = true;
    bool remove_boundary_interior = true;
    bool terminate_on_impact = true;
    bool terminate_on_target_hit = true;
    // Number of tracers in one phase-space cell that triggers evaluation.
    // It is not a survivor cap.
    int cell_density_threshold = 12;
    double duplicate_state_fraction = 0.20;
    double novelty_state_fraction = 0.65;
    double premature_grace_time_s = 30.0;
    double recent_burn_grace_time_s = 60.0;
    // Deferred fields intentionally retained unchanged.
    double boundary_band_cells = 1.5;
    double exploration_survivor_fraction = 0.20;
};

struct ReachabilitySearchConfig2D {
    unsigned seed = 42;
    PropagationMethod propagation_method = PropagationMethod::VelocityVerlet;
    double start_time_s = 0.0;
    double record_interval_s = 600.0;
    // One display policy: true calculates first and shows the result afterward;
    // false streams live frames while the search runs.
    bool calculate_first = true;
    int tracer_reference_body_index = -1;
    ReachConstraints2D constraints;
    ReachSpawnPolicy2D spawning;
    ReachControlPolicy2D controls;
    ReachPruningPolicy2D pruning;
    std::vector<ReachRegionResolution2D> regions;
    // Zero means retain every terminal route.
    std::size_t max_saved_successes = 0;
    std::size_t max_saved_near_misses = 0;
};

struct ReachabilityProblem2D {
    // Absolute epoch represented by bodies and initial_state.
    double epoch_s = 0.0;
    std::vector<ReachBody2D> bodies;
    State2D initial_state;
    int spacecraft_source_index = -1;
    int central_body_hint_index = -1;
    double dry_mass_kg = 0.0;
    double propellant_mass_kg = 0.0;
    double isp_s = 230.0;
};

enum class ReachEventKind { Burn, Periapsis, Apoapsis, TargetHit, CloseApproach, Impact, FuelDepleted, ConstraintViolation, Spawn, Pruned };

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
    double remaining_delta_v_m_s = 0.0;
    bool thrusting = false;
};

struct ReachPath2D {
    std::uint64_t id = 0;
    std::uint64_t parent_id = 0;
    int generation = 0;
    int cluster_id = -1;
    int family_id = -1;
    std::string refinement_source = "coarse";
    std::vector<ReachSample2D> samples;
    std::vector<ReachEvent2D> events;
    std::vector<ReachManeuver2D> maneuvers;
    State2D final_state;
    double time_s = 0.0;
    double birth_time_s = 0.0;
    double last_burn_time_s = -1.0e300;
    double last_proposal_time_s = -1.0e300;
    double last_periapsis_time_s = -1.0e300;
    double last_apoapsis_time_s = -1.0e300;
    double delta_v_used_m_s = 0.0;
    double remaining_delta_v_m_s = 0.0;
    double miss_distance_m = 0.0;
    double final_relative_speed_m_s = 0.0;
    double novelty = 0.0;
    double previous_radial_speed_m_s = 0.0;
    int reference_body_index = -1;
    int active_gravity_field_index = -1;
    bool radial_speed_initialized = false;
    bool gap_filler = false;
    bool success = false;
    bool pruned = false;
    bool energy_locked = false;
    bool continuous_thrust_path = false;
    bool continuous_burn_active = false;
    bool thrusted_last_step = false;
    double continuous_burn_start_time_s = -1.0e300;
    double continuous_burn_end_time_s = 1.0e300;
    Vec2 continuous_thrust_direction{1.0, 0.0};
    // +1 means continuously prograde, -1 continuously retrograde, and 0
    // means an inertially stored arbitrary direction.
    int continuous_orbital_direction_sign = 0;
    double continuous_thrust_accel_m_s2 = 0.0;
    int continuous_gravity_field_index = -1;
    std::string classification = "unclassified";
};

struct PhaseGridCellKey2D {
    long long ix=0, iy=0, ivx=0, ivy=0, it=0, ifuel=0;
    bool operator==(const PhaseGridCellKey2D& o) const { return ix==o.ix&&iy==o.iy&&ivx==o.ivx&&ivy==o.ivy&&it==o.it&&ifuel==o.ifuel; }
};
struct PhaseGridCellHasher2D { std::size_t operator()(const PhaseGridCellKey2D& k) const; };
struct PhaseGridCellStats2D { int count=0; int spawned=0; int pruned=0; int density_evaluations=0; };

struct ReachCluster2D {
    int id = -1;
    std::string label;
    std::vector<std::uint64_t> path_ids;
    double min_miss_distance_m = 0.0;
    double min_relative_speed_m_s = 0.0;
    double min_delta_v_m_s = 0.0;
    double min_time_s = 0.0;
};

struct LiveTracerFrame2D {
    double time_s = 0.0;
    std::vector<State2D> live_states;
    std::vector<int> live_burn_counts;
    std::vector<double> live_remaining_delta_v_m_s;
    // True while a live tracer is applying continuous thrust in this frame.
    std::vector<bool> live_thrusting;
    std::vector<double> live_thrust_accel_m_s2;
    double delta_v_budget_m_s = 0.0;
    std::vector<State2D> pruned_states;
    std::vector<State2D> success_states;
    std::vector<ReachBody2D> bodies;
    std::size_t occupied_cells = 0;
    std::size_t total_spawned = 0;
    std::size_t total_pruned = 0;
    std::size_t total_terminated = 0;
    double progress_01 = 0.0;
    std::string stage;
};

struct ReachabilitySearchResult2D {
    ReachabilitySearchConfig2D config;
    State2D start_state;
    std::vector<ReachBody2D> start_bodies;
    std::vector<ReachPath2D> successful_paths;
    std::vector<ReachPath2D> near_miss_paths;
    // Routes that ended because of impact, explicit pruning, or another terminal condition.
    // They remain available for inspection in Trajectory Archive.
    std::vector<ReachPath2D> terminated_paths;
    std::vector<ReachCluster2D> clusters;
    std::unordered_map<PhaseGridCellKey2D, PhaseGridCellStats2D, PhaseGridCellHasher2D> occupied_cells;
    LiveTracerFrame2D final_live_frame;
};

using ReachLiveCallback2D = std::function<void(const LiveTracerFrame2D&)>;

ReachabilityProblem2D make_reachability_problem_from_universe(const Universe& universe, int source_index);
ReachabilityProblem2D propagate_problem_to_epoch(const ReachabilityProblem2D& problem, double epoch_s, double dt_s, PropagationMethod method=PropagationMethod::VelocityVerlet);
ReachabilitySearchResult2D run_reachability_search(const ReachabilityProblem2D& problem, const ReachabilitySearchConfig2D& config, ReachLiveCallback2D callback=nullptr, const std::atomic_bool* cancel=nullptr);
ReachabilitySearchResult2D refine_reachability_paths(const ReachabilityProblem2D& problem, const ReachabilitySearchConfig2D& base, const std::vector<ReachPath2D>& seeds, int refinement_factor, ReachLiveCallback2D callback=nullptr, const std::atomic_bool* cancel=nullptr);
std::vector<ReachPath2D> nearby_paths(const ReachPath2D& reference, const std::vector<ReachPath2D>& all, double normalized_radius, std::size_t limit=100);

std::string reach_event_kind_name(ReachEventKind kind);
std::string classify_reach_path(const ReachPath2D& path);

} // namespace astrodyn
