#pragma once

#include "astrodyn/state.hpp"
#include "astrodyn/vec2.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace astrodyn {

// Public, solver-agnostic result model. The search engine may internally use
// tracers, grids, Lambert seeds, parameter sweeps, continuation, or local
// optimizers, but every successful output is normalized into this format.
struct TrajectoryPoint2D {
    double time_s = 0.0;
    State2D state;
    double mass_kg = 0.0;
};

enum class TrajectoryActionKind2D {
    Coast,
    ImpulsiveBurn,
    FiniteBurn,
    Flyby,
    Correction,
    Capture,
    Unknown
};

struct TrajectoryAction2D {
    TrajectoryActionKind2D kind = TrajectoryActionKind2D::Unknown;
    double start_time_s = 0.0;
    double duration_s = 0.0;
    Vec2 delta_v_m_s{0.0, 0.0};
    double delta_v_magnitude_m_s = 0.0;
    int reference_body_index = -1;
    std::string label;
};

struct ConstraintEvaluation2D {
    std::string name;
    double value = 0.0;
    double limit = 0.0;
    double normalized_margin = 0.0; // >= 0 means satisfied
    bool satisfied = false;
    bool hard = true;
};

struct ObjectiveValue2D {
    std::string name;
    double value = 0.0;
    bool minimize = true;
};

struct TrajectoryProvenance2D {
    std::vector<std::string> generators;
    std::vector<std::string> refiners;
    std::vector<std::string> active_biases;
    std::string fidelity = "exploration";
    bool optimistic_assumptions_used = false;
};

struct TrajectorySolution2D {
    std::uint64_t id = 0;
    std::vector<TrajectoryPoint2D> trajectory;
    std::vector<TrajectoryAction2D> actions;
    std::vector<ConstraintEvaluation2D> constraints;
    std::vector<ObjectiveValue2D> objectives;
    TrajectoryProvenance2D provenance;

    State2D final_state;
    double time_of_flight_s = 0.0;
    double delta_v_used_m_s = 0.0;
    double propellant_used_kg = 0.0;
    double arrival_position_error_m = 0.0;
    double arrival_relative_speed_m_s = 0.0;
    bool feasible = false;
    bool pareto_nondominated = false;
    std::string family_hint = "unclassified";
};

struct TrajectoryFamily2D {
    std::uint64_t id = 0;
    std::string name;
    std::string description;
    std::vector<std::size_t> solution_indices;
    std::size_t representative_solution_index = 0;
    std::vector<std::string> distinguishing_features;
};

struct TrajectorySearchSummary2D {
    std::vector<TrajectorySolution2D> solutions;
    std::vector<TrajectoryFamily2D> families;
    std::vector<std::string> warnings;
    std::size_t candidates_propagated = 0;
    std::size_t candidates_pruned = 0;
    std::size_t feasible_candidates = 0;
};

std::string trajectory_action_kind_name(TrajectoryActionKind2D kind);

} // namespace astrodyn
