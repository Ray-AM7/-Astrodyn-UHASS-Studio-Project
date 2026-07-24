#include "astrodyn/reachability/search_results.hpp"

namespace astrodyn {

std::string trajectory_action_kind_name(TrajectoryActionKind2D kind) {
    switch (kind) {
        case TrajectoryActionKind2D::Coast: return "coast";
        case TrajectoryActionKind2D::ImpulsiveBurn: return "impulsive burn";
        case TrajectoryActionKind2D::FiniteBurn: return "finite burn";
        case TrajectoryActionKind2D::Flyby: return "flyby";
        case TrajectoryActionKind2D::Correction: return "correction";
        case TrajectoryActionKind2D::Capture: return "capture";
        case TrajectoryActionKind2D::Unknown: return "unknown";
    }
    return "unknown";
}

} // namespace astrodyn
