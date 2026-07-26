#include "astrodyn/Presets.hpp"
#include "astrodyn/reachability/reachability.hpp"
#include <cassert>
#include <iostream>
using namespace astrodyn;
int main(){
 Universe u; loadEarthMoonPreset(u);
 int sc=-1; for(int i=0;i<(int)u.objects().size();++i){auto k=u.objects()[i]->kind();if(k==SpaceObjectKind::SpaceCraft||k==SpaceObjectKind::TestParticle){sc=i;break;}}
 assert(sc>=0);
 auto p=make_reachability_problem_from_universe(u,sc); assert(!p.bodies.empty());
 ReachabilitySearchConfig2D c; c.spawning.initial_tracers=20; c.constraints.max_time_s=600; c.constraints.max_delta_v_m_s=100; c.constraints.target.position_m=p.initial_state.r_m; c.constraints.target.position_tolerance_m=1e5; c.regions.push_back({ReachRegionKind2D::Global,1e6,100,60,30,30,10,1e8});
 auto r=run_reachability_search(p,c); assert(r.final_live_frame.progress_01>=0.99); std::cout<<"ok\n";
}
