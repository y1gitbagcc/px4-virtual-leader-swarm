// Reproduces the simplified kinematic test from src/swarm/test/test_follower.cpp
// and samples the planned slot paths from test_formation.cpp. No PX4 dynamics.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include "swarm/follower.hpp"
#include "swarm/membership.hpp"
using namespace swarm;
int main(int argc, char** argv) {
  std::string dir = argc > 1 ? argv[1] : ".";
  std::ofstream follow_csv(dir + "/follower_convergence.csv");
  follow_csv << "time_s,slot_error_m,north_m,east_m,leader_north_m,velocity_north_mps\n";
  follow_csv << std::setprecision(12);
  const FollowerConfig cfg;
  const double dt=0.02, tau=0.5;
  LeaderState leader;
  leader.velocity={4.,0.,0.};
  Vec3 pos{-15.,5.,0.}, vel{};
  double worst_late=0, err=0;
  for (int i=0; i<3000; ++i) {
    auto cmd=follow(leader, {}, pos, cfg);
    err=cmd.slot_error;
    follow_csv << i*dt << ',' << err << ',' << pos[0] << ',' << pos[1] << ',' << leader.position[0] << ',' << vel[0] << '\n';
    if(i>1500)worst_late=std::max(worst_late,err);
    for(int k=0;k<3;++k) {
      vel[k]+=(cmd.velocity[k]-vel[k])/tau*dt;
      pos[k]+=vel[k]*dt;
      leader.position[k]+=leader.velocity[k]*dt;
    }
  }
  std::cout<<"Follower final sampled error: "<<err<<" m; max after 30 s: "<<worst_late<<" m\n";
  std::ofstream path_csv(dir+"/planned_slot_separation.csv");
  path_csv<<"time_s,formation,min_pairwise_planned_separation_m\n"<<std::setprecision(12);
  std::map<uint8_t,Vec3> from{{1,{0,-12,0}},{2,{0,-4,0}},{3,{0,4,0}},{4,{0,12,0}}};
  std::map<uint8_t,SlotTracker> trackers;
  for(const auto& [id,p]:from) {
    trackers.emplace(id,SlotTracker(12.));
    trackers.at(id).reset(p);
  }
  double minimum=1e9, t=0.0;
  for (const auto* name: {"square","arrow","line","square"}) {
    const auto table=make_table(1,1,t,name,from,10.);
    for(const auto& [id,goal]:table.goals)trackers.at(id).move_to(goal,t);
    for(const double end=t+14.;t<end;t+=0.05) {
      double step_min=1e9;
      for(uint8_t i=1;i<=4;i++)for(uint8_t j=i+1;j<=4;j++){
        auto a=trackers.at(i).sample(t).position;
        auto b=trackers.at(j).sample(t).position;
        step_min=std::min(step_min,std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]));
      }
      minimum=std::min(minimum,step_min);
      path_csv<<t<<','<<name<<','<<step_min<<'\n';
    }
    from=table.goals;
  }
  std::cout<<"Planned-slot path minimum sampled separation: "<<minimum<<" m (not actual vehicle clearance)\n";
}
