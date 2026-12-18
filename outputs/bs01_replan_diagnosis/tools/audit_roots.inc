        // Run after the online planner finishes. All probes reuse its actual state, grid, collision boxes and edge.
        if (const char *path = std::getenv("RP_AUDIT_ROWS")) {
            using State = std::array<double, 4>;
            using Path = std::array<int, 6>;
            const State start{ego_sd_xy[0], ego_sd_xy[1], ego_sd_xy[2], ego_sd_xy[3]};
            if (H != 6 || !ref_->is_straight_x() || boxes.empty())
                throw std::runtime_error("Diagnostic requires six stages and straight-road footprint checks");
            const bool terminal_groups = std::getenv("RP_AUDIT_TERMINAL") && dbg_t_ >= 7.99 && dbg_t_ <= 9.01;
            std::ofstream table(path, std::ios::app);
            if (!table) throw std::runtime_error("Could not open diagnostics output");
            table.seekp(0,std::ios::end);
            if (table.tellp() == 0) table << "t_s,kind,first,target_lane_group,status,chosen,previous,root_lane,locked,root_s,root_y,root_yaw,root_v,phase_A_visits,phase_A_iterations,phase_B_edges,certificate,online_root_cost_lb,online_root_cost_ub,sequence,Jrisk,Jcollision,Jspeed,Jswitch,Jlane,Jtotal,Jrisk_first,Jtotal_first,y_05,y_10,y_15,y_20,y_25,y_30,min_agent_gap_m,nearest_agent,min_road_gap_m\n";
            table << std::setprecision(17);
            auto point_segment = [](rp_geometry::Vec2 p, rp_geometry::Vec2 a, rp_geometry::Vec2 b) {
                const double vx=b.x-a.x, vy=b.y-a.y;
                const double f=std::max(0.,std::min(1.,((p.x-a.x)*vx+(p.y-a.y)*vy)/(vx*vx+vy*vy)));
                return std::hypot(p.x-a.x-vx*f,p.y-a.y-vy*f);
            };
            auto gap = [&](const rp_geometry::VehicleBox &a, const rp_geometry::VehicleBox &b) {
                if (rp_geometry::overlap(a,b)) return 0.;
                rp_geometry::Vec2 u[4], v[4];
                a.corners(u); b.corners(v);
                double distance=std::numeric_limits<double>::infinity();
                for(int i=0;i<4;++i) for(int j=0;j<4;++j) {
                    distance=std::min(distance,point_segment(u[i],v[j],v[(j+1)%4]));
                    distance=std::min(distance,point_segment(v[i],u[j],u[(j+1)%4]));
                }
                return distance;
            };
            auto report = [&](const char *kind, int root, int lane_group, const char *status, const Path *actions) {
                const char *certificate = result.sequence_proven ? "sequence_proven" :
                    result.first_action_proven ? "first_action_proven" : result.infeasible ? "infeasible" : "budget";
                table << dbg_t_ << ',' << kind << ',' << root << ',' << lane_group << ',' << status << ','
                      << best_action << ',' << ctx.last_action << ',' << ctx.root_lane << ',' << int(ctx.lane_locked)
                      << ',' << start[0] << ',' << start[1] << ',' << start[2] << ',' << start[3]
                      << ',' << result.root_visits[root] << ',' << result.iterations << ',' << result.proof_edges
                      << ',' << certificate << ',' << -result.root_upper[root] << ',' << -result.root_lower[root];
                if (!actions) {
                    for (int i=0;i<18;++i) table << ',';
                    table << '\n';
                    return;
                }
                table << ',';
                for (int i=0;i<H;++i) table << (i ? " " : "") << (*actions)[i];
                State state=start;
                std::array<double,5> terms{};
                std::array<double,6> endpoints{};
                std::vector<rp_traj_point> raw(n_plan_);
                raw[0]={ego_sd_xy[4],ego_sd_xy[5],ego_sd_xy[2],ego_sd_xy[3]};
                replay_points=raw.data();
                int last=ctx.last_action;
                double discount=1., total=0., first_total=0., first_risk=0.;
                for (int i=0;i<H;++i) {
                    bool failed=false;
                    const double ret = edge(state.data(),(*actions)[i], last,i+1,state.data(),failed);
                    if(failed) throw std::runtime_error("Recorded witness violates constraint");
                    total-=discount*ret;
                    for(size_t j=0;j<terms.size();++j) terms[j]-=discount*audit_terms[j];
                    if (i==0) { first_total=-ret; first_risk=-audit_terms[0]; }
                    endpoints[i]=state[1]; last=(*actions)[i]; discount*=C.gamma;
                }
                replay_points=nullptr;
                double vehicle_gap=std::numeric_limits<double>::infinity();
                double road_gap=std::numeric_limits<double>::infinity();
                int nearest_agent=-1;
                for(int k=0;k<n_plan_;++k) {
                    const auto &q=raw[k];
                    rp_geometry::VehicleBox ego(q.x,q.y,q.yaw,cfg_.veh.length,cfg_.veh.width);
                    road_gap=std::min(road_gap,cfg_.road_half_w-std::fabs(q.y)-ego.extent_y);
                    for(int agent=0;agent<nv_use_;++agent) if(active[agent]) {
                        const double d=gap(ego,boxes[agent*n_plan_+k]);
                        if(d<vehicle_gap) { vehicle_gap=d; nearest_agent=agent+1; }
                    }
                }
                for(double term:terms) table << ',' << term;
                table << ',' << total << ',' << first_risk << ',' << first_total;
                for(double y:endpoints) table << ',' << y;
                table << ',' << vehicle_gap << ',' << nearest_agent << ',' << road_gap << '\n';
            };
            struct Best {
                double value=-std::numeric_limits<double>::infinity();
                Path path{};
            };
            std::array<Best,3> by_lane;
            for (int root=0;root<9;++root) {
                if(std::find(legal_idx,legal_idx+n_legal,root)==legal_idx+n_legal) {
                    for(auto kind:{"retained","exact","constant"}) report(kind,root,99,"illegal_root",nullptr);
                    continue;
                }
                Best best;
                if(!result.audit_witness[root].empty()) {
                    std::copy_n(result.audit_witness[root].begin(),H,best.path.begin());
                    best.value=result.root_lower[root];
                    report("retained",root,99,"feasible",&best.path);
                } else {
                    report("retained",root,99,"no_online_witness",nullptr);
                }
                Path constant;
                constant.fill(root);
                State state=start;
                bool failed=false;
                std::string failure;
                for (int i=0;i<H && !failed;++i) {
                    edge(state.data(),root,i ? root : ctx.last_action,i+1,state.data(),failed);
                    if (failed) {
                        failure = std::string("fails_stage_")+std::to_string(i+1);
                        double x,y,heading,curvature;
                        ref_->sd2xy(state[0],state[1],x,y,heading,curvature);
                        rp_geometry::VehicleBox box(x,y,state[2],cfg_.veh.length,cfg_.veh.width);
                        if (box.outside_straight_road(cfg_.road_half_w)) failure+="_road";
                        for(int a=0;a<nv_use_;++a) if(active[a] && rp_geometry::overlap(box,boxes[a*n_plan_+audit_step])) {
                            failure+="_agent_"+std::to_string(a+1);
                        }
                    }
                }
                report("constant",root,99,failed ? failure.c_str() : "feasible",failed ? nullptr : &constant);
                Path candidate{};
                auto dfs = [&](auto &&self,int depth,const State &cur,int last,double ret,double discount) -> void {
                    if(depth==H) {
                        if(ret>best.value) { best.value=ret; best.path=candidate; }
                        if(terminal_groups) {
                            const int lane=cur[1] < -LW/2 ? -1 : cur[1] > LW/2 ? 1 : 0;
                            auto &target=by_lane[lane+1];
                            if(ret>target.value) { target.value=ret; target.path=candidate; }
                        }
                        return;
                    }
                    // Nonpositive future reward bounds every completion of this prefix.
                    if(ret<=best.value && (!terminal_groups || std::all_of(by_lane.begin(),by_lane.end(),
                        [&](const Best &target){ return ret<=target.value; }))) return;
                    for(int j=0;j<n_legal;++j) {
                        const int a=legal_idx[j];
                        if(depth==0 && a!=root) continue;
                        State next;
                        bool terminal=false;
                        const double reward=edge(cur.data(),a,last,depth+1,next.data(),terminal);
                        if(!terminal) {
                            if(!std::isfinite(reward) || reward>0.) throw std::runtime_error("Unsound bound");
                            candidate[depth]=a;
                            self(self,depth+1,next,a,ret+discount*reward,discount*C.gamma);
                        }
                    }
                };
                dfs(dfs,0,start,ctx.last_action,0.,1.);
                const bool found=std::isfinite(best.value);
                report("exact",root,99,found ? "feasible" : "no_feasible_6_stage_path",found ? &best.path : nullptr);
            }
            if(terminal_groups) for(int lane=-1;lane<=1;++lane) {
                const auto &best=by_lane[lane+1];
                const bool found=std::isfinite(best.value);
                report("by_terminal_lane",found ? best.path[0] : 0,lane,found ? "feasible" : "no_feasible_6_stage_path",
                       found ? &best.path : nullptr);
            }
        }
