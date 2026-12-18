// Called after acados_solve, before any retry or reset. The raw HPIPM
// residuals refer to the partially condensed QP, not the nonlinear OCP.
void audit_ipm(cbf_mpc_model_solver_capsule *cap, double t, int attempt, int outer,
               bool resumed, bool refresh, bool following, bool service) {
    auto *mem = static_cast<ocp_nlp_sqp_rti_memory *>(cap->nlp_solver->mem)->nlp_mem;
    auto *qs = mem->qp_solver_mem;
    auto *w = static_cast<ocp_qp_hpipm_memory *>(qs->solver_memory)->hpipm_workspace;
    auto *arg = ipm_args(cap);
    const auto *res = w->res;
    double m=0., d=0., bd=0., bm=0.;
    int kmax=-1, imax=-1;
    auto *cq=static_cast<d_ocp_qp *>(qs->xcond_qp_in);
    // Inspect the row attaining the absolute maximum. Bounds use HPIPM signs.
    for(int k=0;k<=res->dim->N;k++) {
        int n=2*(res->dim->nb[k]+res->dim->ng[k]+res->dim->ns[k]);
        for(int i=0;i<n;i++){
            if(std::abs(res->res_m[k].pa[i])>m) {
                m=std::abs(res->res_m[k].pa[i]); kmax=k;imax=i;
                bm=cq->d[k].pa[i];
            }
            if(std::abs(res->res_d[k].pa[i])>d){
                d=std::abs(res->res_d[k].pa[i]);bd=cq->d[k].pa[i];
            }
        }
    }
    if(kmax>=0 && (t==0 || arm("V"))) {
        auto *out=static_cast<d_ocp_qp_sol *>(qs->xcond_qp_out);
        std::fprintf(stderr,"[PEAK] %.6f %d %d %d %.16g %.16g %.16g %.16g %.16g %.16g\n",t,attempt,kmax,imax,
             bm,cq->d_mask[kmax].pa[imax],out->lam[kmax].pa[imax],out->t[kmax].pa[imax],cq->m[kmax].pa[imax],m);
    }
    int active=0,guard=0,risk=0;
    auto *qp=mem->qp_in;
    for(int k=0;k<CBF_MPC_MODEL_N;k++) {
        const int nb=qp->dim->nb[k], ng=qp->dim->ng[k];
        for(int j=0;j<ng;j++)for(int side=0;side<2;side++){
            const int enabled=qp->d_mask[k].pa[nb+j+side*(nb+ng)]!=0.;
            if(j==2 && side==0) risk+=enabled;
            if(j>=2 && j<kRiskConstraints) active+=enabled;
            else guard+=enabled;
        }
    }
    std::fprintf(stderr,"[FAIR_QP] %.6f %d %d %d %d %d %d %d %d %d %d %d %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %d %d %d %d %d\n",
        t,attempt,outer,w->status,w->iter,arg->iter_max,int(resumed),int(refresh),int(following),int(service),active,risk,
        res->res_max[0],res->res_max[1],res->res_max[2],res->res_max[3],
        arg->res_g_max,arg->res_b_max,arg->res_d_max,arg->res_m_max,arg->mu0,arg->lam_min,
        m,bm,d,bd,kmax,imax,guard,res->dim->N,arg->t_lam_min);
}
