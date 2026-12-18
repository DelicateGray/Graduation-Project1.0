/* =============================================================================
 * risk_planner_api.h — 双域风险映射规划与控制器的冻结接口（C ABI v1.0）
 * -----------------------------------------------------------------------------
 * 设计约束：
 *   1. 纯 C ABI：同一份库既能编译为静态库被纯 C++ 批量仿真器（CarSim C++ 后端）
 *      调用，也能编译为动态库 risk_planner.dll 被 Python（第 5 章网络闭环 /
 *      CommonRoad）或 Simulink S-Function 调用。
 *   2. rp_step() 内部不读写全局变量，支持多实例独立创建与重置。
 *   3. 全部输入输出为定长 POD，单位统一 SI（m, s, rad, m/s, N·m）。
 *
 * 坐标系：世界坐标系，x 向前、y 向左。
 * ========================================================================== */
#ifndef RISK_PLANNER_API_H
#define RISK_PLANNER_API_H

#if defined(_WIN32) || defined(_WIN64)
  #if defined(RISK_PLANNER_SHARED)
    #if defined(RISK_PLANNER_EXPORTS)
      #define RP_API __declspec(dllexport)
    #else
      #define RP_API __declspec(dllimport)
    #endif
  #else
    #define RP_API
  #endif
#else
  #define RP_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 版本与容量 ---------------------------------------------------------- */
#define RP_ABI_VERSION 101 /* 1.01; v1.00 config layout also accepted */
#define RP_MAX_AGENTS 8    /* ABI 预留周车槽位 */
#define RP_PREDICTION_AGENTS 5 /* 场景库 v2 的预测及规划槽位 */
#define RP_MAX_PRED 64     /* 单条预测轨迹节点上限（当前 61） */
#define RP_MAX_HORIZON 64  /* 长时域规划节点上限（当前 61） */
#define RP_MAX_ACTIONS 8   /* 语义动作序列上限（当前 6） */
#define RP_MAX_ND 4096     /* 参考线点数上限 */
#define RP_MAX_U 8         /* 控制量维数上限（delta + 4 轮转矩 + 松弛） */

typedef enum rp_status {
    RP_OK = 0,
    RP_ERR_ARG = 1,            /* 参数为空/越界 */
    RP_ERR_STATE = 2,          /* 未初始化或状态非法 */
    RP_ERR_NOT_IMPLEMENTED = 3,
    RP_ERR_SOLVER = 4,         /* acados 求解失败 */
    RP_ERR_DIVERGED = 5,       /* 数值非有限 */
    RP_ERR_PLAN_INFEASIBLE = 6,/* 所有合法动作序列已证明不可行，输出应急制动参考 */
    RP_ERR_PLAN_BUDGET = 7     /* 预算内未找到完整可行序列，输出应急制动参考 */
} rp_status;

static inline int rp_plan_is_emergency(rp_status status) {
    return status == RP_ERR_PLAN_INFEASIBLE || status == RP_ERR_PLAN_BUDGET;
}

/* ---- 状态与观测 ---------------------------------------------------------- */
typedef struct rp_ego_state {
    double x, y;               /* 质心世界坐标 m */
    double yaw;                /* 航向 rad（连续角） */
    double vx, vy;             /* 车体纵/横向速度 m/s */
    double r;                  /* 横摆角速度 rad/s */
} rp_ego_state;

typedef struct rp_agent_state {
    int valid;                 /* 0 = 该槽位空闲 */
    double x, y;               /* 中心世界坐标 m */
    double yaw;                /* rad */
    double vx, vy;             /* 世界坐标系或合速度分量 m/s */
    double length, width;      /* m */
} rp_agent_state;

typedef struct rp_prediction {
    int valid;                 /* 0 = 无外部预测（按 prediction_mode 回退） */
    int n;                     /* 节点数，<= RP_MAX_PRED；节点 0 = 当前或 t+dt 视外部约定 */
    double dt;                 /* 节点间隔 s（当前 0.05） */
    double x[RP_MAX_PRED];
    double y[RP_MAX_PRED];
} rp_prediction;

typedef struct rp_observation {
    double t;                                  /* 仿真时刻 s */
    rp_ego_state ego;
    rp_agent_state agents[RP_MAX_AGENTS];
    rp_prediction pred[RP_MAX_AGENTS];         /* pred[i] 对应 agents[i] */
} rp_observation;

/* ---- 风险场参数（专利式 (8)-(12)） -------------------------------------- */
typedef struct rp_grid_spec {
    double x_min, x_max;       /* 相对自车纵坐标窗口 m，例如 [-10, 120] */
    double y_min, y_max;       /* 绝对横坐标窗口 m，例如 [-10, 10] */
    int nx, ny;                /* 例如 150 x 60（grid 大小为 ny x nx） */
} rp_grid_spec;

typedef struct rp_risk_params {
    double q;                  /* 弧长调制系数 m^-2 */
    double b;                  /* 宽度扩散系数（无量纲） */
    double c;                  /* 基准宽度 m */
    double a_base;             /* 基础幅值（>0） */
    double sigma_min;          /* 最小空间尺度 m */
    int normalize_max;         /* 1 = 逐帧最大值归一（消融用），0 = 直接叠加 */
    float time_tau;            /* s; 0 = legacy map, >0 = time-weighted raw planning map.
                                  Occupies 4 bytes of alignment padding in ABI 1.00. */
    rp_grid_spec grid;
} rp_risk_params;

typedef struct rp_polyline {
    int n;                     /* 0 = 无效轨迹 */
    double x[RP_MAX_PRED];
    double y[RP_MAX_PRED];
} rp_polyline;

typedef struct rp_refline {
    int n;                     /* 0 = 沿 x 轴直线（0..3000m）；>=2 = 离散参考线 */
    double x[RP_MAX_ND];
    double y[RP_MAX_ND];
} rp_refline;

/* ---- 模块参数 ------------------------------------------------------------ */
typedef struct rp_plan_params {
    double T;                  /* 长时域窗口 s，3.0 */
    double dt;                 /* 轨迹采样间隔 s，0.05 */
    int N;                     /* 节点数 = T/dt + 1，61 */
    double period;             /* 重规划周期 s，0.5 */
    double stage_T;            /* MCTS 单边时长 s，0.5 */
    int substeps;              /* 单边积分子步数，10 */
} rp_plan_params;

typedef struct rp_mpc_params {
    double Ts;                 /* 控制周期 s，与当前链接的求解器一致，见 rp_default_config */
    int N;                     /* 生成的控制区间数；预测时域为 N * Ts */
} rp_mpc_params;

typedef struct rp_mcts_params {
    int iterations;            /* 在线搜索预算，默认 150 */
    double c_uct;              /* UCT 探索系数，默认 2 */
    double uct_scale;          /* UCT 均值回报除以该尺度，默认 1，绝对值不超过 1e-12 时按 1 处理 */
    double gamma;              /* 0.7 */
    double w_risk;             /* 200 */
    double w_speed;            /* 节点末速度偏差平方代价权重，默认 20 */
    double collision;          /* Failure marker (-8000), excluded from Value. */
    double comfort[3];         /* 横纵同时切换、仅纵向、仅横向的默认回报 {-300, -30, -250} */
    double col_s, col_d;       /* 椭圆碰撞判定半轴 5.0, 2.0 m */
    double preview;            /* 纯跟踪预瞄距离 15.0 m */
    double kp;                 /* 比例速度增益 0.4 s^-1 */
    double dv_cmd;             /* 加/减速目标速度增量 5.0 m/s */
    double a_min, a_max;       /* -4.0, 3.0 m/s^2 */
    double delta_max, v_max;   /* 0.5 rad, 33.0 m/s */
    int use_risk;              /* 消融开关 */
    int use_comfort;           /* 消融开关 */
    int shaping;               /* 0 = bezier, 1 = linear */
    int lc_cooldown;           /* 换道冷却周期数 4 */
    double w_lane;             /* 参考横向偏差平方的权重，默认 1。沿路径每个可行子节点计一次，默认间隔 0.5 s。 */
    int use_lane;              /* 参考轨迹代价开关，默认启用 */
    int legacy_mean_output;    /* 0 = certified feasible sequence, 1 = legacy UCT output for ablation */
} rp_mcts_params;

typedef struct rp_dp_params {
    double l_set[3];           /* {-3.5, 0.0, 3.5} */
    double w_risk, w_lat, w_change;
    double max_step;
    double trigger_time;       /* 近场目标时刻 1.5 s */
    double Lc_time;            /* 五次多项式过渡时间 2.1 s */
} rp_dp_params;

typedef struct rp_ctl_params {
    double q, b, a_base, sigma0, sigma_min; /* 控制域节点风险包络 */
    int w_scale;               /* Reserved for ABI compatibility. The MPC does not penalize raw obstacle risk. */
    double gamma_cbf;          /* 屏障衰减率 0.25 s^-1 */
    double r_thr;              /* 风险阈值 0.20 */
    double gamma_ell;          /* 椭圆离散 CBF 步进系数 */
    double far;                /* 缺省周车坐标 1e4 */
} rp_ctl_params;

typedef struct rp_veh_params {
    double lf, lr;             /* 质心到前/后轴 1.05, 1.61 m */
    double length, width;      /* 外廓 4.69, 1.85 m */
    double wheel_radius;       /* 0.325 m */
} rp_veh_params;

typedef enum rp_pred_mode {
    RP_PRED_EXTERNAL = 0,      /* 外部给定 obs->pred（如 oracle 或第 5 章神经网络） */
    RP_PRED_CV = 1,            /* 含横向速度估计的匀速外推 */
    RP_PRED_LSTM = 2           /* 内置 LSTM 编码器-解码器占位模型 */
} rp_pred_mode;

typedef enum rp_noise_type {
    RP_NOISE_NONE = 0,
    RP_NOISE_IID = 1,
    RP_NOISE_DRIFT = 2,
    RP_NOISE_DELAY = 3,
    RP_NOISE_HOLD = 4
} rp_noise_type;

typedef struct rp_noise_params {
    int type;                  /* rp_noise_type */
    double pos_std;            /* iid 位置白噪声 m */
    double vel_std;            /* drift 速度偏差 m/s */
    double delay;              /* delay 延迟 s */
    double hold;               /* hold 降采样刷新间隔 s */
} rp_noise_params;

typedef enum rp_planner_mode {
    RP_PLANNER_MCTS = 0,
    RP_PLANNER_DP = 1,
    RP_PLANNER_LANE = 2,
    RP_PLANNER_IDM_MOBIL = 3,
    RP_PLANNER_FRENET = 4
} rp_planner_mode;

/* 控制器模式位掩码 */
#define RP_CTRL_TRACKING 0x01
#define RP_CTRL_RISK_COST 0x02   /* Historical mask bit, accepted and ignored. */
#define RP_CTRL_CBF 0x04
#define RP_CTRL_ELLIPSE 0x08
#define RP_ROAD_COMFORT_HALF_WIDTH_M 4.0

typedef struct rp_config {
    int abi_version;           /* 必须等于 RP_ABI_VERSION */
    int planner_mode;          /* rp_planner_mode */
    int controller_mask;       /* RP_CTRL_* 组合 */
    int prediction_mode;       /* rp_pred_mode */
    double v_des;              /* 期望车速 m/s (60/3.6) */
    double lane_width;         /* 车道宽 m (3.5) */
    double road_half_w;        /* 道路半宽 m (5.25) */
    double ref_lane_y;         /* 参考轨迹相对道路参考线的横向偏移 d_ref，单位 m，默认 0 */
    double stop_time;          /* 仿真时长 s */
    unsigned int seed;         /* 随机种子 */
    rp_plan_params plan;
    rp_mpc_params mpc;
    rp_mcts_params mcts;
    rp_dp_params dp;
    rp_risk_params prisk;      /* 规划域 */
    rp_ctl_params ctl;         /* 控制域 */
    rp_veh_params veh;
    rp_noise_params noise;     /* 预测误差注入 */
    rp_refline ref;            /* n = 0 时按"沿 x 轴的直线"处理 */
} rp_config;

/* ---- 输出 ---------------------------------------------------------------- */
typedef struct rp_traj_point {
    double x, y, yaw, v;
} rp_traj_point;

typedef struct rp_plan_output {
    int n;                                  /* 输出节点数 */
    rp_traj_point plan[RP_MAX_HORIZON];     /* t = 0, dt, ..., (n-1)dt */
    int n_actions;
    int actions[RP_MAX_ACTIONS];            /* 0..8 对应 AK..DR */
    double risk_cost;                       /* 沿计划轨迹的累计风险 */
    double plan_time_ms;
} rp_plan_output;

typedef struct rp_ctrl_output {
    int n;                     /* 5: [前轮转角 rad, 四轮转矩 N·m x4] */
    double u[RP_MAX_U];
    double x_next[11];         /* acados node 1 增广状态（供诊断/日志） */
} rp_ctrl_output;

/* Source of the command actually sent to the plant. A solver fault is latched
 * until rp_reset(), so a later stopped frame retains its original fault. */
typedef enum rp_control_source {
    RP_CONTROL_MPC = 0,
    RP_CONTROL_LEAD_SPEED_CAP = 1,
    RP_CONTROL_LEAD_BRAKE = 2,
    RP_CONTROL_PLAN_BRAKE = 3,
    RP_CONTROL_FAULT_STOP = 4,
    RP_CONTROL_BRAKE_RELEASE = 5
} rp_control_source;

#define RP_SOLVER_NOT_RUN (-100)
typedef struct rp_control_state {
    rp_control_source source;
    int holding;
    rp_status fault;
} rp_control_state;

typedef struct rp_diag {
    int solver_status;         /* acados 返回值，或 RP_SOLVER_NOT_RUN（已切换到独立执行器） */
    int sqp_iter;
    double solve_time_ms;
    double h_min;              /* 控制域 CBF 最小裕度 */
    double cbf_res_min;        /* 控制域 CBF 条件残差最小值 */
    double rnorm_max;          /* 控制域最大归一风险 */
    double slack;              /* Maximum constraint slack. The road comfort residual is a separate cost. */
    int plan_nodes;            /* MCTS/DP 展开节点数 */
    int replanned;             /* 本步是否触发了长时域重规划 */
    double t_pred_ms, t_risk_ms, t_plan_ms, t_ctrl_ms;
    double ctl_p0[16];         /* ABI v1: first three obstacle blocks + four controller settings */
} rp_diag;

/* ---- 生命周期 ------------------------------------------------------------ */
typedef struct rp_planner rp_planner;

RP_API int rp_abi_version(void);
RP_API const char *rp_build_info(void);
RP_API void rp_default_config(rp_config *cfg);

RP_API rp_status rp_create(const rp_config *cfg, rp_planner **out);
/* Both legacy MCTS policy values now select risk exposure and frozen failed edges. */
typedef enum rp_mcts_policy {
    RP_MCTS_RISK_EXPOSURE = 0,
    RP_MCTS_REFERENCE_LANE = RP_MCTS_RISK_EXPOSURE,
    RP_MCTS_DISTANCE_LANE = 1
} rp_mcts_policy;
RP_API rp_status rp_create_with_mcts_policy(const rp_config *cfg, rp_mcts_policy policy,
                                            rp_planner **out);
RP_API rp_status rp_reset(rp_planner *p);
/* 需要控制输出时，调用方按 cfg.mpc.Ts 更新并在两次更新之间保持该控制量。 */
RP_API rp_status rp_step(rp_planner *p, const rp_observation *obs, rp_plan_output *plan,
                         rp_ctrl_output *ctrl, rp_diag *diag);
/* 当前参考对应的规划状态，重规划间持续有效，首次规划前返回 RP_ERR_STATE。
 * rp_step 的应急状态表示 plan 有制动参考 (n_actions=0)；若 MPC 同步出错，
 * rp_step 优先返回控制错误，此函数仍可读取应急原因。 */
RP_API rp_status rp_get_last_plan_status(const rp_planner *p);
RP_API rp_status rp_get_last_control_state(const rp_planner *p, rp_control_state *state);
RP_API void rp_destroy(rp_planner *p);

/* 读取最近一次预测缓冲（供自检与日志指标计算；buf 为行优先 N*6: [x1 y1 x2 y2 x3 y3]） */
RP_API rp_status rp_get_last_prediction(const rp_planner *p, double *p1_51x6, double *p2_61x6);
/* Each optional buffer holds N rows of [x1,y1,...,x_slots,y_slots]. */
RP_API rp_status rp_get_last_prediction_slots(const rp_planner *p, int slots, double *p1, double *p2);
RP_API int rp_controller_obstacle_slots(void);
/* Nonzero if the linked solver includes the road-relative soft band at stages 0..N. */
RP_API int rp_controller_has_road_comfort_band(void);
/* Diagonal least-squares weight for the soft band in the linked solver, zero for historical layouts. */
RP_API double rp_controller_road_comfort_weight(void);

/* ---- 纯函数核 ------------------------------------------------------------ */
/* Spatial-only patent kernels. The planner applies time_tau using the ego
 * velocity, reference line and prediction time step available at replan time. */
RP_API double rp_risk_eval_one(const rp_risk_params *rp, const rp_polyline *traj, double qx, double qy);
RP_API rp_status rp_risk_build_grid(const rp_risk_params *rp, const rp_polyline *trajs, int n_traj,
                                    double ego_x, double *grid, double *xs, double *ys);
RP_API double rp_risk_sample_bilinear(const double *grid, int ny, int nx, const double *xs,
                                      const double *ys, double qx, double qy);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* RISK_PLANNER_API_H */
