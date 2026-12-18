"""
risk_planner.py — 架构 4 Python ctypes 封装（供第 5 章神经网络预测 + 外部框架闭环使用）

对应头文件：include/risk_planner_api.h (RP_ABI_VERSION = 101)
默认优先使用实验工程的 out/build/vscode/risk_planner.dll，也可通过 RP_DLL_PATH 或显式路径指定。
"""

from __future__ import annotations

import ctypes
import os
from pathlib import Path
from typing import Iterable, Optional, Sequence, Tuple

RP_ABI_VERSION = 101
RP_MAX_AGENTS = 8
RP_MAX_PRED = 64
RP_MAX_HORIZON = 64
RP_MAX_ACTIONS = 8
RP_MAX_ND = 4096
RP_MAX_U = 8

# rp_status
RP_OK = 0
RP_ERR_ARG = 1
RP_ERR_STATE = 2
RP_ERR_NOT_IMPLEMENTED = 3
RP_ERR_SOLVER = 4
RP_ERR_DIVERGED = 5
RP_ERR_PLAN_INFEASIBLE = 6
RP_ERR_PLAN_BUDGET = 7
RP_SOLVER_NOT_RUN = -100
RP_CONTROL_MPC = 0
RP_CONTROL_LEAD_SPEED_CAP = 1
RP_CONTROL_LEAD_BRAKE = 2
RP_CONTROL_PLAN_BRAKE = 3
RP_CONTROL_FAULT_STOP = 4
RP_CONTROL_BRAKE_RELEASE = 5

# rp_pred_mode
RP_PRED_EXTERNAL = 0
RP_PRED_CV = 1
RP_PRED_LSTM = 2

# rp_noise_type
RP_NOISE_NONE = 0
RP_NOISE_IID = 1
RP_NOISE_DRIFT = 2
RP_NOISE_DELAY = 3
RP_NOISE_HOLD = 4

# rp_planner_mode
RP_PLANNER_MCTS = 0
RP_PLANNER_DP = 1
RP_PLANNER_LANE = 2

# controller_mask bits
RP_CTRL_TRACKING = 0x01
RP_CTRL_RISK_COST = 0x02  # Historical bit, ignored by the current MPC.
RP_CTRL_CBF = 0x04
RP_CTRL_ELLIPSE = 0x08


class RpEgoState(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("r", ctypes.c_double),
    ]


class RpAgentState(ctypes.Structure):
    _fields_ = [
        ("valid", ctypes.c_int),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("length", ctypes.c_double),
        ("width", ctypes.c_double),
    ]


class RpPrediction(ctypes.Structure):
    _fields_ = [
        ("valid", ctypes.c_int),
        ("n", ctypes.c_int),
        ("dt", ctypes.c_double),
        ("x", ctypes.c_double * RP_MAX_PRED),
        ("y", ctypes.c_double * RP_MAX_PRED),
    ]


class RpObservation(ctypes.Structure):
    _fields_ = [
        ("t", ctypes.c_double),
        ("ego", RpEgoState),
        ("agents", RpAgentState * RP_MAX_AGENTS),
        ("pred", RpPrediction * RP_MAX_AGENTS),
    ]


class RpGridSpec(ctypes.Structure):
    _fields_ = [
        ("x_min", ctypes.c_double),
        ("x_max", ctypes.c_double),
        ("y_min", ctypes.c_double),
        ("y_max", ctypes.c_double),
        ("nx", ctypes.c_int),
        ("ny", ctypes.c_int),
    ]


class RpRiskParams(ctypes.Structure):
    _fields_ = [
        ("q", ctypes.c_double),
        ("b", ctypes.c_double),
        ("c", ctypes.c_double),
        ("a_base", ctypes.c_double),
        ("sigma_min", ctypes.c_double),
        ("normalize_max", ctypes.c_int),
        ("time_tau", ctypes.c_float),
        ("grid", RpGridSpec),
    ]


class RpPolyline(ctypes.Structure):
    _fields_ = [
        ("n", ctypes.c_int),
        ("x", ctypes.c_double * RP_MAX_PRED),
        ("y", ctypes.c_double * RP_MAX_PRED),
    ]


class RpRefline(ctypes.Structure):
    _fields_ = [
        ("n", ctypes.c_int),
        ("x", ctypes.c_double * RP_MAX_ND),
        ("y", ctypes.c_double * RP_MAX_ND),
    ]


class RpPlanParams(ctypes.Structure):
    _fields_ = [
        ("T", ctypes.c_double),
        ("dt", ctypes.c_double),
        ("N", ctypes.c_int),
        ("period", ctypes.c_double),
        ("stage_T", ctypes.c_double),
        ("substeps", ctypes.c_int),
    ]


class RpMpcParams(ctypes.Structure):
    _fields_ = [
        ("Ts", ctypes.c_double),
        ("N", ctypes.c_int),
    ]


class RpMctsParams(ctypes.Structure):
    _fields_ = [
        ("iterations", ctypes.c_int),
        ("c_uct", ctypes.c_double),
        ("uct_scale", ctypes.c_double),
        ("gamma", ctypes.c_double),
        ("w_risk", ctypes.c_double),
        ("w_speed", ctypes.c_double),
        ("collision", ctypes.c_double),
        ("comfort", ctypes.c_double * 3),
        ("col_s", ctypes.c_double),
        ("col_d", ctypes.c_double),
        ("preview", ctypes.c_double),
        ("kp", ctypes.c_double),
        ("dv_cmd", ctypes.c_double),
        ("a_min", ctypes.c_double),
        ("a_max", ctypes.c_double),
        ("delta_max", ctypes.c_double),
        ("v_max", ctypes.c_double),
        ("use_risk", ctypes.c_int),
        ("use_comfort", ctypes.c_int),
        ("shaping", ctypes.c_int),
        ("lc_cooldown", ctypes.c_int),
        ("w_lane", ctypes.c_double),
        ("use_lane", ctypes.c_int),
        ("legacy_mean_output", ctypes.c_int),
    ]


class RpDpParams(ctypes.Structure):
    _fields_ = [
        ("l_set", ctypes.c_double * 3),
        ("w_risk", ctypes.c_double),
        ("w_lat", ctypes.c_double),
        ("w_change", ctypes.c_double),
        ("max_step", ctypes.c_double),
        ("trigger_time", ctypes.c_double),
        ("Lc_time", ctypes.c_double),
    ]


class RpCtlParams(ctypes.Structure):
    _fields_ = [
        ("q", ctypes.c_double),
        ("b", ctypes.c_double),
        ("a_base", ctypes.c_double),
        ("sigma0", ctypes.c_double),
        ("sigma_min", ctypes.c_double),
        ("w_scale", ctypes.c_int),
        ("gamma_cbf", ctypes.c_double),
        ("r_thr", ctypes.c_double),
        ("gamma_ell", ctypes.c_double),
        ("far", ctypes.c_double),
    ]


class RpVehParams(ctypes.Structure):
    _fields_ = [
        ("lf", ctypes.c_double),
        ("lr", ctypes.c_double),
        ("length", ctypes.c_double),
        ("width", ctypes.c_double),
        ("wheel_radius", ctypes.c_double),
    ]


class RpNoiseParams(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("pos_std", ctypes.c_double),
        ("vel_std", ctypes.c_double),
        ("delay", ctypes.c_double),
        ("hold", ctypes.c_double),
    ]


class RpConfig(ctypes.Structure):
    _fields_ = [
        ("abi_version", ctypes.c_int),
        ("planner_mode", ctypes.c_int),
        ("controller_mask", ctypes.c_int),
        ("prediction_mode", ctypes.c_int),
        ("v_des", ctypes.c_double),
        ("lane_width", ctypes.c_double),
        ("road_half_w", ctypes.c_double),
        ("ref_lane_y", ctypes.c_double),
        ("stop_time", ctypes.c_double),
        ("seed", ctypes.c_uint),
        ("plan", RpPlanParams),
        ("mpc", RpMpcParams),
        ("mcts", RpMctsParams),
        ("dp", RpDpParams),
        ("prisk", RpRiskParams),
        ("ctl", RpCtlParams),
        ("veh", RpVehParams),
        ("noise", RpNoiseParams),
        ("ref", RpRefline),
    ]


class RpTrajPoint(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("v", ctypes.c_double),
    ]


class RpPlanOutput(ctypes.Structure):
    _fields_ = [
        ("n", ctypes.c_int),
        ("plan", RpTrajPoint * RP_MAX_HORIZON),
        ("n_actions", ctypes.c_int),
        ("actions", ctypes.c_int * RP_MAX_ACTIONS),
        ("risk_cost", ctypes.c_double),
        ("plan_time_ms", ctypes.c_double),
    ]


class RpCtrlOutput(ctypes.Structure):
    _fields_ = [
        ("n", ctypes.c_int),
        ("u", ctypes.c_double * RP_MAX_U),
        ("x_next", ctypes.c_double * 11),
    ]


class RpControlState(ctypes.Structure):
    _fields_ = [("source", ctypes.c_int), ("holding", ctypes.c_int), ("fault", ctypes.c_int)]


class RpDiag(ctypes.Structure):
    _fields_ = [
        ("solver_status", ctypes.c_int),
        ("sqp_iter", ctypes.c_int),
        ("solve_time_ms", ctypes.c_double),
        ("h_min", ctypes.c_double),
        ("cbf_res_min", ctypes.c_double),
        ("rnorm_max", ctypes.c_double),
        ("slack", ctypes.c_double),
        ("plan_nodes", ctypes.c_int),
        ("replanned", ctypes.c_int),
        ("t_pred_ms", ctypes.c_double),
        ("t_risk_ms", ctypes.c_double),
        ("t_plan_ms", ctypes.c_double),
        ("t_ctrl_ms", ctypes.c_double),
        ("ctl_p0", ctypes.c_double * 16),
    ]


def _default_dll_path() -> Path:
    env = os.environ.get("RP_DLL_PATH")
    if env:
        return Path(env)
    here = Path(__file__).resolve().parent.parent
    preset = here.parent / "out" / "build" / "vscode" / "risk_planner.dll"
    if preset.exists():
        return preset
    cand = here / "build_cmake" / "risk_planner.dll"
    if cand.exists():
        return cand
    return here / "build" / "risk_planner.dll"


def load_library(dll_path: Optional[os.PathLike] = None) -> ctypes.CDLL:
    path = Path(dll_path) if dll_path else _default_dll_path()
    lib = ctypes.WinDLL(str(path))

    lib.rp_abi_version.argtypes = []
    lib.rp_abi_version.restype = ctypes.c_int

    lib.rp_build_info.argtypes = []
    lib.rp_build_info.restype = ctypes.c_char_p

    if hasattr(lib, "rp_controller_has_road_comfort_band"):
        lib.rp_controller_has_road_comfort_band.argtypes = []
        lib.rp_controller_has_road_comfort_band.restype = ctypes.c_int
    if hasattr(lib, "rp_controller_road_comfort_weight"):
        lib.rp_controller_road_comfort_weight.argtypes = []
        lib.rp_controller_road_comfort_weight.restype = ctypes.c_double

    lib.rp_default_config.argtypes = [ctypes.POINTER(RpConfig)]
    lib.rp_default_config.restype = None

    lib.rp_create.argtypes = [ctypes.POINTER(RpConfig), ctypes.POINTER(ctypes.c_void_p)]
    lib.rp_create.restype = ctypes.c_int

    lib.rp_reset.argtypes = [ctypes.c_void_p]
    lib.rp_reset.restype = ctypes.c_int

    lib.rp_step.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(RpObservation),
        ctypes.POINTER(RpPlanOutput),
        ctypes.POINTER(RpCtrlOutput),
        ctypes.POINTER(RpDiag),
    ]
    lib.rp_step.restype = ctypes.c_int

    # ABI 100 also covers historical libraries without this additive entry point.
    if hasattr(lib, "rp_get_last_plan_status"):
        lib.rp_get_last_plan_status.argtypes = [ctypes.c_void_p]
        lib.rp_get_last_plan_status.restype = ctypes.c_int
    if hasattr(lib, "rp_get_last_control_state"):
        lib.rp_get_last_control_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(RpControlState)]
        lib.rp_get_last_control_state.restype = ctypes.c_int

    lib.rp_destroy.argtypes = [ctypes.c_void_p]
    lib.rp_destroy.restype = None

    lib.rp_get_last_prediction.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.rp_get_last_prediction.restype = ctypes.c_int

    lib.rp_risk_eval_one.argtypes = [
        ctypes.POINTER(RpRiskParams),
        ctypes.POINTER(RpPolyline),
        ctypes.c_double,
        ctypes.c_double,
    ]
    lib.rp_risk_eval_one.restype = ctypes.c_double

    lib.rp_risk_build_grid.argtypes = [
        ctypes.POINTER(RpRiskParams),
        ctypes.POINTER(RpPolyline),
        ctypes.c_int,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.rp_risk_build_grid.restype = ctypes.c_int

    lib.rp_risk_sample_bilinear.argtypes = [
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_double,
        ctypes.c_double,
    ]
    lib.rp_risk_sample_bilinear.restype = ctypes.c_double

    abi = lib.rp_abi_version()
    if abi != RP_ABI_VERSION:
        raise RuntimeError(f"ABI mismatch: expected {RP_ABI_VERSION}, got {abi}")
    return lib


class RiskPlanner:
    """面向第 5 章神经网络闭环的高层 Python 句柄。"""

    def __init__(self, cfg: Optional[RpConfig] = None, dll_path: Optional[os.PathLike] = None):
        self.lib = load_library(dll_path)
        self.cfg = cfg if cfg is not None else self.default_config()
        self._handle = ctypes.c_void_p()
        st = self.lib.rp_create(ctypes.byref(self.cfg), ctypes.byref(self._handle))
        if st != RP_OK or not self._handle.value:
            raise RuntimeError(f"rp_create failed with status={st}")

    def default_config(self) -> RpConfig:
        cfg = RpConfig()
        self.lib.rp_default_config(ctypes.byref(cfg))
        return cfg

    def close(self) -> None:
        if getattr(self, "_handle", None) and self._handle.value:
            self.lib.rp_destroy(self._handle)
            self._handle = ctypes.c_void_p()

    def __del__(self):
        self.close()

    def __enter__(self) -> "RiskPlanner":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def reset(self) -> None:
        st = self.lib.rp_reset(self._handle)
        if st != RP_OK:
            raise RuntimeError(f"rp_reset failed with status={st}")

    def step(
        self,
        t: float,
        ego: Sequence[float],
        agents: Sequence[Sequence[float]],
        preds: Optional[Sequence[Optional[Sequence[Tuple[float, float]]]]] = None,
        pred_dt: float = 0.05,
        with_mpc: bool = True,
    ) -> Tuple[int, RpPlanOutput, Optional[RpCtrlOutput], RpDiag]:
        """
        ego: (x, y, yaw, vx, vy, r)
        agents: up to 8 tuples of (x, y, yaw, vx, vy, length, width)
        preds: optional list of up to 8 sequences of (px, py) future nodes (<= 64)
        RP_ERR_PLAN_INFEASIBLE / RP_ERR_PLAN_BUDGET return an emergency braking
        reference with zero semantic actions. A concurrent MPC error takes
        precedence in st; last_plan_status() retains the planning outcome.
        """
        obs = RpObservation()
        obs.t = float(t)
        obs.ego = RpEgoState(*[float(v) for v in ego])

        for i, ag in enumerate(agents[:RP_MAX_AGENTS]):
            obs.agents[i] = RpAgentState(
                1,
                float(ag[0]),
                float(ag[1]),
                float(ag[2]),
                float(ag[3]),
                float(ag[4]),
                float(ag[5]),
                float(ag[6]),
            )

        if preds is not None:
            for i, pr in enumerate(preds[:RP_MAX_AGENTS]):
                if pr is None:
                    continue
                n = min(len(pr), RP_MAX_PRED)
                obs.pred[i].valid = 1 if n > 0 else 0
                obs.pred[i].n = n
                obs.pred[i].dt = float(pred_dt)
                for j in range(n):
                    obs.pred[i].x[j] = float(pr[j][0])
                    obs.pred[i].y[j] = float(pr[j][1])

        plan = RpPlanOutput()
        ctrl = RpCtrlOutput()
        diag = RpDiag()
        st = self.lib.rp_step(
            self._handle,
            ctypes.byref(obs),
            ctypes.byref(plan),
            ctypes.byref(ctrl) if with_mpc else None,
            ctypes.byref(diag),
        )
        return st, plan, (ctrl if with_mpc else None), diag

    def last_plan_status(self) -> int:
        """Planning status of the currently cached reference, including held steps."""
        if not hasattr(self.lib, "rp_get_last_plan_status"):
            raise RuntimeError("This library predates emergency planning diagnostics")
        return self.lib.rp_get_last_plan_status(self._handle)

    def last_control_state(self) -> RpControlState:
        """Source of the applied command, parking hold flag, and latched solver fault."""
        if not hasattr(self.lib, "rp_get_last_control_state"):
            raise RuntimeError("This library predates emergency actuation diagnostics")
        state = RpControlState()
        st = self.lib.rp_get_last_control_state(self._handle, ctypes.byref(state))
        if st != RP_OK:
            raise RuntimeError(f"rp_get_last_control_state failed with status={st}")
        return state

    def get_last_prediction(self) -> Tuple[list, list]:
        p1 = (ctypes.c_double * (51 * 6))()
        p2 = (ctypes.c_double * (61 * 6))()
        st = self.lib.rp_get_last_prediction(self._handle, p1, p2)
        if st != RP_OK:
            raise RuntimeError(f"rp_get_last_prediction failed with status={st}")
        return list(p1), list(p2)
