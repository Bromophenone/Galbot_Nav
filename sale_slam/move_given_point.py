from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field
from typing import Sequence, Dict, List, Optional
import numpy as np
from scipy.spatial.transform import Rotation as R
import time
import threading

try:
    from galbot_sdk.g1 import GalbotNavigation, GalbotRobot
except ImportError as e:
    raise ImportError(
        "Failed to import galbot_sdk.g1. "
        "Please ensure galbot_sdk is installed and PYTHONPATH is configured correctly."
    ) from e


# =========================
# 预设导航点
# =========================
PRESET_POSES: Dict[str, List[float]] = {
    "washing_machine": [-0.13645689189434052, 2.46179461479187, 0.0, 0.0, 0.0, 0.1665236257369391, 0.9860352079874377],
    "air_condition": [0.3917023837566376, -2.1985507011413574, 0.0, 0.0, 0.0, 0.3340090907785417, 0.9425583699140034],
    "gas_stove": [-0.4014163315296173, -0.06828103959560394, 0.0, 0.0, 0.0, 0.5628375628050196, 0.8265585632154311],
    "tv": [0.002147694816812873, 4.279397010803223, 0.0, 0.0, 0.0, -0.17063081723401013, 0.9853218106562205],
    "range_hood": [-0.4014163315296173, -0.06828103959560394, 0.0, 0.0, 0.0, 0.5628375628050196, 0.8265585632154311],
    # "fridge": [-0.050594426691532135, -1.5848479270935059, 0.0, 0.0, 0.0, 0.3134196188280083, 0.9496071970738407],
    "fridge": [-0.05, -1.58, 0.0, 0.0, 0.0, 0.3134196188280083, 0.9496071970738407],
    "origin": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
}


# =========================
# Pydantic 模型
# =========================
class PoseRequest(BaseModel):
    pose: List[float] = Field(..., min_length=7, max_length=7, description="[x, y, z, qx, qy, qz, qw]")


class RelocalizeRequest(BaseModel):
    pose: List[float] = Field(default_factory=lambda: PRESET_POSES["origin"])


class NavigateResponse(BaseModel):
    success: bool
    message: str
    current_pose: Optional[List[float]] = None
    goal_pose: Optional[List[float]] = None
    arrived: Optional[bool] = None
    status: Optional[str] = None


# =========================
# 数学工具函数
# =========================
def quat_normalize(q: np.ndarray) -> np.ndarray:
    q = np.array(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm == 0:
        raise ValueError("Quaternion norm is zero")
    return q / norm


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    qx, qy, qz, qw = q
    return np.array([-qx, -qy, -qz, qw])


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    ])


def orientation_error_angle(A: np.ndarray, B: np.ndarray) -> float:
    qA = quat_normalize(A[3:7])
    qB = quat_normalize(B[3:7])

    q_err = quat_multiply(qB, quat_conjugate(qA))
    q_err = quat_normalize(q_err)

    qw = np.clip(q_err[3], -1.0, 1.0)
    angle = 2 * np.arccos(qw)
    return angle


def calculate_error(pose1: Sequence[float], pose2: Sequence[float]) -> Dict[str, float]:
    A, B = np.array(pose1), np.array(pose2)
    pos_err = np.linalg.norm(A[:3] - B[:3])
    rot_err = orientation_error_angle(A, B)

    return {
        "position_error_norm": float(pos_err),
        "orientation_error_rad": float(rot_err),
        "orientation_error_deg": float(np.degrees(rot_err))
    }


def local_pose_to_global(start_pose: Sequence[float], local_pose: Sequence[float]) -> List[float]:
    start_mat = np.eye(4)
    start_mat[:3, :3] = R.from_quat(start_pose[3:7]).as_matrix()
    start_mat[:3, 3] = start_pose[:3]

    local_mat = np.eye(4)
    local_mat[:3, :3] = R.from_quat(local_pose[3:7]).as_matrix()
    local_mat[:3, 3] = local_pose[:3]

    global_mat = start_mat @ local_mat
    quat = R.from_matrix(global_mat[:3, :3]).as_quat().tolist()
    pos = global_mat[:3, 3].tolist()
    return pos + quat


# =========================
# 机器人服务封装
# =========================
class RobotService:
    def __init__(self) -> None:
        self.robot = None
        self.nav = None
        self.initialized = False
        self.lock = threading.Lock()

    def init_if_needed(self) -> None:
        with self.lock:
            if self.initialized:
                return

            self.robot = GalbotRobot.get_instance()
            self.nav = GalbotNavigation.get_instance()

            robot_ok = self.robot.init()
            nav_ok = self.nav.init()

            if not robot_ok:
                raise RuntimeError("Robot initialization failed")
            if not nav_ok:
                raise RuntimeError("Navigation initialization failed")

            time.sleep(1)
            self.initialized = True

    def ensure_localized(self, max_retry: int = 10, relocalize_pose: Optional[List[float]] = None) -> bool:
        self.init_if_needed()
        pose = relocalize_pose or PRESET_POSES["origin"]

        is_localized = self.nav.is_localized()
        retry = 0

        while not is_localized and retry < max_retry:
            self.nav.relocalize(pose)
            time.sleep(0.5)
            is_localized = self.nav.is_localized()
            retry += 1

        return is_localized

    def get_current_pose(self) -> List[float]:
        self.init_if_needed()
        return list(self.nav.get_current_pose())

    def move_to_global_point(self, goal_pose: Sequence[float], retry_cnt: int = 3, timeout: int = 30) -> Dict:
        self.init_if_needed()
        cur_pose = self.nav.get_current_pose()

        if not self.nav.check_path_reachability(goal_pose, cur_pose):
            return {
                "success": False,
                "message": "Path unreachable or unsafe",
                "current_pose": list(cur_pose),
                "goal_pose": list(goal_pose),
                "arrived": False,
                "status": "unreachable",
            }

        status = None
        remaining = retry_cnt
        while True:
            status = self.nav.navigate_to_goal(
                goal_pose,
                enable_collision_check=True,
                is_blocking=False,
                timeout=timeout
            )
            time.sleep(0.5)
            remaining -= 1

            arrived = self.nav.check_goal_arrival()
            if arrived or remaining < 0:
                break

        return {
            "success": bool(self.nav.check_goal_arrival()),
            "message": "Navigation finished",
            "current_pose": list(cur_pose),
            "goal_pose": list(goal_pose),
            "arrived": bool(self.nav.check_goal_arrival()),
            "status": str(status),
        }

    def shutdown(self) -> None:
        with self.lock:
            if not self.initialized:
                return
            try:
                self.robot.request_shutdown()
                self.robot.wait_for_shutdown()
                self.robot.destroy()
            finally:
                self.initialized = False
                self.robot = None
                self.nav = None

    def stop_navigation(self) -> None:
        if self.nav:
            ret = self.nav.stop_navigation()
            return ret


# =========================
# FastAPI 应用
# =========================
app = FastAPI(title="Galbot Navigation API", version="1.0.0")
robot_service = RobotService()

@app.get("/")
def root():
    return {"message": "service is running"}

@app.on_event("shutdown")
def on_shutdown():
    robot_service.shutdown()

@app.post("/robot/move/stop")
def stop_navigation():
    try:
        ret = robot_service.stop_navigation()
        print(f"Stop navigation result: {ret}")
        return {"success": True, "message": "Navigation stopped"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.get("/health")
def health():
    return {"status": "ok"}


@app.post("/robot/init")
def init_robot():
    try:
        robot_service.init_if_needed()
        return {"success": True, "message": "Robot and navigation initialized"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/robot/relocalize")
def relocalize(req: RelocalizeRequest):
    try:
        ok = robot_service.ensure_localized(relocalize_pose=req.pose)
        return {"success": ok, "message": "Localized" if ok else "Localization failed"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/robot/pose")
def get_pose():
    try:
        pose = robot_service.get_current_pose()
        return {"success": True, "pose": pose}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/robot/move", response_model=NavigateResponse)
def move_to_pose(req: PoseRequest):
    try:
        result = robot_service.move_to_global_point(req.pose)
        return NavigateResponse(**result)
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/robot/move/{preset_name}", response_model=NavigateResponse)
def move_to_preset(preset_name: str):
    if preset_name not in PRESET_POSES:
        raise HTTPException(
            status_code=404,
            detail=f"Unknown preset_name: {preset_name}. Available: {list(PRESET_POSES.keys())}"
        )
    try:
        result = robot_service.move_to_global_point(PRESET_POSES[preset_name])
        return NavigateResponse(**result)
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/robot/presets")
def get_presets():
    return {"success": True, "presets": PRESET_POSES}


@app.post("/robot/return-origin", response_model=NavigateResponse)
def return_origin():
    try:
        result = robot_service.move_to_global_point(PRESET_POSES["origin"])
        return NavigateResponse(**result)
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/utils/calculate-error")
def api_calculate_error(pose1: PoseRequest, pose2: PoseRequest):
    try:
        return {
            "success": True,
            "error": calculate_error(pose1.pose, pose2.pose)
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/utils/local-to-global")
def api_local_to_global(start_pose: PoseRequest, local_pose: PoseRequest):
    try:
        return {
            "success": True,
            "global_pose": local_pose_to_global(start_pose.pose, local_pose.pose)
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

# uvicorn move_given_point:app --host 0.0.0.0 --port 8000 --reload