# Galbot_Nav.py

from typing import Dict, List, Optional, Sequence
import threading
import time
import uuid
from datetime import datetime, timezone

import numpy as np

from config_map import get_category_by_id, CATEGORY_MAP

try:
    from galbot_sdk.g1 import GalbotNavigation, GalbotRobot
except ImportError as e:
    raise ImportError(
        "Failed to import galbot_sdk.g1. "
        "Please ensure galbot_sdk is installed and PYTHONPATH is configured correctly."
    ) from e


class GalbotNavManager:
    def __init__(self) -> None:
        self.robot = None
        self.nav = None
        self.initialized = False
        self.robot_lock = threading.Lock()

        self.tasks: Dict[str, Dict] = {}
        self.tasks_lock = threading.Lock()

    # -------------------------
    # 基础能力
    # -------------------------
    def init_if_needed(self) -> None:
        with self.robot_lock:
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

    def shutdown(self) -> None:
        with self.robot_lock:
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

    def ensure_localized(self, max_retry: int = 10, relocalize_pose: Optional[List[float]] = None) -> bool:
        self.init_if_needed()
        pose = relocalize_pose or CATEGORY_MAP["cat_7"]["pose"]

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

    # -------------------------
    # 计算距离
    # -------------------------
    @staticmethod
    def _distance(a: Sequence[float], b: Sequence[float]) -> float:
        return float(np.linalg.norm(np.array(a[:3]) - np.array(b[:3])))

    @staticmethod
    def _utc_now() -> str:
        return datetime.now().strftime("%Y-%m-%dT%H:%M:%SZ")

    # -------------------------
    # 任务状态
    # -------------------------
    def _build_task_data(self, task: Dict) -> Dict:
        return {
            "task_id": task["task_id"],
            "category_id": str(task["category_id"]),
            "status": task["status"],
            "distance_user": task["distance_user"],
            "distance_prod": task["distance_prod"],
            "navigation_time": task["navigation_time"],
            "update_time": task["update_time"],
        }

    def _update_task(self, task_id: str, **kwargs) -> None:
        with self.tasks_lock:
            if task_id not in self.tasks:
                return
            self.tasks[task_id].update(kwargs)
            self.tasks[task_id]["update_time"] = self._utc_now()

    def get_task(self, task_id: str) -> Optional[Dict]:
        with self.tasks_lock:
            task = self.tasks.get(task_id)
            if task is None:
                return None
            return dict(task)

    # -------------------------
    # 开始导航
    # -------------------------
    def start_navigation(self, category_id: int) -> Dict:
        self.init_if_needed()

        category = get_category_by_id(category_id)
        if not category:
            raise ValueError(f"Unknown category_id: {category_id}")

        goal_pose = category["pose"]
        current_pose = self.get_current_pose()

        task_id = str(uuid.uuid4())
        task = {
            "task_id": task_id,
            "category_id": category["id"],
            "category_name": category["name"],
            "goal_pose": list(goal_pose),
            "start_pose": list(current_pose),
            "status": "starting",
            "distance_user": None,
            "distance_prod": round(self._distance(current_pose, goal_pose), 2),
            "navigation_time": 0,
            "update_time": self._utc_now(),
            "start_ts": time.time(),
            "stop_requested": False,
            "finished": False,
        }

        with self.tasks_lock:
            self.tasks[task_id] = task

        t = threading.Thread(
            target=self._run_navigation_task,
            args=(task_id,),
            daemon=True
        )
        t.start()

        return self._build_task_data(task)

    def _run_navigation_task(self, task_id: str) -> None:
        task = self.get_task(task_id)
        if not task:
            return

        goal_pose = task["goal_pose"]
        remaning = 3

        try:
            self.init_if_needed()

            if not self.ensure_localized():
                cur_pose = self.get_current_pose()
                self._update_task(
                    task_id,
                    status="failed",
                    # distance_user=round(self._distance(task["start_pose"], cur_pose), 2),
                    distance_prod=round(self._distance(cur_pose, goal_pose), 2),
                    navigation_time=int(time.time() - task["start_ts"]),
                    finished=True,
                )
                return

            cur_pose = self.get_current_pose()

            if not self.nav.check_path_reachability(goal_pose, cur_pose):
                self._update_task(
                    task_id,
                    status="failed",
                    # distance_user=round(self._distance(task["start_pose"], cur_pose), 2),
                    distance_prod=round(self._distance(cur_pose, goal_pose), 2),
                    navigation_time=int(time.time() - task["start_ts"]),
                    finished=True,
                )
                return

            self._update_task(task_id, status="navigating")
           
            while True:
                current_task = self.get_task(task_id)
                if not current_task:
                    return

                if current_task["stop_requested"]:
                    try:
                        if hasattr(self.nav, "stop_navigation"):
                            self.nav.stop_navigation()
                    except Exception:
                        pass

                    cur_pose = self.get_current_pose()
                    self._update_task(
                        task_id,
                        status="failed",
                        # distance_user=round(self._distance(task["start_pose"], cur_pose), 2),
                        distance_prod=round(self._distance(cur_pose, goal_pose), 2),
                        navigation_time=int(time.time() - task["start_ts"]),
                        finished=True,
                    )
                    return

                self.nav.navigate_to_goal(
                    goal_pose,
                    enable_collision_check=True,
                    is_blocking=False,
                    timeout=30
                )
                time.sleep(0.5)
                remaning -= 1

                cur_pose = self.get_current_pose()
                arrived = bool(self.nav.check_goal_arrival())

                self._update_task(
                    task_id,
                    status="arrived" if arrived else "navigating",
                    # distance_user=round(self._distance(task["start_pose"], cur_pose), 2),
                    distance_prod=round(self._distance(cur_pose, goal_pose), 2),
                    navigation_time=int(time.time() - task["start_ts"]) if not arrived else task["navigation_time"],
                    finished=arrived,
                )

                if arrived or remaning <= 0:
                    return

        except Exception:
            try:
                cur_pose = self.get_current_pose()
                # distance_user = round(self._distance(task["start_pose"], cur_pose), 2)
                distance_prod = round(self._distance(cur_pose, goal_pose), 2)
            except Exception:
                # distance_user = task["distance_user"]
                distance_prod = task["distance_prod"]

            self._update_task(
                task_id,
                status="failed",
                # distance_user=distance_user,
                distance_prod=distance_prod,
                navigation_time=int(time.time() - task["start_ts"]),
                finished=True,
            )

    # -------------------------
    # 查询状态
    # -------------------------
    def get_navigation_state(self, task_id: str) -> Dict:
        task = self.get_task(task_id)
        if not task:
            raise ValueError(f"Unknown task_id: {task_id}")

        if task["status"] in ("starting", "navigating"):
            try:
                cur_pose = self.get_current_pose()
                self._update_task(
                    task_id,
                    status="arrived" if self.nav.check_goal_arrival() else task["status"],
                    # distance_user=None,
                    distance_prod=round(self._distance(cur_pose, task["goal_pose"]), 2),
                    navigation_time=int(time.time() - task["start_ts"]),
                )
                task = self.get_task(task_id)
            except Exception:
                pass

        return self._build_task_data(task)

    # -------------------------
    # 停止导航
    # -------------------------
    def stop_navigation(self, task_id: str) -> Dict:
        task = self.get_task(task_id)
        if not task:
            raise ValueError(f"Unknown task_id: {task_id}")

        if task["finished"]:
            return {
                "category_id": str(task["category_id"]),
                "distance_user": task["distance_user"],
                "distance_prod": task["distance_prod"],
                "navigation_time": task["navigation_time"],
                "update_time": task["update_time"],
            }

        self._update_task(task_id, stop_requested=True)
        self.nav.stop_navigation()
        # 给后台线程一点时间收尾
        wait_start = time.time()
        while time.time() - wait_start < 3:
            latest = self.get_task(task_id)
            if latest and latest["finished"]:
                task = latest
                break
            time.sleep(0.1)

        task = self.get_task(task_id)
    

        return {
            "category_id": str(task["category_id"]),
            "distance_user": task["distance_user"],
            "distance_prod": task["distance_prod"],
            "navigation_time": task["navigation_time"],
            "update_time": task["update_time"],
        }