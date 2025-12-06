
import asyncio
import base64
import io
import threading
import time
from typing import List, Dict, Any

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Log

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
    QoSPresetProfiles,
)

from PIL import Image
import numpy as np


app = FastAPI()
app.add_middleware(
    CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"]
)


class WebNavServer(Node):
    def __init__(self):
        super().__init__("web_nav_server")

        # Parameters
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("pose_topic", "/amcl_pose")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("scale", 2)
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("goal_pose_topic", "/goal_pose")

        self.map_topic = (
            self.get_parameter("map_topic").get_parameter_value().string_value
        )
        self.pose_topic = (
            self.get_parameter("pose_topic").get_parameter_value().string_value
        )
        self.scan_topic = (
            self.get_parameter("scan_topic").get_parameter_value().string_value
        )
        self.frame_id = (
            self.get_parameter("frame_id").get_parameter_value().string_value
        )
        try:
            self.base_scale = int(
                self.get_parameter("scale").get_parameter_value().integer_value
            )
        except Exception:
            self.base_scale = 2
        self.plan_topic = (
            self.get_parameter("plan_topic").get_parameter_value().string_value
        )
        self.goal_pose_topic = (
            self.get_parameter("goal_pose_topic").get_parameter_value().string_value
        )

        # Subscriptions
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, self.map_topic, self.on_map, map_qos)
        self.create_subscription(
            PoseWithCovarianceStamped, self.pose_topic, self.on_pose, 10
        )
        self.create_subscription(Path, self.plan_topic, self.on_path, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self.on_scan, QoSPresetProfiles.SENSOR_DATA.value
        )
        self.create_subscription(Log, "/rosout", self.on_rosout, 50)

        # Publishers & actions
        self.action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.goal_pose_pub = self.create_publisher(
            PoseStamped, self.goal_pose_topic, 10
        )

        # Runtime state
        self.map_msg = None
        self.base_map_img = None
        self.map_png_b64 = None
        self.robot_pose = None
        self.path_msg = None
        self.scan_points_world = []
        self.current_goal_handle = None
        self.last_goal_pose = None

        # Websocket clients storage (renamed to avoid conflict with any read-only property named `clients`)
        self.ws_clients: List[WebSocket] = []

    # ----- ROS callbacks -----
    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg
        try:
            self.base_map_img = self.occupancygrid_to_image(msg, self.base_scale)
            buf = io.BytesIO()
            self.base_map_img.save(buf, format="PNG")
            self.map_png_b64 = base64.b64encode(buf.getvalue()).decode("ascii")
        except Exception as e:
            self.get_logger().error(f"Failed to render map: {e}")

    def on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        xq, yq, zq, wq = (
            p.orientation.x,
            p.orientation.y,
            p.orientation.z,
            p.orientation.w,
        )
        import math

        yaw = math.atan2(2 * (wq * zq + xq * yq), 1 - 2 * (yq * yq + zq * zq))
        self.robot_pose = (p.position.x, p.position.y, yaw)

    def on_path(self, msg: Path):
        self.path_msg = msg

    def on_scan(self, msg: LaserScan):
        if self.robot_pose is None:
            return
        x0, y0, yaw0 = self.robot_pose
        pts = []
        angle = msg.angle_min
        for r in msg.ranges:
            if np.isfinite(r):
                rx = r * np.cos(angle)
                ry = r * np.sin(angle)
                wx = x0 + rx * np.cos(yaw0) - ry * np.sin(yaw0)
                wy = y0 + rx * np.sin(yaw0) + ry * np.cos(yaw0)
                pts.append([float(wx), float(wy)])
            angle += msg.angle_increment
        self.scan_points_world = pts[:2000]

    def on_rosout(self, msg: Log):
        pass

    # ----- Helpers -----
    def occupancygrid_to_image(self, grid: OccupancyGrid, scale: int = 2):
        w, h = grid.info.width, grid.info.height
        data = np.array(grid.data, dtype=np.int16).reshape(h, w)
        img = np.zeros((h, w), dtype=np.uint8)
        img[:] = 127
        img[data == 0] = 255
        img[data >= 50] = 0
        img = np.flipud(img)  # ROS map origin is bottom-left; flip for display
        pil = Image.fromarray(img, mode="L")
        if scale > 1:
            pil = pil.resize((w * scale, h * scale), resample=Image.NEAREST)
        return pil.convert("RGB")

    # ----- Actions -----
    async def send_goal(self, x: float, y: float, yaw: float):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qz = float(np.sin(yaw / 2.0))
        qw = float(np.cos(yaw / 2.0))
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        if not self.action_client.wait_for_server(timeout_sec=2.0):
            return {"ok": False, "error": "Action server not available"}

        self.last_goal_pose = (x, y, yaw)
        fut = self.action_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)
        return {"ok": True}

    def _on_goal_response(self, future):
        gh = future.result()
        if not gh.accepted:
            self.current_goal_handle = None
            return
        self.current_goal_handle = gh
        gh.get_result_async().add_done_callback(
            lambda f: setattr(self, "current_goal_handle", None)
        )

    async def cancel_goal(self):
        if self.current_goal_handle:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception:
                pass
        self.current_goal_handle = None

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qz = float(np.sin(yaw / 2.0))
        qw = float(np.cos(yaw / 2.0))
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = (np.deg2rad(10.0)) ** 2
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)

    def snapshot(self) -> Dict[str, Any]:
        d = {
            "map_png_b64": self.map_png_b64,
            "map_meta": None,
            "pose": None,
            "path": None,
            "scan": None,
            "base_scale": self.base_scale,
        }
        if self.map_msg:
            info = self.map_msg.info
            d["map_meta"] = {
                "width": info.width,
                "height": info.height,
                "resolution": info.resolution,
                "origin": {
                    "x": info.origin.position.x,
                    "y": info.origin.position.y,
                },
            }
        if self.robot_pose:
            x, y, yaw = self.robot_pose
            d["pose"] = {"x": x, "y": y, "yaw": yaw}
        if self.path_msg:
            d["path"] = [
                [p.pose.position.x, p.pose.position.y] for p in self.path_msg.poses
            ]
        if self.scan_points_world:
            d["scan"] = self.scan_points_world
        return d


# ----- FastAPI lifecycle -----
nav_node = None


@app.on_event("startup")
async def startup_event():
    global nav_node
    rclpy.init()
    nav_node = WebNavServer()

    def spin():
        while rclpy.ok():
            rclpy.spin_once(nav_node, timeout_sec=0.05)
            time.sleep(0.01)

    threading.Thread(target=spin, daemon=True).start()
    asyncio.create_task(broadcaster())


@app.on_event("shutdown")
async def shutdown_event():
    global nav_node
    if nav_node:
        nav_node.destroy_node()
    rclpy.shutdown()


# ----- HTTP routes -----
@app.get("/")
async def index():
    return FileResponse("static/index.html")


@app.get("/static/{path:path}")
async def static_files(path: str):
    return FileResponse(f"static/{path}")


# ----- WebSocket -----
@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    if nav_node:
        nav_node.ws_clients.append(ws)
    try:
        while True:
            # Client may send pings or small messages; we just consume them
            await ws.receive_text()
    except WebSocketDisconnect:
        if nav_node and ws in nav_node.ws_clients:
            nav_node.ws_clients.remove(ws)


async def broadcaster():
    """Periodically push snapshot to all connected websocket clients."""
    while True:
        await asyncio.sleep(0.1)
        if not nav_node:
            continue
        snap = nav_node.snapshot()
        bad = []
        for ws in list(nav_node.ws_clients):
            try:
                await ws.send_json(snap)
            except Exception:
                bad.append(ws)
        for ws in bad:
            try:
                nav_node.ws_clients.remove(ws)
            except ValueError:
                pass


# ----- REST API -----
@app.post("/api/goal")
async def api_goal(payload: Dict[str, float]):
    if not nav_node:
        return {"ok": False, "error": "node not ready"}
    return await nav_node.send_goal(
        float(payload.get("x")), float(payload.get("y")), float(payload.get("yaw"))
    )


@app.post("/api/initialpose")
async def api_initialpose(payload: Dict[str, float]):
    if not nav_node:
        return {"ok": False}
    nav_node.publish_initial_pose(
        float(payload.get("x")), float(payload.get("y")), float(payload.get("yaw"))
    )
    return {"ok": True}


@app.post("/api/stop")
async def api_stop():
    if not nav_node:
        return {"ok": False}
    await nav_node.cancel_goal()
    nav_node.last_goal_pose = None
    return {"ok": True}


@app.post("/api/pause")
async def api_pause():
    if not nav_node:
        return {"ok": False}
    await nav_node.cancel_goal()
    return {"ok": True}


@app.post("/api/resume")
async def api_resume():
    if not nav_node or not nav_node.last_goal_pose:
        return {"ok": False}
    x, y, yaw = nav_node.last_goal_pose
    return await nav_node.send_goal(x, y, yaw)

