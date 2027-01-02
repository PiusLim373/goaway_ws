#!/usr/bin/env python3
"""Sim2Sim stand-in for the robot's front camera: GET http://127.0.0.1:8091/front.jpg, the same
address as goaway_camera on the robot. It draws the simulator's scene from the robot's pose, which
it reads through rosbridge, and only when a picture is asked for.

Started by run_mock_robot.sh, in the conda env unitree_rl_mjlab (mujoco, websockets, PIL):
    python devops/sim_camera.py --config <simulator config> --mjlab <unitree_rl_mjlab>
"""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import os
from pathlib import Path
import re
import threading
import time

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from websockets.sync.client import connect  # noqa: E402

CAMERA_POS = (0.326, 0.0, 0.043)   # front camera on the trunk, from the Go2's URDF
# Camera axes (x right, y up, z back) in the trunk's frame: looks forward
LOOK = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
FOV_Y = 60.0
SIZE = (1280, 720)
STALE_SEC = 2.0
PERIOD_MS = 200


class Pose:
    """The newest base pose and joint angles, from rosbridge."""

    def __init__(self, url):
        self.url = url
        self.pos = self.quat = self.joints = None
        self.at = 0.0
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        topics = {'/sportmodestate': 'unitree_go/SportModeState', '/lowstate': 'unitree_go/LowState'}
        while True:
            try:
                with connect(self.url, max_size=None) as ws:
                    for topic, kind in topics.items():
                        ws.send(json.dumps({'op': 'subscribe', 'topic': topic, 'type': kind,
                                            'throttle_rate': PERIOD_MS, 'queue_length': 1}))
                    for text in ws:
                        self._take(json.loads(text))
            except Exception:   # rosbridge not up yet, or restarted
                time.sleep(2.0)

    def _take(self, m):
        msg = m.get('msg')
        if m.get('topic') == '/sportmodestate':
            self.pos = np.array(msg['position'])
            self.at = time.monotonic()
        elif m.get('topic') == '/lowstate':
            self.quat = np.array(msg['imu_state']['quaternion'])   # w x y z
            self.joints = [j['q'] for j in msg['motor_state'][:12]]

    def ready(self):
        return self.pos is not None and self.quat is not None \
            and time.monotonic() - self.at < STALE_SEC


class Camera:

    def __init__(self, scene):
        spec = mujoco.MjSpec.from_file(str(scene))
        spec.visual.global_.offwidth, spec.visual.global_.offheight = SIZE
        spec.worldbody.add_camera(name='front_stand_in', fovy=FOV_Y)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, 'front_stand_in')
        self.renderer = None

    def jpeg(self, pose):
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, pose.quat)
        rot = rot.reshape(3, 3)
        self.data.qpos[:3] = pose.pos
        self.data.qpos[3:7] = pose.quat
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, (rot @ LOOK).flatten())
        self.model.cam_pos[self.id] = pose.pos + rot @ np.array(CAMERA_POS)
        self.model.cam_quat[self.id] = quat
        mujoco.mj_forward(self.model, self.data)
        if self.renderer is None:   # in the thread that draws
            self.renderer = mujoco.Renderer(self.model, height=SIZE[1], width=SIZE[0])
        self.renderer.update_scene(self.data, camera='front_stand_in')
        out = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(out, 'JPEG', quality=85)
        return out.getvalue()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--mjlab', type=Path, required=True)
    ap.add_argument('--rosbridge', default='ws://127.0.0.1:9090')
    ap.add_argument('--port', type=int, default=8091)
    args = ap.parse_args()
    scene = re.search(r'^robot_scene:\s*"([^"]+)"', args.config.read_text(), re.M).group(1)
    camera, pose = Camera(args.mjlab / scene), Pose(args.rosbridge)

    class Handler(BaseHTTPRequestHandler):

        def do_GET(self):
            code, kind, body = 200, 'image/jpeg', b''
            if self.path.split('?')[0] != '/front.jpg':
                code, kind, body = 404, 'application/json', b'{"error": "no such camera"}'
            elif not pose.ready():
                code, kind, body = 503, 'application/json', b'{"error": "no pose from the simulator"}'
            else:
                body = camera.jpeg(pose)
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    print(f'sim_camera: {scene} on http://127.0.0.1:{args.port}/front.jpg', flush=True)
    HTTPServer(('127.0.0.1', args.port), Handler).serve_forever()   # one thread: one GL context


if __name__ == '__main__':
    main()
