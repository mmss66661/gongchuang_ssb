"""Windows bench alignment of one yellow workpiece at fixed Z. Preview is read-only."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'build' / 'bench-live'
REFERENCE = OUTPUT / 'yellow-reference.json'
X_RANGE = (46650, 63689)
PIXEL_TOLERANCE = 6.0


class BenchError(RuntimeError):
    pass


@dataclass(frozen=True)
class Target:
    center: tuple[float, float]
    area: float
    bounds: tuple[int, int, int, int]
    clipped: bool


def locate_yellow(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (17, 95, 80), (39, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    height, width = mask.shape
    for contour in contours:
        area = cv2.contourArea(contour)
        if not 500 <= area <= width * height * .25:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if not .45 <= w / h <= 1.8 or area < .34 * w * h:
            continue
        moment = cv2.moments(contour)
        center = moment['m10'] / moment['m00'], moment['m01'] / moment['m00']
        clipped = (x <= 2 or y <= 2 or x + w >= width - 2 or y + h >= height - 2
                   or area < .5 * w * h)
        candidates.append(Target(center, area, (x, y, w, h), clipped))
    if len(candidates) != 1:
        raise BenchError(f'画面需要一个清晰的黄色物料，符合条件的区域有 {len(candidates)} 个')
    return candidates[0]


def annotated_preview(image, target, reference=None):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    x, y, w, h = target.bounds
    marker = tuple(round(v) for v in target.center)
    cv2.rectangle(image, (x, y), (x + w, y + h), (30, 215, 255), 2)
    cv2.drawMarker(image, marker, (0, 90, 255), cv2.MARKER_CROSS, 16, 2)
    if reference is not None:
        anchor = tuple(round(v) for v in reference['pixel'])
        cv2.drawMarker(image, anchor, (40, 255, 40), cv2.MARKER_CROSS, 20, 2)
    path = OUTPUT / 'yellow-target.jpg'
    if not cv2.imwrite(str(path), image):
        raise BenchError(f'无法保存预览 {path}')
    warning = '（边缘裁切或遮挡）' if target.clipped else ''
    print(f'目标中心 {target.center[0]:.1f}, {target.center[1]:.1f}{warning}，预览 {path}',
          flush=True)


class Camera:
    def __init__(self, index):
        backend = cv2.CAP_DSHOW if sys.platform == 'win32' else cv2.CAP_V4L2
        self.capture = cv2.VideoCapture(index, backend)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.capture.set(cv2.CAP_PROP_FPS, 30)
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

    def __enter__(self):
        if not self.capture.isOpened():
            self.capture.release()
            raise BenchError('无法打开机械臂摄像头')
        return self

    def __exit__(self, *_):
        self.capture.release()

    def sample(self, strict=True):
        targets = []
        for i in range(8):
            ok, frame = self.capture.read()
            if not ok or frame is None:
                raise BenchError('摄像头没有返回画面')
            if frame.shape[:2] != (720, 1280):
                raise BenchError(f'摄像头实际分辨率为 {frame.shape[1]}×{frame.shape[0]}，需要 1280×720')
            if i < 4:
                continue
            image = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
            targets.append(locate_yellow(image))
        target = targets[-1]
        if strict and (
            any(t.clipped for t in targets) or
            any(math.dist(t.center, target.center) > 4 for t in targets)
        ):
            raise BenchError('黄色物料被裁切或位置不稳定，停止对准')
        return image, target


@dataclass(frozen=True)
class Pose:
    x: int
    yaw: float
    z: int


def within_bounds(x, yaw):
    return X_RANGE[0] <= x <= X_RANGE[1] and math.isfinite(yaw)


class Arm:
    def __init__(self, port):
        import serial
        self.serial = serial.Serial(port=None, baudrate=115200, timeout=.1,
                                    write_timeout=.15)
        self.serial.port = port
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.open()
        self.next_id = int(time.monotonic() * 1000) % 1000000000

    def request(self, kind, timeout, **fields):
        self.next_id += 1
        request_id = self.next_id
        frame = dict(t=kind, id=request_id, **fields)
        self.serial.write((json.dumps(frame, separators=(',', ':'), allow_nan=False) + '\n').encode())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.serial.readline()
            try:
                event = json.loads(line)
            except (ValueError, UnicodeError):
                continue
            if not isinstance(event, dict) or event.get('id') != request_id:
                continue
            if event.get('ok') is not True:
                raise BenchError(event.get('data', {}).get('reason', '下位机拒绝指令'))
            return event.get('data', {})
        raise BenchError(f'{kind} 等待下位机回包超时')

    def pose(self, stationary=False):
        data = self.request('ping', 1.0)
        if 'plane' not in data:
            raise BenchError('主板固件没有平面对准接口，需要烧录新版 HEX')
        plane = data['plane']
        reason = data.get('plane_error')
        if plane is None or (reason and not (stationary and reason == 'axis_out_of_range')):
            reason = reason or '请核对 X/Z 使能、Z 停稳和达妙反馈'
            raise BenchError(f'平面反馈未就绪：{reason}')
        return Pose(plane['x'], plane['yaw_mdeg'] / 1000, plane['z'])

    def move(self, x, yaw, z):
        if not within_bounds(x, yaw):
            raise BenchError('本次横向目标超出范围')
        self.action(56, x, yaw, z)
        return self.pose()

    def action(self, code, x, yaw, z):
        reply = self.request('actuate', 5.2, mech=5, code=code,
                             params=dict(x=int(x), y=round(yaw, 3), z=int(z)))
        expected = 'plane_aligned' if code == 56 else 'gripper_open'
        if reply.get('stage') != expected:
            raise BenchError('收到的动作阶段与指令不符')


def checked_target(camera, reference):
    _, target = camera.sample()
    if target.clipped:
        raise BenchError('黄色物料被裁切或遮挡')
    ratio = target.area / reference['area']
    if not .55 <= ratio <= 1.8:
        raise BenchError('黄色物料轮廓与记录时差异过大')
    return np.array(target.center)


def estimate_response(arm, camera, start, reference):
    columns = []
    for axis in ('x', 'yaw'):
        observed = arm.pose()
        initial = checked_target(camera, reference)
        dx = 600 if observed.x + 600 <= X_RANGE[1] else -600
        dy = 1.6
        after = arm.move(observed.x + (dx if axis == 'x' else 0),
                         observed.yaw + (dy if axis == 'yaw' else 0), start.z)
        shifted = checked_target(camera, reference)
        delta = (after.x - observed.x) / 1000 if axis == 'x' else after.yaw - observed.yaw
        if abs(delta) < .15 or np.linalg.norm(shifted - initial) < 1.5:
            raise BenchError(f'{axis} 试探时没有读到足够的物料像素位移')
        columns.append((shifted - initial) / delta)
        arm.move(start.x, start.yaw, start.z)
    matrix = np.column_stack(columns)
    if not np.isfinite(matrix).all() or np.linalg.cond(matrix) > 14:
        raise BenchError('当前画面的两轴响应无法可靠区分')
    return matrix


def align(arm, camera, reference):
    initial = arm.pose()
    if abs(initial.z - reference['z']) > 64:
        raise BenchError('当前 Z 与记录目标时高度不同，请使用同一固定高度')
    setpoint = np.array(reference['pixel'])
    response = None
    last_error = None
    for _ in range(14):
        current = checked_target(camera, reference)
        error = np.linalg.norm(setpoint - current)
        current_pose = arm.pose()
        if error <= PIXEL_TOLERANCE:
            arm.move(current_pose.x, current_pose.yaw, initial.z)
            verified_error = np.linalg.norm(setpoint - checked_target(camera, reference))
            if verified_error > PIXEL_TOLERANCE:
                raise BenchError('张爪前复核发现目标偏离')
            arm.action(57, current_pose.x, current_pose.yaw, initial.z)
            return float(verified_error)
        if response is None:
            response = estimate_response(arm, camera, initial, reference)
            continue
        if last_error is not None and error >= last_error - 1:
            raise BenchError('移动后像素误差未减小')
        last_error = error
        dx, dy = np.linalg.solve(response, setpoint - current)
        factor = min(.65, .9 / max(abs(dx), .001), 1.5 / max(abs(dy), .001))
        x = current_pose.x + round(1000 * dx * factor)
        yaw = current_pose.yaw + dy * factor
        if abs(x - initial.x) > 10000 or abs(yaw - initial.yaw) > 12:
            raise BenchError('当前物料不在本次近距离调试范围')
        if abs(x - current_pose.x) <= 64 and abs(yaw - current_pose.yaw) <= .45:
            raise BenchError('剩余像素误差超过阈值，机械臂已到本次调试分辨率')
        arm.move(x, yaw, initial.z)
    raise BenchError('多次对准后仍未到达目标，夹爪未张开')


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(errors='backslashreplace')
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--teach', action='store_true', help='黄色物料已在夹爪正下方时记录图像基准')
    mode.add_argument('--execute', action='store_true', help='在记录过的固定 Z 高度对准并张爪')
    mode.add_argument('--open-centered', action='store_true', help='物料已对准时只张爪')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--port', default='COM28')
    args = parser.parse_args()

    try:
        reference = json.loads(REFERENCE.read_text(encoding='utf-8')) if REFERENCE.exists() else None
        if (args.execute or args.open_centered) and reference is None:
            raise BenchError('还没有固定 Z 的对准基准，请先在物料位于夹爪正下方时运行 --teach')
        with Camera(args.camera) as camera:
            image, target = camera.sample(strict=args.teach or args.execute or args.open_centered)
            annotated_preview(image, target, reference)
            if not (args.teach or args.execute or args.open_centered):
                return 0
            arm = Arm(args.port)
            try:
                if args.teach:
                    pose = arm.pose(stationary=True)
                    REFERENCE.write_text(json.dumps(dict(pixel=target.center, area=target.area,
                                                         z=pose.z), indent=2), encoding='utf-8')
                    print(f'已记录 Z={pose.z} 的图像基准 {REFERENCE}')
                elif args.open_centered:
                    pose = arm.pose(stationary=True)
                    if abs(pose.z - reference['z']) > 64:
                        raise BenchError('当前 Z 与图像基准高度不符')
                    error = np.linalg.norm(np.array(reference['pixel']) - checked_target(camera, reference))
                    if error > PIXEL_TOLERANCE:
                        raise BenchError('物料未对准，未发送张爪指令')
                    arm.action(57, pose.x, pose.yaw, pose.z)
                    print(f'图像误差 {error:.1f}px，已收到原位张爪完成回包')
                else:
                    try:
                        error = align(arm, camera, reference)
                        print(f'图像误差 {error:.1f}px，已收到张爪完成回包', flush=True)
                    except (Exception, KeyboardInterrupt):
                        try:
                            arm.request('stop', .6, mech=5)
                        except (BenchError, OSError) as stop_error:
                            print(f'没有收到停机确认：{stop_error}', file=sys.stderr)
                        raise
            finally:
                arm.serial.close()
    except (BenchError, OSError, ValueError, KeyboardInterrupt) as error:
        print(f'对准未完成：{error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
