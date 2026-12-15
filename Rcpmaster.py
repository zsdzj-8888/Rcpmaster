import serial
import serial.tools.list_ports
import time
import math
import os
import random
import threading
import queue
import tkinter as tk
from tkinter import ttk, scrolledtext, LabelFrame

os.system("color")


class SerialProtocol:
    HEAD = 0xff
    ADDR_CMD = 0xfc
    ADDR_REPLY = 0xfb

    def __init__(self):
        self._rx_buf = bytearray()
        self.bad = 0          # 校验失败的帧数，用来判断串口丢字节

    @staticmethod
    def pack_frame(func: int, data: bytes = b'', addr: int = ADDR_CMD) -> bytes:
        func &= 0xff
        length = (3 + len(data)) & 0xff
        frame = bytearray([SerialProtocol.HEAD, addr & 0xff, length, func])
        frame.extend(data)
        checksum = (length + func + sum(data)) & 0xff
        frame.append(checksum)
        return bytes(frame)

    @staticmethod
    def calc_checksum(length: int, func: int, data: bytes) -> int:
        return (length + func + sum(data)) & 0xff

    def feed_data(self, raw: bytes) -> list:
        self._rx_buf.extend(raw)
        result = []
        while len(self._rx_buf) >= 4:
            if self._rx_buf[0] != self.HEAD:
                self._rx_buf.pop(0)
                continue
            addr = self._rx_buf[1]
            if addr not in (self.ADDR_CMD, self.ADDR_REPLY):
                self._rx_buf.pop(0)
                continue
            length = self._rx_buf[2]
            total_len = 2 + length
            if len(self._rx_buf) < total_len:
                break
            func = self._rx_buf[3]
            data_len = length - 3
            data = bytes(self._rx_buf[4:4+data_len])
            rx_checksum = self._rx_buf[total_len-1]
            if self.calc_checksum(length, func, data) == rx_checksum:
                result.append({
                    "addr": addr,
                    "func": func,
                    "data": data,
                    "raw": bytes(self._rx_buf[:total_len])
                })
                del self._rx_buf[:total_len]
            else:
                self.bad += 1
                self._rx_buf.pop(0)
        return result

    def reset(self):
        self._rx_buf.clear()


class SerialTool:
    def list_all_serial(self):
        ports = []
        for p in serial.tools.list_ports.comports():
            ports.append({"port": p.device, "desc": p.description})
        return ports

    def auto_select_serial(self, keyword=None):
        port_list = self.list_all_serial()
        if not port_list:
            return None
        if keyword is not None:
            for item in port_list:
                if keyword.lower() in item["desc"].lower():
                    return item["port"]
        return port_list[0]["port"]

    def open_serial(self, port, baud=115200, timeout=0.05):
        try:
            ser = serial.Serial(
                port=port,
                baudrate=baud,
                timeout=timeout,
                write_timeout=0.2
            )
            return ser
        except Exception as e:
            print(f"open fail: {e}")
            return None

    def serial_send(self, ser, data: bytes):
        if ser is None or not ser.is_open:
            return False
        try:
            ser.write(data)
            return True
        except Exception as e:
            print(f"send err: {e}")
            return False

    def serial_read(self, ser, n=None):
        if ser is None or not ser.is_open:
            return b""
        if n is None:
            return ser.read_all()
        return ser.read(n)


class AxisKalman:
    """单轴 2 状态卡尔曼：状态 = [角度, 陀螺零偏]

    经典姿态卡尔曼（Lauszus 版）：
      predict: angle += dt * (rate - bias)
      update : 用加速度/磁力计算出的角度做观测，同时估计出陀螺零偏
    """

    def __init__(self, q_angle=0.001, q_bias=0.003, r_measure=0.03):
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r = r_measure
        self.angle = 0.0
        self.bias = 0.0
        self.P00 = self.P01 = self.P10 = self.P11 = 0.0

    def reset(self, angle=0.0):
        self.angle = angle
        self.bias = 0.0
        self.P00 = self.P01 = self.P10 = self.P11 = 0.0

    def update(self, meas, rate, dt):
        if dt <= 0.0:
            return self.angle

        # --- 预测 ---
        rate -= self.bias
        self.angle += dt * rate

        self.P00 += dt * (dt * self.P11 - self.P01 - self.P10 + self.q_angle)
        self.P01 -= dt * self.P11
        self.P10 -= dt * self.P11
        self.P11 += self.q_bias * dt

        # --- 更新 ---
        s = self.P00 + self.r
        if s == 0.0:
            return self.angle
        k0 = self.P00 / s
        k1 = self.P10 / s

        y = meas - self.angle
        self.angle += k0 * y
        self.bias += k1 * y

        p00, p01 = self.P00, self.P01
        self.P00 -= k0 * p00
        self.P01 -= k0 * p01
        self.P10 -= k1 * p00
        self.P11 -= k1 * p01
        return self.angle


class Attitude9D:
    """九轴姿态：加速度 + 陀螺 + 磁力计，三轴各自卡尔曼

    - Roll / Pitch：加速度算倾角做观测，陀螺积分做预测
    - Yaw：磁力计做倾角补偿后的航向做观测，Z 轴陀螺做预测
    加速度在自由落体/剧烈冲击（模长不在 0.5~2 g）时不做观测，防止姿态被打飞。
    """

    def __init__(self, yaw_sign=1.0, declination=0.0):
        self.roll = AxisKalman(q_angle=0.001, q_bias=0.003, r_measure=0.004)
        self.pitch = AxisKalman(q_angle=0.001, q_bias=0.003, r_measure=0.004)
        # 磁力计噪声大、更新慢，R 给大一点（标定后可再降）
        self.yaw = AxisKalman(q_angle=0.001, q_bias=0.003, r_measure=0.05)

        self.yaw_sign = yaw_sign        # 航向方向反了改成 -1
        self.declination = declination  # 磁偏角（度）

        self.acc = [0.0, 0.0, 1.0]
        self.gyro = [0.0, 0.0, 0.0]
        self.mag = None          # 标定后的磁场（Gauss），融合用这个
        self.mag_raw = None      # 原始磁场，显示/标定用
        self.mag_off = [0.0, 0.0, 0.0]   # 硬磁补偿（min/max 中点）
        self.mag_scale = [1.0, 1.0, 1.0]  # 软铁：把 X/Y 椭圆拉成圆
        self.mag_flip = [1.0, 1.0, 1.0]  # 逐轴取反，芯片装反了就用它
        self.mag_hdg = None      # 最近一次倾角补偿磁航向
        self.mag_t = 0.0
        self.calibrating = False
        self.cal_until = 0.0
        self.cal_pts = 0
        self._cal_samples = []
        self._cal_min = [0.0, 0.0, 0.0]
        self._cal_max = [0.0, 0.0, 0.0]
        self.t_prev = None
        self.inited = False
        self.frames = 0
        self.mag_used = 0

        self._last_hdg = None       # 上一次磁航向（连续化用）
        self._hdg_cont = 0.0        # 连续化后的观测值
        self.yaw_c = 0.0            # 连续域偏航角

    # ---------- 内部工具 ----------
    @staticmethod
    def _wrap(a):
        while a > 180.0:
            a -= 360.0
        while a < -180.0:
            a += 360.0
        return a

    def _cont(self, hdg):
        if self._last_hdg is None:
            self._last_hdg = hdg
            self._hdg_cont = hdg
            return hdg
        d = hdg - self._last_hdg
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        self._last_hdg = hdg
        self._hdg_cont += d
        return self._hdg_cont

    def _mag_heading(self, now):
        if self.mag is None or (now - self.mag_t) > 1.0:
            return None
        mx, my, mz = self.mag
        if abs(mx) + abs(my) + abs(mz) < 0.05:
            return None

        r = math.radians(self.roll.angle)
        p = math.radians(self.pitch.angle)

        # 倾角补偿：把磁场旋回水平面
        xh = mx * math.cos(p) + mz * math.sin(p)
        yh = (mx * math.sin(r) * math.sin(p) + my * math.cos(r)
              - mz * math.sin(r) * math.cos(p))
        hdg = math.degrees(math.atan2(-yh, xh)) * self.yaw_sign + self.declination
        hdg = self._wrap(hdg)
        self.mag_hdg = hdg
        return hdg

    # ---------- 硬磁/软铁标定：水平转一圈，用最小二乘圆拟合求圆心 ----------
    def cal_start(self, seconds=60.0):
        self._cal_samples = []
        self._cal_min = [1e9, 1e9, 1e9]
        self._cal_max = [-1e9, -1e9, -1e9]
        self.cal_pts = 0
        self.cal_until = time.time() + seconds   # 保险上限，正常靠手动“停止并应用”
        self.calibrating = True

    def _cal_track(self, m):
        self.cal_pts += 1
        if len(self._cal_samples) < 4000:
            self._cal_samples.append((m[0], m[1], m[2]))
        for i in range(3):
            if m[i] < self._cal_min[i]:
                self._cal_min[i] = m[i]
            if m[i] > self._cal_max[i]:
                self._cal_max[i] = m[i]

    def cal_ranges(self):
        if self.cal_pts < 1:
            return None
        return [self._cal_max[i] - self._cal_min[i] for i in range(3)]

    @staticmethod
    def _circle_fit(pts):
        """Kasa 圆拟合（去均值），返回 (cx, cy, r, rms)"""
        n = len(pts)
        mu = sum(p[0] for p in pts) / n
        mv = sum(p[1] for p in pts) / n
        u = [(p[0] - mu, p[1] - mv) for p in pts]
        suu = sum(a * a for a, b in u)
        svv = sum(b * b for a, b in u)
        suv = sum(a * b for a, b in u)
        suw = sum(a * (a * a + b * b) for a, b in u)
        svw = sum(b * (a * a + b * b) for a, b in u)
        sw = sum(a * a + b * b for a, b in u)
        det = suu * svv - suv * suv
        if abs(det) < 1e-12:
            return None
        a = (suw * svv - svw * suv) / det
        b = (svw * suu - suw * suv) / det
        c = sw / n
        rad2 = c + a * a + b * b
        if rad2 <= 0:
            return None
        r = math.sqrt(rad2)
        rms = math.sqrt(sum((math.hypot(px - a, py - b) - r) ** 2 for px, py in u) / n)
        return mu + a, mv + b, r, rms

    @staticmethod
    def _circle_3pt(p1, p2, p3):
        """三点定圆，退化返回 None"""
        ax, ay = p1
        bx, by = p2
        cx, cy = p3
        d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
        if abs(d) < 1e-9:
            return None
        a2 = ax * ax + ay * ay
        b2 = bx * bx + by * by
        c2 = cx * cx + cy * cy
        ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
        uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
        return ux, uy, math.hypot(ax - ux, ay - uy)

    @staticmethod
    def _circle_refine(pts, cx, cy, r, iters=15):
        """几何最小二乘（Gauss-Newton）精修圆心，弧段缺一块也不偏"""
        def solve3(A, b):
            def det3(M):
                return (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
                        - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
                        + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]))
            D = det3(A)
            if abs(D) < 1e-12:
                return None
            out = []
            for col in range(3):
                M = [row[:] for row in A]
                for i in range(3):
                    M[i][col] = b[i]
                out.append(det3(M) / D)
            return out

        for _ in range(iters):
            A = [[0.0] * 3 for _ in range(3)]
            b = [0.0] * 3
            for px, py in pts:
                dx = px - cx
                dy = py - cy
                d = math.hypot(dx, dy)
                if d < 1e-9:
                    continue
                j = (-dx / d, -dy / d, -1.0)
                e = d - r
                for i in range(3):
                    b[i] += j[i] * e
                    for k in range(3):
                        A[i][k] += j[i] * j[k]
            sol = solve3(A, b)
            if sol is None:
                break
            cx -= sol[0]
            cy -= sol[1]
            r -= sol[2]
            if abs(sol[0]) + abs(sol[1]) < 1e-6:
                break
        n = len(pts)
        rms = math.sqrt(sum((math.hypot(px - cx, py - cy) - r) ** 2 for px, py in pts) / n)
        return cx, cy, r, rms

    def cal_apply(self):
        """圆拟合求硬磁中心（带野点剔除），返回 (成功?, 说明文字)"""
        self.calibrating = False
        pts = self._cal_samples
        if len(pts) < 20:
            return False, f"只采到 {len(pts)} 个磁场点，磁场帧没正常返回，先确认 0x03/03 有数据"

        sz = self._cal_max[2] - self._cal_min[2]
        if sz > 0.35:
            return False, (f"标定时 Z 变化了 {sz:.2f} G，说明板子被抬起或倾斜过。"
                           f"请把板子平放在桌面上，只绕竖直轴慢慢转一圈再试")

        # RANSAC：随便取三点定圆，谁的“内点”最多就认谁——野点再多也带不偏
        best = None            # (内点数, cx, cy, r)
        tol = 0.05             # 50 mG，传感器噪声量级
        m = len(pts)
        for _ in range(300):
            i1, i2, i3 = random.sample(range(m), 3)
            c = self._circle_3pt((pts[i1][0], pts[i1][1]),
                                 (pts[i2][0], pts[i2][1]),
                                 (pts[i3][0], pts[i3][1]))
            if c is None:
                continue
            ux, uy, rr = c
            if rr < 0.08 or rr > 3.0:
                continue
            inl = sum(1 for p in pts if abs(math.hypot(p[0] - ux, p[1] - uy) - rr) < tol)
            if best is None or inl > best[0]:
                best = (inl, ux, uy, rr)
        if best is None or best[0] < 20:
            return False, (f"找不到合适的圆（内点 {0 if best is None else best[0]} 个）："
                           f"转的角度不够或磁场抖动太大，平放板子再慢慢转一圈")

        _, cx, cy, r = best
        # 用内点做几何精修，再剔一次野点
        inlpts = [(p[0], p[1]) for p in pts
                  if abs(math.hypot(p[0] - cx, p[1] - cy) - r) < tol * 2]
        if len(inlpts) < 20:
            inlpts = [(p[0], p[1]) for p in pts]
        cx, cy, r, rms = self._circle_refine(inlpts, cx, cy, r)
        keep = [(p[0], p[1]) for p in pts
                if abs(math.hypot(p[0] - cx, p[1] - cy) - r) < 0.18 * max(r, 0.02)]
        if len(keep) >= 20 and len(keep) < len(inlpts):
            cx, cy, r, rms = self._circle_refine(keep, cx, cy, r)
            inlpts = keep
        n_keep = len(inlpts)

        if r < 0.08:
            return False, (f"转圈半径只有 {r:.3f} G，水平磁场几乎没变化——"
                           f"X/Y 范围 {self._cal_max[0]-self._cal_min[0]:.3f}/"
                           f"{self._cal_max[1]-self._cal_min[1]:.3f} G")
        if max(abs(cx), abs(cy)) > 2.0:
            return False, f"偏移量异常大（{cx:+.2f}, {cy:+.2f} G），检查是不是挨着电机/磁铁"

        # 椭圆度：去偏后两轴跨度不等就归一化（软铁）
        ex = self._cal_max[0] - self._cal_min[0]
        ey = self._cal_max[1] - self._cal_min[1]
        rr = (ex + ey) * 0.5
        if ex > 1e-6 and ey > 1e-6 and 0.5 < ex / ey < 2.0:
            self.mag_scale = [rr / ex, rr / ey, 1.0]
        else:
            self.mag_scale = [1.0, 1.0, 1.0]

        # 水平转一圈测不出 Z 的零点，Z 保持 0（倾斜时航向会有几个度误差）
        self.mag_off = [cx, cy, 0.0]
        self._last_hdg = None
        return True, (f"{n_keep} 点（剔掉 {len(pts)-n_keep} 个野点）；"
                      f"圆心 offset = ({cx:+.3f}, {cy:+.3f}, +0.000) G；"
                      f"半径 {r:.3f} G；残差 {rms*1000:.0f} mG；"
                      f"软铁 scale = ({self.mag_scale[0]:.2f}, {self.mag_scale[1]:.2f})")

    def _init_from_acc(self, now):
        ax, ay, az = self.acc
        self.roll.reset(math.degrees(math.atan2(ay, az)))
        self.pitch.reset(math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az))))
        hdg = self._mag_heading(now)
        self.yaw.reset(0.0 if hdg is None else hdg)
        self.yaw_c = 0.0 if hdg is None else hdg
        self.t_prev = now
        self.inited = True

    # ---------- 数据入口 ----------
    def feed(self, acc, gyro, mag, now):
        if acc is not None:
            self.acc = acc
        if gyro is not None:
            self.gyro = gyro
        if mag is not None:
            # mag_flip：芯片安装方向未知时逐轴取反（通常只需要翻 Z）
            m = [mag[i] * self.mag_flip[i] for i in range(3)]
            self.mag_raw = m
            if self.calibrating:
                self._cal_track(m)
            self.mag = [(m[i] - self.mag_off[i]) * self.mag_scale[i] for i in range(3)]
            self.mag_t = now

        if acc is None and gyro is None:
            return

        self.frames += 1

        if not self.inited:
            self._init_from_acc(now)
            return

        dt = now - self.t_prev
        if dt <= 0.0005 or dt > 0.6:      # 卡顿/断帧就重同步，别硬积分
            self.t_prev = now
            return
        self.t_prev = now

        ax, ay, az = self.acc
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        roll_m = math.degrees(math.atan2(ay, az))
        pitch_m = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        if not (0.5 < norm < 2.0):
            roll_m = self.roll.angle
            pitch_m = self.pitch.angle

        self.roll.angle = self.roll.update(roll_m, self.gyro[0], dt)
        self.pitch.angle = self.pitch.update(pitch_m, self.gyro[1], dt)

        hdg = self._mag_heading(now)
        if hdg is None:
            # 没有磁场：纯陀螺积分的自由漂移
            self.yaw_c += self.gyro[2] * dt
            self.yaw.angle = self.yaw_c
        else:
            self.mag_used += 1
            self.yaw_c = self.yaw.update(self._cont(hdg), self.gyro[2], dt)

    # ---------- 输出 ----------
    def euler(self):
        r = self._wrap(self.roll.angle)
        p = self._wrap(self.pitch.angle)
        y = self._wrap(self.yaw_c)
        return r, p, y

    def mag_fresh(self, now=None):
        """磁场是否还在更新（时间基准统一用 perf_counter，别和 time.time 混）"""
        if self.mag is None:
            return False
        return ((time.perf_counter() if now is None else now) - self.mag_t) <= 1.0


class View3D:
    """透视 3D 小场景：地面网格 + 指北针 + 磁力矢量 + 线框小车

    机体轴沿用 IMU 约定：x 前、y 右、z 下（水平静止时加速度 ≈ (0, 0, 1g)）
    世界显示轴：E 东、N 北、U 上；相机固定斜俯视。
    """

    CAM_YAW = 38.0      # 相机绕竖轴转，决定从哪个斜角看
    CAM_EL = 20.0       # 相机俯角（压低了，俯仰/横滚看着更明显）
    FOCAL = 440.0
    DIST = 300.0
    GROUND = 12.0       # 板子悬空高度（PCB 铜柱架空），用于画阴影和铅垂线

    BL, BW, BH = 31.0, 19.0, 1.8     # 板半长/半宽/半厚

    @staticmethod
    def _mv(m, v):
        return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
                m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
                m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])

    @staticmethod
    def b2w(roll, pitch, yaw):
        """机体 -> 世界：Rz(yaw)·Ry(pitch)·Rx(roll)，输出 (N, E, D)"""
        r, p, y = math.radians(roll), math.radians(pitch), math.radians(yaw)
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)
        return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                (-sp, cp * sr, cp * cr))

    @staticmethod
    def disp(v_ned):
        """(N, E, D) -> 显示用 (E, N, U)"""
        return (v_ned[1], v_ned[0], -v_ned[2])

    @classmethod
    def projr(cls, p, cx, cy):
        """世界点 (E, N, U) -> (屏幕x, 屏幕y, 深度)，深度越大越远"""
        e, n, u = p
        ca = math.cos(math.radians(cls.CAM_YAW))
        sa = math.sin(math.radians(cls.CAM_YAW))
        ce = math.cos(math.radians(cls.CAM_EL))
        se = math.sin(math.radians(cls.CAM_EL))
        x1 = e * ca + n * sa
        y1 = -e * sa + n * ca
        ys = y1 * se + u * ce
        dep = y1 * ce - u * se
        k = cls.FOCAL / max(cls.DIST + dep, 40.0)
        return cx + x1 * k, cy - ys * k, dep

    @classmethod
    def proj(cls, p, cx, cy):
        """世界点 (E, N, U) -> 屏幕像素 (x, y)"""
        x, y, _ = cls.projr(p, cx, cy)
        return x, y


class SerialApp:
    FUNC_NAME = {
        0x01: "蜂鸣器", 0x02: "LED", 0x03: "九轴",
        0x10: "单电机调速", 0x11: "四电机调速", 0x12: "刹车", 0x13: "滑行", 0x14: "查速",
        0x20: "读编码器", 0x21: "读四路编码器", 0x22: "编码器清零", 0x23: "取编码器增量",
    }
    STATE_NAME = {
        0x01: {0x01: "蜂鸣器 开", 0x02: "蜂鸣器 关"},
        0x02: {0x01: "LED 亮", 0x02: "LED 灭"},
    }
    IMU_SUB = {0x01: "加速度", 0x02: "角速度", 0x03: "磁场", 0x04: "九轴全部",
               0x05: "设备ID", 0x06: "温度", 0x07: "加速度+角速度"}
    IMU_ST = {
        0x00: "OK",
        0x01: "QMI8658A 失败",
        0x02: "MMC5983MA 失败",
        0x03: "两颗都失败",
        0xE0: "子命令不支持",
    }

    @classmethod
    def imu_desc(cls, data: bytes) -> str:
        if len(data) < 2:
            return "数据不足"
        sub, st = data[0], data[1]
        out = [
            f"子命令 {sub:02X}（{cls.IMU_SUB.get(sub, '未知')}）",
            f"状态 {st:02X} {cls.IMU_ST.get(st, '未知')}",
        ]
        body = data[2:]
        try:
            if sub in (0x01, 0x04, 0x07) and len(body) >= 6:
                v = [int.from_bytes(body[i * 2:i * 2 + 2], "little", signed=True) for i in range(3)]
                out.append(
                    f"ACC 原始 X={v[0]} Y={v[1]} Z={v[2]}"
                    f" | g: {v[0]/16384:.3f} {v[1]/16384:.3f} {v[2]/16384:.3f}"
                )
            if sub in (0x02, 0x04, 0x07) and len(body) >= 6:
                off = 6 if sub in (0x04, 0x07) else 0
                v = [int.from_bytes(body[off + i * 2:off + i * 2 + 2], "little", signed=True) for i in range(3)]
                out.append(
                    f"GYRO 原始 X={v[0]} Y={v[1]} Z={v[2]}"
                    f" | dps: {v[0]/64:.2f} {v[1]/64:.2f} {v[2]/64:.2f}"
                )
            if sub in (0x03, 0x04):
                off = 12 if sub == 0x04 else 0
                if len(body) >= off + 9:
                    v = [int.from_bytes(body[off + i * 3:off + i * 3 + 3], "little") for i in range(3)]
                    out.append(
                        f"MAG 原始 X={v[0]} Y={v[1]} Z={v[2]}"
                        f" | G: {(v[0]-131072)/16384:.3f} {(v[1]-131072)/16384:.3f} {(v[2]-131072)/16384:.3f}"
                    )
            if sub == 0x05 and len(body) >= 2:
                out.append(f"QMI8658A ID={body[0]:02X}（正常 05） MMC5983MA ID={body[1]:02X}（正常 30）")
            # 温度：0x06 单独读；0x04 里跟在磁场后面（9+12=21 偏移，2 字节）
            if sub == 0x04 and len(body) >= 23:
                t = int.from_bytes(body[21:23], "little", signed=True)
                out.append(f"TEMP 原始 {t} | {t / 256:.2f} ℃")
            if sub == 0x06 and len(body) >= 2:
                t = int.from_bytes(body[0:2], "little", signed=True)
                out.append(f"TEMP 原始 {t} | {t / 256:.2f} ℃")
        except Exception:
            out.append(f"原始数据 {body.hex().upper()}")
        return " | ".join(out)

    @classmethod
    def data_desc(cls, func: int, data: bytes) -> str:
        if func == 0x03:
            return cls.imu_desc(data)
        if func == 0x10 and len(data) >= 3:
            m = data[0]
            spd = int.from_bytes(data[1:3], "little", signed=True)
            return f"M{m} 速度 {spd}（{spd / 10:.1f}%）"
        if func in (0x11, 0x14) and len(data) >= 8:
            v = [int.from_bytes(data[i * 2:i * 2 + 2], "little", signed=True) for i in range(4)]
            return "M1..M4 速度: " + "  ".join(f"M{i + 1}={s}（{s / 10:.1f}%）" for i, s in enumerate(v))
        if func in (0x12, 0x13) and len(data) >= 1:
            m = data[0]
            return "全部电机" if m == 0 else f"M{m}"
        if func == 0x20 and len(data) >= 5:
            c = int.from_bytes(data[1:5], "little", signed=True)
            return f"E{data[0]} 计数 {c}"
        if func == 0x21 and len(data) >= 16:
            v = [int.from_bytes(data[i * 4:i * 4 + 4], "little", signed=True) for i in range(4)]
            return "E1..E4 计数: " + "  ".join(f"E{i + 1}={c}" for i, c in enumerate(v))
        if func == 0x22 and len(data) >= 1:
            return "全部清零" if data[0] == 0 else f"E{data[0]} 清零"
        if func == 0x23 and len(data) >= 5:
            m = data[0]
            if m == 0 and len(data) >= 17:
                v = [int.from_bytes(data[1 + i * 4:5 + i * 4], "little", signed=True) for i in range(4)]
                return "E1..E4 增量: " + "  ".join(f"E{i + 1}={d}" for i, d in enumerate(v))
            c = int.from_bytes(data[1:5], "little", signed=True)
            return f"E{m} 增量 {c}"
        if len(data) >= 1:
            name = cls.STATE_NAME.get(func, {}).get(data[0])
            if name:
                return f"{data[0]:02X}（{name}）"
        return data.hex().upper() if data else "无"

    def __init__(self, root):
        self.root = root
        self.root.title("标准串口协议调试工具")
        self.root.geometry("1040x900")

        self.st = SerialTool()
        self.proto = SerialProtocol()
        self.ser = None
        self.rx_queue = queue.Queue()
        self.running = False
        self.rx_bytes = 0
        self.rx_frames = 0
        self.att = Attitude9D()
        self.att_hz = 0.0
        self._hz_t0 = time.perf_counter()
        self._hz_n = 0
        self._mag_cnt = 0
        # 收发统计，用来一眼看出是固件供不上还是磁场没回来
        self._req_n = 0
        self._req_mag_n = 0
        self._n07 = 0
        self._nmag = 0
        self._n07_s = 0.0
        self._nmag_s = 0.0
        self._req_s = 0.0
        self._req_mag_s = 0.0
        self._bad_s = 0
        # 发送线程的定时/挂起状态（秒，perf_counter 基准）
        self._next_req = 0.0
        self._pending = False
        self._pending_t = 0.0

        self._build_ui()
        self._refresh_port_list()
        self.auto_connect()
        self.root.after(5, self._update_rx_view)
        self.root.after(200, self._enc_auto_tick)
        self.root.after(60, self._att_tick)
        threading.Thread(target=self._stream_task, daemon=True).start()

    def _build_ui(self):
        # ========== 顶部工具栏 ==========
        top_frame = ttk.Frame(self.root, padding=6)
        top_frame.pack(fill=tk.X)

        ttk.Label(top_frame, text="串口号:").pack(side=tk.LEFT)
        self.port_cb = ttk.Combobox(top_frame, width=12, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=5)

        ttk.Label(top_frame, text="波特率:").pack(side=tk.LEFT)
        self.baud_cb = ttk.Combobox(top_frame, width=10, values=[9600, 19200, 38400, 57600, 115200])
        self.baud_cb.current(4)
        self.baud_cb.pack(side=tk.LEFT, padx=5)

        self.open_btn = ttk.Button(top_frame, text="打开串口", command=self.toggle_serial)
        self.open_btn.pack(side=tk.LEFT, padx=6)
        ttk.Button(top_frame, text="清空接收", command=self.clear_rx).pack(side=tk.LEFT, padx=6)

        # 接收计数：只用来说明"真的收到字节了"
        self.rx_stat = ttk.Label(top_frame, text="RX: 0 B / 0 帧")
        self.rx_stat.pack(side=tk.RIGHT)

        # ========== 可滚动的主体区域（内容多了能往下拉） ==========
        body = ttk.Frame(self.root)
        body.pack(fill=tk.BOTH, expand=True)

        self._canvas = tk.Canvas(body, highlightthickness=0)
        vsb = ttk.Scrollbar(body, orient="vertical", command=self._canvas.yview)
        self._canvas.configure(yscrollcommand=vsb.set)
        self._canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)

        page = ttk.Frame(self._canvas)
        self._page_win = self._canvas.create_window((0, 0), window=page, anchor="nw")
        page.bind("<Configure>",
                  lambda e: self._canvas.configure(scrollregion=self._canvas.bbox("all")))
        self._canvas.bind("<Configure>",
                          lambda e: self._canvas.itemconfigure(self._page_win, width=e.width))
        self._canvas.bind_all("<MouseWheel>", self._on_wheel)
        self._page = page

        # ========== 九轴姿态融合（卡尔曼） ==========
        att_frame = LabelFrame(self._page,
                               text=" 九轴姿态融合（3D：卡尔曼 Roll/Pitch + 磁力计 Yaw，含磁矢量与磁北） ",
                               padx=5, pady=5)
        att_frame.pack(fill=tk.X, padx=8, pady=(6, 2))

        att_row = ttk.Frame(att_frame)
        att_row.pack(fill=tk.X)

        self.att_canvas = tk.Canvas(att_row, width=430, height=330,
                                    bg="#0B1220", highlightthickness=0)
        self.att_canvas.pack(side=tk.LEFT)

        att_right = ttk.Frame(att_row)
        att_right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=10)

        self.lbl_roll = ttk.Label(att_right, text="ROLL    0.0°", font=("Consolas", 14, "bold"))
        self.lbl_roll.pack(anchor="w", pady=2)
        self.lbl_pitch = ttk.Label(att_right, text="PITCH   0.0°", font=("Consolas", 14, "bold"))
        self.lbl_pitch.pack(anchor="w", pady=2)
        self.lbl_yaw = ttk.Label(att_right, text="YAW     0.0°", font=("Consolas", 14, "bold"))
        self.lbl_yaw.pack(anchor="w", pady=2)
        self.lbl_hz = ttk.Label(att_right, text="0 Hz   等待数据", foreground="#6B7280")
        self.lbl_hz.pack(anchor="w", pady=(4, 2))
        self.lbl_mag = ttk.Label(att_right, text="磁  等待 MMC5983MA",
                                 font=("Consolas", 9), foreground="#B45309")
        self.lbl_mag.pack(anchor="w", pady=(0, 6))

        self.imu_stream = tk.BooleanVar(value=False)
        ttk.Checkbutton(att_right, text="开始融合（一问一答 0x03/04 全包，含磁场）",
                        variable=self.imu_stream,
                        command=self.on_stream_toggle).pack(anchor="w", pady=3)
        ttk.Button(att_right, text="姿态归零",
                   command=self.reset_attitude).pack(anchor="w", pady=3)
        self.btn_cal = ttk.Button(att_right, text="磁标定（水平转一圈）",
                                  command=self.start_mag_cal)
        self.btn_cal.pack(anchor="w", pady=3)

        self.mag_zflip = tk.BooleanVar(value=False)
        ttk.Checkbutton(att_right, text="磁场 Z 反相（水平放置时黄箭头朝上就勾）",
                        variable=self.mag_zflip,
                        command=self.on_mag_flip).pack(anchor="w", pady=(0, 3))
        ttk.Label(att_right, foreground="#6B7280", wraplength=230, justify="left",
                  text="方向反了改 Attitude9D(yaw_sign=-1)；磁偏角用 declination=度 补").pack(anchor="w", pady=(6, 0))

        # ========== 接收区：原始数据 ==========
        raw_frame = LabelFrame(self._page, text=" 接收（RX ← 单片机回来的数据） ", padx=5, pady=5)
        raw_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
        self.rx_raw_text = scrolledtext.ScrolledText(raw_frame, state="disabled", wrap=tk.WORD, height=8)
        self.rx_raw_text.pack(fill=tk.BOTH, expand=True)
        self.rx_raw_text.tag_config("rx_head", foreground="#0B6E4F", font=("Consolas", 9, "bold"))
        self.rx_raw_text.tag_config("rx_hex", foreground="#14532D", font=("Consolas", 10, "bold"))
        self.rx_raw_text.tag_config("rx_ascii", foreground="#4B5563", font=("Consolas", 10))
        self.rx_raw_text.tag_config("sys", foreground="#6B7280", font=("Consolas", 9))
        self.rx_raw_text.tag_config("err", foreground="#B91C1C", font=("Consolas", 9, "bold"))

        # ========== 接收区：协议解析 ==========
        proto_frame = LabelFrame(self._page, text=" 协议帧解析结果 ", padx=5, pady=5)
        proto_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
        self.rx_proto_text = scrolledtext.ScrolledText(proto_frame, state="disabled", wrap=tk.WORD, height=5)
        self.rx_proto_text.pack(fill=tk.BOTH, expand=True)
        self.rx_proto_text.tag_config("reply", foreground="#0B6E4F", font=("Consolas", 10, "bold"))
        self.rx_proto_text.tag_config("cmd", foreground="#1D4ED8", font=("Consolas", 10))

        # ========== 发送记录（TX） ==========
        txlog_frame = LabelFrame(self._page, text=" 发送记录（TX → 发给单片机） ", padx=5, pady=5)
        txlog_frame.pack(fill=tk.X, padx=8, pady=4)
        self.tx_log_text = scrolledtext.ScrolledText(txlog_frame, state="disabled", wrap=tk.WORD, height=3)
        self.tx_log_text.pack(fill=tk.BOTH, expand=True)
        self.tx_log_text.tag_config("tx", foreground="#B45309", font=("Consolas", 10, "bold"))

        # ========== 发送区 ==========
        tx_frame = LabelFrame(self._page, text=" 数据发送 ", padx=5, pady=8)
        tx_frame.pack(fill=tk.X, padx=8, pady=6)

        # 字符串发送行
        str_row = ttk.Frame(tx_frame)
        str_row.pack(fill=tk.X, pady=3)
        ttk.Label(str_row, text="字符串发送:").pack(side=tk.LEFT)
        self.tx_str_entry = ttk.Entry(str_row)
        self.tx_str_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        self.tx_str_entry.bind("<Return>", lambda e: self.send_string())
        ttk.Button(str_row, text="发送字符串", command=self.send_string).pack(side=tk.LEFT, padx=5)

        # 协议帧发送行
        proto_row = ttk.Frame(tx_frame)
        proto_row.pack(fill=tk.X, pady=3)
        ttk.Label(proto_row, text="功能码(hex):").pack(side=tk.LEFT)
        self.tx_func_entry = ttk.Entry(proto_row, width=8)
        self.tx_func_entry.pack(side=tk.LEFT, padx=3)
        self.tx_func_entry.insert(0, "01")

        ttk.Label(proto_row, text="数据(hex空格分隔):").pack(side=tk.LEFT, padx=5)
        self.tx_data_entry = ttk.Entry(proto_row, width=30)
        self.tx_data_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.tx_data_entry.insert(0, "00 01")
        self.tx_data_entry.bind("<Return>", lambda e: self.send_proto_frame())

        ttk.Button(proto_row, text="发送协议帧", command=self.send_proto_frame).pack(side=tk.LEFT, padx=5)

        # 蜂鸣器快捷行（功能码 0x01）
        buzz_row = ttk.Frame(tx_frame)
        buzz_row.pack(fill=tk.X, pady=(6, 0))
        ttk.Label(buzz_row, text="蜂鸣器:").pack(side=tk.LEFT)
        ttk.Button(buzz_row, text="开 (01)", command=lambda: self.send_buzzer(True)).pack(side=tk.LEFT, padx=4)
        ttk.Button(buzz_row, text="关 (02)", command=lambda: self.send_buzzer(False)).pack(side=tk.LEFT, padx=4)
        ttk.Label(buzz_row, text="低电平导通，帧 = FF FC 04 01 01 06 / FF FC 04 01 02 07", foreground="#6B7280").pack(side=tk.LEFT, padx=8)

        # LED 快捷行（功能码 0x02）
        led_row = ttk.Frame(tx_frame)
        led_row.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(led_row, text="LED  :").pack(side=tk.LEFT)
        ttk.Button(led_row, text="亮 (01)", command=lambda: self.send_led(True)).pack(side=tk.LEFT, padx=4)
        ttk.Button(led_row, text="灭 (02)", command=lambda: self.send_led(False)).pack(side=tk.LEFT, padx=4)
        ttk.Label(led_row, text="PA8，帧 = FF FC 04 02 01 07 / FF FC 04 02 02 08", foreground="#6B7280").pack(side=tk.LEFT, padx=8)

        # 九轴快捷行（功能码 0x03，DATA[0] = 子命令）
        imu_row = ttk.Frame(tx_frame)
        imu_row.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(imu_row, text="九轴  :").pack(side=tk.LEFT)
        for text, sub in (("加速度 01", 0x01), ("角速度 02", 0x02),
                          ("磁场 03", 0x03), ("九轴 04", 0x04),
                          ("ID 05", 0x05), ("温度 06", 0x06)):
            ttk.Button(imu_row, text=text, command=lambda s=sub: self.send_imu(s)).pack(side=tk.LEFT, padx=3)
        ttk.Label(imu_row, text="QMI8658A + MMC5983MA，回包 DATA = [子命令, 状态, 数据]", foreground="#6B7280").pack(side=tk.LEFT, padx=8)

        # 电机调速（0x10 / 0x11 / 0x12 / 0x13 / 0x14）
        motor_box = ttk.LabelFrame(tx_frame, text="电机调速  速度 -1000 ~ 1000（千分之占空比）")
        motor_box.pack(fill=tk.X, pady=(6, 0))

        self.motor_scales = {}
        for m in (1, 2, 3, 4):
            r = ttk.Frame(motor_box)
            r.pack(fill=tk.X)
            ttk.Label(r, text=f"M{m}", width=3).pack(side=tk.LEFT)
            sc = tk.Scale(r, from_=-1000, to=1000, orient=tk.HORIZONTAL,
                          length=320, resolution=10, showvalue=True)
            sc.set(0)
            sc.pack(side=tk.LEFT)
            ttk.Button(r, text="发 0x10", command=lambda mm=m: self.send_motor(mm)).pack(side=tk.LEFT, padx=4)
            self.motor_scales[m] = sc

        r2 = ttk.Frame(motor_box)
        r2.pack(fill=tk.X, pady=(4, 2))
        ttk.Button(r2, text="四路一起发 0x11", command=self.send_motor_all).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="全部刹车 0x12", command=lambda: self.send_motor_cmd(0x12, 0)).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="全部滑行 0x13", command=lambda: self.send_motor_cmd(0x13, 0)).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="查询速度 0x14", command=lambda: self.send_motor_cmd(0x14, None)).pack(side=tk.LEFT, padx=2)

        # 编码器（0x20 / 0x21 / 0x22 / 0x23）
        enc_box = ttk.LabelFrame(tx_frame, text="编码器  E3 硬件 TIM4 / E1 E2 E4 软件 4 倍频")
        enc_box.pack(fill=tk.X, pady=(6, 0))

        r3 = ttk.Frame(enc_box)
        r3.pack(fill=tk.X, pady=2)
        ttk.Label(r3, text="读一路:").pack(side=tk.LEFT)
        for m in (1, 2, 3, 4):
            ttk.Button(r3, text=f"E{m}", width=4,
                       command=lambda mm=m: self.send_enc(0x20, mm)).pack(side=tk.LEFT, padx=2)
        ttk.Button(r3, text="读四路 0x21", command=lambda: self.send_enc(0x21, None)).pack(side=tk.LEFT, padx=6)
        ttk.Button(r3, text="取增量 0x23", command=lambda: self.send_enc(0x23, 0)).pack(side=tk.LEFT, padx=2)
        ttk.Button(r3, text="全部清零 0x22", command=lambda: self.send_enc(0x22, 0)).pack(side=tk.LEFT, padx=2)

        r4 = ttk.Frame(enc_box)
        r4.pack(fill=tk.X, pady=(2, 2))
        self.enc_auto = tk.BooleanVar(value=False)
        ttk.Checkbutton(r4, text="自动读四路（5Hz，不写发送记录）",
                        variable=self.enc_auto).pack(side=tk.LEFT)
        self.enc_auto_lbl = ttk.Label(r4, text="", foreground="#0B6E4F")
        self.enc_auto_lbl.pack(side=tk.LEFT, padx=8)

    # 鼠标滚轮：文本框 / 滑条内部自己滚，其余位置滚整页
    def _on_wheel(self, event):
        try:
            w = event.widget
        except AttributeError:
            return
        if isinstance(w, (tk.Text, tk.Scale, tk.Listbox)):
            return
        self._canvas.yview_scroll(int(-event.delta / 120), "units")

    # ================= 九轴姿态融合 =================

    def on_stream_toggle(self):
        if not self.imu_stream.get():
            if getattr(self.att, "calibrating", False):
                self.att.calibrating = False       # 关流就取消标定，别留半截数据
                self.btn_cal.config(text="磁标定（水平转一圈）")
            return
        if self.imu_stream.get():
            off = list(self.att.mag_off)      # 保留已标定的硬磁补偿
            flip = list(self.att.mag_flip)
            scale = list(self.att.mag_scale)
            self.att = Attitude9D()
            self.att.mag_off = off
            self.att.mag_flip = flip
            self.att.mag_scale = scale
            self.att.inited = False
            self._hz_t0 = time.perf_counter()
            self._hz_n = 0
            self._next_req = 0.0
            self._pending = False
            self._pending_t = 0.0
            self.lbl_hz.config(text="0 Hz   启动中…", foreground="#6B7280")

    def on_mag_flip(self):
        self.att.mag_flip[2] = -1.0 if self.mag_zflip.get() else 1.0
        self.att.mag_off = [0.0, 0.0, 0.0]   # 换坐标系了，旧标定作废
        self.att.mag_scale = [1.0, 1.0, 1.0]
        self.att._last_hdg = None

    def reset_attitude(self):
        self.att.roll.reset(0.0)
        self.att.pitch.reset(0.0)
        self.att.yaw.reset(0.0)
        self.att.yaw_c = 0.0
        self.att._last_hdg = None

    def start_mag_cal(self):
        # 已经在标定中：这一下就是“停止并应用”
        if self.att.calibrating:
            ok, msg = self.att.cal_apply()
            self.btn_cal.config(text="磁标定（水平转一圈）")
            self._append_raw(("[磁标定] 完成：" if ok else "[磁标定] 失败：") + msg + "\n",
                             "sys" if ok else "err")
            return

        if not self.imu_stream.get():
            self._append_raw("[提示] 先勾选“开始融合”，磁标定才有磁场数据\n", "err")
            return
        self.att.cal_start()
        self._cal_n = 0
        self.btn_cal.config(text="停止并应用")
        self._append_raw("[磁标定] 开始：水平慢慢转一整圈（板子保持水平），转完再点一下“停止并应用”\n", "sys")

    # 一问一答：只发 0x03/04 全包（加速度+角速度+磁场一次带回），收到回包才发下一帧。
    # 这样固件 16 字节 RX_BUFF 里最多只有一个 5 字节请求，永不溢出，
    # 磁场帧也就不用再和 0x03/07 抢通道（原来的病根：读磁阻塞 10~30ms 期间请求堆满被丢，
    # 表现成“回磁 0.0/s、纯陀螺、Yaw 一直涨”）。
    def _stream_task(self):
        while True:
            try:
                if (getattr(self, "imu_stream", None) is not None
                        and self.imu_stream.get() and self.ser and self.ser.is_open):
                    now = time.perf_counter()
                    if self.att.calibrating:
                        if now >= self._next_req:          # 标定只要磁场，25 Hz
                            self.send_bytes(self.proto.pack_frame(0x03, bytes([0x03])))
                            self._req_mag_n += 1
                            self._pending = False
                            self._next_req = now + 0.04
                    elif (not self._pending) or (now - self._pending_t > 0.10):
                        if now >= self._next_req:
                            self.send_bytes(self.proto.pack_frame(0x03, bytes([0x04])))
                            self._req_n += 1
                            self._pending = True
                            self._pending_t = now
                            self._next_req = now + 0.004   # 收到回包后几乎立刻发下一帧
                else:
                    self._pending = False
            except Exception:
                pass
            time.sleep(0.003)

    # 把一帧 0x03 回包喂进融合器
    def _feed_imu(self, data: bytes, now: float):
        if len(data) < 2:
            return
        sub, st, body = data[0], data[1], data[2:]
        if sub in (0x03, 0x04):
            self._pending = False        # 回包到了，允许发下一帧（一问一答）
        acc = gyro = mag = None

        if sub in (0x01, 0x04, 0x07) and len(body) >= 6:
            acc = [int.from_bytes(body[i * 2:i * 2 + 2], "little", signed=True) / 16384.0
                   for i in range(3)]

        if sub in (0x02, 0x04, 0x07):
            off = 6 if sub in (0x04, 0x07) else 0
            if len(body) >= off + 6:
                gyro = [int.from_bytes(body[off + i * 2:off + i * 2 + 2], "little", signed=True) / 64.0
                        for i in range(3)]

        if sub in (0x03, 0x04) and (st & 0x02) == 0:
            off = 12 if sub == 0x04 else 0
            if len(body) >= off + 9:
                raw = [int.from_bytes(body[off + i * 3:off + i * 3 + 3], "little") for i in range(3)]
                if any(raw):
                    mag = [(v - 131072) / 16384.0 for v in raw]   # 高斯

        self.att.feed(acc, gyro, mag, now)

        # 统计各自回了几帧
        if acc is not None or gyro is not None:
            self._n07 += 1
        if mag is not None:
            self._nmag += 1

        self._hz_n += 1
        if now - self._hz_t0 >= 1.0:
            span = now - self._hz_t0
            self.att_hz = self._hz_n / span
            self._n07_s = self._n07 / span
            self._nmag_s = self._nmag / span
            self._req_s = self._req_n / span
            self._req_mag_s = self._req_mag_n / span
            self._bad_s = self.proto.bad
            self.proto.bad = 0
            self._hz_n = 0
            self._n07 = 0
            self._nmag = 0
            self._req_n = 0
            self._req_mag_n = 0
            self._hz_t0 = now

    def _att_tick(self):
        try:
            self._render_att()
        except Exception:
            pass
        self.root.after(60, self._att_tick)

    def _render_att(self):
        c = self.att_canvas
        c.delete("all")
        roll, pitch, yaw = self.att.euler()
        self._draw_3d(c, roll, pitch, yaw)

        self.lbl_roll.config(text=f"ROLL  {roll:+7.1f}°")
        self.lbl_pitch.config(text=f"PITCH {pitch:+7.1f}°")
        self.lbl_yaw.config(text=f"YAW   {yaw:+7.1f}°")

        # 磁标定：进度显示 + 超时保险
        if self.att.calibrating:
            rg = self.att.cal_ranges()
            if rg is None:
                self.lbl_hz.config(text="标定中 0 点：等磁场帧…", foreground="#B45309")
            else:
                self.lbl_hz.config(
                    text=f"标定中 {self.att.cal_pts} 点  X 范围{rg[0]:.2f} Y 范围{rg[1]:.2f} G",
                    foreground="#B45309")
            if time.time() > self.att.cal_until:
                ok, msg = self.att.cal_apply()
                self.btn_cal.config(text="磁标定（水平转一圈）")
                self._append_raw(("[磁标定] 超时自动结束：" if ok else "[磁标定] 超时失败：")
                                 + msg + "\n", "sys" if ok else "err")

        # 磁场读数
        if self.att.mag_raw is not None:
            mx, my, mz = self.att.mag
            b = math.sqrt(mx * mx + my * my + mz * mz)
            o = self.att.mag_off
            tag = "已标定" if any(abs(v) > 1e-3 for v in o) else "未标定"
            hdg = "---" if self.att.mag_hdg is None else f"{self.att.mag_hdg:+.1f}°"
            extra = "  标定中…" if self.att.calibrating else ""
            self.lbl_mag.config(
                text=f"磁 {b:.3f} G  X{mx:+.3f} Y{my:+.3f} Z{mz:+.3f}\n"
                     f"    磁航向 {hdg}  {tag}{extra}")
        else:
            self.lbl_mag.config(text="磁  等待 MMC5983MA（0x03/03 失败？）")

        if self.imu_stream.get() and not self.att.calibrating:
            state = "磁校正" if self.att.mag_fresh() else "纯陀螺（Yaw 会漂）"
            self.lbl_hz.config(
                text=f"{self.att_hz:.0f} Hz  帧 {self.att.frames}  {state}\n"
                     f"发 {self._req_s:.0f}/s  回主 {self._n07_s:.0f}/s  "
                     f"回磁 {self._nmag_s:.1f}/s  校验错 {self._bad_s:.0f}/s",
                foreground="#0B6E4F")
        elif not self.imu_stream.get():
            self.lbl_hz.config(text="已停止（勾选“开始融合”启动）", foreground="#6B7280")

    # ---------- 3D 姿态场景 ----------
    def _draw_3d(self, c, roll, pitch, yaw):
        W, H = 430.0, 330.0
        try:
            if c.winfo_width() > 100:
                W, H = float(c.winfo_width()), float(c.winfo_height())
        except Exception:
            pass
        cx, cy = W * 0.5, H * 0.56
        M = View3D.b2w(roll, pitch, yaw)
        gz = -View3D.GROUND

        def P(p):
            return View3D.proj(p, cx, cy)

        def bp(x, y, z):        # 机体系点 -> 屏幕
            return P(View3D.disp(View3D._mv(M, (x, y, z))))

        # ---- 地面网格（地平线参考） ----
        for i in range(-4, 5):
            v = i * 20.0
            c.create_line(*P((-80, v, gz)), *P((80, v, gz)), fill="#16233A")
            c.create_line(*P((v, -80, gz)), *P((v, 80, gz)), fill="#16233A")

        # ---- 地面指北针：N 红 / E 绿 ----
        ox, oy = -54.0, -54.0
        c.create_line(*P((ox, oy, gz)), *P((ox, oy + 24, gz)), fill="#EF4444", width=3, arrow=tk.LAST)
        c.create_text(*P((ox, oy + 33, gz)), text="N", fill="#EF4444", font=("Consolas", 9, "bold"))
        c.create_line(*P((ox, oy, gz)), *P((ox + 24, oy, gz)), fill="#22C55E", width=3, arrow=tk.LAST)
        c.create_text(*P((ox + 33, oy, gz)), text="E", fill="#22C55E", font=("Consolas", 9, "bold"))

        # ---- 磁力计矢量：黄=磁场方向，青虚线=水平投影（即磁北） ----
        if self.att.mag is not None:
            mv = View3D.disp(View3D._mv(M, self.att.mag))
            nrm = math.sqrt(mv[0] ** 2 + mv[1] ** 2 + mv[2] ** 2)
            if nrm > 1e-6:
                tip = (mv[0] * 58.0 / nrm, mv[1] * 58.0 / nrm, mv[2] * 58.0 / nrm)
                c.create_line(*P((0, 0, 0)), *P(tip), fill="#FACC15", width=3, arrow=tk.LAST)
                tx, ty = P(tip)
                c.create_oval(tx - 3, ty - 3, tx + 3, ty + 3, fill="#FACC15", outline="")
                hn = math.hypot(mv[0], mv[1])
                if hn > 1e-6:
                    ht = (mv[0] * 48.0 / hn, mv[1] * 48.0 / hn, gz + 0.4)
                    c.create_line(*P((0, 0, gz + 0.4)), *P(ht), fill="#22D3EE",
                                  width=2, dash=(4, 3), arrow=tk.LAST)

        # ---- 车体（实心着色，按深度排序，远的先画） ----
        BL, BW, BH = View3D.BL, View3D.BW, View3D.BH
        light = (0.35, -0.42, 0.84)     # 光源方向（显示坐标 E/N/U）
        base = (84, 120, 172)

        def shade(nrm, tint=(0, 0, 0)):
            s = max(0.0, min(1.0, nrm[0] * light[0] + nrm[1] * light[1] + nrm[2] * light[2]))
            f = 0.32 + 0.68 * s
            return "#%02X%02X%02X" % tuple(
                min(255, int((base[i] + tint[i]) * f + 10)) for i in range(3))

        quads = []       # (深度, 屏幕点集, 填充色, 描边色)

        # 板子在水平地面上的投影（阴影），倾斜时一眼就看出来
        shadow = []
        for (bx, by) in ((BL, BW), (BL, -BW), (-BL, -BW), (-BL, BW)):
            w = View3D.disp(View3D._mv(M, (bx, by, 0.0)))
            shadow.extend(P((w[0], w[1], gz)))
        c.create_polygon(*shadow, fill="#101C30", outline="#1E3A5F")

        # 板中心到地面的铅垂虚线（判断倾斜的参照）
        c.create_line(*P((0, 0, 0)), *P((0, 0, gz)), fill="#3E5878", dash=(3, 3))

        # 车板六个面
        faces = []
        for sx in (-1, 1):
            faces.append(((sx, 0, 0), [(sx * BL, -BW, -BH), (sx * BL, BW, -BH),
                                      (sx * BL, BW, BH), (sx * BL, -BW, BH)]))
        for sy in (-1, 1):
            faces.append(((0, sy, 0), [(-BL, sy * BW, -BH), (BL, sy * BW, -BH),
                                      (BL, sy * BW, BH), (-BL, sy * BW, BH)]))
        for sz in (-1, 1):
            faces.append(((0, 0, sz), [(-BL, -BW, sz * BH), (BL, -BW, sz * BH),
                                      (BL, BW, sz * BH), (-BL, BW, sz * BH)]))
        for nrm_b, cs in faces:
            ps = [View3D.projr(View3D.disp(View3D._mv(M, c_)), cx, cy) for c_ in cs]
            nrm = View3D.disp(View3D._mv(M, nrm_b))
            quads.append((sum(p[2] for p in ps) / 4.0,
                          [p[:2] for p in ps], shade(nrm), "#8FA3BF"))

        quads.sort(key=lambda q: -q[0])
        for _, pts, fill, outline in quads:
            flat = [v for p in pts for v in p]
            c.create_polygon(*flat, fill=fill, outline=outline)

        # 车头方向箭头
        c.create_line(*bp(BL, 0, 0), *bp(BL + 17, 0, 0), fill="#EF4444", width=3, arrow=tk.LAST)

        # ---- 左上角小结 ----
        c.create_text(10, 10, anchor="nw", fill="#5A6B85", font=("Consolas", 8),
                      text="黄=磁场矢量  青虚=磁场水平投影(磁北)  红箭=车头")

    def _refresh_port_list(self):
        ports = [p["port"] for p in self.st.list_all_serial()]
        self.port_cb["values"] = ports
        if ports:
            self.port_cb.current(0)

    def auto_connect(self):
        port = self.st.auto_select_serial("ch340")
        if port:
            self.port_cb.set(port)
            self.toggle_serial()

    def toggle_serial(self):
        if self.ser and self.ser.is_open:
            self.running = False
            self.ser.close()
            self.ser = None
            self.open_btn.config(text="打开串口")
            self._append_raw("[系统] 串口已关闭\n")
        else:
            port = self.port_cb.get()
            baud = int(self.baud_cb.get())
            self.ser = self.st.open_serial(port, baud)
            if self.ser:
                self.running = True
                self.proto.reset()
                self.open_btn.config(text="关闭串口")
                self._append_raw(f"[系统] 已连接 {port} @ {baud}\n", "sys")
                threading.Thread(target=self._rx_task, daemon=True).start()
            else:
                self._append_raw(f"[错误] 打开 {port} 失败\n", "err")

    def _rx_task(self):
        while self.running and self.ser and self.ser.is_open:
            rx = self.st.serial_read(self.ser)
            if rx:
                # 时间戳打在收数据这一侧，别等界面刷新时才记，否则同一批帧 dt≈0 会被丢掉
                self.rx_queue.put((rx, time.perf_counter()))
            time.sleep(0.01)

    def _update_rx_view(self):
        streaming = bool(getattr(self, "imu_stream", None) and self.imu_stream.get())
        while not self.rx_queue.empty():
            item = self.rx_queue.get()
            if isinstance(item, tuple) and len(item) == 2:
                rx, t_rx = item
            else:
                rx, t_rx = item, time.perf_counter()
            t = time.strftime("%H:%M:%S")
            self.rx_bytes += len(rx)

            # 融合的时候 100Hz 刷屏会把界面拖死，原始字节就不逐帧显示了
            if not streaming:
                hex_str = " ".join(f"{b:02X}" for b in rx)
                str_data = "".join(
                    chr(b) if (32 <= b <= 126 or b in (0x0D, 0x0A)) else "."
                    for b in rx
                )
                self._append_raw(f"[{t}] ", "rx_head")
                self._append_raw(f"RX HEX  : {hex_str}\n", "rx_hex")
                self._append_raw(f"[{t}] ", "rx_head")
                self._append_raw(f"RX ASCII: {str_data}\n", "rx_ascii")

            # 协议解析显示
            frames = self.proto.feed_data(rx)
            for k, f in enumerate(frames):
                self.rx_frames += 1
                is_reply = (f["addr"] == self.proto.ADDR_REPLY)
                # 115200 下一帧约 1.7 ms，同一批里逐帧把时间戳摊开
                t_frame = t_rx + k * 0.0017

                # 所有 0x03 回包都喂融合器；高频流帧在融合模式下不写解析区
                if f["func"] == 0x03:
                    self._feed_imu(f["data"], t_frame)
                    if streaming and f["data"][:1] in (b"\x07", b"\x03", b"\x04"):
                        continue

                addr_type = "应答/上报帧 ◀ 单片机回的" if is_reply else "命令帧 ▶ 你发的回环"
                func_name = self.FUNC_NAME.get(f["func"], "未定义")
                self._append_proto(
                    f"[{t}] {addr_type} | 功能码: 0x{f['func']:02X}（{func_name}）"
                    f" | 数据: {self.data_desc(f['func'], f['data'])}"
                    f" | 原始帧: {f['raw'].hex().upper()}\n",
                    "reply" if is_reply else "cmd"
                )
        self.rx_stat.config(text=f"RX: {self.rx_bytes} B / {self.rx_frames} 帧")
        self.root.after(5, self._update_rx_view)

    def _append_raw(self, text, tag="sys"):
        self.rx_raw_text.config(state="normal")
        self.rx_raw_text.insert(tk.END, text, tag)
        self.rx_raw_text.see(tk.END)
        self.rx_raw_text.config(state="disabled")

    def _append_tx(self, text):
        self.tx_log_text.config(state="normal")
        self.tx_log_text.insert(tk.END, text, "tx")
        self.tx_log_text.see(tk.END)
        self.tx_log_text.config(state="disabled")

    def _append_proto(self, text, tag="cmd"):
        self.rx_proto_text.config(state="normal")
        self.rx_proto_text.insert(tk.END, text, tag)
        self.rx_proto_text.see(tk.END)
        self.rx_proto_text.config(state="disabled")

    def clear_rx(self):
        self.rx_bytes = 0
        self.rx_frames = 0
        self.rx_stat.config(text="RX: 0 B / 0 帧")
        self.rx_raw_text.config(state="normal")
        self.rx_raw_text.delete("1.0", tk.END)
        self.rx_raw_text.config(state="disabled")
        self.rx_proto_text.config(state="normal")
        self.rx_proto_text.delete("1.0", tk.END)
        self.rx_proto_text.config(state="disabled")
        self.tx_log_text.config(state="normal")
        self.tx_log_text.delete("1.0", tk.END)
        self.tx_log_text.config(state="disabled")

    # 对外发送接口
    def send_bytes(self, data: bytes):
        if not self.ser or not self.ser.is_open:
            self._append_raw("[提示] 串口未打开\n", "err")
            return False
        return self.st.serial_send(self.ser, data)

    # 发送字符串
    def send_string(self):
        text = self.tx_str_entry.get()
        if not text:
            return
        self.send_bytes(text.encode("utf-8"))
        t = time.strftime("%H:%M:%S")
        self._append_tx(f"[{t}] TX ASCII: {text}\n")
        self.tx_str_entry.delete(0, tk.END)

    # 蜂鸣器快捷发送：功能码 0x01，DATA = 01 开 / 02 关
    def send_buzzer(self, on: bool):
        data = bytes([0x01 if on else 0x02])
        frame = self.proto.pack_frame(0x01, data)
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        self._append_tx(f"[{t}] TX 蜂鸣器{'开' if on else '关'}: {frame.hex().upper()}\n")

    # LED 快捷发送：功能码 0x02，DATA = 01 亮 / 02 灭
    def send_led(self, on: bool):
        data = bytes([0x01 if on else 0x02])
        frame = self.proto.pack_frame(0x02, data)
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        self._append_tx(f"[{t}] TX LED{'亮' if on else '灭'}: {frame.hex().upper()}\n")

    # 九轴快捷发送：功能码 0x03，DATA = [子命令]
    def send_imu(self, sub: int):
        frame = self.proto.pack_frame(0x03, bytes([sub]))
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        self._append_tx(
            f"[{t}] TX 九轴 {self.IMU_SUB.get(sub, f'{sub:02X}')}: {frame.hex().upper()}\n"
        )

    # 单电机调速：功能码 0x10，DATA = [m, spdL, spdH]（int16 小端）
    def send_motor(self, m: int):
        spd = int(self.motor_scales[m].get())
        data = bytes([m]) + int(spd).to_bytes(2, "little", signed=True)
        frame = self.proto.pack_frame(0x10, data)
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        self._append_tx(f"[{t}] TX M{m} 速度 {spd}: {frame.hex().upper()}\n")

    # 四电机一起：功能码 0x11，DATA = M1..M4 各 2 字节
    def send_motor_all(self):
        data = b"".join(
            int(self.motor_scales[m].get()).to_bytes(2, "little", signed=True)
            for m in (1, 2, 3, 4)
        )
        frame = self.proto.pack_frame(0x11, data)
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        vals = [int(self.motor_scales[m].get()) for m in (1, 2, 3, 4)]
        self._append_tx(f"[{t}] TX 四电机 {vals}: {frame.hex().upper()}\n")

    # 刹车 / 滑行 / 查询：功能码 0x12 / 0x13 / 0x14
    def send_motor_cmd(self, func: int, m):
        data = b"" if m is None else bytes([m])
        frame = self.proto.pack_frame(func, data)
        if not self.send_bytes(frame):
            return
        t = time.strftime("%H:%M:%S")
        name = self.FUNC_NAME.get(func, f"0x{func:02X}")
        self._append_tx(f"[{t}] TX {name}: {frame.hex().upper()}\n")

    # 编码器：0x20 单路 / 0x21 四路 / 0x22 清零 / 0x23 增量
    def send_enc(self, func: int, m):
        data = b"" if m is None else bytes([m])
        frame = self.proto.pack_frame(func, data)
        silent = bool(getattr(self, "enc_auto", None) and self.enc_auto.get() and func == 0x21)
        if not self.send_bytes(frame):
            return
        if silent:
            return
        t = time.strftime("%H:%M:%S")
        self._append_tx(f"[{t}] TX {self.FUNC_NAME.get(func, f'0x{func:02X}')}: {frame.hex().upper()}\n")

    def _enc_auto_tick(self):
        try:
            if self.enc_auto.get() and self.ser and self.ser.is_open:
                self.send_enc(0x21, None)
        except Exception:
            pass
        self.root.after(200, self._enc_auto_tick)

    # 发送协议帧
    def send_proto_frame(self):
        func_str = self.tx_func_entry.get().strip()
        data_str = self.tx_data_entry.get().strip()
        try:
            func = int(func_str, 16)
            if data_str:
                data_parts = data_str.split()
                data = bytes(int(x, 16) for x in data_parts)
            else:
                data = b''
            frame = self.proto.pack_frame(func, data)
            self.send_bytes(frame)
            t = time.strftime("%H:%M:%S")
            self._append_tx(f"[{t}] TX 协议帧: {frame.hex().upper()}\n")
        except Exception as e:
            self._append_tx(f"[发送错误] 格式错误: {e}\n")


if __name__ == "__main__":
    root = tk.Tk()
    app = SerialApp(root)
    root.mainloop()
