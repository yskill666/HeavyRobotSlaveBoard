#!/usr/bin/env python3
"""
HeavyRobot 系统辨识 + 多工况响应面拟合 SWD 自动调参脚本（OpenOCD TCL 后端）
==========================================================================
相比纯阶跃盲测（Nelder-Mead），本脚本采用“物理系统辨识 + 复合工况 + 代理模型拟合寻优”两阶段架构：

阶段 1 — 多速双向匀速扫描 & 物理动力学辨识 (System Identification)
  - 在单片机上报的安全软限位内，生成平滑梯形速度轨迹（正/反多档匀速段）。
  - 提取匀速段与加减速段，采用 Huber 鲁棒最小二乘拟合电机机电方程：
        cmd = u_g + u_c * sign(rpm) + B_v * rpm + J_eq * d(rpm)/dt
    直接辨识：重力/偏置电流 u_g、库仑摩擦 u_c、粘滞阻尼 B_v、等效惯量 J_eq、
    以及实际转子转速与输出轴角速度换算比 K_ff (rpm / (deg/s))。
  - 根据物理模型解析估算推荐带宽参数与前馈系数，作为阶段 2 的搜索中心。

阶段 2 — 复合工况测试 + LHS / 响应面 / RBF 代理模型拟合寻优
  - 每轮试验运行完整复合工况：
      [正向大行程高速匀速] -> [到位停稳] -> [反向高速匀速(含换向)] -> [到位停稳] -> [小步阶跃]
    同时衡量：正/反匀速跟踪滞后、匀速转速纹波、换向误差、阶跃超调、整定时间、
    0.01° 级稳态误差、静止电流抖动。
  - 先用拉丁超立方采样 (LHS) 均匀覆盖参数空间，再用“二阶响应面 + RBF 径向基插值”
    拟合全局代价曲面，随后执行代理模型引导的真机迭代精修（EI/多起点 L-BFGS-B）。
  - 结束时输出参数敏感度分析、物理模型报告、CSV 数据及可直接粘贴的 C 配置代码。

完全兼容现有下位机 28B pos_tune_t / 24B pos_tune_fb_t 结构体，无需修改单片机代码。

依赖：
  pip install pyelftools numpy scipy

运行示例：
  python auto_sysid_tune_swd.py --module gantry_x --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
  python auto_sysid_tune_swd.py --module gantry_z --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
  python auto_sysid_tune_swd.py --module gantry_z --sim   # 离线物理仿真干跑验证
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import struct
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.interpolate import RBFInterpolator
from scipy.optimize import least_squares, minimize
from scipy.stats import qmc

try:
    from elftools.elf.elffile import ELFFile
except ImportError:
    ELFFile = None  # 允许在 --sim 离线模式下无需 pyelftools


# ==================== 1. 与单片机 C 结构体严格对齐的内存布局 ====================
# pos_tune_t (28 bytes = 7 x uint32):
#   uint32_t enable;
#   float    target_deg;
#   float    angle_kp;
#   float    angle_ki;
#   float    angle_max_rpm;
#   float    speed_kp;
#   uint32_t apply_seq;
TUNE_FMT = "<IfffffI"
TUNE_WORDS = 7

# pos_tune_fb_t (24 bytes = 6 x uint32):
#   float    target_deg;
#   float    actual_deg;
#   int16_t  speed_rpm;
#   int16_t  cmd;
#   uint32_t active;
#   float    limit_min_deg;
#   float    limit_max_deg;
FB_FMT = "<ffhhIff"
FB_WORDS = 6


@dataclass
class ModulePreset:
    tune_sym: str
    fb_sym: str
    bidirectional: bool
    margin_deg: float
    # 阶段 1 匀速辨识配置（多档输出轴角速度 deg/s）
    sysid_speeds_deg_s: Tuple[float, ...]
    sysid_cruise_deg: float       # 每档匀速段目标行程（自动按软限位裁剪）
    sysid_accel_deg_s2: float     # 梯形轨迹加速度 (deg/s^2)
    # 阶段 2 复合工况配置
    eval_cruise_deg: float        # 往返大行程匀速距离 (deg)
    eval_cruise_speed: float      # 匀速段目标速度 (deg/s)
    eval_step_deg: float          # 附加小步阶跃幅度 (deg)
    settle_band_deg: float        # 阶跃整定容差 (deg)
    hold_s: float                 # 到位稳态采样时长 (s)
    # 默认基准参数与搜索边界: (angle_kp, angle_ki, angle_max_rpm, speed_kp)
    x0: Tuple[float, float, float, float]
    bounds: Tuple[Tuple[float, float], ...]
    lock_angle_ki_zero: bool      # 默认是否锁定外环 ki=0（龙门架/拨盘强烈建议 True）
    max_safe_cmd: int             # 保护阈值：连续高频满幅振荡时中止当前 trial
    gear_ratio_rpm_per_deg_s: float  # 理论转子 RPM / 输出轴 deg/s（M2006 36:1 = 6.0）


PRESETS: Dict[str, ModulePreset] = {
    "gantry_x": ModulePreset(
        tune_sym="g_gantry_x_tune",
        fb_sym="g_gantry_x_tune_fb",
        bidirectional=True,
        margin_deg=15.0,
        sysid_speeds_deg_s=(80.0, 160.0, 260.0),
        sysid_cruise_deg=260.0,
        sysid_accel_deg_s2=900.0,
        eval_cruise_deg=220.0,
        eval_cruise_speed=260.0,
        eval_step_deg=35.0,
        settle_band_deg=0.5,
        hold_s=0.35,
        x0=(160.0, 0.0, 3000.0, 16.0),
        bounds=((60.0, 320.0), (0.0, 60.0), (1800.0, 3600.0), (8.0, 24.0)),
        lock_angle_ki_zero=True,
        max_safe_cmd=7800,
        gear_ratio_rpm_per_deg_s=6.0,
    ),
    "gantry_z": ModulePreset(
        tune_sym="g_gantry_z_tune",
        fb_sym="g_gantry_z_tune_fb",
        bidirectional=True,
        margin_deg=15.0,
        sysid_speeds_deg_s=(80.0, 160.0, 240.0),
        sysid_cruise_deg=220.0,
        sysid_accel_deg_s2=800.0,
        eval_cruise_deg=200.0,
        eval_cruise_speed=240.0,
        eval_step_deg=35.0,
        settle_band_deg=0.5,
        hold_s=0.35,
        x0=(160.0, 0.0, 3000.0, 12.0),
        bounds=((60.0, 300.0), (0.0, 60.0), (1800.0, 3600.0), (7.0, 18.0)),
        lock_angle_ki_zero=True,
        max_safe_cmd=7800,
        gear_ratio_rpm_per_deg_s=6.0,
    ),
    "vtx": ModulePreset(
        tune_sym="g_vtx_tune",
        fb_sym="g_vtx_tune_fb",
        bidirectional=True,
        margin_deg=10.0,
        sysid_speeds_deg_s=(80.0, 150.0, 220.0),
        sysid_cruise_deg=160.0,
        sysid_accel_deg_s2=700.0,
        eval_cruise_deg=140.0,
        eval_cruise_speed=200.0,
        eval_step_deg=30.0,
        settle_band_deg=0.5,
        hold_s=0.35,
        x0=(150.0, 0.0, 2400.0, 12.0),
        bounds=((50.0, 280.0), (0.0, 60.0), (1200.0, 3200.0), (6.0, 20.0)),
        lock_angle_ki_zero=True,
        max_safe_cmd=7800,
        gear_ratio_rpm_per_deg_s=6.0,
    ),
    "gimbal": ModulePreset(
        tune_sym="g_gimbal_tune",
        fb_sym="g_gimbal_tune_fb",
        bidirectional=True,
        margin_deg=2.0,
        sysid_speeds_deg_s=(20.0, 40.0),
        sysid_cruise_deg=16.0,
        sysid_accel_deg_s2=250.0,
        eval_cruise_deg=16.0,
        eval_cruise_speed=35.0,
        eval_step_deg=8.0,
        settle_band_deg=0.5,
        hold_s=0.35,
        x0=(35.0, 15.0, 100.0, 50.0),
        bounds=((15.0, 65.0), (0.0, 50.0), (60.0, 120.0), (35.0, 75.0)),
        lock_angle_ki_zero=False,
        max_safe_cmd=14000,
        gear_ratio_rpm_per_deg_s=1.0 / 6.0,
    ),
    "shoot": ModulePreset(
        tune_sym="g_shoot_tune",
        fb_sym="g_shoot_tune_fb",
        bidirectional=False,
        margin_deg=0.0,
        sysid_speeds_deg_s=(120.0, 240.0, 360.0),
        sysid_cruise_deg=180.0,
        sysid_accel_deg_s2=1500.0,
        eval_cruise_deg=180.0,
        eval_cruise_speed=300.0,
        eval_step_deg=60.0,
        settle_band_deg=0.8,
        hold_s=0.25,
        x0=(100.0, 0.0, 3000.0, 14.0),
        bounds=((40.0, 260.0), (0.0, 40.0), (1800.0, 4200.0), (6.0, 22.0)),
        lock_angle_ki_zero=True,
        max_safe_cmd=14500,
        gear_ratio_rpm_per_deg_s=19.0 / 6.0,
    ),
}


# ==================== 2. 数据结构定义 ====================

@dataclass
class SysIdResult:
    u_gravity: float          # 恒定偏置/重力电流 (cmd)
    u_coulomb: float          # 库仑摩擦电流 (cmd)
    b_viscous: float          # 粘滞阻尼系数 (cmd / rpm)
    j_inertia: float          # 等效惯量 (cmd / (rpm/s))
    r2_score: float           # 动力学方程拟合优度 R^2
    k_ff_rpm_per_deg_s: float # 实测 rpm / (deg/s) 换算比
    tau_mech_s: float         # 机电时间常数 J / B (s)
    sample_count: int
    phys_speed_kp: float      # 物理模型推导的内环建议 speed_kp
    phys_angle_kp: float      # 物理模型推导的外环建议 angle_kp


@dataclass
class TrialMetrics:
    trial_id: int
    stage: str                # "lhs" | "surrogate" | "verify"
    angle_kp: float
    angle_ki: float
    angle_max_rpm: float
    speed_kp: float
    cost: float
    cruise_lag_pos_deg: float # 正向匀速段跟踪误差 RMS (deg)
    cruise_lag_neg_deg: float # 反向匀速段跟踪误差 RMS (deg)
    cruise_max_lag_deg: float # 匀速段最大滞后 (deg)
    cruise_rpm_ripple: float  # 匀速段转速纹波 std (rpm)
    reversal_err_deg: float   # 换向过渡峰值误差 (deg)
    step_settle_ms: float     # 阶跃整定时间 (ms)
    step_overshoot_deg: float # 阶跃超调量 (deg)
    ss_err_deg: float         # 稳态位置误差 (deg)
    hold_cmd_jitter: float    # 静止保持电流抖动 std (cmd)
    aborted: bool


# ==================== 3. OpenOCD TCL 通信与离线仿真后端 ====================

class OpenOcdTcl:
    """OpenOCD TCL (127.0.0.1:6666) 轻量客户端，兼容 EmberProbe WinUSB J-Link。"""

    def __init__(self, host: str = "127.0.0.1", port: int = 6666, timeout: float = 2.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock: Optional[socket.socket] = None

    def connect(self) -> None:
        self.sock = socket.create_connection((self.host, self.port), timeout=3.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(self.timeout)

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def cmd(self, text: str) -> str:
        assert self.sock is not None, "OpenOCD 未连接"
        self.sock.sendall(text.encode("ascii") + b"\x1a")
        buf = bytearray()
        while True:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("OpenOCD 连接中断")
            idx = chunk.find(b"\x1a")
            if idx != -1:
                buf.extend(chunk[:idx])
                break
            buf.extend(chunk)
        return buf.decode("utf-8", errors="replace").strip()

    def read_u32_array(self, addr: int, count: int) -> List[int]:
        raw = self.cmd(f"read_memory 0x{addr:08x} 32 {count}")
        parts = raw.split()
        if len(parts) < count:
            raise RuntimeError(f"read_memory 返回不足: {raw!r}")
        return [int(p, 0) for p in parts[:count]]

    def write_u32_array(self, addr: int, values: List[int]) -> None:
        body = " ".join(f"0x{v & 0xffffffff:08x}" for v in values)
        self.cmd(f"write_memory 0x{addr:08x} 32 {{{body}}}")


class SwdBackend:
    """统一硬件与仿真访问接口。"""

    def write_tune(
        self,
        enable: int,
        target_deg: float,
        angle_kp: float,
        angle_ki: float,
        angle_max_rpm: float,
        speed_kp: float,
        apply_seq: int,
    ) -> None:
        raise NotImplementedError

    def read_fb(self) -> Tuple[float, float, int, int, int, float, float]:
        """返回 (target_deg, actual_deg, speed_rpm, cmd, active, limit_min, limit_max)"""
        raise NotImplementedError

    def sleep(self, dt: float) -> None:
        time.sleep(dt)

    def now(self) -> float:
        return time.perf_counter()

    def close(self) -> None:
        pass


class OpenOcdSwdBackend(SwdBackend):
    def __init__(self, tcl: OpenOcdTcl, tune_addr: int, fb_addr: int):
        self.tcl = tcl
        self.tune_addr = tune_addr
        self.fb_addr = fb_addr

    def write_tune(
        self,
        enable: int,
        target_deg: float,
        angle_kp: float,
        angle_ki: float,
        angle_max_rpm: float,
        speed_kp: float,
        apply_seq: int,
    ) -> None:
        blob = struct.pack(
            TUNE_FMT,
            int(enable),
            float(target_deg),
            float(angle_kp),
            float(angle_ki),
            float(angle_max_rpm),
            float(speed_kp),
            int(apply_seq),
        )
        words = list(struct.unpack(f"<{TUNE_WORDS}I", blob))
        self.tcl.write_u32_array(self.tune_addr, words)

    def read_fb(self) -> Tuple[float, float, int, int, int, float, float]:
        words = self.tcl.read_u32_array(self.fb_addr, FB_WORDS)
        blob = struct.pack(f"<{FB_WORDS}I", *words)
        return struct.unpack(FB_FMT, blob)

    def close(self) -> None:
        self.tcl.close()


class SimulatedPlantBackend(SwdBackend):
    """
    内置 1kHz 高保真双环被控对象仿真器（用于 --sim 离线验证算法与拟合精度）。
    模拟重力偏置、库仑摩擦、粘滞阻尼、等效惯量、内环速度 PI 与外环位置 PI。
    """

    def __init__(self, module: str, preset: ModulePreset):
        self.preset = preset
        self.t_sim = 0.0
        self.limit_min = 10.0 if preset.bidirectional else 0.0
        self.limit_max = 880.0 if module == "gantry_z" else (1500.0 if module == "gantry_x" else 300.0)
        if module == "gimbal":
            self.limit_min, self.limit_max = -15.0, 15.0
        elif not preset.bidirectional:
            self.limit_min, self.limit_max = 0.0, 0.0

        # 真实物理参数（待阶段 1 辨识验证）
        self.u_g = 2200.0 if module == "gantry_z" else 80.0
        self.u_c = 420.0
        self.b_v = 0.55
        self.j_eq = 0.032
        self.k_ratio = preset.gear_ratio_rpm_per_deg_s
        self.speed_ki = 50.0
        self.cmd_max = float(preset.max_safe_cmd)

        # 状态
        self.actual_deg = 250.0 if preset.bidirectional else 0.0
        if module == "gimbal":
            self.actual_deg = 0.0
        self.speed_rpm = 0.0
        self.cmd_out = 0.0
        self.angle_i = 0.0
        self.speed_i = self.u_g
        self.rng = np.random.default_rng(42)

        # 寄存的 tune 指令
        self.enable = 0
        self.target_deg = self.actual_deg
        self.angle_kp, self.angle_ki, self.angle_max_rpm, self.speed_kp = preset.x0
        self.last_seq = 0

    def _step_physics(self, dt_total: float) -> None:
        sub_dt = 0.001
        steps = max(1, int(round(dt_total / sub_dt)))
        dt = dt_total / steps
        for _ in range(steps):
            tgt = self.target_deg
            if self.limit_max > self.limit_min:
                tgt = float(np.clip(tgt, self.limit_min, self.limit_max))
            if self.enable == 0:
                self.cmd_out = 0.0
                self.speed_rpm *= 0.98
                continue

            err_deg = tgt - self.actual_deg
            self.angle_i = float(np.clip(self.angle_i + self.angle_ki * err_deg * dt, -500.0, 500.0))
            trpm = self.angle_kp * err_deg + self.angle_i
            trpm = float(np.clip(trpm, -self.angle_max_rpm, self.angle_max_rpm))

            err_rpm = trpm - self.speed_rpm
            self.speed_i = float(np.clip(self.speed_i + self.speed_ki * err_rpm * dt, -3000.0, 3000.0))
            cmd = self.speed_kp * err_rpm + self.speed_i
            cmd = float(np.clip(cmd, -self.cmd_max, self.cmd_max))
            self.cmd_out = cmd

            # 物理动力学更新
            if abs(self.speed_rpm) > 3.0:
                fric = self.u_c * math.copysign(1.0, self.speed_rpm)
            else:
                net_static = cmd - self.u_g
                if abs(net_static) <= self.u_c:
                    fric = net_static
                else:
                    fric = self.u_c * math.copysign(1.0, net_static)

            accel_rpm_s = (cmd - self.u_g - fric - self.b_v * self.speed_rpm) / self.j_eq
            self.speed_rpm += accel_rpm_s * dt
            self.actual_deg += (self.speed_rpm / self.k_ratio) * dt
            self.t_sim += dt

    def write_tune(
        self,
        enable: int,
        target_deg: float,
        angle_kp: float,
        angle_ki: float,
        angle_max_rpm: float,
        speed_kp: float,
        apply_seq: int,
    ) -> None:
        self.enable = enable
        self.target_deg = target_deg
        if apply_seq != self.last_seq:
            self.angle_kp = angle_kp
            self.angle_ki = angle_ki
            self.angle_max_rpm = angle_max_rpm
            self.speed_kp = speed_kp
            self.angle_i = 0.0
            self.last_seq = apply_seq

    def read_fb(self) -> Tuple[float, float, int, int, int, float, float]:
        rpm_meas = int(round(self.speed_rpm + self.rng.normal(0.0, 4.0)))
        cmd_meas = int(round(self.cmd_out + self.rng.normal(0.0, 8.0)))
        tgt = self.target_deg
        if self.limit_max > self.limit_min:
            tgt = float(np.clip(tgt, self.limit_min, self.limit_max))
        return (tgt, float(self.actual_deg), rpm_meas, cmd_meas, 1, self.limit_min, self.limit_max)

    def sleep(self, dt: float) -> None:
        self._step_physics(dt)

    def now(self) -> float:
        return self.t_sim


# ==================== 4. ELF 符号解析与 OpenOCD 启动 ====================

def find_elf_symbols(elf_path: Path, names: List[str]) -> Dict[str, int]:
    if ELFFile is None:
        raise RuntimeError("缺少 pyelftools，请先执行: pip install pyelftools")
    found: Dict[str, int] = {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        for sec in elf.iter_sections():
            if not hasattr(sec, "iter_symbols"):
                continue
            for sym in sec.iter_symbols():
                if sym.name in names:
                    found[sym.name] = int(sym["st_value"])
    missing = [n for n in names if n not in found]
    if missing:
        raise RuntimeError(f"ELF 中未找到符号: {missing}")
    return found


def maybe_start_openocd(
    openocd_bin: str,
    speed_khz: int,
    host: str = "127.0.0.1",
    port: int = 6666,
    log_path: Path = Path("tune_output/openocd.log"),
) -> Tuple[subprocess.Popen, object]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = log_path.open("w", encoding="utf-8")
    cmd = [
        openocd_bin,
        "-f", "interface/jlink.cfg",
        "-c", "transport select swd",
        "-c", f"adapter speed {speed_khz}",
        "-f", "target/stm32h7x.cfg",
    ]
    print(f"[OpenOCD] 启动中 (日志: {log_path})")
    proc = subprocess.Popen(cmd, stdout=log_file, stderr=log_file)
    deadline = time.time() + 6.0
    while time.time() < deadline:
        if proc.poll() is not None:
            log_file.close()
            err_txt = log_path.read_text(encoding="utf-8", errors="ignore")
            raise RuntimeError(f"OpenOCD 启动失败（请确认已断开 EmberProbe/其他调试器）：\n{err_txt}")
        try:
            test_sock = socket.create_connection((host, port), timeout=0.3)
            test_sock.close()
            return proc, log_file
        except OSError:
            time.sleep(0.15)
    proc.terminate()
    log_file.close()
    err_txt = log_path.read_text(encoding="utf-8", errors="ignore")
    raise RuntimeError(f"等待 OpenOCD 端口 {port} 超时，日志如下：\n{err_txt}")


# ==================== 5. 梯形轨迹生成器与采样执行器 ====================

def generate_trapezoid_samples(
    start_deg: float,
    end_deg: float,
    cruise_speed: float,
    accel: float,
    dt: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    生成平滑梯形速度轨迹：返回 (t_arr, target_deg_arr, phase_arr)
    phase: 0=加速段, 1=匀速段, 2=减速段
    """
    dist = end_deg - start_deg
    sign = 1.0 if dist >= 0 else -1.0
    abs_dist = abs(dist)
    if abs_dist < 1e-4:
        return np.array([0.0]), np.array([end_deg]), np.array([2], dtype=int)

    v_peak = min(cruise_speed, math.sqrt(abs_dist * accel))
    t_acc = v_peak / accel
    d_acc = 0.5 * accel * t_acc * t_acc
    d_cruise = max(0.0, abs_dist - 2.0 * d_acc)
    t_cruise = d_cruise / v_peak if v_peak > 1e-6 else 0.0
    t_total = 2.0 * t_acc + t_cruise

    n_steps = max(2, int(math.ceil(t_total / dt)))
    t_arr = np.linspace(0.0, t_total, n_steps)
    pos = np.empty_like(t_arr)
    phase = np.empty(n_steps, dtype=int)

    for i, t in enumerate(t_arr):
        if t < t_acc:
            s = 0.5 * accel * t * t
            phase[i] = 0
        elif t < t_acc + t_cruise:
            s = d_acc + v_peak * (t - t_acc)
            phase[i] = 1
        else:
            td = t_total - t
            s = abs_dist - 0.5 * accel * td * td
            phase[i] = 2
        pos[i] = start_deg + sign * s

    pos[-1] = end_deg
    return t_arr, pos, phase


class MotionRunner:
    """负责与下位机同步软限位、按梯形轨迹或阶跃发送目标并高速记录波形。"""

    def __init__(self, backend: SwdBackend, preset: ModulePreset, dt: float = 0.01):
        self.backend = backend
        self.preset = preset
        self.dt = dt
        self.seq = 1
        self.has_limits = False
        self.safe_min = -1e9
        self.safe_max = 1e9

    def sync_limits(self) -> Tuple[float, float, float]:
        tgt, act, rpm, cmd, active, lmin, lmax = self.backend.read_fb()
        if active == 0:
            raise RuntimeError("下位机 active=0，请先将遥控器拨到允许调参的安全档位并确保电机在线。")
        if lmax > lmin + 1.0:
            self.has_limits = True
            self.safe_min = lmin + self.preset.margin_deg
            self.safe_max = lmax - self.preset.margin_deg
            if self.safe_max <= self.safe_min + 10.0:
                raise RuntimeError(f"安全活动区间过窄: [{self.safe_min:.1f}, {self.safe_max:.1f}]")
        else:
            self.has_limits = False
        return act, self.safe_min, self.safe_max

    def clamp_target(self, deg: float) -> float:
        if self.has_limits:
            return float(np.clip(deg, self.safe_min, self.safe_max))
        return float(deg)

    def disable(self) -> None:
        try:
            _, act, _, _, _, _, _ = self.backend.read_fb()
        except Exception:
            act = 0.0
        self.seq += 1
        self.backend.write_tune(0, act, *self.preset.x0, self.seq)

    def move_smooth_and_record(
        self,
        start_deg: float,
        end_deg: float,
        speed_deg_s: float,
        accel_deg_s2: float,
        params: Tuple[float, float, float, float],
        bump_seq: bool = False,
        hold_s: float = 0.2,
    ) -> Dict[str, np.ndarray]:
        end_deg = self.clamp_target(end_deg)
        start_deg = self.clamp_target(start_deg)
        t_traj, pos_traj, phase_traj = generate_trapezoid_samples(
            start_deg, end_deg, speed_deg_s, accel_deg_s2, self.dt
        )
        n_hold = max(1, int(round(hold_s / self.dt)))
        all_pos = np.concatenate([pos_traj, np.full(n_hold, end_deg)])
        all_phase = np.concatenate([phase_traj, np.full(n_hold, 3, dtype=int)])  # 3=稳态保持

        ts, tgts, acts, rpms, cmds, phases = [], [], [], [], [], []
        t0 = self.backend.now()
        aborted = False
        high_cmd_streak = 0

        if bump_seq:
            self.seq += 1

        for idx in range(len(all_pos)):
            cmd_deg = float(all_pos[idx])
            self.backend.write_tune(1, cmd_deg, params[0], params[1], params[2], params[3], self.seq)
            self.backend.sleep(self.dt)
            fb_tgt, fb_act, fb_rpm, fb_cmd, active, _, _ = self.backend.read_fb()
            if active == 0:
                raise KeyboardInterrupt("检测到遥控器断开安全档位 (active=0)，立即安全停止。")

            t_now = self.backend.now() - t0
            ts.append(t_now)
            tgts.append(fb_tgt)
            acts.append(fb_act)
            rpms.append(float(fb_rpm))
            cmds.append(float(fb_cmd))
            phases.append(int(all_phase[idx]))

            # 简单防飞车/持续满幅发散保护
            if abs(fb_cmd) >= self.preset.max_safe_cmd:
                high_cmd_streak += 1
            else:
                high_cmd_streak = 0
            if high_cmd_streak >= 15:
                aborted = True
                break

        return {
            "t": np.asarray(ts, dtype=float),
            "target": np.asarray(tgts, dtype=float),
            "actual": np.asarray(acts, dtype=float),
            "rpm": np.asarray(rpms, dtype=float),
            "cmd": np.asarray(cmds, dtype=float),
            "phase": np.asarray(phases, dtype=int),
            "aborted": np.asarray([1 if aborted else 0], dtype=int),
        }

    def move_to_target_and_record(
        self,
        target_deg: float,
        params: Tuple[float, float, float, float],
        max_dur_s: float = 2.0,
        hold_s: float = 0.35,
    ) -> Dict[str, np.ndarray]:
        """一次性递增 apply_seq 下发远端目标，循环内仅高速 read_fb，不触发重复清积分，完整记录加速-匀速巡航-制动-稳态全过程。"""
        target_deg = self.clamp_target(target_deg)
        self.seq += 1
        self.backend.write_tune(1, target_deg, params[0], params[1], params[2], params[3], self.seq)
        ts, tgts, acts, rpms, cmds = [], [], [], [], []
        t0 = self.backend.now()
        aborted = False
        high_cmd_streak = 0
        settled_t0: Optional[float] = None

        while (self.backend.now() - t0) < max_dur_s:
            self.backend.sleep(self.dt)
            fb_tgt, fb_act, fb_rpm, fb_cmd, active, _, _ = self.backend.read_fb()
            if active == 0:
                raise KeyboardInterrupt("检测到遥控器断开安全档位 (active=0)，立即安全停止。")
            t_now = self.backend.now() - t0
            ts.append(t_now)
            tgts.append(fb_tgt)
            acts.append(fb_act)
            rpms.append(float(fb_rpm))
            cmds.append(float(fb_cmd))

            if abs(fb_cmd) >= self.preset.max_safe_cmd:
                high_cmd_streak += 1
            else:
                high_cmd_streak = 0
            if high_cmd_streak >= 15:
                aborted = True
                break

            if abs(target_deg - fb_act) < 1.5 and abs(fb_rpm) < 35.0:
                if settled_t0 is None:
                    settled_t0 = t_now
                elif (t_now - settled_t0) >= hold_s:
                    break
            else:
                settled_t0 = None

        return {
            "t": np.asarray(ts, dtype=float),
            "target": np.asarray(tgts, dtype=float),
            "actual": np.asarray(acts, dtype=float),
            "rpm": np.asarray(rpms, dtype=float),
            "cmd": np.asarray(cmds, dtype=float),
            "aborted": np.asarray([1 if aborted else 0], dtype=int),
        }

    def step_and_record(
        self,
        target_deg: float,
        params: Tuple[float, float, float, float],
        duration_s: float = 0.55,
    ) -> Dict[str, np.ndarray]:
        target_deg = self.clamp_target(target_deg)
        self.seq += 1
        self.backend.write_tune(1, target_deg, params[0], params[1], params[2], params[3], self.seq)
        n_steps = max(2, int(round(duration_s / self.dt)))
        ts, tgts, acts, rpms, cmds = [], [], [], [], []
        t0 = self.backend.now()
        aborted = False
        high_cmd_streak = 0

        for _ in range(n_steps):
            self.backend.sleep(self.dt)
            fb_tgt, fb_act, fb_rpm, fb_cmd, active, _, _ = self.backend.read_fb()
            if active == 0:
                raise KeyboardInterrupt("检测到遥控器断开安全档位 (active=0)，立即安全停止。")
            ts.append(self.backend.now() - t0)
            tgts.append(fb_tgt)
            acts.append(fb_act)
            rpms.append(float(fb_rpm))
            cmds.append(float(fb_cmd))

            if abs(fb_cmd) >= self.preset.max_safe_cmd:
                high_cmd_streak += 1
            else:
                high_cmd_streak = 0
            if high_cmd_streak >= 15:
                aborted = True
                break

        return {
            "t": np.asarray(ts, dtype=float),
            "target": np.asarray(tgts, dtype=float),
            "actual": np.asarray(acts, dtype=float),
            "rpm": np.asarray(rpms, dtype=float),
            "cmd": np.asarray(cmds, dtype=float),
            "aborted": np.asarray([1 if aborted else 0], dtype=int),
        }


# ==================== 6. 阶段 1：多速匀速物理系统辨识 ====================

def run_system_identification(
    runner: MotionRunner,
    preset: ModulePreset,
    out_csv: Path,
) -> SysIdResult:
    """
    利用 pos_tune_t.angle_max_rpm 实现“真 1kHz 零锯齿”多档恒速往返扫描：
      - 一次性下发远端终点 target_deg + 指定限速 angle_max_rpm，消除上位机 10ms 步进锯齿；
      - 第一步：在纯恒速巡航段解耦拟合 cmd = u_g + u_c * sign(rpm) + B_v * rpm 及实测 K_ff；
      - 第二步：在加减速段用积分形式（无微分噪声）辨识等效惯量 J_eq。
    """
    act, smin, smax = runner.sync_limits()
    base_kp, _, _, base_skp = preset.x0

    if runner.has_limits:
        span = smax - smin
        stroke = min(preset.sysid_cruise_deg, 0.72 * span)
        anchor_low = smin + 0.5 * (span - stroke)
        print(f"[SysID] 移动至辨识起始位 {anchor_low:.1f}° (安全区间 [{smin:.1f}°, {smax:.1f}°], 行程 {stroke:.1f}°)...")
        runner.move_to_target_and_record(
            anchor_low, (base_kp, 0.0, min(1200.0, preset.x0[2]), base_skp), max_dur_s=3.0, hold_s=0.25
        )
    else:
        anchor_low = act
        stroke = preset.sysid_cruise_deg

    all_rows = []
    cruise_rpm_list, cruise_cmd_list = [], []
    kff_estimates = []
    dyn_segments: List[Tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    cur_pos = anchor_low

    def sweep_constant_rpm(target_end: float, limit_rpm: float, tag: str, signed_spd: float) -> float:
        target_end = runner.clamp_target(target_end)
        runner.seq += 1
        ts, tgts, acts, rpms, cmds = [], [], [], [], []
        t0 = runner.backend.now()
        max_dur = max(1.2, abs(target_end - cur_pos) / max(abs(signed_spd), 10.0) + 0.9)
        settled_cnt = 0
        runner.backend.write_tune(1, target_end, base_kp, 0.0, limit_rpm, base_skp, runner.seq)
        while (runner.backend.now() - t0) < max_dur:
            runner.backend.sleep(runner.dt)
            fb_tgt, fb_act, fb_rpm, fb_cmd, active, _, _ = runner.backend.read_fb()
            if active == 0:
                raise KeyboardInterrupt("检测到遥控器断开安全档位 (active=0)，立即安全停止。")
            ts.append(runner.backend.now() - t0)
            tgts.append(fb_tgt)
            acts.append(fb_act)
            rpms.append(float(fb_rpm))
            cmds.append(float(fb_cmd))
            if abs(target_end - fb_act) < 1.0 and abs(fb_rpm) < 25.0:
                settled_cnt += 1
                if settled_cnt >= 10:
                    break
            else:
                settled_cnt = 0

        t = np.asarray(ts, dtype=float)
        rpm = np.asarray(rpms, dtype=float)
        cmd = np.asarray(cmds, dtype=float)
        act_arr = np.asarray(acts, dtype=float)
        tgt_arr = np.asarray(tgts, dtype=float)
        if len(t) < 8:
            return float(act_arr[-1]) if len(act_arr) else cur_pos

        dt_arr = np.maximum(np.gradient(t), 1e-4)
        drpm_dt = np.gradient(rpm) / dt_arr
        # 恒速巡航判据：转速进入限速的 92% 以上且加速度小
        is_cruise = (np.abs(rpm) >= 0.92 * limit_rpm) & (np.abs(drpm_dt) < 600.0)
        c_idx = np.where(is_cruise)[0]
        for i in range(len(t)):
            all_rows.append([
                tag, f"{signed_spd:.1f}", f"{t[i]:.4f}", int(is_cruise[i]),
                f"{tgt_arr[i]:.3f}", f"{act_arr[i]:.3f}",
                f"{rpm[i]:.1f}", f"{drpm_dt[i]:.1f}", f"{cmd[i]:.1f}"
            ])

        if len(c_idx) >= 6:
            trim = max(1, int(0.15 * len(c_idx)))
            c_mid = c_idx[trim:-trim] if len(c_idx) > 2 * trim else c_idx
            cruise_rpm_list.append(rpm[c_mid])
            cruise_cmd_list.append(cmd[c_mid])
            dt_span = float(t[c_mid[-1]] - t[c_mid[0]])
            ddeg_span = float(act_arr[c_mid[-1]] - act_arr[c_mid[0]])
            if dt_span > 0.05 and abs(ddeg_span) > 5.0:
                kff_estimates.append(float(np.mean(rpm[c_mid])) / (ddeg_span / dt_span))

        dyn_segments.append((t, rpm, cmd))
        return float(act_arr[-1])

    for spd in preset.sysid_speeds_deg_s:
        limit_rpm = float(np.clip(spd * preset.gear_ratio_rpm_per_deg_s, 150.0, preset.bounds[2][1]))
        print(f"[SysID] 1kHz 恒速扫描 +{spd:.0f} deg/s (limit={limit_rpm:.0f} rpm) ...")
        cur_pos = sweep_constant_rpm(cur_pos + stroke, limit_rpm, "pos", spd)
        if preset.bidirectional:
            print(f"[SysID] 1kHz 恒速扫描 -{spd:.0f} deg/s (limit={limit_rpm:.0f} rpm) ...")
            cur_pos = sweep_constant_rpm(anchor_low, limit_rpm, "neg", -spd)

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["dir", "set_speed_deg_s", "t_s", "is_cruise", "target_deg", "actual_deg", "speed_rpm", "accel_rpm_s", "cmd"])
        w.writerows(all_rows)

    if not cruise_rpm_list:
        raise RuntimeError("未采集到有效恒速巡航样本，请检查电机是否运动或软限位行程是否过短。")

    rpm_c = np.concatenate(cruise_rpm_list)
    cmd_c = np.concatenate(cruise_cmd_list)
    sgn_c = np.sign(rpm_c)

    # 第一步：纯恒速巡航段鲁棒拟合 cmd = u_g + u_c * sign(rpm) + B_v * rpm
    def res_steady(theta: np.ndarray) -> np.ndarray:
        ug, uc, bv = theta
        return (ug + uc * sgn_c + bv * rpm_c) - cmd_c

    res1 = least_squares(
        res_steady,
        x0=np.array([float(np.median(cmd_c)), 300.0, 0.5]),
        bounds=([-10000.0, 0.0, 1e-4], [10000.0, 6000.0, 50.0]),
        loss="soft_l1",
        f_scale=60.0,
    )
    u_g, u_c, b_v = [float(v) for v in res1.x]
    pred_c = u_g + u_c * sgn_c + b_v * rpm_c
    ss_res = float(np.sum((cmd_c - pred_c) ** 2))
    ss_tot = float(np.sum((cmd_c - np.mean(cmd_c)) ** 2)) + 1e-9
    r2 = 1.0 - ss_res / ss_tot

    # 第二步：加减速坡道积分形式无微分辨识 J_eq
    d_rpm_list, int_tau_list = [], []
    win = 4
    for t, rpm, cmd in dyn_segments:
        if len(t) <= win + 1:
            continue
        for i in range(0, len(t) - win):
            j = i + win
            r_seg = rpm[i:j + 1]
            if np.min(np.abs(r_seg)) < 50.0 or (np.sign(r_seg[0]) != np.sign(r_seg[-1])):
                continue
            dr = float(rpm[j] - rpm[i])
            if abs(dr) < 150.0:
                continue
            net_cmd = cmd[i:j + 1] - u_g - u_c * np.sign(r_seg) - b_v * r_seg
            impulse = float(np.trapezoid(net_cmd, t[i:j + 1])) if hasattr(np, "trapezoid") else float(np.trapz(net_cmd, t[i:j + 1]))
            d_rpm_list.append(dr)
            int_tau_list.append(impulse)

    if len(d_rpm_list) >= 3:
        dr_arr = np.asarray(d_rpm_list, dtype=float)
        imp_arr = np.asarray(int_tau_list, dtype=float)
        res_j = least_squares(
            lambda th: th[0] * dr_arr - imp_arr,
            x0=np.array([0.03]),
            bounds=([1e-4], [5.0]),
            loss="soft_l1",
            f_scale=20.0,
        )
        j_eq = float(res_j.x[0])
    else:
        j_eq = 0.03

    k_ff = float(np.median(kff_estimates)) if kff_estimates else preset.gear_ratio_rpm_per_deg_s
    tau_mech = j_eq / max(b_v, 1e-4)

    target_wv = 60.0 * 2.0 * math.pi  # ~60 Hz 速度环目标带宽
    phys_speed_kp = float(np.clip(target_wv * j_eq - b_v, preset.bounds[3][0], preset.bounds[3][1]))
    target_wpos = 25.0  # ~4 Hz 位置环目标带宽
    phys_angle_kp = float(np.clip(target_wpos * abs(k_ff), preset.bounds[0][0], preset.bounds[0][1]))

    return SysIdResult(
        u_gravity=u_g,
        u_coulomb=u_c,
        b_viscous=b_v,
        j_inertia=j_eq,
        r2_score=r2,
        k_ff_rpm_per_deg_s=k_ff,
        tau_mech_s=tau_mech,
        sample_count=len(cmd_c),
        phys_speed_kp=phys_speed_kp,
        phys_angle_kp=phys_angle_kp,
    )


# ==================== 7. 阶段 2：复合工况评估 + 响应面/RBF 代理模型寻优 ====================

def evaluate_composite_trial(
    runner: MotionRunner,
    preset: ModulePreset,
    trial_id: int,
    stage: str,
    params: Tuple[float, float, float, float],
    anchor_low: float,
    stroke: float,
) -> TrialMetrics:
    """
    单次复合工况测试（每段只递增 1 次 apply_seq，循环内纯高速 read_fb）：
      1) 正向大行程巡航 + 制动停稳 + 稳态保持
      2) 反向大行程巡航（含换向与重力顺/逆向） + 制动停稳 + 稳态保持
      3) 附加小步阶跃（测超调、整定时间与 0.01° 稳态精度）
    """
    _, act, _, _, _, _, _ = runner.backend.read_fb()

    # 若当前离起点较远，先用基准参数归回 anchor_low
    if preset.bidirectional and abs(act - anchor_low) > 5.0:
        runner.move_to_target_and_record(anchor_low, preset.x0, max_dur_s=2.5, hold_s=0.20)
        _, act, _, _, _, _, _ = runner.backend.read_fb()

    # 1) 正向大行程巡航 + 停稳
    tgt_high = runner.clamp_target(act + stroke)
    seg_pos = runner.move_to_target_and_record(tgt_high, params, max_dur_s=2.2, hold_s=preset.hold_s)
    aborted = bool(seg_pos["aborted"][0])

    # 2) 反向大行程巡航（若是双向机构）
    if preset.bidirectional and not aborted:
        seg_neg = runner.move_to_target_and_record(anchor_low, params, max_dur_s=2.2, hold_s=preset.hold_s)
        aborted = aborted or bool(seg_neg["aborted"][0])
    else:
        seg_neg = seg_pos

    # 3) 小步阶跃（测超调与整定）
    if not aborted:
        _, cur_a, _, _, _, _, _ = runner.backend.read_fb()
        step_tgt = runner.clamp_target(cur_a + preset.eval_step_deg)
        seg_step = runner.step_and_record(step_tgt, params, duration_s=0.60)
        aborted = aborted or bool(seg_step["aborted"][0])
    else:
        seg_step = seg_pos

    if aborted or len(seg_pos["t"]) < 4:
        return TrialMetrics(
            trial_id=trial_id, stage=stage,
            angle_kp=params[0], angle_ki=params[1], angle_max_rpm=params[2], speed_kp=params[3],
            cost=999.0,
            cruise_lag_pos_deg=99.0, cruise_lag_neg_deg=99.0, cruise_max_lag_deg=99.0,
            cruise_rpm_ripple=999.0, reversal_err_deg=99.0,
            step_settle_ms=999.0, step_overshoot_deg=99.0, ss_err_deg=99.0, hold_cmd_jitter=9999.0,
            aborted=True,
        )

    def analyze_stroke(seg: Dict[str, np.ndarray], max_rpm_cfg: float) -> Tuple[float, float, float, float, float]:
        """返回 (整定时间s, 巡航转速纹波rpm, 制动超调deg, 稳态误差deg, 稳态电流抖动cmd)"""
        t = seg["t"]
        tgt = float(seg["target"][-1])
        act_arr = seg["actual"]
        rpm = seg["rpm"]
        cmd = seg["cmd"]
        err = tgt - act_arr
        direction = 1.0 if (tgt - act_arr[0]) >= 0 else -1.0

        # 巡航段：转速达到峰值转速 85% 以上的匀速区间
        peak_rpm = max(100.0, float(np.max(np.abs(rpm))))
        c_mask = np.abs(rpm) >= 0.85 * peak_rpm
        if np.sum(c_mask) >= 4:
            rpm_ripple = float(np.std(rpm[c_mask]))
        else:
            rpm_ripple = float(np.std(rpm)) * 0.2

        # 制动超调
        overshoot = float(max(0.0, np.max(direction * (act_arr - tgt))))

        # 整定时间 (进入 settle_band_deg 且不再出界)
        settle_s = float(t[-1])
        for k in range(len(err)):
            if np.all(np.abs(err[k:]) <= preset.settle_band_deg):
                settle_s = float(t[k])
                break

        # 末段稳态误差与电流抖动（取最后 10 帧或后 25%）
        n_tail = max(4, min(12, len(t) // 4))
        ss_err = float(np.mean(np.abs(err[-n_tail:])))
        hold_jit = float(np.std(cmd[-n_tail:]))
        return settle_s, rpm_ripple, overshoot, ss_err, hold_jit

    s_pos, rip_pos, os_pos, ss_pos, jit_pos = analyze_stroke(seg_pos, params[2])
    s_neg, rip_neg, os_neg, ss_neg, jit_neg = analyze_stroke(seg_neg, params[2])

    rpm_ripple = 0.5 * (rip_pos + rip_neg)
    stroke_os = max(os_pos, os_neg)
    # 用大行程正反整定时间(s)与不对称度度量巡航效率
    pos_time_ms = s_pos * 1000.0
    neg_time_ms = s_neg * 1000.0
    asym_deg = abs(os_pos - os_neg) + abs(ss_pos - ss_neg)

    # 小步阶跃指标
    st = seg_step["t"]
    s_tgt = float(seg_step["target"][-1])
    s_act = seg_step["actual"]
    s_err = s_tgt - s_act
    direction = 1.0 if (s_tgt - s_act[0]) >= 0 else -1.0
    step_os = float(max(0.0, np.max(direction * (s_act - s_tgt))))
    step_settle_ms = float(st[-1] * 1000.0)
    for k in range(len(s_err)):
        if np.all(np.abs(s_err[k:]) <= preset.settle_band_deg):
            step_settle_ms = float(st[k] * 1000.0)
            break
    n_stail = max(4, len(st) // 4)
    ss_step = float(np.mean(np.abs(s_err[-n_stail:])))
    jit_step = float(np.std(seg_step["cmd"][-n_stail:]))

    ss_err = max(ss_pos, ss_neg, ss_step)
    hold_jitter = max(jit_pos, jit_neg, jit_step)
    total_os = max(stroke_os, step_os)

    # 综合多工况代价函数：巡航速度效率 + 巡航平顺纹波 + 大行程/小步超调 + 0.01°稳态精度 + 静止抖动
    cost = (
        0.004 * (0.5 * (pos_time_ms + neg_time_ms))  # 大行程正反到达速度
        + 0.015 * rpm_ripple                         # 匀速巡航转速纹波
        + 3.0 * total_os                             # 大行程与小步超调重罚
        + 0.010 * step_settle_ms                     # 小步阶跃整定速度
        + 15.0 * ss_err                              # 0.01° 级稳态精度重罚
        + 0.003 * hold_jitter                        # 静止保持电流抖动
    )

    return TrialMetrics(
        trial_id=trial_id, stage=stage,
        angle_kp=params[0], angle_ki=params[1], angle_max_rpm=params[2], speed_kp=params[3],
        cost=float(cost),
        cruise_lag_pos_deg=pos_time_ms / 1000.0,   # 正向大行程整定耗时 (s)
        cruise_lag_neg_deg=neg_time_ms / 1000.0,   # 反向大行程整定耗时 (s)
        cruise_max_lag_deg=stroke_os,              # 大行程制动超调 (deg)
        cruise_rpm_ripple=rpm_ripple,              # 巡航匀速转速纹波 (rpm)
        reversal_err_deg=asym_deg,                 # 正反不对称度 (deg)
        step_settle_ms=step_settle_ms,             # 小步阶跃整定 (ms)
        step_overshoot_deg=step_os,                # 小步阶跃超调 (deg)
        ss_err_deg=ss_err,                         # 稳态位置误差 (deg)
        hold_cmd_jitter=hold_jitter,               # 静止电流抖动 (cmd)
        aborted=False,
    )


class SurrogateOptimizer:
    """
    混合代理模型拟合器：
      - 归一化参数空间 [0, 1]^d
      - 二阶多项式响应面 (Ridge Quadratic) 提供全局趋势与敏感度解析
      - Thin-Plate-Spline RBF 插值捕捉局部非线性谷底
      - 多起点 L-BFGS-B 在代理曲面上寻优，带最小探索间距防重复采样
    """

    def __init__(self, active_bounds: List[Tuple[float, float]], param_names: List[str]):
        self.bounds = np.asarray(active_bounds, dtype=float)
        self.names = param_names
        self.dim = len(active_bounds)
        self.X_norm: List[np.ndarray] = []
        self.y_cost: List[float] = []

    def to_norm(self, x: np.ndarray) -> np.ndarray:
        lo, hi = self.bounds[:, 0], self.bounds[:, 1]
        return (x - lo) / np.maximum(hi - lo, 1e-9)

    def from_norm(self, u: np.ndarray) -> np.ndarray:
        lo, hi = self.bounds[:, 0], self.bounds[:, 1]
        return lo + np.clip(u, 0.0, 1.0) * (hi - lo)

    def add_observation(self, x: np.ndarray, cost: float) -> None:
        self.X_norm.append(self.to_norm(x))
        self.y_cost.append(float(cost))

    def _poly_features(self, U: np.ndarray) -> np.ndarray:
        """构建 [1, u_i, u_i^2, u_i*u_j] 二阶响应面特征矩阵"""
        n, d = U.shape
        cols = [np.ones((n, 1)), U, U ** 2]
        for i in range(d):
            for j in range(i + 1, d):
                cols.append((U[:, i] * U[:, j]).reshape(n, 1))
        return np.hstack(cols)

    def fit_predict_fn(self):
        U = np.vstack(self.X_norm)
        y = np.asarray(self.y_cost, dtype=float)
        # 对极端发散值做软截断，防止破坏曲面拟合
        y_cap = np.minimum(y, np.percentile(y, 85) * 3.0 + 10.0)

        # 1) 二阶响应面（岭回归）
        Phi = self._poly_features(U)
        reg = 1e-2 * np.eye(Phi.shape[1])
        reg[0, 0] = 0.0
        coef = np.linalg.solve(Phi.T @ Phi + reg, Phi.T @ y_cap)

        # 2) 残差上拟合 RBF（若点数足够）
        rbf = None
        if len(U) >= self.dim + 3:
            res = y_cap - Phi @ coef
            rbf = RBFInterpolator(U, res, kernel="thin_plate_spline", smoothing=0.05)

        def predict(u_vec: np.ndarray) -> float:
            u2d = np.atleast_2d(u_vec)
            val = float((self._poly_features(u2d) @ coef)[0])
            if rbf is not None:
                val += float(rbf(u2d)[0])
            return val

        return predict, coef

    def suggest_next(self, min_dist: float = 0.06, seed: int = 0) -> np.ndarray:
        predict, _ = self.fit_predict_fn()
        U_obs = np.vstack(self.X_norm)
        rng = np.random.default_rng(seed + len(self.X_norm) * 17)

        # 结合当前最优点附近 + 全局随机多起点搜索代理模型极小值
        best_idx = int(np.argmin(self.y_cost))
        starts = [U_obs[best_idx]]
        for _ in range(18):
            starts.append(rng.uniform(0.0, 1.0, size=self.dim))
        for _ in range(8):
            starts.append(np.clip(U_obs[best_idx] + rng.normal(0.0, 0.12, size=self.dim), 0.0, 1.0))

        def penalized_obj(u: np.ndarray) -> float:
            dists = np.linalg.norm(U_obs - u, axis=1)
            dmin = float(np.min(dists))
            pen = 0.0
            if dmin < min_dist:
                pen = 50.0 * (min_dist - dmin) ** 2
            return predict(u) + pen

        best_u = starts[0]
        best_val = float("inf")
        bnds = [(0.0, 1.0)] * self.dim
        for s in starts:
            res = minimize(penalized_obj, s, method="L-BFGS-B", bounds=bnds)
            if res.fun < best_val:
                best_val = float(res.fun)
                best_u = res.x

        return self.from_norm(best_u)

    def sensitivity_analysis(self) -> Dict[str, float]:
        """在最优解附近评估各参数的局部方差敏感度（用于报告哪些参数最关键）。"""
        predict, _ = self.fit_predict_fn()
        U_obs = np.vstack(self.X_norm)
        u_best = U_obs[int(np.argmin(self.y_cost))]
        scores = {}
        grid = np.linspace(0.0, 1.0, 21)
        for i, name in enumerate(self.names):
            vals = []
            for g in grid:
                u = u_best.copy()
                u[i] = g
                vals.append(predict(u))
            scores[name] = float(np.std(vals))
        total = sum(scores.values()) + 1e-9
        return {k: 100.0 * v / total for k, v in scores.items()}


# ==================== 8. 主流程与报告生成 ====================

def pack_full_params(
    active_x: np.ndarray,
    lock_ki_zero: bool,
) -> Tuple[float, float, float, float]:
    if lock_ki_zero:
        return (float(active_x[0]), 0.0, float(active_x[1]), float(active_x[2]))
    return (float(active_x[0]), float(active_x[1]), float(active_x[2]), float(active_x[3]))


def main() -> None:
    parser = argparse.ArgumentParser(description="HeavyRobot 系统辨识 + 多工况响应面拟合 SWD 自动调参脚本")
    parser.add_argument("--module", required=True, choices=list(PRESETS.keys()), help="调参模块名")
    parser.add_argument("--elf", type=Path, default=None, help="固件 ELF 路径（--sim 模式下可省略）")
    parser.add_argument("--auto-openocd", action="store_true", help="自动拉起 OpenOCD J-Link SWD")
    parser.add_argument("--openocd-bin", default="openocd", help="OpenOCD 可执行文件名或路径")
    parser.add_argument("--speed-khz", type=int, default=1000, help="SWD 时钟频率 (kHz)")
    parser.add_argument("--lhs-trials", type=int, default=10, help="阶段 2 拉丁超立方探索轮数")
    parser.add_argument("--refine-trials", type=int, default=8, help="阶段 2 代理模型引导精修轮数")
    parser.add_argument("--free-ki", action="store_true", help="放开外环 angle_ki 参与寻优（默认龙门架/拨盘锁 0）")
    parser.add_argument("--skip-sysid", action="store_true", help="跳过阶段 1 匀速物理辨识，直接进入阶段 2")
    parser.add_argument("--sim", action="store_true", help="使用内置物理仿真器离线干跑验证")
    parser.add_argument("--out-dir", type=Path, default=Path("."), help="输出报告与 CSV 目录")
    args = parser.parse_args()

    preset = PRESETS[args.module]
    lock_ki = preset.lock_angle_ki_zero and (not args.free_ki)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    ts_tag = time.strftime("%Y%m%d-%H%M%S")

    openocd_proc: Optional[subprocess.Popen] = None
    openocd_log = None
    backend: Optional[SwdBackend] = None

    try:
        if args.sim:
            print(f"[{args.module}] 启动离线物理仿真模式 (--sim)...")
            backend = SimulatedPlantBackend(args.module, preset)
        else:
            if args.elf is None or not args.elf.exists():
                raise FileNotFoundError(f"必须提供有效的 --elf 文件路径: {args.elf}")
            syms = find_elf_symbols(args.elf, [preset.tune_sym, preset.fb_sym])
            tune_addr = syms[preset.tune_sym]
            fb_addr = syms[preset.fb_sym]
            print(f"[{args.module}] 符号解析成功: {preset.tune_sym}=0x{tune_addr:08x}, {preset.fb_sym}=0x{fb_addr:08x}")
            if args.auto_openocd:
                print(f"[{args.module}] 正在拉起 OpenOCD ({args.speed_khz} kHz)...")
                openocd_proc, openocd_log = maybe_start_openocd(
                    args.openocd_bin, args.speed_khz, log_path=args.out_dir / "openocd.log"
                )
            tcl = OpenOcdTcl()
            tcl.connect()
            backend = OpenOcdSwdBackend(tcl, tune_addr, fb_addr)

        runner = MotionRunner(backend, preset, dt=0.01)
        act0, smin, smax = runner.sync_limits()
        print(f"[{args.module}] 连接就绪 | 当前角度={act0:.2f}° | 安全限位=[{smin:.1f}°, {smax:.1f}°]")

        # ---------- 阶段 1：匀速物理系统辨识 ----------
        sysid: Optional[SysIdResult] = None
        if not args.skip_sysid:
            sysid_csv = args.out_dir / f"sysid_cruise_{args.module}_{ts_tag}.csv"
            sysid = run_system_identification(runner, preset, sysid_csv)
            print("\n================ 阶段 1：物理系统辨识结果 ================")
            print(f"  有效样本数        : {sysid.sample_count} (拟合优度 R^2 = {sysid.r2_score:.4f})")
            print(f"  重力/偏置电流 u_g : {sysid.u_gravity:+.1f} cmd")
            print(f"  库仑摩擦电流 u_c  : {sysid.u_coulomb:.1f} cmd")
            print(f"  粘滞阻尼系数 B_v  : {sysid.b_viscous:.4f} cmd/rpm")
            print(f"  等效转动惯量 J_eq : {sysid.j_inertia:.5f} cmd/(rpm/s)  (机电时间常数 tau={sysid.tau_mech_s*1000:.1f} ms)")
            print(f"  实测前馈换算 K_ff : {sysid.k_ff_rpm_per_deg_s:.3f} rpm/(deg/s) (理论 {preset.gear_ratio_rpm_per_deg_s:.3f})")
            print(f"  物理模型初推参数  : angle_kp={sysid.phys_angle_kp:.1f}, speed_kp={sysid.phys_speed_kp:.1f}")
            print("==========================================================\n")

        # ---------- 阶段 2：复合工况 + LHS + 代理模型拟合寻优 ----------
        if runner.has_limits:
            span = smax - smin
            stroke = min(preset.eval_cruise_deg, 0.65 * span)
            anchor_low = smin + 0.5 * (span - stroke)
        else:
            stroke = preset.eval_cruise_deg
            anchor_low = act0

        if lock_ki:
            active_names = ["angle_kp", "angle_max_rpm", "speed_kp"]
            active_bounds = [preset.bounds[0], preset.bounds[2], preset.bounds[3]]
            seed_center = np.array([
                sysid.phys_angle_kp if sysid else preset.x0[0],
                preset.x0[2],
                sysid.phys_speed_kp if sysid else preset.x0[3],
            ], dtype=float)
        else:
            active_names = ["angle_kp", "angle_ki", "angle_max_rpm", "speed_kp"]
            active_bounds = list(preset.bounds)
            seed_center = np.array([
                sysid.phys_angle_kp if sysid else preset.x0[0],
                preset.x0[1],
                preset.x0[2],
                sysid.phys_speed_kp if sysid else preset.x0[3],
            ], dtype=float)

        opt = SurrogateOptimizer(active_bounds, active_names)
        trials: List[TrialMetrics] = []

        # 2a. 构建 LHS 采样点（第 1 点固定为物理模型推荐中心点）
        sampler = qmc.LatinHypercube(d=len(active_bounds), seed=2027)
        lhs_u = sampler.random(n=max(1, args.lhs_trials - 1))
        lhs_points = [seed_center] + [opt.from_norm(u) for u in lhs_u]

        header = (
            f"{'ID':>2s} {'阶段':>9s} | {'a_kp':>6s} {'a_ki':>5s} {'max_r':>6s} {'s_kp':>5s} | "
            f"{'cost':>6s} | {'正耗s':>5s} {'反耗s':>5s} {'大OS':>5s} {'纹波':>5s} | "
            f"{'OS':>5s} {'整定':>5s} {'稳态':>6s} {'抖动':>5s}"
        )
        print("================ 阶段 2：多工况 LHS + 代理拟合寻优 ================")
        print(header)
        print("-" * len(header))

        def run_and_log(tid: int, stage: str, x_vec: np.ndarray) -> TrialMetrics:
            p4 = pack_full_params(x_vec, lock_ki)
            m = evaluate_composite_trial(runner, preset, tid, stage, p4, anchor_low, stroke)
            trials.append(m)
            opt.add_observation(x_vec, m.cost)
            flag = " [ABORT]" if m.aborted else ""
            print(
                f"{m.trial_id:2d} {m.stage:>9s} | {m.angle_kp:6.1f} {m.angle_ki:5.1f} {m.angle_max_rpm:6.0f} {m.speed_kp:5.1f} | "
                f"{m.cost:6.2f} | {m.cruise_lag_pos_deg:5.2f} {m.cruise_lag_neg_deg:5.2f} {m.cruise_max_lag_deg:5.2f} {m.cruise_rpm_ripple:5.1f} | "
                f"{m.step_overshoot_deg:5.2f} {m.step_settle_ms:5.0f} {m.ss_err_deg:6.3f} {m.hold_cmd_jitter:5.1f}{flag}"
            )
            return m

        tid = 1
        for x_pt in lhs_points:
            run_and_log(tid, "lhs", x_pt)
            tid += 1

        # 2b. 代理模型引导迭代精修
        for r in range(args.refine_trials):
            x_next = opt.suggest_next(min_dist=0.05, seed=100 + r)
            run_and_log(tid, "surrogate", x_next)
            tid += 1

        # 汇总最优结果与敏感度分析
        valid_trials = [t for t in trials if not t.aborted]
        best = min(valid_trials, key=lambda t: t.cost) if valid_trials else trials[0]
        sens = opt.sensitivity_analysis()

        # 落盘试验 CSV
        trials_csv = args.out_dir / f"tune_trials_{args.module}_{ts_tag}.csv"
        with trials_csv.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow([
                "trial_id", "stage", "angle_kp", "angle_ki", "angle_max_rpm", "speed_kp",
                "cost", "cruise_lag_pos_deg", "cruise_lag_neg_deg", "cruise_max_lag_deg",
                "cruise_rpm_ripple", "reversal_err_deg", "step_settle_ms",
                "step_overshoot_deg", "ss_err_deg", "hold_cmd_jitter", "aborted",
            ])
            for m in trials:
                w.writerow([
                    m.trial_id, m.stage, f"{m.angle_kp:.2f}", f"{m.angle_ki:.2f}",
                    f"{m.angle_max_rpm:.1f}", f"{m.speed_kp:.2f}", f"{m.cost:.3f}",
                    f"{m.cruise_lag_pos_deg:.3f}", f"{m.cruise_lag_neg_deg:.3f}",
                    f"{m.cruise_max_lag_deg:.3f}", f"{m.cruise_rpm_ripple:.2f}",
                    f"{m.reversal_err_deg:.3f}", f"{m.step_settle_ms:.1f}",
                    f"{m.step_overshoot_deg:.3f}", f"{m.ss_err_deg:.4f}",
                    f"{m.hold_cmd_jitter:.2f}", int(m.aborted),
                ])

        # 生成可读报告与可直接复制的 C 配置片段
        report_path = args.out_dir / f"sysid_report_{args.module}_{ts_tag}.txt"
        lines = [
            f"=== HeavyRobot [{args.module}] 系统辨识与响应面寻优报告 ({ts_tag}) ===",
            "",
        ]
        if sysid is not None:
            lines += [
                "[1] 物理动力学辨识 (cmd = u_g + u_c*sign(rpm) + B_v*rpm + J_eq*d(rpm)/dt)",
                f"    R^2 = {sysid.r2_score:.4f} (样本数={sysid.sample_count})",
                f"    重力/偏置电流 u_g  = {sysid.u_gravity:+.1f} cmd",
                f"    库仑摩擦电流 u_c   = {sysid.u_coulomb:.1f} cmd",
                f"    粘滞阻尼 B_v       = {sysid.b_viscous:.4f} cmd/rpm",
                f"    等效惯量 J_eq      = {sysid.j_inertia:.5f} cmd/(rpm/s) (tau={sysid.tau_mech_s*1000:.1f} ms)",
                f"    实测速度前馈 K_ff  = {sysid.k_ff_rpm_per_deg_s:.3f} rpm/(deg/s)",
                "",
            ]
        lines += [
            "[2] 代理模型参数敏感度占比（对综合性能影响权重）",
            *[f"    {k:<15s}: {v:5.1f}%" for k, v in sorted(sens.items(), key=lambda kv: -kv[1])],
            "",
            f"[3] 最优实测参数 (Trial #{best.trial_id}, cost={best.cost:.3f})",
            f"    大行程耗时(+/-): {best.cruise_lag_pos_deg:.2f}s / {best.cruise_lag_neg_deg:.2f}s (大行程制动超调 {best.cruise_max_lag_deg:.2f}°)",
            f"    换向瞬态误差 : {best.reversal_err_deg:.2f}° | 匀速转速纹波: {best.cruise_rpm_ripple:.1f} rpm",
            f"    阶跃超调/整定: {best.step_overshoot_deg:.2f}° / {best.step_settle_ms:.0f} ms",
            f"    稳态精度/抖动: {best.ss_err_deg:.4f}° / {best.hold_cmd_jitter:.1f} cmd",
            "",
            "[4] 推荐 C 参数（可直接复制到控制文件）:",
            f"    .angle_kp      = {best.angle_kp:.1f}f,",
            f"    .angle_ki      = {best.angle_ki:.1f}f,",
            f"    .angle_max_out = {best.angle_max_rpm:.1f}f,",
            f"    .speed_kp      = {best.speed_kp:.1f}f,",
        ]
        if sysid is not None:
            lines.append(f"    /* 实测速度前馈系数: {sysid.k_ff_rpm_per_deg_s:.2f}f rpm/(deg/s), 重力偏置参考: {sysid.u_gravity:+.0f} cmd */")

        report_text = "\n".join(lines) + "\n"
        report_path.write_text(report_text, encoding="utf-8")
        print("\n" + report_text)
        print(f"已保存报告: {report_path}")
        print(f"已保存试验: {trials_csv}")

    except KeyboardInterrupt as e:
        print(f"\n[中断] {e}")
    finally:
        if backend is not None:
            try:
                MotionRunner(backend, preset).disable()
            except Exception:
                pass
            backend.close()
        if openocd_proc is not None:
            openocd_proc.terminate()
        if openocd_log is not None:
            try:
                openocd_log.close()
            except OSError:
                pass


if __name__ == "__main__":
    main()