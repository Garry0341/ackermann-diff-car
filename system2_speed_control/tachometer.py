"""转速计信号处理模块（适配霍尔/光电编码器/测速脉冲）。

工程痛点与解法：
1. 低速时固定周期数脉冲（M法）会产生明显的台阶量化噪声，导致 PID 微分项震荡；
2. 强电磁干扰下（电机 PWM 换相）可能出现偶发毛刺脉冲；
3. 本模块同时支持：
   - 脉冲增量 + 时间戳模式（自动结合脉冲数与脉冲间隔估算，兼顾高低速精度）
   - 直接转速读数模式（如底层定时器/霍尔芯片已算出 RPM 或 rad/s）
   并对输出执行「异常毛刺限幅 + 一阶低通滤波」。
"""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass
class TachometerSample:
    """单轮单次测速输入样本（二选一传入即可）。"""
    omega_rad_s: Optional[float] = None      # 直接提供的角速度读数 (rad/s)
    delta_ticks: Optional[int] = None        # 本周期内增量脉冲数（带方向符号）
    last_pulse_dt_s: Optional[float] = None  # 若硬件支持 T 法测周期，可提供最近两脉冲间隔 (s)


class WheelTachometer:
    """单轮转速计状态估算器（含防毛刺与低通滤波）。"""

    def __init__(
        self,
        ticks_per_rev: float = 600.0,
        cutoff_hz: float = 18.0,
        max_slew_rad_s2: float = 250.0,
    ) -> None:
        self.ticks_per_rev = max(1.0, float(ticks_per_rev))
        self.cutoff_hz = max(0.5, float(cutoff_hz))
        self.max_slew_rad_s2 = max(10.0, float(max_slew_rad_s2))

        self.filtered_omega: float = 0.0
        self.raw_omega: float = 0.0
        self.prev_filtered_omega: float = 0.0
        self._time_since_last_tick_s: float = 0.0
        self._last_direction: float = 0.0
        self._initialized: bool = False

    def reset(self, initial_omega: float = 0.0) -> None:
        self.filtered_omega = initial_omega
        self.raw_omega = initial_omega
        self.prev_filtered_omega = initial_omega
        self._time_since_last_tick_s = 0.0
        self._last_direction = 0.0
        self._initialized = False

    def update(self, sample: TachometerSample, dt: float) -> float:
        """更新测速估算，返回滤波后的角速度 (rad/s)。"""
        if dt <= 0.0:
            return self.filtered_omega

        rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev

        if sample.omega_rad_s is not None:
            raw = float(sample.omega_rad_s)
        elif sample.delta_ticks is not None:
            ticks = int(sample.delta_ticks)
            if ticks != 0:
                direction = 1.0 if ticks > 0 else -1.0
                self._last_direction = direction
                # 若只有1~2个脉冲且硬件提供了周期 T，优先用 T 法降低低速量化阶梯
                if abs(ticks) <= 2 and sample.last_pulse_dt_s and sample.last_pulse_dt_s > 1e-6:
                    raw = direction * (rad_per_tick / sample.last_pulse_dt_s)
                else:
                    # 否则结合从上次脉冲以来的累计时间做 M/T 混合估算
                    effective_dt = dt + self._time_since_last_tick_s
                    raw = (ticks * rad_per_tick) / max(dt, effective_dt)
                self._time_since_last_tick_s = 0.0
            else:
                # 本周期未收到脉冲：随无脉冲时间延长按 1/t 包络自然衰减，避免低速卡死在非零值
                self._time_since_last_tick_s += dt
                max_possible_omega = rad_per_tick / max(self._time_since_last_tick_s, dt)
                if self._time_since_last_tick_s > 0.25:
                    raw = 0.0
                else:
                    # 不能大于“尚未到达下一个脉冲”所对应的物理上限速度
                    if abs(self.filtered_omega) > max_possible_omega:
                        raw = math.copysign(max_possible_omega, self.filtered_omega)
                    else:
                        raw = self.filtered_omega * 0.85
        else:
            raise ValueError("TachometerSample 必须提供 omega_rad_s 或 delta_ticks 之一")

        self.raw_omega = raw

        if not self._initialized:
            self.filtered_omega = raw
            self.prev_filtered_omega = raw
            self._initialized = True
            return self.filtered_omega

        # 1. 异常尖峰限幅（剔除单周期电磁干扰毛刺）
        max_delta = self.max_slew_rad_s2 * dt
        clamped_raw = max(
            self.filtered_omega - max_delta,
            min(self.filtered_omega + max_delta, raw),
        )

        # 2. 一阶低通滤波（RC离散形式）
        tau = 1.0 / (2.0 * math.pi * self.cutoff_hz)
        alpha = dt / (tau + dt)
        self.prev_filtered_omega = self.filtered_omega
        self.filtered_omega = self.filtered_omega + alpha * (clamped_raw - self.filtered_omega)
        return self.filtered_omega


class Hall3PhaseDecoder:
    """平衡车轮毂电机三相霍尔（Ha, Hb, Hc）6步状态机解码器（强烈推荐用于 ZS-X11F 无感方案）。

    优势（相比驱动板 SC 引脚）：
    1. 零速到高速全速域精准有效，不受无感驱动器低速反电动势盲区影响；
    2. 天然自带 100% 准确的正反转判向（无需靠 DIR 引脚猜方向，溜坡倒退也能瞬间识别）；
    3. 15 极对轮毂电机每机械圈产生 90 个有效跳变（每步 4°），配合 T 法脉冲周期计时，低速极稳；
    4. 可即时检测霍尔线松脱/供电故障（全 0 状态 `000` 或全 1 状态 `111` 均为物理非法码）。
    """

    # 标准 120° 电角度三相霍尔正转 6 步循环序（bit2=Ha, bit1=Hb, bit0=Hc）
    _VALID_SEQUENCE = (1, 3, 2, 6, 4, 5)
    _STATE_TO_INDEX = {state: idx for idx, state in enumerate(_VALID_SEQUENCE)}

    def __init__(self, pole_pairs: int = 15, invert_direction: bool = False) -> None:
        self.pole_pairs = max(1, int(pole_pairs))
        self.steps_per_rev = 6 * self.pole_pairs
        self.dir_sign = -1 if invert_direction else 1

        self._last_state_idx: Optional[int] = None
        self._last_edge_time_s: Optional[float] = None
        self._pending_steps: int = 0
        self._last_step_dt_s: Optional[float] = None
        self.invalid_state_count: int = 0
        self.hall_fault: bool = False

    def reset(self) -> None:
        self._last_state_idx = None
        self._last_edge_time_s = None
        self._pending_steps = 0
        self._last_step_dt_s = None
        self.invalid_state_count = 0
        self.hall_fault = False

    def on_hall_edge(self, ha: int, hb: int, hc: int, now_s: float) -> int:
        """在任意一路霍尔引脚发生电平变化中断（EXTI）时调用，返回本次步进（+1 / -1 / 0）。"""
        code = ((1 if ha else 0) << 2) | ((1 if hb else 0) << 1) | (1 if hc else 0)
        if code not in self._STATE_TO_INDEX:
            # 000 或 111：通常是霍尔插头松脱、未加 4.7k 上拉电阻或 5V 供电异常
            self.invalid_state_count += 1
            if self.invalid_state_count >= 3:
                self.hall_fault = True
            return 0

        self.invalid_state_count = 0
        idx = self._STATE_TO_INDEX[code]
        if self._last_state_idx is None:
            self._last_state_idx = idx
            self._last_edge_time_s = now_s
            return 0

        diff = (idx - self._last_state_idx) % 6
        if diff == 0:
            return 0

        if diff in (1, 2):
            step = diff * self.dir_sign
        elif diff in (4, 5):
            step = (diff - 6) * self.dir_sign
        else:
            # 跳了 3 步（180°）：方向模糊，判定为电磁干扰毛刺丢弃
            return 0

        if self._last_edge_time_s is not None and now_s > self._last_edge_time_s:
            # 若一次跨越 2 步，按平均每步时间折算
            self._last_step_dt_s = (now_s - self._last_edge_time_s) / abs(step)
        self._last_state_idx = idx
        self._last_edge_time_s = now_s
        self._pending_steps += step
        return step

    def consume_sample(self) -> TachometerSample:
        """每个控制周期（如 10ms）取出本周期累计步数与最新 T 法步间周期，喂给 WheelTachometer。"""
        ticks = self._pending_steps
        dt_step = self._last_step_dt_s
        self._pending_steps = 0
        return TachometerSample(delta_ticks=ticks, last_pulse_dt_s=dt_step)


class ScPulseDecoder:
    """ZS-X11F 驱动板 SC 无方向转速脉冲解码器（不接霍尔线时的备选方案）。

    硬件局限与算法兜底说明：
    1. SC 引脚仅输出无方向方波频率 -> 本解码器结合当前驱动器 DIR 方向状态赋予正负号；
    2. 无感 BLDC 在极低速（反电动势过弱）可能短暂丢脉冲或出现抖动 ->
       当处于已知换向刹车期或低于盲区门限时，平滑衰减速度避免 PID 剧烈震荡。
    """

    def __init__(self, pulses_per_rev: float = 15.0, blind_zone_rad_s: float = 2.0) -> None:
        self.pulses_per_rev = max(1.0, float(pulses_per_rev))
        self.blind_zone_rad_s = max(0.0, float(blind_zone_rad_s))
        self._last_known_dir: int = 1

    def build_sample(
        self,
        unsigned_pulses: int,
        last_pulse_dt_s: Optional[float],
        driver_dir_sign: int,
        is_braking: bool = False,
    ) -> TachometerSample:
        """将 SC 计数与驱动器当前方向合成为带符号的 TachometerSample。"""
        if driver_dir_sign != 0:
            self._last_known_dir = 1 if driver_dir_sign > 0 else -1

        pulses = abs(int(unsigned_pulses))
        if is_braking and pulses == 0:
            return TachometerSample(delta_ticks=0, last_pulse_dt_s=None)

        signed_ticks = pulses * self._last_known_dir
        return TachometerSample(delta_ticks=signed_ticks, last_pulse_dt_s=last_pulse_dt_s)


class Hall2WireQuadDecoder:
    """2线霍尔（仅接 Ha + Hb）伪正交解码器（ESP32-S3 硬件 PCNT 甜点方案）。

    核心原理：
    - 三相 120° 霍尔的任意两路（Ha 与 Hb）之间天然存在 120° 相位差，
      在任意跳变边沿上构成标准的 4 态格雷码循环：00 -> 10 -> 11 -> 01 -> 00（反转则逆序）；
    - 与传统 A/B 相正交编码器（90° 相位差）在数字逻辑上 100% 同构！
    - 在 ESP32-S3 上直接接入硬件 PCNT（Pulse Counter）外设，硬件自动完成正反转加减计数，
      主循环几乎 0% CPU 占用；对 15 极对平衡车电机天然提供 4 * 15 = 60 步/圈分辨率；
    - 只要 MCU 侧供 5V 给霍尔芯片，即使主电池断电/电机停机溜坡，也能 100% 精准识别真实方向！
    """

    # 2线伪正交 4 态标准循环（bit1=Ha, bit0=Hb）：00(0) -> 10(2) -> 11(3) -> 01(1) -> 00(0)
    _QUAD_TRANSITION = {
        (0, 2): +1, (2, 3): +1, (3, 1): +1, (1, 0): +1,
        (0, 1): -1, (1, 3): -1, (3, 2): -1, (2, 0): -1,
    }

    def __init__(self, pole_pairs: int = 15, invert_direction: bool = False) -> None:
        self.pole_pairs = max(1, int(pole_pairs))
        self.steps_per_rev = 4 * self.pole_pairs   # 15极对 = 60 步/圈（每步 6°）
        self.dir_sign = -1 if invert_direction else 1

        self._last_ab: Optional[int] = None
        self._last_edge_time_s: Optional[float] = None
        self._pending_steps: int = 0
        self._last_step_dt_s: Optional[float] = None
        self.glitch_count: int = 0

    def reset(self) -> None:
        self._last_ab = None
        self._last_edge_time_s = None
        self._pending_steps = 0
        self._last_step_dt_s = None
        self.glitch_count = 0

    def on_ab_edge(self, ha: int, hb: int, now_s: float) -> int:
        """软件中断仿真入口（每当 Ha 或 Hb 任一脚跳变时调用）；实车在 ESP32-S3 直接用硬件 PCNT 替代。"""
        ab = ((1 if ha else 0) << 1) | (1 if hb else 0)
        if self._last_ab is None:
            self._last_ab = ab
            self._last_edge_time_s = now_s
            return 0
        if ab == self._last_ab:
            return 0

        step = self._QUAD_TRANSITION.get((self._last_ab, ab), 0)
        if step == 0:
            # 00<->11 或 01<->10 同时翻转属于非法跳变毛刺，计数并丢弃
            self.glitch_count += 1
            self._last_ab = ab
            return 0

        step *= self.dir_sign
        if self._last_edge_time_s is not None and now_s > self._last_edge_time_s:
            self._last_step_dt_s = now_s - self._last_edge_time_s
        self._last_ab = ab
        self._last_edge_time_s = now_s
        self._pending_steps += step
        return step

    @staticmethod
    def from_esp32_pcnt_delta(delta_pcnt_counts: int, invert_direction: bool = False) -> TachometerSample:
        """ESP32-S3 实车专用极简入口：每 10ms 读一次并清零 PCNT 硬件计数器即可！"""
        ticks = -int(delta_pcnt_counts) if invert_direction else int(delta_pcnt_counts)
        return TachometerSample(delta_ticks=ticks, last_pulse_dt_s=None)

    def consume_sample(self) -> TachometerSample:
        """取出本周期累计步数与最新步间时间，直接喂给 WheelTachometer。"""
        ticks = self._pending_steps
        dt_step = self._last_step_dt_s
        self._pending_steps = 0
        return TachometerSample(delta_ticks=ticks, last_pulse_dt_s=dt_step)
