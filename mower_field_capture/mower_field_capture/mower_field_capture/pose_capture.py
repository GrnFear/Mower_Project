"""ROS-independent freshness checks and distance-based position sampling."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PositionFix:
    xyz: tuple[float, float, float]
    frame_id: str
    stamp_s: float
    received_at: float
    sequence: int

    def metadata(self, topic):
        return {'position_topic': topic, 'frame_id': self.frame_id,
                'position_stamp_s': self.stamp_s}


class PoseCapture:
    def __init__(self):
        self.fix = None
        self.sequence = 0
        self._last_stamp_s = None

    def update(self, xyz, frame_id, stamp_s, received_at):
        # Do not fall back to an earlier fix if the newest input is invalid.
        self.fix = None
        xyz = tuple(float(v) for v in xyz)
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            raise ValueError('定位 xyz 必须为三个有限数值。')
        if not frame_id or not math.isfinite(stamp_s) or not math.isfinite(received_at):
            raise ValueError('定位坐标系或时间戳无效。')
        if self._last_stamp_s is not None and stamp_s < self._last_stamp_s:
            # Let the next sample from a reset simulation clock be accepted.
            self._last_stamp_s = float(stamp_s)
            raise ValueError('定位时间戳倒退；检查仿真时钟或定位数据顺序。')
        self.sequence += 1
        self.fix = PositionFix(xyz, frame_id, float(stamp_s), float(received_at), self.sequence)
        self._last_stamp_s = float(stamp_s)

    def current(self, *, frame_id, now, clock_s, max_age_s):
        if not all(math.isfinite(v) for v in (now, clock_s, max_age_s)) or max_age_s <= 0:
            raise ValueError('定位时间和 maximum_pose_age_s 配置无效。')
        if self.fix is None:
            raise ValueError('尚无有效定位；检查 capture_pose_topic 和定位适配器。')
        fix = self.fix
        if fix.frame_id != frame_id:
            raise ValueError(f'定位坐标系 {fix.frame_id!r} 与地块 {frame_id!r} 不一致。')
        if now - fix.received_at > max_age_s or clock_s - fix.stamp_s > max_age_s:
            raise ValueError('定位数据已超时；请等待新的有效位置。')
        if now < fix.received_at or fix.stamp_s - clock_s > 0.1:
            raise ValueError('定位时间在未来；检查 use_sim_time、/clock 和时间同步。')
        return fix


class AutoTrack:
    """Reference track only; never add these samples to a four-corner boundary."""
    def __init__(self, minimum_distance_m=0.25, minimum_interval_s=0.5, maximum_points=10000):
        if (not math.isfinite(minimum_distance_m) or minimum_distance_m <= 0 or
                not math.isfinite(minimum_interval_s) or minimum_interval_s <= 0 or
                maximum_points < 1):
            raise ValueError('自动采样距离、间隔和点数上限必须为正数。')
        self.minimum_distance_m = minimum_distance_m
        self.minimum_interval_s = minimum_interval_s
        self.maximum_points = maximum_points
        self.samples = []
        self._last = None

    def clear(self):
        self.samples.clear()
        self._last = None

    def visualization_samples(self, maximum=2000):
        if maximum < 1:
            raise ValueError('轨迹可视化点数上限必须至少为 1。')
        if len(self.samples) <= maximum:
            return self.samples
        if maximum == 1:
            return [self.samples[-1]]
        indices = [round(i * (len(self.samples) - 1) / (maximum - 1))
                   for i in range(maximum)]
        return [self.samples[i] for i in indices]

    def append(self, fix, topic):
        if self._last is not None:
            if fix.stamp_s < self._last.stamp_s:
                raise ValueError('定位时间回退；先停止并保存，再 track_clear 开始新轨迹。')
            if fix.sequence == self._last.sequence or fix.stamp_s == self._last.stamp_s:
                return False
            if fix.stamp_s - self._last.stamp_s < self.minimum_interval_s:
                return False
            if math.dist(fix.xyz[:2], self._last.xyz[:2]) < self.minimum_distance_m:
                return False
        if len(self.samples) >= self.maximum_points:
            raise ValueError('已达到自动轨迹点数上限；请保存后清空轨迹。')
        self.samples.append(dict(xyz=list(fix.xyz), capture_mode='auto', **fix.metadata(topic)))
        self._last = fix
        return True

    def append_manual(self, fix, topic):
        if self._last is not None:
            if fix.stamp_s < self._last.stamp_s:
                raise ValueError('定位时间回退；先停止并保存，再 track_clear 开始新轨迹。')
            if fix.xyz == self._last.xyz:
                return False
        if len(self.samples) >= self.maximum_points:
            raise ValueError('已达到轨迹点数上限；请保存后清空轨迹。')
        self.samples.append(dict(xyz=list(fix.xyz), capture_mode='manual', **fix.metadata(topic)))
        self._last = fix
        return True
