
"""Temporal gesture recognition using consecutive-frame comparison."""

import math
from collections import deque

from config import (
    PALM_WIDTH_MM,
    WAVE_WINDOW_SECONDS,
    WAVE_MIN_AMPLITUDE_MM,
    WAVE_MIN_PATH_MM,
    WAVE_MIN_FRAME_DELTA_MM,
    WAVE_MIN_REVERSALS,
    COME_HERE_EXTEND_THRESHOLD,
    COME_HERE_FOLD_THRESHOLD,
    COME_HERE_MIN_CYCLES,
    COME_HERE_MAX_CYCLE_GAP,
)


class MotionAnalyzer:

    def __init__(self):
        self.reset()

    def reset(self):
        # Lịch sử các vị trí cổ tay đã chuẩn hóa.
        self.wave_history = deque()

        # Frame trước để so sánh trực tiếp với frame hiện tại.
        self.previous_wrist = None

        # COME_HERE state
        self.phase = "WAIT_EXTEND"
        self.cycle_count = 0
        self.last_cycle_time = None

    @staticmethod
    def distance(a, b):
        """Khoảng cách Euclidean giữa hai landmark."""
        return math.hypot(
            float(a[0]) - float(b[0]),
            float(a[1]) - float(b[1]),
        )

    def get_wrist_position_mm(self, points):
        """
        Chuyển vị trí cổ tay sang đơn vị tương đối theo mm.

        Landmark 5 và 17 dùng làm tham chiếu chiều rộng lòng bàn tay.
        """

        wrist_x = float(points[0][0])

        palm_width_px = self.distance(
            points[5],
            points[17],
        )

        if palm_width_px < 1.0:
            return None

        # Tỷ lệ tọa độ cổ tay theo chiều rộng lòng bàn tay.
        normalized_x = wrist_x / palm_width_px

        # Quy đổi sang mm ước lượng.
        wrist_x_mm = normalized_x * PALM_WIDTH_MM

        return wrist_x_mm, palm_width_px

    def update(
        self,
        points,
        features,
        static_label,
        frame_width,
        timestamp,
    ):

        if points is None or features is None:
            self.reset()
            return None

        # -------------------------------------------------
        # 1. Ước lượng vị trí cổ tay ở frame hiện tại
        # -------------------------------------------------

        wrist = self.get_wrist_position_mm(points)

        if wrist is None:
            self.previous_wrist = None
            return None

        wrist_x_mm, palm_width_px = wrist

        # Chỉ xem xét WAVE khi bàn tay đang mở tương đối.
        # Cho phép sai số một ngón để tránh mất frame khi vẫy nhanh.
        hand_is_open = (
            features["extended_count"] >= 3
            and features["thumb_extended"]
        )

        # -------------------------------------------------
        # 2. So sánh hai frame liên tiếp
        # -------------------------------------------------

        if self.previous_wrist is not None:

            previous_time, previous_x_mm = self.previous_wrist

            dt = timestamp - previous_time

            if 0.0 < dt <= 0.25:

                delta_x_mm = wrist_x_mm - previous_x_mm

                # Bỏ qua rung nhỏ của landmark.
                if abs(delta_x_mm) >= WAVE_MIN_FRAME_DELTA_MM:

                    if hand_is_open:
                        self.wave_history.append(
                            (timestamp, wrist_x_mm)
                        )

        self.previous_wrist = (
            timestamp,
            wrist_x_mm,
        )

        # -------------------------------------------------
        # 3. Giới hạn lịch sử trong cửa sổ dưới 1 giây
        # -------------------------------------------------

        while (
            self.wave_history
            and timestamp - self.wave_history[0][0]
            > WAVE_WINDOW_SECONDS
        ):
            self.wave_history.popleft()

        # -------------------------------------------------
        # 4. Phát hiện WAVE
        # -------------------------------------------------

        if hand_is_open and self.detect_wave():
            self.reset_wave_history()
            return "WAVE"

        # -------------------------------------------------
        # 5. Phát hiện COME_HERE
        # -------------------------------------------------

        if self.detect_come_here(
            timestamp,
            features["extension_metric"],
        ):
            return "COME_HERE"

        return None

    def reset_wave_history(self):
        """Xóa lịch sử WAVE sau khi nhận diện thành công."""
        self.wave_history.clear()

    def detect_wave(self):
        """
        Phát hiện chuyển động trái-phải dựa trên vị trí cổ tay
        được tính từ các cặp frame liên tiếp.
        """

        if len(self.wave_history) < 3:
            return False

        positions = [
            position
            for _, position in self.wave_history
        ]

        # Biên độ chuyển động trong cửa sổ thời gian.
        amplitude = max(positions) - min(positions)

        if amplitude < WAVE_MIN_AMPLITUDE_MM:
            return False

        # Tính tổng quãng đường di chuyển.
        total_path = 0.0

        directions = []

        for a, b in zip(positions, positions[1:]):

            delta = b - a

            if abs(delta) < WAVE_MIN_FRAME_DELTA_MM:
                continue

            total_path += abs(delta)

            direction = 1 if delta > 0 else -1
            directions.append(direction)

        if total_path < WAVE_MIN_PATH_MM:
            return False

        # Đếm số lần đổi chiều.
        reversals = 0

        for a, b in zip(directions, directions[1:]):
            if a != b:
                reversals += 1

        return reversals >= WAVE_MIN_REVERSALS

    def detect_come_here(self, now, extension):
        """Nhận diện chu kỳ duỗi và co bốn ngón tay."""

        if self.phase == "WAIT_EXTEND":

            if extension >= COME_HERE_EXTEND_THRESHOLD:
                self.phase = "WAIT_FOLD"

        elif self.phase == "WAIT_FOLD":

            if extension <= COME_HERE_FOLD_THRESHOLD:
                self.phase = "WAIT_RE_EXTEND"

        elif self.phase == "WAIT_RE_EXTEND":

            if extension >= COME_HERE_EXTEND_THRESHOLD:

                if (
                    self.last_cycle_time is None
                    or now - self.last_cycle_time
                    <= COME_HERE_MAX_CYCLE_GAP
                ):
                    self.cycle_count += 1
                else:
                    self.cycle_count = 1

                self.last_cycle_time = now
                self.phase = "WAIT_FOLD"

                if self.cycle_count >= COME_HERE_MIN_CYCLES:

                    self.cycle_count = 0
                    self.phase = "WAIT_EXTEND"
                    self.last_cycle_time = None

                    return True

        if (
            self.last_cycle_time is not None
            and now - self.last_cycle_time
            > COME_HERE_MAX_CYCLE_GAP
        ):
            self.cycle_count = 0
            self.phase = "WAIT_EXTEND"
            self.last_cycle_time = None

        return False
