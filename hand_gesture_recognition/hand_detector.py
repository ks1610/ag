"""MediaPipe Hands detector. Landmark format: (pixel_x, pixel_y, norm_x, norm_y, z)."""
import cv2
import mediapipe as mp
from config import MAX_NUM_HANDS, MIN_DETECTION_CONFIDENCE, MIN_TRACKING_CONFIDENCE

class HandDetector:
    def __init__(self):
        self.mp_hands = mp.solutions.hands
        self.drawer = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(
            static_image_mode=False, max_num_hands=MAX_NUM_HANDS,
            model_complexity=1,
            min_detection_confidence=MIN_DETECTION_CONFIDENCE,
            min_tracking_confidence=MIN_TRACKING_CONFIDENCE)

    def detect(self, frame, draw=True):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.hands.process(rgb)
        points, handedness = None, None
        if result.multi_hand_landmarks:
            hand = result.multi_hand_landmarks[0]
            h, w = frame.shape[:2]
            points = [(int(p.x*w), int(p.y*h), float(p.x), float(p.y), float(p.z))
                      for p in hand.landmark]
            if result.multi_handedness:
                handedness = result.multi_handedness[0].classification[0].label
            if draw:
                self.drawer.draw_landmarks(frame, hand, self.mp_hands.HAND_CONNECTIONS)
        return points, handedness, frame

    def close(self):
        self.hands.close()
