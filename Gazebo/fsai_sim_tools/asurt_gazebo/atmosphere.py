"""Optical extinction using the Gazebo camera's matching depth image."""
from threading import RLock
import time

import cv2
from gz.msgs10.image_pb2 import Image, R_FLOAT32
import numpy as np


class Atmosphere:
    def __init__(self, node):
        self.node = node
        self.lock = RLock()
        self.topic = None
        self.depth = None
        self.cache_key = None
        self.coefficients = None

    def close(self):
        with self.lock:
            if self.topic is not None:
                self.node.unsubscribe(self.topic)
                self.topic = None
            self.depth = None
            self.cache_key = self.coefficients = None

    def apply(self, pixels, topic, fog_visibility, dust):
        with self.lock:
            return self.shade(pixels, topic, fog_visibility, dust)

    def shade(self, pixels, topic, fog_visibility, dust):
        if fog_visibility <= 0 and dust <= 0:
            if self.topic:
                self.close()
            return pixels
        if topic != self.topic:
            self.close()
            self.topic = topic
            subscription = object()
            self.subscription = subscription

            def receive(message):
                if (self.subscription is subscription and self.topic == topic and message.pixel_format_type == R_FLOAT32
                        and message.width and message.height and message.step == message.width * 4
                        and len(message.data) == message.step * message.height):
                    self.depth = message, time.monotonic()

            if not self.node.subscribe(Image, topic, receive):
                self.topic = None
            return pixels
        snapshot = self.depth
        if not snapshot or time.monotonic() - snapshot[1] > .35:
            return pixels
        depth = snapshot[0]
        height, width = pixels.shape[:2]
        key = snapshot[1], width, height, fog_visibility, dust
        if self.cache_key != key:
            distances = np.frombuffer(depth.data, dtype=np.float32).reshape(depth.height, depth.width)
            # Meteorological visibility corresponds to 2% contrast transmission.
            fog = 3.912 / fog_visibility if fog_visibility > 0 else 0.
            dust_extinction = dust ** 2 * .069
            extinction = fog + dust_extinction
            light = (fog * np.array([183., 193., 202.]) +
                     dust_extinction * np.array([183., 153., 115.])) / extinction
            distances = np.clip(np.nan_to_num(distances, nan=300., posinf=300., neginf=0.), 0., 300.)
            alpha = 1. - np.exp(-extinction * np.maximum(0., distances - 1.5))
            # Render the veil at depth resolution. Nearest retains object boundaries
            # without letting distant atmosphere bleed across nearby car and cones.
            alpha = cv2.resize(alpha, (width, height), interpolation=cv2.INTER_NEAREST)
            keep = np.uint8(np.clip(np.rint((1. - alpha) * 255.), 0., 255.))
            veil = np.uint8(np.rint(alpha[:, :, None] * light.astype(np.float32)))
            self.coefficients = cv2.merge((keep, keep, keep)), veil
            self.cache_key = key
        keep, veil = self.coefficients
        return cv2.add(cv2.multiply(pixels, keep, scale=1. / 255.), veil)
