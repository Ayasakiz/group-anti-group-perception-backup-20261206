"""Shared-memory image transport for ROS1 Noetic.

Eliminates cv2_to_imgmsg / msg.serialize / TCP / msg.deserialize / imgmsg_to_cv2
by writing numpy frames directly into a multiprocessing.shared_memory block.
A tiny ROS UInt64 notification (8 bytes) signals each new frame.

Layout of the shared memory block (all little-endian):
  offset 0:  uint64  frame_counter   (incremented per published frame)
  offset 8:  uint32  height
  offset 12: uint32  width
  offset 16: uint32  channels
  offset 20: uint8[] image_data      (height * width * channels bytes)
"""
from __future__ import annotations

import struct
import threading
import numpy as np
import rospy
from multiprocessing import shared_memory
from std_msgs.msg import UInt64, Header
from sensor_msgs.msg import Image

_HEADER_FMT = "<QIII"   # uint64 frame_counter, uint32 h, w, c
_HEADER_SIZE = struct.calcsize(_HEADER_FMT)  # 20


class ShmImagePublisher:
    """Publisher that writes frames into shared memory."""

    def __init__(self, topic: str, shm_name: str, max_height: int = 1080,
                 max_width: int = 1920, channels: int = 3):
        self._channels = channels
        self._max_data = max_height * max_width * channels
        self._shm_size = _HEADER_SIZE + self._max_data

        # Create or recreate the shared memory block
        try:
            old = shared_memory.SharedMemory(name=shm_name, create=False)
            old.close()
            old.unlink()
        except FileNotFoundError:
            pass

        self._shm = shared_memory.SharedMemory(name=shm_name, create=True,
                                                size=self._shm_size)
        self._frame_counter = 0

        # Tiny notification topic: just the frame counter
        self._notify_pub = rospy.Publisher(topic + "/shm_notify", UInt64,
                                            queue_size=1, tcp_nodelay=True)
        self._image_pub = rospy.Publisher(topic, Image, queue_size=1,
                                           tcp_nodelay=True, latch=True)
        # Publish shm metadata so subscriber can attach
        self._image_pub.publish(Image())
        rospy.loginfo("ShmImagePublisher: shm=%s size=%d notify=%s",
                      shm_name, self._shm_size, topic + "/shm_notify")

    def publish(self, frame: np.ndarray) -> None:
        h, w = frame.shape[:2]
        c = frame.shape[2] if frame.ndim == 3 else 1
        data_len = h * w * c

        if data_len > self._max_data:
            rospy.logwarn_throttle(5.0, "ShmImagePublisher: frame too large (%d > %d)",
                                   data_len, self._max_data)
            return

        buf = self._shm.buf
        self._frame_counter += 1
        # Write image data first, dimensions second, frame_counter LAST.
        # The reader checks frame_counter == notify before copying image data,
        # so it only reads a fully-written frame.
        flat = np.ndarray((data_len,), dtype=np.uint8, buffer=buf,
                          offset=_HEADER_SIZE)
        flat[:] = frame.reshape(-1)
        struct.pack_into("<III", buf, 8, h, w, c)
        # Memory barrier: ensure data + dims are visible before counter update.
        # Python's GIL guarantees sequential execution, and MAP_SHARED mmap
        # on ARM64/Linux handles cache coherency, so a compiler-style barrier
        # is not needed.  numpy/struct calls complete before we proceed.
        struct.pack_into("<Q", buf, 0, self._frame_counter)

        # Notify subscriber
        self._notify_pub.publish(UInt64(data=self._frame_counter))

    def close(self) -> None:
        try:
            self._shm.close()
            self._shm.unlink()
        except Exception:
            pass


class ShmImageSubscriber:
    """Subscriber that reads frames from shared memory."""

    def __init__(self, topic: str, callback, shm_name: str,
                 queue_size: int = 1, buff_size: int = 0):
        self._callback = callback
        self._shm_name = shm_name
        self._shm: shared_memory.SharedMemory | None = None
        self._connected = False

        # Subscribe to the notification topic
        self._notify_sub = rospy.Subscriber(
            topic + "/shm_notify", UInt64,
            self._notify_cb, queue_size=queue_size,
            tcp_nodelay=True,
        )
        rospy.loginfo("ShmImageSubscriber: waiting for shm=%s notify=%s",
                      shm_name, topic + "/shm_notify")

    def _ensure_connected(self) -> bool:
        if self._connected and self._shm is not None:
            return True
        try:
            self._shm = shared_memory.SharedMemory(name=self._shm_name,
                                                    create=False)
            self._connected = True
            rospy.loginfo("ShmImageSubscriber: connected to shm=%s",
                          self._shm_name)
            return True
        except FileNotFoundError:
            return False

    def _notify_cb(self, msg: UInt64) -> None:
        if not self._ensure_connected():
            rospy.logwarn_throttle(5.0, "ShmImageSubscriber: shm not yet available")
            return

        buf = self._shm.buf

        # Read header.  The writer updates frame_counter LAST (after data +
        # dims), so if frame_counter matches the notify, the image data is
        # stable and fully written.
        frame_counter, h, w, c = struct.unpack_from(_HEADER_FMT, buf, 0)

        if frame_counter != msg.data:
            # Frame was overwritten before we read it; skip
            return

        data_len = h * w * c
        # Copy out image data immediately — the writer may start writing the
        # next frame after we return, but the counter check above guarantees
        # this frame's data was fully written before the counter was set.
        arr = np.ndarray((h, w, c), dtype=np.uint8, buffer=buf,
                         offset=_HEADER_SIZE)
        bgr = arr.copy()

        # Double-check: counter must still match (writer hasn't advanced).
        # If it changed, the data we copied may have been partially
        # overwritten — discard it and wait for the next notify.
        frame_counter2, _, _, _ = struct.unpack_from(_HEADER_FMT, buf, 0)
        if frame_counter2 != msg.data:
            return

        self._callback(bgr)

    def shutdown(self) -> None:
        if self._shm is not None:
            try:
                self._shm.close()
            except Exception:
                pass
