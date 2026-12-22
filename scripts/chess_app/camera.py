# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The camera check's live picture: the wrist camera opened by the app, its
frames sent to the page. It is let go the moment a run starts (the mover
opens the camera itself: one user at a time), and after a while with no
one watching.
"""

import json
import subprocess
import threading
import time

IDLE_S = 8.0          # closed when no page has asked for a frame this long


def mac_camera_names():
    """The cameras macOS lists (names only, for a hint: OpenCV's numbers need not follow this order)."""
    try:
        out = subprocess.run(['system_profiler', 'SPCameraDataType', '-json'], capture_output=True,
                             text=True, timeout=10).stdout
        return [c.get('_name') for c in json.loads(out).get('SPCameraDataType', []) if c.get('_name')]
    except (OSError, ValueError, subprocess.SubprocessError):
        return []


def real_opener(number):
    """The camera as chess_mover opens it: at the lens model's size, autofocus off."""
    import camera_host  # noqa: PLC0415
    import wrist_camera as wc  # noqa: PLC0415
    model, _, _ = wc.load_lens(warn=lambda *_: None)
    return camera_host.open_camera(camera_host.camera_source(number), model.width, model.height,
                                   autofocus=False)


class Preview:
    """One camera open at a time, its latest frame as JPEG."""

    def __init__(self, opener):
        self.opener = opener
        self.lock = threading.Lock()
        self.capture = None
        self.number = None
        self.jpeg = None
        self.size = None
        self.error = None
        self.watched = 0.0
        self.frames = 0
        self.thread = None
        self.blocked = None       # why the camera may not be opened now (a run holds it)

    def open(self, number):
        """Open `number` (closing another first). Returns (ok, size or the error, as said)."""
        import cv2  # noqa: PLC0415
        self.close()
        with self.lock:
            if self.blocked:
                return False, self.blocked
            try:
                capture = self.opener(str(number))
                ok, frame = capture.read()
                if not ok:
                    capture.release()
                    raise RuntimeError(f'camera {number} opened but gave no picture')
            except Exception as exc:  # noqa: BLE001
                self.error = str(exc)
                return False, self.error
            self.capture, self.number, self.error = capture, str(number), None
            self.size = f'{frame.shape[1]} x {frame.shape[0]}'
            self.jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            self.watched = time.monotonic()
            self.thread = threading.Thread(target=self._run, name='camera-preview', daemon=True)
            self.thread.start()
            return True, self.size

    def _run(self):
        import cv2  # noqa: PLC0415
        while True:
            with self.lock:
                capture = self.capture
                if capture is None:
                    return
                if time.monotonic() - self.watched > IDLE_S:
                    capture.release()
                    self.capture = None
                    return
                ok, frame = capture.read()
                if ok:
                    self.jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
                    self.frames += 1
                else:
                    self.error = f'camera {self.number} stopped giving pictures'
            time.sleep(0.05)

    def frame(self):
        """The latest frame (JPEG bytes), or None when closed."""
        self.watched = time.monotonic()
        return self.jpeg if self.capture is not None else None

    def close(self):
        with self.lock:
            if self.capture is not None:
                self.capture.release()
            self.capture = None
            self.jpeg = None

    @property
    def open_now(self):
        return self.capture is not None

    def state(self):
        return {'open': self.open_now, 'number': self.number, 'size': self.size, 'error': self.error,
                'blocked': self.blocked}


class FakeOpener:
    """
    The demo's and the tests' cameras: 0 the wrist camera over the pretend world's board
    (drawn through the real lens model from above it), 1 a camera of the wrong size
    (the FaceTime one), any other number none.
    """

    def __init__(self, board):
        self.board = board

    def __call__(self, number):
        number = str(number)
        if number == '1':
            raise RuntimeError('camera 1 gives 1280 x 720, not 640 x 480. The calibration and the profile '
                               'are for 640 x 480; a different mode needs both changed.')
        if number != '0':
            raise RuntimeError(f'camera {number} did not open. On macOS, the terminal running this needs '
                               'camera permission (System Settings, Privacy & Security, Camera).')
        return FakeWristCamera(self.board)


class FakeWristCamera:
    def __init__(self, board):
        import numpy as np  # noqa: PLC0415
        import test_chess as tc  # noqa: PLC0415
        import wrist_camera as wc  # noqa: PLC0415
        self.tc, self.board, self.n = tc, board, 0
        self.model, self.k, self.d = wc.load_lens(warn=lambda *_: None)
        self.eye = board.centre + board.up * 0.33 - board.rank_axis * 0.04
        self.np = np

    def read(self):
        import cv2  # noqa: PLC0415
        self.n += 1
        wobble = 0.002 * self.np.array([self.np.sin(self.n / 9), self.np.cos(self.n / 13), 0.0])
        camera = self.tc.look_at(self.eye + wobble, self.board.centre, up=tuple(-self.board.rank_axis))
        image = self.tc.draw_board(camera, self.tc.board_frame(self.board), self.board, k=self.k, d=self.d,
                                   size=(self.model.width, self.model.height))
        cv2.putText(image, 'fake wrist camera', (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return True, image

    def release(self):
        pass
