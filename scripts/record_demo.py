#!/usr/bin/env python3
"""Record a camera topic from the running simulation straight to an MP4.

    python3 scripts/record_demo.py --topic /usv/chase_camera/image_raw \
        --out docs/media/demo.mp4 --seconds 90

Frames are encoded as they arrive rather than dumped as PNGs first: ninety
seconds of 720p is 2700 files and well over a gigabyte on disk, and the
encoder keeps up with 30 fps of 720p comfortably.

Timing comes from the image header stamps, not from the wall clock, so a run
at a real-time factor of 0.6 still yields a video that plays at true speed.

The only third-party dependency is imageio-ffmpeg, which ships its own
ffmpeg binary, so this needs no system package and no root:

    python3 -m pip install --user imageio imageio-ffmpeg
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def _to_rgb(msg):
    """sensor_msgs/Image -> HxWx3 uint8 RGB, without pulling in cv_bridge."""
    frame = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        frame = frame.reshape(msg.height, msg.width, 3)
        return frame[:, :, ::-1] if msg.encoding == 'bgr8' else frame
    if msg.encoding in ('rgba8', 'bgra8'):
        frame = frame.reshape(msg.height, msg.width, 4)[:, :, :3]
        return frame[:, :, ::-1] if msg.encoding == 'bgra8' else frame
    if msg.encoding == 'mono8':
        return np.repeat(frame.reshape(msg.height, msg.width, 1), 3, axis=2)
    raise ValueError(f'unsupported encoding {msg.encoding!r}')


class Recorder(Node):
    def __init__(self, args):
        super().__init__('demo_recorder')
        self.args = args
        self.writer = None
        self.frames = 0
        self.first_stamp = None
        self.last_report = -1.0
        self.stills = 0

        # Sensor data is published best-effort; a reliable subscription would
        # simply never match the camera publisher.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, args.topic, self.on_image, qos)
        self.get_logger().info(f'waiting for {args.topic}')

    @property
    def elapsed(self):
        return 0.0 if self.first_stamp is None else self.stamp - self.first_stamp

    def on_image(self, msg):
        if self.args.wall_clock:
            # For a side-by-side with a screen capture, both panels have to
            # advance on the same clock. A screen grab can only be paced by
            # the wall clock, so this one is too - otherwise, at any
            # real-time factor below 1, the two drift apart as they play.
            self.stamp = time.monotonic()
        else:
            self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp = self.stamp
            self.get_logger().info(
                f'recording {msg.width}x{msg.height} -> {self.args.out}')

        frame = _to_rgb(msg)
        if self.writer is None:
            import imageio
            # Constant-quality rather than imageio's `quality`, which targets a
            # bitrate: moving water is the worst case for a rate target and
            # ninety seconds of it came to 150 MB, too much to put in a repo.
            self.writer = imageio.get_writer(
                self.args.out, fps=self.args.fps, codec='libx264',
                macro_block_size=8,
                ffmpeg_params=['-pix_fmt', 'yuv420p', '-preset', 'medium',
                               '-crf', str(self.args.crf)])
        self.writer.append_data(frame)
        self.frames += 1

        if self.args.stills and self.elapsed >= self.stills * self.args.stills:
            import imageio
            path = os.path.join(os.path.dirname(self.args.out) or '.',
                                f'still_{self.stills:02d}.png')
            imageio.imwrite(path, frame)
            self.stills += 1

        if self.elapsed - self.last_report >= 10.0:
            self.last_report = self.elapsed
            clock = 'wall' if self.args.wall_clock else 'sim'
            self.get_logger().info(
                f'{self.elapsed:5.1f}s {clock}, {self.frames} frames')

        if self.elapsed >= self.args.seconds:
            raise SystemExit(0)

    def close(self):
        if self.writer is None:
            return
        self.writer.close()
        clock = 'wall clock' if self.args.wall_clock else 'simulation'
        self.get_logger().info(
            f'wrote {self.frames} frames covering {self.elapsed:.1f}s '
            f'of {clock} to {self.args.out}')
        self.retime()

    def retime(self):
        """Play back at the rate the frames were actually produced.

        The camera asks for --fps but the renderer does not always keep up,
        so the file is written with more frames per second of simulation than
        it really holds and the clip plays fast. Rescaling the timestamps of
        the finished file fixes that without re-encoding a single frame.
        """
        if self.frames < 2 or self.elapsed <= 0.0:
            return
        measured = (self.frames - 1) / self.elapsed
        drift = abs(measured - self.args.fps) / self.args.fps
        self.get_logger().info(
            f'delivered {measured:.2f} fps against {self.args.fps} asked')
        if drift < 0.03:
            return

        import shutil
        import subprocess
        import imageio_ffmpeg

        tmp = self.args.out + '.retimed.mp4'
        cmd = [imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error',
               '-itsscale', f'{self.args.fps / measured:.6f}',
               '-i', self.args.out, '-c', 'copy', tmp]
        try:
            subprocess.run(cmd, check=True, capture_output=True)
            shutil.move(tmp, self.args.out)
            self.get_logger().info(
                f'retimed to {measured:.2f} fps so it plays at true speed')
        except (subprocess.CalledProcessError, OSError) as exc:
            self.get_logger().warning(
                f'could not retime ({exc}); the clip plays '
                f'{self.args.fps / measured:.2f}x fast')
            if os.path.exists(tmp):
                os.remove(tmp)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--topic', default='/usv/chase_camera/image_raw')
    p.add_argument('--out', default='docs/media/demo.mp4')
    p.add_argument('--seconds', type=float, default=90.0,
                   help='simulation seconds to record')
    p.add_argument('--fps', type=int, default=25,
                   help='playback rate; match the camera update_rate')
    p.add_argument('--crf', type=int, default=24,
                   help='x264 quality, lower is better (18 visually lossless)')
    p.add_argument('--stills', type=float, default=0.0,
                   help='also save a PNG every N simulation seconds')
    p.add_argument('--wall-clock', action='store_true',
                   help='time frames by the wall clock instead of the image '
                        'stamps, so the clip lines up with a screen capture '
                        'taken at the same moment; --seconds then counts '
                        'wall-clock seconds')
    args = p.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    rclpy.init()
    node = Recorder(args)
    code = 0
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:                       # noqa: BLE001
        node.get_logger().error(f'{exc}')
        code = 1
    finally:
        node.close()
        if node.frames == 0:
            node.get_logger().error('no frames: is demo_camera:=true set?')
            code = 1
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
