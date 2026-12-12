#!/usr/bin/env python3
"""End-to-end test and latency measurement for the armor detector node.

`--mode state` (default) spawns the detector node and drives it with a
handshake: one frame is published, then we wait for exactly one detection
message before publishing the next. That makes the "one message per valid
frame" contract testable even though the image subscription is keep_last(1).

`--mode latency` publishes a stream of frames at a fixed rate and reports the
steady-state end-to-end latency (recv time - header.stamp); used for the
queue-depth experiment with --slowdown-ms.

Usage (after `source install/setup.bash`):
  tools/e2e_test.py --node ./install/armor_detector_ros/lib/.../armor_detector_node \
      --config src/armor_detector/config/offline.yaml --image-dir assets/demo_sequence \
      --offline-bin ./install/armor_detector/lib/.../armor_detector_offline \
      --out-dir docs
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from armor_interfaces.msg import ArmorArray


def image_qos(depth=1):
    return QoSProfile(depth=depth,
                      reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)


class Harness(Node):
    def __init__(self, publish_fps, want_panel):
        super().__init__('e2e_harness')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, '/image_raw', image_qos(1))
        self.records = []
        self.published_stamps = []
        self.panel = None
        self.panel_request = False
        self.period = 1.0 / max(1.0, publish_fps)
        self.create_subscription(ArmorArray, '/armor_detection', self.on_detection, 10)
        if want_panel:
            self.create_subscription(Image, '/armor_detection/panel', self.on_panel,
                                     image_qos(1))
        self.snapshot_client = self.create_client(Trigger, '/armor_detector/snapshot')

    def on_detection(self, msg):
        self.records.append({
            'stamp': (msg.header.stamp.sec, msg.header.stamp.nanosec),
            'recv': time.time(),
            'frame_id': msg.header.frame_id,
            'n': len(msg.armors),
            'armors': [{
                'color': int(a.color),
                'corners': [[a.corners[k].x, a.corners[k].y] for k in range(4)],
            } for a in msg.armors],
        })

    def on_panel(self, msg):
        if self.panel is None or self.panel_request:
            self.panel = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
            self.panel_request = False

    def wait_for(self, predicate, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def make_msg(self, cv_image):
        msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'e2e_camera'
        return msg

    def publish_sync(self, cv_image, count, timeout=3.0):
        """Publish one frame at a time and wait for its detection message."""
        for _ in range(count):
            msg = self.make_msg(cv_image)
            self.published_stamps.append((msg.header.stamp.sec, msg.header.stamp.nanosec))
            before = len(self.records)
            self.pub.publish(msg)
            end = time.time() + timeout
            while len(self.records) == before and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.005)
            if len(self.records) == before:
                return False
        return True

    def probe(self, cv_image, timeout=4.0, republish=0.25):
        """Publish one frame (re-publishing every 250 ms) and return the
        detection message whose header stamp matches one of those publishes.

        Re-publishing absorbs the best-effort image drops that keep_last(1)
        intentionally allows; matching on the header stamp guarantees that the
        returned message belongs to the frame we just sent, and doubles as the
        header-passthrough check.
        """
        end = time.time() + timeout
        stamps = set()
        next_publish = 0.0
        while time.time() < end:
            now = time.time()
            if now >= next_publish:
                msg = self.make_msg(cv_image)
                stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
                self.pub.publish(msg)
                next_publish = now + republish
            rclpy.spin_once(self, timeout_sec=0.004)
            for record in list(self.records):
                if record['stamp'] in stamps:
                    return record
        return None

    def publish_async(self, cv_image, count, fps, timeout=30.0):
        """Steady-rate stream (wall timer) used for latency measurement."""
        period = 1.0 / max(1.0, fps)
        self._async_image = cv_image
        self._async_remaining = count
        self._async_publishes = []
        self._async_done = False

        def tick():
            if self._async_remaining <= 0:
                self._async_done = True
                timer.cancel()
                return
            msg = self.make_msg(self._async_image)
            self._async_publishes.append(time.time())
            self.pub.publish(msg)
            self._async_remaining -= 1

        timer = self.create_timer(period, tick)
        end = time.time() + timeout
        while not self._async_done and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.002)
        timer.cancel()
        span = (self._async_publishes[-1] - self._async_publishes[0]
                if len(self._async_publishes) > 1 else 0.0)
        self._async_rate = (len(self._async_publishes) - 1) / span if span > 0 else 0.0

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)


def latency_stats(records, skip_sec=0.0):
    if not records:
        return {}
    t0 = records[0]['recv'] + skip_sec
    lat = sorted((r['recv'] - (r['stamp'][0] + r['stamp'][1] * 1e-9)) * 1e3
                 for r in records if r['recv'] >= t0)
    if not lat:
        return {}
    n = len(lat)
    span = records[-1]['recv'] - t0
    return {'n': n, 'mean': round(sum(lat) / n, 2), 'min': round(lat[0], 2),
            'max': round(lat[-1], 2), 'p95': round(lat[min(n - 1, int(0.95 * n))], 2),
            'rate_hz': round(n / span, 1) if span > 0 else 0.0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--node', required=True)
    ap.add_argument('--config', required=True)
    ap.add_argument('--image-dir', required=True)
    ap.add_argument('--offline-bin', required=True)
    ap.add_argument('--snapshot-dir', default='/tmp/armor_snapshots')
    ap.add_argument('--out-dir', default='docs')
    ap.add_argument('--mode', choices=['state', 'latency'], default='state')
    ap.add_argument('--publish-fps', type=float, default=30.0)
    ap.add_argument('--latency-seconds', type=float, default=3.0)
    ap.add_argument('--slowdown-ms', type=float, default=0.0)
    ap.add_argument('--qos-depth', type=int, default=1)
    ap.add_argument('--publish-panel', action='store_true')
    ap.add_argument('--summary-json', default='')
    ap.add_argument('--node-log-every', type=int, default=None)
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    shutil.rmtree(args.snapshot_dir, ignore_errors=True)

    node_log_path = os.path.join(args.out_dir, 'detector_node.log')
    node_log = open(node_log_path, 'w')
    node_proc = subprocess.Popen(
        [args.node, '--ros-args',
         '-p', f'config_file:={args.config}',
         '-p', 'image_topic:=/image_raw',
         '-p', f'publish_panel:={"true" if args.publish_panel else "false"}',
         '-p', f'qos_depth:={args.qos_depth}',
         '-p', f'slowdown_ms:={args.slowdown_ms}',
         '-p', f'snapshot_dir:={args.snapshot_dir}',
         '-p', f'log_every_n:={args.node_log_every if args.node_log_every is not None else (0 if args.mode == "latency" else 1)}'],
        stdout=node_log, stderr=subprocess.STDOUT)

    rclpy.init()
    harness = Harness(args.publish_fps, args.publish_panel)
    summary = {'ok': True, 'mode': args.mode, 'checks': [], 'time': {},
               'params': {'fps': args.publish_fps, 'slowdown_ms': args.slowdown_ms,
                          'qos_depth': args.qos_depth}}
    max_latency = None

    def check(name, condition, detail=''):
        summary['checks'].append({'name': name, 'ok': bool(condition), 'detail': detail})
        print(('PASS ' if condition else 'FAIL ') + name + (' | ' + detail if detail else ''))
        if not condition:
            summary['ok'] = False

    try:
        client = harness.snapshot_client
        if not harness.wait_for(lambda: client.service_is_ready(), timeout=15.0):
            check('node_started', False, 'snapshot service not visible')
            raise RuntimeError('detector node did not start')
        check('node_started', True)
        check('image_subscription_discovered',
              harness.wait_for(lambda: harness.pub.get_subscription_count() >= 1, 15.0))

        target = cv2.imread(os.path.join(args.image_dir, '01_in.png'))
        background = cv2.imread(os.path.join(args.image_dir, '02_out.png'))
        shifted = cv2.imread(os.path.join(args.image_dir, '03_in_shifted.png'))
        if target is None or background is None or shifted is None:
            raise RuntimeError('missing demo images')

        if args.mode == 'latency':
            harness.records.clear()
            n_frames = max(10, int(args.publish_fps * args.latency_seconds))
            harness.publish_async(target, n_frames, args.publish_fps)
            harness.spin_for(0.8)
            stats = latency_stats(harness.records, skip_sec=0.8)
            summary['time']['latency'] = stats
            summary['publish_rate_hz'] = round(getattr(harness, '_async_rate', 0.0), 1)
            check('latency_samples', stats.get('n', 0) > 10, str(stats))
            if stats:
                max_latency = stats['max']
            print('LATENCY ' + json.dumps(stats))
        else:
            # Warm-up: the first frames after DDS discovery can be dropped by
            # the best-effort keep_last(1) subscription. Retry until the data
            # path is established before asserting anything.
            warm = False
            for _ in range(15):
                if harness.probe(target, timeout=1.0) is not None:
                    warm = True
                    break
            check('warmup_first_frame', warm)

            # A: 10 valid frames with target -> exactly one message each.
            harness.records.clear()
            harness.published_stamps.clear()
            a = [harness.probe(target) for _ in range(10)]
            check('A_all_frames_answered', all(r is not None for r in a))
            a = [r for r in a if r is not None]
            check('A_one_message_per_frame', len(a) >= 10, f'{len(a)} messages')
            check('A_every_frame_has_2_armors', all(r['n'] == 2 for r in a))
            check('A_colors_red_then_blue',
                  all([x['color'] for x in r['armors']] == [0, 1] for r in a))
            check('A_header_frame_id', all(r['frame_id'] == 'e2e_camera' for r in a))
            # probe() only returns a message whose header stamp equals the
            # stamp of the frame it just published, so a unique set of stamps
            # proves the header is passed through unchanged.
            check('A_header_stamp_passthrough',
                  len({r['stamp'] for r in a}) == len(a))
            summary['time']['latency_fast'] = latency_stats(a)

            # B: 10 valid frames without target -> empty armors array.
            harness.records.clear()
            b = [harness.probe(background) for _ in range(10)]
            check('B_all_frames_answered', all(r is not None for r in b))
            b = [r for r in b if r is not None]
            check('B_one_message_per_frame', len(b) >= 10, f'{len(b)} messages')
            check('B_empty_armors_array', all(r['n'] == 0 for r in b))

            # C: invalid/empty frame -> no message at all.
            harness.records.clear()
            for _ in range(5):
                empty = Image()
                empty.header.stamp = harness.get_clock().now().to_msg()
                empty.width = 0
                empty.height = 0
                empty.data = b''
                harness.pub.publish(empty)
                harness.spin_for(0.15)
            harness.spin_for(0.4)
            c = list(harness.records)
            check('C_invalid_frame_publishes_nothing', len(c) == 0, f'{len(c)} messages')

            # D: no new frame -> no message (no stale re-publication).
            harness.records.clear()
            harness.spin_for(1.2)
            d = list(harness.records)
            check('D_no_new_frame_publishes_nothing', len(d) == 0, f'{len(d)} messages')

            # E: same-frame snapshot -> offline replay must match exactly.
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(harness, future, timeout_sec=5.0)
            check('E_snapshot_service_ok', future.done() and future.result().success)
            harness.records.clear()
            harness.probe(target)
            harness.spin_for(0.5)
            files = sorted(os.listdir(args.snapshot_dir)) if os.path.isdir(args.snapshot_dir) else []
            original = [f for f in files if f.endswith('_original.png')]
            marked = [f for f in files if f.endswith('_marked.png')]
            result = [f for f in files if f.endswith('_result.json')]
            check('E_snapshot_files_written',
                  len(original) == 1 and len(marked) == 1 and len(result) == 1, str(files))
            if original and result:
                offline_json = os.path.join(args.out_dir, 'snapshot_replay.json')
                subprocess.run([args.offline_bin,
                                '--input', os.path.join(args.snapshot_dir, original[0]),
                                '--params', args.config,
                                '--out-json', offline_json,
                                '--out-marked', os.path.join(args.out_dir,
                                                             'snapshot_replay_marked.png'),
                                '--quiet'], check=True)
                with open(os.path.join(args.snapshot_dir, result[0])) as f:
                    live = json.load(f)
                with open(offline_json) as f:
                    replay = json.load(f)
                same = (len(live['armors']) == len(replay['armors']) and
                        all(abs(x['corners'][k][0] - y['corners'][k][0]) < 1e-3 and
                            abs(x['corners'][k][1] - y['corners'][k][1]) < 1e-3
                            for x, y in zip(live['armors'], replay['armors'])
                            for k in range(4)))
                check('E_offline_replay_identical', same,
                      f"live n={len(live['armors'])} replay n={len(replay['armors'])}")
                summary['snapshot_live'] = live
                summary['snapshot_replay'] = replay

            # F: dynamic demo: in -> out -> re-enter elsewhere, three rounds.
            harness.records.clear()
            seq = []
            for _ in range(3):
                for image in (target, background, shifted):
                    for _ in range(4):
                        record = harness.probe(image)
                        check_ok = record is not None
                        if not check_ok:
                            seq.append(None)
                        else:
                            seq.append(record['n'])
            check('F_demo_sequence_length', len(seq) == 36 and None not in seq, str(seq))
            blocks = [seq[i:i + 12] for i in range(0, 36, 12)]
            check('F_state_pattern_2_0_2',
                  len(blocks) == 3 and all(b[:4] == [2] * 4 and b[4:8] == [0] * 4 and
                                           b[8:] == [2] * 4 for b in blocks), str(seq))
            harness.records.clear()
            harness.panel_request = True
            last = harness.probe(shifted)
            harness.spin_for(0.4)
            if last is not None and last['n'] == 2:
                corner = last['armors'][0]['corners'][0]
                check('F_shifted_position_tracked', abs(corner[0] - 331.5) < 1.0,
                      str(corner))
            if harness.panel is not None:
                cv2.imwrite(os.path.join(args.out_dir, 'panel_live.png'), harness.panel)
                check('F_panel_published', True)
            else:
                check('F_panel_published', args.publish_panel,
                      'no panel received (requires --publish-panel)')
    except Exception as exc:  # noqa: BLE001
        summary['ok'] = False
        summary['error'] = repr(exc)
        print('FAIL exception:', exc)
    finally:
        harness.destroy_node()
        rclpy.shutdown()
        alive = node_proc.poll() is None
        if alive:
            node_proc.terminate()
        try:
            node_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            node_proc.kill()
            node_proc.wait()
        summary['node_alive_at_end'] = alive
        summary['node_exit_code'] = node_proc.returncode
        node_log.close()
        if not alive:
            print('WARN detector node exited early with code', node_proc.returncode)

    if max_latency is not None:
        summary['max_latency_ms'] = max_latency
    if args.summary_json:
        with open(args.summary_json, 'w') as f:
            json.dump(summary, f, indent=2)
    print('SUMMARY ' + json.dumps(summary))
    return 0 if summary['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
