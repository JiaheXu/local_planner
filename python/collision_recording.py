"""Write one offline debug bundle per collision episode, outside the control callback."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import tempfile
import time

import numpy as np
from rclpy.serialization import serialize_message
from local_planner_core import cloud_xyz


class CollisionRecorder:
    def __init__(self, directory, logger):
        self.directory = Path(directory).expanduser()
        self.log = logger
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='collision-debug')
        self.pending = []
        self.active = False
        self.joints = None
        self.joints_received = None
        self.odom = None
        self.gripper = None
        self.lidar_offset_ns = None

    def subscribe_gripper(self, node):
        # The desktop launcher supplies the robot-owned timestamp validator and instrument profile.
        from fast_lio_geometry import ROOT
        from gripper_display_state import STATUS_TOPIC, gripper_measurement
        from std_msgs.msg import String
        import yaml
        profile = yaml.safe_load((ROOT / 'fast_lio_front.yml').read_text())
        offset = profile['/**']['ros__parameters']['persistence']['sensor_time_offset_seconds']
        self.lidar_offset_ns = int(offset * 1e9)

        def receive(msg):
            try:
                now = time.monotonic_ns()
                status = json.loads(msg.data)
                stamp, closure = gripper_measurement(status, now)
                self.gripper = dict(closure_percent=closure, active=status.get('active'),
                    stamp_utc_ns=time.time_ns() - (now - stamp), stamp_monotonic_ns=stamp)
            except (TypeError, ValueError, OverflowError):
                self.gripper = None

        node.create_subscription(String, STATUS_TOPIC, receive, 1)

    def scan_feedback(self, now):
        grip = self.gripper
        if grip and not 0 <= now - grip['stamp_monotonic_ns'] / 1e9 <= .5:
            grip = None
        joints = self.joints if self.joints_received is not None and 0 <= now-self.joints_received <= .5 else None
        return dict(gripper=grip, joints=joints)

    def hit_origin(self, row):
        scan = row['scan']
        raw = row['xyz']
        stamp = row['point_ns']
        point_ns = int(stamp) if math.isfinite(stamp) and stamp > 0 else None
        utc = point_ns - self.lidar_offset_ns if point_ns is not None and self.lidar_offset_ns is not None else None
        mount = scan['mount']
        origin = dict(sensor=scan['sensor'], payload_frame=scan['frame'], raw_point_index=int(row['raw_index']),
            xyz_payload_m=raw.tolist(), xyz_chassis_at_scan_m=(mount[:3,:3] @ raw + mount[:3,3]).tolist(),
            lidar_origin_chassis_m=(mount[:3,:3] @ scan['emitter'] + mount[:3,3]).tolist(),
            chassis_pose_map_at_scan_receipt=scan.get('pose'), scan_header_ns=scan['scan_header_ns'],
            scan_first_point_ns=scan['scan_capture_ns'], livox_point_ns=point_ns, point_utc_ns=utc)

        def match(sample):
            if sample is None:
                return None
            skew = None if utc is None else (sample['stamp_utc_ns'] - utc) / 1e6
            return dict(sample, minus_point_ms=skew, time_matched=skew is not None and abs(skew) <= 150.)

        origin['left_gripper'] = match(scan.get('gripper'))
        joints = scan.get('joints')
        origin['joint_state'] = None
        if joints is not None:
            t = joints.header.stamp
            origin['joint_state'] = match(dict(stamp_utc_ns=t.sec*10**9+t.nanosec,
                names=list(joints.name), positions_rad=list(joints.position)))
        return origin

    def receive_joints(self, msg):
        self.joints, self.joints_received = msg, time.monotonic()

    def record(self, node, reason, pose, points, path, *, hit=None, candidate=None, request_stamp=None):
        if self.active:
            return
        self.active = True
        try:
            self.pending = [f for f in self.pending if not f.done()]
            if len(self.pending) >= 4:
                self.log.error('Collision debug queue full; this event could not be recorded')
                return
            now = time.monotonic()
            sensors = {side: scan for side, scan in node.collision_inputs.items()
                       if side in ('front', 'rear') and getattr(scan, 'last_message', None) is not None}
            if hit is not None:
                source = node.selected_lidar or node.collision_lidar
                sample = node.collision_inputs.get('front' if source == 'auto' else source)
                origin = None
                if hasattr(sample, 'origin_row') and points is sample.points:
                    idx = hit.get('point_index')
                    if idx is None and hit.get('nearest_xy_m') is not None:
                        idx = int(np.argmin(np.hypot(points[:, 0], points[:, 1])))
                    if idx is not None and 0 <= idx < len(points):
                        origin = self.hit_origin(sample.origin_row(idx))
                hit = dict(hit, origin=origin)
            meta = dict(reason=reason, time_utc=datetime.now(timezone.utc).isoformat(),
                backend=node.backend, dispatch=node.dispatch, phase=node.sequence.phase,
                selected_lidar=node.selected_lidar or node.collision_lidar,
                obstacle_frame='astribot_viz_chassis', obstacle_reference_pose_map=pose,
                current_chassis_pose_map=node.nav.pose, odom_stamp_ns=node.nav.stamp,
                goal_xy_map=node.session.goal, goal_yaw_rad=node.sequence.target_yaw,
                clearance_m=node.chassis_clearance_m, hit=hit, candidate_cmd_vel=candidate,
                previous_cmd_vel=[*node.last_translation, node.last_yaw_rate],
                mpc_request_stamp_ns=request_stamp, owner_status=node.owner_status,
                left_gripper_at_stop=self.scan_feedback(now)['gripper'],
                joints_age_s=None if self.joints_received is None else now-self.joints_received,
                sensors={side: dict(frame=s.last_message.header.frame_id, stamp_ns=s.stamp,
                              receipt_age_s=now-s.received, error=s.error,
                              chassis_from_payload=s.mount.tolist(), lidar_origin_in_payload=s.lidar_origin,
                              max_elevation_deg=s.max_elevation_deg)
                         for side, s in sensors.items()})
            # The executor replaces scans, obstacle arrays and paths on updates.
            # Retain their event-time objects; serialization runs on the worker.
            clouds = {side: s.last_message for side,s in sensors.items()}
            self.pending.append(self.worker.submit(self.write, meta, points, path, clouds,
                                                    self.odom, self.joints))
        except Exception as exc:
            self.log.error(f'Collision debug capture failed: {exc}')

    def write(self, meta, points, path, clouds, odom, joints):
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=self.directory, prefix='.writing-') as temp:
                tmp = Path(temp)
                arrays = {f'{side}_xyz_payload': cloud_xyz(msg) for side,msg in clouds.items()}
                np.savez_compressed(tmp/'scene.npz', obstacles_xy_chassis=points,
                                    planner_path_xy_map=path, **arrays)
                for name, msg in [('odometry', odom), ('joint_states', joints)]:
                    if msg is not None:
                        (tmp/f'{name}.cdr').write_bytes(serialize_message(msg))
                (tmp/'state.json').write_text(json.dumps(meta, indent=2, default=lambda a: a.tolist()))
                name = meta['time_utc'][:19].replace(':','-') + '-' + tmp.name.removeprefix('.writing-')
                target = self.directory/name
                tmp.rename(target)
            self.log.info(f'Saved collision debug scene: {target}')
        except Exception as exc:
            self.log.error(f'Could not save collision debug scene in {self.directory}: {exc}')

    def close(self):
        self.worker.shutdown(wait=True)
