"""Low-latency AprilTag workers, asynchronous browser controls and NT4 publication."""
import argparse
from collections import deque
from contextlib import nullcontext
from concurrent.futures import ThreadPoolExecutor
import logging
import signal
import threading
import time
import uuid
from pathlib import Path

import cv2
import numpy as np

from .config import load_config
from .camera import LatestFrameCapture
from .camera_ownership import acquire_camera, LeasedCapture, physical_device
from .dashboard import Dashboard
from .publisher import Publisher
from .revisions import geometry_revisions

LOG = logging.getLogger('custom_vision')


def open_camera(settings):
    if settings.get("backend") == "depthai":
        from .oak import OakCapture
        return OakCapture(settings)
    if "stereo" in settings:
        from .stereo import DualCapture, is_dual, validate_transport
        validate_transport(settings)
        stereo = settings["stereo"]
        if is_dual(stereo):
            left = _open_one(settings, device_clock=True)
            try:
                right = _open_one(dict(settings, source=stereo["right_source"]), device_clock=True)
            except Exception:
                left.release()
                raise
            return DualCapture(left, right, stereo["max_skew_ms"])
    return _open_one(settings)


def _pi_preview_settings(group, role):
    """Allow negotiation only for a single uncalibrated tag preview."""
    cfg = group[0][0]
    camera = cfg["camera"]
    if (role == "orange_pi_5_tags" and len(group) == 1 and cfg.get("type") == "apriltag"
            and not cfg.get("calibration") and not cfg.get("calibration_data")
            and camera.get("mjpeg_grayscale") and "stereo" not in camera):
        return dict(camera, _pi_preview=True)
    return camera


def _open_one(settings, *, device_clock=False):
    source=settings['source']
    backend=settings.get('backend','auto')
    api={'auto':cv2.CAP_ANY,'v4l2':cv2.CAP_V4L2,'gstreamer':cv2.CAP_GSTREAMER}.get(backend)
    if api is None: raise ValueError(f'Unknown camera backend: {backend}')
    if backend=='auto' and (isinstance(source,int) or str(source).startswith('/dev/')): api=cv2.CAP_V4L2
    device=physical_device(source,backend)
    lease=acquire_camera(device,'vision-runtime') if device else None
    try:
        cap=cv2.VideoCapture(source,api)
    except Exception:
        if lease: lease.release()
        raise
    if lease: cap=LeasedCapture(cap,lease)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(f'Camera unavailable: {source}. Check connection and PhotonVision ownership.')
    try:
        if settings.get('fourcc'): cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*settings['fourcc']))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,settings['width'])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT,settings['height'])
        cap.set(cv2.CAP_PROP_FPS,settings['fps'])
        # With a single V4L2 slot, UVC can miss the next frame while OpenCV
        # decodes MJPEG. A second slot lets USB fill it during decode. The
        # application handoff remains latest-only, never a FIFO of images.
        buffers = settings.get("v4l2_buffers", 1)
        if not cap.set(cv2.CAP_PROP_BUFFERSIZE, buffers) and buffers != 1:
            LOG.warning("Camera %s declined %d driver buffers", source, buffers)
        if settings.get("mjpeg_grayscale"):
            from .camera import GrayMjpeg
            if not cap.set(cv2.CAP_PROP_CONVERT_RGB, 0):
                LOG.warning("Driver lacks raw MJPEG delivery, using standard grayscale conversion")
            width, height = settings["width"], settings["height"]
            if settings.get("_pi_preview"):
                actual = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
                if min(actual) > 0 and actual != (width, height):
                    LOG.warning("Uncalibrated preview negotiated %dx%d. Select this mode before calibration.", *actual)
                    width, height = actual
            cap = GrayMjpeg(cap, width, height)
        if settings.get("native_mjpeg"):
            from .camera import ColorMjpeg
            try:
                from ._mjpeg_decode import decode
            except ImportError:
                LOG.warning("Optional MJPEG decoder unavailable, using standard OpenCV capture")
            else:
                if cap.set(cv2.CAP_PROP_CONVERT_RGB, 0):
                    cap = ColorMjpeg(cap, settings["width"], settings["height"], decode)
                else:
                    LOG.warning("No raw MJPEG delivery, using standard OpenCV capture")
        if settings.get('controls'):
            from .device_controls import restore_controls
            restore_controls(source,settings['controls'])
        if isinstance(source,int) or str(source).startswith('/dev/') or backend=='gstreamer':
            return LatestFrameCapture(cap, device_clock=True) if device_clock else LatestFrameCapture(cap)
        return cap
    except Exception:
        cap.release()
        raise


def _joint_fuel(cfg):
    settings = cfg.get("settings", {})
    return (cfg.get("type") == "object" and settings.get("backend") in ("opencv_onnx", "tensorrt")
            and settings.get("labels") == ["fuel", "robot"])


def make_detector(cfg, config):
    if cfg['type']=='apriltag':
        from .localization import Localization
        settings=dict(cfg['settings'])
        from .poi import PointOfInterestTracker
        poi=PointOfInterestTracker(cfg.get('poi'),cfg.get('calibration_data'),cfg.get('robot_to_camera'))
        layout=config.get('field_layout_data')
        localizer=Localization(settings,cfg.get('calibration_data'),layout,cfg.get('robot_to_camera'))
        if layout is not None and settings.get('multitag',True) and not settings.get('always_single_tag',False) and not poi.settings['enabled']:
            settings['known_tag_ids']=list(localizer.field_tags)
            settings['skip_single_when_multi']=True
        if settings.get('backend','pupil')=='native':
            from .native_apriltags import NativeAprilTagPipeline
            detector=NativeAprilTagPipeline(settings,cfg.get('calibration_data'))
        else:
            from .apriltags import AprilTagPipeline
            detector=AprilTagPipeline(settings,cfg.get('calibration_data'))
        detector.localization=localizer
        localizer.single_pose_solver=detector._estimate_pose
        if settings.get('pose_device','cpu') == 'cuda':
            localizer.multitag_solver=detector.estimate_multitag
        detector.poi=poi if poi.settings['enabled'] else None
        return detector
    from .objects import ObjectPipeline
    from .object_geometry import ObjectGeometry
    geometry=ObjectGeometry(cfg.get('geometry',{}),cfg.get('calibration_data'),cfg.get('robot_to_camera'),
                            joint_fuel=_joint_fuel(cfg))
    if "stereo" in cfg.get("camera", {}) and cfg.get("pickup", {}).get("mode") != "pixels":
        geometry.configure_stereo(cfg["camera"])
    if cfg.get("camera", {}).get("backend") == "depthai" and cfg.get("pickup", {}).get("mode") == "metric":
        geometry.configure_oak(cfg["camera"])
    watch = None
    if cfg.get("pickup", {}).get("mode") == "metric":
        from .pickup import DepthWatch
        watch = DepthWatch(cfg)
    options = {"camera": cfg.get("camera")} if cfg["settings"].get("cuda_preprocess") else {}
    from .fuel_groups import early_grouping
    settings = cfg['settings']
    # A cluster's center can land in empty space. Keep physical measurements
    # per ball on metric pipelines and group only the preview in that case.
    if settings.get('group_fuel') and not early_grouping(cfg):
        settings = dict(settings, group_fuel=False, refine_small_fuel=False, check_fuel_shape=False)
    detector=ObjectPipeline(settings,cfg.get('calibration_data'), **options)
    detector.geometry=geometry
    if watch is not None:
        detector.depth_watch = watch
    return detector


def camera_settings_identity(settings):
    """Resolve UVC aliases so a device has exactly one reader in this runtime."""
    normalized=dict(settings)
    source=settings['source']
    if settings.get('backend') != 'gstreamer':
        if isinstance(source,int): source=f'/dev/video{source}'
        if str(source).startswith('/dev/'):
            source=str(Path(source).resolve())
    normalized['source']=str(source)
    return normalized


def validate_runtime(config):
    detectors=[]
    cameras={}
    try:
        for cfg in config['pipelines']:
            if not cfg.get('enabled',True): continue
            identity=camera_settings_identity(cfg['camera'])
            source=identity['source']
            if source in cameras and cameras[source]!=identity:
                raise ValueError('Pipelines sharing a camera must use identical camera settings')
            cameras[source]=identity
            detectors.append(make_detector(cfg,config))
    finally:
        for detector in detectors:
            if hasattr(detector,'close'): detector.close()


def draw_detections(frame,detections):
    from .overlay import annotate
    return annotate(frame,detections)


def processed_fps(state, finished):
    """Rate of completed frames over the last second, independent of preview polling."""
    times = state.get("completion_times")
    if times is None:
        times = state["completion_times"] = deque(maxlen=256)
    if state.get("failed") or (times and finished < times[-1]):
        times.clear()
    times.append(finished)
    # Retain a boundary sample so a stall is included in the next interval.
    while len(times) > 2 and times[1] <= finished - 1:
        times.popleft()
    elapsed = finished - times[0]
    return (len(times) - 1) / elapsed if elapsed > 0 else 0.


class Runtime:
    def __init__(self,config,*,stdout=False,max_frames=0,config_path=None):
        cv2.setNumThreads(1)  # Two camera workers own their detector thread budgets.
        self.config=config
        self.stop=threading.Event()
        self.restart_requested=False
        self.capture_shutdown_failed=False
        self.closed=False
        self.had_error=False
        self.max_frames=max_frames
        self.boot_id=str(uuid.uuid4())
        self.threads=[]
        self.lock=threading.RLock()
        self.states={}
        self.revisions={}
        self.bindings={}
        self.java_sources={}
        self.java_metadata={}
        self.groups={}
        for cfg in config['pipelines']:
            if not cfg.get('enabled',True): continue
            detector=make_detector(cfg,config)
            identity=camera_settings_identity(cfg['camera'])
            source=identity['source']
            if source in self.groups and camera_settings_identity(self.groups[source][0][0]['camera'])!=identity:
                raise ValueError('Pipelines sharing a camera must use identical camera settings')
            self.groups.setdefault(source,[]).append((cfg,detector))
            self.states[cfg['name']]={'last_frame':time.monotonic(),'frame_id':0,'failed':False,'fps':0.,'last_publish':0.}
            self.revisions[cfg['name']]=geometry_revisions(cfg,config)
            if config["networktables"].get("java_stream"):
                from .practice import signature
                # Physical inputs shared by several pipelines get only one vote.
                self.java_sources[cfg["name"]] = signature(self.boot_id + ":" + source)
            if "pickup" in cfg or config.get("device_role") == "orange_pi_5_tags" or (
                    cfg["name"] in self.java_sources and cfg["type"] == "apriltag"):
                from .practice import binding
                self.bindings[cfg['name']] = binding(cfg, self.revisions[cfg['name']])
            if cfg["name"] in self.java_sources:
                from .java_stream import camera_info
                name = cfg["name"]
                self.java_metadata[name] = camera_info(cfg, self.revisions[name], self.boot_id,
                                                        self.java_sources[name], self.bindings.get(name, 0))
        self.publisher=Publisher(config['networktables'],stdout=stdout)
        if config.get("device_role") == "orange_pi_5_tags" and len(self.groups) > 1:
            self.publisher.group_tag_cameras(len(self.groups))
        self.controller=None
        if config_path:
            from .control import RuntimeController
            self.controller=RuntimeController(config_path,self.request_restart,validate_runtime,live_config=config)
        self.dashboard=Dashboard(config['dashboard'],controller=self.controller) if config['dashboard'].get('enabled') else None
        if self.dashboard:
            self.dashboard.set_field_geometry(config.get('field_layout_data'),
                                              {p['name']:p.get('robot_to_camera') for p in config['pipelines']})
            by_name={p['name']:p for p in config['pipelines']}
            def renderer(payload,frame):
                from .overlay import annotate, preview_size
                cfg=by_name[payload['pipeline']]
                detections = payload['detections']
                geometry = payload.get('objects')
                if cfg['type'] == 'object' and cfg['settings'].get('group_fuel'):
                    from .fuel_groups import early_grouping, group_fuel
                    if not early_grouping(cfg):
                        detections = group_fuel(detections, frame.shape[1], frame.shape[0])
                        # Reindexed groups must not inherit a member's track ID.
                        geometry = dict(geometry or {}, targets=[])
                if payload.get("depth_candidates"):
                    detections = [*detections, *payload["depth_candidates"]]
                return annotate(frame,detections,cfg.get('calibration_data'),cfg['settings'].get('tag_size_m',.1651),objects=geometry,poi=payload.get('poi'),
                                box_depth_ratio=cfg.get('preview',{}).get('box_depth_ratio',.5),
                                output_size=preview_size(frame, self.dashboard.config, cfg.get("preview", {})))
            self.dashboard.set_renderer(renderer)

    def request_restart(self):
        with self.lock:
            if getattr(self,'capture_shutdown_failed',False):
                return
            self.restart_requested=True
            self.stop.set()
            for cfg in self.config['pipelines']:
                state=self.states.get(cfg['name'])
                if state is not None:
                    self.emit(cfg,state['frame_id'],state['last_frame'],[],error='Runtime reload requested')

    def release_camera(self,cap):
        # OpenCV and existing test captures return None on success; the latest
        # frame wrapper explicitly returns False if its reader still owns UVC.
        if cap.release() is False:
            with self.lock:
                self.capture_shutdown_failed=True
                self.had_error=True
                self.restart_requested=False
                self.stop.set()
            LOG.error('Camera reader is still blocked; stopping runtime and refusing to reopen its device')
            return False
        return True

    def emit(self,cfg,frame_id,captured,detections,*,frame=None,error=None,extras=None,processed_at=None):
        with self.lock:
            if self.closed or (self.stop.is_set() and error is None): return
            # A worker can wait here behind another camera or the watchdog.
            # Recheck freshness after acquiring the publication lock; a cached
            # detector-end time must never revive an already invalidated target.
            now=time.monotonic()
            max_age=self.config.get('max_frame_age_ms',500)
            captured_us=int(captured*1e6)
            state=self.states[cfg['name']]
            if error is None and (captured_us<=state.get('invalidated_capture_us',-1)
                                  or frame_id<state['frame_id']):
                # A retained invalidation wins over the original in-flight
                # observation, even if a later clock reading looks fresh.
                return
            oak_age = (extras or {}).get("oak", {}).get("age_at_read_ms", 0.)
            if error is None and (now-captured)*1000+oak_age>max_age:
                error=f'Frame exceeded {max_age:g} ms age limit'
                detections=[]
                frame=None
                extras=None
            payload={'schema_version':2,'boot_id':getattr(self,'boot_id','test'),'pipeline':cfg['name'],'type':cfg['type'],
                     'mode':cfg.get('settings',{}).get('mode','3d') if cfg['type']=='apriltag' else cfg.get('settings',{}).get('task','detect'),
                     'backend':cfg.get('settings',{}).get('backend','pupil' if cfg['type']=='apriltag' else 'contour'),
                     'detector_device':('cuda' if cfg.get('settings',{}).get('backend')=='tensorrt' else 'cpu') if cfg['type']=='object' else cfg.get('settings',{}).get('detector_device','cpu'),
                     # Reports the single-tag solve actually run this frame.
                     # Joint field solving has its own localization.pose_device.
                     'pose_device':'none',
                     'input_kind':cfg.get('input_kind','camera'),'connected':error is None,'frame_id':frame_id,'capture_monotonic_us':captured_us,
                     'publish_unix_us':time.time_ns()//1000,'latency_ms':max(0.,(now-captured)*1000),
                     'timestamp_source':'host_frame_read_complete',
                     'capture_latency_offset_ms':cfg.get('camera',{}).get('capture_latency_offset_ms',0),
                     'timing':{'clock_domain':'nt_server','timestamp_unit':'us','capture_event':'host_frame_read_complete',
                               'capture_correction_verified':cfg.get('camera',{}).get('capture_correction_verified',False),
                               'capture_correction_uncertainty_ms':cfg.get('camera',{}).get('capture_correction_uncertainty_ms')},
                     'detections':detections,'error':error,'preview_settings':cfg.get('preview',{})}
            if extras: payload.update(extras)
            if "oak" in payload:
                # Keep schema 2's host read stamp. Published server capture time
                # subtracts the measured device-to-read interval exactly once.
                payload["capture_latency_offset_ms"] = oak_age
                payload["latency_ms"] += oak_age
            revisions=getattr(self,'revisions',{}).get(cfg['name'])
            payload.update(revisions if revisions is not None else geometry_revisions(cfg,self.config))
            if error is not None:
                payload['connected']=False
                payload['error']=error
                payload['detections']=[]
                payload.pop('ball_count', None)
                payload.pop('cluster_count', None)
                payload.pop('valid_poses', None)
                payload.pop('capture_decode', None)
                payload.pop('oak', None)
                payload['fps']=0.
                payload['pose_device']='none'
                payload['localization']={'valid':False,'field_to_camera':None,'field_to_robot':None,'used_tag_ids':[],
                                         'invalid_reason':error}
                payload['objects']={'valid':False,'targets':[],'selected_target':None,'selected_track_id':None,
                                    'motion_compensated':False,'invalid_reason':error}
                payload['poi']={'valid':False,'selected_name':None,'targets':[],'invalid_reason':error}
                state['invalidated_capture_us']=max(captured_us,state.get('invalidated_capture_us',-1))
                state['failed']=True
                frame=None
            else:
                state.update(last_frame=captured,source_age_ms=oak_age,frame_id=frame_id,failed=False,last_publish=now if processed_at is None else processed_at,
                             fps=payload.get('fps',0.))
            binding_id = getattr(self, "bindings", {}).get(cfg["name"], 0)
            if _joint_fuel(cfg):
                payload["_joint_fuel"] = True
            if self.config.get("device_role") == "orange_pi_5_tags":
                payload["_practice_tag"] = binding_id
            if "pickup" in cfg:
                depth = payload.pop("_depth", None)
                payload["_pickup"] = dict(cfg["pickup"], revision=binding_id)
                if depth is not None:
                    payload["_pickup"]["depth"] = depth
            if cfg["name"] in getattr(self, "java_sources", {}):
                payload["_java"] = (binding_id, self.java_sources[cfg["name"]])
                payload["_camera_info"] = self.java_metadata[cfg["name"]]
            # Depth proposals are diagnostic only, outside the observation contract.
            candidates = payload.pop("_depth_candidates", None)
            self.publisher.publish(payload)
            if self.dashboard:
                if candidates and error is None:
                    payload = dict(payload, depth_candidates=candidates)
                self.dashboard.update(payload,frame)

    def _process_pipeline(self, pipeline, frame, frame_id, captured, dropped_frames,
                          geometry_capture, pair=None, watch=None, depth_pool=None, capture_stats=None):
        """Process one observation. Each detector has just one in-flight call."""
        if self.stop.is_set():
            return
        cfg, detector = pipeline
        max_age = self.config.get('max_frame_age_ms', 500)
        started=time.monotonic()
        try:
            age_limit = max_age
            oak = cfg.get("camera", {}).get("backend") == "depthai"
            if oak:
                from .oak import OakFrame
                if not isinstance(pair, OakFrame) or not pair.matches(captured, frame.shape):
                    raise ValueError("Missing synchronized OAK depth")
                max_age -= pair.age_ms
            # A previous pipeline on this camera (or capture delay)
            # may have already consumed the entire freshness budget.
            # Do not enqueue inference that can only be discarded.
            if (started-captured)*1000>max_age:
                if getattr(detector, "robot_tracks", None) is not None: detector.robot_tracks.reset()
                if hasattr(detector,'geometry'): detector.geometry.reset()
                with self.lock:
                    self.states[cfg['name']].update(last_frame=captured,frame_id=frame_id,failed=True)
                self.emit(cfg,frame_id,captured,[],error=f'Frame exceeded {age_limit:g} ms age limit')
                return
            # Stereo cameras have exactly one owning pipeline. No backlog, and no
            # previous frame's clearance can be paired with a new detection.
            depth_job = depth_pool.submit(watch.observe,pair) if depth_pool else None
            try:
                if getattr(detector, "robot_tracks", None) is not None:
                    detections=detector.process(frame, captured=captured)
                else:
                    detections=detector.process(frame)
            except BaseException:
                if depth_job is not None:
                    depth_job.result()
                raise
            detector_end=time.monotonic()
            extras={}
            if capture_stats:
                extras["capture_decode"] = capture_stats
            # Localization may invoke a pose-only fallback on
            # this detector. Snapshot frame timing before that
            # call can overwrite the detector's last timings.
            native_timings=getattr(detector,'last_timings',{})
            if cfg['type']=='apriltag':
                attempted=any(d.get('pose_attempted',d.get('pose_valid',False)) for d in detections)
                extras['pose_device']=cfg['settings'].get('pose_device','cpu') if attempted else 'none'
            if getattr(detector,'poi',None) is not None:
                extras['poi']=detector.poi.process(detections,frame.shape,captured)
            if hasattr(detector,'localization'):
                enrichment=detector.localization.enrich(detections,frame.shape)
                detections=enrichment['detections']
                extras['localization']=enrichment['localization']
                extras['valid_poses'] = sum(bool(d.get('pose_valid')) for d in detections)
                fallback=enrichment['localization'].get('single_tag_fallback',{})
                devices=set(fallback.get('devices',[]))
                if extras.get('pose_device') in ('cpu','cuda'):
                    devices.add(extras['pose_device'])
                extras['pose_device']=next(iter(devices)) if len(devices)==1 else 'mixed' if devices else 'none'
                if 'pose_ms' in native_timings:
                    extras['single_tag_pose_ms']=native_timings['pose_ms']+fallback.get('pose_ms',0.)
            if hasattr(detector,'geometry'):
                previous_capture=geometry_capture.get(cfg['name'])
                if previous_capture is not None and (captured-previous_capture)*1000>max_age:
                    detector.geometry.reset()
                try:
                    if (detector_end-captured)*1000 <= max_age:
                        enrichment = detector.geometry.enrich(
                            detections, frame.shape, captured, **({"pair": pair} if pair else {}))
                        detections=enrichment['detections']
                        extras['objects']=enrichment['objects']
                        if oak:
                            from .oak_depth import annotate_depth
                            extras["oak"] = annotate_depth(detections, pair, cfg["camera"]["oak"])
                        if watch is not None and depth_job is None:
                            extras["_depth"] = watch.observe(pair)
                finally:
                    if depth_job is not None:
                        extras["_depth"] = depth_job.result()
                if watch is not None:
                    if ("_depth" in extras and pair is not None and "objects" in extras
                            and getattr(detector, "robot_tracks", None) is not None
                            and (time.monotonic()-captured)*1000 <= max_age):
                        from .robot_depth import attach_faces
                        attach_faces(detections, watch.candidates)
                    if "_depth" in extras and self.dashboard:
                        extras["_depth_candidates"] = getattr(watch, "candidates", [])
                    extras['depth_ms'] = getattr(watch,'last_ms',0.)
                    if getattr(watch, "motion", None) is not None:
                        extras["_motion"] = watch.last_motion
                        extras["vo_status"] = watch.motion.status
                        extras["vo_ms"] = watch.motion.cost_ms

                geometry_capture[cfg['name']]=captured
                extras['inference_timings']=getattr(detector,'last_timings',{})
                if cfg['settings'].get('group_fuel'):
                    extras['ball_count'] = sum(d.get('ball_count', 1) for d in detections if d.get('label') == 'fuel')
                    extras['cluster_count'] = sum(d.get('ball_count', 1) > 1 for d in detections)
            finished=time.monotonic()
            with self.lock:
                state=self.states[cfg['name']]
                fps=processed_fps(state, finished)
            extras.update(frame_size=[frame.shape[1],frame.shape[0]],processing_ms=(finished-started)*1000,detector_ms=(detector_end-started)*1000,
                          localization_ms=(finished-detector_end)*1000,queue_ms=max(0.,(started-captured)*1000),
                          fps=fps,dropped_frames=dropped_frames,
                          native_timings=native_timings)
            if (finished-captured)*1000>max_age:
                if getattr(detector, "robot_tracks", None) is not None: detector.robot_tracks.reset()
                if hasattr(detector,'geometry'): detector.geometry.reset()
                self.emit(cfg,frame_id,captured,[],error=f'Frame exceeded {age_limit:g} ms age limit')
            else:
                self.emit(cfg,frame_id,captured,detections,frame=frame,extras=extras,processed_at=finished)
        except Exception as exc:
            self.had_error=True
            if getattr(detector, "robot_tracks", None) is not None: detector.robot_tracks.reset()
            if hasattr(detector,'geometry'): detector.geometry.reset()
            LOG.exception('Pipeline %s failed',cfg['name'])
            with self.lock: self.states[cfg['name']].update(last_frame=captured,frame_id=frame_id,failed=True)
            self.emit(cfg,frame_id,captured,[],error=str(exc))

    def camera_worker(self,group):
        cap=None
        count=frame_id=0
        geometry_capture={}
        camera = group[0][0]["camera"]
        is_oak = camera.get("backend") == "depthai"
        last_warning, logged_at = None, 0.
        if "stereo" in camera:
            from .stereo import Rectifier, split_pair
            rectifier = (None if group[0][0].get("pickup", {}).get("mode") == "pixels"
                         else Rectifier(group[0][0]["calibration_data"], camera))
        tag_pool = None
        if self.config.get("parallel_pair") and len(group) == 2 and "stereo" not in camera:
            tags = next((p for p in group if p[0]["type"] == "apriltag"
                         and p[0]["settings"].get("backend", "pupil") == "pupil"), None)
            objects = next((p for p in group if p[0]["type"] == "object"
                            and p[0]["settings"].get("backend") == "tensorrt"), None)
            if tags and objects:
                tag_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="shared-tags")
        watch = getattr(group[0][1],"depth_watch",None)
        depth_pool = (ThreadPoolExecutor(max_workers=1,thread_name_prefix="stereo-depth")
                      if watch is not None and watch.overlap else None)
        try:
            while not self.stop.is_set() and (not self.max_frames or count<self.max_frames):
                try:
                    just_opened = cap is None
                    if just_opened:
                        if getattr(watch, "motion", None) is not None:
                            watch.motion.reset()
                        cap=open_camera(_pi_preview_settings(group, self.config.get("device_role")))
                    ok,frame=cap.read()
                    captured=getattr(cap,'last_capture_monotonic',time.monotonic())
                    if self.stop.is_set(): break
                    if not ok or frame is None: raise RuntimeError('Camera read failed or input video reached its end')
                    if (just_opened and "stereo" not in camera and camera.get("controls")
                            and isinstance(cap, LatestFrameCapture)):
                        # Some UVC devices quantize the timer again at STREAMON.
                        # Discard the pre-adjustment image if readback drifted.
                        from .device_controls import verify_stream_exposure
                        # Serialize against a concurrent dashboard slider edit.
                        controller = getattr(self, "controller", None)
                        with controller.lock if controller else nullcontext():
                            if verify_stream_exposure(camera):
                                continue
                    pair = cap.last_pair if is_oak else None
                    last_warning = None
                    if "stereo" in camera:
                        pair = split_pair(frame, captured, camera)
                        if rectifier is not None:
                            pair = rectifier(pair)
                        frame = pair.left
                    if count==0: LOG.info('Camera %s delivering %dx%d',camera['source'],frame.shape[1],frame.shape[0])
                    args = (frame, frame_id, captured, getattr(cap, "dropped_frames", 0), geometry_capture)
                    stats = getattr(cap, "last_capture_stats", None)
                    if tag_pool is None:
                        for pipeline in group:
                            self._process_pipeline(pipeline, *args, pair, watch, depth_pool, capture_stats=stats)
                    else:
                        # Share the decoded image read-only. Publish independently,
                        # but join before the next read, even on error or reload.
                        tag_job = tag_pool.submit(self._process_pipeline, tags, *args, capture_stats=stats)
                        try:
                            self._process_pipeline(objects, *args, capture_stats=stats)
                        finally:
                            tag_job.result()
                    frame_id+=1
                    count+=1
                except (RuntimeError,ValueError,TypeError,cv2.error,OSError) as exc:
                    self.had_error=True
                    if not is_oak or last_warning != str(exc) or time.monotonic() - logged_at >= 60.:
                        LOG.warning('%s',exc)
                        last_warning, logged_at = str(exc), time.monotonic()
                    for cfg,detector in group:
                        if getattr(detector, "robot_tracks", None) is not None: detector.robot_tracks.reset()
                        if hasattr(detector,'geometry'): detector.geometry.reset()
                        self.emit(cfg,frame_id,time.monotonic(),[],error=str(exc))
                    if cap is not None:
                        self.release_camera(cap)
                        cap=None
                    if self.max_frames: break
                    self.stop.wait(1.)
        finally:
            if tag_pool is not None:
                tag_pool.shutdown(wait=True)
            if depth_pool is not None:
                depth_pool.shutdown(wait=True,cancel_futures=True)
            if cap is not None: self.release_camera(cap)

    def run(self):
        max_age=self.config.get('max_frame_age_ms',500)
        try:
            for group in self.groups.values():
                thread=threading.Thread(target=self.camera_worker,args=(group,),daemon=True)
                self.threads.append(thread)
                thread.start()
            while not self.stop.wait(min(.05,max_age/2000)):
                if not any(thread.is_alive() for thread in self.threads): break
                with self.lock:
                    for cfg in self.config['pipelines']:
                        if cfg['name'] not in self.states: continue
                        state=self.states[cfg['name']]
                        # The OAK retry loop already invalidates every second. Keep
                        # its actionable USB error instead of repeating a timeout.
                        if state['failed'] and cfg["camera"].get("backend") == "depthai":
                            continue
                        if (time.monotonic()-state['last_frame'])*1000+state.get("source_age_ms",0.)>max_age:
                            self.emit(cfg,state['frame_id'],state['last_frame'],[],error=f'No fresh frame within {max_age:g} ms')
        finally:
            self.stop.set()
            for thread in self.threads: thread.join(timeout=2)
            for cfg in self.config['pipelines']:
                if cfg['name'] in self.states: self.emit(cfg,self.states[cfg['name']]['frame_id'],self.states[cfg['name']]['last_frame'],[],error='Runtime stopped')
            with self.lock:
                self.closed=True
                if self.dashboard: self.dashboard.close()
                self.publisher.close()
            if not any(thread.is_alive() for thread in self.threads):
                for group in self.groups.values():
                    for _,detector in group:
                        if hasattr(detector,'close'): detector.close()
            elif getattr(self,'restart_requested',False):
                self.restart_requested=False
                self.had_error=True
                LOG.error('A capture worker did not stop; refusing to open a duplicate camera during reload')
        return 1 if self.had_error and (self.max_frames or not getattr(self,'restart_requested',False)) else 0


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default='config/local.yaml' if Path('config/local.yaml').exists() else 'config/vision.yaml')
    parser.add_argument('--check',action='store_true',help='Validate configuration and load backends without cameras or networking')
    parser.add_argument('--no-nt',action='store_true')
    parser.add_argument('--headless','--no-dashboard',dest='no_dashboard',action='store_true',help='Run without browser UI/preview')
    parser.add_argument('--stdout-json',action='store_true')
    parser.add_argument('--max-frames',type=int,default=0)
    args=parser.parse_args(argv)
    if args.max_frames<0: parser.error('--max-frames must be nonnegative')
    logging.basicConfig(level=logging.INFO,format='%(levelname)s %(message)s')
    try:
        if args.check:
            validate_runtime(load_config(args.config))
            print('Configuration and detector initialization OK')
            return 0
        while True:
            config=load_config(args.config)
            if args.no_nt: config['networktables']['enabled']=False
            if args.no_dashboard: config['dashboard']['enabled']=False
            runtime=Runtime(config,stdout=args.stdout_json,max_frames=args.max_frames,config_path=args.config)
            for signum in (signal.SIGINT,signal.SIGTERM): signal.signal(signum,lambda *_:runtime.stop.set())
            result=runtime.run()
            if not runtime.restart_requested: return result
    except (ValueError,OSError,RuntimeError,ImportError) as exc:
        LOG.error('%s',exc)
        return 1


if __name__=='__main__':
    raise SystemExit(main())
