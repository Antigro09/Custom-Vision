"""No hardware: real correspondences, depth guards, sidecar encoding and pipeline ordering."""
from copy import deepcopy
from types import SimpleNamespace
import threading
import time

import cv2
import numpy as np
import pytest
from custom_vision import app
from custom_vision.object_geometry import ObjectGeometry
from custom_vision.objects import ObjectPipeline
from custom_vision.pickup import CLEAR,BLOCKED,UNKNOWN,DepthWatch,_VpiStereo,compact_frame
from custom_vision.practice import binding,tag_frame
from custom_vision.stereo import Pair

K = dict(width=320,height=240,camera_matrix=[[200.,0.,160.],[0.,200.,120.],[0.,0.,1.]],dist_coeffs=[0.]*5)
MOUNT=dict(translation_m=[.12,.05,.275],rotation_rpy_deg=[0,0,0])
STEREO=dict(format="rectified_sbs_left_first",rectification_verified=True,baseline_m=.1,
            disparity_std_px=.55,depth_floor_std_m=.006,surface_offset_m=0.,min_depth_m=.25,
            max_depth_m=4.,height_tolerance_m=.06,correspondence="yellow_centers",ball_diameter_m=.15)
CAMERA=dict(width=640,height=240,source=0,backend='v4l2',fps=60,stereo=STEREO)
PICKUP=dict(mode="metric",label="fuel",minimum_coverage=.30,
            obstacle_height_m=.21,stop_x_m=1.1,half_width_m=.6)
CFG=dict(camera=CAMERA,robot_to_camera=MOUNT,calibration_data=K,geometry=dict(target_height_m=.075),
         name="intake_objects",type="object",settings={"backend":"hsv"},pickup=PICKUP)
SETTINGS=dict(backend='hsv',label='fuel',hsv_lower=[16,90,75],hsv_upper=[40,255,255],
              min_area_px=45,split_round_blobs=True)
REVS=dict(calibration_revision="cal1",mount_revision="mount1",field_layout_revision=None)


def eyes(points=((160,160),), shift=20, vertical=0, radius=15):
    left=np.zeros((240,320,3),np.uint8)
    right=np.zeros_like(left)
    for x,y in points:
        cv2.circle(left,(x,y),radius,(0,220,250),-1)
        cv2.circle(right,(x-shift,y+vertical),radius,(0,220,250),-1)
    return Pair(left,right,1.)


def geometry():
    g=ObjectGeometry(CFG['geometry'],K,MOUNT)
    g.configure_stereo(CAMERA)
    return g


def payload(eye=None):
    eye=eye or eyes()
    detections=ObjectPipeline(SETTINGS).process(eye.left)
    g=geometry()
    for stamp in (.96,.98,1.):
        frame=g.enrich(detections,eye.left.shape,stamp,pair=Pair(eye.left,eye.right,stamp))
    frame.update(connected=True,boot_id="stereo-test",packet_seq=47,frame_size=[320,240],
                 capture_server_us=1_000_000,time_sync_valid=True,
                 timing=dict(capture_correction_verified=True,capture_correction_uncertainty_ms=.5))
    return frame


def test_touching_uniform_fuel_reciprocal_correspondence_and_frame_transform():
    f=payload(eyes(points=((160,160),(190,160))))
    assert len(f['detections'])==2
    targets=f['objects']['targets']
    assert len(targets)==2
    np.testing.assert_allclose(sorted(t['translation_m'][1] for t in targets),[-.10,.05],atol=.01)
    for target in targets:
        assert target['disparity_px']==pytest.approx(20)
        assert target['translation_m'][0]==pytest.approx(1.12)
        assert target['translation_m'][2]==pytest.approx(.075)
        assert target['track_observations']==3
        assert target['depth_std_m']>=.0375
    wire=compact_frame(f,dict(PICKUP,revision=17,depth=(CLEAR,[(2.,-.2,.30)])))
    assert wire[2:13]==[47,1_000_000,500,17,2,CLEAR,320,240,2,2,1]
    assert len(wire)==13+10+14+3


@pytest.mark.parametrize('shift,vertical,radius',[(0,0,15),(-20,0,15),(18,6,15),(40,0,15),(20,0,6)])
def test_reject_missing_reversed_off_row_and_inconsistent_scale(shift,vertical,radius):
    f=payload(eyes(shift=shift,vertical=vertical,radius=radius))
    assert not f['objects']['valid']


def test_reject_ambiguous_reverse_match_and_mixed_methods():
    p=eyes()
    stereo=geometry().stereo
    centers=[(160.,160.),(161.,160.)]
    assert all(x[0] is None for x in stereo.estimates(p,centers,[[145,145,175,175]]*2))
    with pytest.raises(ValueError,match='offset'):
        geometry().configure_stereo(dict(CAMERA,stereo=dict(STEREO,surface_offset_m=.075)))
    with pytest.raises(ValueError):
        geometry().configure_stereo(dict(CAMERA,stereo=dict(STEREO,ball_diameter_m=None)))


def test_depth_map_dropout_raised_objects_and_too_close():
    watch=DepthWatch(CFG)
    d=np.full((240,320),20,np.float32)
    # Floor at z=0. Use an over-height threshold for a uniform known clear return.
    watch.height=1.
    assert watch.regions(d)==(CLEAR,[])
    d[:,135:155]=0
    watch.coverage=.8
    assert watch.regions(d)[0]==UNKNOWN
    assert watch.regions(np.full_like(d,np.nan))==(UNKNOWN,[])
    d.fill(20.)
    d[120:131,170:181]=91
    assert watch.regions(d)[0]==BLOCKED
    watch.height=.21
    d.fill(25.)
    status,faces=watch.regions(d)
    assert status==BLOCKED and faces and faces[0][0]<1.10
    d.fill(10.)
    status,faces=watch.regions(d)
    assert status==CLEAR and len(faces)==1 and faces[0][0]>1.10


def test_vpi_disparity_units_and_confidence_are_distinct_from_opencv():
    raw=np.array([[640,-32,320]],dtype=np.int16)
    conf=np.array([[65535,65535,0]],dtype=np.uint16)
    result=_VpiStereo.convert(raw,conf,(3,1))
    np.testing.assert_equal(result,[[20,-1,-1]])
    with pytest.raises(RuntimeError):
        _VpiStereo.convert(raw.astype(float),conf,(3,1))
    with pytest.raises(ValueError):
        DepthWatch(dict(CFG,pickup=dict(PICKUP,depth_backend='other')))


def test_freshness_binding_and_unknown_guard_are_independent():
    f=payload()
    capture=compact_frame(f,dict(PICKUP,revision=17))
    assert capture[6:8]==[2,UNKNOWN]
    assert compact_frame(f,dict(PICKUP,revision=17,depth=(CLEAR,[(1,1,.5)]*13)))[7]==BLOCKED
    f['timing']['capture_correction_verified']=False
    assert compact_frame(f,dict(PICKUP,revision=17))[6]==1
    assert compact_frame(f,dict(PICKUP,revision=0))[6]==0
    f['connected']=False
    assert compact_frame(f,dict(PICKUP,revision=17))[6]==-1
    assert len(tag_frame(f,123))==7
    assert binding(CFG,REVS)!=0
    assert binding(CFG,REVS)!=binding(dict(CFG,camera=dict(CAMERA,fps=50)),REVS)
    assert binding(dict(CFG,input_kind="replay"),REVS)==0
    assert binding(dict(CFG,pickup=dict(PICKUP,mode='pixels')),REVS)==0


def test_concurrent_depth_is_joined_for_this_pair_only(monkeypatch):
    data=eyes()
    started=threading.Event()
    detected=threading.Event()
    def observe(pair):
        np.testing.assert_array_equal(pair.right,data.right)
        started.set()
        assert detected.wait(1)
        return BLOCKED,[]
    def detect(image):
        assert started.wait(1)
        detected.set()
        return ObjectPipeline(SETTINGS).process(image)
    detector=SimpleNamespace(geometry=geometry(),process=detect,
                             depth_watch=SimpleNamespace(overlap=True,observe=observe,
                                candidates=[dict(label="robot-sized obstacle")]))
    monkeypatch.setattr(app,'make_detector',lambda *_:detector)
    cap=SimpleNamespace(read=lambda:(True,np.concatenate((data.left,data.right),axis=1)),release=lambda:True)
    monkeypatch.setattr(app,'open_camera',lambda *_:cap)
    runtime=app.Runtime(dict(pipelines=[deepcopy(CFG)],max_frame_age_ms=500,
                        networktables=dict(enabled=False),dashboard=dict(enabled=False)),max_frames=1)
    published=[]
    preview=[]
    runtime.dashboard=SimpleNamespace(update=lambda value, frame: preview.append(value))
    runtime.publisher.publish=published.append
    cap.last_capture_monotonic=time.monotonic()
    runtime.camera_worker(next(iter(runtime.groups.values())))
    assert published[0]['_pickup']['depth']==(BLOCKED,[])
    assert published[0]['objects']['valid']
    assert preview[0]['depth_candidates'] == detector.depth_watch.candidates
    assert not any('candidates' in key for key in published[0])
    assert all(d['label'] == 'fuel' for d in published[0]['detections'])


def test_compact_frame_preserves_hundred_pixel_and_stereo_targets():
    data = payload()
    assert len(data['objects']['targets']) == 1
    target = data['objects']['targets'][0]
    data['objects']['targets'] = [dict(target, track_id=i+1) for i in range(100)]
    data['detections'] = [dict(label="fuel", bbox_xyxy=[i,20,i+8,28], confidence=.85) for i in range(100)]
    frame = compact_frame(data, dict(PICKUP, revision=17))
    assert frame[10:13] == [100, 100, 0]
    assert len(frame) == 13 + 100*(5+7)
    assert frame[-7] == 100


def test_robot_scale_face_is_diagnostic_and_disappears_on_dropout():
    watch = DepthWatch(CFG)
    d = np.zeros((240, 320), np.float32)
    d[40:105, 90:230] = 22  # approximately 63 cm across at 91 cm
    status, discs = watch.regions(d)
    assert status == BLOCKED and len(discs) == 1
    assert len(watch.candidates) == 1
    face = watch.candidates[0]
    assert face["label"] == "robot-sized obstacle" and "track_id" not in face
    assert .60 < face["span_m"] < .66
    assert face["bbox_xyxy"] == [90., 40., 230., 105.]
    assert watch.regions(np.full_like(d, np.nan)) == (UNKNOWN, [])
    assert not watch.candidates
    d.fill(0)
    d[65:110, 145:175] = 22
    status, discs = watch.regions(d)
    assert status == BLOCKED and discs and not watch.candidates
