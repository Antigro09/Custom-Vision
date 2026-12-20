"""Offline labelling must preserve reviewed negatives and detect stale edits."""
from copy import deepcopy
import json

import pytest

from custom_vision.fuel_data import digest, labels
from tools.fuel_review import apply


@pytest.fixture
def capture(tmp_path):
    folder = tmp_path/"session"
    for sub in ("labels","left"):
        (folder/sub).mkdir(parents=True)
    (folder/"session.json").write_text(json.dumps(dict(version=1,session="session",expected=2)))
    rows, changes = [], []
    for i in range(2):
        data = bytes([i, 12, 86])
        (folder/"left"/f"{i:06}.jpg").write_bytes(data)
        rows.append(dict(frame=i,sha256=dict(left=digest(data))))
        changes.append(dict(frame=i,image_sha256=digest(data),before_sha256=None,confirmed_empty=i==1,
                            text="0 0.4 0.5 0.2 0.2\n0 0.54 0.5 0.2 0.19\n" if i==0 else ""))
    index = ("\n".join(map(json.dumps,rows))+"\n").encode()
    (folder/"frames.jsonl").write_bytes(index)
    return tmp_path, dict(version="1086-fuel-review-v1",session="session",
                          index_sha256=digest(index),changes=changes)


def test_import_twice_and_backup(capture):
    root, review = capture
    folder = root/"session/labels"
    assert apply(review,root,dry_run=True)==(2,None)
    assert not list(folder.iterdir())
    assert apply(review,root)==(2,None)
    assert apply(review,root)==(0,None)
    assert len(labels((folder/"000000.txt").read_text()))==2
    empty = folder/"000001.txt"
    assert empty.read_text()==""
    patch = deepcopy(review)
    patch["changes"][1].update(before_sha256=digest(b""),text="0 0.5 0.5 1 1\n",confirmed_empty=False)
    with pytest.raises(ValueError,match="replace"):
        apply(patch,root)
    count, backup = apply(patch,root,replace=True)
    assert count==1 and (backup/empty.name).read_bytes()==b"" and empty.read_bytes()
    with pytest.raises(ValueError,match="changed"):
        apply(review,root,replace=True)


@pytest.mark.parametrize("change",[
    {"confirmed_empty":False},{"image_sha256":"bad"},{"before_sha256":"bad"},
    {"frame":0},{"frame":-1},{"text":"0 0.01 0.02 1 1","confirmed_empty":False},
])
def test_invalid_last_row_doesnt_write_first(capture,change):
    root, review = capture
    review["changes"][1].update(change)
    with pytest.raises(ValueError):
        apply(review,root)
    assert not list((root/"session/labels").iterdir())


def test_rejects_changed_session_or_image(capture):
    root, review = capture
    with pytest.raises(ValueError):
        apply(dict(review,session="../session"),root)
    with pytest.raises(ValueError,match="Session"):
        apply(dict(review,index_sha256="changed"),root)
    (root/"session/left/000001.jpg").write_bytes(b"different")
    with pytest.raises(ValueError,match="Source"):
        apply(review,root)
    assert not list((root/"session/labels").iterdir())
