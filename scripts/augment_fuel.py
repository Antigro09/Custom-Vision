#!/usr/bin/env python3
"""Train-only copy/paste augmentation. No synthetic depth, calibration, or validation labels."""
import json
from pathlib import Path
import random
import shutil
import cv2
import numpy as np
import yaml

from prepare_public_fuel import OUTPUT, ROOT, labels

SEED = 1086
BACKGROUND_IDS = [1, 2, 4, 5, 8, 9, 12, 17, 24]
CENTER_IDS = [1, 2, 4, 5, 7, 8, 9, 11, 12, 13, 16, 17, 18, 19, 21, 22, 24, 25, 49]
W, H = 800,600


def source_items(source):
    cutouts, backgrounds = [], []
    for i in CENTER_IDS:
        im = cv2.imread(str(source/f'images/train/{i}.jpg'))
        rows = labels((source/f'labels/train/{i}.txt').read_text())
        if im is None or len(rows)!=1:
            raise ValueError("Each copy/paste source must have one annotated training ball")
        h,w = im.shape[:2]
        x,y,bw,bh = rows[0]
        x1,y1,x2,y2 = map(round,((x-bw/2)*w,(y-bh/2)*h,(x+bw/2)*w,(y+bh/2)*h))
        if min(x1,y1,w-x2,h-y2)>=3:
            cutouts.append(im[y1:y2,x1:x2].copy())
        if i in BACKGROUND_IDS:
            # Only use a region entirely outside the annotated ball, including its shadow.
            empty=max((im[:max(0,y1-30)],im[y2+30:]),key=lambda a:a.size)
            if empty.shape[0]>=180:
                backgrounds.append(empty.copy())
    return cutouts,backgrounds


def render(rng, noise, cutouts, backgrounds, count, grouped):
    if rng.random()<.62:
        im=cv2.resize(rng.choice(backgrounds),(W,H),interpolation=cv2.INTER_LINEAR)
        if rng.random()<.5:
            im=cv2.flip(im,1)
    else:
        gray=noise.normal(rng.randint(42,160),rng.uniform(2,18),(H,W,1)).clip(0,255).astype(np.uint8)
        im=np.repeat(gray,3,axis=2)
    # Rectangular field tape, flat targets and floor clutter should not win by colour alone.
    for _ in range(rng.randint(1,3)):
        color=rng.choice(((21,209,245),(12,225,255),(30,35,199),(228,199,40),(207,215,207)))
        x,y=rng.randint(40,W-40),rng.randint(40,H-40)
        r=rng.randint(14,72)
        kind=rng.randrange(4)
        if kind==0:
            cv2.rectangle(im,(x-r,y-r),(x+r,y+r),color,-1)
        elif kind==1:
            cv2.ellipse(im,(x,y),(r,rng.randint(7,r)),rng.randint(0,180),0,360,color,-1,cv2.LINE_AA)
        elif kind==2:
            cv2.line(im,(0,y),(W,y+r),color,rng.randint(6,38))
        else:
            cv2.circle(im,(x,y),r,color,rng.randint(3,10))
    balls=[]
    size=rng.uniform(.82,1.26)
    for _ in range(count):
        for _ in range(65):
            if not grouped or not balls or rng.random()<.16:
                x,y=rng.uniform(70,W-70),rng.uniform(110,H-70)
            else:
                x0,y0,r0=rng.choice(balls)
                bearing=rng.uniform(-np.pi,np.pi)
                separation=r0*rng.uniform(1.7,2.6)
                x,y=x0+np.cos(bearing)*separation,y0+np.sin(bearing)*separation
            r=round(size*(7+max(0,y-80)*.075))
            if min(x,y,W-x,H-y)>r+2 and all(np.hypot(x-x0,y-y0)>.70*(r+r0) for x0,y0,r0 in balls):
                balls.append((int(x),int(y),r))
                break
    result=[]
    for x,y,r in sorted(balls,key=lambda p:p[1]):
        tile=cv2.resize(rng.choice(cutouts),(2*r,2*r),interpolation=cv2.INTER_AREA)
        if rng.random()<.5:
            tile=cv2.flip(tile,1)
        mask=np.zeros((2*r,2*r),np.uint8)
        cv2.circle(mask,(r,r),max(1,r-1),255,-1,cv2.LINE_AA)
        roi=im[y-r:y+r,x-r:x+r]
        alpha=mask.astype(np.float32)[:,:,None]/255.
        roi[:]=(roi*(1-alpha)+tile*alpha).astype(np.uint8)
        result.append(f"0 {x/W:.7f} {y/H:.7f} {2*r/W:.7f} {2*r/H:.7f}")
    if rng.random()<.4:
        k=rng.choice([3,5,7,9])
        im=cv2.blur(im,(k,1))
    im=cv2.convertScaleAbs(im,alpha=rng.uniform(.74,1.15),beta=rng.randint(-6,9))
    return im,result


def main():
    rng,noise=random.Random(SEED),np.random.default_rng(SEED)
    target=ROOT/'data/augmented-fuel'
    meta=json.loads((OUTPUT/'audit.json').read_text())
    assert set(BACKGROUND_IDS+ CENTER_IDS)<=set(row['id'] for row in meta['photos'] if row['split']=='train')
    for folder in ['labels','images']:
        for split in ('train','val'):
            dst=target/folder/split
            dst.mkdir(parents=True,exist_ok=True)
            for f in (OUTPUT/folder/split).glob('*'):
                if f.is_file():
                    shutil.copyfile(f,dst/f.name)
    cutouts,backgrounds=source_items(OUTPUT)
    rows=(OUTPUT/'train.txt').read_text().splitlines()
    synthetic=[]
    for i in range(144):
        count=0 if i%4==0 else rng.randint(1,11)
        im,boxes=render(rng,noise,cutouts,backgrounds,count,grouped=i%4!=1)
        key=f"synthetic-{i:03d}"
        path=f"./images/train/{key}.jpg"
        if not cv2.imwrite(str(target/path),im,[cv2.IMWRITE_JPEG_QUALITY,rng.randint(68,95)]):
            raise RuntimeError(path)
        (target/'labels/train'/f"{key}.txt").write_text("\n".join(boxes))
        synthetic.append(dict(id=key,boxes=len(boxes),synthetic=True))
        rows.append(path)
    (target/'train.txt').write_text("\n".join(rows)+"\n")
    shutil.copyfile(OUTPUT/'val.txt',target/'val.txt')
    (target/'fuel.yaml').write_text(yaml.safe_dump(dict(path=str(target.resolve()),names={0:'fuel'},train='train.txt',val='val.txt')))
    meta.update(synthetic=synthetic,seed=SEED)
    (target/'audit.json').write_text(json.dumps(meta,indent=2)+"\n")
    print(len(rows),"training images including",len(synthetic),"synthetic, unchanged public validation.")


if __name__=='__main__':
    main()
