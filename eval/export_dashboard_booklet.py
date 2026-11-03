"""Arrange only audited native live captures; preserve originals and crop metadata."""
import argparse
import hashlib
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[1]
FONT=ROOT/'dashboard/fonts/NotoSansKR.ttf'
SIZE=(3160,1000)
BG='#0a1220';FG='#edf2f7';MUTED='#a4b4c6'


def main():
    ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);args=ap.parse_args();run=args.run.resolve()
    summary=json.loads((run/'validation_summary.json').read_text())
    report=json.loads((run/'live_browser_report.json').read_text())
    if not summary.get('passed') or not report.get('passed') or not report.get('recording'):
        raise SystemExit('Requires a fully audited real recording run; no empty/synthetic success panels')
    destination=run.parent/'booklet';destination.mkdir(exist_ok=True)
    frames=report['frames']
    for key in ('flight_paths','campus_approach','campus_landed'):
        if not Path(frames[key]['path']).is_file():raise SystemExit('Missing native frame '+key)
    metadata=dict(run=run.name,world_sha256=frames['flight_paths']['route_world_sha256'],
        panel_size=list(SIZE),aspect_ratio=3.16,scope='Layout composition of actual captured images only. Spatial resizing/cropping disclosed; no generated objects or reconstructed trajectories.',panels=[])
    font=ImageFont.truetype(str(FONT),30);small=ImageFont.truetype(str(FONT),22)
    def place(canvas,source,box,crop=None):
        source=Path(source);original=Image.open(source).convert('RGB')
        cropped=original.crop(crop) if crop else original
        scale=min((box[2]-box[0])/cropped.width,(box[3]-box[1])/cropped.height)
        resized=cropped.resize((round(cropped.width*scale),round(cropped.height*scale)),getattr(Image, 'Resampling', Image).LANCZOS)
        x=box[0]+((box[2]-box[0])-resized.width)//2;y=box[1]+((box[3]-box[1])-resized.height)//2
        canvas.paste(resized,(x,y))
        return dict(source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_size=list(original.size),
                    crop=list(crop) if crop else None,placed_box=[x,y,x+resized.width,y+resized.height],spatial_scale=scale)
    # First panel: native camera, full A* overview, native enlarged local planning map.
    canvas=Image.new('RGB',SIZE,BG);draw=ImageDraw.Draw(canvas)
    draw.text((26,12),'실제 도시에서 비행하며 전체 경로와 주변 예측을 함께 확인',font=font,fill=FG)
    src=frames['flight_paths'];components=[]
    components.append(place(canvas,src['chase']['png'],(20,75,1570,955)))
    components.append(place(canvas,src['path'],(1590,65,3140,425),(15,80,953,515)))
    components.append(place(canvas,src['path'],(1590,440,3140,955),(15,515,953,985)))
    draw.text((40,957),'Gazebo 실제 카메라',font=small,fill=MUTED)
    draw.text((1610,957),'점선 A* · 파랑 실제 이동 · 노랑/초록 예측 · 분홍 다음 명령',font=small,fill=MUTED)
    name='booklet_01_flight_and_paths.png';canvas.save(destination/name)
    metadata['panels'].append(dict(file=str((destination/name).resolve()),caption='실제 도시의 전체 경로와 주변 예측',frame_key='flight_paths',wall=src['wall'],position=src['position'],components=components))
    # Second panel: two genuine timestamps of the same audited school mission.
    canvas=Image.new('RGB',SIZE,BG);draw=ImageDraw.Draw(canvas)
    draw.text((26,12),'서경대학교 접근부터 착륙 완료까지',font=font,fill=FG);components=[]
    for key,box,title in [('campus_approach',(20,75,1560,955),'학교 접근'),('campus_landed',(1600,75,3140,955),'착륙 완료')]:
        frame=frames[key];components.append(dict(frame_key=key,wall=frame['wall'],position=frame['position'],mission=frame['mission'],**place(canvas,frame['chase']['png'],box)))
        draw.text((box[0]+15,957),title,font=small,fill=MUTED)
    name='booklet_02_campus_approach_landed.png';canvas.save(destination/name)
    metadata['panels'].append(dict(file=str((destination/name).resolve()),caption='서경대학교 접근 및 착륙 완료',components=components))
    for panel in metadata['panels']:
        panel['sha256']=hashlib.sha256(Path(panel['file']).read_bytes()).hexdigest()
    (destination/'image_metadata.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
    (destination/'captions.md').write_text('1. 실제 도시의 전체 경로와 주변 예측\n2. 서경대학교 접근 및 착륙 완료\n\n원본: '+str(run/'source_frames')+'\n동일 실제 비행의 서로 다른 시점이며 배치용 PNG는 원본의 크기 조정·크롭 합성이다. 원본 센서/브라우저 화면과 대응 좌표는 image_metadata.json에 기록했다.\n')
    print(json.dumps({'panels':[p['file'] for p in metadata['panels']],'size':list(SIZE)},ensure_ascii=False))

if __name__=='__main__':main()
