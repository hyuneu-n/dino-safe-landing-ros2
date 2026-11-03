#!/usr/bin/env python3
"""Export the existing approved HTML pages at 4K; assemble an image-based PPTX."""
from pathlib import Path
import argparse,json,re,hashlib,zipfile
from PIL import Image
from playwright.sync_api import sync_playwright
from pptx import Presentation
from pptx.util import Inches

HERE=Path(__file__).resolve().parent
OUT=HERE/'path_planning_20261016_4k'
OUT.mkdir(exist_ok=True)
ROOT=HERE.parents[1]
VIDEO=ROOT/'artifacts/metropolis_rollout_video_20261012/metropolis_planning_evidence.mp4'
parser=argparse.ArgumentParser()
parser.add_argument('--browser-executable',required=True)
args=parser.parse_args()
pdf=HERE/'path_planning_seminar_20261012.pdf'
if not pdf.exists() and (HERE/'종합설계_서현은_261016.pdf').exists():pdf=HERE/'종합설계_서현은_261016.pdf'
pdf_hash=hashlib.sha256(pdf.read_bytes()).hexdigest() if pdf.exists() else None
records=[];video_frame=None
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True,executable_path=args.browser_executable,args=['--no-sandbox'])
    page=browser.new_page(viewport={'width':1600,'height':900},device_scale_factor=2.4)
    for i in range(1,14):
        page.goto((HERE/'render_path_planning_20261012_html'/f'slide_{i:02d}.html').as_uri(),wait_until='load')
        page.evaluate('document.fonts.ready')
        page.locator('img').evaluate_all('es=>Promise.all(es.map(e=>e.decode()))')
        path=OUT/f'slide_{i:02d}.png'
        page.screenshot(path=str(path),type='png')
        with Image.open(path) as im:assert im.size==(3840,2160),(i,im.size)
        label='표지' if i==1 else f'본문 {i-1:02d}' if i<=8 else f'부록 {i-8}'
        records.append(dict(page=i,label=label,file=path.name,size=[3840,2160],sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        if i==7:
            video_frame=page.locator('.video-poster').evaluate('''e=>{const r=e.getBoundingClientRect();const s=Math.min(r.width/e.naturalWidth,r.height/e.naturalHeight);const w=e.naturalWidth*s,h=e.naturalHeight*s;return{x:r.x+(r.width-w)/2,y:r.y+(r.height-h)/2,width:w,height:h}}''')
    browser.close()
assert (hashlib.sha256(pdf.read_bytes()).hexdigest() if pdf.exists() else None)==pdf_hash
deck=Presentation();deck.slide_width=Inches(16);deck.slide_height=Inches(9)
source=(HERE/'speaker_notes_path_planning_20261012.md').read_text()
headings=list(re.finditer(r'^##\s+\d+\.\s+.+$',source,re.M))
assert len(headings)==13
for i,row in enumerate(records):
    slide=deck.slides.add_slide(deck.slide_layouts[6])
    slide.shapes.add_picture(str(OUT/row['file']),0,0,width=deck.slide_width,height=deck.slide_height)
    end=headings[i+1].start() if i+1<len(headings) else len(source)
    slide.notes_slide.notes_text_frame.text=source[headings[i].end():end].strip()
deck.core_properties.title='종합설계 · 경로설정 · 2026.10.16'
deck.core_properties.author='서현은'
deck.core_properties.comments='4K PNG 기반 PPTX. 글자는 이미지에 포함되어 직접 편집할 수 없음. 영상 미삽입.'
ppt=HERE/'path_planning_seminar_20261016_4k.pptx';deck.save(ppt)
reloaded=Presentation(ppt);assert len(reloaded.slides)==13
assert all(len(s.shapes)==1 for s in reloaded.slides)
with zipfile.ZipFile(ppt) as z:
    assert len([n for n in z.namelist() if n.startswith('ppt/media/')])==13
    assert z.testzip() is None
archive=HERE/'path_planning_slides_20261016_4k.zip'
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
    for row in records:z.write(OUT/row['file'],row['file'])
cm={k:round(v*.0254,3) for k,v in video_frame.items()}
guide=f'''# 고화질 슬라이드와 영상 삽입 안내

PNG13장: 3840×2160. PPTX: 16:9, 표지·본문7장·부록5장.
PPTX는 이미지 기반이므로 글자를 직접 고칠 수 없다. 각 장의 간단 발표 노트는 포함했다.
최종 PDF·HTML·실험 수치는 변경하지 않았다. 사진·그래프의 원본보다 새로운 세부 묘사를 만든 것은 아니며, HTML 글자·도형을 고해상도로 렌더링했다.

## 영상 넣기

1. PPTX의7번째 슬라이드(본문06, 비행 영상)를 연다.
2. PowerPoint의 ‘삽입 → 비디오 → 이 장치’를 선택한다.
3. 영상: `{VIDEO}`
4. 영상 크기·위치를 아래대로 지정해서 왼쪽 정지 화면 위에 놓는다. 전체 슬라이드 배경 이미지는 지우지 않는다.

| 항목 | cm |
|---|---:|
| 왼쪽 위치 | {cm['x']} |
| 위쪽 위치 | {cm['y']} |
| 너비 | {cm['width']} |
| 높이 | {cm['height']} |

슬라이드 크기는40.64×22.86cm 기준이다. 크기를 바꾸면 영상 위치도 비례해 조정한다.
영상은 PPTX에 아직 삽입하지 않았다. 삽입 후 실제 PowerPoint에서 재생·저장을 확인하고, 전송한 파일에도 영상이 포함되는지 확인한다.
원본 MP4는 약42MB이므로 영상 삽입 뒤 첨부 용량이 커질 수 있다. 필요한 경우 클라우드 링크로 공유한다.
'''
(OUT/'영상_삽입_안내.md').write_text(guide,encoding='utf-8')
manifest=dict(passed=True,pages=13,png_size=[3840,2160],pptx=str(ppt),zip=str(archive),
              video_embedded=False,video_page=7,video_rectangle_cm=cm,pdf_unchanged=True,pdf_present=pdf_hash is not None,pdf_path=str(pdf),records=records)
(OUT/'export_check.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:manifest[k] for k in ('passed','pages','png_size','pptx','zip','video_embedded','pdf_unchanged')},ensure_ascii=False))
