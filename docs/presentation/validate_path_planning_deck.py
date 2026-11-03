#!/usr/bin/env python3
"""Render/check the new deck only; requires playwright in the render environment."""
from pathlib import Path
import argparse,json,math,hashlib
from PIL import Image,ImageDraw
from playwright.sync_api import sync_playwright

HERE=Path(__file__).resolve().parent
NAME='path_planning_seminar_20261012'
PNG=HERE/'render_path_planning_20261012_png'
PNG.mkdir(exist_ok=True)
parser=argparse.ArgumentParser()
parser.add_argument('--pdf',action='store_true',help='Convert only after the presentation content is approved.')
parser.add_argument('--browser-executable',help='Reuse an existing local Chromium binary for rendering.')
args=parser.parse_args()
pdf_path=HERE/(NAME+'.pdf')
pdf_before=hashlib.sha256(pdf_path.read_bytes()).hexdigest() if pdf_path.exists() else None
issues=[];bounds=[];checks={}
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True,args=['--no-sandbox'],**({'executable_path':args.browser_executable} if args.browser_executable else {}))
    page=browser.new_page(viewport={'width':1600,'height':900},device_scale_factor=1)
    page.on('pageerror',lambda error:issues.append(str(error)))
    for i in range(1,14):
        page.goto((HERE/'render_path_planning_20261012_html'/f'slide_{i:02d}.html').as_uri(),wait_until='load')
        page.evaluate('document.fonts.ready')
        row=page.evaluate('''() => {
          const body=document.querySelector('.body'), slide=document.querySelector('.slide');
          const footer=document.querySelector('.footer');
          const base=slide.getBoundingClientRect();
          const children=body?[...body.children].map(e=>e.getBoundingClientRect()):[];
          const out=[...slide.querySelectorAll('h3,p,td,th,.title,.sub,.statement')].filter(e=>e.scrollWidth>e.clientWidth+2).map(e=>e.textContent.slice(0,60));
          return {overflowText:out,bodyScroll:body?body.scrollHeight:0,bodyHeight:body?body.clientHeight:0,
            contentBottom:children.length?Math.max(...children.map(r=>r.bottom)):0,
            footerTop:footer?footer.getBoundingClientRect().top:900,slideWidth:base.width,slideHeight:base.height,
            embeddedFont:document.fonts.check('18px DeckKorean')};
        }''')
        row['slide']=i;bounds.append(row)
        if row['overflowText'] or row['bodyScroll']>row['bodyHeight']+2 or row['contentBottom']>row['footerTop']-3:
            issues.append(f'slide{i}: content overflow {row}')
        page.screenshot(path=str(PNG/f'slide_{i:02d}.png'))
    page.goto((HERE/(NAME+'.html')).as_uri(),wait_until='load')
    checks['slide_count']=page.locator('.slide').count()==13
    checks['embedded_video_duration']=page.evaluate('''async()=>{const v=document.querySelector('video');if(!Number.isFinite(v.duration))await new Promise((ok,no)=>{v.addEventListener('loadedmetadata',ok,{once:true});setTimeout(()=>no(Error('Video metadata timeout')),15000)});return Math.abs(v.duration-131.167)<.02}''')
    page.keyboard.press('ArrowRight')
    checks['arrow_navigation']=page.locator('.slide.active').get_attribute('id')=='slide-2'
    page.keyboard.press('End')
    checks['end_main_not_appendix']=page.locator('.slide.active').get_attribute('id')=='slide-8'
    page.keyboard.press('a')
    checks['appendix_navigation']=page.locator('.slide.active').get_attribute('id')=='slide-9'
    page.keyboard.press('n')
    checks['notes_toggle']=page.locator('#notes').evaluate('e=>e.classList.contains("open")')
    page.keyboard.press('n')
    checks['main_count']=page.locator('.slide:not([data-appendix="true"])').count()==8
    checks['own_voice']=not any(word in page.locator('.deck').inner_text()+page.evaluate('NOTES.join(" ")') for word in ('교수','피드백','녹취','녹음','설명 위치'))
    checks['no_equations']=page.locator('.deck .formula').count()==0 and not any(word in page.locator('.deck').text_content() for word in ('Δs','cos(','sin(','0.45×','5² ='))
    checks['minimal_navy_cover']=page.locator('.cover-title').inner_text()=='종합설계' and page.locator('.cover-project').inner_text()=='경로설정' and page.locator('.cover').evaluate('e=>getComputedStyle(e).backgroundColor')=='rgb(21, 38, 61)'
    checks['matplotlib_plots_loaded']=page.locator('img.plot').count()==2 and page.locator('img.plot').evaluate_all('es=>es.every(e=>e.complete && e.naturalWidth>0 && e.src.startsWith("data:image/png"))')
    checks['presentation_date']=page.locator('.cover-name').inner_text().endswith('2026.10.16') and all('2026.10.16' in t for t in page.locator('.footer').all_text_contents())
    checks['numbering_starts_at_one']=page.locator('#slide-2 .num').inner_text()=='01'
    checks['appendix_labels']=all(''.join(t.split())==f'부록{i}' for i,t in enumerate(page.locator('.appendix-num').all_text_contents(),1)) and page.locator('.appendix-num').count()==5
    checks['bold_large_numbers']=page.locator('.num').evaluate_all('es=>es.every(e=>parseFloat(getComputedStyle(e).fontSize)>=48 && parseInt(getComputedStyle(e).fontWeight)>=700)')
    checks['single_key_color']=page.locator('#slide-3 .accent').evaluate('e=>getComputedStyle(e).color')=='rgb(36, 95, 166)'
    checks['calm_card_design']=page.locator('.box').evaluate_all('es=>es.every(e=>getComputedStyle(e).backgroundColor==="rgba(0, 0, 0, 0)" && getComputedStyle(e).borderLeftWidth==="0px")')
    checks['embedded_noto_fonts']=page.evaluate('Array.from(document.styleSheets[0].cssRules).filter(r=>r.cssText.startsWith("@font-face")).length===2 && document.fonts.check("18px DeckKorean")')
    checks['plain_main_terms']=not any(word in page.locator('.slide').evaluate_all('es=>es.slice(0,8).map(e=>e.textContent).join(" ")') for word in ('odom','yaw','velocity','horizon','Depth','p95','pose','pruning','primitive','mesh'))
    page.evaluate('index=6;update();clip(7,8)')
    page.wait_for_function('document.querySelector("video").currentTime>=8 && document.querySelector("video").paused',timeout=15000)
    checks['clip_stops']=page.evaluate('document.querySelector("video").paused')
    page.keyboard.press('ArrowRight')
    checks['leaving_slide_pauses_video']=page.evaluate('document.querySelector("video").paused')
    page.set_viewport_size({'width':1280,'height':720});page.evaluate('index=5;update();fit()')
    checks['fits_1280x720']=page.locator('.slide.active').evaluate('e=>{let r=e.getBoundingClientRect();return r.left>=0&&r.top>=0&&r.right<=innerWidth&&r.bottom<=innerHeight}')
    page.screenshot(path=str(HERE/'path_planning_live_preview_20261012.png'))
    page.evaluate('''() => {const v=document.querySelector('video');const img=document.createElement('img');img.src=v.poster;img.style.cssText='width:100%;height:515px;object-fit:contain;background:#071a68';v.replaceWith(img)}''')
    if args.pdf:
        page.pdf(path=str(pdf_path),width='1600px',height='900px',print_background=True,prefer_css_page_size=True)
    browser.close()

sheet=Image.new('RGB',(1000,math.ceil(8/2)*304+40),'#dfe3ea');draw=ImageDraw.Draw(sheet)
draw.text((16,12),'2026.10.16 / MAIN 8 SLIDES',(7,26,104))
for i in range(8):
    x=10+(i%2)*500;y=40+(i//2)*304
    with Image.open(PNG/f'slide_{i+1:02d}.png') as im:sheet.paste(im.resize((480,270)),(x,y))
    draw.text((x+6,y+278),f'{i+1:02d}',(7,26,104))
sheet.save(HERE/'overview_path_planning_20261012.jpg',quality=92)
pdf_after=hashlib.sha256(pdf_path.read_bytes()).hexdigest() if pdf_path.exists() else None
if not args.pdf:checks['pdf_not_modified']=pdf_before==pdf_after
result=dict(passed=not issues and all(checks.values()),checks=checks,issues=issues,layout=bounds,
            screenshots=13,pdf_generated=args.pdf,pdf=str(pdf_path) if args.pdf else None)
(HERE/'path_planning_browser_check_20261012.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:result[k] for k in ('passed','checks','issues')},ensure_ascii=False))
raise SystemExit(0 if result['passed'] else 1)
