from playwright.sync_api import sync_playwright
from pathlib import Path
import sys
base='http://127.0.0.1:18749/'
with sync_playwright() as driver:
 b=driver.chromium.launch(channel='chrome',headless=True)
 p=b.new_page(viewport={'width':1440,'height':920},locale='zh-CN')
 p.on('pageerror', lambda e:print('ERR',e))
 p.on('console', lambda e:print('WARN',e.text[:200]) if e.type in ('warning','error') else '')
 p.goto(base+'#real')
 p.wait_for_selector('#yam-status', timeout=9000)
 p.wait_for_timeout(1400)
 print(p.locator('body').inner_text()[:580])
 for w,h in [(1440,920),(1280,720),(1024,768),(768,940),(390,844)]:
  p.set_viewport_size({'width':w,'height':h})
  p.wait_for_timeout(220)
  print(w,p.evaluate("""[document.documentElement.scrollWidth,document.documentElement.scrollHeight, ...Array.from(document.querySelectorAll('[data-cam="top"] canvas,.yam-cross')).slice(0,3).map(el=>[el.clientWidth,el.clientHeight,el.parentElement.clientWidth,el.offsetLeft])]"""))
  p.screenshot(path=str(Path(__file__).parent/f'sample-{w}.png'))
 p.set_viewport_size({'width':1440,'height':920})
 if p.locator('canvas:visible').count():
  p.locator('canvas:visible').first.click(position={'x':125,'y':80})
  print(p.locator('#yam-point').inner_text())
  p.screenshot(path=str(Path(__file__).parent/'sample-click.png'))
 p.locator('#yam-connect').click()
 b.close()
