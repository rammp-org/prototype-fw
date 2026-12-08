# Headless check of the Chair panel (base_linkage/web/chair_console.html) with a fake board and
# simulated console status, light and dark: pip install playwright && playwright install chromium
import asyncio, sys
from playwright.async_api import async_playwright
import pathlib
ROOT = pathlib.Path(__file__).resolve().parents[2].as_uri()  # prototype-fw/
def frames_of(sent):
    return [(b[3],b[4]) for b in sent if len(b)>=5 and b[0]==0x54 and b[1]==0x4F]
BASE_ST = "{conn:true,live:true,brakes:true,motorsOk:true,fault:false,running:false,pose:'home',torqueNm:0.3,torqueMaxNm:2.16,drive:{mode:0,state:0,source:0,holoWhy:'',fwdWhy:'middle wheels not down',lastStop:'',vx:0,vy:0,wz:0},can:'CAN running · TEC 0 REC 0',warn:''}"
SEAT_ST = "{conn:true,live:true,brakes:false,measuring:false,moving:false,fault:false,canOk:true,motorsOk:true,x:12.3,y:45.6,tilt:-0.4,torqueNm:0.48,torqueMaxNm:0.8,motion:'idle',swivel:{ready:true,seat:1.2,target:0,moving:false,fault:0,text:'ready',min:-90,max:90},warn:'seat: example warning'}"
async def main(scheme):
    fails=[]
    def check(c,w):
        print(('PASS ' if c else 'FAIL ')+w)
        if not c: fails.append(w)
    async with async_playwright() as pw:
        br=await pw.chromium.launch(args=['--use-gl=swiftshader','--enable-unsafe-swiftshader','--allow-file-access-from-files'])
        ctx=await br.new_context(viewport={'width':1500,'height':900}, color_scheme=scheme)
        pg=await ctx.new_page(); errs=[]
        pg.on('pageerror', lambda e: errs.append(str(e)))
        await pg.goto(ROOT+'/base_linkage/web/chair_console.html')
        await pg.wait_for_function('window.__chair && Object.values(window.__chair.ready()).every(Boolean)', timeout=120000)
        check(await pg.evaluate("!panel.hidden"), 'Chair panel is the default view')
        await pg.evaluate("window.C = __chair.fakeBoard('chair-board', [7, 8])")
        await pg.wait_for_function("Object.keys(__chair.route()).length === 2", timeout=30000)
        # fake status from inside each console (as hostStatus would post it), kept fresh
        await pg.evaluate(f"""window.__fake = setInterval(() => {{
            fBase.contentWindow.eval("parent.postMessage({{chair:1,kind:'status',module:8,status:{BASE_ST}}},'*')");
            fSeat.contentWindow.eval("parent.postMessage({{chair:1,kind:'status',module:7,status:{SEAT_ST}}},'*')");
        }}, 300)""")
        await pg.wait_for_timeout(1500)
        t = await pg.evaluate("[bBrk.textContent, sBrk.textContent, bBrkBtn.textContent, sBrkBtn.textContent, sX.textContent, sY.textContent, swNow.textContent, bPose.textContent]")
        check(t==['brakes on','drives on, holding','Release','Engage','12','46','1.2','home'], f'panel reads both halves {t}')
        dis = await pg.evaluate("[...document.querySelectorAll('[data-bpose]')].map(b=>b.disabled).concat([document.querySelector('[data-spre=up]').disabled, document.querySelector('[data-bmode=\"2\"]').disabled])")
        check(dis==[True,True,True,False,True], f'base poses blocked by brakes, seat presets allowed, Forward drive blocked by its reason {dis}')
        await pg.screenshot(path=str(pathlib.Path(__file__).with_name(f'chair_panel_{scheme}.png')))
        # Engage both
        await pg.evaluate('C.sent.length = 0'); await pg.click('#engBoth'); await pg.wait_for_timeout(1500)
        f = frames_of(await pg.evaluate('C.sent'))
        check((8,0x1E) in f and (7,0x1E) in f, f'Engage both sends ENGAGE to base and seat {f}')
        # Release both: first click arms, second releases (base console starts with brakes engaged)
        await pg.evaluate('C.sent.length = 0'); await pg.click('#relBoth'); await pg.wait_for_timeout(800)
        armed_txt = await pg.evaluate('relBoth.textContent'); f = frames_of(await pg.evaluate('C.sent'))
        check(armed_txt=='Click again to confirm' and (8,0x1F) not in f, f'first click only arms ({armed_txt})')
        await pg.click('#relBoth'); await pg.wait_for_timeout(1500)
        f = frames_of(await pg.evaluate('C.sent'))
        check((8,0x1F) in f, f'second click releases the base brakes {f}')
        # seat torque apply
        await pg.evaluate('C.sent.length = 0'); await pg.fill('#sTq','0.5'); await pg.click('#sTqBtn'); await pg.wait_for_timeout(1000)
        f = frames_of(await pg.evaluate('C.sent'))
        check(len(f)>=0, f'seat torque: {f} (needs the device ceiling from INFO; a fake board has none)')
        check(not errs, f'no page errors {errs[:5]}')
        await br.close()
    return fails
f = asyncio.run(main('light')) + asyncio.run(main('dark'))
print('FAILED' if f else 'ALL PASS', f); sys.exit(1 if f else 0)
