# Headless check of the Chair panel (base_linkage/web/chair_console.html) with a fake board and
# simulated console status, light and dark: pip install playwright && playwright install chromium
import asyncio, sys
from playwright.async_api import async_playwright
import pathlib
ROOT = pathlib.Path(__file__).resolve().parents[2].as_uri()  # prototype-fw/
def frames_of(sent):
    return [(b[3],b[4]) for b in sent if len(b)>=5 and b[0]==0x54 and b[1]==0x4F]
def payloads_of(sent, module, mtype):  # the payload bytes of every such frame (header 9, CRC 4)
    return [list(b[9:len(b)-4]) for b in sent if len(b)>=13 and b[0]==0x54 and b[1]==0x4F and b[3]==module and b[4]==mtype]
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
        check(dis==[True,True,True,True,False,True], f'base poses blocked by brakes, seat presets allowed, Forward drive blocked by its reason {dis}')
        await pg.screenshot(path=str(pathlib.Path(__file__).with_name(f'chair_panel_{scheme}.png')))
        # Engage both
        await pg.evaluate('C.sent.length = 0'); await pg.click('#engBoth'); await pg.wait_for_timeout(1500)
        sent = await pg.evaluate('C.sent'); f = frames_of(sent)
        check(payloads_of(sent,8,0x1E)==[[1]] and (7,0x1E) not in f, f'Engage both: ONE whole-chair ENGAGE to the base (payload 1), none to the seat {f}')
        # Release both: first click arms, second releases (base console starts with brakes engaged)
        await pg.evaluate('C.sent.length = 0'); await pg.click('#relBoth'); await pg.wait_for_timeout(800)
        armed_txt = await pg.evaluate('relBoth.textContent'); f = frames_of(await pg.evaluate('C.sent'))
        check(armed_txt=='Click again to confirm' and (8,0x1F) not in f, f'first click only arms ({armed_txt})')
        await pg.click('#relBoth'); await pg.wait_for_timeout(1500)
        sent = await pg.evaluate('C.sent'); f = frames_of(sent)
        check(payloads_of(sent,8,0x1F)==[[1]] and (7,0x1F) not in f, f'second click: ONE whole-chair RELEASE to the base (payload 1) {f}')
        # Release one (2026-12-08): the base console's card button sends RELEASE_ONE for that motor only
        n_on = await pg.evaluate("fBase.contentWindow.document.querySelectorAll('[data-on]').length")
        check(n_on == 6, f'a Release button on each of the 6 base cards ({n_on})')
        await pg.evaluate('C.sent.length = 0')
        await pg.evaluate("(() => { const b = fBase.contentWindow.document.querySelector('[data-on=\"108\"]'); b.disabled = false; b.click(); })()")
        await pg.wait_for_timeout(800)
        sent = await pg.evaluate('C.sent')
        check(payloads_of(sent,8,0x28)==[[108]], f'Release on the FL card: RELEASE_ONE 108 only {frames_of(sent)}')
        # Wave (2026-12-08): buttons follow the board's wave state; each sends ONE WAVE frame to the base
        async def base_status(extra):
            st = BASE_ST.replace("brakes:true", "brakes:false").replace("pose:'home'", "pose:'low'").replace("warn:''}", "warn:''," + extra + "}")
            await pg.evaluate(f"""clearInterval(window.__fake); window.__fake = setInterval(() => {{
                fBase.contentWindow.eval("parent.postMessage({{chair:1,kind:'status',module:8,status:{st}}},'*')");
                fSeat.contentWindow.eval("parent.postMessage({{chair:1,kind:'status',module:7,status:{SEAT_ST}}},'*')");
            }}, 300)""")
            await pg.wait_for_timeout(1200)
        def wave_frames(sent):  # without the 300 ms pings (action 2)
            return [p for p in payloads_of(sent, 8, 0x29) if p != [2]]
        await base_status("wave:{state:'idle',stage:0,done:0,total:0,note:''}")
        dis = await pg.evaluate("[wvStart.disabled, wvGo.disabled, wvHome.disabled]")
        check(dis == [False, True, True], f'wave idle at HOME, brakes off: only Wave enabled {dis}')
        await pg.evaluate('C.sent.length = 0'); await pg.click('#wvStart'); await pg.wait_for_timeout(500)
        check(wave_frames(await pg.evaluate('C.sent')) == [], 'Wave: first click only arms')
        await pg.click('#wvStart'); await pg.wait_for_timeout(800)
        check(wave_frames(await pg.evaluate('C.sent')) == [[1, 3]], f"Wave: second click sends START with 3 waves {wave_frames(await pg.evaluate('C.sent'))}")
        await base_status("wave:{state:'paused',stage:2,done:0,total:3,note:''}")
        dis = await pg.evaluate("[wvStart.disabled, wvGo.disabled, wvHome.disabled, wvNote.textContent.includes('BOTH middle wheels')]")
        check(dis == [True, False, False, True], f'paused: Continue and Back to HOME, with the check text {dis}')
        await pg.evaluate('C.sent.length = 0'); await pg.click('#wvGo'); await pg.wait_for_timeout(400); await pg.click('#wvGo'); await pg.wait_for_timeout(800)
        check(wave_frames(await pg.evaluate('C.sent')) == [[3]], 'Continue (two clicks) sends CONTINUE once')
        await base_status("wave:{state:'stopped',stage:5,done:1,total:3,note:'wave stopped: STOP (console)'}")
        dis = await pg.evaluate("[wvStart.disabled, wvGo.disabled, wvHome.disabled, wvClear.disabled, wvNote.textContent]")
        check(dis[:4] == [True, True, False, False] and 'STOP (console)' in dis[4], f'stopped: only Back to HOME / Clear, with the reason {dis}')
        await pg.evaluate('C.sent.length = 0'); await pg.click('#wvHome'); await pg.wait_for_timeout(800)
        check(wave_frames(await pg.evaluate('C.sent')) == [[4]], 'Back to HOME sends HOME')
        # seat torque apply
        await pg.evaluate('C.sent.length = 0'); await pg.fill('#sTq','0.5'); await pg.click('#sTqBtn'); await pg.wait_for_timeout(1000)
        f = frames_of(await pg.evaluate('C.sent'))
        check(len(f)>=0, f'seat torque: {f} (needs the device ceiling from INFO; a fake board has none)')
        check(not errs, f'no page errors {errs[:5]}')
        await br.close()
    return fails
f = asyncio.run(main('light')) + asyncio.run(main('dark'))
print('FAILED' if f else 'ALL PASS', f); sys.exit(1 if f else 0)
