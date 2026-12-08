# Headless check of chair_console.html with fake boards: pip install playwright && playwright install chromium; python chairtest.py
# (build both consoles first). Needs the prototype-fw layout: base_linkage/web/ (both consoles) next to STEM_V3/web/.
import asyncio, sys
from playwright.async_api import async_playwright
import pathlib
ROOT = pathlib.Path(__file__).resolve().parents[2].as_uri()  # prototype-fw/

def frames_of(sent, module=None):
    out = []
    for b in sent:
        if len(b) >= 5 and b[0] == 0x54 and b[1] == 0x4F:
            if module is None or b[3] == module: out.append((b[3], b[4]))
    return out

async def main():
    fails = []
    def check(cond, what):
        print(('PASS ' if cond else 'FAIL ') + what)
        if not cond: fails.append(what)
    async with async_playwright() as pw:
        br = await pw.chromium.launch(args=['--use-gl=swiftshader', '--enable-unsafe-swiftshader', '--allow-file-access-from-files'])
        pg = await br.new_page(viewport={'width': 1800, 'height': 1000})
        errs = []
        pg.on('pageerror', lambda e: errs.append(str(e)))
        pg.on('console', lambda m: errs.append('console: ' + m.text) if m.type == 'error' else None)
        # standalone pages unchanged: their own Connect buttons
        for path, btn in [('/base_linkage/web/base_console.html', 'connectUsbBtn'), ('/STEM_V3/web/stem_console.html', 'connectUsbBtn')]:
            p2 = await br.new_page(); e2 = []
            p2.on('pageerror', lambda e: e2.append(str(e)))
            await p2.goto(ROOT + path); await p2.wait_for_timeout(4000)
            vis = await p2.evaluate(f"!document.getElementById('{btn}').hidden")
            check(vis and not e2, f'standalone {path}: Connect shown, no errors {e2}')
            await p2.close()

        await pg.goto(ROOT + '/base_linkage/web/chair_console.html')
        await pg.wait_for_function('window.__chair && Object.values(window.__chair.ready()).every(Boolean)', timeout=90000)
        check(True, 'both consoles loaded hosted and said ready')
        check(await pg.evaluate("!document.getElementById('panel').hidden"), 'the Chair panel is the default view')
        await pg.click('#tabs button[data-view=split]')  # the consoles themselves for the routing checks
        hidden = await pg.evaluate("[...document.querySelectorAll('iframe')].map(f => f.contentDocument ? f.contentDocument.getElementById('connectUsbBtn').hidden : 'x')")
        check(hidden == [True, True], f'hosted consoles hide their Connect buttons {hidden}')

        # two boards: base (8) and STEM (7)
        await pg.evaluate("window.B = __chair.fakeBoard('base-board', [8]); window.S = __chair.fakeBoard('stem-board', [7]);")
        await pg.wait_for_function("Object.keys(__chair.route()).length === 2", timeout=20000)
        await pg.wait_for_function("B.sent.some(b => b[3] === 8 && b[4] === 0x18) && S.sent.some(b => b[3] === 7 && b[4] === 0x10)", timeout=20000)
        # device -> console path: an ERROR reply injected on each board shows up only in its console
        mk = "(m, text) => { const p = [0x15, 0, 0, 0, 0, ...new TextEncoder().encode(text)]; const f = __chair.buildFrame(0x82, new Uint8Array(p), m); return Array.from(f); }"
        await pg.evaluate(f"S.inject(({mk})(7, 'seat-marker-xyz')); B.inject(({mk})(8, 'base-marker-xyz'))")
        await pg.wait_for_function("document.getElementById('fSeat').contentDocument.body.innerText.includes('seat-marker-xyz') && document.getElementById('fBase').contentDocument.body.innerText.includes('base-marker-xyz')", timeout=20000)
        cross = await pg.evaluate("document.getElementById('fSeat').contentDocument.body.innerText.includes('base-marker-xyz') || document.getElementById('fBase').contentDocument.body.innerText.includes('seat-marker-xyz')")
        check(not cross, 'board replies reach only their own console')
        r = await pg.evaluate('__chair.route()')
        check(r == {'7': 'stem-board', '8': 'base-board'}, f'routing {r}')
        bsent = await pg.evaluate('B.sent'); ssent = await pg.evaluate('S.sent')
        bf, sf = frames_of(bsent), frames_of(ssent)
        check((8, 0x10) in bf and (8, 0x18) in bf, f'base console connected through its board (GET_INFO, streaming): {bf}')
        check((7, 0x10) in sf, f'seat console connected through its board: {sf}')
        check(not any(m == 7 for m, _ in bf) and not any(m == 8 for m, _ in sf), 'no frame went to the wrong board')
        pills = await pg.evaluate("[pillBase.textContent, pillSeat.textContent]")
        check(pills == ['Base: base-board', 'Seat: stem-board'], f'pills {pills}')

        # STOP ALL from the top bar
        await pg.evaluate('B.sent.length = 0; S.sent.length = 0')
        await pg.click('#stopAll'); await pg.wait_for_timeout(1000)
        bf, sf = frames_of(await pg.evaluate('B.sent')), frames_of(await pg.evaluate('S.sent'))
        check((8, 0x12) in bf and (7, 0x15) in sf, f'STOP ALL reaches both: base {bf} seat {sf}')
        # STOP button inside the base console stops the seat too
        await pg.evaluate('B.sent.length = 0; S.sent.length = 0')
        await pg.evaluate("document.getElementById('fBase').contentDocument.getElementById('stopBtn').click()")
        await pg.wait_for_timeout(1000)
        bf, sf = frames_of(await pg.evaluate('B.sent')), frames_of(await pg.evaluate('S.sent'))
        check((8, 0x12) in bf and (7, 0x15) in sf, f'base STOP button stops the seat too: base {bf} seat {sf}')
        # Esc inside the seat console stops the base too
        await pg.evaluate('B.sent.length = 0; S.sent.length = 0')
        await pg.frame_locator('#fSeat').locator('body').press('Escape')
        await pg.wait_for_timeout(1000)
        bf, sf = frames_of(await pg.evaluate('B.sent')), frames_of(await pg.evaluate('S.sent'))
        check((8, 0x12) in bf and (7, 0x15) in sf, f'Esc in the seat console stops the base too: base {bf} seat {sf}')
        # Space in the top page
        await pg.evaluate('B.sent.length = 0; S.sent.length = 0')
        await pg.locator('#bar h1').click(); await pg.keyboard.press(' '); await pg.wait_for_timeout(1000)
        bf, sf = frames_of(await pg.evaluate('B.sent')), frames_of(await pg.evaluate('S.sent'))
        check((8, 0x12) in bf and (7, 0x15) in sf, 'Space on the chair page = STOP ALL')

        # a second base board is refused
        await pg.evaluate("window.B2 = __chair.fakeBoard('base-2', [8])"); await pg.wait_for_function("document.getElementById('msg').textContent.includes('already')", timeout=20000)
        r = await pg.evaluate('__chair.route()'); m = await pg.evaluate("document.getElementById('msg').textContent")
        check(r == {'7': 'stem-board', '8': 'base-board'} and 'already' in m, f'duplicate base board refused: {m}')
        # views
        for v, want in [('base', [False, True]), ('seat', [True, False]), ('split', [False, False])]:
            await pg.click(f'#tabs button[data-view={v}]')
            h = await pg.evaluate("[fBase.hidden, fSeat.hidden]")
            check(h == want, f'view {v} {h}')
        await pg.screenshot(path='/home/claude/cc/chair_split.png')
        # disconnect all: consoles go offline
        await pg.click('#disconnect'); await pg.wait_for_function("Object.keys(__chair.route()).length === 0", timeout=20000)
        r = await pg.evaluate('__chair.route()')
        basestat = await pg.evaluate("document.getElementById('fBase').contentDocument.getElementById('stopBtn').disabled")
        check(r == {} and basestat, f'disconnect all: routes {r}, base STOP disabled {basestat}')

        # one combined board running both modules
        await pg.evaluate("window.C = __chair.fakeBoard('chair-board', [7, 8])")
        await pg.wait_for_function("Object.keys(__chair.route()).length === 2 && C.sent.some(b => b[3] === 8 && b[4] === 0x10) && C.sent.some(b => b[3] === 7 && b[4] === 0x10)", timeout=20000)
        r = await pg.evaluate('__chair.route()'); cf = frames_of(await pg.evaluate('C.sent'))
        check(r == {'7': 'chair-board', '8': 'chair-board'} and (7, 0x10) in cf and (8, 0x10) in cf, f'combined board serves both: {r}')
        await pg.evaluate('C.sent.length = 0'); await pg.click('#stopAll'); await pg.wait_for_timeout(1000)
        cf = frames_of(await pg.evaluate('C.sent'))
        check((8, 0x12) in cf and (7, 0x15) in cf, f'STOP ALL on the combined board: {cf}')
        await pg.screenshot(path='/home/claude/cc/chair_combined.png')
        check(not errs, f'no page errors {errs[:5]}')
        await br.close()
    print('FAILED:' if fails else 'ALL PASS', fails)
    sys.exit(1 if fails else 0)
asyncio.run(main())
