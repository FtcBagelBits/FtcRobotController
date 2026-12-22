"""After building, run python3 sim/tests/driver.py. Uses a private Java preferences directory."""
from pathlib import Path
from tempfile import TemporaryDirectory
from subprocess import Popen, PIPE, check_output
import os
import shutil
import csv
from playwright.sync_api import sync_playwright, expect

root = Path(__file__).resolve().parents[1]
jar = root / 'build' / 'bob.jar'

with TemporaryDirectory() as tmp, sync_playwright() as pw:
    out = Path(tmp)
    demo = Path(tmp) / 'practice.bob'
    demo.write_bytes(check_output(['java', '-jar', str(jar), 'demo','C,1,31452,360,270,80,5,140,100,82,65,1,0,12']))
    browser = pw.chromium.launch(executable_path=os.getenv('CHROMIUM') or shutil.which('chromium'))
    errors = []
    for launch in [1, 2]:
        proc = Popen(['java', '-Dbob.bindingsDir='+tmp, '-jar', str(jar), '--no-browser'],
                     stdout=PIPE, text=True)
        try:
            proc.stdout.readline()
            page = browser.new_page(viewport={'width': 1280, 'height': 820})
            page.on('pageerror', lambda e: errors.append(str(e)))
            page.on('dialog', lambda d: d.accept())
            page.set_default_timeout(8000)
            page.goto(proc.stdout.readline().strip())
            page.wait_for_selector('#start:enabled')
            loc = page.locator
            click = page.click
            press = page.keyboard.press
            evaluate = page.evaluate
            def shot_export(suffix):
                with page.expect_download() as download:
                    click('#shotCsv')
                assert download.value.suggested_filename.endswith(suffix)
                with download.value.path().open(newline='') as data:
                    return list(csv.DictReader(data))
            expect(loc('[data-p="R"]')).to_have_class('selected')
            click('[data-p="C"]')
            page.wait_for_selector('#start:enabled')
            expect(loc('#intake')).to_have_attribute('aria-pressed', 'true')
            if launch == 2:
                expect(loc('#keys')).to_contain_text('K')
                press('k')
                expect(loc('#intake')).to_have_attribute('aria-pressed', 'false')
                click('#editKeys')
                expect(loc('#relative')).to_have_value('1')
                expect(loc('[data-pad="6"]')).to_have_value('3')
                click('#defaultKeys')
                click('#saveKeys')
                expect(loc('#keys')).to_contain_text('↑')
                continue
            click('#three')
            assert evaluate("document.querySelector('#pitch').getContext('2d').getTransform().isIdentity")
            page.screenshot(path=str(out/'3d.png'))
            click('#start')
            for key, axis, sign in [('ArrowUp', 0, 1), ('ArrowDown', 0, -1),
                                    ('ArrowLeft', 1, -1), ('ArrowRight', 1, 1), ('w', 0, 1)]:
                page.keyboard.down(key)
                assert float(evaluate('bindings.input()').split(',')[axis]) == sign
                page.keyboard.up(key)
            assert evaluate("bindings.input().endsWith(',1')")
            page.keyboard.down('r')
            assert evaluate("bindings.input().endsWith(',2')")
            page.keyboard.up('r')
            assert evaluate("bindings.input().endsWith(',1')")
            press('i')
            assert evaluate("bindings.input().endsWith(',0')")
            click('#intake')
            # Poll the same synthetic pad twice to ensure a hold toggles only once.
            evaluate("""() => {
              const pad={buttons:Array.from({length:16},(_,i)=>({pressed:i===7}))};
              waitingForRelease=false; bindings.poll(pad);bindings.poll(pad);
            }""")
            expect(loc('#intake')).to_have_attribute('aria-pressed','false')
            press('p')
            click('#three')
            expect(loc('#pitch')).to_have_attribute('width','1200')
            click('#guide')
            click('[data-key="6:0"]')
            press('k')
            page.select_option('#relative','1')
            page.select_option('[data-pad="6"]','3')
            click('#saveKeys')
            expect(loc('#dialog')).not_to_be_visible()
            press('k')
            expect(loc('#intake')).to_have_attribute('aria-pressed','true')
            page.set_input_files('#file',str(demo))
            page.wait_for_selector('#reviewShots:enabled')
            click('#reviewShots')
            assert loc('#pickShot option').count()==evaluate('shots.length')>0
            page.check('#missOnly')
            assert loc('#pickShot option').count()==evaluate('frames.at(-1).balls.missed')>1
            chosen=evaluate('String(shots.find(s=>s.alt).id)')
            page.select_option('#pickShot',chosen)
            expect(loc('#releaseFacts')).to_contain_text('Feed')
            expect(loc('#move')).to_contain_text('Example release shift')
            misses=shot_export('-misses.csv')
            assert len(misses)==loc('#pickShot option').count()
            assert all(row['result'] not in ('Scored','In flight') for row in misses)
            row=next(row for row in misses if row['shot']==chosen)
            assert row['alternative_x_in'] and row['check_z_in']
            scheduled=(int(row['check_frame'])-int(row['release_frame']))*20
            assert scheduled-20 < float(row['flight_ms']) <= scheduled
            assert abs(float(row['check_z_in'])-55) < 1e-6
            assert evaluate('shots.every(b=>scene.point(b,0)[2]===b.height && b.feedMs>0)')
            evaluate("""() => {const el=document.querySelector('#scrub');
                     el.value=el.max*.6;el.dispatchEvent(new Event('input'))}""")
            page.screenshot(path=str(out/'shot-review.png'))
            click('#topView')
            click('#sideView')
            click('#endView')
            page.uncheck('#showAlt')
            expect(loc('#legendAlt')).not_to_be_visible()
            click('#next')
            click('#prev')
            expect(loc('#pickShot')).to_have_value(chosen)
            page.uncheck('#missOnly')
            page.select_option('#pickShot',evaluate("String(shots.find(s=>s.reason==='Scored').id)"))
            expect(loc('#reason')).to_have_text('Scored')
            expect(loc('#overlay')).not_to_be_visible()
            click('#close')
            expect(loc('#timeline')).to_have_value('0')
            assert evaluate('frames.length')==len(demo.read_text().splitlines())-1
            click('#reviewShots')
            page.select_option('#pickShot',chosen)
            click('#jumpRelease')
            expect(loc('#timeline')).to_have_value(row['release_frame'])
            assert evaluate('frames[at].release.id')==int(chosen)
            assert float(row['release_frame_s'])==evaluate('at/50')
            expect(loc('#history button').first).to_contain_text(loc('#position').inner_text())
            click('#back')
            assert evaluate('at')==int(row['release_frame'])-1
            click('#step')
            expect(loc('#timeline')).to_have_value(row['release_frame'])
            click('#latest')
            expect(loc('#step')).to_be_disabled()
            assert evaluate('frames.length')==len(demo.read_text().splitlines())-1
            # Cut immediately after a departure. No invented arrival or correction.
            stop_at=evaluate('shots[0].start')
            short=Path(tmp)/'unfinished.bob'
            short.write_text('\n'.join(demo.read_text().splitlines()[:stop_at+2])+'\n')
            page.set_input_files('#file',str(short))
            expect(loc('#reviewShots')).to_contain_text('· 1')
            click('#reviewShots')
            expect(loc('#reason')).to_have_text('Flight incomplete')
            expect(loc('#overlay')).not_to_be_visible()
            unfinished,=shot_export('-shots.csv')
            assert unfinished['result']=='In flight'
            assert all(not unfinished[k] for k in ('flight_ms','check_frame','check_x_in','alternative_x_in'))
            click('#close')
        finally:
            proc.terminate()
            proc.wait()
            page.close()
    browser.close()
    assert not errors, errors
    print('Driver update passed across two Java launches')
