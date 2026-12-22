"""Optional browser regression. Needs Python Playwright and Chromium. Run after the Java build."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import tempfile
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from playwright.sync_api import sync_playwright, expect
import re

root = Path(__file__).resolve().parents[1]
jar = root / 'build' / 'bob.jar'
prefs = tempfile.TemporaryDirectory()
server = subprocess.Popen(['java', '-Dbob.bindingsDir='+prefs.name, '-Xmx384m', '-jar', str(jar), '--no-browser'],
                          stdout=subprocess.PIPE, text=True)
try:
    print(server.stdout.readline().strip())
    url = server.stdout.readline().strip()
    try:
        urlopen(Request(url.split('#')[0]+'quit', data=b''), timeout=3)
        raise AssertionError('Unauthorized POST accepted')
    except HTTPError as exc:
        assert exc.code == 403
    # An invalid second sample must leave the first tick unconsumed.
    addr, token = url.split('/#')
    def post(route, data):
        request = Request(addr+'/'+route, data=data.encode(), headers={'Origin': addr, 'X-Bob': token})
        with urlopen(request, timeout=5) as result:
            return result.read().decode()
    model = json.loads(post('defaults', ''))
    profile = model['profile']
    assert len(model['obstacles']) == 6
    assert model['autoPath'][0] == [model['startX'], model['startY']]
    assert model['autoPath'][-1] == [-56, -26]
    assert [round(v, 3) for v in model['secondaryPath'][-1]] == [-56, -47]
    left, right, top, bottom = model['loadingZone']
    assert left < -56-9 < right and top < -26-9 < bottom, 'Primary AUTO parks in the drawn zone'
    session = post('new', profile).splitlines()[0]
    batch = session + '\n0\n2\n0,0,0,1024,0\n'
    try:
        post('step', batch + '0,0,0,0,5')
        raise AssertionError('Bad second sample accepted')
    except HTTPError as exc:
        assert exc.code == 400
    samples = post('step', batch + '0,0,0,0,0').splitlines()
    assert [json.loads(row)['tick'] for row in samples] == [1, 2]
    assert [int(row.split(',')[3]) for row in post('tape', session).splitlines()[2:]] == [1024, 0]
    post('drop', session)
    with sync_playwright() as pw, tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        executable = os.getenv('CHROMIUM') or shutil.which('chromium')
        browser = pw.chromium.launch(executable_path=executable)
        page = browser.new_page(viewport={'width': 1440, 'height': 960})
        page.set_default_timeout(10000)
        errors = []
        page.on('pageerror', lambda e: errors.append(str(e)))
        page.on('dialog', lambda d: d.accept())
        page.goto(url)
        page.wait_for_selector('#start:enabled')
        page.screenshot(path=str(out/'practice.png'), full_page=True)
        page.click('#view')
        page.check('[data-view="auto"]')
        page.click('#close')
        expect(page.locator('#back')).to_be_disabled()
        page.click('#step')
        expect(page.locator('#badge')).to_have_text('PAUSED')
        expect(page.locator('#position')).to_have_text('0:00.02')
        page.click('#back')
        expect(page.locator('#position')).to_have_text('0:00.00')
        expect(page.locator('#parked')).to_have_text('No')
        page.click('#latest')
        expect(page.locator('#timeline')).to_have_value('1')
        page.click('#step')
        expect(page.locator('#timeline')).to_have_value('2')
        expect(page.locator('#badge')).to_have_text('PAUSED')
        page.click('#reset')
        # Fixed controls run the actual PollenBot Circle sequence after one tap.
        page.click('#start')
        expect(page.locator('#telemetry')).to_contain_text('UP')
        page.keyboard.press('f')
        expect(page.locator('#shots')).not_to_have_text('0')
        expect(page.locator('#telemetry')).to_contain_text('FEEDING')
        page.keyboard.down('l')
        expect(page.locator('#why')).to_have_text('Launcher reverse')
        page.keyboard.up('l')
        page.keyboard.press('x')
        expect(page.locator('#armState')).to_contain_text('down')
        page.keyboard.press('z')
        expect(page.locator('#armState')).to_contain_text('up')
        page.keyboard.press('p')
        page.click('[data-p="C"]')
        page.click('#tune')
        height = page.get_by_label('Release height')
        expect(height).to_have_value('12')
        height.fill('11.5')
        page.get_by_text('Apply and reset').click()
        page.click('#example')
        expect(page.locator('#made')).not_to_have_text('0')
        page.click('#start')
        page.screenshot(path=str(out/'pilot.png'), full_page=True)
        with page.expect_download() as dl:
            page.click('#export')
        sample = Path(tmp)/'demo.bob'
        dl.value.save_as(sample)
        assert sample.read_text().startswith('bob-lab-')
        assert float(sample.read_text().splitlines()[1].split(',')[13]) == 11.5
        page.click('#manual')
        page.click('#start')
        page.keyboard.down('f')
        expect(page.locator('#shots')).not_to_have_text('0')
        page.keyboard.up('f')
        page.keyboard.press('p')
        assert page.inner_text('#badge') == 'PAUSED'
        page.set_input_files('#file', str(sample))
        expect(page.locator("#badge")).to_have_text("REVIEW")
        assert page.evaluate('shots.length > 0 && shots.every(s => s.height === 11.5 && s.feedMs === 140)')
        page.click('#compare')
        page.get_by_text('Compare current inputs',exact=True).click()
        page.wait_for_selector('#results table')
        assert len(page.locator('#results tr').all()) == 5
        page.click('#runBatch')
        page.wait_for_selector('#batchCsv',timeout=60000)
        page.screenshot(path=str(out/'comparison.png'), full_page=True)
        page.click('#close')
        page.click('#teleop')
        page.set_input_files('#traceFile',str(root/'examples'/'synthetic-teleop.csv'))
        page.wait_for_selector('#traceNote')
        assert '126 poses' in page.inner_text('#traceNote')
        page.click('#start')
        expect(page.locator('#timeline')).to_have_value('125')
        page.click('#inspect')
        assert 'Recorded position' in page.inner_text('#content')
        page.click('#close')
        page.click('#reset')
        page.click('#blue')
        page.click('[data-p="D"]')
        page.click('#tune')
        page.fill('#tuning input:first-of-type >> nth=0','1111')
        page.get_by_text('Apply and reset').click()
        expect(page.locator('#version')).to_contain_text('1111')
        page.set_viewport_size({'width':1280,'height':800})
        page.screenshot(path=str(out/'laptop.png'),full_page=True)
        page.click('#start')
        page.keyboard.down('w')
        page.wait_for_timeout(300)
        page.evaluate("window.dispatchEvent(new Event('blur'))")
        page.keyboard.up('w')
        page.wait_for_timeout(100)
        stopped = page.inner_text('#version')
        page.wait_for_timeout(350)
        assert page.inner_text('#version') == stopped
        assert page.inner_text('#badge') == 'PAUSED'
        # A match starts with the robot's AUTO and stops for the coach before TeleOp.
        page.goto(url)
        page.reload()
        page.wait_for_selector('#start:enabled')
        page.select_option('#startFrom', '2')
        expect(page.locator('#clock')).to_have_text('0:30')
        page.wait_for_selector('#start:enabled')
        page.select_option('#rate', '2')
        page.click('#start')
        expect(page.locator('#badge')).to_have_text('AUTO')
        expect(page.locator('#warning')).to_contain_text('AUTO is over', timeout=60000)
        assert page.evaluate('frames.length-1') == model['autoTicks']
        expect(page.locator('#clock')).to_have_text('2:00')
        expect(page.locator('#parked')).to_have_text('Yes')
        # Each endgame reset is a new decision. The lab profiles cannot start with AUTO.
        page.select_option('#startFrom', '7')
        expect(page.locator('#inside')).to_have_text('7 / 8')
        spot = page.evaluate('frames[0].pose')
        page.click('#reset')
        page.wait_for_timeout(500)
        assert page.evaluate('frames[0].pose') != spot
        page.select_option('#startFrom', '1')
        page.wait_for_selector('#start:enabled')
        page.click('[data-p=C]')
        expect(page.locator('#startFrom')).to_have_value('0')
        assert not errors, errors
        browser.close()
        print('Browser smoke checks passed')
finally:
    server.terminate()
    server.wait()
    prefs.cleanup()
