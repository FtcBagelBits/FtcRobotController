"""Optional browser regression. Needs Python Playwright and Chromium. Run after the Java build."""
from pathlib import Path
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
out = root / 'build' / 'evidence'
out.mkdir(exist_ok=True)
prefs = tempfile.TemporaryDirectory()
server = subprocess.Popen(['java', '-Djava.util.prefs.userRoot='+prefs.name, '-Xmx384m', '-jar', str(jar), '--no-browser'],
                          stdout=subprocess.PIPE, text=True)
try:
    print(server.stdout.readline().strip())
    url = server.stdout.readline().strip()
    try:
        urlopen(Request(url.split('#')[0]+'quit', data=b''), timeout=3)
        raise AssertionError('Unauthorized POST accepted')
    except HTTPError as exc:
        assert exc.code == 403
    with sync_playwright() as pw, tempfile.TemporaryDirectory() as tmp:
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
        expect(page.locator('#back')).to_be_disabled()
        page.click('#step')
        expect(page.locator('#badge')).to_have_text('PAUSED')
        expect(page.locator('#position')).to_have_text('0:00.02')
        page.click('#back')
        expect(page.locator('#position')).to_have_text('0:00.00')
        page.click('#latest')
        expect(page.locator('#timeline')).to_have_value('1')
        page.click('#step')
        expect(page.locator('#timeline')).to_have_value('2')
        expect(page.locator('#badge')).to_have_text('PAUSED')
        page.click('#reset')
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
        assert float(sample.read_text().splitlines()[1].split(',')[-1]) == 11.5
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
        assert not errors, errors
        browser.close()
        print('Browser smoke checks passed')
finally:
    server.terminate()
    server.wait()
    prefs.cleanup()
