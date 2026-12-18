"""Optional V4 browser and mesh checks. Run after the Java build."""
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import Request,urlopen
from urllib.error import HTTPError
from subprocess import Popen, PIPE, check_output
import os, shutil, json, struct, hashlib
from playwright.sync_api import sync_playwright, expect

root=Path(__file__).resolve().parents[1]
jar=root/'build'/'bob.jar'
data=(Path.home()/'.bob-lab'/'assets'/'bob-v4.mesh').read_bytes()
assert data[:4]==b'BV4M'
off=8+struct.unpack_from('<I',data,4)[0]
meta=json.loads(data[8:off])
assert meta['solids']==1368 and len(meta['groups'])==12
assert sum(g['solids'] for g in meta['groups'] if g['level'])==1368
assert abs(meta['hi'][1]-meta['lo'][1]-457.8)<.001
for g in meta['groups']:
    off+=8*g['vertices']
    fmt='<'+str(g['faces']*3)+('I' if g['wide'] else 'H')
    indices=struct.unpack_from(fmt,data,off)
    assert max(indices)<g['vertices'] and min(indices)==0
    off=(off+struct.calcsize(fmt)+3)&~3
assert off==len(data)
print('Mesh verified',hashlib.sha256(data).hexdigest())
with TemporaryDirectory() as tmp, sync_playwright() as pw:
    evidence = Path(tmp)
    sample=Path(tmp)/'demo.bob'
    sample.write_bytes(check_output(['java','-jar',str(jar),'demo','C,1,31452,360,270,80,5,140,100,82,65,1,0,12']))
    proc=Popen(['java','-Duser.home='+str(Path.home()),'-Dbob.bindingsDir='+tmp,'-jar',str(jar),'--no-browser'],stdout=PIPE,text=True)
    try:
        proc.stdout.readline()
        url=proc.stdout.readline().strip()
        for method,expected in [('GET',404),('POST',403)]:
            try:
                urlopen(Request(url.split('#')[0]+'model',method=method),timeout=4)
                raise AssertionError('Ungated model')
            except HTTPError as e:
                assert e.code==expected
        browser=pw.chromium.launch(executable_path=os.getenv('CHROMIUM') or shutil.which('chromium'))
        errors=[]
        page=browser.new_page(viewport={'width':1420,'height':900})
        page.set_default_timeout(16000)
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.on('dialog',lambda d:d.accept())
        page.goto(url)
        click=page.click
        def cap(name):
            page.screenshot(path=str(evidence/(name+'.png')))
        expect(page.locator('#cad')).to_have_text('V4 CAD')
        click('#cad')
        expect(page.locator('#sizes')).to_contain_text('18.02')
        cap('V4-assembly')
        click('#explode')
        cap('V4-separated')
        click('[data-solo="5"]')
        assert page.locator('[data-layer]:checked').count()==1
        click('#allParts')
        assert page.locator('[data-layer]:checked').count()==6
        page.locator('#cadYaw').press('Home')
        expect(page.locator('#degrees')).to_have_text('-180°')
        click('#cadTop')
        click('#cadFront')
        click('#cadSide')
        click('#colored')
        click('#close')
        click('#view')
        click('[data-view="footprint"]')
        click('#close')
        gap=page.evaluate('cad.envelope(frames[0]).gap')
        assert abs(gap-(70.585-61.585-228.9/25.4))<.002, gap
        assert page.evaluate('cad.envelope({pose:[0,-61.585,0],aim:[0]}).gap')<0
        cap('V4-footprint')
        click('#three')
        click('#start')
        page.keyboard.down('ArrowUp')
        page.wait_for_timeout(650)
        page.keyboard.up('ArrowUp')
        if page.inner_text('#badge')=='LIVE':
            click('#start')
        assert page.evaluate('at')>0 and page.evaluate('frames[at].pose[1]')<59
        cap('V4-field')
        page.set_input_files('#file',str(sample))
        page.wait_for_selector('#reviewShots:enabled')
        click('#reviewShots')
        sample_id=page.evaluate('String(shots.find(s=>s.alt).id)')
        page.select_option('#pickShot',sample_id)
        expect(page.locator('#releaseFacts')).to_contain_text('Feed')
        page.evaluate("""() => {const el=document.querySelector('#scrub');
                        el.value=el.max*.55;el.dispatchEvent(new Event('input'))}""")
        cap('V4-flight')
        click('#close')
        click('#cad')
        click('#useModel')
        click('#close')
        assert not page.evaluate('cad.active()')
        page.close()
        page=browser.new_page()
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.add_init_script("""const original=HTMLCanvasElement.prototype.getContext;
         HTMLCanvasElement.prototype.getContext=function(kind,...args){
         return kind==='webgl2'?null:original.call(this,kind,...args)}""")
        page.goto(url)
        expect(page.locator('#cad')).to_have_text('CAD info')
        page.click('#three')
        page.click('#cad')
        expect(page.locator('#cadError')).to_contain_text('WebGL')
        assert not errors,errors
        browser.close()
        print('V4 assembly, wall gap, driving, flight replay and fallback passed')
    finally:
        proc.terminate()
        proc.wait()
