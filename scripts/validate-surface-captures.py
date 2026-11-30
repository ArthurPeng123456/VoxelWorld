"""Validate three-planet layered surface captures and write an offline A/B report."""
import argparse
import csv
import html
import json
import math
from pathlib import Path
import runpy
import statistics

bitmap = runpy.run_path(str(Path(__file__).with_name('validate-shadow-captures.py')))['bitmap']
PRESETS = ('classic', 'mars', 'volcanic')


def validate(directory):
    metrics = {}
    def read(preset, scenario):
        return bitmap(directory / f'{preset}-{scenario}.bmp')
    def rms(preset, a, b):
        size, x = read(preset, a)
        other, y = read(preset, b)
        if size != other:
            raise ValueError('Surface captures changed viewport size')
        # Subsample color channels to keep validation bounded; exact invariants
        # below compare the entire receiver, including newly exposed surfaces.
        return math.sqrt(sum((x[i+c]-y[i+c])**2 for i in range(0, len(x), 12) for c in range(3)) / (len(range(0,len(x),12))*3))
    reports = list(directory.glob('*.pipeline.txt'))
    if len(reports) != 96:
        raise ValueError(f'Expected 96 native GPU scenarios, found {len(reports)}')
    for path in reports:
        d = dict(line.split('=', 1) for line in path.read_text().splitlines())
        if int(d['invalid_gpu_values']) or not int(d['d3d12_debug_layer']):
            raise ValueError(f'GPU validation failed: {path.name}')
        for key in ('gpu_frame_ms', 'gpu_material_ms', 'gpu_atlas_ms'):
            if not math.isfinite(float(d[key])) or float(d[key]) < 0:
                raise ValueError(f'Invalid GPU timing: {path.name}')
    for preset in PRESETS:
        result = {}
        repeat = {}
        for mode in ('off', 'random', 'histogram'):
            (w, h), pixels = read(preset, mode)
            values = [(pixels[(y*w+x)*4]+2*pixels[(y*w+x)*4+1]+pixels[(y*w+x)*4+2])/4
                      for y in range(64,h-64,3) for x in range(64,w-128,3)]
            delta = [abs(pixels[(y*w+x)*4+1]-pixels[(y*w+x+64)*4+1])
                     for y in range(64,h-64,3) for x in range(64,w-128,3)]
            repeat[mode] = {'contrast_std': statistics.pstdev(values), 'period_shift_error': statistics.mean(delta)}
        if repeat['random']['period_shift_error'] < max(1, repeat['off']['period_shift_error']*2):
            raise ValueError(f'Random tiles retained the regular repetition: {preset}')
        if repeat['histogram']['contrast_std'] < repeat['random']['contrast_std']*0.98:
            raise ValueError(f'Histogram reconstruction lost contrast: {preset}')
        result['tiling'] = repeat
        orbit_energy = {}
        for scenario in ('planet-orbit', 'planet-orbit-unfiltered'):
            (w, h), pixels = read(preset, scenario)
            delta = [abs(pixels[(y*w+x)*4+1]-pixels[(y*w+x+1)*4+1])
                     for y in range(8,h-8,2) for x in range(8,w-8,2)
                     if min(pixels[(y*w+x)*4+1],pixels[(y*w+x+1)*4+1])>10]
            orbit_energy[scenario] = statistics.mean(delta)
        if orbit_energy['planet-orbit'] >= orbit_energy['planet-orbit-unfiltered']*0.5:
            raise ValueError(f'Planetary material patches alias from orbit: {preset}')
        result['orbital_high_frequency'] = orbit_energy
        for a, b, minimum in [('layers','linear-blend',1), ('layers','single-layer',2),
                              ('layers','macro-off',0.5), ('cut-before','cut-after',3),
                              ('paint','cut-after',2), ('lod-256','lod-256-unfiltered',0.05)]:
            error = rms(preset, a, b)
            if error < minimum:
                raise ValueError(f'Surface feature had no visible effect: {preset}/{a}/{b}: {error}')
            result[f'{a}/{b}'] = error
        if read(preset,'paint')[1] != read(preset,'paint-republished')[1]:
            raise ValueError(f'Paint moved when the mesh was republished: {preset}')
        if read(preset,'cut-after')[1] != read(preset,'paint-cleared')[1]:
            raise ValueError(f'Clearing paint failed to restore the field: {preset}')
        for phase in (1,2,3):
            if read(preset,'stable-0')[1] != read(preset,f'stable-{phase}')[1]:
                raise ValueError(f'Spatial random tiles flickered without TAA: {preset}')
        error = rms(preset,'paint','translated')
        if error > 1:
            raise ValueError(f'Large-coordinate material drift: {preset}: {error}')
        result['translation_rms'] = error
        for atlas in ('grid','fastatlas','tabi'):
            error = rms(preset,'cut-after','atlas-'+atlas)
            if error > 4:
                raise ValueError(f'Layered material atlas differs from direct shading: {preset}/{atlas}: {error}')
            result['atlas/'+atlas] = error
        for layer in range(1,4):
            if rms(preset,'material-0',f'material-{layer}') < 2:
                raise ValueError(f'Material library layers are not distinct: {preset}/{layer}')
        metrics[preset] = result
    with (directory/'surface-gpu.csv').open() as stream:
        timings = list(csv.DictReader(stream))
    if len(timings) != 96 or any(int(row['graph_errors']) or int(row['pack_failures']) for row in timings):
        raise ValueError('Incomplete surface timings or atlas fallback')
    (directory/'surface-metrics.json').write_text(json.dumps(metrics, indent=2)+'\n')
    scenarios = [row['scenario'] for row in timings if row['preset']=='classic']
    page = '''<!doctype html><meta charset="utf-8"><title>VoxelWorld surfaces</title>
<style>body{font:15px system-ui;background:#111820;color:#dbe5ee;margin:24px}select{margin:8px}#view{position:relative;max-width:1264px;aspect-ratio:1264/551}img{position:absolute;width:100%;height:100%}#leftImage{clip-path:inset(0 50% 0 0)}table{border-collapse:collapse}td,th{padding:7px 14px;border-bottom:1px solid #38424b;text-align:left}</style>
<h1>三个星球：多材质与去重复对比</h1><p>空间随机铺贴无需 TAA；规则铺贴参考周期为 64 像素。各星球使用不同配色和地质规则，材质素材为内置程序化沙土、碎石、岩石、暗色岩石。</p>
<label>星球<select id="preset"></select></label><label>左<select id="left"></select></label><label>右<select id="right"></select></label>
<div id="view"><img id="rightImage"><img id="leftImage"></div><input id="split" type="range" min="0" max="100" value="50" style="width:min(100%,1264px)">
<p>layers/linear-blend：高度混合；single-layer：单层；macro-off：关闭宏观变化；off/random/histogram：规则、随机、直方图保持铺贴；cut/paint：切面和体积涂刷；lod：远近细节；atlas：三种图集。GPU 为预热后 16 帧平均毫秒数。图集目前逐帧构建，未实现跨帧表面着色缓存。</p>
<table><thead><tr><th>星球/场景</th><th>GPU frame ms</th><th>Material ms</th><th>Atlas ms</th></tr></thead><tbody>ROWS</tbody></table>
<script>const presets=PRESETS,scenarios=SCENARIOS;for(const [id,options] of [['preset',presets],['left',scenarios],['right',scenarios]]){const s=document.getElementById(id);for(const value of options)s.add(new Option(value,value));s.onchange=update}const el=Object.fromEntries(['preset','left','right','leftImage','rightImage','split'].map(id=>[id,document.getElementById(id)]));el.preset.value='mars';el.left.value='off';el.right.value='histogram';function update(){el.leftImage.src=`${el.preset.value}-${el.left.value}.bmp`;el.rightImage.src=`${el.preset.value}-${el.right.value}.bmp`}el.split.oninput=()=>el.leftImage.style.clipPath=`inset(0 ${100-el.split.value}% 0 0)`;update();</script>'''
    rows = ''.join('<tr><td>'+html.escape(row['preset']+'/'+row['scenario'])+'</td>'+''.join('<td>'+format(float(row[key]),'.3f')+'</td>' for key in ('gpu_frame_ms','material_ms','atlas_ms'))+'</tr>' for row in timings)
    (directory/'surface-report.html').write_text(page.replace('ROWS',rows).replace('PRESETS',json.dumps(PRESETS)).replace('SCENARIOS',json.dumps(scenarios)), encoding='utf-8')
    print(json.dumps(metrics, indent=2))
    print(f'Passed: 96 GPU scenarios, three planets, detiling/contrast, height blending, LOD, edits, TAA-independent stability, atlas compatibility and 1e12m translation. Report: {directory / "surface-report.html"}')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    validate(parser.parse_args().directory)
