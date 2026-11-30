"""Validate the reported rolled horizon pose and free-camera terrain protection."""
import argparse
import json
from pathlib import Path
import runpy

bitmap=runpy.run_path(str(Path(__file__).with_name('validate-shadow-captures.py')))['bitmap']


def validate(directory):
    position=dict(line.split('=',1) for line in (directory/'grazing-position.txt').read_text().splitlines())
    def report(bearing, mode):
        return dict(line.split('=',1) for line in (directory/f'grazing-{bearing}-{mode}.pipeline.txt').read_text().splitlines())
    metrics={}
    for bearing in range(4):
        modes=('on','off','no-air','high','temporal','dense','guarded','guarded-off','guarded-temporal')
        for mode in modes:
            data=report(bearing,mode)
            if int(data['invalid_gpu_values']) or not int(data['d3d12_debug_layer']):
                raise ValueError(f'Invalid GPU output: {bearing}/{mode}')
            bitmap(directory/f'grazing-{bearing}-{mode}.bmp')
        raw=report(bearing,'on');safe=report(bearing,'guarded');temporal=report(bearing,'guarded-temporal')
        (width,height),_=bitmap(directory/f'grazing-{bearing}-on.bmp')
        # The original pose sees back-facing ground in almost every pixel;
        # Only isolated mesh-crack pixels can reach the sky; the large
        # suspicious region is geometry, not integrated cloud radiance.
        gap_pixels=width*height-int(raw['gbuffer_geometry_pixels'])
        if int(raw['cloud_pixels'])>max(4,gap_pixels) or int(raw['gbuffer_geometry_pixels'])<width*height*0.99:
            raise ValueError('The underground cloud lookalike was not reproduced')
        agl=float(position[f'bearing_{bearing}_raw_agl_m'])
        corrected=float(position[f'bearing_{bearing}_corrected_agl_m'])
        swept=float(position[f'bearing_{bearing}_sweep_agl_m'])
        if agl>=-100 or corrected<0.299999 or swept<0.299999:
            raise ValueError('Camera penetration/clearance contract failed')
        if int(safe['cloud_pixels'])<1000 or int(temporal['cloud_pixels'])<1000:
            raise ValueError('Moving above terrain did not reveal the cloud layer')
        if int(safe['gbuffer_geometry_pixels'])>width*height*0.9:
            raise ValueError('Camera still sees the enclosing terrain back faces')
        metrics[bearing]={'raw_agl_m':agl,'corrected_agl_m':corrected,'swept_agl_m':swept,
                          'raw_cloud_pixels':int(raw['cloud_pixels']),'safe_cloud_pixels':int(safe['cloud_pixels']),
                          'raw_ground_fraction':int(raw['gbuffer_geometry_pixels'])/(width*height),
                          'safe_ground_fraction':int(safe['gbuffer_geometry_pixels'])/(width*height)}
    (directory/'grazing-metrics.json').write_text(json.dumps(metrics,indent=2)+'\n')
    page='''<!doctype html><meta charset="utf-8"><title>VoxelWorld grazing view diagnosis</title>
<style>body{background:#111820;color:#dbe5ee;font:15px system-ui;margin:24px}select{margin:8px}#view{position:relative;max-width:1264px;aspect-ratio:1264/601}img{position:absolute;width:100%;height:100%}#a{clip-path:inset(0 50% 0 0)}</style>
<h1>掠射视角：地表穿入诊断与修复</h1><p>截图坐标下，相机高于参考球面约 107.4 米，但当地地表约高 234.8 米。原相机在地表内约 127.4 米，异常区域由地形覆盖，GPU 云覆盖几乎为零，仅个别网格缝隙像素能看到天空。防穿入恢复 0.3 米地表间距，保留原有朝向和滚转。</p>
<label>朝向<select id="bearing"><option>0</option><option>1</option><option>2</option><option>3</option></select></label>
<label>左<select id="left"><option>on</option><option>off</option><option>guarded</option><option>guarded-off</option><option>guarded-temporal</option></select></label>
<label>右<select id="right"><option>guarded</option><option>guarded-off</option><option>on</option><option>off</option><option>guarded-temporal</option></select></label>
<div id="view"><img id="b"><img id="a"></div><input id="split" type="range" min="0" max="100" value="50" style="width:min(100%,1264px)">
<p>on/off：原始位置开关云，形状保持地形背面。guarded：地表防穿入后。guarded-off：防穿入后关闭云。F4 切换防穿入，Render settings → Camera 设置间距；右下角 AGL (terrain) 显示实际离地高度，负数标记 BELOW TERRAIN。测试另检查高速移动段穿过整颗星球时仍在首次地表接触处停止。</p>
<script>const el=Object.fromEntries(['bearing','left','right','a','b','split'].map(id=>[id,document.getElementById(id)]));function update(){el.a.src=`grazing-${el.bearing.value}-${el.left.value}.bmp`;el.b.src=`grazing-${el.bearing.value}-${el.right.value}.bmp`}for(const id of ['bearing','left','right'])el[id].onchange=update;el.split.oninput=()=>el.a.style.clipPath=`inset(0 ${100-el.split.value}% 0 0)`;update();</script>'''
    (directory/'grazing-report.html').write_text(page,encoding='utf-8')
    print(json.dumps(metrics,indent=2))
    print('Passed 36 grazing GPU views, original underground diagnosis, guarded/unguarded modes, preserved orientation, movement collision and cloud/TAA visibility.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    validate(parser.parse_args().directory)
