"""Validate material A/B captures and produce a local comparison report (stdlib)."""
import argparse
import csv
import json
import math
from pathlib import Path
import runpy
import statistics

bitmap = runpy.run_path(str(Path(__file__).with_name("validate-render-captures.py")))["bitmap"]
MODES = ("legacy", "triplanar", "biplanar", "stochastic", "solid")
ATLASES = ("off", "grid", "fastatlas", "tabi")


def samples(path):
    (width, height), pixels = bitmap(path)
    return [(pixels[p] + 2 * pixels[p + 1] + pixels[p + 2]) / 4
            for y in range(height // 3, height - 8, 3) for x in range(8, width - 8, 3)
            for p in ((y * width + x) * 4,)]


def rms(a, b):
    if len(a) != len(b):
        raise ValueError("Comparison dimensions differ")
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)) / len(a))


def validate(directory):
    result = {"quality": {}, "timings": {}}
    for path in directory.glob("*.pipeline.txt"):
        fields = dict(line.split("=", 1) for line in path.read_text().splitlines())
        if int(fields["invalid_gpu_values"]) or not int(fields["d3d12_debug_layer"]):
            raise ValueError(f"GPU validation failed: {path}")
    groups = {}
    with (directory / "material-gpu.csv").open() as stream:
        for row in csv.DictReader(stream):
            if int(row["graph_errors"]) or int(row["pack_failures"]):
                raise ValueError("A timed frame silently used the direct fallback")
            key = (row["scene"], row["mode"], row["atlas"])
            groups.setdefault(key, []).append(row)
    for key, rows in groups.items():
        if len(rows) != 32:
            raise ValueError(f"Incomplete timing samples: {key}")
        summary = {}
        for field in ("geometry_ms", "atlas_ms", "material_ms", "lighting_ms", "pipeline_ms", "atlas_scale", "atlas_bytes", "detail_bytes"):
            values = sorted(float(row[field]) for row in rows)
            summary[field] = {"median": statistics.median(values), "p95": values[math.ceil(len(values) * 0.95) - 1]}
        result["timings"]["/".join(key)] = summary
    available = [atlas for atlas in ATLASES if (directory / f"material-plane-solid-{atlas}.bmp").exists()]
    for atlas in available:
        original = samples(directory / f"material-edit-after-solid-{atlas}.bmp")
        remote = samples(directory / f"material-edit-translated-solid-{atlas}.bmp")
        error = rms(original, remote)
        if error > 2:
            raise ValueError(f"Large-coordinate material drift: {atlas}, RMS={error:.3f}/255")
        before = samples(directory / f"material-edit-before-solid-{atlas}.bmp")
        changed = rms(before, original)
        if changed < 1:
            raise ValueError(f"Edited SDF surface did not appear: {atlas}")
        result["quality"][f"translation/{atlas}"] = error
        result["quality"][f"edit/{atlas}"] = changed
        for mode in MODES:
            frames = [samples(directory / f"stable-{mode}-{atlas}-{phase}.bmp") for phase in range(4)]
            delta = math.sqrt(sum((c - 2*b + a)**2 for triple in zip(frames, frames[1:], frames[2:])
                                  for a, b, c in zip(*triple)) / (2 * len(frames[0])))
            result["quality"][f"static/{mode}/{atlas}"] = delta
            if delta > 2:
                raise ValueError(f"Excessive fixed-view shimmer: {mode}/{atlas}, {delta:.3f}/255")
        for distance in (4, 16, 64, 256):
            bitmap(directory / f"material-lod-{distance}-solid-{atlas}.bmp")
        curved = [directory / f"curved-stochastic-{atlas}-{phase}.bmp" for phase in range(4)]
        if all(path.exists() for path in curved):
            frames = [samples(path) for path in curved]
            delta = math.sqrt(sum((c - 2*b + a)**2 for triple in zip(frames, frames[1:], frames[2:])
                                  for a, b, c in zip(*triple)) / (2 * len(frames[0])))
            result["quality"][f"curved_stochastic/{atlas}"] = delta
            if delta > 16:
                raise ValueError(f"Unbounded stochastic shimmer: {atlas}, {delta:.3f}/255")
    if "off" in available:
        fallback = directory / "material-taa-off-stochastic-off.bmp"
        if fallback.exists():
            difference = rms(samples(fallback), samples(directory / "material-taa-off-triplanar-off.bmp"))
            if difference:
                raise ValueError("Stochastic mode did not exactly restore triplanar blending without TAA")
            result["quality"]["stochastic_without_taa"] = difference
        legacy = samples(directory / "material-plane-legacy-off.bmp")
        for mode in MODES[1:]:
            difference = rms(legacy, samples(directory / f"material-plane-{mode}-off.bmp"))
            if difference < 1:
                raise ValueError(f"Detail source did not affect the ground: {mode}")
            result["quality"][f"detail/{mode}"] = difference
        for atlas in available[1:]:
            if result["timings"][f"plane/solid/{atlas}"]["atlas_scale"]["median"] >= 0.999:
                difference = rms(samples(directory / "material-plane-solid-off.bmp"), samples(directory / f"material-plane-solid-{atlas}.bmp"))
                result["quality"][f"cache_error/{atlas}"] = difference
                if difference > 4:
                    raise ValueError(f"Full-rate atlas differs excessively from direct shading: {atlas}, {difference:.3f}/255")
            if result["timings"][f"mars/solid/{atlas}"]["atlas_scale"]["median"] >= 0.999:
                difference = rms(samples(directory / "material-mars-solid-off.bmp"), samples(directory / f"material-mars-solid-{atlas}.bmp"))
                result["quality"][f"cache_error/mars/{atlas}"] = difference
                if difference > 4:
                    raise ValueError(f"Mars atlas leaks between visible surface charts: {atlas}, {difference:.3f}/255")
    (directory / "material-metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    rows = []
    for key, metrics in result["timings"].items():
        cells = "".join(f"<td>{metrics[column]['median']:.3f}</td>" for column in ("atlas_ms", "material_ms", "pipeline_ms", "atlas_scale"))
        rows.append(f"<tr><td>{key}</td>{cells}</tr>")
    viewport = bitmap(directory / f"material-mars-solid-{available[0]}.bmp")[0]
    page = r'''<!doctype html><meta charset="utf-8"><title>VoxelWorld material comparison</title>
<style>body{font:15px system-ui;background:#111820;color:#dbe5ee;margin:24px}select,input{margin:8px}#view{position:relative;width:min(100%,SCREENWIDTHpx);aspect-ratio:SCREENWIDTH/SCREENHEIGHT;background:black}img{position:absolute;inset:0;width:100%;height:100%;object-fit:contain}#a{clip-path:inset(0 50% 0 0)}table{border-collapse:collapse}td,th{padding:7px 14px;border-bottom:1px solid #38424b;text-align:left}</style>
<h1>VoxelWorld 地表材质对比</h1><p>相同镜头、冻结时间与相同 TAA 预热。拖动滑块比较左右画面；在原生 Terrain 页切换以测试自己的场景。</p>
<label>Scene<select id="scene"></select></label><label>Left material<select id="leftMode"></select></label><label>Left atlas<select id="left"></select></label><label>Right material<select id="rightMode"></select></label><label>Right atlas<select id="right"></select></label>
<div id="view"><img id="b"><img id="a"></div><input id="split" type="range" min="0" max="100" value="50" style="width:min(100%,SCREENWIDTHpx)">
<p>GPU 中位数（毫秒）。Material 包含图集烘焙＋回采，或直接材质求值；Pipeline 从 GBuffer 到色调映射，不含 CSM、上传、Present。图集逐帧重建，当前不跨帧保留表面着色。不同投影模式共用同一材质生成器，其投影结果不要求逐像素一致。</p>
<table><thead><tr><th>Scene / material / atlas</th><th>Atlas</th><th>Material</th><th>Pipeline</th><th>Scale</th></tr></thead><tbody>ROWS</tbody></table>
<script>const modes=MODES,atlases=ATLASES;for(const [id,options] of [['scene',['mars','plane','edit-after']],['leftMode',modes],['rightMode',modes],['left',atlases],['right',atlases]]){const select=document.getElementById(id);for(const name of options)select.add(new Option(name,name));select.onchange=update}document.getElementById('leftMode').value='legacy';document.getElementById('rightMode').value='solid';function update(){for(const [image,select,mode] of [['a','left','leftMode'],['b','right','rightMode']])document.getElementById(image).src=`material-${document.getElementById('scene').value}-${document.getElementById(mode).value}-${document.getElementById(select).value}.bmp`}document.getElementById('split').oninput=e=>document.getElementById('a').style.clipPath=`inset(0 ${100-e.target.value}% 0 0)`;update();</script>'''
    page = page.replace("SCREENWIDTH", str(viewport[0])).replace("SCREENHEIGHT", str(viewport[1]))
    page = page.replace("ROWS", "\n".join(rows)).replace("MODES", json.dumps(MODES)).replace("ATLASES", json.dumps(available))
    (directory / "material-report.html").write_text(page, encoding="utf-8")
    print(json.dumps(result["quality"], indent=2))
    print(f"Material validation passed; comparison report: {directory / 'material-report.html'}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    validate(parser.parse_args().directory)
