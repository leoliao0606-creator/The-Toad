"""Package the actual desktop viewer/geometry/selection for Python 3.6.

UI assets are copied byte-for-byte. Shared Python modules are mechanically
translated, retaining dataclass field annotations as strings. TensorRT replaces
only the detector backend; the viewer, selection, motion and geometry stay shared.
"""
import ast
import hashlib
import json
from pathlib import Path
import shutil
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'src/toad_vision'
OUT=ROOT/'results/jetson_desktop'


class Legacy(ast.NodeTransformer):
    def visit_FunctionDef(self,node):
        self.generic_visit(node); node.returns=None
        for arg in node.args.posonlyargs+node.args.args+node.args.kwonlyargs:
            arg.annotation=None
        for arg in (node.args.vararg,node.args.kwarg):
            if arg:arg.annotation=None
        return node

    def visit_AnnAssign(self,node):
        self.generic_visit(node)
        node.annotation=ast.Constant(ast.unparse(node.annotation))
        return node

    def visit_ClassDef(self,node):
        if node.name=='Backend' and any(isinstance(b,ast.Name) and b.id=='Protocol' for b in node.bases):
            return None
        return self.generic_visit(node)

    def visit_ImportFrom(self,node):
        if node.module in ('__future__','typing'):return None
        if node.module=='http.server':
            node.names=[n for n in node.names if n.name!='ThreadingHTTPServer']
        return node

    def visit_Call(self,node):
        self.generic_visit(node)
        if isinstance(node.func,ast.Name) and node.func.id=='round' and len(node.args)==1 and not node.keywords:
            node.func.id='_round_int'
        if isinstance(node.func,ast.Attribute) and node.func.attr=='removeprefix':
            return ast.Call(func=ast.Name(id='_remove_prefix',ctx=ast.Load()),args=[node.func.value]+node.args,keywords=[])
        return node


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as file:
        for chunk in iter(lambda:file.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def convert(name,functions=None):
    tree=ast.parse((SOURCE/name).read_text())
    if functions is not None:
        tree.body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in functions]
    if name=='viewer_engine.py':
        for node in ast.walk(tree):
            if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='BACKENDS' for t in node.targets):
                pairs=[(k,v) for k,v in zip(node.value.keys,node.value.values) if k.value=='yolo26s_ball_botsort']
                node.value=ast.Dict(keys=[k for k,v in pairs],values=[v for k,v in pairs])
            if isinstance(node,ast.List) and [getattr(v,'value',None) for v in node.elts]==['auto','cpu','cuda','mps']:
                node.elts=[ast.Constant('auto'),ast.Constant('cuda')]
        # Logical source dimensions remain original even when a verified proxy
        # carries exactly the desktop's already-resized 960x540 image pixels.
        for node in ast.walk(tree):
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and isinstance(node.func.value,ast.Name) and node.func.value.id=='cv2' and node.func.attr=='VideoCapture':
                node.func=ast.Name(id='_video_capture',ctx=ast.Load())
            if (isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='_source_detection'
                    and isinstance(node.args[1],ast.BinOp) and isinstance(node.args[1].left,ast.Name)
                    and node.args[1].left.id=='input_width'):
                node.args[1]=ast.parse("input_width / self._session['width']",mode='eval').body
                node.args[2]=ast.parse("input_height / self._session['height']",mode='eval').body
            if isinstance(node,ast.FunctionDef) and node.name=='render_pair':
                node.args.args.append(ast.arg(arg='source_size',annotation=None));node.args.defaults.append(ast.Constant(None))
                for statement in node.body:
                    if (isinstance(statement,ast.Assign) and isinstance(statement.targets[0],ast.Tuple)
                            and [getattr(t,'id',None) for t in statement.targets[0].elts]==['source_height','source_width']):
                        statement.value=ast.parse("image.shape[:2] if source_size is None else (source_size[1],source_size[0])",mode='eval').body
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='render_pair':
                node.keywords.append(ast.keyword(arg='source_size',value=ast.parse("(self._session['width'],self._session['height'])",mode='eval').body))
    tree=ast.fix_missing_locations(Legacy().visit(tree))
    if name=='viewer.py':
        for node in ast.walk(tree):
            if isinstance(node,ast.ImportFrom) and node.module=='viewer_engine':node.module='cached_engine'
    header='# Mechanically adapted from the project desktop source. See shared-source-manifest.json.\n'
    header+='from .compat import _round_int\n'
    if name=='viewer_engine.py':header+='from .compat import _remove_prefix\nfrom .video_capture import video_capture as _video_capture\n'
    if name=='viewer.py':
        header+='from socketserver import ThreadingMixIn\nfrom http.server import HTTPServer\nclass ThreadingHTTPServer(ThreadingMixIn, HTTPServer):\n    daemon_threads=True\n'
    if name=='benchmark.py':header+='import hashlib,json\nfrom pathlib import Path\n'
    text=header+ast.unparse(tree)+'\n'
    ast.parse(text,feature_version=(3,6))
    return text


def main():
    package=OUT/'nano_desktop'; package.mkdir(parents=True,exist_ok=True)
    shared=('types.py','geometry.py','selection.py','motion.py','motion_overlay.py',
            'angular_motion.py','photo_calibration.py','viewer_engine.py','viewer.py')
    for name in shared:(package/name).write_text(convert(name))
    (package/'benchmark.py').write_text(convert('benchmark.py',{'sha256_file','_load_config','_source_detection'}))
    normalize=convert('devices.py',{'normalize_device'})
    (package/'devices.py').write_text('from numbers import Integral\n'+normalize+'''
def available_devices():
    return {'devices':[
        {'value':'auto','label':'Auto (Nano TensorRT)','available':True},
        {'value':'0','label':'Jetson Nano CUDA / TensorRT','available':True}]}
''')
    (package/'compat.py').write_text("def _remove_prefix(value,prefix):\n    return value[len(prefix):] if value.startswith(prefix) else value\n\ndef _round_int(value):\n    return int(round(float(value)))\n")
    (package/'backends.py').write_text('from desktop_backend import create_backend\n')
    shutil.copy2(ROOT/'deploy/jetson_nano/cached_engine.py',package/'cached_engine.py')
    shutil.copy2(ROOT/'deploy/jetson_nano/video_capture.py',package/'video_capture.py')
    (package/'__init__.py').write_text('"""Shared desktop viewer with a Nano TensorRT backend."""\n')
    shutil.copytree(SOURCE/'viewer_assets',package/'viewer_assets',dirs_exist_ok=True)
    for name in ('trt_runtime.py','tracking.py','vision.py','build_engine.py','verify_bundle.py',
                 'touch_selection.py','touch_preview.html',
                 'realtime.py','capture_devices.py','latency_probe.py','benchmark_realtime.py','benchmark_flow_cadence.py','live_preview.py','live_preview.html','botsort_realtime.json','bytetrack_realtime.json','flow_roi.py','gpu_preprocess.py','verify_gpu_preprocess.py','ball_tracker.py','benchmark_ball_tracker.py','benchmark_crop_engine.py','record_capture.sh','gimbal_bridge.py','pan_metrics.py','pipeline_latency.py','pid_calibrate.py','replay_preview.py','start_gh5_live.sh','run_live.sh'):
        shutil.copy2(ROOT/'deploy/jetson_nano'/name,OUT/name)
    for name in ('analyze_nano_profile.py','profile_nano_resources.py'):
        shutil.copy2(ROOT/'scripts'/name,OUT/name)
    # Pan serial link: gimbal_link.py imports the teammate's Python 3.6-compatible USB driver.
    for name in ('gimbal_link.py','pan_smoke_test.py'):
        shutil.copy2(ROOT/'deploy/jetson_nano'/name,OUT/name)
    for name in ('stm32h7_driver.py','usb_control.py'):
        shutil.copy2(ROOT/'Stm32H7Driver'/name,OUT/name)
    shutil.copy2(ROOT/'deploy/jetson_nano/desktop_backend.py',OUT/'desktop_backend.py')
    shutil.copy2(ROOT/'deploy/jetson_nano/evaluate_viewer.py',OUT/'evaluate_viewer.py')
    shutil.copytree(ROOT/'deploy/jetson_nano/nano_botsort',OUT/'nano_botsort',dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    # The shared dataclass declarations need the official Python 3.6 backport.
    wheel=next(Path('/tmp/toad_dataclasses').glob('dataclasses-0.8-*.whl'))
    with zipfile.ZipFile(wheel) as archive:
        (OUT/'dataclasses.py').write_bytes(archive.read('dataclasses.py'))
        licenses=[n for n in archive.namelist() if Path(n).name.lower().startswith('license')]
        if licenses:(OUT/'dataclasses-LICENSE').write_bytes(archive.read(licenses[0]))
    (OUT/'models').mkdir(exist_ok=True)
    for candidate in (ROOT/'results/nano_realtime').glob('*'):
        if candidate.suffix in ('.onnx','.json'):
            shutil.copy2(candidate,OUT/'models'/candidate.name)
    (OUT/'configs').mkdir(exist_ok=True); (OUT/'videos').mkdir(exist_ok=True); (OUT/'data').mkdir(exist_ok=True)
    config=json.loads((ROOT/'configs/yolo26s_ball_botsort.json').read_text())
    config.update(model='models/yolo26s.engine',tracker='configs/ball_botsort.json')
    (OUT/'configs/yolo26s_ball_botsort.json').write_text(json.dumps(config,indent=2)+'\n')
    import yaml
    tracker=yaml.safe_load((ROOT/'configs/ball_botsort.yaml').read_text())
    (OUT/'configs/ball_botsort.json').write_text(json.dumps(tracker,indent=2)+'\n')
    inventory=json.loads((ROOT/'data/inventory.json').read_text())
    clip=next(c for c in inventory['clips'] if Path(c['file']).name=='P1014364.MP4')
    clip=dict(clip,file='../videos/P1014364.MP4')
    source=ROOT.parent/'test_footage_1/P1014364.MP4'
    if digest(source)!=clip['sha256']:raise ValueError('Desktop source hash mismatch')
    (OUT/'data/inventory.json').write_text(json.dumps({'clips':[clip]},indent=2)+'\n')
    # Preserve the exact original video; never transcode for a parity comparison.
    destination=OUT/'videos'/source.name
    if not destination.exists():destination.symlink_to(source)
    shutil.copy2(ROOT/'data/viewer_photo_bindings.json',OUT/'data/viewer_photo_bindings.json')
    shutil.copytree(ROOT/'calibrations',OUT/'calibrations',dirs_exist_ok=True)
    manifest={'original_shared_source_sha256':{name:digest(SOURCE/name) for name in shared+('benchmark.py','devices.py')},
              'frontend_sha256':{p.name:digest(p) for p in (SOURCE/'viewer_assets').iterdir() if p.is_file()},
              'model_source_sha256':digest(ROOT/'models/yolo26s.pt'),'source_video_sha256':clip['sha256'],
              'dataclasses_wheel_sha256':digest(wheel),
              'adaptations':['Python 3.6 syntax and official dataclasses 0.8 backport',
                             'TensorRT-only backend/device catalog; same BoT-SORT parameters',
                             'HTTPServer + ThreadingMixIn replaces Python 3.7 ThreadingHTTPServer',
                             'Integer rounding normalizes NumPy 1.13 coordinate types for OpenCV drawing',
                             'Optional pixel-verified lossless desktop proxy; original source coordinates retained',
                             'str.removeprefix replaced by equivalent helper'],
              'input_shape':[1,3,544,960],'source_resize':{'width':960,'interpolation':'cv2.INTER_AREA'},
              'claim':'Shared application semantics, not bit-identical GPU arithmetic or equal hardware speed'}
    (OUT/'shared-source-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    files=[p for p in OUT.rglob('*') if p.is_file() and p.suffix in ('.py','.json','.js','.html','.css','.sh','.onnx')
           and '__pycache__' not in p.parts and p.name!='manifest.json']
    (OUT/'manifest.json').write_text(json.dumps({'files':{str(p.relative_to(OUT)):digest(p) for p in sorted(files)},
        'onnx_sha256':digest(OUT/'models/yolo26s.onnx'),'source_video_sha256':clip['sha256']},indent=2)+'\n')
    print(OUT)


if __name__=='__main__':main()
