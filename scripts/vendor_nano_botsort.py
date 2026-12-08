"""Derive the no-ReID BoT-SORT runtime from installed Ultralytics 8.4.102.

Keep upstream algorithms and license; remove annotations/docstrings for Python
3.6 and replace heavyweight import boundaries. Inspect upstream.json for hashes.
"""
import ast
import hashlib
import json
from pathlib import Path
import shutil
import ultralytics

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path(ultralytics.__file__).parent
OUTPUT = ROOT / 'deploy/jetson_nano/nano_botsort'


class Legacy(ast.NodeTransformer):
    def visit_FunctionDef(self, node):
        self.generic_visit(node)
        node.returns = None
        for arg in node.args.posonlyargs + node.args.args + node.args.kwonlyargs:
            arg.annotation = None
        for arg in (node.args.vararg, node.args.kwarg):
            if arg:
                arg.annotation = None
        self.strip_docs(node)
        return node

    def visit_ClassDef(self, node):
        self.generic_visit(node)
        self.strip_docs(node)
        return node

    @staticmethod
    def strip_docs(node):
        if node.body and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant) and isinstance(node.body[0].value.value, str):
            node.body.pop(0)
        if not node.body:
            node.body = [ast.Pass()]

    def visit_AnnAssign(self, node):
        return ast.Assign(targets=[node.target], value=self.visit(node.value)) if node.value else ast.Pass()

    def visit_ImportFrom(self, node):
        if node.module in ('__future__', 'typing'):
            return None
        replacements = {
            (2,'utils'): (1,'compat'), (2,'utils.ops'): (1,'compat'),
            (0,'ultralytics.utils'): (2,'compat'),
            (1,'utils.reid'): (1,'compat'),
        }
        if (node.level,node.module) in replacements:
            node.level,node.module = replacements[(node.level,node.module)]
        return node


def render(tree):
    tree = Legacy().visit(tree)
    Legacy.strip_docs(tree)
    text = '# Derived from Ultralytics 8.4.102, AGPL-3.0. See LICENSE and upstream.json.\n' + ast.unparse(ast.fix_missing_locations(tree))+'\n'
    # NumPy 1.13 on the Nano predates the stable-sort alias.
    text = text.replace("kind='stable'", "kind='mergesort'")
    ast.parse(text, feature_version=(3,6))
    return text


def functions(path, names):
    tree = ast.parse((SOURCE/path).read_text())
    tree.body = [n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in names]
    return render(tree)


def main():
    assert ultralytics.__version__ == '8.4.102'
    OUTPUT.mkdir(parents=True,exist_ok=True)
    (OUTPUT/'utils').mkdir(exist_ok=True)
    manifest = {}
    files = ('basetrack.py','byte_tracker.py','bot_sort.py','utils/stracks.py','utils/kalman_filter.py','utils/gmc.py')
    for name in files:
        data = (SOURCE/'trackers'/name).read_bytes()
        manifest['trackers/'+name] = hashlib.sha256(data).hexdigest()
        (OUTPUT/name).write_text(render(ast.parse(data)))
    for name in ('utils/ops.py','utils/metrics.py','trackers/utils/matching.py'):
        manifest[name] = hashlib.sha256((SOURCE/name).read_bytes()).hexdigest()
    matching = functions('trackers/utils/matching.py', {'iou_distance','fuse_score'})
    (OUTPUT/'utils/matching.py').write_text('import numpy as np\nfrom ..compat import bbox_ioa, linear_assignment, batch_probiou\n'+matching)
    generated = 'import numpy as np\n'+functions('utils/ops.py', {'_linear_sum_assignment_numpy'})+'\n'+functions('utils/metrics.py', {'bbox_ioa'})
    (OUTPUT/'upstream_math.py').write_text(generated)
    for name in ('__init__.py','utils/__init__.py'):
        (OUTPUT/name).write_text('"""Legacy no-ReID BoT-SORT adapter; see upstream.json."""\n')
    shutil.copy2(SOURCE.parent/'ultralytics-8.4.102.dist-info/licenses/LICENSE', OUTPUT/'LICENSE')
    (OUTPUT/'upstream.json').write_text(json.dumps({'version': ultralytics.__version__,
        'source': 'https://github.com/ultralytics/ultralytics/tree/v8.4.102/ultralytics',
        'upstream_sha256':manifest, 'transform': 'scripts/vendor_nano_botsort.py',
        'changes': ['Python 3.6 syntax; docstrings removed', 'NumPy-only cost-limited assignment replaces lap',
                    'No-ReID, axis-aligned boxes only; unsupported features raise errors',
                    'GMC, XYWH Kalman and association logic retained']},indent=2)+'\n')


if __name__ == '__main__':
    main()
