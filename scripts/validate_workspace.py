#!/usr/bin/env python3
"""Static validation for the semantic-amr-ros2-humble workspace.

Runs on a plain workstation (Python 3.10+, PyYAML) without ROS 2, colcon or a
compiler. It checks XML/Xacro well-formedness and geometry, YAML syntax and the
frame/topic contract, Python AST compatibility (3.10 syntax) and ROS imports,
CMake install paths, package.xml dependencies, launch-file topology (by AST),
BehaviorTree node/plugin alignment, firmware API usage, metrics script hygiene
and documentation completeness.

Exit code 0 = all checks passed, 1 = at least one failure.
"""

from __future__ import annotations

import argparse
import ast
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

XACRO_NS = 'http://www.ros.org/wiki/xacro'
XACRO = '{%s}' % XACRO_NS

EXPECTED_PACKAGES = {
    'mini_bot_interfaces': 'ament_cmake',
    'mini_bot_description': 'ament_cmake',
    'mini_bot_control': 'ament_cmake',
    'mini_bot_slam': 'ament_python',
    'mini_bot_perception': 'ament_python',
    'mini_bot_nav': 'ament_python',
    'mini_bot_bt': 'ament_cmake',
    'mini_bot_bringup': 'ament_cmake',
}

EXPECTED_URDF_LINKS = {
    'base_footprint', 'base_link', 'left_wheel_link', 'right_wheel_link',
    'caster_link', 'front_caster_link', 'imu_link', 'laser_frame', 'camera_link', 'camera_optical_frame',
}

ROSTER = [
    ('Ahmad Sheraz', '70177829'),
    ('Ahetsam Umer', '70177744'),
    ('Wassam Zaid', '70177917'),
]


# =====================================================================================
# Result collector and small helpers
# =====================================================================================

class Report:
    def __init__(self, verbose: bool = False) -> None:
        self.passed = 0
        self.failures: List[Tuple[str, str]] = []
        self.warnings: List[Tuple[str, str]] = []
        self.section_name = ''
        self.verbose = verbose

    def section(self, name: str) -> None:
        self.section_name = name
        print('\n== %s ==' % name)

    def check(self, condition: bool, message: str, detail: Any = '') -> bool:
        if condition:
            self.passed += 1
            if self.verbose:
                print('  [PASS] %s' % message)
        else:
            text = str(detail).replace('\n', ' ')
            if len(text) > 400:
                text = text[:397] + '...'
            self.failures.append(('%s: %s' % (self.section_name, message), text))
            print('  [FAIL] %s%s' % (message, (' -- ' + text) if text else ''))
        return bool(condition)

    def warn(self, message: str, detail: Any = '') -> None:
        self.warnings.append(('%s: %s' % (self.section_name, message), str(detail)))
        print('  [WARN] %s%s' % (message, (' -- ' + str(detail)) if detail else ''))

    def equal(self, actual: Any, expected: Any, message: str) -> bool:
        return self.check(actual == expected, message,
                          'expected %r, got %r' % (expected, actual))

    def close(self, actual: Any, expected: float, message: str, tol: float = 1e-6) -> bool:
        try:
            ok = abs(float(actual) - float(expected)) <= tol
        except (TypeError, ValueError):
            ok = False
        return self.check(ok, message, 'expected %r +/- %g, got %r'
                          % (expected, tol, actual))


def read_text(path: Path) -> str:
    return path.read_text(encoding='utf-8')


def rel(path: Path, root: Path) -> str:
    try:
        return path.relative_to(root).as_posix()
    except ValueError:
        return path.as_posix()


def strip_cmake_comments(text: str) -> str:
    return '\n'.join(line.split('#', 1)[0] for line in text.splitlines())


# =====================================================================================
# 1. Layout and .gitignore
# =====================================================================================

def check_layout(root: Path, rep: Report) -> None:
    rep.section('Repository layout & .gitignore')
    src = root / 'src'
    expected_dirs = sorted(p for p in src.iterdir() if p.is_dir()) if src.is_dir() else []
    actual_names = sorted(p.name for p in expected_dirs)
    rep.equal(actual_names, sorted(EXPECTED_PACKAGES), 'src/ contains exactly the 8 expected packages')
    for pkg in sorted(EXPECTED_PACKAGES):
        rep.check((src / pkg / 'package.xml').is_file(), 'src/%s/package.xml exists' % pkg)

    gitignore = root / '.gitignore'
    if not rep.check(gitignore.is_file(), '.gitignore exists'):
        return
    lines = [ln.strip() for ln in read_text(gitignore).splitlines()
             if ln.strip() and not ln.strip().startswith('#')]
    normalized = {ln.lstrip('/').rstrip('/') for ln in lines}
    for entry in ('build/', 'install/', 'log/', '__pycache__/', '*.bag', '*.db3',
                  '*.mcap', '.vscode/', '.DS_Store'):
        rep.check(entry.rstrip('/') in normalized or entry in lines,
                  '.gitignore ignores %s' % entry)
    for entry in ('semantic_map.json', 'fault_bags/', 'metrics_output/'):
        rep.check(entry.rstrip('/') in normalized, '.gitignore ignores generated %s' % entry)


# =====================================================================================
# 2. package.xml, CMakeLists.txt, setup.py
# =====================================================================================

ROS_IMPORT_TO_PACKAGE = {
    'rclpy': 'rclpy',
    'sensor_msgs': 'sensor_msgs',
    'nav_msgs': 'nav_msgs',
    'geometry_msgs': 'geometry_msgs',
    'tf2_ros': 'tf2_ros',
    'action_msgs': 'action_msgs',
    'nav2_msgs': 'nav2_msgs',
    'std_msgs': 'std_msgs',
    'builtin_interfaces': 'builtin_interfaces',
    'cv_bridge': 'cv_bridge',
    'launch': 'launch',
    'launch_ros': 'launch_ros',
    'nav2_common': 'nav2_common',
    'xacro': 'xacro',
    'numpy': 'python3-numpy',
    'cv2': 'python3-opencv',
}

CMAKELISTS_SKIP_TOKENS = {
    'DESTINATION', 'COMPONENT', 'PERMISSIONS', 'CONFIGURATIONS', 'OPTIONAL',
    'EXCLUDE_FROM_ALL', 'USE_SOURCE_PERMISSIONS', 'FILES_MATCHING', 'PATTERN',
    'REGEX', 'EXCLUDE', 'RENAME', 'FILE_PERMISSIONS', 'DIRECTORY_PERMISSIONS',
}


def parse_package_xml(path: Path, rep: Report) -> Dict[str, Any]:
    info: Dict[str, Any] = {'name': None, 'deps': set(), 'build_type': None, 'ok': False}
    try:
        tree = ET.parse(path)
    except ET.ParseError as exc:
        rep.check(False, '%s is well-formed XML' % path.name, exc)
        return info
    pkg = tree.getroot()
    rep.equal(pkg.tag, 'package', '%s root is <package>' % rel(path, path.parents[2]))
    rep.equal(pkg.get('format'), '3', '%s uses package format 3' % path.parent.name)
    info['name'] = (pkg.findtext('name') or '').strip()
    info['version'] = (pkg.findtext('version') or '').strip()
    exp = pkg.find('export/build_type')
    info['build_type'] = (exp.text or '').strip() if exp is not None else None
    for tag in ('depend', 'build_depend', 'build_export_depend', 'exec_depend',
                'buildtool_depend', 'buildtool_export_depend', 'test_depend'):
        for el in pkg.findall(tag):
            if el.text and el.text.strip():
                info['deps'].add(el.text.strip())
    rep.check(bool(pkg.findtext('description', '').strip()), '%s has a description' % path.parent.name)
    rep.check(bool(pkg.findtext('maintainer', '').strip()), '%s has a maintainer' % path.parent.name)
    rep.check(bool(pkg.findtext('license', '').strip()), '%s has a license' % path.parent.name)
    info['ok'] = True
    return info


def _balanced_calls(text: str, command: str) -> List[str]:
    """Return the bodies of every `command(...)` call (comments stripped)."""
    bodies: List[str] = []
    pattern = re.compile(r'\b' + re.escape(command) + r'\s*\(')
    for match in pattern.finditer(text):
        depth = 1
        i = match.end()
        while i < len(text) and depth > 0:
            if text[i] == '(':
                depth += 1
            elif text[i] == ')':
                depth -= 1
            i += 1
        if depth == 0:
            bodies.append(text[match.end():i - 1])
    return bodies


def check_cmake_package(root: Path, pkg: str, rep: Report) -> None:
    pkg_dir = root / 'src' / pkg
    cmake = pkg_dir / 'CMakeLists.txt'
    if not rep.check(cmake.is_file(), '%s has CMakeLists.txt' % pkg):
        return
    text = strip_cmake_comments(read_text(cmake))
    rep.check('project(%s)' % pkg in text, '%s: project(%s)' % (pkg, pkg))
    rep.check('find_package(ament_cmake REQUIRED)' in text, '%s: find_package(ament_cmake REQUIRED)' % pkg)
    rep.check('ament_package()' in text, '%s: ament_package() called' % pkg)

    defined = {}
    for kind in ('executable', 'library'):
        for body in _balanced_calls(text, 'add_' + kind):
            tokens = body.split()
            if tokens:
                defined[tokens[0]] = tokens[1:]
    for target, srcs in defined.items():
        for src in [s for s in srcs if not s.startswith(('$', '-'))]:
            rep.check((pkg_dir / src).exists(), '%s: source for target %s exists: %s'
                      % (pkg, target, src))

    for body in _balanced_calls(text, 'install'):
        tokens = re.findall(r'"[^"]*"|\S+', body)
        mode = None
        for tok in tokens:
            if tok in ('DIRECTORY', 'PROGRAMS', 'FILES', 'TARGETS'):
                mode = tok
                continue
            if tok in CMAKELISTS_SKIP_TOKENS:
                if tok == 'DESTINATION':
                    mode = 'DESTINATION'
                continue
            if mode == 'DESTINATION':
                continue
            if mode in ('DIRECTORY', 'PROGRAMS', 'FILES'):
                path_tok = tok.strip('"')
                rep.check((pkg_dir / path_tok).exists(),
                          '%s: install(%s) path exists: %s' % (pkg, mode, path_tok))
            elif mode == 'TARGETS':
                rep.check(tok in defined, '%s: install(TARGETS) target defined: %s' % (pkg, tok))

    if pkg == 'mini_bot_interfaces':
        for body in _balanced_calls(text, 'rosidl_generate_interfaces'):
            files = re.findall(r'"([^"]+\.(?:msg|srv|action))"', body)
            rep.check(bool(files), 'mini_bot_interfaces: rosidl_generate_interfaces lists files')
            for f in files:
                rep.check((pkg_dir / f).is_file(), 'mini_bot_interfaces: interface file exists: %s' % f)
        rep.check('DEPENDENCIES' in text and 'action_msgs' in text,
                  'mini_bot_interfaces: interface dependencies declared')
        rep.check('rosidl_default_runtime' in text, 'mini_bot_interfaces: exports rosidl_default_runtime')


def _safe_eval(node: ast.AST, names: Dict[str, Any]) -> Any:
    """Evaluate small pure-Python literals used in setup.py / declare_parameter."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.List):
        return [_safe_eval(e, names) for e in node.elts]
    if isinstance(node, ast.Tuple):
        return tuple(_safe_eval(e, names) for e in node.elts)
    if isinstance(node, ast.Name):
        if node.id in names:
            return names[node.id]
        raise ValueError('unknown name %s' % node.id)
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) \
            and node.value.id == 'math':
        return getattr(math, node.attr)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        val = _safe_eval(node.operand, names)
        return -val if isinstance(node.op, ast.USub) else +val
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
        left, right = _safe_eval(node.left, names), _safe_eval(node.right, names)
        if isinstance(node.op, ast.Add):
            return left + right
        if isinstance(node.op, ast.Sub):
            return left - right
        if isinstance(node.op, ast.Mult):
            return left * right
        return left / right
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
            and node.func.attr == 'join' and isinstance(node.func.value, ast.Name) \
            and node.func.value.id == 'os':
        parts = [_safe_eval(a, names) for a in node.args]
        return '/'.join(str(p).replace('\\', '/') for p in parts)
    raise ValueError('unsupported expression')


def check_python_package(root: Path, pkg: str, rep: Report) -> None:
    pkg_dir = root / 'src' / pkg
    setup_py = pkg_dir / 'setup.py'
    setup_cfg = pkg_dir / 'setup.cfg'
    resource = pkg_dir / 'resource' / pkg
    if not rep.check(setup_py.is_file(), '%s has setup.py' % pkg):
        return
    rep.check(setup_cfg.is_file(), '%s has setup.cfg' % pkg)
    rep.check(resource.is_file(), '%s has resource/%s marker' % (pkg, pkg))
    if setup_cfg.is_file():
        cfg = read_text(setup_cfg)
        rep.check('[develop]' in cfg and 'script_dir=$base/lib/%s' % pkg in cfg,
                  '%s: setup.cfg develop script_dir' % pkg)
        rep.check('[install]' in cfg and 'install_scripts=$base/lib/%s' % pkg in cfg,
                  '%s: setup.cfg install install_scripts' % pkg)

    tree = ast.parse(read_text(setup_py), filename=str(setup_py))
    names: Dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and isinstance(node.targets[0], ast.Name):
            try:
                names[node.targets[0].id] = _safe_eval(node.value, names)
            except ValueError:
                pass
    rep.equal(names.get('package_name'), pkg, '%s: setup.py package_name' % pkg)

    setup_calls = [n for n in ast.walk(tree)
                   if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                   and n.func.id == 'setup']
    if not rep.check(len(setup_calls) == 1, '%s: setup() called once' % pkg):
        return
    call = setup_calls[0]
    kw = {k.arg: k.value for k in call.keywords if k.arg}
    rep.check('find_packages' in ast.unparse(kw.get('packages', ast.Pass())),
              '%s: uses find_packages()' % pkg)

    data_files = kw.get('data_files')
    if rep.check(isinstance(data_files, ast.List), '%s: data_files declared' % pkg):
        for entry in data_files.elts:
            if not (isinstance(entry, ast.Tuple) and len(entry.elts) == 2):
                continue
            dest = entry.elts[0]
            dest_s = dest.value if isinstance(dest, ast.Constant) else ast.unparse(dest)
            src = entry.elts[1]
            srcs = src.elts if isinstance(src, ast.List) else [src]
            for s in srcs:
                try:
                    val = _safe_eval(s, names)
                except ValueError:
                    val = None
                if isinstance(val, str):
                    if any(ch in val for ch in '*?['):
                        matches = list(pkg_dir.glob(val))
                        rep.check(bool(matches), '%s: data_files glob %s matches' % (pkg, val))
                    else:
                        rep.check((pkg_dir / val).exists(),
                                  '%s: data_files source exists: %s' % (pkg, val))
        rep.check(any(isinstance(e, ast.Constant) and e.value == 'package.xml'
                      for e in ast.walk(data_files)), '%s: installs package.xml' % pkg)
        rep.check(any(isinstance(e, ast.Constant) and isinstance(e.value, str)
                      and e.value.startswith('share/ament_index/resource_index/packages')
                      for e in ast.walk(data_files)), '%s: installs package marker' % pkg)
    else:
        rep.check(False, '%s: data_files declared' % pkg)

    entry_points = kw.get('entry_points')
    scripts: List[str] = []
    if rep.check(entry_points is not None, '%s: entry_points declared' % pkg):
        for node in ast.walk(entry_points):
            if isinstance(node, ast.Constant) and isinstance(node.value, str) and '=' in node.value:
                scripts.append(node.value)
    for item in scripts:
        exe, _, target = item.partition('=')
        module, _, func = target.strip().partition(':')
        mod_path = pkg_dir / (module.replace('.', '/') + '.py')
        rep.check(mod_path.is_file(), '%s: console script %s -> module exists' % (pkg, exe.strip()))
        if mod_path.is_file():
            mod_tree = ast.parse(read_text(mod_path), filename=str(mod_path))
            funcs = {n.name for n in mod_tree.body if isinstance(n, ast.FunctionDef)}
            rep.check(func in funcs, '%s: console script %s function %s exists'
                      % (pkg, exe.strip(), func.strip()))


def collect_imports(py_path: Path) -> Set[str]:
    mods: Set[str] = set()
    tree = ast.parse(read_text(py_path), filename=str(py_path))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                mods.add(alias.name.split('.')[0])
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            root = node.module.split('.')[0]
            mods.add(root)
            if root == 'mini_bot_interfaces':
                mods.add('mini_bot_interfaces')
            if node.module.startswith('mini_bot_') and node.module.split('.')[0] != root:
                mods.add(node.module.split('.')[0])
    return mods


def check_packages(root: Path, rep: Report) -> Dict[str, Dict[str, Any]]:
    rep.section('package.xml, CMakeLists.txt and setup.py')
    infos: Dict[str, Dict[str, Any]] = {}
    for pkg, expected_type in sorted(EXPECTED_PACKAGES.items()):
        pkg_dir = root / 'src' / pkg
        info = parse_package_xml(pkg_dir / 'package.xml', rep)
        infos[pkg] = info
        rep.equal(info['name'], pkg, '%s: package.xml name matches directory' % pkg)
        rep.equal(info['build_type'], expected_type, '%s: build_type is %s' % (pkg, expected_type))
        if expected_type == 'ament_cmake':
            check_cmake_package(root, pkg, rep)
        else:
            check_python_package(root, pkg, rep)

    # Internal dependency integrity
    for pkg, info in infos.items():
        for dep in sorted(d for d in info['deps'] if d.startswith('mini_bot_')):
            rep.check(dep in EXPECTED_PACKAGES, '%s: internal dependency %s exists' % (pkg, dep))
            rep.check(dep != pkg, '%s: does not depend on itself' % pkg)

    # Dependency cycle check
    graph = {pkg: {d for d in info['deps'] if d in EXPECTED_PACKAGES}
             for pkg, info in infos.items()}
    state: Dict[str, int] = {}

    def visit(node: str) -> bool:
        state[node] = 1
        for nxt in graph.get(node, ()):
            if state.get(nxt) == 1:
                return False
            if state.get(nxt, 0) == 0 and not visit(nxt):
                return False
        state[node] = 2
        return True
    rep.check(all(visit(p) for p in graph), 'internal package dependency graph is acyclic')

    # ROS/Python imports vs package.xml exec_depend (Python packages + scripts)
    for pkg in sorted(EXPECTED_PACKAGES):
        pkg_dir = root / 'src' / pkg
        py_files = [p for p in pkg_dir.rglob('*.py') if 'test' not in p.parts]
        deps = infos[pkg]['deps']
        missing: Dict[str, Set[str]] = {}
        for py_file in py_files:
            try:
                mods = collect_imports(py_file)
            except SyntaxError:
                continue  # reported in the Python section
            for mod in mods:
                if mod.startswith('mini_bot_') and mod != pkg:
                    resp = mod
                else:
                    resp = ROS_IMPORT_TO_PACKAGE.get(mod)
                if resp and resp != pkg and resp not in deps:
                    missing.setdefault(resp, set()).add(rel(py_file, root))
        rep.check(not missing, '%s: package.xml covers all ROS/Python imports' % pkg,
                  '; '.join('%s needed by %s' % (k, sorted(v)) for k, v in sorted(missing.items())))

    bringup_deps = infos['mini_bot_bringup']['deps']
    for dep in ('launch', 'launch_ros', 'xacro', 'robot_state_publisher', 'gazebo_ros',
                'gazebo_ros2_control', 'gazebo_plugins', 'controller_manager',
                'diff_drive_controller', 'joint_state_broadcaster', 'topic_tools',
                'slam_toolbox', 'nav2_common', 'nav2_controller', 'nav2_planner',
                'nav2_behaviors', 'nav2_bt_navigator', 'nav2_lifecycle_manager', 'rviz2',
                'rosbag2', 'mini_bot_interfaces', 'mini_bot_description',
                'mini_bot_control', 'mini_bot_slam', 'mini_bot_perception',
                'mini_bot_nav', 'mini_bot_bt'):
        rep.check(dep in bringup_deps, 'mini_bot_bringup: exec_depend %s' % dep)
    rep.check('micro_ros_agent' not in bringup_deps,
              'mini_bot_bringup: micro_ros_agent is optional (not a rosdep dependency)')
    rep.check('rosbag2' in infos['mini_bot_bt']['deps'],
              'mini_bot_bt: rosbag2 exec_depend for fault bag capture')
    return infos


# =====================================================================================
# 3. XML / Xacro
# =====================================================================================

def local_tag(tag: str) -> str:
    return tag.split('}', 1)[1] if '}' in tag else tag


def parse_xml_file(path: Path, rep: Report) -> Optional[ET.Element]:
    try:
        return ET.parse(path).getroot()
    except ET.ParseError as exc:
        rep.check(False, '%s is well-formed XML' % path.name, exc)
        return None


def _eval_expr_node(node: ast.AST, env: Dict[str, Any]) -> float:
    if isinstance(node, ast.Expression):
        return _eval_expr_node(node.body, env)
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id == 'pi':
            return math.pi
        if node.id in env and isinstance(env[node.id], (int, float)):
            return float(env[node.id])
        raise ValueError('unknown identifier %s' % node.id)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        value = _eval_expr_node(node.operand, env)
        return -value if isinstance(node.op, ast.USub) else value
    if isinstance(node, ast.BinOp):
        left = _eval_expr_node(node.left, env)
        right = _eval_expr_node(node.right, env)
        ops = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b,
               ast.Mult: lambda a, b: a * b, ast.Div: lambda a, b: a / b,
               ast.Pow: lambda a, b: a ** b}
        for kind, fn in ops.items():
            if isinstance(node.op, kind):
                return fn(left, right)
    raise ValueError('unsupported xacro expression')


def eval_xacro_expr(expr: str, env: Dict[str, Any]) -> float:
    node = ast.parse(expr.strip(), mode='eval')
    return _eval_expr_node(node, env)


def xacro_property_env(root: ET.Element) -> Dict[str, Any]:
    env: Dict[str, Any] = {}
    for el in root.iter(XACRO + 'property'):
        name = el.get('name')
        value = el.get('value')
        if not name or value is None:
            continue
        match = re.fullmatch(r'\$\{(.*)\}', value.strip(), flags=re.S)
        if match:
            try:
                env[name] = eval_xacro_expr(match.group(1), env)
            except (ValueError, SyntaxError, ZeroDivisionError):
                env[name] = value
        else:
            try:
                env[name] = float(value)
            except ValueError:
                env[name] = value
    return env


def parse_vec3(text: Optional[str], env: Dict[str, Any]) -> Optional[Tuple[float, float, float]]:
    if text is None:
        return None
    values: List[float] = []
    for token in re.findall(r'\$\{[^}]*\}|\S+', text):
        match = re.fullmatch(r'\$\{(.*)\}', token, flags=re.S)
        try:
            values.append(eval_xacro_expr(match.group(1) if match else token, env))
        except (ValueError, SyntaxError, ZeroDivisionError):
            return None
    return tuple(values) if len(values) == 3 else None


def _vec_close(actual: Optional[Tuple[float, float, float]],
               expected: Tuple[float, float, float], tol: float = 1e-6) -> bool:
    return actual is not None and all(abs(a - e) <= tol for a, e in zip(actual, expected))


def check_xml_and_xacro(root: Path, rep: Report) -> Dict[str, ET.Element]:
    rep.section('XML / Xacro integrity')
    xml_files = sorted(p for p in root.rglob('*') if p.is_file() and '.git' not in p.parts
                       and p.suffix in ('.xml', '.xacro', '.world'))
    roots: Dict[str, ET.Element] = {}
    for path in xml_files:
        parsed = parse_xml_file(path, rep)
        if parsed is not None:
            roots[rel(path, root)] = parsed
    rep.check(len(roots) == len(xml_files), 'all XML/Xacro/world files parse (%d files)' % len(xml_files))

    desc = root / 'src' / 'mini_bot_description' / 'urdf'
    xacro_files = sorted(desc.glob('*.xacro'))
    rep.equal([p.name for p in xacro_files],
              ['gazebo_plugins.xacro', 'mini_bot.urdf.xacro', 'ros2_control.xacro'],
              'mini_bot_description/urdf contains the 3 xacro files')

    parsed_xacros: Dict[str, ET.Element] = {}
    for path in xacro_files:
        parsed = parse_xml_file(path, rep)
        if parsed is not None:
            parsed_xacros[path.name] = parsed
    if not rep.check(len(parsed_xacros) == len(xacro_files), 'all xacro files parse'):
        return {}

    # ---- includes, macros, args, expressions -------------------------------------
    macro_names: Set[str] = set()
    macro_params: Set[str] = set()
    for parsed in parsed_xacros.values():
        for el in parsed.iter(XACRO + 'macro'):
            if el.get('name'):
                macro_names.add(el.get('name'))
            for token in (el.get('params') or '').split():
                macro_params.add(re.split(r':?=', token, maxsplit=1)[0])

    for name, parsed in parsed_xacros.items():
        defined_macros = {el.get('name') for el in parsed.iter(XACRO + 'macro') if el.get('name')}
        props = [el.get('name') for el in parsed.iter(XACRO + 'property') if el.get('name')]
        args = {el.get('name'): el.get('default') for el in parsed.iter(XACRO + 'arg')}

        # includes
        for el in parsed.iter(XACRO + 'include'):
            filename = el.get('filename') or ''
            m = re.match(r'\$\(find ([^)]+)\)/(.*)', filename)
            if rep.check(m is not None, '%s: include uses $(find pkg)/path' % name, filename):
                pkg_dir = root / 'src' / m.group(1)
                rep.check((pkg_dir / m.group(2)).is_file(),
                          '%s: include target exists: %s' % (name, filename))

        # macro calls
        for el in parsed.iter():
            if not el.tag.startswith(XACRO):
                continue
            tag = local_tag(el.tag)
            if tag in ('property', 'macro', 'arg', 'include', 'if', 'unless', 'loop', 'call',
                       'insert_block', 'block'):
                continue
            rep.check(tag in macro_names, '%s: xacro macro <%s> is defined' % (name, tag))

        # arg references $(arg X)
        text_all = read_text_xacro(desc / name)
        for arg_ref in set(re.findall(r'\$\(arg ([^)\s]+)\)', text_all)):
            rep.check(arg_ref in args, '%s: $(arg %s) is declared' % (name, arg_ref))
        if name == 'mini_bot.urdf.xacro':
            rep.check(set(args) >= {'use_sim', 'controllers_yaml'},
                      'mini_bot.urdf.xacro: declares use_sim and controllers_yaml args')

        # ${...} identifiers resolve to a property, macro param, or pi
        allowed = set(props) | macro_params | {'pi'}
        for expr in set(re.findall(r'\$\{([^}]*)\}', text_all)):
            idents = set(re.findall(r'[A-Za-z_][A-Za-z0-9_]*', expr))
            unknown = idents - allowed
            rep.check(not unknown, '%s: xacro expression identifiers defined' % name,
                      '${%s} uses %s' % (expr.strip(), sorted(unknown)))

    # ---- URDF geometry contract ---------------------------------------------------
    urdf = parsed_xacros['mini_bot.urdf.xacro']
    env = xacro_property_env(urdf)
    rep.close(env.get('wheel_radius'), 0.04, 'URDF wheel_radius = 0.04')
    rep.close(env.get('wheel_y_offset'), 0.105, 'URDF wheel_y_offset = 0.105')
    rep.close(env.get('wheel_separation'), 0.21, 'URDF wheel_separation = 0.21')
    rep.close(env.get('base_link_z'), 0.075, 'URDF base_link_z = 0.075')
    rep.close(env.get('laser_x_offset'), 0.015, 'URDF laser_x_offset = 0.015')
    rep.close(env.get('laser_z_offset'), 0.091, 'URDF laser_z_offset = 0.091')
    rep.close(env.get('camera_x_offset'), 0.079, 'URDF camera_x_offset = 0.079')
    rep.close(env.get('camera_z_offset'), 0.043, 'URDF camera_z_offset = 0.043')
    rep.close(env.get('imu_z_offset'), 0.045, 'URDF imu_z_offset = 0.045')
    rep.close(env.get('base_link_z', 0) + env.get('camera_z_offset', 0), 0.118,
              'URDF camera height above floor = 0.118 m (matches semantic_mapper fallback)')

    links = {el.get('name') for el in urdf.findall('link') if el.get('name')}
    rep.equal(links, EXPECTED_URDF_LINKS, 'URDF links match the expected frame set')
    joints = {}
    for el in urdf.findall('joint'):
        jname = el.get('name')
        origin = el.find('origin')
        axis = el.find('axis')
        joints[jname] = {
            'type': el.get('type'),
            'parent': el.find('parent').get('link') if el.find('parent') is not None else None,
            'child': el.find('child').get('link') if el.find('child') is not None else None,
            'xyz': parse_vec3(origin.get('xyz') if origin is not None else None, env),
            'rpy': parse_vec3(origin.get('rpy') if origin is not None else None, env),
            'axis': parse_vec3(axis.get('xyz') if axis is not None else None, env),
        }

    expected_joints = {
        'base_footprint_to_base_link': ('fixed', 'base_footprint', 'base_link'),
        'left_wheel_joint': ('continuous', 'base_link', 'left_wheel_link'),
        'right_wheel_joint': ('continuous', 'base_link', 'right_wheel_link'),
        'caster_joint': ('fixed', 'base_link', 'caster_link'),
        'front_caster_joint': ('fixed', 'base_link', 'front_caster_link'),
        'imu_joint': ('fixed', 'base_link', 'imu_link'),
        'laser_joint': ('fixed', 'base_link', 'laser_frame'),
        'camera_joint': ('fixed', 'base_link', 'camera_link'),
        'camera_optical_joint': ('fixed', 'camera_link', 'camera_optical_frame'),
    }
    rep.equal(set(joints), set(expected_joints), 'URDF joint names match the expected set')
    for jname, (jtype, parent, child) in expected_joints.items():
        j = joints.get(jname)
        if j is None:
            continue
        rep.equal((j['type'], j['parent'], j['child']), (jtype, parent, child),
                  'URDF joint %s: %s %s -> %s' % (jname, jtype, parent, child))

    for side in ('left', 'right'):
        j = joints.get('%s_wheel_joint' % side)
        if j:
            rep.check(_vec_close(j['axis'], (0.0, 1.0, 0.0)),
                      'URDF %s_wheel_joint axis is 0 1 0' % side)
            y_sign = 1.0 if side == 'left' else -1.0
            rep.check(_vec_close(j['xyz'], (0.0, 0.105 * y_sign, 0.04 - 0.075)),
                      'URDF %s_wheel_joint origin xyz matches wheel geometry' % side, j['xyz'])

    def origin_check(jname: str, xyz: Tuple[float, float, float],
                     rpy: Optional[Tuple[float, float, float]] = None) -> None:
        j = joints.get(jname)
        if not j:
            return
        rep.check(_vec_close(j['xyz'], xyz), 'URDF %s origin xyz = %s' % (jname, xyz), j['xyz'])
        if rpy is not None:
            rep.check(_vec_close(j['rpy'], rpy), 'URDF %s origin rpy = %s' % (jname, rpy), j['rpy'])

    origin_check('base_footprint_to_base_link', (0.0, 0.0, 0.075))
    origin_check('caster_joint', (-0.070, 0.0, 0.006 - 0.075))
    origin_check('front_caster_joint', (0.070, 0.0, 0.006 - 0.075))
    origin_check('imu_joint', (0.0, 0.0, 0.045))
    origin_check('laser_joint', (0.015, 0.0, 0.091))
    origin_check('camera_joint', (0.079, 0.0, 0.043))
    origin_check('camera_optical_joint', (0.0, 0.0, 0.0), (-math.pi / 2.0, 0.0, -math.pi / 2.0))

    # kinematic tree: single root, every link reachable, one parent per link
    children: Dict[str, List[str]] = {}
    parent_count: Dict[str, int] = {ln: 0 for ln in links}
    for j in joints.values():
        if j['parent'] in links and j['child'] in links:
            children.setdefault(j['parent'], []).append(j['child'])
            parent_count[j['child']] += 1
    roots_found = sorted(ln for ln in links if parent_count.get(ln, 0) == 0)
    rep.equal(roots_found, ['base_footprint'], 'URDF has a single root link: base_footprint')
    for ln in links:
        if ln != 'base_footprint':
            rep.check(parent_count.get(ln) == 1, 'URDF link %s has exactly one parent joint' % ln)
    seen: Set[str] = set()
    stack = ['base_footprint']
    while stack:
        cur = stack.pop()
        if cur in seen:
            continue
        seen.add(cur)
        stack.extend(children.get(cur, []))
    rep.equal(seen, links, 'URDF links form one connected tree from base_footprint')

    # conditional blocks: ros2_control + gazebo plugins only when use_sim is true
    if_block = None
    for el in urdf.iter(XACRO + 'if'):
        if (el.get('value') or '').strip() == '$(arg use_sim)':
            if_block = el
    rep.check(if_block is not None, 'URDF wraps sim-only blocks in <xacro:if value="$(arg use_sim)">')
    if if_block is not None:
        calls = {local_tag(c.tag) for c in if_block.iter() if c.tag.startswith(XACRO)}
        rep.check({'mini_bot_ros2_control', 'mini_bot_gazebo_plugins'} <= calls,
                  'URDF use_sim block includes ros2_control and gazebo plugin macros')

    # ---- ros2_control.xacro -------------------------------------------------------
    r2c = parsed_xacros['ros2_control.xacro']
    uses = {el.get('name'): el for el in r2c.iter('ros2_control')}
    rep.check('GazeboSystem' in uses, 'ros2_control.xacro: GazeboSystem control block exists')
    if 'GazeboSystem' in uses:
        block = uses['GazeboSystem']
        rep.equal(block.get('type'), 'system', 'ros2_control: type="system"')
        hw = block.find('hardware/plugin')
        rep.equal(hw.text.strip() if hw is not None and hw.text else None,
                  'gazebo_ros2_control/GazeboSystem', 'ros2_control hardware plugin')
        r2c_joints = {}
        for j in block.findall('joint'):
            r2c_joints[j.get('name')] = (
                {ci.get('name') for ci in j.findall('command_interface')},
                {si.get('name') for si in j.findall('state_interface')},
            )
        rep.equal(set(r2c_joints), {'left_wheel_joint', 'right_wheel_joint'},
                  'ros2_control joints match URDF driven wheels')
        for jname, (cmd, state) in r2c_joints.items():
            rep.check('velocity' in cmd, 'ros2_control %s: velocity command interface' % jname)
            rep.check({'position', 'velocity'} <= state,
                      'ros2_control %s: position + velocity state interfaces' % jname)

    # ---- gazebo_plugins.xacro -----------------------------------------------------
    gz = parsed_xacros['gazebo_plugins.xacro']
    namespaces = [(el.text or '').strip() for el in gz.iter('namespace')]
    remaps = [(el.text or '').strip() for el in gz.iter('remapping')]
    frames = [(el.text or '').strip() for el in gz.iter('frame_name')]
    plugin_files = [el.get('filename') for el in gz.iter('plugin')]
    sensor_types = {el.get('type') for el in gz.iter('sensor')}
    rep.check(len(namespaces) == 4 and all(ns == '/bot_1' for ns in namespaces),
              'gazebo_plugins.xacro: all 4 plugin blocks use namespace /bot_1', namespaces)
    for r in ('/tf:=/bot_1/tf', '/tf_static:=/bot_1/tf_static',
              '/bot_1/diff_drive_controller/odom:=/bot_1/odom', '~/out:=scan', '~/out:=imu'):
        rep.check(r in remaps, 'gazebo_plugins.xacro: remapping %s' % r, remaps)
    rep.check('laser_frame' in frames, 'gazebo_plugins.xacro: laser frame_name is laser_frame', frames)
    rep.check('camera_optical_frame' in frames,
              'gazebo_plugins.xacro: camera frame_name is camera_optical_frame', frames)
    for plugin in ('libgazebo_ros2_control.so', 'libgazebo_ros_ray_sensor.so',
                   'libgazebo_ros_imu_sensor.so', 'libgazebo_ros_camera.so'):
        rep.check(plugin in plugin_files, 'gazebo_plugins.xacro: plugin %s' % plugin, plugin_files)
    rep.check({'ray', 'imu', 'camera'} <= sensor_types,
              'gazebo_plugins.xacro: ray, imu and camera sensors defined', sorted(sensor_types))
    return parsed_xacros


def read_text_xacro(path: Path) -> str:
    return read_text(path)


# =====================================================================================
# 4. YAML configs and frame/topic contract
# =====================================================================================

def check_yaml_configs(root: Path, rep: Report) -> Dict[str, Any]:
    rep.section('YAML configs & frame/topic contract')
    if yaml is None:
        rep.check(False, 'PyYAML is installed', 'pip install pyyaml')
        return {}
    configs: Dict[str, Any] = {}
    for path in sorted(root.rglob('*.yaml')):
        if '.git' in path.parts:
            continue
        try:
            data = yaml.safe_load(read_text(path))
        except yaml.YAMLError as exc:
            rep.check(False, '%s is valid YAML' % rel(path, root), exc)
            continue
        ok = isinstance(data, dict)
        rep.check(ok, '%s parses to a mapping' % rel(path, root))
        configs[rel(path, root)] = data

    # ---- diff_drive_controller.yaml ----------------------------------------------
    dd = configs.get('src/mini_bot_control/config/diff_drive_controller.yaml')
    if rep.check(isinstance(dd, dict), 'diff_drive_controller.yaml loaded'):
        cm = dd.get('/bot_1/controller_manager', {}).get('ros__parameters', {})
        rep.equal(cm.get('update_rate'), 100, 'controller_manager update_rate = 100')
        rep.equal(cm.get('joint_state_broadcaster', {}).get('type'),
                  'joint_state_broadcaster/JointStateBroadcaster',
                  'joint_state_broadcaster controller type')
        rep.equal(cm.get('diff_drive_controller', {}).get('type'),
                  'diff_drive_controller/DiffDriveController',
                  'diff_drive_controller controller type')

        jsb = dd.get('/bot_1/joint_state_broadcaster', {}).get('ros__parameters', {})
        rep.equal(jsb.get('joints'), ['left_wheel_joint', 'right_wheel_joint'],
                  'joint_state_broadcaster joints match URDF')
        rep.check(jsb.get('use_local_topics') is False,
                  'joint_state_broadcaster publishes on /bot_1/joint_states')

        ctrl = dd.get('/bot_1/diff_drive_controller', {}).get('ros__parameters', {})
        rep.equal(ctrl.get('left_wheel_names'), ['left_wheel_joint'], 'diff_drive left_wheel_names')
        rep.equal(ctrl.get('right_wheel_names'), ['right_wheel_joint'], 'diff_drive right_wheel_names')
        rep.close(ctrl.get('wheel_separation'), 0.21, 'diff_drive wheel_separation = 0.21 m')
        rep.close(ctrl.get('wheel_radius'), 0.04, 'diff_drive wheel_radius = 0.04 m')
        rep.equal(ctrl.get('odom_frame_id'), 'odom', 'diff_drive odom_frame_id = odom')
        rep.equal(ctrl.get('base_frame_id'), 'base_footprint',
                  'diff_drive base_frame_id = base_footprint')
        rep.check(ctrl.get('tf_frame_prefix_enable') is False,
                  'diff_drive tf_frame_prefix_enable = false')
        rep.equal(ctrl.get('tf_frame_prefix'), '', 'diff_drive tf_frame_prefix empty')
        rep.check(ctrl.get('enable_odom_tf') is True, 'diff_drive enable_odom_tf = true')
        rep.check(ctrl.get('use_stamped_vel') is False, 'diff_drive use_stamped_vel = false')
        rep.close(ctrl.get('cmd_vel_timeout'), 0.5, 'diff_drive cmd_vel_timeout = 0.5 s')
        rep.close(ctrl.get('linear.x.max_velocity'), 0.35, 'diff_drive max linear velocity 0.35')
        rep.close(ctrl.get('angular.z.max_velocity'), 1.2, 'diff_drive max angular velocity 1.2')

    # ---- slam_toolbox_online_async.yaml ------------------------------------------
    sl = configs.get('src/mini_bot_slam/config/slam_toolbox_online_async.yaml')
    if rep.check(isinstance(sl, dict), 'slam_toolbox_online_async.yaml loaded'):
        params = sl.get('/bot_1/slam_toolbox', {}).get('ros__parameters', {})
        rep.equal(params.get('map_frame'), 'map', 'slam_toolbox map_frame = map')
        rep.equal(params.get('odom_frame'), 'odom', 'slam_toolbox odom_frame = odom')
        rep.equal(params.get('base_frame'), 'base_footprint',
                  'slam_toolbox base_frame = base_footprint')
        rep.equal(params.get('scan_topic'), '/bot_1/scan', 'slam_toolbox scan_topic = /bot_1/scan')
        rep.equal(params.get('mode'), 'mapping', "slam_toolbox mode = mapping")
        rep.close(params.get('resolution'), 0.05, 'slam_toolbox resolution 0.05 m')
        rep.check(float(params.get('transform_publish_period', 0)) > 0,
                  'slam_toolbox transform_publish_period set')

    # ---- nav2_params.yaml ---------------------------------------------------------
    nav = configs.get('src/mini_bot_nav/config/nav2_params.yaml')
    if rep.check(isinstance(nav, dict), 'nav2_params.yaml loaded'):
        for key in ('/bot_1/bt_navigator', '/bot_1/controller_server',
                    '/bot_1/local_costmap/local_costmap',
                    '/bot_1/global_costmap/global_costmap', '/bot_1/planner_server',
                    '/bot_1/behavior_server'):
            rep.check(key in nav and 'ros__parameters' in nav[key],
                      'nav2_params.yaml has %s.ros__parameters' % key)

        bt = nav.get('/bot_1/bt_navigator', {}).get('ros__parameters', {})
        rep.equal(bt.get('global_frame'), 'map', 'bt_navigator global_frame = map')
        rep.equal(bt.get('robot_base_frame'), 'base_footprint',
                  'bt_navigator robot_base_frame = base_footprint')
        rep.equal(bt.get('odom_topic'), '/bot_1/odom', 'bt_navigator odom_topic = /bot_1/odom')
        plugin_libs = bt.get('plugin_lib_names', [])
        rep.check(isinstance(plugin_libs, list) and len(plugin_libs) > 30,
                  'bt_navigator lists Nav2 BT plugin libraries')

        cs = nav.get('/bot_1/controller_server', {}).get('ros__parameters', {})
        rep.equal(cs.get('odom_topic'), '/bot_1/odom', 'controller_server odom_topic = /bot_1/odom')
        rep.equal(cs.get('controller_plugins'), ['FollowPath'], 'controller_server FollowPath plugin')
        rep.equal(cs.get('FollowPath', {}).get('plugin'), 'dwb_core::DWBLocalPlanner',
                  'FollowPath uses DWB local planner')
        rep.close(cs.get('FollowPath', {}).get('max_vel_x'), 0.30,
                  'DWB max_vel_x = 0.30 m/s')
        rep.equal(cs.get('general_goal_checker', {}).get('stateful'), True,
                  'general_goal_checker stateful')

        lc = nav.get('/bot_1/local_costmap/local_costmap', {}).get('ros__parameters', {})
        gc = nav.get('/bot_1/global_costmap/global_costmap', {}).get('ros__parameters', {})
        rep.equal(lc.get('global_frame'), 'odom', 'local_costmap global_frame = odom')
        rep.equal(lc.get('robot_base_frame'), 'base_footprint',
                  'local_costmap robot_base_frame = base_footprint')
        rep.equal(gc.get('global_frame'), 'map', 'global_costmap global_frame = map')
        rep.equal(gc.get('robot_base_frame'), 'base_footprint',
                  'global_costmap robot_base_frame = base_footprint')
        rep.close(lc.get('robot_radius'), 0.18, 'local_costmap robot_radius = 0.18 m')
        rep.close(gc.get('robot_radius'), 0.18, 'global_costmap robot_radius = 0.18 m')
        lc_scan = lc.get('voxel_layer', {}).get('scan', {})
        gc_scan = gc.get('obstacle_layer', {}).get('scan', {})
        rep.equal(lc_scan.get('topic'), '/bot_1/scan', 'local costmap scan topic = /bot_1/scan')
        rep.equal(gc_scan.get('topic'), '/bot_1/scan', 'global costmap scan topic = /bot_1/scan')
        rep.equal(lc_scan.get('sensor_frame'), 'laser_frame',
                  'local costmap scan sensor_frame = laser_frame')
        rep.equal(gc_scan.get('sensor_frame'), 'laser_frame',
                  'global costmap scan sensor_frame = laser_frame')
        rep.equal(gc.get('static_layer', {}).get('plugin'), 'nav2_costmap_2d::StaticLayer',
                  'global costmap static_layer plugin')
        rep.check(gc.get('static_layer', {}).get('map_subscribe_transient_local') is True,
                  'global costmap static layer subscribes transient local')

        ps = nav.get('/bot_1/planner_server', {}).get('ros__parameters', {})
        rep.equal(ps.get('planner_plugins'), ['GridBased'], 'planner_server GridBased plugin')
        rep.equal(ps.get('GridBased', {}).get('plugin'), 'nav2_navfn_planner/NavfnPlanner',
                  'GridBased uses NavfnPlanner')

        bs = nav.get('/bot_1/behavior_server', {}).get('ros__parameters', {})
        rep.equal(bs.get('global_frame'), 'odom', 'behavior_server global_frame = odom')
        rep.equal(bs.get('robot_base_frame'), 'base_footprint',
                  'behavior_server robot_base_frame = base_footprint')
        rep.check('Spin' in str(bs.get('spin', {}).get('plugin', '')),
                  'behavior_server spin plugin configured')
        rep.check('BackUp' in str(bs.get('backup', {}).get('plugin', '')),
                  'behavior_server backup plugin configured')

        # all frame values used by Nav2 must be real URDF frames
        urdf_frames = EXPECTED_URDF_LINKS | {'map', 'odom'}
        frame_values: Dict[str, str] = {}

        def collect_frames(value: Any, prefix: str) -> None:
            if not isinstance(value, dict):
                return
            for k, v in value.items():
                if k in ('global_frame', 'robot_base_frame', 'sensor_frame') \
                        and isinstance(v, str):
                    frame_values['%s.%s' % (prefix, k)] = v
                elif isinstance(v, dict):
                    collect_frames(v, '%s.%s' % (prefix, k))

        for section_name, section in nav.items():
            if not (isinstance(section, dict) and 'ros__parameters' in section):
                continue
            # frame keys may also be nested under node keys such as
            # local_costmap / global_costmap in the Nav2 params file.
            for sub_name, sub in section.items():
                collect_frames(sub, '%s.%s' % (section_name, sub_name))
        # costmaps are separate nodes: keys are nested nodes at top level too.
        bad_frames = {k: v for k, v in frame_values.items() if v not in urdf_frames}
        rep.check(not bad_frames, 'all Nav2 frame names exist in the URDF frame set', bad_frames)
        rep.check(len(frame_values) >= 10, 'Nav2 frame values were discovered (%d)' % len(frame_values))

    # ---- RViz configuration -------------------------------------------------------
    rviz_path = root / 'src/mini_bot_bringup/rviz/view_bot.rviz'
    if rep.check(rviz_path.is_file(), 'view_bot.rviz exists'):
        rviz_text = read_text(rviz_path)
        for token in ('Fixed Frame: map', '/bot_1/robot_description', '/bot_1/scan',
                      '/bot_1/map', '/bot_1/plan', '/bot_1/odom',
                      '/bot_1/global_costmap/costmap', '/bot_1/local_costmap/costmap',
                      '/bot_1/clicked_point'):
            rep.check(token in rviz_text, 'view_bot.rviz references %s' % token)
        if yaml is not None:
            try:
                data = yaml.safe_load(rviz_text)
                rep.check(isinstance(data, dict), 'view_bot.rviz is valid YAML')
            except yaml.YAMLError as exc:
                rep.check(False, 'view_bot.rviz is valid YAML', exc)

    # ---- sim world ----------------------------------------------------------------
    world = root / 'src/mini_bot_bringup/worlds/arena.world'
    if rep.check(world.is_file(), 'arena.world exists'):
        text = read_text(world)
        for token in ('<sdf version="1.6">', '<world name="mini_bot_arena">',
                      'model://sun', 'model://ground_plane', 'wall_north', 'wall_south',
                      'wall_east', 'wall_west', 'prop_crate', 'prop_cylinder',
                      'prop_partition', 'prop_pedestal', '<physics'):
            rep.check(token in text, 'arena.world contains %s' % token)
    return configs


# =====================================================================================
# 5. Python nodes: 3.10 syntax, parameters, topics/frames
# =====================================================================================

def declared_parameters(tree: ast.AST) -> Dict[str, Any]:
    params: Dict[str, Any] = {}
    names = {'math': math}
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'declare_parameter' and node.args):
            continue
        name_node = node.args[0]
        if not (isinstance(name_node, ast.Constant) and isinstance(name_node.value, str)):
            continue
        value: Any = None
        if len(node.args) >= 2:
            try:
                value = _safe_eval(node.args[1], names)
            except ValueError:
                value = '<expr>'
        params[name_node.value] = value
    return params


def node_class_name(source: str) -> Optional[str]:
    m = re.search(r"super\(\)\.__init__\(\s*['\"]([^'\"]+)['\"]", source)
    return m.group(1) if m else None


def check_python_nodes(root: Path, rep: Report) -> None:
    rep.section('Python nodes: syntax, parameters, topics, frames')
    py_files = sorted(p for p in root.rglob('*.py')
                      if '.git' not in p.parts and '__pycache__' not in p.parts)
    rep.check(len(py_files) >= 6, 'Python files discovered (%d)' % len(py_files))
    parsed: Dict[str, Tuple[str, ast.AST]] = {}
    for path in py_files:
        text = read_text(path)
        try:
            tree = ast.parse(text, filename=str(path), feature_version=(3, 10))
        except SyntaxError as exc:
            rep.check(False, '%s parses with Python 3.10 syntax' % rel(path, root), exc)
            continue
        rep.check(True, '%s parses with Python 3.10 syntax' % rel(path, root))
        parsed[rel(path, root)] = (text, tree)

    checks = {
        'src/mini_bot_perception/mini_bot_perception/semantic_mapper.py': {
            'node_name': 'semantic_mapper',
            'params': {
                'camera_topic': 'camera/image_raw',
                'camera_info_topic': 'camera/camera_info',
                'map_frame': 'map',
                'robot_base_frame': 'base_footprint',
                'camera_frame': 'camera_optical_frame',
                'output_json': 'semantic_map.json',
                'mock_fallback': True,
                'merge_radius_m': 0.75,
                'mock_period_sec': 2.0,
            },
            'tokens': ["'semantic_map'", "'get_semantic_object'", 'DurabilityPolicy.TRANSIENT_LOCAL',
                       'ReliabilityPolicy.RELIABLE', 'os.replace(', 'rclpy.init(', 'rclpy.spin(',
                       'CameraInfo', 'YOLO'],
        },
        'src/mini_bot_nav/mini_bot_nav/semantic_goal_server.py': {
            'node_name': 'semantic_goal_server',
            'params': {
                'map_frame': 'map',
                'robot_base_frame': 'base_footprint',
                'default_min_confidence': 0.30,
                'goal_standoff_m': 0.45,
                'navigation_timeout_sec': 120.0,
                'nav2_wait_timeout_sec': 10.0,
                'odom_topic': 'odom',
                'feedback_period_sec': 0.2,
            },
            'tokens': ["'semantic_map'", "'navigate_to_pose'", "'resolve_semantic_goal'",
                       'NavigateToPose', 'ActionServer', 'ActionClient', 'MultiThreadedExecutor',
                       'rclpy.init('],
        },
        'src/mini_bot_slam/mini_bot_slam/frontier_explorer.py': {
            'node_name': 'frontier_explorer',
            'params': {
                'map_topic': 'map',
                'navigate_action': 'navigate_to_pose',
                'map_frame': 'map',
                'robot_base_frame': 'base_footprint',
                'min_frontier_size': 8,
                'blacklist_radius_m': 0.35,
                'blacklist_ttl_sec': 60.0,
                'goal_timeout_sec': 30.0,
            },
            'tokens': ['NavigateToPose', 'cancel_goal_async', 'blacklist',
                       'DurabilityPolicy.TRANSIENT_LOCAL'],
        },
        'src/mini_bot_control/scripts/odom_tf_broadcaster.py': {
            'node_name': 'odom_tf_broadcaster',
            'params': {
                'odom_topic': 'odom',
                'default_odom_frame': 'odom',
                'default_base_frame': 'base_footprint',
            },
            'tokens': ['TransformBroadcaster', 'TransformStamped', 'rclpy.init('],
        },
    }
    for file_key, spec in checks.items():
        if file_key not in parsed:
            rep.check(False, '%s exists' % file_key)
            continue
        text, tree = parsed[file_key]
        rep.equal(node_class_name(text), spec['node_name'], '%s: node name' % spec['node_name'])
        params = declared_parameters(tree)
        for pname, expected in spec['params'].items():
            rep.check(pname in params, '%s: declares parameter %s' % (spec['node_name'], pname))
            if pname in params:
                actual = params[pname]
                if isinstance(expected, float):
                    rep.check(isinstance(actual, (int, float)) and abs(actual - expected) < 1e-9,
                              '%s: parameter %s = %s' % (spec['node_name'], pname, expected), actual)
                else:
                    rep.equal(actual, expected, '%s: parameter %s = %r'
                              % (spec['node_name'], pname, expected))
        for token in spec['tokens']:
            rep.check(token in text, '%s: uses %s' % (spec['node_name'], token))

    # camera mount fallback must match the URDF (base_link z 0.075 + camera z 0.045 = 0.12)
    sm = parsed.get('src/mini_bot_perception/mini_bot_perception/semantic_mapper.py')
    if sm:
        params = declared_parameters(sm[1])
        xyz = params.get('camera_mount_xyz')
        rpy = params.get('camera_mount_rpy')
        rep.check(isinstance(xyz, list) and len(xyz) == 3
                  and abs(xyz[0] - 0.079) < 1e-9 and abs(xyz[1]) < 1e-9 and abs(xyz[2] - 0.118) < 1e-9,
                  'semantic_mapper camera_mount_xyz fallback = [0.079, 0.0, 0.118]', xyz)
        rep.check(isinstance(rpy, list) and len(rpy) == 3
                  and abs(rpy[0] + math.pi / 2) < 1e-9 and abs(rpy[1]) < 1e-9
                  and abs(rpy[2] + math.pi / 2) < 1e-9,
                  'semantic_mapper camera_mount_rpy fallback = [-pi/2, 0, -pi/2]', rpy)

    for script in ('scripts/extract_metrics.py', 'scripts/validate_workspace.py',
                   'src/mini_bot_control/scripts/odom_tf_broadcaster.py'):
        if script in parsed:
            rep.check(parsed[script][0].startswith('#!'), '%s has a shebang' % script)


# =====================================================================================
# 6. BehaviorTree.CPP tree vs Nav2 plugins
# =====================================================================================

BT_REQUIRED_PLUGINS = {
    'RecoveryNode': 'nav2_recovery_node_bt_node',
    'PipelineSequence': 'nav2_pipeline_sequence_bt_node',
    'RateController': 'nav2_rate_controller_bt_node',
    'ComputePathToPose': 'nav2_compute_path_to_pose_action_bt_node',
    'ClearEntireCostmap': 'nav2_clear_costmap_service_bt_node',
    'FollowPath': 'nav2_follow_path_action_bt_node',
    'GoalUpdated': 'nav2_goal_updated_condition_bt_node',
    'RoundRobin': 'nav2_round_robin_node_bt_node',
    'Spin': 'nav2_spin_action_bt_node',
    'Wait': 'nav2_wait_action_bt_node',
    'BackUp': 'nav2_back_up_action_bt_node',
}
BT_BUILTIN = {'Sequence', 'Fallback', 'ReactiveFallback', 'Parallel', 'IfThenElse',
              'WhileDoElse', 'Inverter', 'ForceSuccess', 'ForceFailure', 'Repeat',
              'RetryUntilSuccessful', 'SubTree', 'AlwaysSuccess', 'AlwaysFailure'}
BT_SERVICES = {'global_costmap/clear_entirely_global_costmap',
               'local_costmap/clear_entirely_local_costmap'}


def check_behavior_tree(root: Path, rep: Report, configs: Dict[str, Any]) -> None:
    rep.section('BehaviorTree & fault-tolerance configuration')
    bt_path = root / 'src/mini_bot_bt/behavior_trees/explore_and_recover.xml'
    if not rep.check(bt_path.is_file(), 'explore_and_recover.xml exists'):
        return
    tree = parse_xml_file(bt_path, rep)
    if tree is None:
        return
    rep.equal(tree.tag, 'root', 'BT XML root element is <root>')
    rep.equal(tree.get('main_tree_to_execute'), 'MainTree', 'BT main_tree_to_execute = MainTree')
    bt = tree.find("BehaviorTree[@ID='MainTree']")
    if not rep.check(bt is not None, 'BT defines <BehaviorTree ID="MainTree">'):
        return

    tags: List[str] = []
    service_names: Set[str] = set()
    planner_ids: Set[str] = set()
    controller_ids: Set[str] = set()
    spin_dist = wait_duration = backup_dist = backup_speed = None
    for el in bt.iter():
        if el is bt:
            continue
        tag = el.tag
        tags.append(tag)
        if tag == 'ClearEntireCostmap':
            service_names.add(el.get('service_name') or '')
        if tag == 'ComputePathToPose':
            planner_ids.add(el.get('planner_id') or '')
        if tag == 'FollowPath':
            controller_ids.add(el.get('controller_id') or '')
        if tag == 'Spin':
            try:
                spin_dist = float(el.get('spin_dist'))
            except (TypeError, ValueError):
                spin_dist = None
        if tag == 'Wait':
            try:
                wait_duration = float(el.get('wait_duration'))
            except (TypeError, ValueError):
                wait_duration = None
        if tag == 'BackUp':
            try:
                backup_dist = float(el.get('backup_dist'))
                backup_speed = float(el.get('backup_speed'))
            except (TypeError, ValueError):
                backup_dist = backup_speed = None

    unknown = sorted(set(tags) - BT_BUILTIN - set(BT_REQUIRED_PLUGINS))
    rep.check(not unknown, 'BT uses only built-in and registered Nav2 node types', unknown)
    for node_type in ('RecoveryNode', 'PipelineSequence', 'RateController',
                      'ComputePathToPose', 'FollowPath', 'ClearEntireCostmap', 'GoalUpdated',
                      'RoundRobin', 'Spin', 'Wait', 'BackUp'):
        rep.check(node_type in tags, 'BT contains <%s>' % node_type)
    rep.equal(service_names, BT_SERVICES,
              'BT ClearEntireCostmap service names are relative to /bot_1')
    rep.check(spin_dist is not None and 0 < spin_dist < 2 * math.pi,
              'BT Spin spin_dist is a positive angle', spin_dist)
    rep.check(wait_duration is not None and wait_duration > 0, 'BT Wait wait_duration > 0', wait_duration)
    rep.check(backup_dist is not None and 0 < backup_dist <= 0.5,
              'BT BackUp backup_dist is small and positive', backup_dist)
    rep.check(backup_speed is not None and 0 < backup_speed <= 0.2,
              'BT BackUp backup_speed is slow', backup_speed)

    nav = configs.get('src/mini_bot_nav/config/nav2_params.yaml', {}) if configs else {}
    bt_params = nav.get('/bot_1/bt_navigator', {}).get('ros__parameters', {})
    plugin_libs = set(bt_params.get('plugin_lib_names', []))
    used_plugins = {BT_REQUIRED_PLUGINS[t] for t in set(tags) if t in BT_REQUIRED_PLUGINS}
    missing = sorted(used_plugins - plugin_libs)
    rep.check(not missing, 'BT nodes are all listed in bt_navigator.plugin_lib_names', missing)
    for plugin in ('nav2_goal_updated_condition_bt_node', 'nav2_rate_controller_bt_node',
                   'nav2_pipeline_sequence_bt_node', 'nav2_round_robin_node_bt_node',
                   'nav2_recovery_node_bt_node', 'nav2_clear_costmap_service_bt_node'):
        rep.check(plugin in plugin_libs, 'bt_navigator plugin_lib_names includes %s' % plugin)

    cs = nav.get('/bot_1/controller_server', {}).get('ros__parameters', {})
    ps = nav.get('/bot_1/planner_server', {}).get('ros__parameters', {})
    rep.check(planner_ids <= set(ps.get('planner_plugins', [])),
              'BT planner_id matches planner_server.planner_plugins', planner_ids)
    rep.check(controller_ids <= set(cs.get('controller_plugins', [])),
              'BT controller_id matches controller_server.controller_plugins', controller_ids)

    # fault_monitor_node.cpp contract
    fm_path = root / 'src/mini_bot_bt/src/fault_monitor_node.cpp'
    if rep.check(fm_path.is_file(), 'fault_monitor_node.cpp exists'):
        text = read_text(fm_path)
        for token in ('rclcpp_lifecycle::LifecycleNode', '"fault_monitor"',
                      'on_configure', 'on_activate', 'on_deactivate', 'on_cleanup', 'on_shutdown',
                      'scan_timeout_sec', 'odom_timeout_sec', 'watchdog_period_sec',
                      'startup_grace_sec', 'auto_bag_record', 'bag_trigger_dir',
                      'bag_duration_sec', 'bag_min_interval_sec', 'bag_topics',
                      'fault_monitor/status', 'transient_local', 'ros2 bag record',
                      '"fault"', '"recovered"', '"ok"', 'bag_triggered',
                      'rclcpp::spin(node->get_node_base_interface())'):
            rep.check(token in text, 'fault_monitor_node.cpp contains %s' % token)
        rep.check('create_wall_timer' in text, 'fault_monitor uses a wall timer watchdog')
        rep.check('std::chrono::steady_clock' in text or 'steady_clock' in text,
                  'fault_monitor watchdog uses steady_clock')


# =====================================================================================
# 7. ESP32 micro-ROS firmware stub
# =====================================================================================

def check_firmware(root: Path, rep: Report) -> None:
    rep.section('ESP32 micro-ROS firmware stub')
    fw_dir = root / 'firmware/esp32_micro_ros'
    main = fw_dir / 'main.cpp'
    readme = fw_dir / 'README.md'
    if not rep.check(main.is_file(), 'firmware/esp32_micro_ros/main.cpp exists'):
        return
    rep.check(readme.is_file(), 'firmware/esp32_micro_ros/README.md exists')
    text = read_text(main)
    required = [
        '#include <micro_ros_arduino.h>', '#include <rclc/rclc.h>',
        '#define USE_WIFI_TRANSPORT 1',
        'set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT)',
        'set_microros_transports()',
        'rclc_node_init_default(&g_node, "mini_bot_esp32", "/bot_1", &g_support)',
        'rclc_timer_init_default(', 'rclc_executor_init(&g_executor',
        'rclc_executor_add_subscription(', 'rclc_executor_add_timer(',
        'void cmdVelCallback(const void * msgin)',
        'void timerCallback(rcl_timer_t * timer, int64_t last_call_time)',
        'ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"',
        'ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu"',
        'ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states"',
        'ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"',
        'assignString(&g_odom_msg.header.frame_id, "odom")',
        'assignString(&g_odom_msg.child_frame_id, "base_footprint")',
        'assignString(&g_imu_msg.header.frame_id, "imu_link")',
        'assignString(&g_joint_msg.name.data[0], "left_wheel_joint")',
        'assignString(&g_joint_msg.name.data[1], "right_wheel_joint")',
        'rmw_uros_ping_agent(', 'rmw_uros_sync_session(',
        'rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0)',
        'rmw_uros_epoch_millis()', 'portMUX_TYPE', 'portENTER_CRITICAL_ISR(',
        'IRAM_ATTR', 'ledcSetup(', 'ledcAttachPin(', 'ledcWrite(',
        'MPU6050_ADDR', '0x3B', 'g_imu_msg.orientation_covariance[0] = -1.0',
        'void setup()', 'void loop()', 'AGENT_DISCONNECTED', 'stopMotors()',
        'CMD_TIMEOUT_MS',
    ]
    for token in required:
        rep.check(token in text, 'main.cpp contains %s' % token)
    rep.check('rclc_timer_init_default2' not in text,
              'main.cpp does not use rclc_timer_init_default2 (not in Humble rclc)')
    rep.check('RCCHECK(rmw_uros_sync_session' not in text and
              'RCCHECK( rmw_uros_sync_session' not in text,
              'rmw_uros_sync_session result is not passed to RCCHECK (returns rmw_ret_t)')

    def define_float(name: str) -> Optional[float]:
        m = re.search(r'#define\s+' + re.escape(name) + r'\s+([0-9.]+)f?', text)
        return float(m.group(1)) if m else None
    rep.close(define_float('WHEEL_RADIUS_M'), 0.04, 'firmware WHEEL_RADIUS_M = 0.04 (URDF)')
    rep.close(define_float('TRACK_WIDTH_M'), 0.21, 'firmware TRACK_WIDTH_M = 0.21 (URDF)')
    rep.check('#define USE_WIFI_TRANSPORT 1' in text,
              'firmware defaults to Wi-Fi UDP transport for Experiment C')
    for pin_def in ('LEFT_PWM_PIN 25', 'LEFT_IN1_PIN 26', 'LEFT_IN2_PIN 27',
                    'RIGHT_PWM_PIN 14', 'RIGHT_IN1_PIN 12', 'RIGHT_IN2_PIN 13',
                    'LEFT_ENC_A_PIN 34', 'LEFT_ENC_B_PIN 35', 'RIGHT_ENC_A_PIN 32',
                    'RIGHT_ENC_B_PIN 33', 'I2C_SDA_PIN 21', 'I2C_SCL_PIN 22'):
        rep.check(re.search(r'#define\s+' + pin_def.replace(' ', r'\s+'), text) is not None,
                  'firmware pin map: %s' % pin_def)
    rep.check(text.count('{') == text.count('}'),
              'main.cpp has balanced braces', '%d { vs %d }' % (text.count('{'), text.count('}')))
    rep.check(text.count('(') == text.count(')'),
              'main.cpp has balanced parentheses', '%d ( vs %d )' % (text.count('('), text.count(')')))

    if readme.is_file():
        rm = read_text(readme)
        for token in ('/bot_1/odom', '/bot_1/imu', '/bot_1/joint_states', '/bot_1/cmd_vel',
                      'micro_ros_arduino', 'humble', 'TB6612FNG', 'MPU6050',
                      'udp4 --port 8888', 'serial --dev /dev/ttyUSB0', 'TODO(hw)',
                      'LEFT_ENCODER_SIGN', 'COUNTS_PER_WHEEL_REV'):
            rep.check(token in rm, 'firmware README mentions %s' % token)


# =====================================================================================
# 8. Launch files (static AST analysis; ROS 2 / launch not required)
# =====================================================================================

def _callee(func: ast.AST) -> str:
    if isinstance(func, ast.Name):
        return func.id
    if isinstance(func, ast.Attribute):
        return func.attr
    return ''


def find_calls(tree: ast.AST, name: str) -> List[ast.Call]:
    return [n for n in ast.walk(tree)
            if isinstance(n, ast.Call) and _callee(n.func) == name]


def kwarg(call: ast.Call, name: str) -> Optional[ast.AST]:
    for kw in call.keywords:
        if kw.arg == name:
            return kw.value
    return None


def collect_constants(tree: ast.Module) -> Dict[str, Any]:
    consts: Dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and isinstance(node.targets[0], ast.Name):
            try:
                consts[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, SyntaxError):
                continue
    return consts


def literal_value(node: Optional[ast.AST], consts: Dict[str, Any]) -> Any:
    if node is None:
        return None
    if isinstance(node, ast.Name):
        return consts.get(node.id, '$' + node.id)
    try:
        return ast.literal_eval(node)
    except (ValueError, SyntaxError):
        return None


def flatten_tokens(node: Optional[ast.AST], consts: Dict[str, Any],
                   var_map: Optional[Dict[str, ast.AST]] = None,
                   _depth: int = 0) -> List[str]:
    """Flatten a launch substitution expression into a comparable token list.

    ``var_map`` maps local variable names (assignments inside
    generate_launch_description) to their value AST so that helper variables
    such as ``nav_share = FindPackageShare('mini_bot_nav')`` resolve.
    """
    var_map = var_map or {}
    if node is None or _depth > 25:
        return []
    if isinstance(node, ast.Constant):
        return [str(node.value)] if isinstance(node.value, str) else [repr(node.value)]
    if isinstance(node, ast.Name):
        if node.id in consts and not isinstance(consts[node.id], (dict, list, tuple)):
            return flatten_tokens(consts[node.id], consts, var_map, _depth + 1) \
                if isinstance(consts[node.id], (int, float)) else ['$' + node.id]
        if node.id in var_map:
            return flatten_tokens(var_map[node.id], consts, var_map, _depth + 1)
        return ['$' + node.id]
    if isinstance(node, (ast.List, ast.Tuple)):
        out: List[str] = []
        for elt in node.elts:
            out.extend(flatten_tokens(elt, consts, var_map, _depth + 1))
        return out
    if isinstance(node, ast.Call):
        name = _callee(node.func)
        if name == 'FindPackageShare' and node.args:
            return ['pkg:' + str(literal_value(node.args[0], consts))]
        if name == 'FindExecutable':
            val = kwarg(node, 'name')
            return ['exe:' + str(literal_value(val, consts))]
        if name == 'LaunchConfiguration' and node.args:
            return ['$' + str(literal_value(node.args[0], consts))]
        out = []
        for arg in node.args:
            out.extend(flatten_tokens(arg, consts, var_map, _depth + 1))
        for kw in node.keywords:
            if kw.arg in ('name', 'value'):
                out.extend(flatten_tokens(kw.value, consts, var_map, _depth + 1))
        return out
    return ['<' + type(node).__name__ + '>']


def eval_param_node(node: Optional[ast.AST], consts: Dict[str, Any],
                    var_map: Optional[Dict[str, ast.AST]] = None,
                    _depth: int = 0) -> Any:
    var_map = var_map or {}
    if node is None or _depth > 25:
        return None
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.Name):
        if node.id in consts:
            return consts[node.id]
        if node.id in var_map:
            return eval_param_node(var_map[node.id], consts, var_map, _depth + 1)
        return '$' + node.id
    if isinstance(node, ast.List):
        return [eval_param_node(e, consts, var_map, _depth + 1) for e in node.elts]
    if isinstance(node, ast.Tuple):
        return tuple(eval_param_node(e, consts, var_map, _depth + 1) for e in node.elts)
    if isinstance(node, ast.Dict):
        out: Dict[Any, Any] = {}
        for k, v in zip(node.keys, node.values):
            if k is None:
                continue
            key = k.value if isinstance(k, ast.Constant) else ast.unparse(k)
            out[key] = eval_param_node(v, consts, var_map, _depth + 1)
        return out
    if isinstance(node, ast.UnaryOp):
        try:
            return _safe_eval(node, {})
        except ValueError:
            return '<unary>'
    if isinstance(node, ast.Call):
        name = _callee(node.func)
        if name == 'ParameterValue':
            inner_tokens = flatten_tokens(node.args[0], consts, var_map) if node.args else []
            vt = kwarg(node, 'value_type')
            vt_name = None
            if isinstance(vt, ast.Name):
                vt_name = vt.id
            elif isinstance(vt, ast.Attribute):
                vt_name = vt.attr
            return {'__ParameterValue__': inner_tokens, 'value_type': vt_name}
        return '<call:%s>' % name
    return '<%s>' % type(node).__name__


def condition_info(node: Optional[ast.AST], consts: Optional[Dict[str, Any]] = None,
                   var_map: Optional[Dict[str, ast.AST]] = None,
                   _depth: int = 0) -> Optional[Tuple[str, str]]:
    """Describe a launch condition as ('if'|'unless'|'var', name)."""
    consts = consts or {}
    var_map = var_map or {}
    if node is None or _depth > 25:
        return None
    if isinstance(node, ast.Name):
        if node.id in var_map:
            resolved = condition_info(var_map[node.id], consts, var_map, _depth + 1)
            if resolved is not None and resolved[0] in ('if', 'unless') and resolved[1] != '?':
                return resolved
        return ('var', node.id)
    if isinstance(node, ast.Call) and _callee(node.func) in ('IfCondition', 'UnlessCondition') \
            and node.args:
        kind = 'if' if _callee(node.func) == 'IfCondition' else 'unless'
        arg = node.args[0]
        var = None
        if isinstance(arg, ast.Name):
            var = arg.id
        elif isinstance(arg, ast.Constant) and isinstance(arg.value, str):
            var = arg.value
        elif isinstance(arg, ast.Call) and _callee(arg.func) == 'LaunchConfiguration' and arg.args:
            try:
                var = ast.literal_eval(arg.args[0])
            except (ValueError, SyntaxError):
                var = None
        elif isinstance(arg, ast.Call) and _callee(arg.func) == 'PythonExpression':
            var = 'PythonExpression'
        return (kind, var) if var else (kind, '?')
    return ('?', '?')


class LaunchInfo:
    def __init__(self, root: Path, path: Path, rep: Report) -> None:
        self.path = path
        self.name = rel(path, root)
        self.text = read_text(path)
        self.valid = False
        self.tree: Optional[ast.Module] = None
        self.consts: Dict[str, Any] = {}
        self.var_map: Dict[str, ast.AST] = {}
        self.nodes: List[Dict[str, Any]] = []
        self.args: Dict[str, Any] = {}
        self.pathjoins: List[Tuple[str, ...]] = []
        self.includes: List[Dict[str, Any]] = []
        self.execute_processes: List[Dict[str, Any]] = []
        try:
            self.tree = ast.parse(self.text, filename=str(path), feature_version=(3, 10))
        except SyntaxError as exc:
            rep.check(False, '%s parses with Python 3.10 syntax' % self.name, exc)
            return
        self.valid = True
        self._extract()

    def _extract(self) -> None:
        tree = self.tree
        assert tree is not None
        self.consts = collect_constants(tree)
        # Local helper variables inside generate_launch_description, e.g.
        #   nav_share = FindPackageShare('mini_bot_nav')
        #   bt_xml = PathJoinSubstitution([bt_share, 'behavior_trees', 'x.xml'])
        #   nav2_condition = IfCondition(nav2)
        funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
        scope: List[ast.AST] = funcs if funcs else [tree]
        for fn in scope:
            for stmt in ast.walk(fn):
                if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 \
                        and isinstance(stmt.targets[0], ast.Name) \
                        and isinstance(stmt.value, (ast.Call, ast.List, ast.Tuple,
                                                    ast.Dict, ast.Name, ast.Attribute)):
                    self.var_map[stmt.targets[0].id] = stmt.value
        vm = self.var_map
        cs = self.consts

        for call in find_calls(tree, 'Node'):
            pkg = literal_value(kwarg(call, 'package'), cs)
            exe = literal_value(kwarg(call, 'executable'), cs)
            name = literal_value(kwarg(call, 'name'), cs)
            ns_node = kwarg(call, 'namespace')
            if ns_node is None:
                ns = ''
            elif isinstance(ns_node, ast.Name):
                ns = cs.get(ns_node.id, '$' + ns_node.id)
            else:
                ns = literal_value(ns_node, cs)
            remap_node = kwarg(call, 'remappings')
            remap_ref: Any = None
            if isinstance(remap_node, ast.Name):
                remap_ref = remap_node.id
            elif remap_node is not None:
                remap_ref = eval_param_node(remap_node, cs, vm)
            params_node = kwarg(call, 'parameters')
            params_list = params_node.elts if isinstance(params_node, (ast.List, ast.Tuple)) else []
            params_merged: Dict[str, Any] = {}
            params_raw: List[Any] = []
            for elt in params_list:
                if isinstance(elt, ast.Name):
                    ref = elt.id
                    params_raw.append('$' + ref)
                    if isinstance(cs.get(ref), dict):
                        params_merged.update(cs[ref])
                    elif ref in vm:
                        resolved = eval_param_node(vm[ref], cs, vm)
                        if isinstance(resolved, dict):
                            params_merged.update(resolved)
                else:
                    val = eval_param_node(elt, cs, vm)
                    params_raw.append(val)
                    if isinstance(val, dict):
                        params_merged.update(val)
            args_node = kwarg(call, 'arguments')
            args_val = literal_value(args_node, cs) if args_node is not None else None
            self.nodes.append({
                'package': pkg, 'executable': exe, 'name': name, 'namespace': ns,
                'condition': condition_info(kwarg(call, 'condition'), cs, vm),
                'remappings_ref': remap_ref, 'params': params_merged, 'params_raw': params_raw,
                'arguments': args_val, 'lineno': call.lineno, 'call': call,
            })

        for call in find_calls(tree, 'DeclareLaunchArgument'):
            if not call.args:
                continue
            arg_name = literal_value(call.args[0], cs)
            default_node = kwarg(call, 'default_value')
            default = eval_param_node(default_node, cs, vm) if default_node is not None else None
            self.args[str(arg_name)] = default

        for call in find_calls(tree, 'PathJoinSubstitution'):
            if call.args:
                self.pathjoins.append(tuple(flatten_tokens(call.args[0], cs, vm)))

        for call in find_calls(tree, 'IncludeLaunchDescription'):
            source_tokens: List[str] = []
            if call.args:
                source_tokens = flatten_tokens(call.args[0], cs, vm)
            launch_args: Dict[str, Any] = {}
            la_node = kwarg(call, 'launch_arguments')
            if isinstance(la_node, ast.Call) and _callee(la_node.func) == 'items' \
                    and isinstance(la_node.func, ast.Attribute) \
                    and isinstance(la_node.func.value, ast.Dict):
                la_node = la_node.func.value
            if isinstance(la_node, ast.Dict):
                for k, v in zip(la_node.keys, la_node.values):
                    if isinstance(k, ast.Constant):
                        launch_args[str(k.value)] = flatten_tokens(v, cs, vm)
            self.includes.append({
                'source': tuple(source_tokens), 'launch_arguments': launch_args,
                'condition': condition_info(kwarg(call, 'condition'), cs, vm),
            })

        for call in find_calls(tree, 'ExecuteProcess'):
            cmd_node = kwarg(call, 'cmd')
            cmd = flatten_tokens(cmd_node, cs, vm)
            self.execute_processes.append({
                'cmd': cmd, 'condition': condition_info(kwarg(call, 'condition'), cs, vm),
            })

    def find_node(self, package: str, executable: str) -> Optional[Dict[str, Any]]:
        for node in self.nodes:
            if node['package'] == package and node['executable'] == executable:
                return node
        return None

    def node_signature(self) -> Set[Tuple[Any, Any, Any, Any]]:
        return {(n['package'], n['executable'], n['name'], n['namespace']) for n in self.nodes}

    def pathjoin_strings(self) -> Set[str]:
        return {'/'.join(p) for p in self.pathjoins}

    def dict_param_nodes(self) -> Iterable[Tuple[str, ast.AST]]:
        """Yield (key, value_node) for every string-keyed dict literal in the file."""
        assert self.tree is not None
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Dict):
                for k, v in zip(node.keys, node.values):
                    if isinstance(k, ast.Constant) and isinstance(k.value, str):
                        yield k.value, v


def check_launch_files(root: Path, rep: Report) -> None:
    rep.section('Launch files: topology, namespaces, remaps, use_sim')
    bringup = root / 'src/mini_bot_bringup/launch'
    control_dir = root / 'src/mini_bot_control/launch'
    sim = LaunchInfo(root, bringup / 'sim.launch.py', rep)
    real = LaunchInfo(root, bringup / 'real.launch.py', rep)
    ctrl = LaunchInfo(root, control_dir / 'control.launch.py', rep)
    for info in (sim, real, ctrl):
        rep.check(info.valid, '%s parses with Python 3.10 syntax' % info.name)
    if not (sim.valid and real.valid and ctrl.valid):
        return

    expected_remaps = [('/tf', '/bot_1/tf'), ('/tf_static', '/bot_1/tf_static')]
    for info in (sim, real, ctrl):
        if 'TF_REMAPPINGS' in info.consts:
            rep.equal([tuple(x) for x in info.consts['TF_REMAPPINGS']], expected_remaps,
                      '%s: TF_REMAPPINGS maps /tf and /tf_static under /bot_1' % info.name)
        rep.equal(info.consts.get('NAMESPACE'), 'bot_1', '%s: NAMESPACE = bot_1' % info.name)

    # ---- sim.launch.py -------------------------------------------------------------
    rep.equal(sim.args.get('gui'), 'true', 'sim: arg gui default true')
    rep.equal(sim.args.get('rviz'), 'true', 'sim: arg rviz default true')
    rep.equal(sim.args.get('slam'), 'true', 'sim: arg slam default true')
    rep.equal(sim.args.get('perception'), 'true', 'sim: arg perception default true')
    rep.equal(sim.args.get('nav2'), 'true', 'sim: arg nav2 default true')
    rep.equal(sim.args.get('explore'), 'false', 'sim: arg explore default false')
    rep.equal(sim.args.get('semantic_map_json'), 'semantic_map.json',
              'sim: arg semantic_map_json default semantic_map.json')
    rep.check('pkg:mini_bot_bringup/worlds/arena.world' in sim.pathjoin_strings(),
              'sim: world default resolves to mini_bot_bringup/worlds/arena.world')
    for token in ('pkg:gazebo_ros/launch/gzserver.launch.py',
                  'pkg:gazebo_ros/launch/gzclient.launch.py',
                  'pkg:mini_bot_control/launch/control.launch.py',
                  'pkg:mini_bot_description/urdf/mini_bot.urdf.xacro',
                  'pkg:mini_bot_control/config/diff_drive_controller.yaml',
                  'pkg:mini_bot_slam/config/slam_toolbox_online_async.yaml',
                  'pkg:mini_bot_nav/config/nav2_params.yaml',
                  'pkg:mini_bot_bt/behavior_trees/explore_and_recover.xml'):
        rep.check(token in sim.pathjoin_strings(), 'sim: references %s' % token)

    gzserver = [i for i in sim.includes if 'pkg:gazebo_ros/launch/gzserver.launch.py' in '/'.join(i['source'])]
    gzclient = [i for i in sim.includes if 'pkg:gazebo_ros/launch/gzclient.launch.py' in '/'.join(i['source'])]
    rep.check(len(gzserver) == 1 and 'world' in gzserver[0]['launch_arguments'],
              'sim: includes gzserver.launch.py directly with launch_arguments world')
    rep.check(len(gzclient) == 1, 'sim: includes gzclient.launch.py')
    if gzclient:
        rep.equal(gzclient[0]['condition'], ('if', 'gui'), 'sim: gzclient is gated on gui')
    ctrl_inc = [i for i in sim.includes if 'pkg:mini_bot_control/launch/control.launch.py' in '/'.join(i['source'])]
    rep.check(len(ctrl_inc) == 1 and ctrl_inc[0]['launch_arguments'].get('use_sim') == ['true'],
              'sim: includes control.launch.py with use_sim:=true', ctrl_inc)

    expected_sim_nodes = {
        ('robot_state_publisher', 'robot_state_publisher', 'robot_state_publisher', 'bot_1'): None,
        ('gazebo_ros', 'spawn_entity.py', 'spawn_mini_bot', ''): None,
        ('slam_toolbox', 'async_slam_toolbox_node', 'slam_toolbox', 'bot_1'): ('if', 'slam'),
        ('mini_bot_perception', 'semantic_mapper', 'semantic_mapper', 'bot_1'): ('if', 'perception'),
        ('mini_bot_nav', 'semantic_goal_server', 'semantic_goal_server', 'bot_1'): None,
        ('mini_bot_slam', 'frontier_explorer', 'frontier_explorer', 'bot_1'): ('if', 'explore'),
        ('nav2_controller', 'controller_server', 'controller_server', 'bot_1'): ('if', 'nav2'),
        ('nav2_planner', 'planner_server', 'planner_server', 'bot_1'): ('if', 'nav2'),
        ('nav2_behaviors', 'behavior_server', 'behavior_server', 'bot_1'): ('if', 'nav2'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', 'bot_1'): ('if', 'nav2'),
        ('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_navigation', 'bot_1'):
            ('if', 'nav2'),
        ('mini_bot_bt', 'fault_monitor_node', 'fault_monitor', 'bot_1'): ('if', 'nav2'),
        ('rviz2', 'rviz2', 'rviz2', 'bot_1'): ('if', 'rviz'),
    }
    rep.equal(sim.node_signature(), set(expected_sim_nodes),
              'sim: launches exactly the expected nodes in /bot_1 (spawn_entity in root)')
    for node in sim.nodes:
        sig = (node['package'], node['executable'], node['name'], node['namespace'])
        if sig in expected_sim_nodes:
            rep.equal(node['condition'], expected_sim_nodes[sig],
                      'sim: %s condition' % node['name'])
        if node['executable'] == 'spawn_entity.py':
            rep.check(node['namespace'] == '', 'sim: spawn_entity.py stays in the root namespace')
            rep.check(node['remappings_ref'] is None, 'sim: spawn_entity.py has no TF remaps')
            rep.equal(node['arguments'],
                      ['-entity', 'mini_bot', '-topic', '/bot_1/robot_description',
                       '-x', '0.0', '-y', '0.0', '-z', '0.01', '-Y', '0.0',
                       '-timeout', '60.0'],
                      'sim: spawn_entity arguments match the contract')
        else:
            rep.check(node['namespace'] == 'bot_1',
                      'sim: %s runs in namespace bot_1' % node['name'], node['namespace'])
            if node['executable'] in ('fault_monitor_node', 'lifecycle_manager'):
                rep.check(node['remappings_ref'] is None,
                          'sim: %s needs no TF remap' % node['name'])
            else:
                ok_tf = node['remappings_ref'] == 'TF_REMAPPINGS' or (
                    node['name'] == 'slam_toolbox' and node['remappings_ref'] == '<BinOp>'
                )
                rep.check(ok_tf, 'sim: %s remaps TF via TF_REMAPPINGS' % node['name'],
                          node['remappings_ref'])

    # robot_description xacro invocation
    command_tokens: List[str] = []
    for call in find_calls(sim.tree, 'Command'):
        if call.args:
            command_tokens.extend(flatten_tokens(call.args[0], sim.consts, sim.var_map))
    rep.check(any('use_sim:=true' in t for t in command_tokens),
              'sim: robot_description xacro called with use_sim:=true', command_tokens)
    rep.check(any('controllers_yaml:=' in t for t in command_tokens),
              'sim: robot_description xacro called with controllers_yaml:=')
    rep.check('pkg:mini_bot_control/config/diff_drive_controller.yaml' in '/'.join(command_tokens),
              'sim: controllers_yaml points to diff_drive_controller.yaml')
    rep.check('exe:xacro' in command_tokens and 'mini_bot.urdf.xacro' in command_tokens,
              'sim: robot_description invokes xacro on mini_bot.urdf.xacro')

    # ---- real.launch.py ------------------------------------------------------------
    rep.equal(real.args.get('rviz'), 'true', 'real: arg rviz default true')
    rep.equal(real.args.get('slam'), 'true', 'real: arg slam default true')
    rep.equal(real.args.get('perception'), 'true', 'real: arg perception default true')
    rep.equal(real.args.get('nav2'), 'true', 'real: arg nav2 default true')
    rep.equal(real.args.get('explore'), 'false', 'real: arg explore default false')
    rep.equal(real.args.get('semantic_map_json'), 'semantic_map.json',
              'real: arg semantic_map_json default semantic_map.json')
    rep.equal(real.args.get('micro_ros_agent'), 'false',
              'real: arg micro_ros_agent default false')
    rep.equal(real.args.get('micro_ros_transport'), 'serial',
              'real: arg micro_ros_transport default serial')
    rep.equal(real.args.get('micro_ros_device'), '/dev/ttyUSB0',
              'real: arg micro_ros_device default /dev/ttyUSB0')
    rep.equal(real.args.get('micro_ros_baud'), '115200', 'real: arg micro_ros_baud default 115200')
    rep.equal(real.args.get('micro_ros_port'), '8888', 'real: arg micro_ros_port default 8888')
    for token in ('pkg:mini_bot_control/launch/control.launch.py',
                  'pkg:mini_bot_description/urdf/mini_bot.urdf.xacro',
                  'pkg:mini_bot_slam/config/slam_toolbox_online_async.yaml',
                  'pkg:mini_bot_nav/config/nav2_params.yaml',
                  'pkg:mini_bot_bt/behavior_trees/explore_and_recover.xml'):
        rep.check(token in real.pathjoin_strings(), 'real: references %s' % token)
    rep.check('pkg:gazebo_ros/launch/gzserver.launch.py' not in real.pathjoin_strings(),
              'real: does not start Gazebo')

    expected_real_nodes = {k: v for k, v in expected_sim_nodes.items()
                           if k[0] not in ('gazebo_ros',)}
    rep.equal(real.node_signature(), set(expected_real_nodes),
              'real: launches the same upper stack as sim (no Gazebo / spawn_entity)')
    for node in real.nodes:
        sig = (node['package'], node['executable'], node['name'], node['namespace'])
        if sig in expected_real_nodes:
            rep.equal(node['condition'], expected_real_nodes[sig],
                      'real: %s condition' % node['name'])
        rep.check(node['namespace'] == 'bot_1', 'real: %s runs in namespace bot_1' % node['name'])
        if node['executable'] in ('fault_monitor_node', 'lifecycle_manager'):
            rep.check(node['remappings_ref'] is None,
                      'real: %s needs no TF remap' % node['name'])
        else:
            ok_tf = node['remappings_ref'] == 'TF_REMAPPINGS' or (
                node['name'] == 'slam_toolbox' and node['remappings_ref'] == '<BinOp>'
            )
            rep.check(ok_tf, 'real: %s remaps TF via TF_REMAPPINGS' % node['name'],
                      node['remappings_ref'])
    real_inc = [i for i in real.includes if 'pkg:mini_bot_control/launch/control.launch.py' in '/'.join(i['source'])]
    rep.check(len(real_inc) == 1 and real_inc[0]['launch_arguments'].get('use_sim') == ['false'],
              'real: includes control.launch.py with use_sim:=false', real_inc)
    real_command_tokens: List[str] = []
    for call in find_calls(real.tree, 'Command'):
        if call.args:
            real_command_tokens.extend(flatten_tokens(call.args[0], real.consts, real.var_map))
    rep.check(any('use_sim:=false' in t for t in real_command_tokens),
              'real: robot_description xacro called with use_sim:=false', real_command_tokens)
    rep.check(not any('controllers_yaml:=' in t for t in real_command_tokens),
              'real: robot_description does not pass controllers_yaml')
    rep.check('exe:xacro' in real_command_tokens and 'mini_bot.urdf.xacro' in real_command_tokens,
              'real: robot_description invokes xacro on mini_bot.urdf.xacro')

    # micro-ROS agent ExecuteProcess nodes
    rep.check(len(real.execute_processes) == 2,
              'real: two micro-ROS agent ExecuteProcess branches (serial, udp4)',
              len(real.execute_processes))
    serial = udp = None
    for proc in real.execute_processes:
        joined = ' '.join(proc['cmd'])
        if ' serial ' in ' ' + joined + ' ':
            serial = proc
        if ' udp4 ' in ' ' + joined + ' ':
            udp = proc
    c_pkg = 'ros2 run micro_ros_agent micro_ros_agent'
    rep.check(serial is not None and c_pkg + ' serial --dev $micro_ros_device -b $micro_ros_baud -v4'
              == ' '.join(serial['cmd']),
              'real: serial agent command matches real.launch.py contract', serial['cmd'] if serial else None)
    rep.check(udp is not None and c_pkg + ' udp4 --port $micro_ros_port -v4'
              == ' '.join(udp['cmd']),
              'real: udp4 agent command matches real.launch.py contract', udp['cmd'] if udp else None)
    for cond_var in ('serial_agent_condition', 'udp_agent_condition'):
        cond_value = real.var_map.get(cond_var)
        rep.check(isinstance(cond_value, ast.Call) and _callee(cond_value.func) == 'IfCondition'
                  and cond_value.args
                  and isinstance(cond_value.args[0], ast.Call)
                  and _callee(cond_value.args[0].func) == 'PythonExpression',
                  'real: %s = IfCondition(PythonExpression(...))' % cond_var)
    if serial:
        rep.equal(serial['condition'], ('if', 'PythonExpression'),
                  'real: serial agent gated on serial_agent_condition')
    if udp:
        rep.equal(udp['condition'], ('if', 'PythonExpression'),
                  'real: udp agent gated on udp_agent_condition')
    py_exprs = [ast.unparse(c) for c in find_calls(real.tree, 'PythonExpression')]
    rep.check(any('micro_ros_agent' in e and 'micro_ros_transport' in e and "'serial'" in e
                  for e in py_exprs), 'real: serial condition checks agent=true and transport=serial')
    rep.check(any('micro_ros_agent' in e and 'micro_ros_transport' in e and "'udp4'" in e
                  for e in py_exprs), 'real: udp condition checks agent=true and transport=udp4')

    # ---- shared parameter / wrapper checks ------------------------------------------
    for info, sim_flag in ((sim, True), (real, False)):
        bad: List[Any] = []
        count = 0
        for node in ast.walk(info.tree):
            if isinstance(node, ast.Dict):
                for k, v in zip(node.keys, node.values):
                    if isinstance(k, ast.Constant) and k.value == 'use_sim_time' \
                            and isinstance(v, ast.Constant) and isinstance(v.value, bool):
                        count += 1
                        if v.value is not sim_flag:
                            bad.append((node.lineno, v.value))
        rep.check(count >= 8 and not bad, '%s: every literal use_sim_time is %s'
                  % (info.name, sim_flag), bad if bad else 'count=%d' % count)

        rw = find_calls(info.tree, 'RewrittenYaml')
        if rep.check(len(rw) == 1, '%s: one RewrittenYaml for nav2_params.yaml' % info.name):
            call = rw[0]
            src_tokens = flatten_tokens(kwarg(call, 'source_file'), info.consts, info.var_map)
            rep.check(src_tokens == ['pkg:mini_bot_nav', 'config', 'nav2_params.yaml'],
                      '%s: RewrittenYaml source is mini_bot_nav/config/nav2_params.yaml' % info.name,
                      src_tokens)
            rep.equal(eval_param_node(kwarg(call, 'param_rewrites'), info.consts, info.var_map),
                      {'use_sim_time': 'True' if sim_flag else 'False'},
                      '%s: RewrittenYaml rewrites use_sim_time' % info.name)
            rep.equal(eval_param_node(kwarg(call, 'convert_types'), info.consts, info.var_map), True,
                      '%s: RewrittenYaml convert_types=True' % info.name)

        # ParameterValue wrappers for path substitutions in parameter dicts
        wrapped: Dict[str, Tuple[Any, Any]] = {}
        for key, value in info.dict_param_nodes():
            if key in ('output_json', 'default_nav_to_pose_bt_xml'):
                info_pv = None
                if isinstance(value, ast.Call) and _callee(value.func) == 'ParameterValue':
                    vt = kwarg(value, 'value_type')
                    vt_name = vt.id if isinstance(vt, ast.Name) else None
                    inner = flatten_tokens(value.args[0], info.consts, info.var_map) \
                        if value.args else []
                    info_pv = (vt_name, inner)
                wrapped[key] = (value, info_pv)
        for key in ('output_json', 'default_nav_to_pose_bt_xml'):
            entry = wrapped.get(key)
            if entry is None:
                rep.check(False, '%s: parameter %s present' % (info.name, key))
                continue
            pv = entry[1]
            rep.check(pv is not None and pv[0] == 'str',
                      '%s: %s wrapped in ParameterValue(value_type=str)' % (info.name, key))
            if key == 'default_nav_to_pose_bt_xml' and pv is not None:
                rep.check('pkg:mini_bot_bt/behavior_trees/explore_and_recover.xml'
                          in '/'.join(pv[1]),
                          '%s: BT xml path resolves to mini_bot_bt/behavior_trees/explore_and_recover.xml'
                          % info.name, pv[1])

        # lifecycle manager (node_names / autostart / bond_timeout)
        lm = info.find_node('nav2_lifecycle_manager', 'lifecycle_manager')
        if rep.check(lm is not None, '%s: nav2_lifecycle_manager node exists' % info.name):
            params = lm['params']
            rep.equal(params.get('autostart'), True, '%s: lifecycle autostart True' % info.name)
            rep.equal(params.get('bond_timeout'), 0.0, '%s: lifecycle bond_timeout 0.0' % info.name)
            rep.equal(params.get('node_names'),
                      ['controller_server', 'planner_server', 'behavior_server',
                       'bt_navigator', 'fault_monitor'],
                      '%s: lifecycle node_names include Nav2 servers + fault_monitor' % info.name)

        # bt_navigator extra param dict (default_nav_to_pose_bt_xml)
        btn = info.find_node('nav2_bt_navigator', 'bt_navigator')
        if rep.check(btn is not None, '%s: bt_navigator node exists' % info.name):
            raw = btn['params_raw']
            ok = False
            for item in raw:
                if isinstance(item, dict) and 'default_nav_to_pose_bt_xml' in item:
                    pv = item['default_nav_to_pose_bt_xml']
                    ok = isinstance(pv, dict) and pv.get('__ParameterValue__') is not None \
                        and pv.get('value_type') == 'str'
            rep.check(ok, '%s: bt_navigator parameters add wrapped default_nav_to_pose_bt_xml'
                      % info.name, raw)
            rep.check('$configured_nav2_params' in raw,
                      '%s: bt_navigator uses configured_nav2_params' % info.name, raw)
        for pkg, exe in (('nav2_controller', 'controller_server'),
                         ('nav2_planner', 'planner_server'),
                         ('nav2_behaviors', 'behavior_server')):
            n = info.find_node(pkg, exe)
            rep.check(n is not None and '$configured_nav2_params' in n['params_raw'],
                      '%s: %s uses configured_nav2_params' % (info.name, exe))

        # per-node parameters
        sm = info.find_node('mini_bot_perception', 'semantic_mapper')
        if sm:
            rep.equal(sm['params'].get('map_frame'), 'map', '%s: semantic_mapper map_frame' % info.name)
            rep.equal(sm['params'].get('robot_base_frame'), 'base_footprint',
                      '%s: semantic_mapper robot_base_frame' % info.name)
            rep.equal(sm['params'].get('camera_frame'), 'camera_optical_frame',
                      '%s: semantic_mapper camera_frame' % info.name)
            rep.equal(sm['params'].get('mock_fallback'), True,
                      '%s: semantic_mapper mock_fallback' % info.name)
            rep.check(isinstance(sm['params'].get('output_json'), dict)
                      and sm['params']['output_json'].get('__ParameterValue__') is not None,
                      '%s: semantic_mapper output_json is a ParameterValue' % info.name)
        sgs = info.find_node('mini_bot_nav', 'semantic_goal_server')
        if sgs:
            rep.equal(sgs['params'].get('map_frame'), 'map', '%s: semantic_goal_server map_frame' % info.name)
            rep.equal(sgs['params'].get('robot_base_frame'), 'base_footprint',
                      '%s: semantic_goal_server robot_base_frame' % info.name)
            rep.close(sgs['params'].get('goal_standoff_m'), 0.45,
                      '%s: semantic_goal_server goal_standoff_m' % info.name)
        fe = info.find_node('mini_bot_slam', 'frontier_explorer')
        if fe:
            rep.equal(fe['params'].get('map_topic'), 'map', '%s: frontier_explorer map_topic' % info.name)
            rep.equal(fe['params'].get('navigate_action'), 'navigate_to_pose',
                      '%s: frontier_explorer navigate_action' % info.name)
            rep.equal(fe['params'].get('map_frame'), 'map', '%s: frontier_explorer map_frame' % info.name)
            rep.equal(fe['params'].get('robot_base_frame'), 'base_footprint',
                      '%s: frontier_explorer robot_base_frame' % info.name)
        fm = info.find_node('mini_bot_bt', 'fault_monitor_node')
        if fm:
            p = fm['params']
            rep.equal(p.get('scan_topic'), 'scan', '%s: fault_monitor scan_topic' % info.name)
            rep.equal(p.get('odom_topic'), 'odom', '%s: fault_monitor odom_topic' % info.name)
            rep.close(p.get('scan_timeout_sec'), 1.5, '%s: fault_monitor scan_timeout_sec' % info.name)
            rep.close(p.get('odom_timeout_sec'), 1.5, '%s: fault_monitor odom_timeout_sec' % info.name)
            rep.close(p.get('watchdog_period_sec'), 0.5, '%s: fault_monitor watchdog_period_sec' % info.name)
            rep.close(p.get('startup_grace_sec'), 5.0, '%s: fault_monitor startup_grace_sec' % info.name)
            rep.equal(p.get('auto_bag_record'), True, '%s: fault_monitor auto_bag_record' % info.name)
            rep.equal(p.get('bag_trigger_dir'), 'fault_bags', '%s: fault_monitor bag_trigger_dir' % info.name)
            rep.equal(p.get('bag_duration_sec'), 15, '%s: fault_monitor bag_duration_sec' % info.name)
            topics = p.get('bag_topics') or []
            for topic in ('/bot_1/scan', '/bot_1/odom', '/bot_1/imu', '/bot_1/cmd_vel',
                          '/bot_1/tf', '/bot_1/tf_static', '/bot_1/plan',
                          '/bot_1/fault_monitor/status'):
                rep.check(topic in topics, '%s: fault_monitor bag_topics includes %s'
                          % (info.name, topic), topics)

    # ---- control.launch.py ---------------------------------------------------------
    rep.equal(ctrl.args.get('use_sim'), 'true', 'control: arg use_sim default true')
    relay = ctrl.find_node('topic_tools', 'relay')
    rep.check(relay is not None, 'control: topic_tools relay node exists')
    if relay:
        rep.equal(relay['namespace'], 'bot_1', 'control: relay namespace bot_1')
        rep.equal(relay['condition'], ('if', 'use_sim'), 'control: relay only when use_sim')
        rep.equal(relay['arguments'],
                  ['/bot_1/cmd_vel', '/bot_1/diff_drive_controller/cmd_vel_unstamped'],
                  'control: relay maps /bot_1/cmd_vel -> cmd_vel_unstamped')
    spawner = ctrl.find_node('controller_manager', 'spawner')
    rep.check(spawner is not None, 'control: controller_manager spawner node exists')
    if spawner:
        rep.equal(spawner['namespace'], 'bot_1', 'control: spawner namespace bot_1')
        rep.equal(spawner['condition'], ('if', 'use_sim'), 'control: spawner only when use_sim')
        rep.equal(spawner['arguments'],
                  ['joint_state_broadcaster', 'diff_drive_controller',
                   '--controller-manager', '/bot_1/controller_manager',
                   '--controller-manager-timeout', '60', '--switch-timeout', '10'],
                  'control: spawner loads joint_state_broadcaster + diff_drive_controller')
    odom_tf = ctrl.find_node('mini_bot_control', 'odom_tf_broadcaster.py')
    rep.check(odom_tf is not None, 'control: odom_tf_broadcaster node exists')
    if odom_tf:
        rep.equal(odom_tf['namespace'], 'bot_1', 'control: odom_tf_broadcaster namespace bot_1')
        rep.equal(odom_tf['condition'], ('unless', 'use_sim'),
                  'control: odom_tf_broadcaster only when use_sim is false')
        rep.equal(odom_tf['params'].get('use_sim_time'), False,
                  'control: odom_tf_broadcaster use_sim_time False')
        rep.equal(odom_tf['remappings_ref'], expected_remaps,
                  'control: odom_tf_broadcaster remaps TF under /bot_1')
    rep.equal(ctrl.node_signature(), {
        ('topic_tools', 'relay', 'cmd_vel_relay', 'bot_1'),
        ('controller_manager', 'spawner', 'controller_spawner', 'bot_1'),
        ('mini_bot_control', 'odom_tf_broadcaster.py', 'odom_tf_broadcaster', 'bot_1'),
    }, 'control: launches exactly relay, spawner and odom_tf_broadcaster')


# =====================================================================================
# 9. Offline metrics and validation scripts
# =====================================================================================

METRICS_STDLIB_IMPORTS = {
    'argparse', 'bisect', 'csv', 'json', 'math', 're', 'sqlite3', 'struct', 'sys',
    'dataclasses', 'pathlib', 'typing', '__future__',
}


def check_scripts(root: Path, rep: Report) -> None:
    rep.section('Offline metrics script & validator scripts')
    metrics = root / 'scripts/extract_metrics.py'
    if rep.check(metrics.is_file(), 'scripts/extract_metrics.py exists'):
        text = read_text(metrics)
        tree = ast.parse(text, filename=str(metrics), feature_version=(3, 10))
        imports: Set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports.update(alias.name.split('.')[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                imports.add(node.module.split('.')[0])
        rep.check(imports <= METRICS_STDLIB_IMPORTS,
                  'extract_metrics.py imports only the standard library', sorted(imports - METRICS_STDLIB_IMPORTS))
        rank = {}
        for node in tree.body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                    and isinstance(node.targets[0], ast.Name):
                try:
                    rank[node.targets[0].id] = ast.literal_eval(node.value)
                except (ValueError, SyntaxError):
                    pass
        rep.equal(rank.get('EXPERIMENTS'),
                  ('sim_to_real', 'fault_ablation', 'embedded_profile'),
                  'extract_metrics.py defines the 3 experiments')
        funcs = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
        for fn in ('decode_odometry', 'decode_tf_message', 'decode_path', 'decode_string',
                   'analyze_bag', 'analyze_sim_to_real', 'analyze_fault_ablation',
                   'analyze_embedded_profile', 'main'):
            rep.check(fn in funcs, 'extract_metrics.py defines %s()' % fn)
        for token in ('nav_msgs/msg/Odometry', 'tf2_msgs/msg/TFMessage', 'std_msgs/msg/String',
                      'nav_msgs/msg/Path', '/ground_truth/odom', 'fault_monitor/status',
                      '/bot_1/odom', '/bot_1/tf', '/bot_1/plan', 'ros2 bag convert',
                      'goal_latency_sec', 'odom_drift_rms_m', 'odom_drift_final_m',
                      'odom_drift_map_correction_m', 'recovery_time_sec',
                      'stopped_during_fault', 'bag_triggers', 'fault_events',
                      'latency_ms', 'free_heap_bytes', 'esp32_cpu_pct', 'rssi_dbm',
                      'laptop_cpu_pct', 'laptop_rss_mb', 'p95', 'p99',
                      'per_run.csv', 'summary.csv', 'summary.md'):
            rep.check(token in text, 'extract_metrics.py references %s' % token)
        flags = set()
        for call in find_calls(tree, 'add_argument'):
            for arg in call.args:
                if isinstance(arg, ast.Constant) and isinstance(arg.value, str) and arg.value.startswith('--'):
                    flags.add(arg.value)
        for flag in ('--experiment', '--manifest', '--bag', '--csv', '--config', '--run-id',
                     '--goal-x', '--goal-y', '--goal-tolerance', '--fault-start',
                     '--fault-end', '--out-dir'):
            rep.check(flag in flags, 'extract_metrics.py supports %s' % flag)

    validator = root / 'scripts/validate_workspace.py'
    if rep.check(validator.is_file(), 'scripts/validate_workspace.py exists'):
        text = read_text(validator)
        rep.check('import yaml' in text or 'import yaml' in text.replace('try:\n    ', ''),
                  'validate_workspace.py uses PyYAML')
        rep.check('xml.etree.ElementTree' in text, 'validate_workspace.py parses XML with ElementTree')
        rep.check('ast.parse' in text, 'validate_workspace.py parses Python with ast')
        for token in ('feature_version=(3, 10)', 'sqlite3', 'Hardware BOM'):
            if token == 'Hardware BOM':
                continue
            rep.check(token in text, 'validate_workspace.py uses %s' % token)


# =====================================================================================
# 10. Documentation contract
# =====================================================================================

def _require_tokens(rep: Report, label: str, text: str, tokens: Iterable[str]) -> None:
    for token in tokens:
        rep.check(token in text, '%s mentions %r' % (label, token))


def check_docs(root: Path, rep: Report) -> None:
    rep.section('Documentation: README, proposal, paper outline, roles, handoff')
    readme = root / 'README.md'
    proposal = root / 'docs/PROPOSAL.md'
    paper = root / 'docs/PAPER_OUTLINE.md'
    roles = root / 'docs/TEAM_ROLES.md'
    handoff = root / 'docs/HANDOFF.md'

    texts: Dict[str, str] = {}
    for label, path in (('README.md', readme), ('docs/PROPOSAL.md', proposal),
                        ('docs/PAPER_OUTLINE.md', paper), ('docs/TEAM_ROLES.md', roles),
                        ('docs/HANDOFF.md', handoff)):
        if rep.check(path.is_file(), '%s exists' % label):
            texts[label] = read_text(path)

    roster = []
    for name, sap in ROSTER:
        roster.extend([name, sap])
    roster.extend(['BSRAI', 'Section B', 'University of Lahore'])

    if 'README.md' in texts:
        t = texts['README.md']
        _require_tokens(rep, 'README.md', t, [
            'semantic-amr-ros2-humble', 'ROS 2 Humble', 'Ubuntu 22.04',
            'Gazebo Classic 11', 'Ahmad Sheraz', '70177829', 'Ahetsam Umer',
            '70177744', 'Wassam Zaid', '70177917', 'docs/PROPOSAL.md',
            'docs/PAPER_OUTLINE.md', 'docs/TEAM_ROLES.md', 'docs/HANDOFF.md',
            'src/', 'firmware/', 'scripts/',
        ])
        for pkg in sorted(EXPECTED_PACKAGES):
            rep.check(pkg in t, 'README.md lists package %s' % pkg)

    if 'docs/PROPOSAL.md' in texts:
        t = texts['docs/PROPOSAL.md']
        _require_tokens(rep, 'PROPOSAL.md', t, roster + [
            'Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble',
            'Abstract', 'Problem Statement', 'Objectives', 'Scope', 'Architecture',
            'Methodology', 'Hardware BOM', 'Budget', 'PKR', 'Risk', 'Timeline',
            'Rs. 0', '8,000', '11,500', '39,000', '61,500', '13,000', '20,500',
            'Gazebo', 'micro-ROS', 'YOLOv8', 'Nav2', 'SLAM Toolbox', 'rosbag2',
            'BehaviorTree.CPP', 'ESP32', 'MPU6050', 'TB6612FNG', 'RPLIDAR',
            'lifecycle', 'Lifecycle',
        ])
        rep.check(re.search(r'20\s*[–\-—]\s*24\s*weeks?', t) is not None,
                  'PROPOSAL.md specifies a 20-24 week timeline')
        rep.check(re.search(r'(?i)gazebo[- ]only', t) is not None,
                  'PROPOSAL.md includes the Gazebo-only (Rs. 0) budget option')
        rep.check(re.search(r'(?i)three[- ]way|/\s*3|per member|each member', t) is not None,
                  'PROPOSAL.md includes the 3-way per-member split')
        for name, sap in ROSTER:
            rep.check(re.search(re.escape(name) + r'.{0,80}' + re.escape(sap), t, flags=re.S)
                      is not None, 'PROPOSAL.md roster pairs %s with SAP %s' % (name, sap))

    if 'docs/PAPER_OUTLINE.md' in texts:
        t = texts['docs/PAPER_OUTLINE.md']
        _require_tokens(rep, 'PAPER_OUTLINE.md', t, [
            'IEEE', 'two-column', 'LaTeX', '\\documentclass', '\\section',
            'Abstract', 'Introduction', 'Related Work', 'Methodology',
            'Experiments', 'Results', 'Conclusion', 'References',
            'Sim-to-Real', 'parity', 'success rate', 'path length', 'goal latency',
            'odometry drift', 'Fault-recovery ablation', 'Lifecycle',
            'BehaviorTree.CPP', 'rosbag2', 'Wi-Fi', 'DDS', 'micro-ROS',
            'latency', 'CPU', 'RAM', 'ESP32', '\\begin{table}', '\\begin{figure}',
            'ground_truth', 'odom', 'fault_monitor',
        ])
        rep.check(re.search(r'(?i)experiment\s*(1|2|3|a|b|c|i|ii|iii)', t) is not None,
                  'PAPER_OUTLINE.md enumerates the three experiments')

    if 'docs/TEAM_ROLES.md' in texts:
        t = texts['docs/TEAM_ROLES.md']
        _require_tokens(rep, 'TEAM_ROLES.md', t, roster + [
            'Ownership', 'main', 'feat/sim', 'feat/perception', 'feat/firmware',
            'Git', '|',
            'Group Leader', 'ROS 2 Architecture', 'YOLOv8', 'Benchmarking',
            'Embedded', 'Sensors', 'Hardware',
        ])
        for pkg in sorted(EXPECTED_PACKAGES):
            rep.check(pkg in t, 'TEAM_ROLES.md assigns package %s' % pkg)

    if 'docs/HANDOFF.md' in texts:
        t = texts['docs/HANDOFF.md']
        _require_tokens(rep, 'HANDOFF.md', t, [
            'Ubuntu 22.04', 'apt', 'ros-humble-', 'rosdep install', '--from-paths src',
            '--ignore-src', '-r', '-y', 'colcon build', '--symlink-install',
            'source install/setup.bash', 'sim.launch.py', 'real.launch.py',
            'rviz2', 'robot_state_publisher', 'micro_ros_agent', 'Antigravity',
            'AGY', 'TODO', 'extract_metrics.py', 'validate_workspace.py',
            'firmware/esp32_micro_ros/main.cpp', 'semantic_map.json',
        ])
        # every file in the repository must be listed in HANDOFF.md
        handoff_files = []
        for path in sorted(root.rglob('*')):
            if not path.is_file():
                continue
            if any(part in {'.git', '__pycache__', 'build', 'install', 'log',
                                'bags', 'fault_bags', 'metrics_output', 'cad', 'dist'} for part in path.parts):
                continue
            if path.suffix == '.pyc' or path.name == 'semantic_map.json':
                continue
            handoff_files.append(rel(path, root))
        missing = [f for f in handoff_files if f not in t]
        rep.check(not missing, 'HANDOFF.md lists every file in the repository (%d files)'
                  % len(handoff_files), 'missing: ' + ', '.join(missing))


# =====================================================================================
# 11. main
# =====================================================================================

def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description='Static validation for the semantic-amr-ros2-humble workspace '
                    '(no ROS 2 installation required).')
    parser.add_argument('--skip-docs', action='store_true',
                        help='skip README/docs checks (useful before docs are written)')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='print every passing check')
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parents[1]
    rep = Report(verbose=args.verbose)
    print('semantic-amr-ros2-humble static workspace validation')
    print('workspace root: %s' % root)

    check_layout(root, rep)
    check_packages(root, rep)
    check_xml_and_xacro(root, rep)
    configs = check_yaml_configs(root, rep)
    check_python_nodes(root, rep)
    check_behavior_tree(root, rep, configs)
    check_firmware(root, rep)
    check_launch_files(root, rep)
    check_scripts(root, rep)
    if args.skip_docs:
        rep.section('Documentation (skipped)')
        print('  [SKIP] --skip-docs was passed')
    else:
        check_docs(root, rep)

    print('\n' + '=' * 72)
    total = rep.passed + len(rep.failures)
    print('Checks passed: %d / %d, failed: %d, warnings: %d'
          % (rep.passed, total, len(rep.failures), len(rep.warnings)))
    if rep.failures:
        print('\nFailures:')
        for name, detail in rep.failures:
            print('  - %s%s' % (name, (' [%s]' % detail) if detail else ''))
    if rep.warnings:
        print('\nWarnings:')
        for name, detail in rep.warnings:
            print('  - %s' % name)
    print('RESULT: %s' % ('PASS' if not rep.failures else 'FAIL'))
    return 0 if not rep.failures else 1


if __name__ == '__main__':
    sys.exit(main())



