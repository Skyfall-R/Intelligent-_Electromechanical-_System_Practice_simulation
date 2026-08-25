# -*- coding: utf-8 -*-
"""从带注释的主文件生成**烧进相机的精简副本**。

【为什么必须有这一步】
OpenMV IDE 是把整个脚本**源码**传到板子上、在板子内存里编译执行的
（报错时文件名显示 "<stdin>" 就是这个意思）。源码本身要占堆内存，
注释和文档字符串一个字节都不少占。

实测：172,595 字节的版本在开机打提示那几行就抛异常、板子反复复位；
170,446 字节的版本能跑 —— 也就是说我们一直贴着内存的悬崖边在走，
再多两 KB 注释就掉下去。这不是"某一行写错了"，是文件太大。

主文件里 54% 是注释和文档字符串（注释 33%、docstring 21%）。
这个脚本把它们去掉，只留可执行代码，体积砍掉一半以上。
**注释仍然留在主文件里**给人看，板子上跑的是精简副本 —— 两边由
"语义等价检查"锁死：去掉 docstring 之后两边的 AST 必须逐字节相同。

用法：  python3 tools/make_device_copy.py [输出路径]
"""
import ast
import io
import os
import sys
import tokenize

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   'openmv_keypoint_bench.py')

HEAD = ("# -*- coding: utf-8 -*-\n"
        "# 【这是自动生成的精简副本，不要直接改这个文件】\n"
        "# 带完整注释的主文件：sim/tools/openmv_keypoint_bench.py\n"
        "# 生成方式：      python3 tools/make_device_copy.py\n"
        "# 为什么要精简：  板子上编译时源码本身占堆内存，注释太多会直接 OOM。\n")


def _docstring_lines(tree):
    """返回所有文档字符串所占的行号；只有 docstring 的函数记下来单独处理。"""
    kill = set()
    need_pass = []
    for n in ast.walk(tree):
        if not isinstance(n, (ast.Module, ast.FunctionDef,
                              ast.AsyncFunctionDef, ast.ClassDef)):
            continue
        body = getattr(n, 'body', None)
        if not body:
            continue
        f = body[0]
        if not (isinstance(f, ast.Expr) and isinstance(f.value, ast.Constant)
                and isinstance(f.value.value, str)):
            continue
        for ln in range(f.lineno, f.end_lineno + 1):
            kill.add(ln)
        if len(body) == 1 and not isinstance(n, ast.Module):
            need_pass.append((f.lineno, f.col_offset))
    return kill, need_pass


def strip(src):
    tree = ast.parse(src)
    kill, need_pass = _docstring_lines(tree)
    pass_at = dict((ln, col) for ln, col in need_pass)

    # ① 先按 token 精确切掉注释（不能按 '#' 找，字符串里也有 '#'）
    lines = src.split('\n')
    cuts = {}
    for t in tokenize.generate_tokens(io.StringIO(src).readline):
        if t.type == tokenize.COMMENT:
            r, c = t.start
            cuts.setdefault(r, c)
    for r, c in cuts.items():
        lines[r - 1] = lines[r - 1][:c].rstrip()

    # ② 去掉文档字符串所在的行；只有 docstring 的函数补一句 pass
    out = []
    for i, l in enumerate(lines, 1):
        if i in kill:
            if i in pass_at:
                out.append(' ' * pass_at[i] + 'pass')
            continue
        out.append(l)

    # ③ 压掉空行（连续空行只留一个，缩进块内的空行直接删）
    res = []
    for l in out:
        if l.strip() == '':
            if res and res[-1].strip() == '':
                continue
            res.append('')
        else:
            res.append(l.rstrip())
    return HEAD + '\n'.join(res).strip('\n') + '\n'


def _norm(src):
    """去掉 docstring 之后的 AST 转储 —— 用来证明精简没有改变语义。"""
    tree = ast.parse(src)
    for n in ast.walk(tree):
        body = getattr(n, 'body', None)
        if not isinstance(body, list) or not body:
            continue
        if not isinstance(n, (ast.Module, ast.FunctionDef,
                              ast.AsyncFunctionDef, ast.ClassDef)):
            continue
        f = body[0]
        if (isinstance(f, ast.Expr) and isinstance(f.value, ast.Constant)
                and isinstance(f.value.value, str)):
            if len(body) == 1:
                body[0] = ast.Pass()
            else:
                del body[0]
    return ast.dump(tree, annotate_fields=True, include_attributes=False)


def build(src_path=SRC, out_path=None):
    src = io.open(src_path, encoding='utf-8').read()
    slim = strip(src)
    a, b = _norm(src), _norm(slim)
    if a != b:
        raise SystemExit('!! 精简改变了语义，拒绝输出')
    if out_path:
        io.open(out_path, 'w', encoding='utf-8').write(slim)
    return src, slim


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/keypoint_bench.py'
    src, slim = build(out_path=out)
    print('主文件   %7d 字节 / %4d 行' % (len(src.encode('utf-8')),
                                       src.count('\n') + 1))
    print('精简副本 %7d 字节 / %4d 行  -> %s'
          % (len(slim.encode('utf-8')), slim.count('\n') + 1, out))
    print('减少 %.0f%%；语义等价检查（去 docstring 后 AST 逐字节相同）通过'
          % (100.0 * (1 - len(slim.encode('utf-8')) / float(len(src.encode('utf-8'))))))
