#!/usr/bin/env bash
#===============================================================================
# 文件名  : check_format.sh
# 功能    : 质量门禁 11 —— 缩进与代码排版（§4.1/§4.2/§4.3、§11、§17）
#           依据 doc/00-engineering/fpga编写代码规范.md v1.13
# 用法    : ./prj/script/check_format.sh [目录...]   # 缺省检查 rtl sim
# 退出码  : 0 = 通过, 1 = 存在违规
# 环境    : Windows 下用 Git Bash 执行，调用方式：
#           "C:\Program Files\Git\bin\bash.exe" prj/script/check_format.sh
#===============================================================================
set -u
dirs="${*:-rtl sim}"
node - "$dirs" <<'NODE'
const fs = require('fs'), path = require('path');
const dec = new TextDecoder('gb18030', { fatal: true });
const dirs = process.argv[2].split(/\s+/);
const files = [];
function walk(d) {
  if (!fs.existsSync(d)) return;
  for (const e of fs.readdirSync(d, { withFileTypes: true })) {
    const p = path.join(d, e.name);
    if (e.isDirectory()) walk(p);
    else if (/\.(v|vh)$/.test(e.name)) files.push(p);
  }
}
dirs.forEach(walk);

const kinds = {
  map: /^\s*\.[A-Za-z_]\w*\s*\(/,
  decl: /^\s*(wire|reg|integer|localparam|parameter)\b/,
  port: /^\s*(input|output|inout)\b/,
  assign: /^\s*assign\b/
};
const errs = [];
let checked = 0;

function stripCode(l) {
  let s = '', str = false;
  for (let i = 0; i < l.length; i++) {
    const c = l[i], n = l[i + 1];
    if (str) { s += c; if (c === '"') str = false; continue; }
    if (c === '"') { str = true; s += c; continue; }
    if (c === '/' && (n === '/' || n === '*')) break;
    s += c;
  }
  return s.replace(/\/\*[\s\S]*?\*\//g, '');
}

for (const f of files.sort()) {
  checked++;
  const lines = dec.decode(fs.readFileSync(f)).replace(/\r\n/g, '\n').split('\n');
  let blk = false;
  const codeOf = lines.map(l => {
    if (blk) {
      const end = l.indexOf('*/');
      if (end < 0) return null;
      blk = false;
      l = l.slice(end + 2);
    }
    let s = '', str = false, i = 0;
    for (; i < l.length; i++) {
      const c = l[i], n = l[i + 1];
      if (str) { s += c; if (c === '"') str = false; continue; }
      if (c === '"') { str = true; s += c; continue; }
      if (c === '/' && n === '/') break;
      if (c === '/' && n === '*') { const e = l.indexOf('*/', i + 2); if (e < 0) { blk = true; break; } i = e + 1; continue; }
      s += c;
    }
    return s.trim();
  });

  let openParen = 0;
  lines.forEach((l, i) => {
    const ln = f + ':' + (i + 1);
    if (/\t/.test(l)) errs.push(ln + ' 含 Tab（§4.1）');
    if (/[ \t]+$/.test(l)) errs.push(ln + ' 行尾多余空格（§4.1）');
    if (l.length > 100) errs.push(ln + ' 行宽 ' + l.length + ' > 100（§4.1）');
    const c = codeOf[i];
    if (c === null) return;
    if (c === '') return;
    if (/^\s*begin(\s*:\s*\w+)?\s*$/.test(l)) errs.push(ln + ' begin 独占一行，须 K&R 同行（§4.2）');
    if (/\)\s*begin\b/.test(c) && !/\)\s+begin\b/.test(c)) errs.push(ln + ' )begin 缺少空格（§4.2）');
    if (/^end\s*$/.test(c)) {
      const nx = codeOf[i + 1] || '';
      if (/^else\b/.test(nx)) errs.push(ln + ' end 与 else 分行，须 end else 同行（§4.2）');
      if (/^end\s*$/.test(l)) errs.push(ln + ' end 落在第 0 列（§4.1）');
    }
    if (/\s+[,;]/.test(c)) errs.push(ln + ' 行尾 ,/; 前填空格（§4.3）');
    // §4.3 v1.12：localparam 声明行尾注释不得吞掉 ;（模块参数列表 parameter 由逗号分隔，末项无分号）
    if (/^\s*localparam\b/.test(l) && l.indexOf('//') >= 0 && !/;\s*\/\//.test(l)) {
      errs.push(ln + ' localparam 声明行尾 ; 被 // 注释吞掉（§4.3）');
    }
    // §4.3 v1.13：禁止自赋值（曾导致 reg_ctrl.v 转发表索引恒为高阻）
    const selfAssign = c.match(/^assign\s+([A-Za-z_]\w*)\s*=\s*\1\s*;/);
    if (selfAssign) errs.push(ln + ' 组合自赋值无驱动：' + selfAssign[1] + '（§4.3）');
    const lead = (l.match(/^ */) || [''])[0].length;
    if (/\b(always|initial)\b/.test(c) && /\bbegin\b/.test(c)) {
      let j = i + 1;
      while (j < lines.length && !codeOf[j]) j++;
      if (j < lines.length && codeOf[j] !== 'end' && codeOf[j] !== 'endmodule') {
        const nl = (lines[j].match(/^ */) || [''])[0].length;
        if (nl < lead + 4) errs.push(ln + ' 下一行未相对 always 缩进 4 空格（§4.1）');
      }
    }
    // 续行与端口映射按 §4.3 对齐到 '(' 列，不强制 4 的倍数；语句起始行强制 4 空格缩进
    const isContinuation = openParen > 0 || /^\s*\./.test(c);
    if (!isContinuation && lead % 4 !== 0) errs.push(ln + ' 代码行缩进 ' + lead + ' 非 4 的倍数（§4.1）');
    for (const ch of c) {
      if (ch === '(') openParen++;
      else if (ch === ')' && openParen > 0) openParen--;
    }
    if (/^\s*\).*;/.test(l)) openParen = 0;
  });

  // §4.3 v1.9：连续块行尾 // 注释对齐到同一列
  let run = [], kind = null;
  function flush() {
    if (run.length >= 2) {
      const cols = run.map(r => r.col);
      if (Math.max(...cols) - Math.min(...cols) > 0) {
        const col = Math.min(100, Math.max(...run.map(r => r.codeLen)) + 2);
        if (col > Math.max(...run.map(r => r.codeLen))) {
          errs.push(f + ':' + run[0].i + '-' + run[run.length - 1].i +
            ' 连续块行尾 // 注释列未对齐：' + [...new Set(cols)].sort((a, b) => a - b).join(',') + '（§4.3）');
        }
      }
    }
    run = [];
  }
  lines.forEach((l, i) => {
    const k = l.indexOf('//');
    let kk = null;
    if (k >= 0) for (const [n, re] of Object.entries(kinds)) if (re.test(l)) { kk = n; break; }
    if (kk) {
      const code = l.slice(0, k).replace(/\s+$/, '');
      if (kk !== kind) flush();
      kind = kk;
      run.push({ i: i + 1, col: k, codeLen: code.length });
    } else flush();
  });
  flush();

  // §4.3 v1.13：实例参数/端口列表相邻项之间必须有逗号，禁止行尾注释吞掉逗号
  for (let i = 0; i < lines.length; i++) {
    const cur = codeOf[i];
    if (!cur || !/^\.[A-Za-z_]\w*\s*\(/.test(cur)) continue;
    let j = i + 1;
    while (j < lines.length && !codeOf[j]) j++;
    if (j >= lines.length || !/^\.[A-Za-z_]\w*\s*\(/.test(codeOf[j])) continue;
    const c = lines[i].slice(0, lines[i].indexOf('//') >= 0 ? lines[i].indexOf('//') : undefined);
    let depth = 0;
    for (const ch of c) { if (ch === '(') depth++; else if (ch === ')') depth--; }
    if (depth === 0 && !/,\s*$/.test(c.trim())) {
      errs.push(f + ':' + (i + 1) + ' 参数/端口列表相邻项缺少逗号（§4.3）');
    }
  }
}

if (errs.length) {
  console.log('FAIL: 排版违规 ' + errs.length + ' 处（检查 ' + checked + ' 个文件）');
  errs.slice(0, 60).forEach(e => console.log('  ' + e));
  if (errs.length > 60) console.log('  ... 其余 ' + (errs.length - 60) + ' 处省略');
  process.exit(1);
}
console.log('PASS: 全部 ' + checked + ' 个文件符合 §4.1/§4.2/§4.3 排版要求');
NODE
exit $?
