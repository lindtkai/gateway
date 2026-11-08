#!/usr/bin/env bash
#===============================================================================
# 文件名  : check_lang.sh
# 功能    : 质量门禁 1 —— 只允许 Verilog-2005，禁止 SystemVerilog / VHDL
#           依据 doc/00-engineering/fpga编写代码规范.md §1.1 / §1.2 / §1.3 / §16
# 用法    : ./prj/script/check_lang.sh [目录...]   # 缺省检查 rtl sim
# 退出码  : 0 = 通过, 1 = 存在违规
# 环境    : Windows 下用 Git Bash 执行（本机 bash 不在 PATH），调用方式：
#           "C:\Program Files\Git\bin\bash.exe" prj/script/check_lang.sh
# 自检    : prj/script/selftest/ 为门禁用例（故意违规），可用来验证门禁真能报错
#===============================================================================
set -u

rc=0
dirs="${*:-rtl sim}"

# ---- 1) 扩展名白名单：只许 .v / .vh ----
bad=$(find $dirs -type f \( -name '*.sv'  -o -name '*.svh' \
                         -o -name '*.vhd' -o -name '*.vhdl' \) 2>/dev/null)
if [ -n "$bad" ]; then
    echo "ERROR: 出现禁止的文件扩展名（.sv/.svh/.vhd/.vhdl）:"
    echo "$bad"
    rc=1
fi

# ---- 2) SV/VHDL 关键字黑名单 ----
# 改规范时同步更新本条 pattern（规范 §1.3 的对照表）
pat='\b(always_ff|always_comb|always_latch|logic|typedef|interface|modport|clocking|program|class|unique[[:space:]]+case|priority[[:space:]]+case|\$bits|std_logic|architecture|entity)\b'
hits=$(grep -rnE --include='*.v' --include='*.vh' "$pat" $dirs 2>/dev/null)
if [ -n "$hits" ]; then
    echo "ERROR: 检测到 SystemVerilog / VHDL 语法:"
    echo "$hits"
    rc=1
fi

# ---- 3) 文件头语言字段 ----
# 规范 §14.1：文件头必须声明「语言 : Verilog-2005」
missing=$(grep -rLE --include='*.v' 'Verilog-2005' $dirs 2>/dev/null)
if [ -n "$missing" ]; then
    echo "WARNING: 以下文件头缺少 'Verilog-2005' 语言声明（规范 §14.1）:"
    echo "$missing"
fi

if [ $rc -eq 0 ]; then
    echo "PASS: 全部文件符合 Verilog-2005"
fi
exit $rc
