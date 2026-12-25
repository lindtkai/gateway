#!/usr/bin/env bash
#===============================================================================
# 文件名  : check_syntax.sh
# 功能    : 质量门禁 12 —— 每次代码写完/修改完自动执行的语法检查
#           依据 doc/00-engineering/fpga编写代码规范.md §16 / §16.1
#           自动定位本机 Vivado xvlog/xelab（先编译后静态展开），
#           无 Vivado 时回退 iverilog / verilator 真实编译器。
#           注：.vh 头文件由 `include 在 .v 内展开，不单独作为编译单元提交。
# 用法    : ./prj/script/check_syntax.sh [目录...]   # 缺省检查 rtl sim
# 退出码  : 0 = 0 error, 1 = 存在语法或展开错误
# 环境    : Windows 下用 Git Bash 执行（本机 bash 不在 PATH），调用方式：
#           "C:\Program Files\Git\bin\bash.exe" prj/script/check_syntax.sh
# 产物    : 统一落在 out/sim/syntax/（已 gitignore），不污染工作区
#===============================================================================
set -u

dirs="${*:-rtl sim}"
ROOT="$(pwd -W 2>/dev/null || pwd)"
SIMDIR="$ROOT/out/sim/syntax"
mkdir -p "$SIMDIR"

VIVADO_BIN="${VIVADO_BIN:-D:/software/XILINX/vivado2018/Vivado/2018.3/bin}"
XVLOG=""
XELAB=""
if [ -f "$VIVADO_BIN/xvlog" ]; then
    XVLOG="$VIVADO_BIN/xvlog"
    XELAB="$VIVADO_BIN/xelab"
elif command -v xvlog >/dev/null 2>&1; then
    XVLOG="xvlog"
    XELAB="xelab"
fi

files=()
while IFS= read -r f; do
    files+=("$ROOT/$f")
done < <(find $dirs -type f -name '*.v' | sort)

if [ ${#files[@]} -eq 0 ]; then
    echo "ERROR: 未找到任何 .v 文件（检查目录：$dirs）"
    exit 1
fi

if [ -n "$XVLOG" ]; then
    echo "Vivado 语法检查：xvlog 编译 + xelab 静态展开（${#files[@]} 个 .v）"
    (cd "$SIMDIR" && "$XVLOG" -log xvlog_syntax.log "${files[@]}" >/dev/null 2>&1)
    rc=$?
    if [ $rc -ne 0 ]; then
        echo "ERROR: xvlog 编译失败（退出码 $rc），详见 out/sim/syntax/xvlog_syntax.log"
        grep -E 'ERROR:|WARNING:' "$SIMDIR/xvlog_syntax.log" | head -30
        exit 1
    fi
    if grep -q 'ERROR:' "$SIMDIR/xvlog_syntax.log"; then
        echo "ERROR: xvlog 报告语法错误："
        grep -E 'ERROR:' "$SIMDIR/xvlog_syntax.log" | head -30
        exit 1
    fi
    if [ -f "$ROOT/sim/tb/tb_gateway_top.v" ]; then
        top="work.tb_gateway_top"
    else
        top="work.gateway_top"
    fi
    (cd "$SIMDIR" && "$XELAB" -log xelab.log "$top" >/dev/null 2>&1)
    rc=$?
    if [ $rc -ne 0 ] || grep -q 'ERROR:' "$SIMDIR/xelab.log"; then
        echo "ERROR: xelab 静态展开失败（顶层 $top），详见 out/sim/syntax/xelab.log"
        grep -E 'ERROR:' "$SIMDIR/xelab.log" | head -30
        exit 1
    fi
    n_warn=$(grep -c 'WARNING:' "$SIMDIR/xelab.log" || true)
    echo "PASS: xvlog + xelab 0 error（顶层 $top，xelab warning $n_warn 条按 §16 门禁 5 逐条核对）"
    exit 0
fi

if command -v iverilog >/dev/null 2>&1; then
    echo "iverilog 语法检查（-g2005 -tnull，${#files[@]} 个 .v）"
    iverilog -g2005 -tnull -o "$SIMDIR/syntax.out" "${files[@]}"
    exit $?
fi

if command -v verilator >/dev/null 2>&1; then
    echo "Verilator 语法检查（--lint-only，${#files[@]} 个 .v）"
    verilator --lint-only --language 1364-2005 -Wno-fatal "${files[@]}"
    exit $?
fi

echo "ERROR: 未找到本机 Verilog 编译器（Vivado xvlog / iverilog / verilator），无法执行语法检查"
echo "       Vivado 默认路径：$VIVADO_BIN，可用环境变量 VIVADO_BIN 覆盖"
exit 1
