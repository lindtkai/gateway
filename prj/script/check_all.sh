#!/usr/bin/env bash
#===============================================================================
# 文件名  : check_all.sh
# 功能    : 代码写完/修改完及提交前的一键自动门禁（§16.1）
#           依次执行：语言 → 注释率 → 排版 → 语法编译（xvlog + xelab）
#           任一失败立即中止，全部通过方可继续编码或提交
# 用法    : ./prj/script/check_all.sh
# 退出码  : 0 = 全部通过, 1 = 存在违规
#===============================================================================
set -u

rc=0
for s in check_lang.sh check_comment_ratio.sh check_format.sh check_syntax.sh; do
    echo "===== $s ====="
    "C:/Program Files/Git/bin/bash.exe" "prj/script/$s" || { rc=1; break; }
done

if [ $rc -eq 0 ]; then
    echo "PASS: 自动门禁全部通过（语言 / 注释率 / 排版 / 语法编译）"
else
    echo "FAIL: 自动门禁未通过，须修复至 0 error 后方可继续"
fi
exit $rc
