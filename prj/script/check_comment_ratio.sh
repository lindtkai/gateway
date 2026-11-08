#!/usr/bin/env bash
#===============================================================================
# 文件名  : check_comment_ratio.sh
# 功能    : 质量门禁 —— 检查 .v/.vh 文件注释率是否 ≥ 70%
#           依据 doc/00-engineering/工程规范.md §2.1（P-02）
# 用法    : ./prj/script/check_comment_ratio.sh [目录...]
#           缺省检查 rtl sim
# 退出码  : 0 = 全部达标, 1 = 存在低于阈值的文件
# 环境    : Windows 下用 Git Bash 执行（本机 bash 不在 PATH），调用方式：
#           "C:\Program Files\Git\bin\bash.exe" prj/script/check_comment_ratio.sh
# 自检    : prj/script/selftest/ 为门禁用例（故意违规），可用来验证门禁真能报错
# 说明    : 统计口径见下；文件头注释计入总数（规范 §2.1）
#           注释行 = 整行 // 注释 + /* */ 块内行 + 行尾 // 注释
#           代码行 = 非空非纯注释的行（行尾带注释的行两边都计）
#===============================================================================
set -u

MIN=70
DIRS="${*:-rtl sim}"

echo "注释率门禁：阈值 ${MIN}%   统计目录：${DIRS}"
echo "--------------------------------------------------------------"
printf "%-9s %-7s %-7s %s\n" "注释率" "注释行" "代码行" "文件"

fail=0
found=0

for f in $(find $DIRS -type f \( -name '*.v' -o -name '*.vh' \) 2>/dev/null | sort); do
    found=$((found + 1))

    # awk 每个文件输出：比率 注释行 代码行 判定
    result=$(awk -v min="$MIN" '
        BEGIN { inblk = 0; code = 0; cmt = 0 }

        {
            line = $0

            # 在块注释内：整行算注释，遇到 */ 结束块
            if (inblk == 1) {
                cmt++
                if (index(line, "*/") > 0) { inblk = 0 }
                next
            }

            # 空行：不计入分母也不计入分子
            if (line ~ /^[[:space:]]*$/) { next }

            # 整行 // 注释
            if (line ~ /^[[:space:]]*\/\//) { cmt++; next }

            # 块注释起始
            if (line ~ /^[[:space:]]*\/\*/) {
                cmt++
                if (index(line, "*/") == 0) { inblk = 1 }
                next
            }

            # 其余为代码行；带行尾 // 的同时计入注释行
            code++
            if (line ~ /\/\//) { cmt++ }
        }

        END {
            if (code == 0) {
                # 纯注释或无代码文件：无意义，直接判过但给出提示
                printf "   n/a     %-7d %-7d SKIP\n", cmt, code
            } else {
                ratio = cmt * 100.0 / code
                verdict = (ratio >= min) ? "PASS" : "FAIL"
                printf "%6.1f%%  %-7d %-7d %s\n", ratio, cmt, code, verdict
            }
        }
    ' "$f")

    printf "%s  %s\n" "$result" "$f"

    case "$result" in
        *FAIL*) fail=$((fail + 1)) ;;
    esac
done

echo "--------------------------------------------------------------"

if [ "$found" -eq 0 ]; then
    echo "提示：统计目录下没有 .v/.vh 文件，无需检查。"
    exit 0
fi

if [ "$fail" -eq 0 ]; then
    echo "PASS：${found} 个文件注释率均 ≥ ${MIN}%"
    exit 0
else
    echo "FAIL：${fail} / ${found} 个文件注释率低于 ${MIN}%（工程规范 P-02）"
    echo "提示：注释要写「为什么」，不要复述代码；复述式注释评审时按无效处理。"
    exit 1
fi
