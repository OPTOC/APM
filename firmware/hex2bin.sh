#!/bin/bash
# 将指定文件夹下的所有 hex 文件转换为 bin 文件
# 默认输出到 firmware/YYYYMMDDHHMM,可用 -o 指定其它目录

set -e

usage() {
    echo "用法: $0 <hex文件所在文件夹> [objcopy工具路径] [-o 输出目录]"
    echo ""
    echo "参数:"
    echo "  <hex文件所在文件夹>     必填,源 hex 文件所在目录"
    echo "  [objcopy工具路径]       可选,默认 arm-none-eabi-objcopy"
    echo "  -o <输出目录>           可选,指定 bin 文件输出目录"
    echo "                            不传则使用 firmware/YYYYMMDDHHMM"
    echo "                            相对路径会以脚本所在目录(firmware)为基准"
    echo "                            绝对路径直接使用"
    echo ""
    echo "示例:"
    echo "  $0 /path/to/hex/files"
    echo "  $0 /path/to/hex/files arm-none-eabi-objcopy"
    echo "  $0 /path/to/hex/files -o my_build"
    echo "  $0 /path/to/hex/files arm-none-eabi-objcopy -o /tmp/out/202606051800"
    exit 1
}

if [ $# -lt 1 ]; then
    usage
fi

SRC_DIR="$1"
OBJCOPY="arm-none-eabi-objcopy"
CUSTOM_OUT=""

# 解析参数:第 1 个是源目录,第 2 个可能是 objcopy 也可能是 -o,后面跟 -o <dir>
shift
while [ $# -gt 0 ]; do
    case "$1" in
        -o)
            if [ -z "$2" ]; then
                echo "错误: -o 后需要指定输出目录"
                usage
            fi
            CUSTOM_OUT="$2"
            shift 2
            ;;
        -h|--help)
            usage
            ;;
        -*)
            echo "错误: 未知参数 $1"
            usage
            ;;
        *)
            # 第 2 个非选项位置参数视为 objcopy
            if [ "$OBJCOPY" = "arm-none-eabi-objcopy" ]; then
                OBJCOPY="$1"
                shift
            else
                echo "错误: 多余的参数 $1"
                usage
            fi
            ;;
    esac
done

# 检查源文件夹是否存在
if [ ! -d "$SRC_DIR" ]; then
    echo "错误: 文件夹不存在: $SRC_DIR"
    exit 1
fi

# 检查 objcopy 是否可用
if ! command -v "$OBJCOPY" >/dev/null 2>&1; then
    echo "错误: 找不到 objcopy 工具: $OBJCOPY"
    echo "请确认已安装 arm-none-eabi 工具链,或将工具路径作为参数传入"
    exit 1
fi

# 确定输出目录
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
if [ -n "$CUSTOM_OUT" ]; then
    # 相对路径以 firmware 为基准,绝对路径直接使用
    case "$CUSTOM_OUT" in
        /*) OUT_DIR="$CUSTOM_OUT" ;;
        *)  OUT_DIR="$SCRIPT_DIR/$CUSTOM_OUT" ;;
    esac
else
    TIMESTAMP=$(date +"%Y%m%d%H%M")
    OUT_DIR="$SCRIPT_DIR/$TIMESTAMP"
fi

if [ -d "$OUT_DIR" ]; then
    echo "警告: 输出文件夹已存在,直接复用: $OUT_DIR"
else
    mkdir -p "$OUT_DIR"
fi

echo "源文件夹: $SRC_DIR"
echo "输出文件夹: $OUT_DIR"
echo "objcopy 工具: $OBJCOPY"
echo "----------------------------------------"

# 遍历所有 hex 文件
count=0
shopt -s nullglob
for hex_file in "$SRC_DIR"/*.hex "$SRC_DIR"/*.HEX; do
    base_name=$(basename "$hex_file")
    name_no_ext="${base_name%.*}"
    bin_file="$OUT_DIR/${name_no_ext}.bin"

    echo "转换: $base_name -> ${name_no_ext}.bin"
    "$OBJCOPY" -I ihex -O binary "$hex_file" "$bin_file"

    if [ $? -eq 0 ] && [ -f "$bin_file" ]; then
        size=$(stat -c%s "$bin_file" 2>/dev/null || stat -f%z "$bin_file" 2>/dev/null)
        echo "  成功,大小: $size 字节"
        count=$((count + 1))
    else
        echo "  失败"
    fi
done
shopt -u nullglob

echo "----------------------------------------"
echo "完成,共转换 $count 个文件,输出目录: $OUT_DIR"
