#!/usr/bin/env bash
# make_deploy_package.sh — 组装可部署实车的自包含包
#
# 背景（为什么必须自带 OpenVINO 运行时）：
#   构建机链接的 soname 是 libopenvino.so.2540（OpenVINO 2025.4.0），而实车装的
#   2026.3.1 只提供 libopenvino.so.2631 —— soname 对不上，改任何路径指向都无效。
#   因此把 2025.4.0 运行时子集（core + ONNX/IR frontend + GPU/CPU plugin + TBB）
#   打进包内，由 run.sh 用 LD_LIBRARY_PATH 统一解析，包自包含运行，不依赖目标机
#   安装同版本 OpenVINO，也不动实车已有的 2026.3.1。
#
# 布局（复刻仓库两层结构——路径权威 common/paths.hpp：executableRoot() =
#   exe 上两级，config/ 与 output/ 必须是它的直接子目录）：
#   <dest>/                          = executableRoot()（仓库根等价物）
#   ├── config/                      配置树（loading_plugin_list 已切到目标 profile）
#   └── output/
#       ├── app
#       ├── lib*.so                  本仓全部运行时库 + 插件（output/ 产物）
#       ├── libopenvino* libtbb*     随包 OpenVINO 运行时子集（符号链接已扁平化）
#       ├── cache.json               GPU kernel 选择缓存提示
#       ├── models/                  推理模型（.onnx）
#       └── run.sh                   启动器：LD_LIBRARY_PATH 指包内后 exec app
#
# OpenVINO 2025.x 插件发现：按 libopenvino.so 所在目录 dlopen
#   libopenvino_intel_gpu_plugin.so，全部平铺在 output/ 即满足。
#
# 用法：
#   scripts/make_deploy_package.sh [dest_dir] [profile]
#   dest_dir 默认 deploy/26AutoAim_<date>；profile 默认 plugins（生产上车），
#   可传 debug_sim_no_serial 等做无硬件联调。
#
# 实车系统依赖（包外，实车已具备）：OpenCV(libopencv*.so.406) / glog / fmt9 /
#   X11 / ocl-icd + intel-opencl-icd（GPU 推理 OpenCL 用户态驱动）。

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="$REPO_ROOT/output"
OV_LIB="/opt/intel/openvino_2025.4.0/runtime/lib/intel64"
OV_TBB="/opt/intel/openvino_2025.4.0/runtime/3rdparty/tbb/lib"

DEST="${1:-$REPO_ROOT/deploy/26AutoAim_$(date +%Y%m%d)}"
PROFILE="${2:-plugins}"

# ---- 前置检查 -------------------------------------------------------------
[ -x "$OUT_DIR/app" ] || { echo "ERROR: $OUT_DIR/app 不存在，先 cmake --build build"; exit 1; }
[ -f "$OV_LIB/libopenvino.so.2540" ] || { echo "ERROR: 找不到 $OV_LIB（本脚本绑定 2025.4.0 构建机）"; exit 1; }

# profile 合法性：runtime_config.json 的插件列表键里必须能找到
grep -q "\"$PROFILE\":" "$REPO_ROOT/config/runtime_config.json" || {
    echo "ERROR: profile '$PROFILE' 不是 runtime_config.json 里的插件列表键"; exit 1; }

BIN_DIR="$DEST/output"
echo "==> 组装 $DEST (profile=$PROFILE)"
rm -rf "$DEST"
mkdir -p "$BIN_DIR"

# ---- 1) 本仓产物：app + 全部 lib*.so（测试二进制不带 .so 后缀，天然排除） ----
cp "$OUT_DIR/app" "$BIN_DIR/"
cp "$OUT_DIR"/lib*.so "$BIN_DIR/"

# ---- 2) OpenVINO 运行时子集（cp -L 把符号链接扁平化和真身落成单文件） ----
# core：NNdeployment NEEDED libopenvino.so.2540
cp -L "$OV_LIB/libopenvino.so.2540"              "$BIN_DIR/libopenvino.so.2540"
# ONNX frontend：模型是 .onnx（config model_path 实测值），读模型必需
cp -L "$OV_LIB/libopenvino_onnx_frontend.so.2540" "$BIN_DIR/libopenvino_onnx_frontend.so.2540"
# IR frontend：.xml 模型后备（体积小，防御性携带）
cp -L "$OV_LIB/libopenvino_ir_frontend.so.2540"   "$BIN_DIR/libopenvino_ir_frontend.so.2540"
# GPU 插件（主设备）+ CPU 插件（ensureModelLoaded 的降级路径）
cp -L "$OV_LIB/libopenvino_intel_gpu_plugin.so"   "$BIN_DIR/"
cp -L "$OV_LIB/libopenvino_intel_cpu_plugin.so"   "$BIN_DIR/"
# TBB：libopenvino.so.2540 与 GPU 插件的 NEEDED（libtbb.so.12 / libtbbmalloc.so.2）
cp -L "$OV_TBB/libtbb.so.12"                      "$BIN_DIR/libtbb.so.12"
cp -L "$OV_TBB/libtbbmalloc.so.2"                 "$BIN_DIR/libtbbmalloc.so.2"
# GPU kernel 选择缓存提示（可选，放 libopenvino 旁）
cp "$OV_LIB/cache.json" "$BIN_DIR/" 2>/dev/null || true

# ---- 3) 模型 + 配置（两层布局：config 在根、models 在 output/） ----
cp -r "$OUT_DIR/models" "$BIN_DIR/models"
cp -r "$REPO_ROOT/config" "$DEST/config"
sed -i -E "s/(\"loading_plugin_list\"[[:space:]]*:[[:space:]]*\")[^\"]*/\1$PROFILE/" \
    "$DEST/config/runtime_config.json"
grep -q "\"loading_plugin_list\"[[:space:]]*:[[:space:]]*\"$PROFILE\"" \
    "$DEST/config/runtime_config.json" || { echo "ERROR: profile 切换失败"; exit 1; }

# ---- 4) 启动器（包根启动：解析到 output/ 后 exec） --------------------------
# LD_LIBRARY_PATH 优先级高于二进制内烤死的 RUNPATH：残留的构建机绝对路径轮不到
# 生效；且进程级生效，覆盖 Intel 预编译库（自身无 RUNPATH）的传递依赖解析。
cat > "$DEST/run.sh" <<'EOF'
#!/usr/bin/env bash
# 26AutoAim 自包含启动器——库解析全部指向包内，勿绕过本脚本直接启动 output/app。
# 实车系统依赖（包外）：OpenCV(libopencv*.so.406) / glog / fmt9 / ocl-icd +
# intel-opencl-icd（GPU 推理驱动，装法见 docs/RUNTIME_ENV.md）。
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="$DIR/output${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$DIR/output/app" "$@"
EOF
chmod +x "$DEST/run.sh"

# ---- 5) 单文件归档（U盘交付形态：FAT32 拷目录会丢执行权限，tar.gz 完整保留） ----
TARBAR="${DEST%/}.tar.gz"
tar -czf "$TARBAR" -C "$(dirname "$DEST")" "$(basename "$DEST")"
echo "==> 完成：$DEST"
du -sh "$DEST"
echo "    文件数：$(find "$DEST" -type f | wc -l)"
echo "==> U盘交付包：$TARBAR ($(du -h "$TARBAR" | cut -f1))"
echo "    实车部署：tar -xzf $(basename "$TARBAR") && cd $(basename "$DEST") && ./run.sh"
md5sum "$TARBAR"
