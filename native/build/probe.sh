#!/usr/bin/env bash

set -uo pipefail
export MSYS_NO_PATHCONV=1
N="$(cygpath -m "$(cd "$(dirname "$0")/.." && pwd)")"
SRCDIR="${SRCDIR:-src}"; LIST="${LIST:-sources_dh8d-fs.txt}"
SDK="C:/MSFS 2024 SDK"; CLANG="$SDK/WASM/llvm/bin/clang-cl.exe"; LD="$SDK/WASM/llvm/bin/wasm-ld.exe"; SYS="$SDK/WASM/wasi-sysroot"
OD="${OD:-$N/build/out_probe}"; OBJ="$OD/obj"; rm -rf "$OBJ"; mkdir -p "$OBJ"
FLAGS=(/nologo /O2 /GS- --target=wasm32-unknown-wasi "/clang:--sysroot=$SYS" /clang:-fstack-size-section /clang:-mbulk-memory
  /clang:-fvisibility=hidden /clang:-ffunction-sections /clang:-fdata-sections /clang:-fno-stack-protector
  /clang:-fno-exceptions /clang:-fms-extensions -Werror=return-type -Wno-unused-command-line-argument
  /D_MSFS_WASM /D__wasi__ "/I$SYS/include" "/I$SYS/include/c++/v1" "/I$SDK/WASM/include" "/I$SDK/SimConnect SDK/include" "/I$N/$SRCDIR"
  /D_LIBCPP_HAS_NO_THREADS /TP /std:c++20 /Zc:__cplusplus /DDH8_NATIVE_PKG ${EXTRA_DEFS:-})
node "$(cygpath -m "$N/build/ccpar.js")" "$N/$SRCDIR" "$N/$LIST" "$(cygpath -m "$OBJ")" "$CLANG" -- "${FLAGS[@]}" || { echo COMPILE FAIL; exit 1; }
LIB="$SYS/lib/wasm32-wasi"
"$LD" "@$(cygpath -m "$OBJ/objs.rsp")" --no-entry --stack-guard-page --allow-undefined --export-dynamic --export malloc --export free --export __wasm_call_ctors --export-table \
  --export mallinfo --export mchunkit_begin --export mchunkit_next --export get_pages_state --export mark_decommit_pages \
  -L "$LIB" -lc++ -lc++abi -lc "$LIB/libclang_rt.builtins-wasm32.a" "$SDK/WASM/WasmVersions/MSFS_WasmVersions.a" --export GetSimConnectVersion --export GetExtensionVersion --export GetExtensionVersionBuffer \
  --strip-debug --gc-sections -O3 -z stack-size=1048576 --global-base=1048576 -o "$OD/${OUTNAME:-dh8d-fs}.wasm"
node "$N/build/fix_features.js" "$OD/${OUTNAME:-dh8d-fs}.wasm" "$OD/${OUTNAME:-dh8d-fs}.wasm" >/dev/null
