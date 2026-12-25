#!/usr/bin/env bash
# Builds a native test and runs it on a connected device/emulator.
#   tools/native-bench.sh <test.cpp> <arm64|x86_64> [cpp source dir] [args...] [-- args...]
# arm64 exercises the production Tango core; it also runs on x86_64 Android 14
# emulators through their ARM translation. x86_64 exercises the fallback path.
set -euo pipefail
export MSYS_NO_PATHCONV=1
root="$(cd "$(dirname "$0")/.." && pwd)"; root="$(cygpath -m "$root" 2>/dev/null || echo "$root")"
test_src="$1"; arch="$2"; src="${3:-$root/app/src/main/cpp}"; shift; shift; shift || true
sdk="${ANDROID_HOME:-$LOCALAPPDATA/Android/Sdk}"
adb="$sdk/platform-tools/adb"
ndk="$sdk/ndk/27.0.12077973/toolchains/llvm/prebuilt/windows-x86_64"

case "$arch" in
  arm64) triple=aarch64-linux-android26; libs="$root/app/src/main/jniLibs/arm64-v8a" ;;
  x86_64) triple=x86_64-linux-android26; libs="" ;;
  *) echo "unknown arch $arch" >&2; exit 2 ;;
esac
name="$(basename "$test_src" .cpp)_$arch"
out="$(cygpath -m "$(mktemp -d)" 2>/dev/null || mktemp -d)"; trap 'rm -rf "$out"' EXIT
remote="/data/local/tmp/recon-bench-$name-$$"
objs=(); pids=()
while IFS= read -r file; do
  obj="$out/$(basename "$file" .cpp).o"; objs+=("$obj")
  "$ndk/bin/clang++" --target=$triple -std=c++17 -O3 -ffast-math -fno-exceptions -fno-rtti \
    -I"$src" -I"$src/third_party/tango_3d_reconstruction/include" -c "$file" -o "$obj" & pids+=($!)
done < <(find "$src" -name '*.cpp' ! -path '*/jni/*' ! -path '*/gl/*'; echo "$test_src")
for pid in "${pids[@]}"; do wait "$pid"; done
"$ndk/bin/clang++" --target=$triple -static-libstdc++ "-Wl,-rpath,$remote" "${objs[@]}" -llog -ldl -o "$out/$name"
"$adb" ${ANDROID_SERIAL:+-s "$ANDROID_SERIAL"} shell "mkdir -p $remote"
"$adb" ${ANDROID_SERIAL:+-s "$ANDROID_SERIAL"} push "$(cygpath -w "$out/$name" 2>/dev/null || echo "$out/$name")" "$remote/$name" >/dev/null
if [ -n "$libs" ]; then
  "$adb" ${ANDROID_SERIAL:+-s "$ANDROID_SERIAL"} push "$(cygpath -w "$libs/libtango_3d_reconstruction.so" 2>/dev/null || echo "$libs/libtango_3d_reconstruction.so")" "$remote/" >/dev/null
fi
status=0
# "--" separates argument sets, so one build can be run several times.
script="cd $remote && chmod 755 $name && export LD_LIBRARY_PATH=. && ./$name"
for a in "$@"; do
  if [ "$a" = "--" ]; then script+=" && echo '--' && ./$name"; else script+=" $a"; fi
done
# PROFILE=1 samples the first run and lists the hottest functions.
[ -n "${PROFILE:-}" ] && script="cd $remote && chmod 755 $name && export LD_LIBRARY_PATH=. && simpleperf record -e cpu-clock -f 500 -o p.data ./$name $* && simpleperf report -i p.data --sort symbol | head -45"
"$adb" ${ANDROID_SERIAL:+-s "$ANDROID_SERIAL"} shell "$script" || status=$?
"$adb" ${ANDROID_SERIAL:+-s "$ANDROID_SERIAL"} shell "rm -rf $remote"
exit $status
