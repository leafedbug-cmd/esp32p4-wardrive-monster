#!/usr/bin/env bash
# Builds surv-test-beacon.apk without Gradle (aapt2 + javac + d8 + apksigner).
# Usage: tools/surv_test_beacon/build.sh [out_dir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HERE/out}"
SDK="${ANDROID_HOME:-$LOCALAPPDATA/Android/Sdk}"
BT="$SDK/build-tools/36.1.0"
JAR="$SDK/platforms/android-34/android.jar"
mkdir -p "$OUT/classes"

"$BT/aapt2.exe" link -o "$OUT/base.apk" -I "$JAR" --manifest "$HERE/AndroidManifest.xml"
javac -source 11 -target 11 -classpath "$JAR" -d "$OUT/classes" \
    "$HERE/src/lab/wardrive/survbeacon/Main.java" 2>&1 | grep -v "bootstrap classpath" || true
cmd //c "$BT\\d8.bat" --min-api 31 --lib "$JAR" --output "$OUT" $(find "$OUT/classes" -name '*.class')
(cd "$OUT" && cp base.apk unsigned.apk && jar uf unsigned.apk classes.dex)
"$BT/zipalign.exe" -f 4 "$OUT/unsigned.apk" "$OUT/aligned.apk"

KS="$OUT/debug.keystore"
[ -f "$KS" ] || keytool -genkeypair -keystore "$KS" -storepass android -keypass android \
    -alias test -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=surv-test" >/dev/null
cmd //c "$BT\\apksigner.bat" sign --ks "$KS" --ks-pass pass:android \
    --out "$OUT/surv-test-beacon.apk" "$OUT/aligned.apk"
echo "built $OUT/surv-test-beacon.apk"
