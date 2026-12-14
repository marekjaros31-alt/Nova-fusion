#!/usr/bin/env bash
# Build MAROS Phone Module APK without Gradle (Android 2.3 / API 10 compatible).
# Needs: Android SDK (build-tools + one platform), JDK 17+, curl, zip.
# On GitHub Actions ubuntu runners the SDK is preinstalled (ANDROID_HOME).
set -euo pipefail
cd "$(dirname "$0")"

VER=$(tr -d '[:space:]' < VERSION)
IFS=. read -r MA MI PA <<< "$VER"
CODE=$((MA * 10000 + MI * 100 + PA))

SDK="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-}}"
[ -d "$SDK" ] || { echo "ANDROID_HOME not set"; exit 1; }
BT="$SDK/build-tools/$(ls "$SDK/build-tools" | sort -V | tail -1)"
PLAT="$SDK/platforms/$(ls "$SDK/platforms" | grep -E '^android-[0-9]+$' | sort -t- -k2 -n | tail -1)/android.jar"

# API 10 stubs: Java is compiled against Android 2.3.3 so no newer API can slip in
API10=tools/android-10.jar
if [ ! -s "$API10" ]; then
  mkdir -p tools
  curl -fsSL -o "$API10" https://raw.githubusercontent.com/Sable/android-platforms/master/android-10/android.jar
fi

echo "== MAROS Phone Module $VER (code $CODE)"
echo "   build-tools: $BT"
echo "   platform:    $PLAT"

rm -rf build && mkdir -p build/res build/gen build/classes build/dex dist

"$BT/aapt2" compile --dir res -o build/res/res.zip
"$BT/aapt2" link -o build/base.apk -I "$PLAT" \
  --manifest AndroidManifest.xml -A assets \
  --java build/gen \
  --min-sdk-version 10 --target-sdk-version 34 \
  --version-code "$CODE" --version-name "$VER" \
  build/res/res.zip

# 1) compat/ = Android 3.0+ code, compiled against the modern SDK
mkdir -p build/compat
javac -encoding UTF-8 -source 8 -target 8 -Xlint:-options \
  -bootclasspath "$PLAT" -d build/compat \
  $(find src -path '*/compat/*' -name '*.java')
# 2) everything else against Android 2.3.3 - only compat/ may use newer APIs
javac -encoding UTF-8 -source 8 -target 8 -Xlint:-options \
  -bootclasspath "$API10" -cp build/compat -d build/classes \
  $(find src build/gen -name '*.java' -not -path '*/compat/*')
cp -r build/compat/. build/classes/

"$BT/d8" --release --min-api 10 --lib "$PLAT" --output build/dex \
  $(find build/classes -name '*.class')

cp build/base.apk build/unsigned.apk
(cd build/dex && zip -q -X ../unsigned.apk classes.dex)
"$BT/zipalign" -f -p 4 build/unsigned.apk build/aligned.apk

OUT="dist/MAROS_Phone_Module_$VER.apk"
"$BT/apksigner" sign \
  --ks keystore/maros-phone.jks --ks-type PKCS12 --ks-key-alias maros \
  --ks-pass pass:marosphone --key-pass pass:marosphone \
  --min-sdk-version 10 --v1-signing-enabled true --v2-signing-enabled true \
  --out "$OUT" build/aligned.apk
"$BT/apksigner" verify --min-sdk-version 10 --verbose "$OUT" | head -5
echo "== Kontrola pro Android 2.3:"
"$BT/aapt2" dump badging "$OUT" | grep -E "^(package|sdkVersion|targetSdkVersion|launchable-activity|uses-permission)" || true
echo -n "   dex: "; unzip -p "$OUT" classes.dex | head -c 7 | od -An -c
echo "== OK: $OUT ($(stat -c %s "$OUT") bytes)"
