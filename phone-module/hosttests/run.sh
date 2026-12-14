#!/bin/sh
# Testy ciste Javy MAROS Phone na PC (bez Android SDK): vize (odometrie, SLAM, 3D, znacky, objekty), ochrana dronu, prijem lidaru.
# org.json a android.os.SystemClock jsou jen male atrapy v stub/.
cd "$(dirname "$0")" || exit 1
out=$(mktemp -d)
S=../src/cz/maros/phonemodule
javac -nowarn -d "$out" stub/org/json/*.java stub/android/os/*.java $S/vision/*.java $S/operator/NavGuard.java $S/LidarLink.java \
  src/*.java src/cz/maros/phonemodule/LlTest.java || exit 1
fail=0
for t in ObjTest NgTest cz.maros.phonemodule.LlTest VisionTest; do
  if java -cp "$out" $t > "$out/$t.log" 2>&1; then echo "PASS  $t"; else echo "FAIL  $t"; tail -5 "$out/$t.log"; fail=1; fi
done
exit $fail
