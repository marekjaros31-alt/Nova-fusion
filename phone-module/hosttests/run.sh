#!/bin/sh
# Testy ciste Javy MAROS Phone na PC (bez Android SDK): vize (odometrie, SLAM, 3D, znacky, objekty), ochrana dronu, prijem lidaru,
# lidarovy SLAM v simulovanem dome (ostrost mapy pri opakovanych prujezdech, pevne zdi z planu, zostreni stare mapy).
# org.json a android.os.SystemClock jsou jen male atrapy v stub/.
cd "$(dirname "$0")" || exit 1
out=$(mktemp -d)
S=../src/cz/maros/phonemodule
javac -encoding UTF-8 -nowarn -d "$out" stub/org/json/*.java stub/android/os/*.java $S/vision/*.java $S/operator/NavGuard.java $S/operator/RadioCfg.java $S/LidarLink.java $S/ClockSync.java $S/MotionSync.java $S/ScanDeskew.java $S/SlamCore.java $S/NavMap.java $S/MotionDiag.java $S/NavCore.java $S/NavSeg.java $S/NavPath.java $S/NavPlanner.java $S/Coverage.java \
  src/*.java src/cz/maros/phonemodule/LlTest.java src/cz/maros/phonemodule/SlamTest.java src/cz/maros/phonemodule/NavSimTest.java src/cz/maros/phonemodule/FuseTest.java src/cz/maros/phonemodule/SyncTest.java src/cz/maros/phonemodule/DiagTest.java src/cz/maros/phonemodule/RadioTest.java || exit 1
fail=0
for t in ObjTest NgTest GoTest FollowTest cz.maros.phonemodule.LlTest VisionTest cz.maros.phonemodule.SlamTest cz.maros.phonemodule.NavSimTest cz.maros.phonemodule.FuseTest cz.maros.phonemodule.SyncTest cz.maros.phonemodule.DiagTest cz.maros.phonemodule.RadioTest; do
  if java -cp "$out" $t > "$out/$t.log" 2>&1; then echo "PASS  $t"; else echo "FAIL  $t"; tail -5 "$out/$t.log"; fail=1; fi
done
exit $fail
