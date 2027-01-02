#!/bin/bash
P=cz.maros.phonemodule; mkdir -p out; adb root; sleep 3; adb wait-for-device
adb install -g phone-module/dist/*.apk || exit 1; adb shell settings put global window_animation_scale 0; adb shell settings put global transition_animation_scale 0
adb shell settings put secure immersive_mode_confirmations confirmed; adb shell cmd appops set $P MANAGE_EXTERNAL_STORAGE allow
i=0; while IFS="|" read -r a tap wt sfx swipe <&3; do [ -z "$a" ] && continue; i=$((i+1)); adb shell am force-stop $P; adb logcat -c; if [ "${sfx#conn}" != "$sfx" ]; then adb shell "mkdir -p /data/data/$P/shared_prefs; echo '<map><string name=\"op.lastUrl\">http://127.0.0.1:8080</string><string name=\"mode\">module</string></map>' > /data/data/$P/shared_prefs/maros.xml; chmod 666 /data/data/$P/shared_prefs/maros.xml"; adb shell am start -W -n $P/.MainActivity >/dev/null; sleep 6; fi; [ "$sfx" = connL ] && { adb emu rotate; adb emu rotate; adb emu rotate; }
adb shell am start -W -n "$P/$a" >/dev/null 2>&1; sleep 5
[ "$sfx" = live ] || [ "${sfx#live}" != "$sfx" ] && { python3 fake.py; sleep 2; }
if [ -n "$tap" ]; then adb shell input tap $tap; sleep $wt; [ -n "$swipe" ] && { adb shell input swipe $swipe 300; sleep 2; }; fi
n=$(printf %02d $i)-${a##*.}$sfx; adb exec-out screencap -p > out/$n.png; adb logcat -d -s AndroidRuntime:E | head -30 > out/$n.log; [ -s out/$n.log ] && grep -q FATAL out/$n.log || rm -f out/$n.log
done 3< screens.txt
python3 -c "import PIL" 2>/dev/null || pip install -q pillow; python3 - <<P
import glob,os
from PIL import Image
for f in glob.glob("out/*.png"):
    try: im=Image.open(f).convert("RGB"); im.resize((im.width//2,im.height//2)).save(f[:-3]+"jpg",quality=80); os.remove(f)
    except Exception as e: print(f,e)
P
ls out
