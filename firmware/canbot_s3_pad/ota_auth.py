# PlatformIO pre-script for the 'ota' env: passes the OTA password from src/ota_secret.h to espota.
Import("env")
import os, re
p = os.path.join(env.subst("$PROJECT_SRC_DIR"), "ota_secret.h")
m = re.search(r'CANBOT_OTA_PASS\s+"([^"]*)"', open(p).read()) if os.path.exists(p) else None
if m:
    env.Append(UPLOAD_FLAGS=["--auth=" + m.group(1)])
else:
    print("ota_auth.py: no src/ota_secret.h, uploading without a password (the robot will refuse it)")
