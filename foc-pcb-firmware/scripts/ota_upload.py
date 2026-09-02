import sys
import os
import time
import urllib.request
import json
import subprocess

DEFAULT_IP = "192.168.86.196"
DEFAULT_BIN = r"c:\Users\ianfm\Source\foc-driver-pcb\foc-pcb-firmware\.pio\build\esp32-s3-devkitc-1-n32r8v\firmware.bin"

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    ip = args[0] if len(args) > 0 else DEFAULT_IP
    bin_path = args[1] if len(args) > 1 else DEFAULT_BIN

    # Check if build requested or if bin doesn't exist
    if "--build" in sys.argv or not os.path.exists(bin_path):
        print("[1/4] Compiling firmware via PlatformIO...")
        res = subprocess.run([r"C:\Users\ianfm\.platformio\penv\Scripts\pio.exe", "run", "-d", r"c:\Users\ianfm\Source\foc-driver-pcb\foc-pcb-firmware"])
        if res.returncode != 0:
            print("[ERR] Build failed!")
            sys.exit(1)

    if not os.path.exists(bin_path):
        print(f"[ERR] Binary not found at: {bin_path}")
        sys.exit(1)

    file_size = os.path.getsize(bin_path)
    print(f"[2/4] Uploading firmware wirelessly via OTA to http://{ip}/api/ota ({file_size} bytes)...")

    with open(bin_path, "rb") as f:
        data = f.read()

    req = urllib.request.Request(f"http://{ip}/api/ota", data=data, headers={
        "Content-Type": "application/octet-stream",
        "Content-Length": str(file_size)
    })

    try:
        start_time = time.time()
        with urllib.request.urlopen(req, timeout=30.0) as resp:
            resp_body = resp.read().decode("utf-8")
            elapsed = time.time() - start_time
            print(f"[3/4] OTA Flash Succeeded in {elapsed:.2f}s! ({file_size/elapsed/1024:.1f} KB/s)")
            print(f"      Response: {resp_body}")
    except Exception as e:
        print(f"[ERR] OTA Upload failed: {e}")
        sys.exit(1)

    print("[4/4] Waiting 4 seconds for ESP32-S3 reboot and Wi-Fi reconnection...")
    time.sleep(4.0)

    for attempt in range(10):
        try:
            with urllib.request.urlopen(f"http://{ip}/api/status", timeout=2.0) as resp:
                d = json.loads(resp.read().decode("utf-8"))
                print(f"[OK] ESP32-S3 Online & Ready! Telemetry Status:")
                print(f"     Motor State:    {'ACTIVE' if d.get('enabled') else 'HARDWARE SLEEP (0A)'}")
                print(f"     Mechanical Ang: {d.get('angle_deg', 0.0):.1f} deg (Raw: {d.get('raw_angle', 0)})")
                print(f"     Current Limit:  {d.get('limit', 0.0):.2f} A (Trip: {d.get('trip', 0.0):.2f} A)")
                print(f"     Hardware State: {'OK' if d.get('hw_ok') else 'FAULT'}")
                return
        except Exception:
            time.sleep(1.0)

    print("[WARN] Board did not respond immediately, but may still be booting.")

if __name__ == "__main__":
    main()
