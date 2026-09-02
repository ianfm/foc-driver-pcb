import sys
import time
import urllib.request
import json
import socket

DEFAULT_IP = "192.168.86.196"

def run_http_cmd(ip, cmd):
    payload = json.dumps({"cmd": cmd}).encode("utf-8")
    req = urllib.request.Request(f"http://{ip}/api/cmd", data=payload, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=25.0) as resp:
            d = json.loads(resp.read().decode("utf-8"))
            print(d.get("output", ""))
    except Exception as e:
        print(f"[ERR] Command failed: {e}")

def get_logs(ip):
    try:
        with urllib.request.urlopen(f"http://{ip}/api/logs", timeout=25.0) as resp:
            print(resp.read().decode("utf-8"))
    except Exception as e:
        print(f"[ERR] Failed to fetch logs: {e}")

def interactive_tcp(ip, port=2323):
    print(f"Connecting to TCP Debug Console at {ip}:{port}...")
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(5.0)
        s.connect((ip, port))
        s.settimeout(None)
        print("Connected! Type commands (e.g. status, enable, vq 1.0, logs, quit):")
        
        import threading
        def rx_thread():
            while True:
                try:
                    data = s.recv(1024)
                    if not data:
                        break
                    sys.stdout.write(data.decode("utf-8", errors="ignore"))
                    sys.stdout.flush()
                except Exception:
                    break

        t = threading.Thread(target=rx_thread, daemon=True)
        t.start()

        while True:
            line = sys.stdin.readline()
            if not line or line.strip() == "quit":
                break
            s.sendall(line.encode("utf-8"))
        s.close()
    except Exception as e:
        print(f"[ERR] TCP connection failed: {e}")

def main():
    if len(sys.argv) < 2:
        print("Usage:")
        print("  python remote_cli.py [cmd]              (e.g. status, enable, disable, vq 1.0, zero, down)")
        print("  python remote_cli.py logs               (fetch 16KB system log buffer)")
        print("  python remote_cli.py tcp                (start interactive TCP session on port 2323)")
        print("  python remote_cli.py --ip <IP> [cmd]")
        sys.exit(0)

    ip = DEFAULT_IP
    args = sys.argv[1:]
    if args[0] == "--ip":
        ip = args[1]
        args = args[2:]

    cmd = " ".join(args)
    if cmd == "logs":
        get_logs(ip)
    elif cmd == "tcp":
        interactive_tcp(ip)
    else:
        run_http_cmd(ip, cmd)

if __name__ == "__main__":
    main()
