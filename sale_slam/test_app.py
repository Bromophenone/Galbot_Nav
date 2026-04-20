import sys
import requests

base_url = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8000"

def call(name, method, path, json_data=None, timeout=120):
    url = f"{base_url}{path}"
    print(f"==> {name}")
    r = requests.request(method, url, json=json_data, timeout=timeout)
    print("status:", r.status_code)
    print(r.text)
    print()

call("Health check", "GET", "/health", timeout=10)
call("Init robot", "POST", "/robot/init", {})
call("Relocalize", "POST", "/robot/relocalize", {})
call("Move to tv", "POST", "/robot/move/tv")

# curl -X POST http://127.0.0.1:8000/robot/move/tv