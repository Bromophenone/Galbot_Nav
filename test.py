import sys
import time
import requests

base_url = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8000"


def call(name, method, path, params=None, json_data=None, timeout=120):
    url = f"{base_url}{path}"
    print(f"==> {name}")
    r = requests.request(
        method,
        url,
        params=params,
        json=json_data,
        timeout=timeout,
    )
    print("status:", r.status_code)
    print(r.text)
    print()

    try:
        return r.json()
    except Exception:
        return None


call("Root", "GET", "/")
call("Health check", "GET", "/health", timeout=10)

# 这里改成你要去的 category_id
start_resp = call(
    "Start navigation",
    "GET",
    "/api/navigation/start",
    params={"cid": 5},
    timeout=30,
)

task_id = None
if isinstance(start_resp, dict):
    data = start_resp.get("data")
    if isinstance(data, dict):
        task_id = data.get("task_id")
    elif isinstance(data, str):
        task_id = data

print("task_id:", task_id)
print()

if not task_id:
    print("start navigation failed: no task_id returned")
    sys.exit(1)

time.sleep(3)


# state_resp = call(
#     f"Query navigation state #{1}",
#     "GET",
#     "/api/navigation/state",
#     params={"task": task_id},
#     timeout=10,
# )
for i in range(2):
    time.sleep(3)
    state_resp = call(
        f"Query navigation state #{i + 1}",
        "GET",
        "/api/navigation/state",
        params={"task": task_id},
        timeout=10,
    )

    if not isinstance(state_resp, dict):
        time.sleep(0.5)
        continue

    data = state_resp.get("data", {})
    if not isinstance(data, dict):
        time.sleep(0.5)
        continue

    status = data.get("status")
    finished = data.get("finished")
    navigation_time = data.get("navigation_time")
    distance_prod = data.get("distance_prod")
    distance_user = data.get("distance_user")
    arrive_ts = data.get("arrive_ts")

    print(
        f"[state] status={status}, finished={finished}, "
        f"distance_prod={distance_prod}, distance_user={distance_user}, "
        f"navigation_time={navigation_time}, arrive_ts={arrive_ts}"
    )
    print()

    if finished:
        print("navigation finished")
        break

    time.sleep(0.5)

# 如果你想测试 stop，就把下面注释打开
print("Testing stop navigation...")
# call(
#     "Stop navigation",
#     "GET",
#     "/api/navigation/stop",
#     params={"task": task_id},
#     timeout=10,
# )

state_resp = call(
    f"Query navigation state #{i + 1}",
    "GET",
    "/api/navigation/state",
    params={"task": task_id},
    timeout=10,
)

if not isinstance(state_resp, dict):
    time.sleep(0.5)


data = state_resp.get("data", {})
if not isinstance(data, dict):
    time.sleep(0.5)
    
status = data.get("status")
finished = data.get("finished")
navigation_time = data.get("navigation_time")
distance_prod = data.get("distance_prod")
distance_user = data.get("distance_user")
arrive_ts = data.get("arrive_ts")

print(
    f"[state] status={status}, finished={finished}, "
    f"distance_prod={distance_prod}, distance_user={distance_user}, "
    f"navigation_time={navigation_time}, arrive_ts={arrive_ts}"
)
print()
