import json
import urllib.request


def test_http_version(zephyr_app):
    """
    Verifies that the /version HTTP endpoint returns valid version info,
    running slot ("none" in native_sim), and image confirmation status.
    """
    req = urllib.request.Request("http://127.0.0.1:8080/version")
    with urllib.request.urlopen(req, timeout=5) as response:
        assert response.status == 200
        assert "application/json" in response.headers.get("Content-Type", "")
        data = json.loads(response.read().decode("utf-8"))

    assert "version" in data
    assert isinstance(data["version"], str) and len(data["version"]) > 0
    assert data["slot"] == "none"
    assert data["confirmed"] is False


def test_http_diag(zephyr_app):
    """
    Verifies that GET /diag returns valid JSON diagnostics including heap,
    network buffer pools, network state, watchdog status, thread list, and
    previous_boot field.
    """
    req = urllib.request.Request("http://127.0.0.1:8080/diag")
    with urllib.request.urlopen(req, timeout=5) as response:
        assert response.status == 200
        assert "application/json" in response.headers.get("Content-Type", "")
        data = json.loads(response.read().decode("utf-8"))

    assert isinstance(data["version"], str) and len(data["version"]) > 0
    assert isinstance(data["uptime_ms"], int) and data["uptime_ms"] >= 0
    assert "reset_cause" in data and "reset_cause_raw" in data

    assert "heap" in data
    assert data["heap"]["free"] > 0

    assert "libc_heap" in data
    assert isinstance(data["libc_heap"]["free"], int) and data["libc_heap"]["free"] >= 0
    assert isinstance(data["libc_heap"]["allocated"], int) and data["libc_heap"]["allocated"] >= 0
    assert data["libc_heap"]["max_allocated"] >= data["libc_heap"]["allocated"]

    assert "net_buffers" in data
    assert data["net_buffers"]["pkt_rx_free"] > 0
    assert data["net_buffers"]["buf_rx_free"] > 0

    assert "network" in data
    assert data["network"]["l4_up"] is True
    assert data["network"]["ipv4_up"] is True
    assert data["network"]["ipv6_up"] is True

    assert "watchdog" in data
    assert data["watchdog"]["healthy"] is True
    assert data["watchdog"]["heartbeat_mask"] == data["watchdog"]["expected_mask"]

    assert "threads" in data
    assert isinstance(data["threads"], list) and len(data["threads"]) > 0
    thread_names = [t["name"] for t in data["threads"]]
    assert "main" in thread_names
    for t in data["threads"]:
        assert "state" in t and "prio" in t
        assert t["stack_size"] > 0

    if "previous_boot" in data:
        assert isinstance(data["previous_boot"], dict)


def test_http_logs(zephyr_app):
    """
    Verifies that the /logs HTTP endpoint returns text/plain log buffer snapshot,
    starting from system boot with the Zephyr hello banner and valid timestamped lines.
    """
    req = urllib.request.Request("http://127.0.0.1:8080/logs")
    with urllib.request.urlopen(req, timeout=5) as response:
        assert response.status == 200
        assert "text/plain" in response.headers.get("Content-Type", "")
        body = response.read().decode("utf-8", errors="replace")

    lines = [line.strip() for line in body.splitlines() if line.strip()]
    assert len(lines) > 5, f"Expected multiple log lines in snapshot, got {len(lines)}"
    assert lines[0].startswith(
        "*** Booting Zephyr OS"
    ), f"First line should be Zephyr boot banner: {lines[0]}"
    assert any(
        line.startswith("[1970-01-01") for line in lines
    ), "Expected standard [YYYY-MM-DD timestamped log lines"


def test_http_logs_html(zephyr_app):
    """
    Verifies that the /logs.html endpoint serves the interactive web log viewer.
    """
    req = urllib.request.Request("http://127.0.0.1:8080/logs.html")
    with urllib.request.urlopen(req, timeout=5) as response:
        assert response.status == 200
        assert "text/html" in response.headers.get("Content-Type", "")
        body = response.read().decode("utf-8")
        assert "Sesame Logs" in body
        assert "ws/logs" in body
        assert "Line wrap" in body


def test_ws_logs_streaming(zephyr_app):
    """
    Verifies that the WebSocket server accepts connections on /ws/logs,
    completes the RFC 6455 handshake, and streams well-formed initial log backlog.
    """
    import websocket

    ws = websocket.create_connection("ws://127.0.0.1:8080/ws/logs", timeout=5)
    try:
        backlog = ws.recv()
        assert (
            isinstance(backlog, str) and len(backlog) > 0
        ), "Expected non-empty backlog text message"
        lines = [line.strip() for line in backlog.splitlines() if line.strip()]
        assert (
            len(lines) > 5
        ), f"Expected multiple log lines in backlog, got {len(lines)}"
        assert lines[0].startswith(
            "*** Booting Zephyr OS"
        ), f"First backlog line should be Zephyr boot banner: {lines[0]}"
        assert any(
            line.startswith("[1970-01-01") for line in lines
        ), "Expected standard [YYYY-MM-DD timestamped log lines"
    finally:
        ws.close()


def test_http_mcuboot_upgrade_invalid(zephyr_app):
    """
    Verifies that POST /fwupgrade/mcuboot rejects invalid/garbage binary payloads with 400 Bad Request.
    """
    garbage_data = b"This is not a valid Marvell MCUboot image"
    req = urllib.request.Request(
        "http://127.0.0.1:8080/fwupgrade/mcuboot",
        data=garbage_data,
        headers={"Content-Type": "application/octet-stream"},
        method="POST",
    )
    try:
        urllib.request.urlopen(req, timeout=5)
        assert False, "Expected 400 Bad Request for invalid MCUboot image"
    except urllib.error.HTTPError as e:
        assert e.code == 400
        body = e.read().decode("utf-8")
        assert "MCUboot upgrade failed" in body


def test_http_mcuboot_upgrade_valid(zephyr_app):
    """
    Verifies that POST /fwupgrade/mcuboot accepts a valid mcuboot.bin image.
    """
    with open("build/mcuboot/zephyr/mcuboot.bin", "rb") as f:
        mcuboot_bin = f.read()

    req = urllib.request.Request(
        "http://127.0.0.1:8080/fwupgrade/mcuboot",
        data=mcuboot_bin,
        headers={"Content-Type": "application/octet-stream"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=5) as response:
        assert response.status == 200
        data = json.loads(response.read().decode("utf-8"))
        assert data.get("status") == "success"
