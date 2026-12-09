"""Tests for analyze_flight.py — the ESP32-C3 flight-log analyzer.

The binary record format must stay in lockstep with the packed LogRecord
struct in the Arduino firmware (33 bytes, little-endian). These tests pin
that contract, the unit scaling, and the analytics KPIs, using both
synthetic records and the mock_flight.log fixture shipped in the repo.
"""

import re
import struct
from pathlib import Path

import pytest

import analyze_flight as af

REPO = Path(__file__).resolve().parents[1]
MOCK_LOG = REPO / "mock_flight.log"
FIRMWARE = REPO / "CRSF_to_PWM_with_IMU_dashboard.ino"

# C integer type -> struct format character (little-endian, standard sizes)
C_TYPE_FORMAT = {
    "uint32_t": "I",
    "int16_t": "h",
    "uint16_t": "H",
    "uint8_t": "B",
}

# Field order the Python parser maps positionally from the binary record.
EXPECTED_FIRMWARE_FIELDS = [
    "timestamp", "roll", "pitch",
    "ax", "ay", "az", "gx", "gy", "gz",
    "aileron", "elevator", "throttle", "rudder", "flaps", "aux",
    "flags",
]


def pack_record(ts=1000, roll=0, pitch=0, ax=0, ay=0, az=0,
                gx=0, gy=0, gz=0, aileron=1500, elevator=1500,
                throttle=1000, rudder=1500, flaps=988, aux=988, flags=0):
    return struct.pack(af.STRUCT_FORMAT, ts, roll, pitch, ax, ay, az,
                       gx, gy, gz, aileron, elevator, throttle, rudder,
                       flaps, aux, flags)


def test_record_format_matches_firmware_struct():
    assert af.RECORD_SIZE == 33
    assert af.RECORD_SIZE == struct.calcsize("<IhhhhhhhhHHHHHHB")

    # Parse the packed LogRecord struct out of the firmware sketch itself,
    # so a field added, reordered, or retyped there fails here instead of
    # silently desyncing the Python parser from the binary log.
    text = FIRMWARE.read_text()
    m = re.search(
        r"struct __attribute__\(\(__packed__\)\) LogRecord \{(.*?)\};",
        text, re.S,
    )
    assert m, "LogRecord struct not found in firmware sketch"
    fmt = "<"
    fields = []
    for line in m.group(1).splitlines():
        line = line.split("//")[0].strip().rstrip(";").strip()
        if not line:
            continue
        decl = re.match(r"(\w+)\s+([\w\s,]+)$", line)
        assert decl, f"unparsable struct line in firmware: {line!r}"
        c_type, names = decl.groups()
        assert c_type in C_TYPE_FORMAT, f"unknown C type in LogRecord: {c_type}"
        for name in names.split(","):
            name = name.strip()
            assert name, f"empty field name in struct line: {line!r}"
            fields.append(name)
            fmt += C_TYPE_FORMAT[c_type]
    assert fields == EXPECTED_FIRMWARE_FIELDS
    assert fmt == af.STRUCT_FORMAT
    assert struct.calcsize(fmt) == af.RECORD_SIZE == 33


def test_parse_synthetic_record_scaling(tmp_path):
    # roll raw is decidegrees, accel raw is LSB at 16384 per g,
    # gyro raw is LSB at 131 per deg/s, flags bit0 is failsafe.
    blob = pack_record(ts=4200, roll=123, pitch=-45, ax=16384, gx=131,
                       throttle=2012, flags=0x01)
    f = tmp_path / "one.bin"
    f.write_bytes(blob)
    (rec,) = af.parse_log(str(f))
    assert rec["timestamp_ms"] == 4200
    assert rec["roll"] == pytest.approx(12.3)
    assert rec["pitch"] == pytest.approx(-4.5)
    assert rec["g_force"] == pytest.approx(1.0)
    assert rec["roll_rate"] == pytest.approx(1.0)
    assert rec["throttle"] == 2012
    assert rec["failsafe"] is True


def test_parse_truncated_and_empty_files(tmp_path, capsys):
    f = tmp_path / "trunc.bin"
    f.write_bytes(pack_record() + b"\x00" * 5)  # 1 full record + junk tail
    assert len(af.parse_log(str(f))) == 1
    assert "trailing" in capsys.readouterr().out
    empty = tmp_path / "empty.bin"
    empty.write_bytes(b"")
    assert af.parse_log(str(empty)) == []
    assert af.parse_log(str(tmp_path / "missing.bin")) == []


def test_parse_mock_flight_log():
    if not MOCK_LOG.exists():
        pytest.skip("mock_flight.log not present")
    records = af.parse_log(str(MOCK_LOG))
    assert len(records) == MOCK_LOG.stat().st_size // af.RECORD_SIZE == 2400
    timestamps = [r["timestamp_ms"] for r in records]
    assert timestamps == sorted(timestamps)
    assert all(r["g_force"] >= 0 for r in records)


def test_analytics_on_mock_log():
    if not MOCK_LOG.exists():
        pytest.skip("mock_flight.log not present")
    records = af.parse_log(str(MOCK_LOG))
    kpi = af.calculate_analytics(records)
    assert kpi["records_count"] == 2400
    assert kpi["duration_sec"] > 0
    assert 0.0 <= kpi["avg_throttle"] <= 100.0
    assert kpi["max_throttle"] >= kpi["avg_throttle"]
    assert kpi["max_g"] >= kpi["avg_g"] > 0
    assert kpi["failsafe_events"] >= 0


def test_analytics_empty_input():
    assert af.calculate_analytics([]) == {}


def test_throttle_to_pct():
    assert af.throttle_to_pct(988) == pytest.approx(0.0)
    assert af.throttle_to_pct(2012) == pytest.approx(100.0)
    assert af.throttle_to_pct(1500) == pytest.approx(50.0)
    # Out-of-range pulses clamp instead of producing <0% or >100%.
    assert af.throttle_to_pct(900) == pytest.approx(0.0)
    assert af.throttle_to_pct(2100) == pytest.approx(100.0)


def test_downsample_behaviour():
    data = list(range(2400))
    assert af.downsample_data(data, max_points=2400) == data
    out = af.downsample_data(data, max_points=1200)
    assert len(out) == 1200 and out[0] == 0 and out[1] == 2


def test_downsample_never_exceeds_cap():
    # A list only slightly over the cap must still shrink: with a
    # floor-division step of 1 it used to pass through unchanged.
    out = af.downsample_data(list(range(1201)), max_points=1200)
    assert len(out) <= 1200 and out[0] == 0
    out = af.downsample_data(list(range(2401)), max_points=1200)
    assert len(out) <= 1200 and out[0] == 0


def test_maneuver_time_uses_measured_sample_interval():
    # Maneuver-time estimates must derive the log interval from the
    # timestamps, not assume the firmware's 20 Hz logging rate.
    recs = [
        {"timestamp_ms": i * 100, "roll": 60.0, "pitch": 0.0, "g_force": 1.0,
         "throttle": 1500, "failsafe": False}
        for i in range(10)
    ]
    kpi = af.calculate_analytics(recs)
    assert kpi["sample_interval_ms"] == pytest.approx(100.0)
    assert kpi["logging_rate_hz"] == pytest.approx(10.0)
    assert kpi["bank_seconds"] == pytest.approx(10 * 0.1)
    assert kpi["dive_climb_seconds"] == pytest.approx(0.0)


def test_maneuver_time_falls_back_for_single_record():
    recs = [{"timestamp_ms": 0, "roll": 60.0, "pitch": 0.0, "g_force": 1.0,
             "throttle": 1500, "failsafe": False}]
    kpi = af.calculate_analytics(recs)
    assert kpi["sample_interval_ms"] == pytest.approx(50.0)
    assert kpi["bank_seconds"] == pytest.approx(0.05)


def _vibration_recs(delta_g, count=10):
    # Alternate the G-force by delta_g each sample so the mean |delta G|
    # between consecutive samples is exactly delta_g.
    return [
        {"timestamp_ms": i * 50, "roll": 0.0, "pitch": 0.0,
         "g_force": 1.0 + (delta_g if i % 2 else 0.0),
         "throttle": 1500, "failsafe": False}
        for i in range(count)
    ]


def test_vibration_fair_band():
    # Mean |delta G| of 0.18 sits in the 0.12-0.25 band.
    kpi = af.calculate_analytics(_vibration_recs(0.18))
    assert kpi["vibration_level"] == pytest.approx(0.18)
    assert kpi["vibration_score"] == "Fair (Vibration present)"
    assert kpi["vibration_color"] == "amber"


def test_vibration_warning_band():
    # Mean |delta G| of 0.30 is above the 0.25 severe threshold.
    kpi = af.calculate_analytics(_vibration_recs(0.30))
    assert kpi["vibration_level"] == pytest.approx(0.30)
    assert kpi["vibration_score"] == "Warning (Severe - check balance)"
    assert kpi["vibration_color"] == "rose"


def test_failsafe_duration_when_flight_ends_in_failsafe():
    # A failsafe that is still active at the last record must count up to
    # that record's timestamp instead of being dropped.
    recs = [
        {"timestamp_ms": i * 50, "roll": 0.0, "pitch": 0.0, "g_force": 1.0,
         "throttle": 1500, "failsafe": i >= 2}
        for i in range(4)
    ]
    kpi = af.calculate_analytics(recs)
    assert kpi["failsafe_events"] == 1
    assert kpi["failsafe_total_duration_sec"] == pytest.approx(0.05)


def test_main_exits_when_json_write_fails(tmp_path, monkeypatch):
    # A JSON export failure used to print an error and carry on building
    # the dashboard with exit code 0. Point -o at a directory to force
    # the write to fail: the run must exit non-zero and stop there.
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["analyze_flight.py", "-i", str(MOCK_LOG),
                                     "-o", str(tmp_path), "-d", "out.html",
                                     "--no-open"])
    with pytest.raises(SystemExit) as exc:
        af.main()
    assert exc.value.code == 1
    assert not (tmp_path / "out.html").exists()


def test_main_exits_when_download_fails(tmp_path, monkeypatch):
    # With no -i flag a failed WiFi download must exit non-zero instead
    # of continuing with a missing log file.
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["analyze_flight.py", "--no-open"])
    monkeypatch.setattr(af, "download_log", lambda url, path: False)
    with pytest.raises(SystemExit) as exc:
        af.main()
    assert exc.value.code == 1


def test_main_exits_when_log_has_no_records(tmp_path, monkeypatch):
    # An empty log file parses to zero records: the run must exit
    # non-zero before writing any JSON or HTML output.
    empty = tmp_path / "empty.bin"
    empty.write_bytes(b"")
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["analyze_flight.py", "-i", str(empty),
                                     "-o", "out.json", "-d", "out.html",
                                     "--no-open"])
    with pytest.raises(SystemExit) as exc:
        af.main()
    assert exc.value.code == 1
    assert not (tmp_path / "out.json").exists()
    assert not (tmp_path / "out.html").exists()


def test_main_opens_dashboard_by_default(tmp_path, monkeypatch):
    # Without --no-open the generated dashboard must be opened in the
    # browser; pin the file:// URL so a wrong path fails here.
    import webbrowser as _wb

    opened = []
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["analyze_flight.py", "-i", str(MOCK_LOG),
                                     "-o", "out.json", "-d", "out.html"])
    monkeypatch.setattr(_wb, "open", lambda url: opened.append(url))
    af.main()
    assert (tmp_path / "out.html").exists()
    assert opened == [f"file://{tmp_path / 'out.html'}"]


def test_download_log_round_trip(tmp_path):
    # download_log is the only untested path in the analyzer: serve the
    # mock log from a local stdlib HTTP server and check the bytes land
    # intact, plus that an unreachable ESP32 fails cleanly (False, no raise).
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    payload = MOCK_LOG.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/log":
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        out = tmp_path / "dl.log"
        assert af.download_log(f"http://127.0.0.1:{server.server_port}",
                               str(out)) is True
        assert out.read_bytes() == payload
    finally:
        server.shutdown()
        server.server_close()

    assert af.download_log("http://127.0.0.1:1", str(tmp_path / "x.log")) is False


def test_browser_analyzer_decodes_failsafe_by_bit():
    # The LogRecord flags byte defines bit 0 as failsafe, and the Python
    # parser masks it with & 0x01. The in-browser analyzer used to compare
    # the whole byte (=== 1), so a future flags bit would silently hide a
    # failsafe there. Pin the bit-mask decode in the firmware sketch.
    text = FIRMWARE.read_text()
    m = re.search(r"const failsafe = \(view\.getUint8\(o \+ 32\)[^;]*;", text)
    assert m, "failsafe decode not found in browser analyzer"
    assert "& 1" in m.group(0)


def test_log_clear_resets_status_counters():
    # /log_clear used to delete the log file without resetting the
    # counters /log_status reports, so the dashboard kept showing the
    # deleted log's record count and duration next to a 0 KB size.
    text = FIRMWARE.read_text()
    m = re.search(r"static void handleLogClear\(\) \{(.*?)\n\}", text, re.S)
    assert m, "handleLogClear not found in firmware sketch"
    body = m.group(0)
    assert "logRecordsCount = 0" in body
    assert "lastLogDurationMs = 0" in body


def test_browser_analyzer_plots_throttle_in_microseconds():
    # The servo chart shares one 0-2100 us axis for throttle/aileron/
    # elevator, so throttle must be plotted in raw microseconds: as a
    # 0-100% value it hugged the bottom of the chart and read as ~0.
    text = FIRMWARE.read_text()
    assert 'key: "thr", name: "Throttle (us)"' in text
    assert "thrPct" not in text


def test_browser_analyzer_charts_all_six_servo_channels():
    # The in-browser servo chart used to plot only throttle/aileron/
    # elevator even though rudder, flaps and aux are decoded from the log
    # and shown live in the channel table. All six channels must reach
    # the chart, matching the Python dashboard.
    text = FIRMWARE.read_text()
    m = re.search(r'drawChart\("servosSvg", plotData, \[(.*?)\], 0, 2100',
                  text, re.S)
    assert m, "in-browser servo chart not found in firmware sketch"
    series = m.group(1)
    for key in ("thr", "ail", "ele", "rud", "flp", "aux"):
        assert f'key: "{key}"' in series


def test_chart_tooltip_box_sizes_to_series_count():
    # The hover tooltip box was a fixed 70px: with six servo series the
    # tooltip holds up to 8 lines (time + 6 values + FAILSAFE) and the
    # last rows were clipped. Its height must now derive from the line
    # count instead of a constant.
    text = FIRMWARE.read_text()
    assert 'hoverBox.setAttribute("height"' in text
    assert "seriesList.length" in text


def test_chart_tooltip_text_follows_tooltip_box():
    # Regression: every tooltip line is a <tspan> whose x is an absolute
    # SVG coordinate, not an offset from its <text> element — so a fixed
    # x="6" pinned the text to the chart's left edge while the tooltip
    # box followed the cursor. Each line must use the box's computed x.
    text = FIRMWARE.read_text()
    m = re.search(r'overlay\.addEventListener\("mousemove".*?'
                  r'hover\.setAttribute\("opacity", "1"\);', text, re.S)
    assert m, "chart hover handler not found in firmware sketch"
    body = m.group(0)
    assert 'x="6"' not in body
    assert body.count('tspan x="${textX}"') == 3
    # The box position must be computed before the tooltip text is built.
    assert body.index("let boxX") < body.index("let txt")


def test_main_end_to_end_with_mock_log(tmp_path, monkeypatch):
    # Exercise the whole CLI path: -i mock log -> JSON + HTML dashboard.
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["analyze_flight.py", "-i", str(MOCK_LOG),
                                     "-o", "out.json", "-d", "out.html",
                                     "--no-open"])
    af.main()
    import json as _json
    records = _json.loads((tmp_path / "out.json").read_text())
    assert len(records) == 2400
    assert records[0]["timestamp_ms"] == 0
    assert records[-1]["timestamp_ms"] == 119950
    html = (tmp_path / "out.html").read_text(encoding="utf-8")
    assert "FLIGHT BLACKBOX ANALYZER" in html
    assert "2400 recorded data points" in html


def test_dashboard_rejects_empty_records(tmp_path):
    # An empty record list used to fail inside the dashboard builder with
    # a bare IndexError on records[0]; it must fail loudly up front.
    with pytest.raises(ValueError, match="zero flight records"):
        af.generate_html_dashboard([], {}, str(tmp_path / "dash.html"))


def test_dashboard_failsafe_uses_dedicated_axis(tmp_path):
    # Regression: failsafe markers must stay off the G-force y-axis. They
    # used to be plotted as 100 on the shared axis, which stretched the
    # scale and crushed the G trace whenever a failsafe occurred.
    import json as _json
    import re as _re

    recs = [
        {"timestamp_ms": i * 50, "roll": 0.0, "pitch": 0.0, "g_force": 1.0,
         "throttle": 1500, "aileron": 1500, "elevator": 1500,
         "rudder": 1500, "flaps": 988, "aux": 988, "failsafe": (i == 3)}
        for i in range(6)
    ]
    kpi = af.calculate_analytics(recs)
    out = tmp_path / "dash.html"
    af.generate_html_dashboard(recs, kpi, str(out))
    html = out.read_text(encoding="utf-8")
    assert "yFailsafe" in html
    m = _re.search(r"const flightData = (\{.*?\});", html, _re.S)
    data = _json.loads(m.group(1))
    assert sorted(set(data["failsafe"])) <= [0, 1]
    assert data["failsafe"][3] == 1
    assert max(data["g_force"]) == pytest.approx(1.0)


def test_dashboard_uses_only_valid_tailwind_slate_steps(tmp_path):
    # Regression: the KPI cards and charts section used border-slate-850,
    # which is not a step in Tailwind's default slate palette (50-950),
    # so the Play CDN generated no border-color rule for those cards.
    recs = [
        {"timestamp_ms": i * 50, "roll": 0.0, "pitch": 0.0, "g_force": 1.0,
         "throttle": 1500, "aileron": 1500, "elevator": 1500,
         "rudder": 1500, "flaps": 988, "aux": 988, "failsafe": False}
        for i in range(6)
    ]
    kpi = af.calculate_analytics(recs)
    out = tmp_path / "dash.html"
    af.generate_html_dashboard(recs, kpi, str(out))
    html = out.read_text(encoding="utf-8")
    assert "slate-850" not in html
    assert "border-slate-800" in html


def test_dashboard_charts_all_six_servo_channels(tmp_path):
    # The servo chart used to plot only throttle/aileron/elevator/rudder
    # even though flaps and aux are logged, parsed, and exported to JSON.
    # All six channels must reach the dashboard data and the chart.
    import json as _json
    import re as _re

    recs = [
        {"timestamp_ms": i * 50, "roll": 0.0, "pitch": 0.0, "g_force": 1.0,
         "throttle": 1500, "aileron": 1500, "elevator": 1500,
         "rudder": 1500, "flaps": 1200, "aux": 1800, "failsafe": False}
        for i in range(6)
    ]
    kpi = af.calculate_analytics(recs)
    out = tmp_path / "dash.html"
    af.generate_html_dashboard(recs, kpi, str(out))
    html = out.read_text(encoding="utf-8")
    m = _re.search(r"const flightData = (\{.*?\});", html, _re.S)
    data = _json.loads(m.group(1))
    assert data["flaps"] == [1200] * 6
    assert data["aux"] == [1800] * 6
    assert 'label: \'Flaps command (us)\'' in html
    assert 'label: \'Aux command (us)\'' in html
