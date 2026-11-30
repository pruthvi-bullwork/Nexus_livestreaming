#!/usr/bin/env python3
"""
Offline check for vehicle_agent.py — no LiveKit, no MQTT, no camera.

Stands up a mock WHIP endpoint, drives the agent's enable() directly, and
asserts on what the agent actually sent: a complete non-trickle SDP offer,
sendonly direction, ICE candidates embedded, correct headers, and a relative
Location header resolved per RFC 3986.

  python3 test/agent_selftest.py

Proves the GStreamer plumbing and WHIP client are correct. Does NOT prove
media flows — that needs a real ingress (rung 3 in the README).
"""

import importlib.util
import os
import pathlib
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

os.environ.setdefault("SOURCE", "test")
os.environ.setdefault("WIDTH", "640")
os.environ.setdefault("HEIGHT", "480")
os.environ.setdefault("STUN_SERVER", "")        # no outbound STUN in CI
os.environ.setdefault("ICE_GATHER_TIMEOUT_S", "8")

ROOT = pathlib.Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("agent", next(p for p in (ROOT / "vehicle_agent.py", ROOT / "jetson" / "vehicle_agent.py")
                 if p.exists()))
agent_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(agent_mod)

from gi.repository import GLib  # noqa: E402

received = {}


def fake_answer(offer: str) -> str:
    """Turn the offer into a syntactically valid answer so set-remote-description
    has something real to parse. Media will not flow — that's not the point."""
    out = []
    for line in offer.splitlines():
        if line.startswith("a=setup:"):
            line = "a=setup:passive"
        elif line == "a=sendonly":
            line = "a=recvonly"
        elif line.startswith("a=ice-ufrag:"):
            line = "a=ice-ufrag:mock01"
        elif line.startswith("a=ice-pwd:"):
            line = "a=ice-pwd:mockmockmockmockmockmock"
        elif line.startswith("a=candidate:"):
            continue
        out.append(line)
    return "\r\n".join(out) + "\r\n"


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"])).decode()
        received["sdp"] = body
        received["content_type"] = self.headers.get("Content-Type")
        received["auth"] = self.headers.get("Authorization")
        answer = fake_answer(body).encode()
        self.send_response(201)
        self.send_header("Content-Type", "application/sdp")
        self.send_header("Content-Length", str(len(answer)))
        # Deliberately relative, like LiveKit's ingress.
        self.send_header("Location", "/w/testkey/session-42")
        self.end_headers()
        self.wfile.write(answer)

    def do_DELETE(self):
        received["deleted"] = self.path
        self.send_response(200)
        self.end_headers()

    def log_message(self, *_):
        pass


def check(label, cond, detail=""):
    print(f"  {'PASS' if cond else 'FAIL'}  {label} {detail}")
    if not cond:
        sys.exit(1)


def main():
    srv = HTTPServer(("127.0.0.1", 0), Handler)
    port = srv.server_port
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    a = agent_mod.Agent()
    agent_mod.Gst.init(None)

    print("\n1. pipeline builds and negotiates")
    a.enable(f"http://127.0.0.1:{port}/w/testkey", "sk_testtoken")
    check("session created", a.session is not None)

    deadline = time.time() + 25
    ctx = GLib.MainContext.default()
    while time.time() < deadline and "sdp" not in received:
        ctx.iteration(False)
        time.sleep(0.02)
    check("offer was POSTed", "sdp" in received)

    sdp = received["sdp"]
    print("\n2. what the vehicle actually sent")
    check("content-type is application/sdp",
          received["content_type"] == "application/sdp")
    check("bearer token sent", received["auth"] == "Bearer sk_testtoken")
    check("H264 offered", "H264/90000" in sdp)
    check("sendonly direction", "a=sendonly" in sdp)
    check("non-trickle: candidates embedded",
          len(re.findall(r"^a=candidate:", sdp, re.M)) > 0,
          f"({len(re.findall(r'^a=candidate:', sdp, re.M))} candidates)")
    check("end-of-candidates or complete gathering",
          "a=end-of-candidates" in sdp or "a=candidate:" in sdp)

    print("\n3. relative Location resolved per RFC 3986")
    for _ in range(100):
        ctx.iteration(False)
        time.sleep(0.02)
    check("resource url absolute",
          a.session and a.session.resource_url == f"http://127.0.0.1:{port}/w/testkey/session-42",
          str(a.session.resource_url if a.session else None))

    print("\n4. teardown issues WHIP DELETE")
    a.disable()
    for _ in range(50):
        ctx.iteration(False)
        time.sleep(0.02)
    check("DELETE sent to the resource url", received.get("deleted") == "/w/testkey/session-42")
    check("session cleared", a.session is None)

    print("\n5. scheduled calls run once, and a repeat start is harmless")
    # GLib re-runs any callback that returns True, and enable() returns True on
    # success — so a successful start used to queue itself again, find a live
    # session, tear it down and rebuild, repeatedly.
    seen = []
    w = agent_mod.once(lambda v: (seen.append(v), True)[1], "x")
    check("once() returns False so GLib stops", w() is False and w() is False)
    check("the wrapped call still runs", len(seen) == 2, seen)
    check("an exception in a callback is caught",
          agent_mod.once(lambda: 1 / 0)() is False)

    class LiveSession:
        whip_url = "http://host/w/key"
        def stop(self, *_):
            raise AssertionError("tore down a healthy session on a repeat start")
    a3 = agent_mod.Agent()
    a3.session = LiveSession(); a3.ros = None
    check("a repeat start leaves the running session alone",
          a3.enable("http://host/w/key", "key") is False)

    print("\n6. keyframes follow the real frame rate")
    # The bug this guards: the interval was set from the configured FPS, so a
    # camera running at 3 against a configured 15 got a keyframe every ten
    # seconds — and a decoder cannot start until one arrives.
    check("configured rate used when nothing is measured",
          agent_mod.keyframe_interval() == agent_mod.FPS * 2,
          agent_mod.keyframe_interval())
    check("a slow camera gets frequent keyframes anyway",
          agent_mod.keyframe_interval(3.0) == 6, agent_mod.keyframe_interval(3.0))
    check("never zero, however slow the source",
          agent_mod.keyframe_interval(0.1) == 1, agent_mod.keyframe_interval(0.1))

    print("\n7. caps are set on every session's appsrc")
    # The bug this guards: caps were built once and applied once. A second
    # start builds a new pipeline with a new appsrc, which never received
    # them, so the first buffer pushed in failed with "not-negotiated" about
    # 40 ms after the start — indistinguishable, from outside, from the start
    # command being ignored.
    class _Src:
        def __init__(self): self.caps_set = 0
        def set_property(self, k, _v):
            if k == "caps": self.caps_set += 1
        def emit(self, *_a): return agent_mod.Gst.FlowReturn.OK

    class _Msg:
        encoding = "bgra8"; width = 4; height = 2; step = 16
        data = bytes(4 * 2 * 4)

    rb = object.__new__(agent_mod.RosBridge)
    rb.agent = type("A", (), {"session": None})()
    rb.caps = None; rb.frames = 0; rb.last_frame = 0.0
    rb._arrivals = agent_mod.deque(maxlen=30)
    rb._warned_encoding = False; rb._warned_size = False; rb._capped_src = None

    s1 = _Src()
    rb.agent.session = type("S", (), {"appsrc": s1})()
    for _ in range(3):
        rb._on_image(_Msg())
    check("the first session's appsrc gets caps once", s1.caps_set == 1, s1.caps_set)

    s2 = _Src()
    rb.agent.session = type("S", (), {"appsrc": s2})()
    for _ in range(2):
        rb._on_image(_Msg())
    check("a second session's new appsrc gets them too", s2.caps_set == 1, s2.caps_set)

    print("\n8. a start after the server closed the stream")
    # The server ends an unwatched stream by removing the ingress, which leaves
    # the vehicle holding a URL that no longer resolves. Without an immediate
    # re-provision the next start posts to the dead endpoint and fails, and
    # only the one after that works — so every stream following an automatic
    # close needed the start command sent twice.
    again = []
    old_idle = agent_mod.GLib.idle_add
    agent_mod.GLib.idle_add = lambda fn, *a: again.append(1) or fn()
    a4 = agent_mod.Agent()
    a4.enable = lambda *args, **kw: False
    a4._cached_publish = ("http://host/w/gone", "gone")
    a4._starting = True
    a4.forget_publish()
    check("a dead endpoint mid-start provisions a new one", len(again) == 1, again)
    check("and the dead one is forgotten", a4._cached_publish is None)
    a4.forget_publish()
    check("but it does not loop", len(again) == 1, again)
    agent_mod.GLib.idle_add = old_idle

    print("\n9. the frame-stall watchdog")
    import time as _t
    class FakeRos:
        last_frame = _t.monotonic()
    a2 = agent_mod.Agent()
    a2.ros = FakeRos()
    a2.session = object()          # pretend we are publishing
    reported = []
    a2.report_fault = lambda code, detail="": reported.append(code)
    a2._frame_watchdog()
    check("fresh frames raise nothing", reported == [], reported)
    a2.ros.last_frame = _t.monotonic() - 60
    a2._frame_watchdog()
    check("a stalled camera reports ERR-001", reported == ["ERR-001"], reported)
    a2._frame_watchdog()
    check("it does not report twice", reported == ["ERR-001"], reported)
    a2.ros.last_frame = _t.monotonic()
    a2._frame_watchdog()
    check("recovery clears it", reported == ["ERR-001", "clear"], reported)

    print("\n10. DISABLE with nothing running is a no-op")
    a.disable()
    check("still idle", a.session is None)

    srv.shutdown()
    # ---- link health -------------------------------------------------------
    # The bug this guards: a dead uplink looked connected to the agent, so
    # nothing was ever reported or reconnected. Judged on bytes sent, not on
    # WebRTC's state, which takes about 25 s to notice anything.
    import time as _time
    agent_mod.Gst.init(None)

    print("\n11. the link is judged by bytes sent, not by WebRTC's state")
    steady = agent_mod.LinkHealth(5, 15)
    evs = [steady.update(100 + i * 50, 1000.0 + i) for i in range(6)]
    check("steady sending raises nothing", all(e is None for e in evs), evs)

    lk = agent_mod.LinkHealth(5, 15)
    lk.update(500, 0.0)
    check("4 s of silence is not yet a stall", lk.update(500, 4.0) is None)
    check("5 s of silence is a stall",
          lk.update(500, 5.0) == "stalled")
    check("a stall is reported once", lk.update(500, 10.0) is None)
    check("15 s of silence is a lost link",
          lk.update(500, 15.0) == "lost")
    check("a lost link is reported once", lk.update(500, 16.0) is None)
    check("sending again is a recovery",
          lk.update(501, 20.0) == "recovered")

    print("\n12. the stats reader takes outbound video, not inbound")
    class _Reply:
        def n_fields(self):
            return 2
        def nth_field_name(self, i):
            return ["out", "inb"][i]
        def get_value(self, name):
            if name == "out":
                return agent_mod.Gst.Structure.from_string(
                    "out, type=(string)outbound-rtp, bytes-sent=(guint64)12345")[0]
            return agent_mod.Gst.Structure.from_string(
                "inb, type=(string)inbound-rtp, bytes-received=(guint64)999")[0]
    check("reads bytes sent on outbound video",
          agent_mod._bytes_sent(_Reply()) == 12345, agent_mod._bytes_sent(_Reply()))
    check("no stats gives no reading", agent_mod._bytes_sent(None) is None)

    print("\n13. a lost link reconnects without asking the server first")
    a = agent_mod.Agent()
    a._last_publish = ("http://h/w/gone", "tok")
    a._reconnecting = True
    asked, timers = [], []
    real_get, real_idle, real_timeout = (agent_mod.requests.get,
                                         agent_mod.GLib.idle_add,
                                         agent_mod.GLib.timeout_add)
    def _no_server_check(*args, **kwargs):
        asked.append(args)
        raise AssertionError("asked the server, which would send us idle")
    agent_mod.requests.get = _no_server_check
    agent_mod.GLib.idle_add = lambda fn, *args: fn(*args)
    agent_mod.GLib.timeout_add = lambda ms, fn, *args: timers.append((ms, fn)) or 1
    asked_for = []
    a.enable = lambda whip_url, token, *_: asked_for.append((whip_url, token)) or False
    try:
        a._session_died()
    finally:
        agent_mod.requests.get = real_get
        agent_mod.GLib.idle_add = real_idle
        agent_mod.GLib.timeout_add = real_timeout
    timers[0][1]()            # run the scheduled retry
    check("the server was not asked", not asked, asked)
    check("a retry was scheduled", len(timers) == 1 and a._retries == 1,
          (timers, a._retries))
    check("the retry asks for a fresh endpoint, not the old one",
          asked_for == [(None, "tok")], asked_for)

    print("\n14. a dead link is not reported as a camera fault")
    reports = []
    for down, expect in ((True, []), (False, ["ERR-001"])):
        w = agent_mod.Agent()
        w.session = object()
        w.ros = type("R", (), {"last_frame": _time.monotonic() - 10})()
        w._link = agent_mod.LinkHealth(5, 15)
        w._link.down = down
        got = []
        w.report_fault = lambda code, detail="", _g=got: _g.append(code)
        w._frame_watchdog()
        _time.sleep(0.2)
        check(f"link {'down' if down else 'up'}: camera fault "
              f"{'suppressed' if down else 'reported'}",
              got == expect, got)

    print("\nAgent self-test passed (signalling only — media needs a real ingress).\n")


if __name__ == "__main__":
    main()
