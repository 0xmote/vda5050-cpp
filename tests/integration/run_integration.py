#!/usr/bin/env python3
# Copyright 2026 vda5050-cpp contributors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end test with a real broker.

Starts a private mosquitto (temporary port and config, not the system service),
the example robot (sim_robot) and talks to it with mosquitto_pub/mosquitto_sub:

  1. connection ONLINE (retained) and factsheet after start
  2. order with pick/drop: state follows n0 -> n1 -> n2, actions FINISHED
  3. order + cancelOrder while driving: cancelOrder FINISHED, robot stops between nodes
  4. order update after cancel: ORDER_UPDATE_FOLLOWING_CANCEL
  5. SIGTERM -> connection OFFLINE (graceful), SIGKILL -> CONNECTION_BROKEN (last will)
  6. every captured message validates against the official 3.0.1 schemas

usage: run_integration.py <sim_robot> <mosquitto> <schema_dir>
Only processes started by this script are stopped.
"""
import json
import os
import pathlib
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
MANUFACTURER = "ExampleCo"
SERIAL = "sim001"
PREFIX = f"vda5050/v3/{MANUFACTURER}/{SERIAL}"


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def header(header_id: int) -> dict:
    return {"headerId": header_id, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S.000Z", time.gmtime()),
            "version": "3.0.1", "manufacturer": MANUFACTURER, "serialNumber": SERIAL}


def node(node_id, seq, x, actions=()):
    return {"nodeId": node_id, "sequenceId": seq, "released": True,
            "nodePosition": {"x": x, "y": 0.0, "mapId": "map1"}, "actions": list(actions)}


def edge(edge_id, seq):
    return {"edgeId": edge_id, "sequenceId": seq, "released": True, "actions": []}


def action(action_type, action_id, blocking="HARD", params=None):
    a = {"actionType": action_type, "actionId": action_id, "blockingType": blocking}
    if params:
        a["actionParameters"] = params
    return a


class Harness:
    def __init__(self, sim, mosquitto, workdir):
        self.sim_path = sim
        self.workdir = workdir
        self.port = free_port()
        self.procs = []
        self.messages = []  # (time, topic, payload dict)
        self.lock = threading.Lock()
        self.new_message = threading.Condition(self.lock)
        conf = workdir / "mosquitto.conf"
        conf.write_text(f"listener {self.port} 127.0.0.1\nallow_anonymous true\n"
                        f"persistence false\nlog_dest file {workdir / 'mosquitto.log'}\n")
        self.broker = self.start([mosquitto, "-c", str(conf)], "mosquitto")
        self.wait_port()
        self.sub = self.start(["mosquitto_sub", "-h", "127.0.0.1", "-p", str(self.port),
                               "-t", f"{PREFIX}/#", "-v"], "mosquitto_sub", capture=True)
        threading.Thread(target=self.reader, daemon=True).start()
        time.sleep(0.3)
        self.sim = None
        self.header_ids = {}

    def start(self, cmd, name, capture=False):
        log = open(self.workdir / f"{name}.log", "ab")
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE if capture else log, stderr=log,
                             text=capture)
        self.procs.append(p)
        return p

    def wait_port(self):
        deadline = time.time() + 10
        while time.time() < deadline:
            try:
                with socket.create_connection(("127.0.0.1", self.port), timeout=0.2):
                    return
            except OSError:
                time.sleep(0.05)
        raise RuntimeError("mosquitto did not start")

    def reader(self):
        for line in self.sub.stdout:
            topic, _, payload = line.rstrip("\n").partition(" ")
            try:
                doc = json.loads(payload)
            except json.JSONDecodeError:
                continue
            with self.lock:
                self.messages.append((time.time(), topic, doc))
                self.new_message.notify_all()

    def start_sim(self):
        self.sim = self.start([self.sim_path, f"tcp://127.0.0.1:{self.port}", SERIAL], "sim_robot")

    def publish(self, topic, doc):
        hid = self.header_ids.get(topic, 0)
        self.header_ids[topic] = hid + 1
        doc = {**header(hid), **doc}
        subprocess.run(["mosquitto_pub", "-h", "127.0.0.1", "-p", str(self.port), "-q", "0",
                        "-t", f"{PREFIX}/{topic}", "-m", json.dumps(doc)], check=True)

    def wait_for(self, topic, predicate, timeout, since=0.0, what=""):
        deadline = time.time() + timeout
        with self.lock:
            while True:
                for t, top, doc in self.messages:
                    if t >= since and top == f"{PREFIX}/{topic}" and predicate(doc):
                        return doc
                remaining = deadline - time.time()
                if remaining <= 0:
                    raise AssertionError(f"timeout waiting for {topic}: {what}")
                self.new_message.wait(remaining)

    def states_since(self, since):
        with self.lock:
            return [d for t, top, d in self.messages if t >= since and top == f"{PREFIX}/state"]

    def stop(self):
        for p in reversed(self.procs):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()


def action_status(state, action_id, key="actionStates"):
    for a in state.get(key, []):
        if a["actionId"] == action_id:
            return a["actionStatus"]
    return None


def check(cond, text):
    if not cond:
        raise AssertionError(text)
    print(f"  ok: {text}")


def run(h: Harness):
    print("[1] start robot")
    t0 = time.time()
    h.start_sim()
    h.wait_for("connection", lambda d: d["connectionState"] == "ONLINE", 10, t0, "ONLINE")
    check(True, "connection ONLINE")
    fs = h.wait_for("factsheet", lambda d: True, 10, t0, "factsheet")
    types = {a["actionType"] for a in fs["protocolFeatures"]["mobileRobotActions"]}
    check({"pick", "drop", "cancelOrder", "startPause", "stopPause"} <= types,
          "factsheet lists pick, drop, cancelOrder, startPause, stopPause")
    h.wait_for("state", lambda d: d["lastNodeId"] == "", 10, t0, "first state")

    print("[2] order o1: n0 -> n1 (pick) -> n2 (drop)")
    t1 = time.time()
    h.publish("order", {"orderId": "o1", "orderUpdateId": 0,
                        "nodes": [node("n0", 0, 0.0), node("n1", 2, 2.0, [action("pick", "a-pick")]),
                                  node("n2", 4, 4.0, [action("drop", "a-drop")])],
                        "edges": [edge("e1", 1), edge("e2", 3)]})
    done = h.wait_for("state", lambda d: d["orderId"] == "o1" and d["lastNodeId"] == "n2"
                      and not d["nodeStates"] and action_status(d, "a-drop") == "FINISHED",
                      30, t1, "o1 finished")
    check(action_status(done, "a-pick") == "FINISHED", "pick FINISHED")
    check(action_status(done, "a-drop") == "FINISHED", "drop FINISHED")
    seen = []
    for s in h.states_since(t1):
        if s["orderId"] == "o1" and (not seen or seen[-1] != s["lastNodeId"]):
            seen.append(s["lastNodeId"])
    check(seen == ["n0", "n1", "n2"], f"lastNodeId sequence {seen}")
    pick_states = []
    for s in h.states_since(t1):
        st = action_status(s, "a-pick")
        if st and (not pick_states or pick_states[-1] != st):
            pick_states.append(st)
    check(pick_states == ["WAITING", "RUNNING", "FINISHED"], f"pick states {pick_states}")
    check(abs(done["mobileRobotPosition"]["x"] - 4.0) < 1e-6, "robot at x = 4.0")

    print("[3] order o2 + cancelOrder while driving")
    t2 = time.time()
    h.publish("order", {"orderId": "o2", "orderUpdateId": 0,
                        "nodes": [node("n2", 0, 4.0), node("n3", 2, 14.0, [action("drop", "a-d2")])],
                        "edges": [edge("e3", 1)]})
    h.wait_for("state", lambda d: d["orderId"] == "o2" and d["driving"], 10, t2, "o2 driving")
    time.sleep(1.5)
    t3 = time.time()
    h.publish("instantActions", {"actions": [action("cancelOrder", "c1", "NONE")]})
    canceled = h.wait_for("state", lambda d: action_status(d, "c1", "instantActionStates") == "FINISHED",
                          10, t3, "cancelOrder FINISHED")
    check(not canceled["nodeStates"] and not canceled["edgeStates"], "nodeStates/edgeStates empty")
    check(canceled["orderId"] == "o2" and canceled["lastNodeId"] == "n2", "orderId/lastNodeId kept")
    check(action_status(canceled, "a-d2") == "FAILED", "waiting drop FAILED")
    check(not canceled["driving"], "driving false")
    x = canceled["mobileRobotPosition"]["x"]
    check(4.0 < x < 14.0, f"stopped between nodes (x = {x:.2f})")

    print("[4] update after cancel")
    t4 = time.time()
    h.publish("order", {"orderId": "o2", "orderUpdateId": 1,
                        "nodes": [node("n3", 2, 14.0)], "edges": []})
    err = h.wait_for("state", lambda d: any(e["errorType"] == "ORDER_UPDATE_FOLLOWING_CANCEL"
                                            for e in d["errors"]), 10, t4, "error")
    check(True, "ORDER_UPDATE_FOLLOWING_CANCEL reported")
    _ = err

    print("[5] connection states")
    t5 = time.time()
    h.sim.send_signal(signal.SIGTERM)
    h.sim.wait(timeout=10)
    h.wait_for("connection", lambda d: d["connectionState"] == "OFFLINE", 10, t5, "OFFLINE")
    check(True, "SIGTERM -> OFFLINE")
    t6 = time.time()
    h.start_sim()
    h.wait_for("connection", lambda d: d["connectionState"] == "ONLINE", 10, t6, "ONLINE again")
    time.sleep(0.5)
    t7 = time.time()
    h.sim.send_signal(signal.SIGKILL)
    h.sim.wait(timeout=10)
    h.wait_for("connection", lambda d: d["connectionState"] == "CONNECTION_BROKEN", 30, t7,
               "CONNECTION_BROKEN")
    check(True, "SIGKILL -> CONNECTION_BROKEN (last will from broker)")


def validate_all(h: Harness, schema_dir: pathlib.Path):
    print("[6] schema validation of captured messages")
    out = h.workdir / "captured"
    counts = {}
    with h.lock:
        msgs = list(h.messages)
    for i, (_, topic, doc) in enumerate(msgs):
        name = topic.rsplit("/", 1)[1]
        (out / name).mkdir(parents=True, exist_ok=True)
        (out / name / f"{i:05d}.json").write_text(json.dumps(doc))
        counts[name] = counts.get(name, 0) + 1
    r = subprocess.run([sys.executable, str(HERE.parent / "schema" / "validate_schemas.py"),
                        str(schema_dir), str(out), "--allow-missing"], capture_output=True, text=True)
    print(r.stdout.strip())
    check(r.returncode == 0, f"all captured messages valid ({counts})")


def main():
    sim, mosquitto, schema_dir = sys.argv[1], sys.argv[2], pathlib.Path(sys.argv[3])
    workdir = pathlib.Path(tempfile.mkdtemp(prefix="vda5050-it-"))
    h = Harness(sim, mosquitto, workdir)
    ok = False
    try:
        run(h)
        validate_all(h, schema_dir)
        ok = True
    except Exception as e:  # noqa: BLE001
        print(f"FAILED: {e}")
        for name in ("sim_robot.log", "mosquitto.log"):
            p = workdir / name
            if p.exists():
                print(f"--- {name} (tail) ---")
                print("\n".join(p.read_text(errors="replace").splitlines()[-40:]))
    finally:
        h.stop()
        if ok:
            shutil.rmtree(workdir, ignore_errors=True)
        else:
            print(f"logs kept in {workdir}")
    print("INTEGRATION OK" if ok else "INTEGRATION FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    sys.exit(main())
