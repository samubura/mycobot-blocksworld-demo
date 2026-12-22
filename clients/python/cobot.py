#!/usr/bin/env python3
"""Minimal client for the myCobot blocksworld Thing (standard library only).

    python3 cobot.py http://mycobot.local status
    python3 cobot.py http://mycobot.local goTo bay3
    python3 cobot.py http://mycobot.local goTo T1 2
    python3 cobot.py http://mycobot.local grab
    python3 cobot.py http://mycobot.local release
    python3 cobot.py http://mycobot.local readColor      # after goTo station
    python3 cobot.py http://mycobot.local demo           # bay1 -> colour -> T1

Every action call returns when the robot has finished, so a chain is just one call after another.
"""
import json
import sys
import urllib.error
import urllib.request


class ActionFailed(Exception):
    def __init__(self, result):
        super().__init__(f"{result.get('action')}: {result.get('status')}: {result.get('error')}")
        self.result = result


class Cobot:
    def __init__(self, base):
        self.base = base.rstrip("/")

    def _call(self, method, path, body=None, timeout=200):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                text = r.read().decode()
                return r.status, (json.loads(text) if text else None)
        except urllib.error.HTTPError as e:
            text = e.read().decode()
            return e.code, (json.loads(text) if text else None)

    def prop(self, name):
        return self._call("GET", f"/properties/{name}")[1]

    # every action blocks until the robot is done, and raises if it did not complete
    def act(self, name, **inp):
        code, res = self._call("POST", f"/actions/{name}", inp)
        while code == 202:                                   # still running after the server's wait: poll
            code, res = self._call("GET", f"{res['href']}?wait=60")
        if not res or res.get("status") != "completed":
            raise ActionFailed(res or {"action": name, "status": code})
        return res.get("output", {})

    def go_to(self, location, level=0):
        return self.act("goTo", location=location, level=level)

    def grab(self):
        return self.act("grab")

    def release(self):
        return self.act("release")

    def read_color(self):
        return self.act("readColor").get("color")

    def set_led(self, r, g, b):
        return self.act("setLed", r=r, g=g, b=b)

    def stop(self):
        return self.act("stop")


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return
    c, cmd, args = Cobot(sys.argv[1]), sys.argv[2], sys.argv[3:]
    try:
        if cmd in ("status", "lastColor", "colors", "led"):
            print(json.dumps(c.prop(cmd), indent=2))
        elif cmd == "goTo":
            print(c.go_to(args[0], int(args[1]) if len(args) > 1 else 0))
        elif cmd == "demo":
            c.go_to("bay1"); c.grab()
            c.go_to("station"); print("colour:", c.read_color())
            c.go_to("T1", 0); c.release()
            c.go_to("home")
        else:
            print(c.act(cmd, **(json.loads(args[0]) if args else {})))
    except ActionFailed as e:
        print("FAILED:", e)
        sys.exit(1)


if __name__ == "__main__":
    main()
