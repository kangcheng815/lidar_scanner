"""LD14P on the PC (milestone 0): record, live 2D view, protocol check.

Hardware (development kit): LD14P -> USB-TTL adapter -> PC. The manual names a
CP2102; the kit tested here has a CH9102 (WCH driver). Device Manager > Ports
shows the COM number.

LD14P connector (reference/LD14P_Development_Manual.pdf, section 1.1):
  1 Rx   input, 0-3.3 V    grounded at power-up = internal speed control, 6 Hz
  2 GND
  3 Tx   output, 3.3 V     230400 baud 8N1
  4 VCC  4.5-5.5 V

Every received byte is saved, so a capture can be replayed later and fed to
the RTL testbench. Measurement packets (0x54 0x2C) use the same angle
interpolation as rtl/ld14p_parser.v (tools/ld14p_model.py). Health packets
(0x54 0x1F, about once per second) and command replies (0x54 0xA0..0xA3) are
decoded too. Distance 0 is treated as "no return" and not plotted.

Angles: the manual (section 3) says the angle grows clockwise seen from above,
with 0 deg at the sensor front. The plot puts the front on +X and the sensor's
left on +Y (seen from above), so a clockwise angle maps to y = -r*sin(theta).
Confirmed on the real sensor 2026-11-22; fake_lidar.py uses the same direction.
Use --angles ccw only if the LiDAR is mounted upside down (top cover down).

Plot window controls:
  mouse wheel   zoom in/out around the cursor
  r             reset the view
  space         freeze / unfreeze the picture (recording continues)
  a             overlay 1 / 5 / 20 revolutions (denser outline of still objects)
  status bar    cursor x, y, distance and LiDAR angle
  toolbar       the usual pan and zoom-box tools also work

Examples:
  python ld14p_capture.py --list
  python ld14p_capture.py                             auto-pick the USB serial port
  python ld14p_capture.py --port COM4                 live view, saves to captures/
  python ld14p_capture.py --port COM4 --seconds 10 --no-plot
  python ld14p_capture.py --port COM4 --start         send the motor start command
  python ld14p_capture.py --port COM4 --speed 6       set the scan rate (Hz) by command
  python ld14p_capture.py --file captures/x.bin       replay: report + plot
  python ld14p_capture.py --file captures/x.bin --no-plot --png scan.png
"""

import argparse
import collections
import math
import os
import statistics
import struct
import sys
import time

from ld14p_model import HEADER, N_POINTS, PKT_LEN, VER_LEN, crc8, parse_stream, point_angles

HEALTH = 0x1F
HEALTH_LEN = 6            # 0x54 0x1F code_lo code_hi mode crc
CMD_LEN = 8               # 0x54 mode 0x04 data[4] crc
CMD_START, CMD_STOP, CMD_SPEED, CMD_QUERY = 0xA0, 0xA1, 0xA2, 0xA3
CMD_NAMES = {CMD_START: "start", CMD_STOP: "stop", CMD_SPEED: "set speed",
             CMD_QUERY: "query speed"}
HEALTH_BITS = ["laser tube", "laser tube", "receiver board voltage", "sensor",
               "encoder", "motor error / locked rotor", "LiDAR blocked"]
HEALTH_MODES = {0: "normal", 1: "warn", 2: "error"}
TS_WRAP = 30000           # timestamp field resets at 30000 ms
FRONT_WINDOW = 150        # +-1.5 deg around 0 deg, in 0.01 deg
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def command(mode, value=0):
    """Host -> LiDAR command (manual section 2.2)."""
    body = bytes([HEADER, mode, 0x04]) + struct.pack("<I", value & 0xFFFFFFFF)
    return body + bytes([crc8(body)])


def health_text(code, mode):
    names = [n for b, n in enumerate(HEALTH_BITS) if code >> b & 1]
    if code >> len(HEALTH_BITS):
        names.append(f"unknown bits 0x{code >> len(HEALTH_BITS) << len(HEALTH_BITS):04x}")
    text = HEALTH_MODES.get(mode, f"mode 0x{mode:02x}")
    return text + (": " + ", ".join(names) if names else "")


class Scanner:
    """Incremental packet scanner for the PC side.

    Unlike the RTL state machine it also understands health packets and
    command replies, and after a bad CRC it slides one byte to resync.
    feed() returns events:
      ("meas", {speed, start, end, ts, pts: [(angle_0.01deg, dist_mm, intensity)]})
      ("health", code, mode)
      ("reply", mode, value)
    """

    def __init__(self):
        self.buf = bytearray()
        self.stats = dict(bytes=0, good=0, crc_err=0, range_err=0, unparsed=0,
                          health=0, replies=0)

    def feed(self, data):
        st = self.stats
        st["bytes"] += len(data)
        buf = self.buf
        buf += data
        out = []
        i, n = 0, len(buf)
        while True:
            j = buf.find(HEADER, i)
            if j < 0:
                st["unparsed"] += n - i
                i = n
                break
            st["unparsed"] += j - i
            i = j
            if n - i < 2:
                break
            kind = buf[i + 1]
            if kind == VER_LEN:
                need = PKT_LEN
            elif kind == HEALTH:
                need = HEALTH_LEN
            elif kind in CMD_NAMES:
                need = CMD_LEN
            else:
                st["unparsed"] += 1
                i += 1
                continue
            if n - i < need:
                break
            pkt = bytes(buf[i:i + need])
            if crc8(pkt[:-1]) != pkt[-1]:
                if kind == VER_LEN:
                    st["crc_err"] += 1
                st["unparsed"] += 1
                i += 1
                continue
            i += need
            if kind == VER_LEN:
                speed, start = struct.unpack_from("<HH", pkt, 2)
                end, ts = struct.unpack_from("<HH", pkt, 42)
                if start >= 36000 or end >= 36000:
                    st["range_err"] += 1
                    continue
                st["good"] += 1
                angles = point_angles(start, end)
                pts = [(angles[k],) + struct.unpack_from("<HB", pkt, 6 + 3 * k)
                       for k in range(N_POINTS)]
                out.append(("meas", dict(speed=speed, start=start, end=end, ts=ts, pts=pts)))
            elif kind == HEALTH:
                st["health"] += 1
                code, = struct.unpack_from("<H", pkt, 2)
                out.append(("health", code, pkt[4]))
            else:
                st["replies"] += 1
                value, = struct.unpack_from("<I", pkt, 3)
                out.append(("reply", kind, value))
        del buf[:i]
        return out


class Session:
    """Packet statistics plus revolution assembly."""

    def __init__(self, keep_all=False):
        self.scanner = Scanner()
        self.keep_all = keep_all
        self.all_pts = []           # every point, file mode only (RTL cross-check)
        self.revs = []              # full revolutions, file mode only
        self.rev_lens = []
        self.rev_marks = []         # ts_elapsed (ms) when each revolution closed
        self.cur = []
        self.last_rev = None
        self.prev_start = None
        self.seen_wrap = False      # the first revolution is partial: drop it
        self.prev_ts = None
        self.ts_elapsed = 0
        self.ts_points = 0
        self.speed_sum = 0
        self.speed_n = 0
        self.points = 0
        self.zero = 0
        self.health_state = None
        self.health_changes = 0
        self.first_bytes = bytearray()

    def feed(self, data):
        if len(self.first_bytes) < 64:
            self.first_bytes += data[:64 - len(self.first_bytes)]
        events = self.scanner.feed(data)
        for ev in events:
            if ev[0] == "meas":
                self._meas(ev[1])
        return events

    def _meas(self, p):
        self.speed_sum += p["speed"]
        self.speed_n += 1
        if self.prev_ts is not None:
            d = (p["ts"] - self.prev_ts) % TS_WRAP
            if d < 1000:            # a longer gap means lost data: do not count it
                self.ts_elapsed += d
                self.ts_points += N_POINTS
        self.prev_ts = p["ts"]
        if self.prev_start is not None and p["start"] + 18000 < self.prev_start:
            if self.seen_wrap:
                self.last_rev = self.cur
                self.rev_lens.append(len(self.cur))
                self.rev_marks.append(self.ts_elapsed)
                if self.keep_all:
                    self.revs.append(self.cur)
            self.seen_wrap = True
            self.cur = []
        self.prev_start = p["start"]
        self.cur.extend(p["pts"])
        self.points += N_POINTS
        self.zero += sum(1 for _, d, _ in p["pts"] if d == 0)
        if self.keep_all:
            self.all_pts.extend(p["pts"])

    # --- derived numbers -------------------------------------------------
    def speed_hz(self):
        return self.speed_sum / self.speed_n / 360.0 if self.speed_n else None

    def measured_hz(self):
        m = self.rev_marks
        if len(m) >= 2 and m[-1] > m[0]:
            return (len(m) - 1) * 1000.0 / (m[-1] - m[0])
        return None

    def points_per_s(self):
        return self.ts_points * 1000.0 / self.ts_elapsed if self.ts_elapsed else None

    def report(self):
        st = self.scanner.stats
        L = [f"bytes {st['bytes']}   good packets {st['good']}   CRC errors {st['crc_err']}   "
             f"range errors {st['range_err']}   unparsed bytes {st['unparsed']}"]
        if self.speed_n:
            L.append(f"speed field: {self.speed_hz():.2f} Hz average "
                     f"({self.speed_sum / self.speed_n:.0f} deg/s)")
        hz = self.measured_hz()
        if hz:
            L.append(f"measured from timestamps: {hz:.2f} revolutions/s")
        pps = self.points_per_s()
        if pps:
            L.append(f"sample rate from timestamps: {pps:.0f} points/s")
        if self.rev_lens:
            L.append(f"points per revolution: mean {statistics.mean(self.rev_lens):.0f}, "
                     f"min {min(self.rev_lens)}, max {max(self.rev_lens)} "
                     f"({len(self.rev_lens)} full revolutions)")
        if self.points:
            L.append(f"distance 0 (no return): {100.0 * self.zero / self.points:.1f} % of points")
        L.append(f"health packets {st['health']}"
                 + (f", last: {health_text(*self.health_state)}" if self.health_state else "")
                 + f"   command replies {st['replies']}")
        rev = self.last_rev or self.cur
        if rev:
            valid = [d for _, d, _ in rev if d > 0]
            if valid:
                L.append(f"last revolution: {len(rev)} points, {len(valid)} valid, "
                         f"distance {min(valid)}..{max(valid)} mm")
            f = front_mm(rev)
            L.append("front (0 deg +-1.5 deg) median: "
                     + (f"{f:.0f} mm" if f is not None else "no valid point"))
        return L


def front_mm(rev):
    ds = [d for a, d, _ in rev
          if d > 0 and (a <= FRONT_WINDOW or a >= 36000 - FRONT_WINDOW)]
    return statistics.median(ds) if ds else None


def describe(ev, sess):
    """Console line for health / reply events, or None."""
    if ev[0] == "health":
        state = (ev[1], ev[2])
        changed = state != sess.health_state
        sess.health_state = state
        if changed:
            sess.health_changes += 1
            return "health: " + health_text(*state)
    elif ev[0] == "reply":
        mode, value = ev[1], ev[2]
        if mode in (CMD_SPEED, CMD_QUERY):
            sp = value & 0xFFFF
            return f"reply: {CMD_NAMES[mode]} -> target {sp} deg/s ({sp / 360:.2f} Hz)"
        return f"reply: {CMD_NAMES[mode]} ok"
    return None


# --- plotting ------------------------------------------------------------
def rev_xy(rev, sign):
    """Revolution -> (N,2) x/y in m and (N,) intensity; distance 0 is dropped."""
    import numpy as np
    a = np.asarray(rev, dtype=float).reshape(-1, 3)
    a = a[a[:, 1] > 0]
    t = np.radians(a[:, 0] / 100.0)
    r = a[:, 1] / 1000.0
    return np.column_stack((r * np.cos(t), sign * r * np.sin(t))), a[:, 2]


def make_figure(plt, rng):
    import numpy as np
    fig, ax = plt.subplots(figsize=(7.5, 7))
    sc = ax.scatter(np.empty(0), np.empty(0), c=np.empty(0), s=5, cmap="viridis",
                    vmin=0, vmax=255)
    ax.plot([0], [0], "r^", ms=9)
    ax.annotate("", xy=(0.25 * rng, 0), xytext=(0, 0),
                arrowprops=dict(arrowstyle="->", color="r", lw=1.5))
    ax.set_aspect("equal")
    ax.set_xlim(-rng, rng)
    ax.set_ylim(-rng, rng)
    ax.set_xlabel("X = sensor front (0 deg), m")
    ax.set_ylabel("Y = sensor left, m")
    ax.grid(True, alpha=0.3)
    fig.colorbar(sc, ax=ax, label="intensity", shrink=0.8)
    fig.text(0.01, 0.01, "wheel: zoom at cursor   r: reset   space: freeze   "
             "a: overlay 1/5/20 revolutions", fontsize=8, color="0.35")
    return fig, ax, sc


class Viewer:
    """Plot window with wheel zoom, freeze and multi-revolution overlay."""

    OVERLAYS = (1, 5, 20)

    def __init__(self, plt, rng, sign, overlay=1):
        self.plt = plt
        self.fig, self.ax, self.sc = make_figure(plt, rng)
        self.home = rng
        self.sign = sign
        self.overlay = max(1, overlay)
        self.cycle = sorted(set(self.OVERLAYS + (self.overlay,)))
        self.revs = collections.deque(maxlen=self.cycle[-1])
        self.partial = None
        self.frozen = None           # snapshot of self.revs while frozen
        self.frozen_partial = None
        self.title_base = ""
        self.ax.format_coord = self.coord
        self.fig.canvas.mpl_connect("scroll_event", self.on_scroll)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)

    def add_rev(self, rev):
        self.revs.append(rev_xy(rev, self.sign))
        self.partial = None

    def set_partial(self, rev):
        self.partial = rev_xy(rev, self.sign)

    def render(self, title_base=None):
        import numpy as np
        if title_base is not None:
            self.title_base = title_base
        revs = list(self.frozen if self.frozen is not None else self.revs)[-self.overlay:]
        if revs:
            xy = np.concatenate([r[0] for r in revs])
            c = np.concatenate([r[1] for r in revs])
        elif (self.frozen_partial if self.frozen is not None else self.partial) is not None:
            xy, c = self.frozen_partial if self.frozen is not None else self.partial
        else:
            xy, c = np.empty((0, 2)), np.empty(0)
        self.sc.set_offsets(xy)
        self.sc.set_array(c)
        extra = f"   overlay {len(revs)} rev" if self.overlay > 1 else ""
        if self.frozen is not None:
            extra += "   [FROZEN]"
        self.ax.set_title(self.title_base + extra, fontsize=10)
        self.fig.canvas.draw_idle()

    def coord(self, x, y):
        ang = math.degrees(math.atan2(self.sign * y, x)) % 360.0
        return (f"x {x:.3f} m   y {y:.3f} m   r {math.hypot(x, y) * 1000:.0f} mm   "
                f"LiDAR angle {ang:.1f} deg")

    def zoom(self, factor, cx, cy):
        x0, x1 = self.ax.get_xlim()
        y0, y1 = self.ax.get_ylim()
        self.ax.set_xlim(cx + (x0 - cx) * factor, cx + (x1 - cx) * factor)
        self.ax.set_ylim(cy + (y0 - cy) * factor, cy + (y1 - cy) * factor)
        self.fig.canvas.draw_idle()

    def on_scroll(self, ev):
        if ev.inaxes is not self.ax or ev.xdata is None:
            return
        self.zoom(1.25 ** -ev.step, ev.xdata, ev.ydata)

    def on_key(self, ev):
        if ev.key in ("r", "h", "home"):
            self.ax.set_xlim(-self.home, self.home)
            self.ax.set_ylim(-self.home, self.home)
        elif ev.key == " ":
            self.frozen = None if self.frozen is not None else list(self.revs)
            self.frozen_partial = self.partial
        elif ev.key == "a":
            self.overlay = self.cycle[(self.cycle.index(self.overlay) + 1) % len(self.cycle)] \
                if self.overlay in self.cycle else 1
        else:
            return
        self.render()

    def alive(self):
        return self.plt.fignum_exists(self.fig.number)

    def save(self, path):
        self.fig.savefig(path, dpi=120)
        print(f"wrote {path}")


def title_for(sess, prefix):
    hz = sess.speed_hz()
    st = sess.scanner.stats
    parts = [prefix]
    if hz:
        parts.append(f"{hz:.2f} Hz")
    if sess.rev_lens:
        parts.append(f"{sess.rev_lens[-1]} pts/rev")
    parts.append(f"CRC err {st['crc_err']}")
    rev = sess.last_rev or sess.cur
    f = front_mm(rev) if rev else None
    if f is not None:
        parts.append(f"front {f:.0f} mm")
    return "   ".join(parts)


def load_pyplot(no_plot):
    import matplotlib
    if no_plot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # 'k' / 'l' would switch an axis to log scale, which breaks a plot with negative x/y
    plt.rcParams["keymap.xscale"] = []
    plt.rcParams["keymap.yscale"] = []
    return plt


# --- modes ---------------------------------------------------------------
def list_ports():
    from serial.tools import list_ports as lp
    return list(lp.comports())


def pick_port():
    ports = list_ports()
    # any USB serial adapter (CP210x, CH9102/CH340, ...); Bluetooth ports have no VID
    cp = [p for p in ports if p.vid is not None]
    if len(cp) == 1:
        print(f"using {cp[0].device} ({cp[0].description})")
        return cp[0].device
    print("could not pick a port automatically; give --port. Ports found:")
    for p in ports:
        print(f"  {p.device:8s} {p.description}")
    if not ports:
        print("  (none: is the adapter's driver installed and the adapter plugged in?)")
    sys.exit(2)


def run_live(args):
    import serial  # pyserial
    plt = load_pyplot(args.no_plot) if (not args.no_plot or args.png) else None
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.02)
    except serial.SerialException as e:
        sys.exit(f"cannot open {args.port}: {e}\n(wrong port, or another program such as "
                 f"LdsPointCloudViewer has it open; see --list)")
    try:
        ser.set_buffer_size(rx_size=1 << 16)   # Windows only; ~2.8 s of data
    except Exception:
        pass
    out, path = None, None
    if not args.no_save:
        path = args.out or os.path.join(
            REPO, "captures", time.strftime("ld14p_%Y%m%d_%H%M%S.bin"))
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        out = open(path, "wb")
        print(f"recording to {path}")

    cmds = []
    if args.start:
        cmds.append(command(CMD_START))
    if args.speed:
        cmds.append(command(CMD_SPEED, int(round(args.speed * 360))))
    if args.query:
        cmds.append(command(CMD_QUERY))
    for c in cmds:
        print("send: " + c.hex(" "))
        ser.write(c)
        time.sleep(0.05)

    sess = Session()
    viewer = None
    seen_revs = 0
    sign = -1 if args.angles == "cw" else 1
    if not args.no_plot:
        viewer = Viewer(plt, args.range or 4.0, sign, args.overlay)
        plt.show(block=False)
        print("plot: wheel = zoom at cursor, r = reset, space = freeze, "
              "a = overlay 1/5/20 revolutions; close the window to stop")
    t0 = time.monotonic()
    last_print, last_draw, last_good, last_bytes = t0, 0.0, 0, 0
    warned_silent = warned_garbage = False
    try:
        while True:
            data = ser.read(max(1, ser.in_waiting))
            now = time.monotonic()
            if data:
                if out:
                    out.write(data)
                for ev in sess.feed(data):
                    line = describe(ev, sess)
                    if line:
                        print(line)
            if args.seconds and now - t0 >= args.seconds:
                break
            st = sess.scanner.stats
            if now - last_print >= 1.0:
                f = front_mm(sess.last_rev) if sess.last_rev else None
                hz = sess.speed_hz()
                print(f"{now - t0:6.1f} s  {st['bytes'] - last_bytes:6d} B/s  "
                      f"packets {st['good']:7d} (+{st['good'] - last_good}/s)  "
                      f"CRC err {st['crc_err']}  "
                      + (f"{hz:.2f} Hz  " if hz else "")
                      + (f"{sess.rev_lens[-1]} pts/rev  " if sess.rev_lens else "")
                      + (f"front {f:.0f} mm" if f is not None else ""))
                last_print, last_good, last_bytes = now, st["good"], st["bytes"]
                if now - t0 >= 3 and st["bytes"] == 0 and not warned_silent:
                    warned_silent = True
                    print("!! no bytes at all after 3 s. Check: the COM port is the USB-UART "
                          "adapter; the LiDAR has 5 V (motor spinning?); LiDAR Tx goes to "
                          "the adapter RX; GND shared. If the motor does not spin, the "
                          "manual says Rx must be grounded at power-up for 6 Hz internal "
                          "mode, or try --start.")
                if now - t0 >= 3 and st["bytes"] and not st["good"] and not warned_garbage:
                    warned_garbage = True
                    print("!! bytes arrive but no valid packet. First bytes:")
                    print("   " + sess.first_bytes.hex(" "))
                    print("   Expect '54 2c' every 47 bytes. Random-looking bytes usually "
                          "mean the wrong baud rate (manual: 230400).")
            if viewer is not None and now - last_draw >= 0.1:
                if not viewer.alive():
                    break
                if len(sess.rev_lens) != seen_revs:
                    seen_revs = len(sess.rev_lens)
                    viewer.add_rev(sess.last_rev)
                elif not seen_revs:
                    viewer.set_partial(sess.cur)
                viewer.render(title_for(sess, "live"))
                viewer.fig.canvas.flush_events()
                last_draw = now
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if out:
            out.close()
    print("\n".join(sess.report()))
    if path:
        print(f"saved {sess.scanner.stats['bytes']} bytes to {path}")
        print(f"replay: python ld14p_capture.py --file \"{path}\"")
    if args.png:
        if viewer is None:
            viewer = Viewer(plt, args.range or 4.0, sign, args.overlay)
            if sess.last_rev:
                viewer.add_rev(sess.last_rev)
            else:
                viewer.set_partial(sess.cur)
        viewer.render(title_for(sess, "capture"))
        viewer.save(args.png)


def run_file(args):
    with open(args.file, "rb") as f:
        data = f.read()
    sess = Session(keep_all=True)
    for ev in sess.feed(data):
        line = describe(ev, sess)
        if line:
            print(line)
    if args.hex:
        print("first bytes: " + data[:args.hex].hex(" "))
    print("\n".join(sess.report()))

    rtl_pts, rtl_st = parse_stream(data)
    same = [p[:3] for p in rtl_pts] == sess.all_pts
    print(f"RTL model (ld14p_model.parse_stream, same rules as rtl/ld14p_parser.v): "
          f"good {rtl_st['good']}, CRC errors {rtl_st['crc_err']}, "
          f"range errors {rtl_st['range_err']} -> points identical to this tool: "
          + ("yes" if same else "NO"))
    if not same and sess.scanner.stats["crc_err"] == 0:
        print("!! the two parsers disagree on a clean stream: investigate before using "
              "this capture as a test vector")
    elif not same:
        print("   (expected after CRC errors: the RTL rule skips a whole bad packet, "
              "this tool slides one byte)")

    if args.no_plot and not args.png:
        return
    if args.rev is not None:
        if not -len(sess.revs) <= args.rev < len(sess.revs):
            print(f"--rev {args.rev}: the file has {len(sess.revs)} full revolutions")
            return
        revs = [sess.revs[args.rev]]
        label = f"revolution {args.rev % len(sess.revs)} of {len(sess.revs)}"
    elif sess.revs:
        revs = sess.revs
        label = f"{len(sess.revs)} revolutions"
    else:
        revs = []
        label = "partial revolution"
    shown = [p for r in revs[-max(1, args.overlay):] for p in r] if revs else sess.cur
    if not shown:
        print("nothing to plot")
        return
    sign = -1 if args.angles == "cw" else 1
    rng = args.range
    if not rng:
        valid = [d for _, d, _ in shown if d > 0]
        rng = min(max(valid) / 1000.0 * 1.05, 12.0) if valid else 4.0
    plt = load_pyplot(args.no_plot)
    viewer = Viewer(plt, rng, sign, args.overlay)
    for r in revs[-viewer.cycle[-1]:]:
        viewer.add_rev(r)
    if not revs:
        viewer.set_partial(sess.cur)
    viewer.render(title_for(sess, f"{os.path.basename(args.file)}: {label}"))
    if args.png:
        viewer.save(args.png)
    if not args.no_plot:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--port", help="serial port, e.g. COM5 (default: the only USB serial port)")
    src.add_argument("--file", help="replay a saved capture instead of a port")
    src.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--out", help="capture file (default captures/ld14p_<time>.bin)")
    ap.add_argument("--no-save", action="store_true", help="do not record the byte stream")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N s (0 = until closed)")
    ap.add_argument("--no-plot", action="store_true", help="no window; report only")
    ap.add_argument("--png", help="save the plotted revolution to this PNG")
    ap.add_argument("--range", type=float, help="plot half-width in m (live default 4)")
    ap.add_argument("--angles", choices=["cw", "ccw"], default="cw",
                    help="angle direction seen from above: cw = LD14P top cover up (default), "
                         "ccw = mounted upside down")
    ap.add_argument("--overlay", type=int, default=1,
                    help="revolutions drawn on top of each other (key 'a' cycles 1/5/20)")
    ap.add_argument("--rev", type=int, help="file mode: plot this full revolution (-1 = last)")
    ap.add_argument("--hex", type=int, default=0, help="file mode: print the first N bytes")
    ap.add_argument("--start", action="store_true", help="send the motor start command (0xA0)")
    ap.add_argument("--speed", type=float, help="send set-speed (0xA2) in Hz, e.g. 6")
    ap.add_argument("--query", action="store_true", help="send query-speed (0xA3)")
    args = ap.parse_args()

    if args.list:
        for p in list_ports():
            print(f"{p.device:8s} {p.description}")
        return
    if args.file:
        run_file(args)
        return
    if not args.port:
        args.port = pick_port()
    run_live(args)


if __name__ == "__main__":
    main()
