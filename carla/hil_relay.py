#!/usr/bin/env python3
"""TCP <-> UART relay for the radar HIL bench. Runs on the Windows PC the Basys 3 is plugged into.

The simulation laptop connects over TCP and sends RADAR_HIL_V1 frames (exactly as they would go
over UART). The relay writes each frame to the FPGA's COM port, reads the 14-byte telemetry
replies and sends each one back, wrapped with the relay's own timing so the laptop can tell
network delay apart from UART + FPGA time.

    py -m pip install pyserial
    py hil_relay.py --port COM17                     # listen on TCP 5555, FPGA on COM17 @ 921600
    py hil_relay.py --port COM17 --baud 1000000 --listen 0.0.0.0:6000
    py hil_relay.py --no-fpga                        # test the network path without the board

Reply envelope, relay -> laptop (little-endian, 14-byte header + payload):
    magic 'RH' | type u8 (1 = telemetry, 2 = message) | reserved u8 | length u16 |
    uart_ms f32 (time ser.write() took for that frame) |
    fpga_ms f32 (ser.write() returned -> telemetry fully received) | payload
For type 1 the payload is the raw 14-byte telemetry packet (CRC already checked by the relay).

Only Python 3.8+ and pyserial are needed. Windows asks once whether Python may accept network
connections: allow it (on a "Public" network, e.g. eduroam, allow Public too, or see the README).
"""
import argparse
import socket
import struct
import sys
import threading
import time

try:
    import serial
except ImportError:
    serial = None

SYNC_TX = b"\xAA\x55"
SYNC_RX = b"\xCC\x77"
TELEM_SIZE = 14
ENV_FMT = "<2sBBHff"
ENV_SIZE = struct.calcsize(ENV_FMT)            # 14


def crc8_smbus(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def envelope(kind, payload, uart_ms=0.0, fpga_ms=0.0):
    return struct.pack(ENV_FMT, b"RH", kind, 0, len(payload), uart_ms, fpga_ms) + payload


class FakeFPGA:
    """--no-fpga: answers every frame itself (speed 0, no lock) after the time the UART would take."""

    def __init__(self, baud):
        self.baud = baud
        self.replies = []
        self.cv = threading.Condition()
        self.out_waiting = 0

    def write(self, pkt):
        time.sleep(len(pkt) * 10 / self.baud)
        fid = struct.unpack_from("<H", pkt, 4)[0]
        ok = crc8_smbus(pkt[2:-1]) == pkt[-1]
        body = struct.pack("<HhHHHB", fid, 0, 0, 0, 0, 0x00 if ok else 0x02)
        with self.cv:
            self.replies.append(SYNC_RX + body + bytes([crc8_smbus(body)]))
            self.cv.notify()
        return len(pkt)

    def read(self, n):
        with self.cv:
            if not self.replies:
                self.cv.wait(0.05)
            return self.replies.pop(0) if self.replies else b""

    def reset_input_buffer(self):
        with self.cv:
            self.replies.clear()

    def close(self):
        pass


class Relay:
    def __init__(self, ser, conn, verbose):
        self.ser, self.conn, self.verbose = ser, conn, verbose
        self.write_done = {}                    # frame_id -> (perf time write returned, uart_ms)
        self.lock = threading.Lock()
        self.alive = True
        self.stats = dict(frames=0, bytes=0, replies=0, bad_rx=0, bad_tx_crc=0, unmatched=0)

    def send(self, data):
        with self.lock:
            self.conn.sendall(data)

    # laptop -> FPGA ---------------------------------------------------------------
    def net_to_serial(self):
        buf = bytearray()
        try:
            while self.alive:
                chunk = self.conn.recv(65536)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    i = buf.find(SYNC_TX)
                    if i < 0:
                        del buf[:-1]
                        break
                    del buf[:i]
                    if len(buf) < 12:
                        break
                    n = struct.unpack_from("<H", buf, 6)[0]
                    total = 12 + 2 * n + 1
                    if len(buf) < total:
                        break
                    pkt = bytes(buf[:total])
                    del buf[:total]
                    if crc8_smbus(pkt[2:-1]) != pkt[-1]:
                        self.stats["bad_tx_crc"] += 1   # forwarded anyway: the FPGA must flag it
                    fid = struct.unpack_from("<H", pkt, 4)[0]
                    t0 = time.perf_counter()
                    self.ser.write(pkt)                 # no flush(): pyserial on Windows polls every 50 ms
                    t1 = time.perf_counter()
                    self.write_done[fid] = (t1, (t1 - t0) * 1e3)
                    self.stats["frames"] += 1
                    self.stats["bytes"] += total
                    if self.verbose:
                        print(f"  tx frame {fid:5d}  {total} B  write {(t1 - t0) * 1e3:6.1f} ms")
        except OSError:
            pass
        self.alive = False

    # FPGA -> laptop ---------------------------------------------------------------
    def serial_to_net(self):
        buf = bytearray()
        while self.alive:
            try:
                chunk = self.ser.read(256)
            except Exception as exc:
                self.send(envelope(2, f"serial read failed: {exc}".encode()))
                break
            if not chunk:
                continue
            t_rx = time.perf_counter()
            buf.extend(chunk)
            while len(buf) >= TELEM_SIZE:
                i = buf.find(SYNC_RX)
                if i < 0:
                    del buf[:-1]
                    break
                del buf[:i]
                if len(buf) < TELEM_SIZE:
                    break
                pkt = bytes(buf[:TELEM_SIZE])
                if crc8_smbus(pkt[2:13]) != pkt[13]:
                    self.stats["bad_rx"] += 1
                    del buf[:2]
                    continue
                del buf[:TELEM_SIZE]
                fid = struct.unpack_from("<H", pkt, 2)[0]
                t_done, uart_ms = self.write_done.pop(fid, (None, 0.0))
                if t_done is None:
                    self.stats["unmatched"] += 1
                fpga_ms = (t_rx - t_done) * 1e3 if t_done else -1.0
                self.stats["replies"] += 1
                try:
                    self.send(envelope(1, pkt, uart_ms, fpga_ms))
                except OSError:
                    self.alive = False
                    break


def local_ips():
    ips = set()
    try:
        ips.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except OSError:
        pass
    try:                                         # address of the default route
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)   # show progress even when output is piped
    except AttributeError:
        pass
    ap = argparse.ArgumentParser(description="TCP <-> UART relay for the radar HIL bench")
    ap.add_argument("--port", help="FPGA COM port, e.g. COM17")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--listen", default="0.0.0.0:5555", help="address:port to listen on")
    ap.add_argument("--no-fpga", action="store_true", help="answer frames locally (network test)")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every frame")
    args = ap.parse_args()

    if args.no_fpga:
        ser = FakeFPGA(args.baud)
        print(f"no FPGA: frames are answered locally after {args.baud} baud wire time")
    else:
        if serial is None:
            sys.exit("pyserial missing: py -m pip install pyserial")
        if not args.port:
            sys.exit("give the FPGA port with --port (Device Manager -> Ports, e.g. COM17)")
        ser = serial.Serial(args.port, args.baud, timeout=0.02, write_timeout=5)
        try:
            ser.set_buffer_size(rx_size=16384, tx_size=131072)   # Windows: room for 51 kB frames
        except (AttributeError, ValueError, serial.SerialException):
            pass
        print(f"FPGA on {args.port} @ {args.baud} baud 8N1")

    host, port = args.listen.rsplit(":", 1)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, int(port)))
    srv.listen(1)
    print(f"listening on TCP {port}; connect the laptop to one of: {', '.join(local_ips()) or host}")

    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)   # no Nagle delay on 28-byte replies
        print(f"laptop connected from {addr[0]}:{addr[1]}")
        ser.reset_input_buffer()
        relay = Relay(ser, conn, args.verbose)
        rx = threading.Thread(target=relay.serial_to_net, daemon=True)
        rx.start()
        t0 = time.perf_counter()
        relay.net_to_serial()
        time.sleep(0.5)                          # let the last replies through
        relay.alive = False
        rx.join(1.0)
        conn.close()
        s, dt = relay.stats, time.perf_counter() - t0
        print(f"laptop disconnected after {dt:.1f} s: {s['frames']} frames ({s['bytes'] / 1e3:.0f} kB) to FPGA, "
              f"{s['replies']} replies; bad CRC from laptop {s['bad_tx_crc']}, corrupt replies {s['bad_rx']}, "
              f"unmatched replies {s['unmatched']}\nwaiting for the next connection (Ctrl+C to quit)")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nbye")
