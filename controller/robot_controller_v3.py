#!/usr/bin/env python3
"""
ESP32 Robot Car v3 — Python UDP Controller
===========================================
pip install pygame

Usage:
    python robot_controller_v3.py --ip 192.168.X.X

STICK MAPPING (matches v3 firmware)
─────────────────────────────────────
  RIGHT stick Y  → Throttle (byte[4])
  RIGHT stick X  → Drift assist (byte[3])
  LEFT  stick X  → Steering (byte[1])
  LEFT  stick Y  → Spin control (byte[2])

BUTTONS (Xbox layout)
──────────────────────
  A(0)   Normal      B(1)   Sport
  X(2)   Drift       Y(3)   Turbo
  LB(4)  Spin left   RB(5)  Spin right
  Start(7) Boost     Back(6) Path rec/replay

D-PAD
──────
  Up    → Circle macro
  Left  → Square macro
  Down  → Triangle macro
  Right → Autonomous demo toggle

KEYBOARD FALLBACK
──────────────────
  W/S   → throttle    A/D  → steer
  Q/E   → spin CCW/CW (simulate LY)
  1–5   → drive mode  ESC  → quit
"""

import argparse, socket, sys, time
try:
    import pygame
except ImportError:
    sys.exit("ERROR: pip install pygame")

UDP_PORT      = 5005
MAGIC         = 0xAA
SEND_HZ       = 60
INTERVAL      = 1.0 / SEND_HZ

# Button bitmask — must match firmware
BTN_A     = 0x01
BTN_B     = 0x02
BTN_X     = 0x04
BTN_Y     = 0x08
BTN_LB    = 0x10
BTN_RB    = 0x20
BTN_START = 0x40
BTN_BACK  = 0x80

# D-pad in mode-byte upper nibble
DPAD_UP    = 0x01
DPAD_LEFT  = 0x02
DPAD_DOWN  = 0x04
DPAD_RIGHT = 0x08

MODES = {0:"NORMAL",1:"SPORT",2:"DRIFT",3:"TURBO",4:"HYBRID"}


def axis_byte(v: float) -> int:
    return max(0, min(255, int((v + 1.0) * 127.5)))


def build_packet(lx, ly, rx, ry, buttons, drive_mode, dpad) -> bytes:
    b = bytearray(8)
    b[0] = MAGIC
    b[1] = axis_byte(lx)   # LX steering
    b[2] = axis_byte(ly)   # LY spin
    b[3] = axis_byte(rx)   # RX drift assist
    b[4] = axis_byte(ry)   # RY throttle
    b[5] = buttons & 0xFF
    b[6] = (drive_mode & 0x0F) | ((dpad & 0x0F) << 4)
    chk  = 0
    for i in range(7): chk ^= b[i]
    b[7] = chk
    return bytes(b)


def dz(v, d=0.08):
    return 0.0 if abs(v) < d else v


class Controller:
    def __init__(self, ip, port):
        self.ip, self.port = ip, port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.running = True

        # Axes
        self.lx = self.ly = self.rx = self.ry = 0.0

        # State
        self.buttons    = 0
        self.drive_mode = 0
        self.dpad       = 0

        # Keyboard
        self.kb = dict(fwd=False, bwd=False, sl=False, sr=False,
                       qcw=False, eccw=False)

        # Stats
        self.pkts = 0
        self.t_stats = time.monotonic()

    def send(self):
        pkt = build_packet(self.lx, self.ly, self.rx, self.ry,
                           self.buttons, self.drive_mode, self.dpad)
        try: self.sock.sendto(pkt, (self.ip, self.port))
        except OSError: pass
        self.pkts += 1

    def stats(self):
        now = time.monotonic()
        if now - self.t_stats < 1.0: return
        pps = self.pkts / (now - self.t_stats)
        print(f"PPS:{pps:.0f}  LX:{self.lx:+.2f}  LY:{self.ly:+.2f}"
              f"  RX:{self.rx:+.2f}  RY:{self.ry:+.2f}"
              f"  BTN:{self.buttons:08b}  DPAD:{self.dpad:04b}"
              f"  Mode:{MODES.get(self.drive_mode,'?')}")
        self.pkts = 0; self.t_stats = now

    def kb_axes(self):
        self.ry  = (1.0 if self.kb['fwd']  else 0.0) - (1.0 if self.kb['bwd'] else 0.0)
        self.lx  = (1.0 if self.kb['sr']   else 0.0) - (1.0 if self.kb['sl']  else 0.0)
        self.ly  = (1.0 if self.kb['qcw']  else 0.0) - (1.0 if self.kb['eccw'] else 0.0)
        self.rx  = 0.0

    def run(self):
        pygame.init()
        screen = pygame.display.set_mode((560, 280))
        pygame.display.set_caption("ESP32 Robot v3")
        clock = pygame.time.Clock()
        try:
            fM = pygame.font.SysFont("monospace", 15)
            fS = pygame.font.SysFont("monospace", 13)
        except Exception:
            fM = fS = pygame.font.Font(None, 16)

        joy = None
        if pygame.joystick.get_count():
            joy = pygame.joystick.Joystick(0); joy.init()
            print(f"[Gamepad] {joy.get_name()}")
        else:
            print("[Gamepad] None — keyboard: W/S throttle  A/D steer  Q/E spin")

        t_send = time.monotonic()

        while self.running:
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT: self.running = False

                elif ev.type == pygame.KEYDOWN:
                    k = ev.key
                    if   k == pygame.K_ESCAPE:  self.running = False
                    elif k == pygame.K_w:       self.kb['fwd']  = True
                    elif k == pygame.K_s:       self.kb['bwd']  = True
                    elif k == pygame.K_a:       self.kb['sl']   = True
                    elif k == pygame.K_d:       self.kb['sr']   = True
                    elif k == pygame.K_q:       self.kb['qcw']  = True
                    elif k == pygame.K_e:       self.kb['eccw'] = True
                    elif k == pygame.K_1:       self.drive_mode = 0
                    elif k == pygame.K_2:       self.drive_mode = 1
                    elif k == pygame.K_3:       self.drive_mode = 2
                    elif k == pygame.K_4:       self.drive_mode = 3
                    elif k == pygame.K_5:       self.drive_mode = 4

                elif ev.type == pygame.KEYUP:
                    k = ev.key
                    if   k == pygame.K_w:  self.kb['fwd']  = False
                    elif k == pygame.K_s:  self.kb['bwd']  = False
                    elif k == pygame.K_a:  self.kb['sl']   = False
                    elif k == pygame.K_d:  self.kb['sr']   = False
                    elif k == pygame.K_q:  self.kb['qcw']  = False
                    elif k == pygame.K_e:  self.kb['eccw'] = False

                elif ev.type == pygame.JOYBUTTONDOWN and joy:
                    b = ev.button
                    if   b == 0: self.buttons |= BTN_A;  self.drive_mode = 0
                    elif b == 1: self.buttons |= BTN_B;  self.drive_mode = 1
                    elif b == 2: self.buttons |= BTN_X;  self.drive_mode = 2
                    elif b == 3: self.buttons |= BTN_Y;  self.drive_mode = 3
                    elif b == 4: self.buttons |= BTN_LB
                    elif b == 5: self.buttons |= BTN_RB
                    elif b == 7: self.buttons |= BTN_START
                    elif b == 6: self.buttons |= BTN_BACK
                    elif b == 9: self.running = False

                elif ev.type == pygame.JOYBUTTONUP and joy:
                    b = ev.button
                    if   b == 0: self.buttons &= ~BTN_A
                    elif b == 1: self.buttons &= ~BTN_B
                    elif b == 2: self.buttons &= ~BTN_X
                    elif b == 3: self.buttons &= ~BTN_Y
                    elif b == 4: self.buttons &= ~BTN_LB
                    elif b == 5: self.buttons &= ~BTN_RB
                    elif b == 7: self.buttons &= ~BTN_START
                    elif b == 6: self.buttons &= ~BTN_BACK

                elif ev.type == pygame.JOYHATMOTION and joy:
                    hx, hy = ev.value
                    self.dpad = 0
                    if   hy ==  1: self.dpad = DPAD_UP
                    elif hx == -1: self.dpad = DPAD_LEFT
                    elif hy == -1: self.dpad = DPAD_DOWN
                    elif hx ==  1: self.dpad = DPAD_RIGHT

            # Axes
            if joy:
                self.lx = dz( joy.get_axis(0))    # left  X → steer
                self.ly = dz(-joy.get_axis(1))    # left  Y → spin (inverted)
                self.rx = dz( joy.get_axis(3))    # right X → drift
                self.ry = dz(-joy.get_axis(4))    # right Y → throttle (inverted)
            else:
                self.kb_axes()

            now = time.monotonic()
            if now - t_send >= INTERVAL:
                self.send(); t_send = now; self.stats()

            # HUD
            screen.fill((12,12,16))
            mc = {0:(100,220,100),1:(80,160,255),2:(255,140,50),
                  3:(255,60,60),4:(180,100,255)}.get(self.drive_mode,(200,200,200))
            rows = [
                ("ESP32 Robot Car Controller v3",      (120,200,255), fM),
                (f"Target : {self.ip}:{self.port}",    (180,180,190), fS),
                (f"Mode   : {MODES.get(self.drive_mode,'?')}",   mc,  fM),
                (f"RY(thr): {self.ry:+.3f}   LX(str): {self.lx:+.3f}", (200,200,200), fS),
                (f"RX(drft):{self.rx:+.3f}   LY(spn): {self.ly:+.3f}", (200,200,200), fS),
                (f"Buttons: {self.buttons:08b}   D-pad: {self.dpad:04b}", (200,200,200), fS),
                ("", (0,0,0), fS),
                ("W/S throttle  A/D steer  Q/E spin  1-5 mode  ESC quit", (255,200,80), fS),
                ("A/B/X/Y mode  LB/RB spin  Start boost  Back path", (255,200,80), fS),
            ]
            y = 14
            for txt, col, f in rows:
                screen.blit(f.render(txt, True, col), (16, y)); y += 26
            pygame.display.flip()
            clock.tick(120)

        pygame.quit(); self.sock.close()
        print("[Controller] Stopped")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ip", required=True, help="ESP32 IP from Serial Monitor")
    p.add_argument("--port", type=int, default=UDP_PORT)
    a = p.parse_args()
    print(f"[v3 Controller] → {a.ip}:{a.port}  {SEND_HZ} Hz")
    Controller(a.ip, a.port).run()

if __name__ == "__main__":
    main()
