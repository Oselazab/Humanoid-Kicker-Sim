"""Wi-Fi link to the ESP32 (UDP). The ESP32 stores the moves and plays them itself,
so Wi-Fi delays never touch the servo timing; the laptop only says which move to run.

Protocol (text, one line per datagram):
  laptop -> robot:  "<seq> <CMD> <arg>"        e.g. "17 WALK 4"
                    "<seq> KICK 0 <hip> <knee> <ankle>"  kick with the IK strike pose (mrad)
  robot  -> laptop: "<seq> ACK" when started, "<seq> DONE" when back in READY,
                    "<seq> ERR <why>", "TEL <ms> <q1..q10 rad>" wiper angles at 20 Hz, and
                    "STAT <ms> vbat=<V> tilt=<deg> limp=<0|1> lowbat=<0|1>" once a second.
"""
import socket, time

COMMANDS = {"READY", "WALK", "STEP", "TURN_L", "TURN_R", "NUDGE_L", "NUDGE_R", "KICK", "CELEBRATE", "STOP", "WAIT"}

class EspLink:
    def __init__(self, host="192.168.4.1", port=4210, timeout=20.0):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)
        self.seq = 0
        self.timeout = timeout
        self.joints = None   # last wiper reading (rad)
        self.status = {}     # last STAT line: vbat, tilt, limp, lowbat

    def _recv(self):
        try:
            data, _ = self.sock.recvfrom(512)
        except socket.timeout:
            return None
        line = data.decode(errors="ignore").strip()
        if line.startswith("TEL "):
            parts = line.split()
            self.joints = [float(v) for v in parts[2:]]
            return None
        if line.startswith("STAT "):
            for kv in line.split()[2:]:
                k, _, v = kv.partition("=")
                try:
                    self.status[k] = float(v)
                except ValueError:
                    pass
            return None
        return line

    def send(self, cmd, arg=0, while_waiting=None, extra=()):
        """Run one move and block until the robot reports DONE. while_waiting() is called
        repeatedly meanwhile (the laptop keeps watching the camera, e.g. for a goal).
        extra: more integers after the argument (the KICK strike pose in mrad)."""
        assert cmd in COMMANDS, cmd
        if cmd == "WAIT":
            time.sleep(0.3); return True
        self.seq += 1
        msg = " ".join([str(self.seq), cmd, str(int(arg))] + [str(int(v)) for v in extra]).encode()
        acked, t_end = False, time.time() + self.timeout
        next_tx = 0.0
        while time.time() < t_end:
            if not acked and time.time() >= next_tx:          # UDP can drop packets: resend until ACK
                self.sock.sendto(msg, self.addr); next_tx = time.time() + 0.3
            if while_waiting:
                while_waiting()
            line = self._recv()
            if not line:
                continue
            seq, _, rest = line.partition(" ")
            if seq != str(self.seq):
                continue
            if rest == "ACK":
                acked = True
            elif rest == "DONE":
                return True
            elif rest.startswith("ERR"):
                raise RuntimeError(rest)
        raise TimeoutError(f"no DONE for {cmd} {arg}")
