"""
robot_core.py - ctypes wrapper for the whole robot core (core_api.h): odometry, state machine,
PC commands, cascade - the same C code as robotCoreStep() on the STM32.
The pitch angle is an input ("pitch" [deg]): the core does not estimate it yet (on the robot it comes
from the Kalman filter in mpu6050.c), so the caller passes the true angle or its own filter output.

Build first: make -C sil lib

    core = RobotCore()                     # firmware defaults (robot_config.h)
    out = core.step(inp)                   # inp: CoreApiInput fields as a dict, out: dict
    core.pc_command(PC_CMD_SET_TARGET, PC_PARAM_TARGET_POS, 0.3)       # queued for the next step
    frame = core.telemetry()               # telemetry frame bytes, parse with telemetry_frame.parse_frame()

EspStub answers the STM commands like the ESP state machine (handshake, SET_VAL, STOP, CLR_FLT),
without motors or protections
"""
import ctypes as C
import os
import sys

_API_VERSION = 1  # CORE_API_VERSION in core_api.h

# motor_frames.h / pc_command.h / robot_sm.h
CMD_HELLO_MOTOR, CMD_HELLO_MASTER, CMD_START_INIT, CMD_INIT = 0xFA, 0xAF, 0xDD, 0x01
CMD_START, CMD_SET_VAL, CMD_STOP, CMD_CLR_FLT, CMD_ERROR = 0x10, 0x11, 0x20, 0x50, 0x60
PC_CMD_HEARTBEAT, PC_CMD_HALT, PC_CMD_SET_PARAM, PC_CMD_SET_TARGET = 0x01, 0x02, 0x10, 0x20   # HALT: was STOP
PC_CMD_START, PC_CMD_STOP, PC_CMD_CLEAR_FAULT, PC_CMD_VEL_LIN, PC_CMD_VEL_ANG = 0x03, 0x04, 0x05, 0x30, 0x31
PC_PARAM_TARGET_YAW = 0x41
PC_PARAM_TARGET_POS = 0x43
STATES = ["STANDBY", "CONNECT", "INIT", "BALANCING", "FALLEN", "ERROR", "STOP"]


class PidParams(C.Structure):
    _fields_ = [(n, C.c_float) for n in ("kp", "ki", "kd", "max_out", "max_i")]


class CascadeParams(C.Structure):
    """Mirror of CascadeParams_t."""
    _fields_ = [("pos", PidParams), ("vel", PidParams), ("pitch", PidParams), ("yaw", PidParams), ("vel_i_gate", C.c_float)]


class PidOnlyParams(C.Structure):
    """Mirror of PidOnlyParams_t."""
    _fields_ = [("pitch", PidParams)]


class RobotParams(C.Structure):
    """Mirror of RobotParams_t (robot_params.h), same order and types; size checked at load."""
    _fields_ = [("cascade", CascadeParams), ("pid", PidOnlyParams),
                ("wheel_radius", C.c_float), ("wheel_base", C.c_float),
                ("imu_angle_offset", C.c_float), ("wheel_vel_lpf_tf", C.c_float),
                ("target_angle", C.c_float), ("start_angle", C.c_float), ("max_angle", C.c_float),
                ("max_velocity", C.c_float), ("max_pos_step", C.c_float), ("max_yaw_step", C.c_float),
                ("max_cmd_vel", C.c_float), ("max_cmd_yaw_rate", C.c_float),
                ("upright_ticks", C.c_uint16), ("stop_ack_ticks", C.c_uint16), ("sat_ticks", C.c_uint16),
                ("sat_current", C.c_float),
                ("motor_fb_timeout_us", C.c_uint32), ("imu_err_limit", C.c_uint8),
                ("pc_timeout_ticks", C.c_uint16)]


_IN = [("pitch", "f"), ("ax", "f"), ("ay", "f"), ("az", "f"), ("gx", "f"), ("gy", "f"), ("gz", "f"), ("imu_ok", "i"),
       ("fb_status", "i"), ("fb_error", "i"), ("fb_rx_seq", "i"), ("fb_tx_seq", "i"),
       ("left_pos", "f"), ("right_pos", "f"), ("left_vel", "f"), ("right_vel", "f"), ("left_A", "f"), ("right_A", "f"),
       ("fb_age_us", "i"), ("rtt_us", "i"), ("cmd_seq", "i"), ("button", "i"), ("time_ms", "i")]
_OUT = [("send_motor_cmd", "i"), ("motor_cmd", "i"), ("value1", "f"), ("value2", "f"), ("state", "i"),
        ("pitch", "f"), ("pitch_rate", "f"), ("position", "f"), ("velocity", "f"), ("yaw", "f"),
        ("target_position", "f"), ("out_l", "f"), ("out_r", "f"), ("pitch_setpoint", "f"), ("i_velocity", "f")]
_T = {"f": C.c_float, "i": C.c_int32}


class CoreApiInput(C.Structure):
    _fields_ = [(n, _T[t]) for n, t in _IN]


class CoreApiOutput(C.Structure):
    _fields_ = [(n, _T[t]) for n, t in _OUT]


def _load(path=None):
    if path is None:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libcontrol_core.so")
    lib = C.CDLL(path)
    lib.core_api_version.restype = C.c_int
    if lib.core_api_version() != _API_VERSION:
        raise RuntimeError(f"core API {lib.core_api_version()} != {_API_VERSION}: rebuild with make -C sil lib")
    sizes = [C.c_int() for _ in range(4)]
    lib.core_struct_sizes(*[C.byref(s) for s in sizes])
    mine = [C.sizeof(CoreApiInput), C.sizeof(CoreApiOutput), C.sizeof(RobotParams), sizes[3].value]
    if [s.value for s in sizes] != mine:
        raise RuntimeError(f"struct sizes C {[s.value for s in sizes]} != Python {mine}: update robot_core.py")
    lib.core_params_default.argtypes = [C.POINTER(RobotParams)]
    lib.core_create.restype = C.c_void_p
    lib.core_create.argtypes = [C.POINTER(RobotParams)]
    lib.core_destroy.argtypes = [C.c_void_p]
    lib.core_pc_command.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_float]
    lib.core_step.argtypes = [C.c_void_p, C.POINTER(CoreApiInput), C.POINTER(CoreApiOutput)]
    lib.core_pack_telemetry.argtypes = [C.c_void_p, C.c_char_p]
    lib.core_replay_enter_balancing.argtypes = [C.c_void_p]
    return lib


def params_default(lib_path=None) -> RobotParams:
    p = RobotParams()
    _load(lib_path).core_params_default(C.byref(p))
    return p


class RobotCore:
    """One instance of the STM32 core. Inputs and outputs as dicts with the CoreApiInput/Output names."""

    def __init__(self, params: RobotParams | None = None, lib_path=None):
        self._lib = _load(lib_path)
        self._in, self._out = CoreApiInput(), CoreApiOutput()
        self._h = self._lib.core_create(C.byref(params) if params is not None else None)
        if not self._h:
            raise MemoryError("core_create failed")
        n = C.c_int()
        self._lib.core_struct_sizes(None, None, None, C.byref(n))
        self._buf = C.create_string_buffer(n.value)   # telemetry frame size, from the C struct


    def _fill(self, d: dict):
        for n, _ in _IN:
            setattr(self._in, n, d.get(n, 0))

    def pc_command(self, kind: int, param_id: int = 0, value: float = 0.0) -> bool:
        return bool(self._lib.core_pc_command(self._h, kind, param_id, value))

    def step(self, inp: dict) -> dict:
        self._fill(inp)
        self._lib.core_step(self._h, C.byref(self._in), C.byref(self._out))
        return {n: getattr(self._out, n) for n, _ in _OUT}

    def replay_enter_balancing(self):
        self._lib.core_replay_enter_balancing(self._h)

    def telemetry(self) -> bytes:
        self._lib.core_pack_telemetry(self._h, self._buf)
        return self._buf.raw

    def close(self):
        if getattr(self, "_h", None):
            self._lib.core_destroy(self._h)
            self._h = None

    def __del__(self):
        self.close()


class EspStub:
    """Answers like the ESP state machine (motor_driver.ino) without motors: the status the STM waits for.
    Feedback is returned every cycle (on the robot only after a received frame, which here is every cycle)."""

    def __init__(self):
        self.state, self.status, self.tx_seq, self.rx_seq = "STANDBY", 0, 0, 0
        self.target = (0.0, 0.0)

    def command(self, cmd: int, v1: float, v2: float, seq: int):
        self.rx_seq = seq
        if cmd == CMD_START_INIT:
            self.state, self.status = "CONNECT", CMD_START_INIT
        elif self.state == "CONNECT" and cmd == CMD_HELLO_MASTER:
            self.state = "INIT"
        elif self.state == "INIT" and cmd == CMD_INIT:
            self.state, self.status = "RUN", CMD_START
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF   # send_status(CMD_START)
        elif self.state == "RUN" and cmd == CMD_SET_VAL:
            self.status, self.target = CMD_SET_VAL, (v1, v2)
        elif cmd == CMD_STOP:
            self.state, self.status, self.target = "STANDBY", CMD_STOP, (0.0, 0.0)
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF   # the STOP ack is one frame
        elif cmd == CMD_CLR_FLT:
            self.state, self.status = "STANDBY", CMD_CLR_FLT
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF

    def feedback_status(self) -> int:
        """Status of the newest ESP frame the STM has. In STANDBY and INIT the ESP sends nothing new
        (motor_driver.ino: feedback only outside STANDBY/INIT, plus the acks), so tx_seq stays."""
        if self.state == "CONNECT" and self.status == CMD_START_INIT:
            self.status = CMD_HELLO_MOTOR        # START_INIT acked once, then HELLO until HELLO_MASTER
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF
            return CMD_START_INIT
        if self.state in ("CONNECT", "RUN"):
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF
        return self.status


if __name__ == "__main__":
    p = params_default()
    print(f"defaults: pitch kp {p.cascade.pitch.kp:.2f} kd {p.cascade.pitch.kd:.3f}, max_angle {p.max_angle}, "
          f"sat_current {p.sat_current}, imu_err_limit {p.imu_err_limit}, sizes ok")

    # Smoke run: handshake with EspStub up to BALANCING, 1 deg of tilt, then a fall
    core, esp = RobotCore(), EspStub()
    inp = {"pitch": 0.0, "az": -1.0, "imu_ok": 1, "fb_age_us": 1000}
    out, cmd_seq, t_bal = {}, 0, None
    for k in range(600):
        inp.update(fb_status=esp.feedback_status(), fb_tx_seq=esp.tx_seq, fb_rx_seq=esp.rx_seq, cmd_seq=cmd_seq,
                   button=1 if k == 10 else 0, time_ms=5 * k)
        if t_bal is not None:
            inp["pitch"] = 1.0 if k < t_bal + 100 else 50.0
        out = core.step(inp)
        if out["send_motor_cmd"]:
            cmd_seq = (cmd_seq + 1) & 0xFFFF
            esp.command(out["motor_cmd"], out["value1"], out["value2"], cmd_seq)
        if t_bal is None and STATES[out["state"]] == "BALANCING":
            t_bal = k
            print(f"BALANCING after {k} cycles ({5 * k} ms)")
        elif t_bal is not None and k == t_bal + 50:
            print(f"pitch 1 deg -> out_l {out['out_l']:.3f} A, out_r {out['out_r']:.3f} A")
    print(f"final state {STATES[out['state']]} (after pitch 50 deg), telemetry frame {len(core.telemetry())} B")
