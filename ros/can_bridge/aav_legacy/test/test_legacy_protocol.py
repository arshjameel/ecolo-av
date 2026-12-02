import importlib.util
import json
from pathlib import Path
import struct

from aav_legacy import legacy_protocol as lp
from aav_legacy.legacy_protocol import (
    crc8, encoder_counts, EncoderSpeed, FRAME_V2_LEN, FrameV2, LegacyMapping, metres_per_count,
    MODE_COMPUTER, MODE_STOPPED, pack_frame, pack_frame_v2, pack_uplink, stop_command,
    SWITCH_NONE, SWITCH_RC_VIA_ROS, to_legacy, unpack_frame, unpack_frame_v2, unpack_uplink,
    Uplink, UPLINK_LEN, UPLINK_V2_LEN, UplinkParser)
import pytest

ROOT = Path(__file__).resolve().parents[4]
# The wheel encoder's packet, as the Pico 2's Rust (crate wheel-encoder) checks it too.
ENCODER_VECTORS = ROOT / 'firmware/udp/wheel_encoder_vectors.txt'

M = LegacyMapping(max_steering_angle=0.5, full_throttle_speed=3.0)


def test_frame_layout_and_checksum():
    frame = pack_frame(0.5, -0.25, 0.0)
    assert len(frame) == 13
    assert frame[12] == sum(frame[:12]) & 0xFF
    assert unpack_frame(frame) == pytest.approx((0.5, -0.25, 0.0))


def test_values_are_clamped():
    assert unpack_frame(pack_frame(2.0, -3.0, 9.0)) == pytest.approx((1.0, -1.0, 1.0))


def test_bad_checksum_is_rejected():
    frame = bytearray(pack_frame(0.1, 0.2, 0.0))
    frame[0] ^= 1
    with pytest.raises(ValueError):
        unpack_frame(bytes(frame))


def test_driving_maps_to_open_loop_throttle():
    s, v, a = to_legacy(1.5, 0.25, M)
    assert (s, v, a) == pytest.approx((0.5, 0.5, 0.0))


def test_standing_still_holds_the_brake():
    s, v, a = to_legacy(0.0, 0.0, M)
    assert v == 0.0 and a < -0.05


def test_creep_is_not_lost_in_the_firmware_deadband():
    _, v, _ = to_legacy(0.06, 0.0, M)
    assert v >= 0.03


def test_stale_stop_brakes_fully():
    _, v, a = stop_command(M)
    assert v == 0.0 and a == -1.0


def test_encoder_packet():
    assert encoder_counts((-3).to_bytes(4, 'big', signed=True)) == -3
    with pytest.raises(ValueError):
        encoder_counts(b'\x00\x01')


def test_encoder_packet_matches_the_rust_firmware():
    lines = [line.split() for line in ENCODER_VECTORS.read_text().splitlines()
             if line.strip() and not line.startswith('#')]
    assert len(lines) >= 10
    for spokes, packet in lines:
        assert encoder_counts(bytes.fromhex(packet)) == int(spokes)


def test_metres_per_count():
    assert metres_per_count(0.30, 8) == pytest.approx(0.1178, abs=1e-4)


def jrk_target(s):
    """Return the ESP32's steering Jrk target for a frame value (ros2_handler.cpp:35-38)."""
    return 1950 + s * 1950 if s <= 0 else 1950 + s * (3500 - 1950)


def test_steering_has_the_same_gain_both_ways():
    m = LegacyMapping(max_steering_angle=0.5, steering_sign=-1.0)
    for angle in (0.1, 0.25, 0.5):
        left = jrk_target(to_legacy(1.0, angle, m)[0])
        right = jrk_target(to_legacy(1.0, -angle, m)[0])
        assert 1950 - left == pytest.approx(right - 1950)
    assert jrk_target(to_legacy(1.0, 0.5, m)[0]) == pytest.approx(400)
    assert jrk_target(to_legacy(1.0, -0.5, m)[0]) == pytest.approx(3500)


def feed(enc, start, end, counts=1):
    """Send one packet every 0.1 s from `start` up to `end`, like the Pico."""
    t = start
    while t < end - 1e-9:
        enc.add(t, counts)
        t += 0.1


def test_encoder_speed_from_steady_packets():
    enc = EncoderSpeed(metres_per_count=0.1, window=0.5, timeout=0.3)
    feed(enc, 0.0, 2.0, counts=2)
    assert enc.speed(1.95) == pytest.approx(2.0, rel=0.25)   # 2 counts * 0.1 m / 0.1 s


def test_parked_car_reads_zero():
    enc = EncoderSpeed(metres_per_count=0.1)
    feed(enc, 0.0, 1.0, counts=0)
    assert enc.speed(0.95) == 0.0


def test_silent_encoder_reads_nothing():
    enc = EncoderSpeed(metres_per_count=0.1, window=0.5, timeout=0.3)
    assert enc.speed(0.0) is None
    feed(enc, 0.0, 1.0, counts=2)
    assert enc.speed(1.5) is None           # 0.6 s since the last packet
    feed(enc, 2.0, 2.3, counts=2)
    assert enc.speed(2.25) is None          # back, but not a full window yet
    feed(enc, 2.3, 2.6, counts=2)
    assert enc.speed(2.55) == pytest.approx(2.0, rel=0.25)


# --- The Rust board's vectors (firmware/spine/crates/legacy-link) ---

ROOT = Path(__file__).resolve().parents[4]
VECTORS = ROOT / 'firmware/spine/crates/legacy-link/vectors.json'
GENERATOR = ROOT / 'firmware/spine/crates/legacy-link/gen_vectors.py'


def load_generator():
    spec = importlib.util.spec_from_file_location('legacy_gen_vectors', GENERATOR)
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    return gen


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_vectors_are_what_this_module_sends():
    """vectors.json holds this module's bytes: rerun gen_vectors.py after changing it."""
    gen = load_generator()
    doc = json.loads(VECTORS.read_text())
    assert [c['bytes'] for c in doc['cases']] == [list(f) for _, _, f in gen.CASES]
    assert doc['stream'] == list(gen.STREAM)


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_vectors_decode_here():
    doc = json.loads(VECTORS.read_text())
    for case in doc['cases']:
        values = unpack_frame(bytes(case['bytes']))
        in_range = all(abs(v) <= 1.0 for v in values)  # False for NaN
        assert in_range == (case['cpp'] is not None), case['name']


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_v2_vectors_are_what_this_module_sends():
    gen = load_generator()
    doc = json.loads(VECTORS.read_text())
    assert [c['bytes'] for c in doc['v2_cases']] == [list(f) for _, _, f, _ in gen.V2_CASES]
    assert doc['v2_stream'] == list(gen.V2_STREAM)


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_v2_vectors_decode_here_as_in_the_firmware():
    doc = json.loads(VECTORS.read_text())
    for case in doc['v2_cases']:
        frame = bytes(case['bytes'])
        if case['error']:
            with pytest.raises(ValueError):
                unpack_frame_v2(frame)
            continue
        f = unpack_frame_v2(frame)
        assert (f.counter, f.armed, f.estop) == (case['counter'], case['armed'],
                                                 case['estop']), case['name']
        in_range = all(abs(v) <= 1.0 for v in (f.steering, f.speed, f.accel))
        assert in_range == (case['cpp'] is not None), case['name']


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_v3_vectors_are_what_this_module_sends_and_reads():
    gen = load_generator()
    doc = json.loads(VECTORS.read_text())
    assert [c['bytes'] for c in doc['v3_cases']] == [list(f) for _, _, f, _ in gen.V3_CASES]
    assert doc['v3_stream'] == list(gen.V3_STREAM)
    for case in doc['v3_cases']:
        frame = bytes(case['bytes'])
        if case['error']:
            with pytest.raises(ValueError):
                lp.unpack_frame_v3(frame)
            continue
        f = lp.unpack_frame_v3(frame)
        assert (f.counter, f.armed, f.estop, f.cal_mode, f.jog_target) == (
            case['counter'], case['armed'], case['estop'], case['cal_mode'],
            case['jog_target']), case['name']
    # Five frames in the mixed stream: v3, v2, v3, v2 (counter 0xA5), v3.
    assert [len(f) for f in doc['v3_stream_frames']] == [20, 17, 20, 17, 20]


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_v4_vectors_are_what_this_module_sends_and_reads():
    gen = load_generator()
    doc = json.loads(VECTORS.read_text())
    assert [c['bytes'] for c in doc['v4_cases']] == [list(f) for _, _, f, _ in gen.V4_CASES]
    for case in doc['v4_cases']:
        frame = bytes(case['bytes'])
        if case['error']:
            with pytest.raises(ValueError):
                lp.unpack_frame_v4(frame)
            continue
        f = lp.unpack_frame_v4(frame)
        assert (f.counter, f.armed, f.estop, f.cal_mode, f.jog_target, f.wheel_speed) == (
            case['counter'], case['armed'], case['estop'], case['cal_mode'],
            case['jog_target'], case['wheel_speed']), case['name']
    speeds = {c['name']: c.get('wheel_speed') for c in doc['v4_cases']}
    assert speeds['v4_stale_speed'] is None and speeds['v4_no_speed_heard'] is None
    assert speeds['v4_drive_fresh_speed'] == pytest.approx(1.2)


def test_v4_layout_is_version_3_and_the_wheel_speed():
    frame = lp.pack_frame_v4(0.1, 0.2, -0.3, 12, True, False, lp.CAL_MODE_JOG, 2048,
                             wheel_speed=1.5)
    assert len(frame) == lp.FRAME_V4_LEN == 24
    assert frame[:2] == bytes([0xA5, 4])
    v3 = lp.pack_frame_v3(0.1, 0.2, -0.3, 12, True, False, lp.CAL_MODE_JOG, 2048)
    assert frame[2:19] == v3[2:19]
    assert frame[19:23] == struct.pack('<f', 1.5)
    assert frame[23] == lp.crc8(frame[1:23])
    f = lp.unpack_frame_v4(frame)
    assert (f.counter, f.armed, f.cal_mode, f.jog_target, f.wheel_speed) == (
        12, True, lp.CAL_MODE_JOG, 2048, 1.5)
    unknown = lp.pack_frame_v4(0, 0, -1, 1, False, False)
    assert unknown[19:23] == lp.UNKNOWN_SPEED
    assert lp.unpack_frame_v4(unknown).wheel_speed is None
    for bad in (frame[:-1] + bytes([frame[-1] ^ 1]), frame[:20], v3):
        with pytest.raises(ValueError):
            lp.unpack_frame_v4(bad)
    inf = bytearray(unknown)
    inf[19:23] = struct.pack('<f', float('inf'))
    inf[23] = lp.crc8(bytes(inf[1:23]))
    with pytest.raises(ValueError):
        lp.unpack_frame_v4(bytes(inf))


def test_v3_layout_and_calibration_requests():
    frame = lp.pack_frame_v3(0.0, 0.0, -1.0, 7, False, False, lp.CAL_MODE_JOG, 0x0123)
    assert len(frame) == lp.FRAME_V3_LEN == 20
    assert frame[:2] == bytes([0xA5, 3]) and frame[14:19] == bytes([7, 0, 2, 0x23, 0x01])
    assert frame[19] == crc8(frame[1:19])
    assert lp.unpack_frame_v3(frame).jog_target == 0x123
    # Limp carries no target, whatever is passed; a jog target is clamped to 0..4095.
    assert lp.unpack_frame_v3(lp.pack_frame_v3(0, 0, -1, 1, False, False,
                                               lp.CAL_MODE_LIMP, 999)).jog_target == 0
    assert lp.unpack_frame_v3(lp.pack_frame_v3(0, 0, -1, 1, False, False,
                                               lp.CAL_MODE_JOG, 9999)).jog_target == 4095
    with pytest.raises(ValueError):
        lp.pack_frame_v3(0, 0, -1, 1, False, False, 3)
    # A version 2 decoder turns a version 3 frame down whole.
    with pytest.raises(ValueError):
        unpack_frame_v2(frame[:17])


# --- Version 2 (TODO 50) ---


def test_crc8_is_the_can_frames_crc():
    # CRC-8/SAE-J1850's published check value, as aav.dbc's frames use.
    assert crc8(b'123456789') == 0x4B


def test_v2_layout():
    frame = pack_frame_v2(0.5, -0.25, 0.0, 200, armed=True, estop=False)
    assert len(frame) == FRAME_V2_LEN == 17
    assert frame[:2] == bytes([0xA5, 2])
    assert (frame[14], frame[15]) == (200, 0x01)
    assert frame[16] == crc8(frame[1:16])
    assert unpack_frame_v2(frame) == FrameV2(0.5, -0.25, 0.0, 200, True, False)
    assert pack_frame_v2(0, 0, -1, 0, armed=False, estop=True)[15] == 0x02


def test_v2_clamps_values_and_wraps_the_counter():
    f = unpack_frame_v2(pack_frame_v2(2.0, -3.0, 9.0, 256 + 7, True, False))
    assert (f.steering, f.speed, f.accel, f.counter) == (1.0, -1.0, 1.0, 7)


def test_v2_catches_every_one_and_two_bit_error():
    """CRC-8/SAE-J1850 over these 15 bytes: checked by trying them all."""
    frame = pack_frame_v2(0.2, 0.3, -0.1, 42, True, False)
    bits = range(8, FRAME_V2_LEN * 8)   # after the sync byte
    flipped = [bytearray(frame) for _ in bits]

    def flip(b, bit):
        b[bit // 8] ^= 0x80 >> (bit % 8)

    for b, bit in zip(flipped, bits):
        flip(b, bit)
        with pytest.raises(ValueError):
            unpack_frame_v2(bytes(b))
    for i in bits:
        for j in range(i + 1, FRAME_V2_LEN * 8):
            b = bytearray(frame)
            flip(b, i)
            flip(b, j)
            with pytest.raises(ValueError):
                unpack_frame_v2(bytes(b))


def test_v2_turns_down_a_v1_frame_and_unknown_flags():
    with pytest.raises(ValueError):
        unpack_frame_v2(pack_frame(0.0, 0.5, 0.0) + bytes(4))
    bad = bytearray(pack_frame_v2(0, 0, 0, 1, True, False))
    bad[15] = 0x80
    bad[16] = crc8(bytes(bad[1:16]))
    with pytest.raises(ValueError):
        unpack_frame_v2(bytes(bad))


# --- The uplink, ESP32 -> Motor Pi (TODO 50, 48) ---

def uplink(**changes):
    fields = {'sequence': 3, 'echo': 17, 'mode': MODE_COMPUTER, 'switch': SWITCH_RC_VIA_ROS,
              'armed': True, 'estop': False, 'faults': 0x0100, 'steering': 0.125,
              'brake_position': None, 'throttle_out': 0.25, 'brake_out': 0.0,
              'rc_throttle': 0.5, 'rc_steering': -0.75, 'rc_brake': False}
    fields.update(changes)
    return Uplink(**fields)


def test_uplink_layout():
    frame = pack_uplink(uplink(), version=2)
    assert len(frame) == UPLINK_V2_LEN == 35
    assert frame[:8] == bytes([0xA5, 2, 1, 3, 17, MODE_COMPUTER, SWITCH_RC_VIA_ROS, 0b1101])
    assert frame[8:10] == bytes([0x00, 0x01])
    assert frame[34] == crc8(frame[1:34])
    assert unpack_uplink(frame) == uplink()
    # Unknown: no echo, no positions; NaN on the wire, None here.
    quiet = uplink(echo=None, steering=None, mode=MODE_STOPPED, switch=SWITCH_NONE)
    assert unpack_uplink(pack_uplink(quiet)) == quiet


def test_uplink_version_3_adds_the_counts_and_the_calibration():
    u = uplink(steering_counts=2048, brake_counts=None, calibration=lp.CAL_LIMP)
    frame = pack_uplink(u)
    assert len(frame) == UPLINK_LEN == 40
    assert frame[1] == 3 and frame[7] == 0b0100_1101
    assert frame[34:39] == bytes([0x00, 0x08, 0, 0, lp.CAL_LIMP])
    assert frame[39] == crc8(frame[1:39])
    assert unpack_uplink(frame) == u
    # Counts with their flag clear, a state past 9, or a v3 frame cut to 35: turned down.
    for at, value in ((36, 1), (38, 10)):
        b = bytearray(frame)
        b[at] = value
        b[39] = crc8(bytes(b[1:39]))
        with pytest.raises(ValueError):
            unpack_uplink(bytes(b))
    with pytest.raises(ValueError):
        unpack_uplink(frame[:35])


def test_uplink_parser_reads_both_versions():
    stream = (pack_uplink(uplink(sequence=1), version=2) + b'\xa5\x07'
              + pack_uplink(uplink(sequence=2)) + pack_uplink(uplink(sequence=3), version=2))
    parser = UplinkParser()
    assert [u.sequence for u in parser.feed(stream)] == [1, 2, 3]
    assert parser.bad == 1


def test_uplink_catches_every_one_bit_error():
    """CRC-8 over 38 bytes: every 1-bit error is caught."""
    frame = pack_uplink(uplink())
    for bit in range(8, UPLINK_LEN * 8):
        b = bytearray(frame)
        b[bit // 8] ^= 0x80 >> (bit % 8)
        with pytest.raises(ValueError):
            unpack_uplink(bytes(b))


def test_uplink_parser_finds_frames_after_noise_and_a_bad_frame():
    good = [pack_uplink(uplink(sequence=i)) for i in range(4)]
    bad = bytearray(good[1])
    bad[20] ^= 0x10
    stream = b'\x00\x13' + good[0] + good[1][:10] + bytes(bad) + good[2] + good[3]
    parser = UplinkParser()
    found = []
    for at in range(0, len(stream), 7):     # in pieces, as a serial port gives them
        found += parser.feed(stream[at:at + 7])
    assert [u.sequence for u in found] == [0, 2, 3]
    assert parser.bad >= 1 and parser.skipped >= 2


@pytest.mark.skipif(not VECTORS.exists(), reason='not in a full checkout')
def test_rust_uplink_vectors_are_what_this_module_packs_and_reads():
    gen = load_generator()
    doc = json.loads(VECTORS.read_text())
    cases = doc['uplink_cases']
    good = [c for c in cases if c['error'] is None]
    assert [c['bytes'] for c in good] == (
        [list(pack_uplink(u)) for _, _, u in gen.UPLINK_CASES]
        + [list(pack_uplink(u, version=2)) for _, _, u in gen.UPLINK_V2_CASES])
    for c in good:
        assert unpack_uplink(bytes(c['bytes'])) == Uplink(**c['fields']), c['name']
    for c in cases:
        if c['error']:
            with pytest.raises(ValueError):
                unpack_uplink(bytes(c['bytes']))


def test_from_pedals_any_brake_lands_past_the_firmwares_dead_band():
    from aav_legacy.legacy_protocol import BRAKE_FULL, BRAKE_RELEASED, from_pedals
    m = LegacyMapping()
    _, speed, accel = from_pedals(0.0, 0.0, 0.01, m)
    assert speed == 0.0
    # The firmware's brake: clamp(|accel| x 3500, 400, 3500); past released, and past -0.05.
    assert abs(accel) * BRAKE_FULL > BRAKE_RELEASED and accel < -0.05
    assert from_pedals(0.0, 0.0, 1.0, m)[2] == pytest.approx(-1.0)
    assert from_pedals(0.0, 0.0, 0.5, m)[2] == pytest.approx(-(400 + 0.5 * 3100) / 3500)


def test_from_pedals_throttle_is_the_speed_number_and_never_with_the_brake():
    from aav_legacy.legacy_protocol import from_pedals
    m = LegacyMapping()
    assert from_pedals(0.0, 0.4, 0.0, m)[1:] == (0.4, 0.0)
    # The firmware would ignore 0.02: a creep instead (TODO 285)
    assert from_pedals(0.0, 0.02, 0.0, m)[1:] == (pytest.approx(0.031), 0.0)
    assert from_pedals(0.0, 0.0, 0.0, m)[1:] == (0.0, 0.0)
    assert from_pedals(0.0, 0.4, 0.2, m)[1] == 0.0             # a brake wins


def test_from_pedals_steers_as_to_legacy():
    from aav_legacy.legacy_protocol import from_pedals
    m = LegacyMapping(max_steering_angle=0.5)
    for angle in (-0.5, -0.1, 0.0, 0.2, 0.5):
        assert from_pedals(angle, 0.3, 0.0, m)[0] == to_legacy(1.0, angle, m)[0]
