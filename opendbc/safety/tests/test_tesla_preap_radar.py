#!/usr/bin/env python3
import random
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.preap.teslacan import TeslaCANPreAP
from opendbc.safety import DLC_TO_LEN
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common

PREAP_FLAG_RADAR_EMULATION = 2

AWD_VIN = "5YJSA1E42FF156789"  # character 8 is '4'
JACK_RWD_VIN = "5YJSA1E25FF106153"  # character 8 is '2' (Tesla dual-motor)
OLD_A_RWD_VIN = "5YJSA1H13EFP20460"  # character 8 is '1' (old A daily lock)

F190 = bytes([0x03, 0x22, 0xF1, 0x90, 0x00, 0x00, 0x00, 0x00])
TESTER = bytes([0x02, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
OTHER_DID = bytes([0x03, 0x22, 0xF0, 0x14, 0x00, 0x00, 0x00, 0x00])
SECURITY = bytes([0x02, 0x27, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00])
ROUTINE = bytes([0x04, 0x31, 0x01, 0x0A, 0x03, 0x00, 0x00, 0x00])

CAR_CONFIG = bytes.fromhex("0281555300000000")


def _crc8_1d_table():
  table = []
  for i in range(256):
    crc = i
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    table.append(crc)
  return table


CRC8_1D = _crc8_1d_table()


# Word-level ports of merge-v0.11.2's GTW emulation (before the dual-copy rewrite), the reference for the byte-level C
def _words(dat):
  return int.from_bytes(dat[:4], "little"), int.from_bytes(dat[4:8], "little")


def _bytes(lo, hi, length=8):
  return (lo.to_bytes(4, "little") + hi.to_bytes(4, "little"))[:length]


def old_steering_angle(dat):
  lo, hi = _words(dat)
  if ((lo >> 16) & 0xFF3F) == 0xFF3F:
    lo = (lo & 0x00C0FFFF) | (0x0020 << 16)
    hi = (hi & 0x00FFFFF0) | 0x00000004
    crc = 0xFF
    for v in _bytes(lo, hi, 7):
      crc = CRC8_1D[crc ^ v]
    hi |= (crc ^ 0xFF) << 24
  return _bytes(lo, hi)


def old_esp_control(dat):
  counter = ((_words(dat)[1] & 0xF0) >> 4) & 0x0F
  syn_lo = 0x000C0000 | (counter << 28)
  cksm = (0x38 + 0x0C + (counter << 4)) & 0xFF
  return _bytes(syn_lo, cksm, 5)


def old_wheel_speeds(dat):
  lo, hi = _words(dat)
  ws_counter = hi & 0x0F
  raw_speed = (0xFFF0000 & lo) >> 16
  if raw_speed == 0xFFF:
    speed = 0x1FFF
  else:
    mph_x100 = raw_speed * 5 - 2500
    kph_x100 = int(mph_x100 * 1609 / 1000)  # C truncates toward zero
    speed = 0 if kph_x100 < 0 else (kph_x100 // 4) & 0x1FFF
  ws_lo = (speed | (speed << 13) | (speed << 26)) & 0xFFFFFFFF
  ws_hi = ((speed >> 6) | (speed << 7) | (ws_counter << 20)) & 0x00FFFFFF
  cksm = (0x76 + sum(ws_lo.to_bytes(4, "little")) + sum(ws_hi.to_bytes(3, "little"))) & 0xFF
  return _bytes(ws_lo, ws_hi | (cksm << 24))


class TeslaPreAPRadarBase(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.teslaPreap
  SAFETY_PARAM = PREAP_FLAG_RADAR_EMULATION

  def _sent(self):
    """(addr, bus, data) of each frame the safety sent itself since the last call."""
    n = self.safety.get_sent_msgs_cnt()
    msgs = [self.safety.get_sent_msg(i)[0] for i in range(n)]
    self.safety.clear_sent_msgs()
    return [(m.addr, m.bus, bytes(m.data[0:DLC_TO_LEN[m.data_len_code]])) for m in msgs]

  def _donor(self, vin, use_radar=True, position=0, epas_type=0, fragments=range(3)):
    for fragment in fragments:
      _addr, dat, _bus = TeslaCANPreAP.create_radar_vin_msg(fragment, vin, use_radar, position, epas_type)
      self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x560, 0, dat)))

  def _car_config(self, source=CAR_CONFIG):
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x398, 0, source))
    sent = self._sent()
    return sent[0][2] if sent else None


class TestTeslaPreAPRadarDonor(TeslaPreAPRadarBase):
  def test_gtw_silent_until_vin_stream_complete(self):
    self.assertIsNone(self._car_config())
    self._donor("", fragments=[0])
    self.assertIsNone(self._car_config())
    self._donor("")
    self.assertEqual(self._car_config(), bytes.fromhex("4285555300000010"))

  def test_use_radar_clear_keeps_gtw_silent(self):
    self._donor(AWD_VIN, use_radar=False)
    self.assertIsNone(self._car_config())

  def test_empty_vin_keeps_passthrough(self):
    self._donor("")
    self.assertEqual(self._car_config(), bytes.fromhex("4285555300000010"))
    self.assertEqual(self._car_config(bytes.fromhex("0290555300001700")), bytes.fromhex("4295555300001710"))

  def test_empty_vin_still_applies_position(self):
    self._donor("", position=1)
    self.assertEqual(self._car_config(), bytes.fromhex("4285555310000010"))

  def test_awd_donor_vin_sets_4wd_to_match_vin_char(self):
    self._donor(AWD_VIN, position=1, epas_type=3)
    self.assertEqual(self._car_config(), bytes.fromhex("4a85555310300010"))

  def test_awd_source_config_remains_four_wheel_drive(self):
    self._donor(AWD_VIN)
    self.assertEqual(self._car_config(bytes.fromhex("0a90555300001700")), bytes.fromhex("4a95555300001710"))

  def test_this_car_vin_char2_sets_4wd_matching_tinkla(self):
    # 5YJSA1E25FF106153 char 8 is '2' (Tesla dual-motor encoding). Honest
    # chassis 2WD against that VIN is the 1d/11/14/15 freeze (xwdValidity).
    self._donor(JACK_RWD_VIN)
    self.assertEqual(self._car_config(bytes.fromhex("0290555300001700")), bytes.fromhex("4a95555300001710"))

  def test_rwd_single_motor_vin_preserves_chassis_2wd(self):
    # Old A daily lock: char 8 '1', empty-style 2WD declaration.
    self._donor(OLD_A_RWD_VIN)
    self.assertEqual(self._car_config(bytes.fromhex("0290555300001700")), bytes.fromhex("4295555300001710"))

  def test_donor_vin_replaces_mux_records(self):
    self._donor(AWD_VIN, epas_type=1)
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x405, 0, bytes([0x11, 0, 0, 0, 0, 0, 0, 0])))
    (addr, bus, dat), = self._sent()
    self.assertEqual((addr, bus), (0x2B9, 1))
    self.assertEqual(dat, b"\x11SA1E42F")

  def test_vin_feed_first_record_and_other_records(self):
    # record 0x10 carries VIN chars 0-2 in bytes 5-7; records outside 0x10-0x12 pass through unchanged
    self._donor(AWD_VIN)
    for rec, expected in ((0x10, b"\x10\0\0\0\x005YJ"), (0x0F, b"\x0f1234567"), (0x13, b"\x131234567")):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x405, 0, bytes([rec]) + b"1234567"))
      self.assertEqual(self._sent(), [(0x2B9, 1, expected)], hex(rec))

  def test_zero_vin_is_no_donor(self):
    # a zeroed VIN, like 0.6.6's spaces, means "use this car": chassis 2WD and VIN records stay
    self._donor("\x00" * 17)
    self.assertEqual(self._car_config(bytes.fromhex("0290555300001700")), bytes.fromhex("4295555300001710"))
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x405, 0, b"\x111234567"))
    self.assertEqual(self._sent(), [(0x2B9, 1, b"\x111234567")])

  def test_vin_record_past_two_ignored(self):
    self._donor("", fragments=[0, 1])
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x560, 0, b"\x03AAAAAAA")))
    self.assertIsNone(self._car_config())
    self._donor("", fragments=[2])
    self.assertEqual(self._car_config(), bytes.fromhex("4285555300000010"))

  def test_radar_with_pedal(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, PREAP_FLAG_RADAR_EMULATION | 1)
    self._donor("")
    self.assertEqual(self._car_config(), bytes.fromhex("4285555300000010"))

  def test_car_config_needs_radar_emulation(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, 0)
    self._donor("")
    self.assertIsNone(self._car_config(bytes.fromhex("0290555300001700")))


class TestTeslaPreAPRadarEmulation(TeslaPreAPRadarBase):
  # chassis address on bus 0 -> the addresses sent to the radar on bus 1, in order
  OUTPUTS = {0x45: [0x219], 0x108: [0x109], 0x145: [0x149], 0x20A: [0x159], 0x308: [0x209], 0x30A: [0x2D9],
             0x405: [0x2B9], 0x398: [0x2A9], 0x0E: [0x199], 0x115: [0x129, 0x1A9], 0x118: [0x119, 0x169]}

  def test_sends_once_per_message(self):
    # rx runs on both safety copies; the radar must still get each frame once
    self._donor("")
    for addr in range(0x800):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, bytes(8)))
      self.assertEqual([a for a, _, _ in self._sent()], self.OUTPUTS.get(addr, []), hex(addr))

  def test_synthetic_frames_match_old_word_code(self):
    # SNA angle (and near misses), SNA / zero / negative / max speeds, counters, and random frames
    frames = [bytes(8), bytes([0, 0, 0x3F, 0xFF, 0, 0, 0, 0]), bytes([1, 2, 0xFF, 0xFF, 0x5A, 6, 7, 8]),
              bytes([0, 0, 0x3F, 0xFE, 0, 0, 0, 0]), bytes([0, 0, 0x3E, 0xFF, 0, 0, 0, 0]),
              bytes([0, 0, 0xFF, 0x0F, 0xF3, 0, 0, 0]), bytes([0, 0, 0xFE, 0x0F, 0x0F, 0, 0, 0]),
              bytes([0, 0, 0xF4, 0x01, 0x07, 0, 0, 0]), bytes([0, 0, 0x01, 0x00, 0xA0, 0, 0, 0])]
    rng = random.Random(0)
    frames += [rng.randbytes(8) for _ in range(200)]
    self._donor("")
    for dat in frames:
      for addr, out_addr, old in ((0x0E, 0x199, old_steering_angle), (0x115, 0x1A9, old_esp_control),
                                  (0x118, 0x169, old_wheel_speeds)):
        self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, dat))
        self.assertEqual(self._sent()[-1], (out_addr, 1, old(dat)), (hex(addr), dat.hex()))

  def test_crc_table_matches_old_table(self):
    # spot checks against merge-v0.11.2's preap_crc_lookup
    self.assertEqual([CRC8_1D[i] for i in (0x01, 0x10, 0x40, 0x80, 0xFF)], [0x1D, 0xCD, 0x13, 0x26, 0xC4])


class TestTeslaPreAPRadarF190(TeslaPreAPRadarBase):
  def test_allows_f190_read_while_disengaged(self):
    self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 1, TESTER)))
    self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 1, F190)))

  def test_rejects_f190_when_controls_allowed(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 1, F190)))

  def test_rejects_f190_without_radar(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, 0)
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 1, F190)))

  def test_rejects_writes_routines_and_other_dids(self):
    for dat in (OTHER_DID, SECURITY, ROUTINE):
      self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 1, dat)))

  def test_rejects_uds_on_chassis_bus(self):
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x641, 0, F190)))

  def test_560_still_never_leaves_host(self):
    dat = bytes([0, 1, 1, 0, 0, ord("5"), ord("Y"), ord("J")])
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x560, 0, dat)))


if __name__ == "__main__":
  unittest.main()
