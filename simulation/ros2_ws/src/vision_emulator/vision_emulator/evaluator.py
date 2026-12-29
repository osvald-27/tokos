"""Exact Python mirror of firmware/esp32-vision shape_evaluator and vision-link CRC16 protocol."""
from __future__ import annotations

import struct
from dataclasses import dataclass

VISION_SOF = 0xA5
MSG_DETECTION = 0x10

DEFECT_NONE = 0
DEFECT_SPAGHETTI = 1
DEFECT_SHIFT = 2
DEFECT_UNDER_EXT = 3
DEFECT_OCCLUDED = 4

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def encode_detection_frame(seq: int, det: "DetectionResult") -> bytes:
    payload = struct.pack(
        "<BBHB",
        ord(det.shape),
        det.confidence,
        det.layer_index,
        det.defect_category,
    )
    meta = bytes([MSG_DETECTION, seq & 0xFF]) + payload
    crc = crc16_ccitt(meta)
    return struct.pack("<BHB", VISION_SOF, len(payload), MSG_DETECTION) + bytes([seq & 0xFF]) + payload + struct.pack("<H", crc)

def decode_vision_frame(raw: bytes) -> tuple[int, int, bytes] | None:
    if len(raw) < 7 or raw[0] != VISION_SOF:
        return None
    plen = struct.unpack_from("<H", raw, 1)[0]
    if len(raw) != 7 + plen:
        return None
    rx_crc = struct.unpack_from("<H", raw, 5 + plen)[0]
    if rx_crc != crc16_ccitt(raw[3 : 5 + plen]):
        return None
    return raw[3], raw[4], raw[5 : 5 + plen]

@dataclass
class DetectionResult:
    shape: str          # 'S', 'M', or 'U'
    confidence: int     # 0..100
    layer_index: int
    defect_category: int

def rgb_to_gray(rgb: bytes, width: int, height: int) -> bytes:
    expected = width * height * 3
    if len(rgb) < expected:
        raise ValueError(f"Expected at least {expected} RGB bytes, got {len(rgb)}")
    out = bytearray(width * height)
    for i in range(width * height):
        r = rgb[i * 3]
        g = rgb[i * 3 + 1]
        b = rgb[i * 3 + 2]
        out[i] = (77 * r + 150 * g + 29 * b) >> 8
    return bytes(out)

def extract_mask_from_gray(
    gray: bytes,
    width: int,
    height: int,
    target_w: int = 32,
    target_h: int = 32,
) -> tuple[bool, int, bytearray]:
    total_px = width * height
    mean = sum(gray[:total_px]) // total_px
    mask = bytearray((target_w * target_h + 7) // 8)
    if mean < 18 or mean > 245:
        return False, mean, mask

    thresh = (mean + 25) if mean < 215 else 240
    for y in range(target_h):
        src_y = (y * height) // target_h
        for x in range(target_w):
            src_x = (x * width) // target_w
            if gray[src_y * width + src_x] >= thresh:
                bit_idx = y * target_w + x
                mask[bit_idx >> 3] |= 1 << (bit_idx & 7)
    return True, mean, mask

class ShapeEvaluator:
    def __init__(self, mask_w: int = 32, mask_h: int = 32, confirm_frames: int = 3) -> None:
        self.mask_w = mask_w
        self.mask_h = mask_h
        self.confirm_frames = max(1, confirm_frames)
        self.ref_masks: list[bytes] = []
        self.cur_layer = 0
        self.watching = False
        self._malformed_streak = 0

    def set_reference(self, masks: list[bytes]) -> None:
        self.ref_masks = list(masks)
        self.cur_layer = 0
        self._malformed_streak = 0

    def step_rgb(self, rgb: bytes, width: int, height: int) -> DetectionResult:
        gray = rgb_to_gray(rgb, width, height)
        valid_light, _, obs = extract_mask_from_gray(gray, width, height, self.mask_w, self.mask_h)
        if not self.ref_masks or not self.watching or not valid_light:
            self._malformed_streak = 0
            return DetectionResult(
                shape="U",
                confidence=0,
                layer_index=self.cur_layer,
                defect_category=DEFECT_OCCLUDED if not valid_light else DEFECT_NONE,
            )

        ref = self.ref_masks[min(self.cur_layer, len(self.ref_masks) - 1)]
        total_bits = self.mask_w * self.mask_h
        inter = 0
        union = 0
        ref_bits = 0
        spill_bits = 0

        for b in range(total_bits):
            r = (ref[b >> 3] >> (b & 7)) & 1
            o = (obs[b >> 3] >> (b & 7)) & 1
            if r:
                ref_bits += 1
            if r and o:
                inter += 1
            if r or o:
                union += 1
            if not r and o:
                spill_bits += 1

        if union == 0:
            self._malformed_streak = 0
            return DetectionResult("S", 90, self.cur_layer, DEFECT_NONE)

        iou_pct = (inter * 100) // union
        spill_pct = ((spill_bits * 100) // ref_bits) if ref_bits > 0 else (100 if spill_bits > 0 else 0)

        if iou_pct < 55 or spill_pct > 45:
            self._malformed_streak += 1
            conf = max(50, 100 - min(100, iou_pct))
            if self._malformed_streak >= self.confirm_frames:
                cat = DEFECT_SPAGHETTI if spill_pct > 45 else DEFECT_UNDER_EXT
                return DetectionResult("M", conf, self.cur_layer, cat)
            return DetectionResult("U", conf, self.cur_layer, DEFECT_NONE)

        self._malformed_streak = 0
        return DetectionResult("S", min(100, iou_pct), self.cur_layer, DEFECT_NONE)
