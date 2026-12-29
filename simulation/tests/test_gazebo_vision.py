from vision_emulator.evaluator import (
    DEFECT_NONE,
    DEFECT_OCCLUDED,
    DEFECT_SPAGHETTI,
    ShapeEvaluator,
    decode_vision_frame,
    encode_detection_frame,
    extract_mask_from_gray,
    rgb_to_gray,
)

def _render_gazebo_frame(w: int = 160, h: int = 120, mode: str = "shaped") -> bytes:
    """Synthesize Gazebo bed_camera RGB888 frames matching tokos_printer/model.sdf."""
    buf = bytearray(w * h * 3)
    # Blue bed background (0.10, 0.35, 0.55) -> (26, 89, 140)
    bg = (26, 89, 140) if mode != "dark" else (4, 6, 8)
    for i in range(w * h):
        buf[i * 3 : i * 3 + 3] = bytes(bg)

    if mode == "dark":
        return bytes(buf)

    # Orange print_specimen cube centered on bed (0.95, 0.42, 0.08) -> (242, 107, 20)
    fg = (242, 107, 20)
    for y in range(45, 75):
        for x in range(65, 95):
            idx = (y * w + x) * 3
            buf[idx : idx + 3] = bytes(fg)

    if mode == "spaghetti":
        # Stray filament loops spilling across the bed outside the reference silhouette
        for y in range(15, 105):
            for x in range(20, 140):
                if (x + y) % 3 == 0:
                    idx = (y * w + x) * 3
                    buf[idx : idx + 3] = bytes(fg)

    return bytes(buf)

def test_shape_evaluator_against_gazebo_camera_frames():
    w, h = 160, 120
    clean_rgb = _render_gazebo_frame(w, h, mode="shaped")
    _, _, ref_mask = extract_mask_from_gray(rgb_to_gray(clean_rgb, w, h), w, h, 32, 32)

    ev = ShapeEvaluator(mask_w=32, mask_h=32, confirm_frames=3)
    ev.set_reference([bytes(ref_mask)])
    ev.watching = True

    # 1. Clean specimen -> SHAPED ('S')
    det_s = ev.step_rgb(clean_rgb, w, h)
    assert det_s.shape == "S"
    assert det_s.confidence >= 95
    assert det_s.defect_category == DEFECT_NONE

    # 2. Spaghetti anomaly -> requires 3 consecutive frames before reporting 'M' (Rule 2)
    bad_rgb = _render_gazebo_frame(w, h, mode="spaghetti")
    assert ev.step_rgb(bad_rgb, w, h).shape == "U"
    assert ev.step_rgb(bad_rgb, w, h).shape == "U"
    det_m = ev.step_rgb(bad_rgb, w, h)
    assert det_m.shape == "M"
    assert det_m.defect_category == DEFECT_SPAGHETTI

    # 3. Binary vision-link CRC16 frame round-trip
    wire = encode_detection_frame(seq=7, det=det_m)
    decoded = decode_vision_frame(wire)
    assert decoded is not None
    msg_type, seq, payload = decoded
    assert msg_type == 0x10 and seq == 7 and chr(payload[0]) == "M"
    # Corrupted byte must fail CRC16
    corrupted = bytearray(wire)
    corrupted[5] ^= 0xFF
    assert decode_vision_frame(bytes(corrupted)) is None

    # 4. Dark / occluded frame -> UNKNOWN ('U'), never 'S' (Rule 3)
    dark_rgb = _render_gazebo_frame(w, h, mode="dark")
    det_u = ev.step_rgb(dark_rgb, w, h)
    assert det_u.shape == "U"
    assert det_u.defect_category == DEFECT_OCCLUDED
