"""Integer reference for range_filter.sv. Input: accepted (centideg, mm, intensity)."""


def process_plane(samples, previous):
    """Return accepted points and the raw history to commit on plane success."""
    history = {}
    output = []
    left = None
    for i, (angle, r, strength) in enumerate(samples):
        value = r
        if left is not None and i+1 < len(samples):
            a, l, _ = left
            b, h, _ = samples[i+1]
            if 0 < (angle-a) % 36000 <= 80 and 0 < (b-angle) % 36000 <= 80:
                gate = 24 + min(r, 8192)//64
                p_angle, p = previous.get(angle//64, (0, 0))
                match = p > 0 and abs(p_angle-angle) <= 28
                island = (match and abs(l-h) <= gate and abs(p-l) <= gate
                          and min(abs(r-l), abs(r-h), abs(r-p)) > 3*gate)
                if island and (r > l or strength < 96):
                    left = None
                    continue
                if max(abs(r-l), abs(r-h)) <= gate:
                    value = (l + 2*r + h + 2)//4
                    if match and abs(r-p) <= gate//2:
                        value = (3*value+p+2)//4
        output.append((angle, value, strength))
        history[angle//64] = (angle, r)
        left = samples[i]
    return output, history
