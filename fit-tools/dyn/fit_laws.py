def taper(kind, pos, mid=0.0):
    p = min(max(pos, 0.), 1.)
    if kind == "Linear":
        return p
    if mid > 0:
        if p <= 0 or p >= 1:
            return p
        odds = (p / (1 - p)) ** 1.78
        return mid * odds / (1 - mid + mid * odds)
    return (10 ** p - 1) / 9
