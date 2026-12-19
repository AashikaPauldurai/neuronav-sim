HIGH = 0.8
LOW = 0.4


def speed_scale(conf):
    """Returns the speed multiplier for a confidence value."""
    if conf >= HIGH:
        return 1.0
    if conf >= LOW:
        return 0.5
    return 0.0