"""Offline comparison of two USB Psif reply sequences, ordered by commanded direction."""
import math
import struct
import unittest


def compare_sweeps(forward: list[bytes], reverse: list[bytes], *, max_spread: float):
    """Caller supplies matching motor/config and a relative spread limit."""
    if not 0 < max_spread < 1:
        raise ValueError("invalid relative spread limit")
    estimates = []
    for direction, replies in ((1, forward), (-1, reverse)):
        if len(replies) < 2:
            raise ValueError("missing running status")
        # After release speed is live telemetry and may already be near zero.
        running = struct.unpack("<8B10f", replies[-2])
        if running[:6] != (145, 182, 0, 2, 0, 3) or not 285 <= direction * running[10] <= 315:
            raise ValueError("missing final speed plateau or wrong direction")
        ack, tag, result, mode, state, stage, windows, reason, *v = struct.unpack("<8B10f", replies[-1])
        psi, _, _, frames, missed, peak, bus, *_ = v
        if (ack, tag, result, mode, state, stage, windows, reason) != (145, 182, 0, 0, 1, 3, 12, 0):
            raise ValueError("incomplete or rejected sweep")
        if not all(map(math.isfinite, v)) or not (0 < psi <= 1 and frames > 0 and
                missed == 0 and peak > 0 and bus > 0):
            raise ValueError("invalid measurement, missed frame or wrong direction")
        estimates.append(psi)
    mean = sum(estimates) / 2
    spread = abs(estimates[0] - estimates[1]) / mean
    return {"relative_spread": spread, "candidate_Wb": mean if spread <= max_spread else None}


class Comparison(unittest.TestCase):
    def test_direction_and_quality(self):
        def reply(speed, flux=.0091, missed=0):
            return [struct.pack("<8B10f", 145, 182, 0, 2, 0, 3, 11, 0,
                                0, 0, speed, 94000, missed, .6, 16, 0, 0, 0),
                    struct.pack("<8B10f", 145, 182, 0, 0, 1, 3, 12, 0,
                                flux, 0, 0, 96000, missed, .6, 16, 0, 0, 0)]
        def pair(other):
            return compare_sweeps(reply(300), other, max_spread=.02)
        self.assertAlmostEqual(pair(reply(-300))["candidate_Wb"], .0091)
        self.assertIsNone(pair(reply(-300, .0095))["candidate_Wb"])
        for bad in (reply(300), reply(-300, missed=1), reply(-300, math.nan), [bytes(48)]):
            with self.assertRaises(ValueError):
                pair(bad)


if __name__ == "__main__":
    unittest.main()
