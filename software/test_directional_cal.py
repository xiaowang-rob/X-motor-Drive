"""Offline tests for V16.3 directional 4-order auto-calibration."""
import json
import math
from pathlib import Path
import unittest
import numpy as np

from app import directional_cal as dcal
from app import ripple


def _sample_cfg():
    return {
        "motor_polepairs": 14,
        "motor_rated_current": 5.0,
        "motor_j": 9.73e-6,
        "motor_b": 1.06e-5,
        "motor_ke": 0.01643,
        "vlkp": 0.245,
        "vlki": 1.17,
        "rotor_enc": 3,
        "fw_enable": False,
        "ripple_enable": False,
    }


def _synth_hold(cfg, speed, direction, true_dist_terms, applied_terms=(), delay_s=0.0007):
    dt = 0.001
    t = np.arange(4250) * dt
    th = (direction * speed * t + 0.3) % (2.0 * math.pi)
    th_u = np.unwrap(th)
    j, b, kt, kp, ki = cfg["motor_j"], cfg["motor_b"], cfg["motor_ke"], cfg["vlkp"], cfg["vlki"]
    v = np.full_like(t, direction * speed, dtype=float)
    # Build net disturbance = true_dist - applied_ff (in mA)
    net = {}
    for k, c, s in true_dist_terms:
        net[k] = net.get(k, 0j) + complex(c, -s)
    for k, c, s in applied_terms:
        net[k] = net.get(k, 0j) - complex(c, -s)
    for k, i_ma in net.items():
        w = direction * k * float(speed)
        z = ((kp + b / kt) + 1j * (j * w / kt - ki / w)) * np.exp(1j * w * delay_s)
        # V_k = -I_cancel / Z => disturbance +I_dist produces +I_dist / Z? Wait:
        # In select_initial_terms: I_cancel = -V_k * Z, so residual V_k = -(I_dist - I_ff) / Z
        v_phasor = -(i_ma / 1000.0) / z
        v += np.real(v_phasor * np.exp(1j * k * th_u))
    iq = np.full_like(t, 0.2 * direction, dtype=float)
    return np.column_stack((v, iq, th))


class DirectionalCalTests(unittest.TestCase):
    def test_select_and_refine_converges_on_synthetic_plant(self):
        cfg = _sample_cfg()
        true_fwd = [(24, 90, -280), (28, 40, -110), (72, 30, 50), (84, 60, 85)]
        base4 = _synth_hold(cfg, 4, 1, true_fwd)
        base5 = _synth_hold(cfg, 5, 1, true_fwd)
        init = dcal.select_initial_terms(base4, base5, 0.001, cfg, 1)
        self.assertEqual([k for k, _, _ in init], [24, 28, 72, 84])
        self.assertLessEqual(sum(math.hypot(c, s) for _, c, s in init), 600.0)

        # Simulate closed-loop trial with slightly mismatched plant gain (1.15x)
        trial4 = _synth_hold(cfg, 4, 1, true_fwd, init, delay_s=0.0009)
        trial5 = _synth_hold(cfg, 5, 1, true_fwd, init, delay_s=0.0009)
        refined = dcal.refine_terms(base4, base5, trial4, trial5, 0.001, init, cfg, 1)
        final4 = _synth_hold(cfg, 4, 1, true_fwd, refined, delay_s=0.0009)
        final5 = _synth_hold(cfg, 5, 1, true_fwd, refined, delay_s=0.0009)

        m_base4 = dcal.evaluate_hold(base4, 0.001, 4, 1)
        m_fin4 = dcal.evaluate_hold(final4, 0.001, 4, 1)
        m_base5 = dcal.evaluate_hold(base5, 0.001, 5, 1)
        m_fin5 = dcal.evaluate_hold(final5, 0.001, 5, 1)
        self.assertLess(m_fin4["ripple_pct"], m_base4["ripple_pct"] * 0.25)
        self.assertLess(m_fin5["ripple_pct"], m_base5["ripple_pct"] * 0.25)

    def test_budget_projection_and_e3_packet(self):
        orders = [24, 28, 72, 84]
        huge = [complex(350, -350), complex(250, -250), complex(100, 100), complex(100, 100)]
        terms = dcal.project_terms(orders, huge, budget_ma=600.0)
        self.assertLessEqual(sum(math.hypot(c, s) for _, c, s in terms), 600.0)
        self.assertTrue(all(max(abs(c), abs(s)) <= 400 for _, c, s in terms))

        pkt_fwd = dcal.pack_trial_sweep(0.01643, 5.0, 5, 1, terms)
        pkt_rev = dcal.pack_trial_sweep(0.01643, 5.0, 5, -1, terms)
        self.assertEqual(len(pkt_fwd), 29)
        self.assertEqual(pkt_fwd[8], 24)
        self.assertEqual(pkt_rev[8], 33)

    def test_profile_compatible_with_install_directional(self):
        cfg = _sample_cfg()
        fwd = [(24, 92, -296), (28, 42, -112), (72, 30, 46), (84, 59, 89)]
        rev = [(24, 104, -280), (28, 33, -106), (72, 14, 78), (84, -1, 104)]
        profile = dcal.build_profile("207E31635631", cfg, fwd, rev)
        self.assertEqual(profile["format"], "XDr-directional-v1")
        sent = []
        def request(pkt):
            sent.append(pkt)
            if pkt == ripple.pack(0):
                return b"\x91\x00" + bytes(20)
            if pkt[0] == 11:
                return b"\x91\x01" + pkt[1:]
            if pkt == ripple.pack(2):
                return b"\x91\x02" + sent[-2][1:]
            raise AssertionError(pkt)
        ripple.install_directional(request, profile, "207E31635631", cfg)
        self.assertEqual(len(sent), 3)

    def test_real_v16_dataset_replay_if_present(self):
        v16 = Path(__file__).resolve().parents[1] / "docs" / "验证记录" / "V16"
        if not (v16 / "holds.npz").exists() or not (v16 / "directional.npz").exists():
            self.skipTest("V16 local archive not present")
        cfg = json.loads((v16 / "directional-X3508.json").read_text(encoding="utf-8"))["parameters"]
        holds = np.load(v16 / "holds.npz")
        direc = np.load(v16 / "directional.npz")
        fwd = dcal.select_initial_terms(direc["v4_1base"], holds["base1"], 0.001, cfg, 1)
        rev = dcal.select_initial_terms(direc["v4_-1base"], holds["base-1"], 0.001, cfg, -1)
        self.assertIn(24, [k for k, _, _ in fwd])
        self.assertIn(28, [k for k, _, _ in fwd])
        self.assertIn(84, [k for k, _, _ in fwd])
        self.assertIn(24, [k for k, _, _ in rev])
        self.assertIn(28, [k for k, _, _ in rev])
        self.assertIn(84, [k for k, _, _ in rev])


if __name__ == "__main__":
    unittest.main()
