"""Readable expansion of policy499.py. Not imported by the policy or evaluator."""
import numpy as np

HEIGHT = b'|((||XXXAA|'
TICKS = b'O=*Am$!-D#p'


def play(eye, lift_encoder):
    previous = (-2.3, 1.6, .2, .7, .04, .04)
    for ear in (0, 1):
        offset = 0
        retry = 0
        stage = 0
        while stage < 11:
            at_dock = stage > 3
            x, y, yaw = eye[2 if at_dock else ear]
            # Mirror the tool centre. The local offset is rotated in the tabletop plane.
            dx = (2 * ear - 1) * (.066 * at_dock - .02)
            dy = .004j * at_dock - .0085j
            p = x + y * 1j - .324j + np.exp(1j * yaw) * (dx + dy) + offset

            # SCARA inverse kinematics, rounded link constants used by the short program.
            elbow = np.acos(np.abs(p)**2 * 7.7 - 1.003)
            shoulder = np.angle(p / (53 + 49 * np.exp(1j * elbow)))
            wrist = yaw + 1.57 - shoulder - elbow
            gap = .018 + .012 * (stage in (0, 1, 9, 10))
            goal = [shoulder, elbow, HEIGHT[stage] / 580, wrist, gap, gap]
            for previous in np.linspace(previous, goal, TICKS[stage]):
                if stage == 7:
                    previous[2] = lift_encoder() - .0003
                yield ear, previous

            stage += 1
            if stage == 8 and lift_encoder() > .146:
                stage = 5
                retry += 1
            if retry > 23:
                return
            if stage == 6:
                offset = retry**.5 / 390 * np.exp(-2.4j * retry)


def verify():
    from pathlib import Path
    import policy499
    trace = Path(__file__).resolve().parent / 'results/demo/499/3.npz'
    with np.load(trace) as saved:
        eye, positions, actions, owner = (saved[k] for k in ['eye','qpos','ctrl','owner'])
    def z():
        return positions[k-1, 2].item() if k else .195
    original, expanded = policy499.play(eye, z), play(eye, z)
    for k in range(len(actions)):
        i, u = next(original)
        j, v = next(expanded)
        assert i == j == owner[k]
        np.testing.assert_array_equal(u, v)
        np.testing.assert_allclose(v, actions[k], rtol=0, atol=1e-12)
    assert next(original, None) is None and next(expanded, None) is None
    print(f'{len(actions)} controller samples verified.')


if __name__ == '__main__':
    verify()
