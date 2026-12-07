"""Normalised simulation-credibility indices from Dai, Ke, Quan & Cai (2019), "Simulation credibility
assessment methodology with FPGA-based hardware-in-the-loop platform", arXiv:1907.03981 (ref [17] in
docs/references). Stdlib only. Intended use here (Stage 7): agreement between SILS and HILS results,
with HILS as the reference. That is NOT credibility against real flight; see docs/literature_notes.md.

Every index maps an error e >= 0 into (0, 1]: 1 = identical, 0.6 = pass mark (e equals the tolerance eps).
    eta = Ke*eps / sqrt((Ke*eps)^2 + e^2),   Ke = eta_pass / sqrt(1 - eta_pass^2)  (0.75 for 0.6)   eqs. 1-2
Tolerances follow the paper: eps = Kp*|reference| for a scalar (eq. 4, Kp = 5 % "usually applicable",
larger when disturbances are large), and eps = Kp*range(reference curve) for a curve (eq. 7).

Checked against the paper: Table I (91.3 / 97.4 / 90.6 / 96.6 %, combined 94 %) and Table II
(94.4 / 73.8 / 60.0 %) reproduce. Two printed values do not follow from the paper's own equations:
the zero-output row of Table II (printed 1.75 %, eq. 1 gives 5.7 %) and eta_all (printed 95.36 %,
eq. 19 with its stated inputs gives 95.6 %); the tests use only the values that reproduce.
"""
import math
import statistics


def k_e(eta_pass: float = 0.6) -> float:
    """Scale factor so that an error equal to the tolerance scores exactly eta_pass (eq. 2)."""
    return eta_pass / math.sqrt(1.0 - eta_pass * eta_pass)


def f_norm(e: float, eps: float, eta_pass: float = 0.6) -> float:
    """Normalised index for error e against tolerance eps (eq. 1)."""
    if eps <= 0:
        raise ValueError("tolerance eps must be > 0")
    ke = k_e(eta_pass) * eps
    return ke / math.sqrt(ke * ke + e * e)


def performance_index(p_ref: float, p_sim: float, kp: float = 0.05, eta_pass: float = 0.6) -> float:
    """Scalar performance parameter (e.g. mission time, mean cross-track): eqs. 3-5.
    eps = kp*|p_ref|; if p_ref == 0 the paper suggests kp*|p_sim|; both zero = identical = 1."""
    eps = kp * abs(p_ref) or kp * abs(p_sim)
    if eps == 0:
        return 1.0
    return f_norm(abs(p_ref - p_sim), eps, eta_pass)


def curve_index(y_ref, y_sim, kp: float = 0.05, eta_pass: float = 0.6) -> float:
    """Time-domain (or any curve) index: RMS difference against kp*range(reference), eqs. 6-8.
    Curves must be sampled at the same points. Not for stochastic signals (use statistics + performance_index)."""
    if len(y_ref) != len(y_sim) or not y_ref:
        raise ValueError("curves must be non-empty and the same length")
    e = math.sqrt(sum((a - b) ** 2 for a, b in zip(y_ref, y_sim)) / len(y_ref))
    eps = kp * (max(y_ref) - min(y_ref))
    if eps == 0:
        return 1.0 if e == 0 else 0.0
    return f_norm(e, eps, eta_pass)


def combine(indices) -> float:
    """Root-mean-square of several indices of one kind (eq. 18)."""
    idx = list(indices)
    if not idx:
        raise ValueError("no indices")
    return math.sqrt(sum(x * x for x in idx) / len(idx))


def overall(parts: dict, weights: dict) -> float:
    """Weighted overall index, e.g. parts={'p': eta_p, 't': eta_t}, weights={'p': .5, 't': .5} (eq. 19).
    Weights must cover the same keys and sum to 1."""
    if set(parts) != set(weights) or abs(sum(weights.values()) - 1.0) > 1e-9:
        raise ValueError("weights must match parts and sum to 1")
    return math.sqrt(sum(weights[k] * parts[k] ** 2 for k in parts))


def worst(indices) -> float:
    """Minimum index: the paper reports it next to the average because an average hides failures (eq. 20)."""
    return min(indices)


def kp_from_spread(reference_samples, coverage: float = 2.0, floor: float = 0.05) -> float:
    """PROJECT CHOICE, not from the paper: tolerance fraction from the reference's own run-to-run spread,
    Kp = max(floor, coverage * stdev / |mean|). With repeated runs (5 per condition here), two setups
    that agree within normal run-to-run variation should not fail; the paper's fixed 5 % ignores that.
    State the chosen coverage in the thesis."""
    xs = list(reference_samples)
    if len(xs) < 2:
        return floor
    m = statistics.fmean(xs)
    if m == 0:
        return floor
    return max(floor, coverage * statistics.stdev(xs) / abs(m))
