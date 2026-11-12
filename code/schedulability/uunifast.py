import numpy as np


def UUniFastDiscard(
    n: int,
    u: float,
    nsets: int,
    rng: np.random.Generator | None = None,
) -> list[list[float]]:
    """
    Generate `nsets` utilization vectors via UUniFast-Discard.

    :param n: number of tasks per vector
    :param u: total utilization per vector
    :param nsets: number of vectors to generate
    :param rng: optional NumPy generator; pass one to make the result
        reproducible and independent of global random state
    """
    rng = np.random.default_rng() if rng is None else rng
    sets: list[list[float]] = []
    while len(sets) < nsets:
        # Classic UUniFast algorithm:
        utilizations = []
        sumU = u
        for i in range(1, n):
            nextSumU = sumU * rng.random() ** (1.0 / (n - i))
            utilizations.append(sumU - nextSumU)
            sumU = nextSumU
        utilizations.append(sumU)

        # If no task utilization exceeds 1:
        if all(ut <= 1 for ut in utilizations):
            sets.append(utilizations)

    return sets


def gen_uunifastdiscard(
    nsets: int,
    u: float,
    n: int,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """
    The UUniFast algorithm was proposed by Bini for generating task
    utilizations on uniprocessor architectures.

    The UUniFast-Discard algorithm extends it to multiprocessor by
    discarding task sets containing any utilization that exceeds 1.

    This algorithm is easy and widely used. However, it suffers from very
    long computation times when n is close to u. Stafford's algorithm is
    faster.

    Args:
        - `n`: The number of tasks in a task set.
        - `u`: Total utilization of the task set.
        - `nsets`: Number of sets to generate.

    Returns `nsets` of `n` task utilizations.

    :param rng: optional NumPy generator; pass one to make the result
        reproducible and independent of global random state
    """
    return np.asarray(UUniFastDiscard(n, u, nsets, rng=rng))
