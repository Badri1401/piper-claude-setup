"""Hedged calls: if a call has not answered after wait_s, send the same call again; the first good answer wins.

Argon's answer time for the same request varies from 10 s to over 150 s (queueing on Google's side), so a second
copy of a slow call often answers first. The losing copy still runs and is still billed: the caller must count it.
"""
from concurrent.futures import as_completed, wait


def first_answer(pool, fn, wait_s, on_hedge=None):
    """Run fn(); if it is not done after wait_s (0 = never), run it once more. Returns (result, losers, copy_won):
    losers are the other futures (running or done) whose usage the caller still has to count."""
    futs = [pool.submit(fn)]
    if wait_s and not wait(futs, timeout=wait_s).done:
        futs.append(pool.submit(fn))
        if on_hedge:
            on_hedge()
    errs = []
    for f in as_completed(futs):
        if f.exception() is None:
            return f.result(), [x for x in futs if x is not f], f is not futs[0]
        errs.append(f.exception())
    raise errs[0]


if __name__ == "__main__":
    import time
    from concurrent.futures import ThreadPoolExecutor
    pool, n = ThreadPoolExecutor(4), []

    def slow_then_fast():
        n.append(1); d = 0.6 if len(n) == 1 else 0.05
        time.sleep(d); return d

    t = time.time()
    r, losers, copy = first_answer(pool, slow_then_fast, 0.1)
    assert r == 0.05 and copy and len(losers) == 1 and time.time() - t < 0.4, (r, copy, losers)
    r, losers, copy = first_answer(pool, lambda: 1, 0.1)
    assert r == 1 and not copy and losers == []

    def boom():
        raise ValueError("x")
    try:
        first_answer(pool, boom, 0.1)
        raise AssertionError("error not raised")
    except ValueError:
        pass
    print("hedge ok")
