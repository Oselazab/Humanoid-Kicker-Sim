"""Choose how many CPU cores the tuning tools use.

Every trial is an independent simulation, so trials are spread over a process pool.
Add  -j N  (or --jobs N) to any tuning tool:  -j 1 runs everything in this process,
no -j (or -j 0) uses every logical core. Results do not depend on N: the same seeds
give the same numbers, only faster.
"""
import os, sys, multiprocessing as mp


def take_jobs(argv=None):
    """Remove -j N / --jobs N from argv (sys.argv by default) and return N (0 = all cores)."""
    argv = sys.argv if argv is None else argv
    jobs = 0
    for flag in ("-j", "--jobs"):
        while flag in argv:
            i = argv.index(flag)
            jobs = int(argv[i + 1])
            del argv[i:i + 2]
    return jobs or os.cpu_count()


class _Serial:
    def map(self, fn, items): return list(map(fn, items))
    def starmap(self, fn, items): return [fn(*a) for a in items]
    def __enter__(self): return self
    def __exit__(self, *a): return False


def pool(jobs):
    """A pool with .map(); with jobs == 1 it runs in this process (no worker start-up)."""
    return _Serial() if jobs == 1 else mp.Pool(jobs)
