"""Comparisons and parameter searches of a front end, in threads of their own.

A comparison or a search takes far longer than a request may: it runs beside the
requests, which ask for its progress and can end it. It works on forks of the
session, made when it is started, so the session stays free.

Usage::

    jobs = Jobs()
    job = jobs.compare(session, [Candidate("LsdCC"), Candidate("LsdEL")])
    while job.state == "running":
        time.sleep(0.1)
    print(job.entries)
"""

from __future__ import annotations

import itertools
import logging
import threading
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field

from lsfm_analyzer import comparison, parameter_search
from lsfm_analyzer.comparison import Candidate, ComparisonEntry
from lsfm_analyzer.parameter_search import Range, SearchOutcome
from lsfm_analyzer.session import AnalyzerError, Session

_LOG = logging.getLogger(__name__)


@dataclass(eq=False)
class Job:
    """One comparison or search, and how far it has come.

    Its thread writes the state, the count and the results; read them together
    under :attr:`lock`.

    :param id: Counts the jobs of its :class:`Jobs`, from 1.
    :param kind: ``"comparison"`` or ``"search"``.
    :param total: The candidates to run, or the configurations to try.
    :param image: What :meth:`Session._image_key` gave when it was started.
    :param state: ``"running"``, ``"done"``, ``"cancelled"`` or ``"failed"``.
    :param done: How many of ``total`` are through.
    :param error: Why the job failed.
    :param entries: What a comparison has found so far.
    :param best: The best score a search has found so far.
    :param outcome: What a search has found, once it has ended.
    """

    id: int
    kind: str
    total: int
    image: object
    state: str = "running"
    done: int = 0
    error: str = ""
    entries: list[ComparisonEntry] = field(default_factory=list)
    best: float = 0.0
    outcome: SearchOutcome | None = None
    lock: threading.Lock = field(default_factory=threading.Lock)
    stop: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None


class Jobs:
    """The job of one front end: the next one ends the one before."""

    def __init__(self) -> None:
        self._ids = itertools.count(1)
        self.current: Job | None = None

    def compare(
        self,
        session: Session,
        candidates: Sequence[Candidate],
        *,
        repeats: int = 1,
        threshold: float = 5.0,
    ) -> Job:
        """Start :func:`~lsfm_analyzer.compare`.

        :return: The running job.
        :raises AnalyzerError: As :func:`~lsfm_analyzer.compare`, at once; the
            job before then goes on.
        """
        total, run = comparison._prepare(
            session, candidates, repeats=repeats, threshold=threshold
        )
        job = Job(next(self._ids), "comparison", total, session._image_key())

        def found(done: int, _: int, entry: ComparisonEntry) -> None:
            with job.lock:
                job.entries.append(entry)
                job.done = done

        def work() -> str:
            run(found, job.stop.is_set)
            return "cancelled" if job.stop.is_set() else "done"

        return self._start(job, work)

    def search(
        self,
        session: Session,
        space: Mapping[str, Range] | None = None,
        *,
        strategy: str = "random",
        samples: int = 100,
        seed: int = 42,
        metric: str = "f1",
        measure: str = "endpoints",
        threshold: float = 5.0,
    ) -> Job:
        """Start :func:`~lsfm_analyzer.search_parameters` on the chosen detector.

        :return: The running job.
        :raises AnalyzerError: As :func:`~lsfm_analyzer.search_parameters`, at
            once; the job before then goes on.
        """
        total, run = parameter_search._prepare(
            session,
            space,
            strategy=strategy,
            samples=samples,
            seed=seed,
            metric=metric,
            measure=measure,
            threshold=threshold,
        )
        job = Job(next(self._ids), "search", total, session._image_key())

        def tried(done: int, _: int, best: float) -> None:
            with job.lock:
                job.done, job.best = done, best

        def work() -> str:
            outcome = run(tried, job.stop.is_set)
            with job.lock:
                job.outcome = outcome
            return "cancelled" if outcome.cancelled else "done"

        return self._start(job, work)

    def cancel(self) -> None:
        """Ask the current job to end; it does so after the detection that runs."""
        if self.current is not None:
            self.current.stop.set()

    def _start(self, job: Job, work: Callable[[], str]) -> Job:
        """End the job before and run ``work``, which gives the state at its end."""

        def run() -> None:
            error = ""
            try:
                state = work()
            except AnalyzerError as failure:
                state, error = "failed", str(failure)
            except Exception as failure:  # a detector's own code, whatever it raises
                _LOG.exception("a %s failed", job.kind)
                state = "failed"
                error = f"the {job.kind} failed: {type(failure).__name__}: {failure}"
            with job.lock:
                job.state, job.error = state, error

        self.cancel()
        self.current = job
        job.thread = threading.Thread(
            target=run, name=f"lsfm-analyzer-{job.kind}", daemon=True
        )
        job.thread.start()
        return job
