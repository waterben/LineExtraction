"""The commit-message line that says which make targets passed on which tree.

A proof is one line, `CI-Verified: <tree> <target> <target>...`: a Git tree
id, then the make targets that passed on it, in the order they ran. The
recorder writes it and the `plan` job reads it, both through this module, so the two
cannot disagree about its format.

It is a message line, not a label, a committed file, a commit status or a Git
note, because it must travel with the commit: a label is bound to no commit, a
file would have to contain its own hash, a status needs a token a cloud session
may lack, and a note needs a push of `refs/notes/*` a proxy may refuse. Any
line that starts with `CI-Verified:` counts, not only Git's trailer block,
because a squash merge moves a trailer into the message body.

Reading is strict: a line that starts with the prefix and is not exactly the
format is reported, never repaired. A message may hold several such lines;
every well-formed one is returned in message order, and every malformed one
beside them, so the caller can name each line it ignores. A proof counts only
for the tree under test, so `Found.for_tree` returns the last proof for that
tree, and a later line for another tree does not displace it. Lines are split
on `\n` alone, as Git splits a message, and one trailing `\r` is dropped.

Standard library only: the gate runs this before anything is installed.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

PREFIX = "CI-Verified:"
# A git object id: SHA-1 (40) or SHA-256 (64) lowercase hex characters.
TREE = re.compile(r"[0-9a-f]{40}(?:[0-9a-f]{24})?")
# The shape of a make target, as the scope file accepts it.
MAKE_TARGET = re.compile(r"[a-z][a-z0-9-]*")
# The gate's steps as `make -s ci-steps` prints them, in the order the gate runs
# them. `agents` is a leaf already; the others each have an aggregate target.
STEP_NAMES = ("agents", "lint", "format", "typecheck", "test", "build")
# The aggregate target the full gate runs for a step, and the step it stands for.
AGGREGATES = {
    "lint": "lint",
    "format-check": "format",
    "typecheck": "typecheck",
    "test": "test",
    "build": "build",
}


class ProofError(ValueError):
    """A proof or a proof line that is not exactly the format."""


@dataclass(frozen=True)
class Proof:
    """A tree and the make targets that passed on it, in the order they ran."""

    tree: str
    targets: tuple[str, ...]

    def __post_init__(self) -> None:
        if not TREE.fullmatch(self.tree):
            raise ProofError(
                f"{self.tree!r} is not a tree id (40 or 64 lowercase hex digits)"
            )
        if not self.targets:
            raise ProofError("a proof names at least one target")
        for index, name in enumerate(self.targets):
            if not MAKE_TARGET.fullmatch(name):
                raise ProofError(f"{name!r} is not a make target")
            if name in self.targets[:index]:
                raise ProofError(f"target {name!r} is named twice")


@dataclass(frozen=True)
class Malformed:
    """A line that starts with the prefix and is not a proof, and why."""

    line: str
    reason: str


@dataclass(frozen=True)
class Found:
    """What a message holds: every well-formed proof and every malformed line."""

    proofs: tuple[Proof, ...]
    malformed: tuple[Malformed, ...]

    def for_tree(self, tree: str) -> Proof | None:
        """The last proof naming `tree`, or None: a proof counts for its tree only."""
        for found in reversed(self.proofs):
            if found.tree == tree:
                return found
        return None


def format_line(proof: Proof) -> str:
    """The proof's line, with single spaces and no line ending."""
    return " ".join((PREFIX, proof.tree, *proof.targets))


def _parse(line: str) -> Proof:
    """The proof a single line states; `ProofError` giving the cause only."""
    if not line.startswith(PREFIX + " "):
        raise ProofError(f"does not start with {PREFIX + ' '!r}")
    # A split on one space keeps a doubled, leading or trailing space as an
    # empty field, which then fails as a tree or a target name.
    tree, *targets = line[len(PREFIX) + 1 :].split(" ")
    return Proof(tree, tuple(targets))


def parse_line(line: str) -> Proof:
    """The proof a single line states; `ProofError` naming the line otherwise."""
    try:
        return _parse(line)
    except ProofError as error:
        raise ProofError(f"{line!r}: {error}") from error


def find_proof(message: str) -> Found:
    """Every well-formed proof on any line of a commit message, in order.

    A line counts when it starts with `CI-Verified:`; an indented or quoted one
    does not. Every such line that is not a proof is returned in `malformed`,
    with the cause as its reason. Lines end at `\n` only, as in Git.
    """
    proofs: list[Proof] = []
    malformed: list[Malformed] = []
    for raw in message.split("\n"):
        line = raw.removesuffix("\r")
        if not line.startswith(PREFIX):
            continue
        try:
            proofs.append(_parse(line))
        except ProofError as error:
            malformed.append(Malformed(line, str(error)))
    return Found(tuple(proofs), tuple(malformed))


def parse_steps(text: str) -> dict[str, tuple[str, ...]]:
    """The steps `make -s ci-steps` printed, each with its leaf targets.

    One line per step, `<step> <leaf>...`, fields separated by single spaces; a
    step whose list is empty is its name alone. Every step in `STEP_NAMES`
    appears exactly once, in that order. A blank line, an unknown, repeated or
    out-of-order step, a missing one, a doubled or trailing space, or a leaf
    that is not a make target raises `ProofError`, so a gate step added later
    breaks here and not silently.
    """
    steps: dict[str, tuple[str, ...]] = {}
    for number, line in enumerate(text.splitlines(), start=1):
        if not line.strip():
            raise ProofError(f"ci-steps: line {number} is a blank line")
        step, *leaves = line.split(" ")
        if step not in STEP_NAMES:
            raise ProofError(f"ci-steps: line {number}: {step!r} is not a gate step")
        if step in steps:
            raise ProofError(f"ci-steps: line {number}: step {step!r} is repeated")
        if step != (expected := STEP_NAMES[len(steps)]):
            raise ProofError(
                f"ci-steps: line {number}: step {step!r} is out of order, "
                f"expected {expected!r}"
            )
        for leaf in leaves:
            if not MAKE_TARGET.fullmatch(leaf):
                raise ProofError(
                    f"ci-steps: line {number}: {leaf!r} is not a make target"
                )
        steps[step] = tuple(leaves)
    if missing := STEP_NAMES[len(steps) :]:
        raise ProofError(f"ci-steps: no line for {', '.join(missing)}")
    return steps
