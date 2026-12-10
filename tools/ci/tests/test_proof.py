"""The proof's line: one module writes it and reads it back, so the recorder
and the gate cannot disagree."""

from __future__ import annotations

import pytest

from tools.ci import proof, scope

TREE = "0123456789abcdef0123456789abcdef01234567"
TREE_256 = "a" * 64
LINE = f"CI-Verified: {TREE} lint format-check test"


def test_a_written_proof_reads_back() -> None:
    written = proof.Proof(TREE, ("lint", "format-check", "test"))

    assert proof.format_line(written) == LINE
    assert proof.parse_line(LINE) == written
    assert proof.parse_line(proof.format_line(proof.Proof(TREE_256, ("build",)))) == (
        proof.Proof(TREE_256, ("build",))
    )


def test_finds_the_proof_on_any_line_of_a_message() -> None:
    trailer_block = (
        f"Add a thing\n\nBody.\n\nSigned-off-by: A <a@example.org>\n{LINE}\n"
    )
    squashed = f"Add a thing (#7)\n\n* Add a thing\n{LINE}\n* Fix it\n\nBody.\n"
    crlf = f"Add a thing\r\n\r\n{LINE}\r\n"
    expected = proof.Proof(TREE, ("lint", "format-check", "test"))

    for message in (trailer_block, squashed, crlf, LINE):
        found = proof.find_proof(message)
        assert found.proofs == (expected,)
        assert found.malformed == ()


def test_finds_no_proof_in_a_message_without_one() -> None:
    quoted = f"Subject\n\n    {LINE}\nmentions CI-Verified: in prose\n"

    assert proof.find_proof("") == proof.Found((), ())
    assert proof.find_proof(quoted) == proof.Found((), ())


@pytest.mark.parametrize(
    "line",
    [
        "CI-Verified:",
        f"CI-Verified: {TREE}",
        f"CI-Verified:{TREE} lint",
        f"CI-Verified:  {TREE} lint",
        f"CI-Verified: {TREE}  lint",
        f"CI-Verified: {TREE} lint ",
        f"CI-Verified: {TREE}\tlint",
        f"CI-Verified: {TREE[:-1]} lint",
        f"CI-Verified: {'0' * 41} lint",
        f"CI-Verified: {'0' * 63} lint",
        f"CI-Verified: {'0' * 65} lint",
        f"CI-Verified: {TREE} 1lint",
        f"CI-Verified: {TREE} -lint",
        f"CI-Verified: {TREE.upper()} lint",
        f"CI-Verified: {'g' * 40} lint",
        f"CI-Verified: {TREE} Lint",
        f"CI-Verified: {TREE} lint;rm",
        f"CI-Verified: {TREE} lint lint",
        f"ci-verified: {TREE} lint",
    ],
)
def test_rejects_a_malformed_proof(line: str) -> None:
    with pytest.raises(proof.ProofError) as raised:
        proof.parse_line(line)

    assert repr(line) in str(raised.value)


def test_a_proof_cannot_be_built_malformed() -> None:
    with pytest.raises(proof.ProofError, match="at least one target"):
        proof.Proof(TREE, ())
    with pytest.raises(proof.ProofError, match="not a tree"):
        proof.Proof("main", ("lint",))
    with pytest.raises(proof.ProofError, match="twice"):
        proof.Proof(TREE, ("lint", "lint"))


def test_every_well_formed_proof_is_kept_in_message_order() -> None:
    first = proof.Proof(TREE, ("lint",))
    second = proof.Proof(TREE_256, ("test",))
    found = proof.find_proof(
        f"Subject\n\n{proof.format_line(first)}\n{proof.format_line(second)}\n"
    )

    assert found.proofs == (first, second)
    assert found.for_tree(TREE) == first
    assert found.for_tree(TREE_256) == second
    assert found.for_tree("f" * 40) is None
    assert proof.find_proof("").for_tree(TREE) is None


def test_for_tree_returns_the_last_proof_for_that_tree() -> None:
    earlier = proof.Proof(TREE, ("lint",))
    later = proof.Proof(TREE, ("lint", "test"))
    stale = proof.Proof(TREE_256, ("build",))
    found = proof.find_proof(
        "\n".join(proof.format_line(p) for p in (earlier, later, stale))
    )

    assert found.for_tree(TREE) == later


def test_malformed_lines_are_reported_beside_the_proofs() -> None:
    first = f"CI-Verified: {TREE} lint"
    bad = f"CI-Verified: {TREE}"
    last = f"CI-Verified: {TREE_256} test"
    found = proof.find_proof(f"Subject\n\n{first}\n{bad}\n{last}\n")

    assert found.proofs == (
        proof.Proof(TREE, ("lint",)),
        proof.Proof(TREE_256, ("test",)),
    )
    assert [m.line for m in found.malformed] == [bad]
    assert "target" in found.malformed[0].reason


def test_a_malformed_reason_gives_the_cause_without_the_line() -> None:
    for bad in (f"CI-Verified: {TREE}", "CI-Verified: nope lint", "CI-Verified:x"):
        (malformed,) = proof.find_proof(bad).malformed

        assert malformed.line == bad
        assert malformed.reason
        assert bad not in malformed.reason
        assert repr(bad) not in malformed.reason


def test_only_malformed_lines_leave_no_proof() -> None:
    bad = "CI-Verified: nope lint"
    found = proof.find_proof(f"Subject\n\n{bad}\n")

    assert found.proofs == ()
    assert [m.line for m in found.malformed] == [bad]


@pytest.mark.parametrize(
    "separator", ["\x0b", "\x0c", "\x1c", "\x1d", "\x1e", "\x85", "\u2028", "\u2029"]
)
def test_splits_lines_on_newline_only_like_git(separator: str) -> None:
    # Python's str.splitlines() also breaks on these; Git does not, so the
    # text is one line and the prefix is not at its start.
    message = f"Subject\n\ntext{separator}{LINE}\n"

    assert proof.find_proof(message) == proof.Found((), ())


# --- the gate's steps ----------------------------------------------------------

REST = "".join(f"{step} x\n" for step in ("format", "typecheck", "test", "build"))


def test_the_steps_are_agents_and_the_scopes_steps() -> None:
    steps = proof.parse_steps(
        "".join(f"{step} {step}-py\n" for step in ("agents", *scope.STEPS))
    )

    assert tuple(steps) == ("agents", *scope.STEPS) == proof.STEP_NAMES
    assert proof.AGGREGATES == {target: step for step, target in scope.STEPS.items()}


def test_steps_parse_into_each_steps_leaves() -> None:
    text = "agents agents-check\nlint lint-py lint-shell\n" + REST.replace(
        "format x", "format"
    )

    steps = proof.parse_steps(text)

    assert steps["lint"] == ("lint-py", "lint-shell")
    assert steps["format"] == ()
    assert steps["build"] == ("x",)


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("agents agents-check\nlint lint-py\n", "no line for format"),
        ("agents agents-check\nlinting lint-py\n" + REST, "'linting'"),
        ("agents agents-check\nlint Lint-Py\n" + REST, "'Lint-Py'"),
        ("", "no line for agents"),
        ("agents agents-check\nlint lint-py\nlint lint-py\n" + REST, "repeated"),
        ("agents agents-check\n\nlint lint-py\n" + REST, "blank line"),
        ("agents agents-check\n \nlint lint-py\n" + REST, "blank line"),
        ("agents agents-check\nlint  lint-py\n" + REST, "''"),
        ("agents agents-check\nlint lint-py \n" + REST, "''"),
        (
            "lint lint-py\nagents agents-check\n" + REST,
            "out of order",
        ),
    ],
    ids=[
        "a step missing",
        "an unknown step",
        "a malformed leaf",
        "nothing",
        "a repeated step",
        "a blank line",
        "a whitespace-only line",
        "a doubled space",
        "a trailing space",
        "out of order",
    ],
)
def test_malformed_steps_are_refused(text: str, message: str) -> None:
    with pytest.raises(proof.ProofError, match=message):
        proof.parse_steps(text)
