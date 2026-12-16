"""The step-model registry and its resolver.

The registry's shape is checked in memory: each case starts from a
complete registry and breaks one thing, so a finding names what broke.
"""

from __future__ import annotations

import copy
import datetime
import json
import os
import re
from pathlib import Path
from typing import Any

import pytest

from tools.agents import consent_rules, step_models
from tools.ci import targets
from tools.ci.proof import parse_steps

ROOT = Path(__file__).resolve().parents[3]
REGISTRY = ROOT / ".agents" / "models.toml"
# A repository generated without the openspec module keeps only the core
# roles in its registry, so a test that reads the committed registry's
# OpenSpec roles, their profile lines or `delegate` runs only where the
# module is selected. Tests on a synthetic registry or on `explore` run
# everywhere.
OPENSPEC = consent_rules.is_selected("openspec", consent_rules.read_selection(ROOT))
NEEDS_OPENSPEC = pytest.mark.skipif(
    not OPENSPEC,
    reason="the openspec module is not selected, so the registry has no OpenSpec roles",
)
GUIDE = ROOT / "docs" / "development" / "agent-tooling.md"
# The checker's profiles, which the selection keeps: all seven where the
# advanced-runs module is on, else the four speed-tier profiles.
PROFILES = list(step_models.PROFILES)
# The profiles the selection keeps, as a message names them.
KEPT = ", ".join(PROFILES)
# The seven profile columns of the owner's table, in the table's order.
TABLE_ORDER = ("light", "economy", "guarded", "balanced", "strong", "best", "frontier")

# The owner's table: each role's model and effort per profile, in the order
# of TABLE_ORDER, as Claude Code and Copilot take it.
TABLE = {
    "configure": "haiku medium|sonnet medium|sonnet medium|sonnet medium|sonnet medium|sonnet medium|sonnet medium",
    "explore": "haiku high|sonnet high|sonnet high|sonnet high|opus high|opus xhigh|fable high",
    "grill": "haiku high|sonnet high|sonnet high|sonnet high|opus high|opus xhigh|fable high",
    "propose": "haiku high|sonnet high|sonnet high|opus medium|opus high|opus xhigh|fable xhigh",
    "refine": "sonnet medium|sonnet high|opus high|opus medium|opus high|opus xhigh|fable xhigh",
    "update": "haiku high|haiku high|sonnet medium|sonnet high|sonnet high|opus high|opus high",
    "implement": "haiku high|haiku high|haiku high|sonnet high|sonnet high|opus high|opus high",
    "review": "sonnet high|opus low|opus high|opus high|opus high|opus xhigh|fable high",
    "drive": "haiku high|haiku high|sonnet high|sonnet high|sonnet high|opus high|opus high",
    "verify": "sonnet medium|sonnet high|opus high|opus medium|opus high|opus xhigh|opus xhigh",
    "walkthrough": "haiku medium|sonnet medium|sonnet medium|sonnet medium|sonnet medium|sonnet high|sonnet high",
    "archive": "haiku medium|haiku medium|haiku medium|haiku medium|haiku medium|haiku medium|haiku medium",
}
# Codex runs the same table on Sol for Opus and Sonnet, Luna for Haiku and
# Astra for Fable.
CODEX = {"opus": "sol", "sonnet": "sol", "haiku": "luna", "fable": "astra"}


def _registry() -> dict[str, Any]:
    """A complete two-role registry, the smallest shape the check accepts."""
    return {
        "checked": datetime.date(2026, 10, 11),
        "default_profile": "guarded",
        "delegate": "auto",
        "roles": ["implement", "review"],
        "claude": {
            "catalog": {
                "opus": {
                    "model": "claude-opus-5-5",
                    "vendor": "anthropic",
                    "price": [4.0, 20.0],
                },
                "haiku": {
                    "model": "claude-haiku-4-5",
                    "vendor": "anthropic",
                    "price": [1.0, 5.0],
                },
            },
            "profiles": {
                "light": {
                    "implement": {"model": "haiku", "effort": "high"},
                    "review": {"model": "haiku", "effort": "high"},
                },
                "economy": {
                    "implement": {"model": "haiku", "effort": "medium"},
                    "review": {"model": "haiku", "effort": "high"},
                },
                "guarded": {
                    "implement": {"model": "haiku", "effort": "high"},
                    "review": {"model": "opus", "effort": "high"},
                },
                "balanced": {
                    "implement": {"model": "haiku", "effort": "high"},
                    "review": {"model": "opus", "effort": "high"},
                },
                "strong": {
                    "implement": {"model": "opus", "effort": "high"},
                    "review": {"model": "opus", "effort": "high"},
                },
                "best": {
                    "implement": {"model": "opus", "effort": "high"},
                    "review": {"model": "opus", "effort": "xhigh"},
                },
                "frontier": {
                    "implement": {"model": "opus", "effort": "high"},
                    "review": {"model": "opus", "effort": "xhigh"},
                },
            },
        },
    }


def _findings(edit: Any) -> list[str]:
    registry = copy.deepcopy(_registry())
    edit(registry)
    return step_models.check_registry(registry)


def test_check_registry() -> None:
    assert step_models.check_registry(_registry()) == []

    # A profile that gives a role no model names both.
    def drop_review(registry: dict[str, Any]) -> None:
        del registry["claude"]["profiles"]["economy"]["review"]

    assert _findings(drop_review) == [
        "claude profile 'economy' gives no model for role 'review'"
    ]

    # A model outside the harness's catalog.
    def unknown_model(registry: dict[str, Any]) -> None:
        registry["claude"]["profiles"]["best"]["implement"]["model"] = "gpt9"

    assert _findings(unknown_model) == [
        "claude profile 'best' role 'implement' names 'gpt9', "
        "which the catalog does not list"
    ]

    # An effort outside the accepted set.
    def unknown_effort(registry: dict[str, Any]) -> None:
        registry["claude"]["profiles"]["best"]["review"]["effort"] = "huge"

    assert _findings(unknown_effort) == [
        "claude profile 'best' role 'review' has effort 'huge'; "
        "one of low, medium, high, xhigh, max"
    ]

    # A profile naming a role the registry does not list.
    def unknown_role(registry: dict[str, Any]) -> None:
        registry["claude"]["profiles"]["economy"]["deploy"] = {
            "model": "haiku",
            "effort": "low",
        }

    assert _findings(unknown_role) == [
        "claude profile 'economy' names role 'deploy', which roles does not list"
    ]

    # A missing profile.
    def drop_profile(registry: dict[str, Any]) -> None:
        del registry["claude"]["profiles"]["best"]

    assert _findings(drop_profile) == ["claude has no profile 'best'"]

    # A profile the registry has no name for.
    def extra_profile(registry: dict[str, Any]) -> None:
        registry["claude"]["profiles"]["swift"] = {}

    assert _findings(extra_profile) == [f"claude has profile 'swift'; one of {KEPT}"]

    # A catalog entry missing its model ID, vendor and price.
    def bare_catalog_entry(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"] = {}

    assert _findings(bare_catalog_entry) == [
        "claude catalog 'opus' has no model ID",
        "claude catalog 'opus' has no vendor",
        "claude catalog 'opus' has no price [input, output]",
    ]


def test_check_registry_reports_every_problem() -> None:
    """A malformed registry is reported, never raised, and one finding does
    not hide the next."""

    def break_everything(registry: dict[str, Any]) -> None:
        del registry["checked"]
        registry["default_profile"] = "fast"
        registry["default_profle"] = "balanced"
        registry["roles"] = ["implement", "implement"]
        registry["delegate"] = "always"

    assert _findings(break_everything) == [
        "unknown top-level key 'default_profle'; one of checked, "
        "default_profile, delegate, roles, or a harness table: claude, copilot, codex",
        "checked must be the date the catalog was last checked",
        "roles must be distinct names; 'implement' is listed twice",
        f"default_profile 'fast' is not one of {KEPT}",
        "delegate 'always' is not one of auto, off",
    ]

    # A registry with no harness at all, and no roles.
    assert step_models.check_registry({}) == [
        "checked must be the date the catalog was last checked",
        "the registry lists no roles",
        f"default_profile None is not one of {KEPT}",
        "the registry defines no harness",
    ]

    # A harness whose section is not a table, and one with no catalog.
    def broken_harness(registry: dict[str, Any]) -> None:
        registry["codex"] = "sonnet"
        registry["claude"]["catalog"] = {}
        del registry["claude"]["profiles"]

    assert _findings(broken_harness) == [
        "claude has no catalog",
        "claude has no profiles",
        "codex must be a table with a catalog and profiles",
    ]


def test_catalog_model_ids() -> None:
    """Each catalog model ID is well formed for its harness and vendor, and
    no two aliases of one catalog name the same ID. A problem is one
    finding, the committed registry has none, and the form is checked
    offline."""
    assert step_models.check_registry(step_models.load_registry(REGISTRY)) == []

    # A display-style name where the Claude catalog takes an ID.
    def malformed_sonnet(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["sonnet"] = {
            "model": "claude sonnet 5.5",
            "vendor": "anthropic",
            "price": [2.0, 10.0],
        }

    assert _findings(malformed_sonnet) == [
        "claude catalog 'sonnet' has model 'claude sonnet 5.5', which is not a "
        "well-formed claude model ID for vendor 'anthropic'"
    ]

    # Two aliases on one ID: one finding naming the ID and both aliases.
    def shared_opus(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["sonnet"] = {
            "model": "claude-opus-5-5",
            "vendor": "anthropic",
            "price": [2.0, 10.0],
        }

    assert _findings(shared_opus) == [
        "claude catalog names model 'claude-opus-5-5' for more than one alias: "
        "'opus' and 'sonnet'"
    ]

    # A vendor the harness has no ID form for is malformed, not accepted.
    def foreign_vendor(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"]["vendor"] = "openai"

    assert _findings(foreign_vendor) == [
        "claude catalog 'opus' has model 'claude-opus-5-5', which is not a "
        "well-formed claude model ID for vendor 'openai'"
    ]

    # A missing vendor is reported once, by the vendor finding, not again
    # as a malformed ID.
    def no_vendor(registry: dict[str, Any]) -> None:
        del registry["claude"]["catalog"]["haiku"]["vendor"]

    assert _findings(no_vendor) == ["claude catalog 'haiku' has no vendor"]


def test_well_formed_model_id() -> None:
    """The offline form of each harness and vendor's model IDs."""
    well_formed = [
        ("claude", "anthropic", "claude-opus-5-5"),
        ("claude", "anthropic", "claude-haiku-4-5"),
        ("claude", "anthropic", "claude-fable-5-1"),
        ("claude", "anthropic", "claude-haiku-4-5-20251001"),
        ("codex", "openai", "gpt-6-astra"),
        ("codex", "openai", "gpt-6.1-sol"),
        ("codex", "openai", "gpt-6"),
        ("copilot", "anthropic", "Claude Opus 5.5"),
        ("copilot", "anthropic", "Claude Haiku 4.5"),
        ("copilot", "openai", "GPT-6.1 Sol"),
        ("copilot", "openai", "GPT-6 Astra"),
    ]
    malformed = [
        ("claude", "anthropic", "claude sonnet 5.5"),
        ("claude", "anthropic", "claude-opus"),
        ("claude", "anthropic", "claude-opus-5.5"),
        ("claude", "anthropic", "Claude Opus 5.5"),
        ("claude", "openai", "claude-opus-5-5"),
        ("codex", "openai", "gpt-sol"),
        ("codex", "openai", "GPT-6.1 Sol"),
        ("codex", "anthropic", "gpt-6"),
        ("copilot", "anthropic", "claude-opus-5-5"),
        ("copilot", "anthropic", "Claude Opus"),
        ("copilot", "openai", "GPT-6.1"),
        ("copilot", "google", "Gemini 3"),
    ]
    for harness, vendor, model_id in well_formed:
        assert step_models.well_formed_model_id(harness, vendor, model_id), model_id
    for harness, vendor, model_id in malformed:
        assert not step_models.well_formed_model_id(harness, vendor, model_id), model_id


def test_avoid_and_fallback_checked() -> None:
    """A harness's `avoid` and an entry's `fallback` are lists of well-formed
    IDs, an absent key reads as empty, an avoided ID must be one the catalog
    carries, and no alias may be left without an allowed model. One finding
    per problem, named by harness and alias."""
    assert _findings(lambda registry: None) == []

    # Every model and fallback entry avoided: the alias has no allowed model.
    def avoid_opus(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-5-5"]

    assert _findings(avoid_opus) == [
        "claude catalog 'opus' has no allowed model: 'claude-opus-5-5' is "
        "avoided and no fallback entry is left"
    ]

    def avoid_opus_and_chain(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-5-5", "claude-opus-5"]
        registry["claude"]["catalog"]["opus"]["fallback"] = ["claude-opus-5"]

    assert _findings(avoid_opus_and_chain) == [
        "claude catalog 'opus' has no allowed model: 'claude-opus-5-5' is "
        "avoided and no fallback entry is left"
    ]

    # A chain with one allowed entry left is enough, even where the first
    # entry is avoided too, and an avoided fallback entry is carried.
    def chain_left(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-5-5", "claude-opus-5"]
        registry["claude"]["catalog"]["opus"]["fallback"] = [
            "claude-opus-5",
            "claude-opus-4-5",
        ]

    assert _findings(chain_left) == []

    # An avoid entry nothing carries.
    def avoid_nothing(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-9"]

    assert _findings(avoid_nothing) == [
        "claude avoid has 'claude-opus-9', which avoids nothing: no claude "
        "catalog model or fallback names it"
    ]

    # A fallback entry is carried, so an avoid entry naming it is not idle.
    def avoid_fallback(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-4-5"]
        registry["claude"]["catalog"]["opus"]["fallback"] = ["claude-opus-4-5"]

    assert _findings(avoid_fallback) == []

    # A string where a list belongs, for each key.
    def string_fallback(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"]["fallback"] = "claude-opus-5"

    assert _findings(string_fallback) == [
        "claude catalog 'opus' fallback must be a list of model ID strings"
    ]

    def string_avoid(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = "claude-opus-5-5"

    assert _findings(string_avoid) == [
        "claude avoid must be a list of model ID strings"
    ]

    # A list with a non-string entry is one finding, not a second per entry.
    def mixed_avoid(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude-opus-5-5", 4]

    assert _findings(mixed_avoid) == ["claude avoid must be a list of model ID strings"]

    # A malformed ID in either list, against the vendor the entry names.
    def malformed_fallback(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"]["fallback"] = ["claude opus 5"]

    assert _findings(malformed_fallback) == [
        "claude catalog 'opus' fallback has 'claude opus 5', which is not a "
        "well-formed claude model ID for vendor 'anthropic'"
    ]

    def malformed_avoid(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["claude opus 5"]

    assert _findings(malformed_avoid) == [
        "claude avoid has 'claude opus 5', which is not a well-formed claude model ID"
    ]

    # A fable entry may fall back to another family's ID, as the committed
    # registry does.
    def fable_falls_back(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["fable"] = {
            "model": "claude-fable-5-1",
            "vendor": "anthropic",
            "price": [10.0, 50.0],
            "opt_in": True,
            "fallback": ["claude-opus-5-5"],
        }
        registry["claude"]["avoid"] = ["claude-fable-5-1"]

    assert _findings(fable_falls_back) == []

    # A fallback entry is checked against its own vendor: an OpenAI ID under
    # an Anthropic entry is malformed.
    def foreign_fallback(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"]["fallback"] = ["gpt-6"]

    assert _findings(foreign_fallback) == [
        "claude catalog 'opus' fallback has 'gpt-6', which is not a "
        "well-formed claude model ID for vendor 'anthropic'"
    ]

    # An avoid entry has no vendor of its own, so it is well formed only for
    # a vendor the harness has an ID form for: an OpenAI ID has none in Claude.
    def foreign_avoid(registry: dict[str, Any]) -> None:
        registry["claude"]["avoid"] = ["gpt-6"]

    assert _findings(foreign_avoid) == [
        "claude avoid has 'gpt-6', which is not a well-formed claude model ID"
    ]

    # Without a usable catalog the catalog's own finding stands alone: a
    # well-formed avoid entry is not also reported, and a malformed avoid
    # list is still reported rather than hidden behind it.
    def empty_catalog(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"] = {}
        registry["claude"]["avoid"] = ["claude-opus-5-5"]

    assert [f for f in _findings(empty_catalog) if "avoid" in f] == []

    def no_catalog_bad_avoid(registry: dict[str, Any]) -> None:
        del registry["claude"]["catalog"]
        registry["claude"]["avoid"] = "claude-opus-5-5"

    assert "claude avoid must be a list of model ID strings" in _findings(
        no_catalog_bad_avoid
    )


def test_committed_registry() -> None:
    """The registry this repository ships is complete in every rendering,
    and holds the profiles its selection keeps."""
    registry = step_models.load_registry(REGISTRY)
    assert step_models.check_registry(registry) == []
    # init and openspec-configure may change the default, so it is held to
    # the profiles defined rather than to the template's choice.
    assert registry["default_profile"] in registry["claude"]["profiles"]
    assert sorted(registry["claude"]["profiles"]) == sorted(PROFILES)


@NEEDS_OPENSPEC
def test_committed_registry_roles_and_delegate() -> None:
    """With the openspec module, the registry lists every role a skill or
    the task loop names, and sets `delegate` to `auto`."""
    registry = step_models.load_registry(REGISTRY)
    assert registry["delegate"] == "auto"
    assert registry["roles"] == [
        "configure",
        "explore",
        "propose",
        "refine",
        "grill",
        "update",
        "implement",
        "review",
        "drive",
        "verify",
        "walkthrough",
        "archive",
    ]


def test_committed_registry_avoids_nothing() -> None:
    """The template avoids no Claude model, and gives each Claude catalog
    entry the older IDs that stand in for it, best first. Codex and Copilot
    carry neither key."""
    registry = step_models.load_registry(REGISTRY)
    claude = registry["claude"]
    assert claude["avoid"] == []
    assert {alias: entry["fallback"] for alias, entry in claude["catalog"].items()} == {
        "fable": ["claude-opus-5-5", "claude-opus-5", "claude-opus-4-7"],
        "opus": [
            "claude-opus-5",
            "claude-opus-4-7",
            "claude-opus-4-6",
            "claude-opus-4-5",
        ],
        "sonnet": ["claude-sonnet-5", "claude-sonnet-4-6", "claude-sonnet-4-5"],
        "haiku": ["claude-haiku-4-5"],
    }
    for harness in ("codex", "copilot"):
        assert "avoid" not in registry[harness]
        for entry in registry[harness]["catalog"].values():
            assert "fallback" not in entry


def _add_fable(registry: dict[str, Any]) -> None:
    """Marks Fable an opt-in model in the registry's Claude catalog."""
    registry["claude"]["catalog"]["fable"] = {
        "model": "claude-fable-5-1",
        "vendor": "anthropic",
        "price": [10.0, 50.0],
        "opt_in": True,
    }


def test_opt_in_models() -> None:
    """A model marked opt_in is never recommended, and only an opt-in profile
    may name it. A profile that is not opt-in and names one is refused with the
    names of the profiles that may, whatever the selection keeps; a person
    reaches the model by a flag."""

    def in_best(registry: dict[str, Any]) -> None:
        _add_fable(registry)
        registry["claude"]["profiles"]["best"]["review"]["model"] = "fable"

    allowed = (
        "only " + ", ".join(step_models.OPT_IN_PROFILES) + " may name it"
        if step_models.OPT_IN_PROFILES
        else "no profile may name it"
    )
    assert _findings(in_best) == [
        "claude profile 'best' role 'review' names 'fable', which is opt-in; " + allowed
    ]

    def not_a_flag(registry: dict[str, Any]) -> None:
        registry["claude"]["catalog"]["opus"]["opt_in"] = "yes"

    assert _findings(not_a_flag) == [
        "claude catalog 'opus' has opt_in 'yes'; true or false"
    ]

    # The committed catalogs mark Fable and GPT Astra, and only a profile the
    # checker lists as opt-in names one of them.
    registry = step_models.load_registry(REGISTRY)
    for harness, opt_in_aliases in (
        ("claude", {"fable"}),
        ("codex", {"astra"}),
        ("copilot", {"fable", "astra"}),
    ):
        catalog = registry[harness]["catalog"]
        assert step_models.opt_in_models(catalog) == opt_in_aliases, harness
        for name, profile in registry[harness]["profiles"].items():
            named = {choice["model"] for choice in profile.values()}
            assert bool(named & opt_in_aliases) == (
                name in step_models.OPT_IN_PROFILES
            ), (harness, name)

    # Asked for by a flag on the command, it resolves in every render.
    (choice,) = step_models.resolve(
        registry, "claude", ["explore"], flags={"explore": "fable"}
    )
    assert (choice.model, choice.source) == ("fable", "flag")


def test_opt_in_frontier() -> None:
    """Where the advanced-runs module keeps `frontier`, it is the one profile
    that may name an opt-in model, and naming it reaches the model; a default
    profile may not be it."""

    def in_frontier(registry: dict[str, Any]) -> None:
        _add_fable(registry)
        registry["claude"]["profiles"]["frontier"]["review"]["model"] = "fable"

    assert _findings(in_frontier) == []

    def frontier_default(registry: dict[str, Any]) -> None:
        registry["default_profile"] = "frontier"

    assert _findings(frontier_default) == [
        "default_profile 'frontier' is opt-in; a person names it, it is never "
        "the default"
    ]

    registry = step_models.load_registry(REGISTRY)
    (choice,) = step_models.resolve(
        registry, "claude", ["explore"], change_profile="frontier"
    )
    assert (choice.model, choice.source) == ("fable", "profile frontier")


@NEEDS_OPENSPEC
def test_codex_and_copilot_catalogs() -> None:
    """Codex and Copilot carry their own catalogs and every profile, so
    a step in either resolves a model of its own rather than none."""
    registry = step_models.load_registry(REGISTRY)
    assert step_models._harnesses(registry) == ["claude", "codex", "copilot"]
    (choice,) = step_models.resolve(registry, "codex", ["refine"])
    assert (choice.model, choice.model_id, choice.source) == (
        "sol",
        "gpt-6.1-sol",
        "profile balanced",
    )
    (choice,) = step_models.resolve(registry, "copilot", ["implement"])
    assert (choice.model, choice.model_id) == ("sonnet", "Claude Sonnet 5.5")
    (choice,) = step_models.resolve(
        registry, "codex", ["review"], flags={"review": "astra"}
    )
    assert (choice.model_id, choice.source) == ("gpt-6-astra", "flag")


@NEEDS_OPENSPEC
def test_refine_and_grill_roles() -> None:
    """Grilling interviews about a plan the way explore thinks it through,
    so it takes explore's model in every profile; refine and grill resolve
    like any other role."""
    registry = step_models.load_registry(REGISTRY)
    profiles = registry["claude"]["profiles"]
    for name, profile in profiles.items():
        assert profile["grill"] == profile["explore"], name
    for profile in profiles:
        choices = step_models.resolve(
            registry, "claude", ["refine", "grill"], profile=profile
        )
        assert [c.role for c in choices] == ["refine", "grill"]
        assert all(c.model_id and c.effort for c in choices)


@NEEDS_OPENSPEC
def test_configure_role() -> None:
    """Configuring interviews a person about the repository's defaults, and
    resolves like any other role; the default profile gives it Sonnet."""
    registry = step_models.load_registry(REGISTRY)
    assert registry["roles"][0] == "configure"
    (choice,) = step_models.resolve(registry, "claude", ["configure"])
    assert (choice.role, choice.model_id, choice.effort) == (
        "configure",
        "claude-sonnet-5-5",
        "medium",
    )


@NEEDS_OPENSPEC
def test_drive_role() -> None:
    """Every profile names a model for `drive`, the subagent that diagnoses
    and fixes a failing check on a full-unattended run's pull request. A
    profile that leaves it out is a finding, so the role cannot be half
    added, and the role resolves like any other."""
    registry = step_models.load_registry(REGISTRY)
    assert "drive" in registry["roles"]
    profiles = registry["claude"]["profiles"]
    assert all("drive" in profile for profile in profiles.values())

    # The models chosen: a cheap one where the fix is mechanical, the
    # strongest where a wrong fix is expensive to undo on a pull request.
    assert [
        profiles[name]["drive"]["model"] for name in ("economy", "guarded", "best")
    ] == [
        "haiku",
        "sonnet",
        "opus",
    ]

    # A profile that names every other role but not this one is reported.
    del profiles["guarded"]["drive"]
    findings = step_models.check_registry(registry)
    assert len(findings) == 1
    assert "guarded" in findings[0] and "drive" in findings[0]

    # It resolves like any other role, on the default profile.
    (choice,) = step_models.resolve(
        step_models.load_registry(REGISTRY), "claude", ["drive"]
    )
    assert (choice.role, choice.model, choice.model_id, choice.effort) == (
        "drive",
        "sonnet",
        "claude-sonnet-5-5",
        "high",
    )


def test_check_command(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """`check` reads the committed registry by default, and any registry
    the flag names; it reports each finding on stderr and exits 1."""
    assert step_models.main(["check"]) == 0
    assert "registry is complete" in capsys.readouterr().out

    broken = tmp_path / "models.toml"
    broken.write_text(
        'checked = 2026-10-11\ndefault_profile = "fast"\nroles = ["review"]\n',
        encoding="utf-8",
    )
    assert step_models.main(["check", "--registry", str(broken)]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert f"default_profile 'fast' is not one of {KEPT}" in (captured.err)
    assert "the registry defines no harness" in captured.err

    # A registry that is not there, or is not TOML, is reported too.
    missing = tmp_path / "absent.toml"
    assert step_models.main(["check", "--registry", str(missing)]) == 1
    assert "absent.toml" in capsys.readouterr().err


def test_models_check_is_a_phony_gate_target() -> None:
    """The check runs from the gate, and `make` never mistakes it for a
    file: a target left out of .PHONY reports "nothing to be done" the
    moment a path of that name appears, and the gate silently loses it."""
    assert "models-check" in parse_steps(targets.steps_text(ROOT))["test"]
    makefile = ROOT / "Makefile"
    if makefile.exists():  # a repository without one maps the target instead
        text = makefile.read_text(encoding="utf-8")
        assert "models-check" in _prerequisites(text, ".PHONY")


def _prerequisites(makefile: str, target: str) -> list[str]:
    """The prerequisites of `target` in `makefile`, with continuation lines
    joined and each `$(VAR)` reference expanded from its `VAR :=` or
    `VAR =` definition and its `VAR +=` additions, so a gate written as
    `test: $(TESTS)` reads the same as one listing its targets inline."""
    joined = makefile.replace("\\\n", " ")
    variables: dict[str, str] = {}
    for name, operator, value in re.findall(
        r"^([A-Za-z_][A-Za-z0-9_]*)\s*(\+=|:=|=)\s*(.*)$", joined, re.MULTILINE
    ):
        prior = variables.get(name, "") if operator == "+=" else ""
        variables[name] = f"{prior} {value}"
    line = re.search(rf"^{re.escape(target)}:(?!=)(.*)$", joined, re.MULTILINE)
    assert line is not None, f"the Makefile has no {target} target"
    words = line.group(1).split("##", 1)[0].split()
    expanded: list[str] = []
    while words:
        word = words.pop(0)
        reference = re.fullmatch(r"\$\(([A-Za-z_][A-Za-z0-9_]*)\)", word)
        if reference:
            words[:0] = variables.get(reference.group(1), "").split()
        else:
            expanded.append(word)
    return expanded


def test_load_local(tmp_path: Path) -> None:
    """A person's own overrides: a profile, and per harness a role's alias
    or a table with its model and effort. Absent reads as no overrides;
    anything malformed is a ValueError naming the file."""
    missing = tmp_path / "models.local.toml"
    assert step_models.load_local(missing) == {}

    local = tmp_path / "local.toml"
    local.write_text(
        'profile = "economy"\n'
        "[claude]\n"
        'review = "fable"\n'
        'implement = { model = "opus", effort = "xhigh" }\n',
        encoding="utf-8",
    )
    assert step_models.load_local(local) == {
        "profile": "economy",
        "claude": {
            "review": "fable",
            "implement": {"model": "opus", "effort": "xhigh"},
        },
    }

    # Not TOML at all, reported by path rather than raised as a parse error.
    broken = tmp_path / "broken.toml"
    broken.write_text("profile = economy\n", encoding="utf-8")
    with pytest.raises(ValueError, match="broken.toml"):
        step_models.load_local(broken)

    # A directory in its place is not a readable file.
    directory = tmp_path / "directory.toml"
    directory.mkdir()
    with pytest.raises(ValueError, match="is not a readable file"):
        step_models.load_local(directory)

    # The repository ignores a person's local file, so one is never
    # committed by accident.
    ignored = (REGISTRY.parent.parent / ".gitignore").read_text(encoding="utf-8")
    assert ".agents/models.local.toml" in ignored


def test_resolution() -> None:
    """A role's model comes from the first source that names one: a flag,
    a session override, the person's local file, then the profile. The
    effort belongs to the role, and the local file may set it alone."""
    registry = _registry()

    # The profile decides where nothing else names a model, and says so.
    assert step_models.resolve(registry, "claude", ["implement", "review"]) == [
        step_models.Choice(
            "implement", "haiku", "claude-haiku-4-5", "high", "profile guarded"
        ),
        step_models.Choice(
            "review", "opus", "claude-opus-5-5", "high", "profile guarded"
        ),
    ]

    # A flag beats a session override, which beats the local file.
    local = {"claude": {"review": "haiku"}}
    choices = step_models.resolve(
        registry,
        "claude",
        ["review"],
        local=local,
        session={"review": "opus"},
        flags={"review": "haiku"},
    )
    assert (choices[0].model, choices[0].source) == ("haiku", "flag")

    choices = step_models.resolve(
        registry, "claude", ["review"], local=local, session={"review": "opus"}
    )
    assert (choices[0].model, choices[0].source) == ("opus", "session")

    choices = step_models.resolve(registry, "claude", ["review"], local=local)
    assert (choices[0].model, choices[0].source) == ("haiku", "local")

    # The local file may set an effort alone: the model stays the
    # profile's, the effort is the person's.
    choices = step_models.resolve(
        registry,
        "claude",
        ["implement"],
        local={"claude": {"implement": {"effort": "max"}}},
    )
    assert choices[0].model == "haiku"
    assert choices[0].source == "profile guarded"
    assert choices[0].effort == "max"

    # A named profile is used instead of the registry's default.
    choices = step_models.resolve(registry, "claude", ["review"], profile="economy")
    assert (choices[0].model, choices[0].effort, choices[0].source) == (
        "haiku",
        "high",
        "profile economy",
    )

    # Another harness's overrides are not this harness's.
    choices = step_models.resolve(
        registry, "claude", ["review"], local={"codex": {"review": "haiku"}}
    )
    assert choices[0].source == "profile guarded"

    # `--selected` keeps the session's own model for every role.
    assert step_models.resolve(
        registry, "claude", ["implement", "review"], selected=True
    ) == [
        step_models.Choice("implement", "inherit", None, None, "selected"),
        step_models.Choice("review", "inherit", None, None, "selected"),
    ]

    # An incomplete registry is never resolved against.
    broken = copy.deepcopy(registry)
    del broken["claude"]["profiles"]["guarded"]["review"]
    with pytest.raises(ValueError, match="the registry is incomplete"):
        step_models.resolve(broken, "claude", ["review"])


def _avoiding(avoid: list[str], fallback: list[str]) -> dict[str, Any]:
    """The two-role registry, avoiding `avoid` with `opus` falling back to
    `fallback`."""
    registry = _registry()
    registry["claude"]["avoid"] = avoid
    registry["claude"]["catalog"]["opus"]["fallback"] = fallback
    return registry


def test_resolve_substitutes_avoided(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """An alias whose model the harness avoids resolves to the first fallback
    entry the harness does not avoid, whichever source chose the alias. The
    alias and the effort stay, and the source names the substitute. A role
    whose own model is allowed resolves as before, even where a fallback
    entry is avoided, and `--selected` is unaffected."""
    registry = _avoiding(["claude-opus-5-5"], ["claude-opus-5"])
    avoided_review = step_models.Choice(
        "review",
        "opus",
        "claude-opus-5",
        "high",
        "profile guarded; avoided -> claude-opus-5",
    )
    # The profile gives review `opus`: the substitute, with the profile's effort.
    assert step_models.resolve(registry, "claude", ["review"]) == [avoided_review]
    # The role on `haiku` is not avoided, so it resolves as it did.
    assert step_models.resolve(registry, "claude", ["implement"]) == [
        step_models.Choice(
            "implement", "haiku", "claude-haiku-4-5", "high", "profile guarded"
        )
    ]
    # A named profile that gives `opus` is substituted the same way.
    (choice,) = step_models.resolve(registry, "claude", ["review"], profile="best")
    assert (choice.model, choice.model_id, choice.source) == (
        "opus",
        "claude-opus-5",
        "profile best; avoided -> claude-opus-5",
    )
    # Each source that can choose the alias appends its own name.
    (choice,) = step_models.resolve(
        registry, "claude", ["review"], flags={"review": "opus"}
    )
    assert (choice.model, choice.model_id, choice.source) == (
        "opus",
        "claude-opus-5",
        "flag; avoided -> claude-opus-5",
    )
    (choice,) = step_models.resolve(
        registry, "claude", ["review"], session={"review": "opus"}
    )
    assert choice.source == "session; avoided -> claude-opus-5"
    (choice,) = step_models.resolve(
        registry, "claude", ["review"], local={"claude": {"review": "opus"}}
    )
    assert choice.source == "local; avoided -> claude-opus-5"
    # A local effort still applies to the substitute.
    (choice,) = step_models.resolve(
        registry,
        "claude",
        ["review"],
        local={"claude": {"review": {"model": "opus", "effort": "max"}}},
    )
    assert (choice.model_id, choice.effort) == ("claude-opus-5", "max")
    # `--selected` keeps the session's model whatever is avoided.
    assert step_models.resolve(registry, "claude", ["review"], selected=True) == [
        step_models.Choice("review", "inherit", None, None, "selected")
    ]

    # The first fallback entry is avoided too: the next allowed one is used.
    chained = _avoiding(
        ["claude-opus-5-5", "claude-opus-5"], ["claude-opus-5", "claude-opus-4-5"]
    )
    (choice,) = step_models.resolve(chained, "claude", ["review"])
    assert (choice.model, choice.model_id, choice.source) == (
        "opus",
        "claude-opus-4-5",
        "profile guarded; avoided -> claude-opus-4-5",
    )

    # Only a fallback entry is avoided: the alias's own model is allowed, so
    # the role resolves as it would with nothing avoided.
    fallback_only = _avoiding(["claude-opus-5"], ["claude-opus-5"])
    assert step_models.resolve(fallback_only, "claude", ["review"]) == [
        step_models.Choice(
            "review", "opus", "claude-opus-5-5", "high", "profile guarded"
        )
    ]

    # The committed registry avoids nothing, so no source names it.
    committed = step_models.load_registry(REGISTRY)
    for profile in PROFILES:
        for choice in step_models.resolve(
            committed, "claude", list(committed["roles"]), profile=profile
        ):
            assert "avoided" not in choice.source, (profile, choice)

    # The command prints the substitute from a registry that avoids a model.
    registry_text = REGISTRY.read_text(encoding="utf-8")
    avoid_line = "[claude]\navoid = []"
    chain_line = 'fallback = ["claude-opus-5", "claude-opus-4-7", "claude-opus-4-6", "claude-opus-4-5"]'
    assert registry_text.count(avoid_line) == 1
    assert registry_text.count(chain_line) == 1
    avoiding_file = tmp_path / "models.toml"
    avoiding_file.write_text(
        registry_text.replace(
            avoid_line, '[claude]\navoid = ["claude-opus-5-5"]'
        ).replace(chain_line, 'fallback = ["claude-opus-5"]'),
        encoding="utf-8",
    )
    local = tmp_path / "local.toml"
    local.write_text("", encoding="utf-8")
    base = ["resolve", "--harness", "claude", "--local", str(local)]
    base += ["--registry", str(avoiding_file)]
    assert step_models.main([*base, "--roles", "explore", "--set", "explore=opus"]) == 0
    assert capsys.readouterr().out == (
        "explore\topus\tclaude-opus-5\thigh\tflag; avoided -> claude-opus-5\n"
    )
    assert step_models.main([*base, "--roles", "explore", "--selected"]) == 0
    assert capsys.readouterr().out == "explore\tinherit\t-\t-\tselected\n"

    # The generated adapter still names the alias, not the substitute.
    assert step_models.adapter_frontmatter(registry, "claude", "review") == [
        "model: opus",
        "effort: high",
    ]


def test_profile_precedence() -> None:
    """The profile is the first of --profile, the change's own line, the
    local file's, then the registry's default; an unknown one is reported
    with the source that named it."""
    registry = _registry()

    def profile_of(**kwargs: Any) -> str:
        return step_models.resolve(registry, "claude", ["review"], **kwargs)[0].source

    assert profile_of() == "profile guarded"
    assert profile_of(local={"profile": "economy"}) == "profile economy"
    assert (
        profile_of(local={"profile": "economy"}, change_profile="best")
        == "profile best"
    )
    assert (
        profile_of(profile="economy", change_profile="best", local={"profile": "best"})
        == "profile economy"
    )

    # An unknown profile names where it came from, so a typo is traced to
    # the flag, the change or the person's file rather than guessed at.
    for kwargs, source in (
        ({"profile": "swift"}, "--profile"),
        ({"change_profile": "swift"}, "the change"),
        ({"local": {"profile": "swift"}}, "the local file"),
    ):
        with pytest.raises(ValueError) as error:
            step_models.resolve(registry, "claude", ["review"], **kwargs)
        assert "swift" in str(error.value)
        assert source in str(error.value)
        assert KEPT in str(error.value)

    # An outranked profile is validated too, like an outranked alias.
    with pytest.raises(ValueError) as error:
        step_models.resolve(
            registry,
            "claude",
            ["review"],
            profile="economy",
            change_profile="blanced",
        )
    assert "blanced" in str(error.value)
    assert "the change" in str(error.value)

    # The winning profile decides the model and the effort, not only the
    # label on the source.
    choices = step_models.resolve(registry, "claude", ["review"], change_profile="best")
    assert (choices[0].model, choices[0].effort) == ("opus", "xhigh")
    choices = step_models.resolve(
        registry, "claude", ["implement"], local={"profile": "economy"}
    )
    assert (choices[0].model, choices[0].effort) == ("haiku", "medium")

    # A local file whose profile is not a name at all is reported too.
    with pytest.raises(ValueError, match="must be a profile name"):
        step_models.resolve(registry, "claude", ["review"], local={"profile": 3})

    # An empty local profile is no choice, not an unknown one.
    assert profile_of(local={"profile": ""}) == "profile guarded"


def test_every_override_is_validated() -> None:
    """A typo is reported wherever it came from, even where a higher
    source outranks it: a silently beaten override is a typo that comes
    back later, on the run where nothing outranks it."""
    registry = _registry()

    # An unknown alias in an outranked session override.
    with pytest.raises(ValueError) as error:
        step_models.resolve(
            registry,
            "claude",
            ["review"],
            session={"review": "onus"},
            flags={"review": "opus"},
        )
    assert "onus" in str(error.value)
    assert "session" in str(error.value)

    # An unknown alias in the local file, for a role nobody asked about.
    with pytest.raises(ValueError, match="local"):
        step_models.resolve(
            registry, "claude", ["review"], local={"claude": {"implement": "gpt9"}}
        )

    # A role the registry does not list, whether asked for or overridden.
    with pytest.raises(ValueError, match="no role 'deploy'"):
        step_models.resolve(registry, "claude", ["deploy"])
    with pytest.raises(ValueError, match="no role 'deploy'"):
        step_models.resolve(registry, "claude", ["review"], flags={"deploy": "opus"})

    # A harness the registry does not carry.
    with pytest.raises(ValueError, match="no harness 'gemini'"):
        step_models.resolve(registry, "gemini", ["review"])

    # A local file whose shape is wrong: an unknown top-level key, a
    # harness that is not a table, an unknown role, an entry that is
    # neither an alias nor a table, and an unknown effort.
    for local, expected in (
        ({"reviewer": "opus"}, "unknown key 'reviewer'"),
        ({"claude": "opus"}, "must be a table of roles"),
        ({"claude": {"deploy": "opus"}}, "role 'deploy'"),
        ({"claude": {"review": 3}}, "must be an alias or"),
        ({"claude": {"review": {"effort": "huge"}}}, "effort 'huge'"),
    ):
        with pytest.raises(ValueError, match=expected):
            step_models.resolve(registry, "claude", ["review"], local=local)

    # An override under another harness is validated too: the file is one
    # file, and a typo in it is a typo wherever it sits.
    with pytest.raises(ValueError, match="role 'deploy'"):
        step_models.resolve(
            registry, "claude", ["review"], local={"codex": {"deploy": "opus"}}
        )

    # `--selected` keeps the session's model and still validates: an
    # override that would have been wrong is still wrong.
    with pytest.raises(ValueError, match="onus"):
        step_models.resolve(
            registry, "claude", ["review"], flags={"review": "onus"}, selected=True
        )


@NEEDS_OPENSPEC
def test_resolve_command(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """One tab-separated line per role: role, alias, model ID, effort and
    source, with `-` where --selected leaves the model to the session."""
    local = tmp_path / "local.toml"
    local.write_text("", encoding="utf-8")

    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "implement,review",
                "--local",
                str(local),
            ]
        )
        == 0
    )
    lines = capsys.readouterr().out.splitlines()
    assert [line.split("\t")[0] for line in lines] == ["implement", "review"]
    assert all(len(line.split("\t")) == 5 for line in lines)
    assert lines[1].endswith("profile balanced")

    # A flag, a session override and a profile, each reported as itself.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "implement,review,archive",
                "--local",
                str(local),
                "--profile",
                "economy",
                "--set",
                "review=fable",
                "--session",
                "implement=opus",
            ]
        )
        == 0
    )
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].split("\t")[1:] == ["opus", "claude-opus-5-5", "high", "session"]
    assert lines[1].split("\t")[1] == "fable"
    assert lines[1].split("\t")[4] == "flag"
    assert lines[2].split("\t")[4] == "profile economy"

    # `--selected` keeps the session's model and says so.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "verify",
                "--local",
                str(local),
                "--selected",
            ]
        )
        == 0
    )
    assert capsys.readouterr().out == "verify\tinherit\t-\t-\tselected\n"

    # An unknown role, alias or profile is an error on stderr, not a
    # resolved model.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "deploy",
                "--local",
                str(local),
            ]
        )
        == 1
    )
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "no role 'deploy'" in captured.err

    # A malformed local file is reported by its own path, not the
    # registry's: the registry is the committed, checked file, and naming
    # it sends the reader to the wrong place.
    broken = tmp_path / "models.local.toml"
    broken.write_text('[claude]\ndeploy = "opus"\n', encoding="utf-8")
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "review",
                "--local",
                str(broken),
            ]
        )
        == 1
    )
    message = capsys.readouterr().err
    assert str(broken) in message
    assert "models.toml:" not in message

    # An unknown role names where it was asked for.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "review",
                "--local",
                str(local),
                "--session",
                "deploy=opus",
            ]
        )
        == 1
    )
    message = capsys.readouterr().err
    assert "no role 'deploy'" in message
    assert "session" in message

    # The change's profile reaches the resolver through its own flag,
    # which is the one the task loop passes.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "archive",
                "--local",
                str(local),
                "--change-profile",
                "best",
            ]
        )
        == 0
    )
    assert capsys.readouterr().out.split("\t")[1:] == [
        "haiku",
        "claude-haiku-5-5",
        "medium",
        "profile best\n",
    ]

    # A --set that is not <role>=<alias>, and no roles at all.
    assert (
        step_models.main(
            [
                "resolve",
                "--harness",
                "claude",
                "--roles",
                "review",
                "--local",
                str(local),
                "--set",
                "fable",
            ]
        )
        == 1
    )
    assert "--set expects <role>=<alias>" in capsys.readouterr().err
    assert (
        step_models.main(
            ["resolve", "--harness", "claude", "--roles", " ,", "--local", str(local)]
        )
        == 1
    )
    assert "--roles names no roles" in capsys.readouterr().err


@NEEDS_OPENSPEC
def test_light_profile() -> None:
    """`light` is the profile for a mechanical, fully specified change: the
    smallest model types the tasks and writes the proposal, and no role
    runs on Opus; review and verify never drop below the middle model."""
    profiles = step_models.load_registry(REGISTRY)["claude"]["profiles"]
    light = profiles["light"]
    assert light["implement"]["model"] == "haiku"
    assert light["propose"]["model"] == "haiku"
    assert all(choice["model"] != "opus" for choice in light.values())
    assert light["review"]["model"] == "sonnet"
    assert light["verify"]["model"] == "sonnet"


@NEEDS_OPENSPEC
def test_default_profile() -> None:
    """The default is `balanced`, Opus where a plan or a review is decided
    and Sonnet typing the code, and its Claude models are the owner's
    table's."""
    registry = step_models.load_registry(REGISTRY)
    assert registry["default_profile"] == "balanced"
    balanced = registry["claude"]["profiles"]["balanced"]
    column = TABLE_ORDER.index("balanced")
    for role, cells in TABLE.items():
        model, effort = cells.split("|")[column].split()
        assert balanced[role] == {"model": model, "effort": effort}, role
    (choice,) = step_models.resolve(registry, "claude", ["implement"])
    assert (choice.model, choice.source) == ("sonnet", "profile balanced")


@NEEDS_OPENSPEC
def test_profile_table() -> None:
    """Every Claude and Copilot cell is the owner's table's, every Codex
    cell its tier mapping, in every profile the selection keeps."""
    registry = step_models.load_registry(REGISTRY)
    # The checker's list is the table's order, narrowed to the profiles the
    # selection keeps, and always holds the four speed-tier profiles.
    assert list(step_models.PROFILES) == [
        name for name in TABLE_ORDER if name in step_models.PROFILES
    ]
    assert {"economy", "guarded", "best"} <= set(step_models.PROFILES)
    for harness in ("claude", "copilot", "codex"):
        profiles = registry[harness]["profiles"]
        assert list(profiles) == PROFILES, harness
        for name in PROFILES:
            column = TABLE_ORDER.index(name)
            for role, cells in TABLE.items():
                model, effort = cells.split("|")[column].split()
                if harness == "codex":
                    model = CODEX[model]
                assert profiles[name][role] == {
                    "model": model,
                    "effort": effort,
                }, (harness, name, role)


def _display(model_id: str) -> str:
    """`claude-sonnet-5-5` as the guide writes it, `Sonnet 5.5`."""
    name, *version = model_id.removeprefix("claude-").split("-")
    return f"{name.capitalize()} {'.'.join(version)}"


def _check_guide_table(header: str, names: tuple[str, ...]) -> None:
    """The guide's role table under `header` carries every role in the
    registry's order, one row each, and each row names the model the registry
    gives that role in each of the profile columns `names`."""
    registry = step_models.load_registry(REGISTRY)
    claude = registry["claude"]
    lines = GUIDE.read_text(encoding="utf-8").splitlines()
    start = next(i for i, line in enumerate(lines) if line.startswith(header))
    columns = [cell.strip() for cell in lines[start].strip("|").split("|")]
    assert columns == ["Role", *names]
    rows = []
    for line in lines[start + 2 :]:
        if not line.startswith("|"):
            break
        rows.append([cell.strip() for cell in line.strip("|").split("|")])
    assert rows
    assert [row[0] for row in rows] == registry["roles"]
    for role, *cells in rows:
        for name, cell in zip(names, cells, strict=True):
            alias = claude["profiles"][name][role]["model"]
            assert cell == _display(claude["catalog"][alias]["model"]), (role, name)


@NEEDS_OPENSPEC
def test_the_guide_states_the_speed_tier_profiles() -> None:
    _check_guide_table("| Role | economy", ("economy", "guarded", "balanced", "best"))


@NEEDS_OPENSPEC
def test_the_guide_states_the_extra_profiles() -> None:
    _check_guide_table("| Role | light", ("light", "strong", "frontier"))


def test_delegate(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """The local file's `delegate` beats the registry's; both are
    validated, the outranked one too, and the command prints the value and
    its source."""
    registry = _registry()
    assert step_models.resolve_delegate(registry) == ("auto", "registry")
    assert step_models.resolve_delegate(registry, {"delegate": "off"}) == (
        "off",
        "local",
    )
    with pytest.raises(ValueError, match="local file's delegate 'never'"):
        step_models.resolve_delegate(registry, {"delegate": "never"})
    broken = copy.deepcopy(registry)
    broken["delegate"] = "sometimes"
    with pytest.raises(ValueError, match="registry's delegate 'sometimes'"):
        step_models.resolve_delegate(broken, {"delegate": "off"})

    # A local file that sets it alongside role overrides is still read.
    local = tmp_path / "models.local.toml"
    local.write_text('delegate = "off"\n\n[claude]\nreview = "opus"\n')
    assert step_models.main(["delegate", "--local", str(local)]) == 0
    assert capsys.readouterr().out == "off\tlocal\n"
    assert step_models.main(["delegate", "--local", str(tmp_path / "none.toml")]) == 0
    # The committed registry sets `delegate` only with the openspec module; a
    # registry without it reads as `auto` from the default.
    source = "registry" if OPENSPEC else "default"
    assert capsys.readouterr().out == f"auto\t{source}\n"
    (choice,) = step_models.resolve(
        registry, "claude", ["review"], local=step_models.load_local(local)
    )
    assert (choice.model, choice.source) == ("opus", "local")


def test_a_registry_without_delegate_reads_as_auto(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A registry that lists no `delegate` is complete, reads as `auto`
    with the source `default`, and a local file still overrides it; the
    command never reads a local file that is absent."""
    text = REGISTRY.read_text(encoding="utf-8")
    without = re.sub(r"(?m)^delegate = .*\n", "", text)
    assert not re.search(r"(?m)^delegate = ", without)
    copy_path = tmp_path / "models.toml"
    copy_path.write_text(without, encoding="utf-8")
    registry = step_models.load_registry(copy_path)
    assert "delegate" not in registry

    assert step_models.check_registry(registry) == []
    assert step_models.resolve_delegate(registry) == ("auto", "default")
    assert step_models.resolve_delegate(registry, {"delegate": "off"}) == (
        "off",
        "local",
    )
    assert (
        step_models.main(
            [
                "delegate",
                "--registry",
                str(copy_path),
                "--local",
                str(tmp_path / "absent.toml"),
            ]
        )
        == 0
    )
    assert capsys.readouterr().out == "auto\tdefault\n"


def test_adapter_frontmatter(capsys: pytest.CaptureFixture[str]) -> None:
    """A generated adapter carries the default profile's model and effort
    for its role, and nothing a person's local file or a change could say."""
    assert step_models.adapter_frontmatter(_registry(), "claude", "review") == [
        "model: opus",
        "effort: high",
    ]
    with pytest.raises(ValueError, match="no role 'deploy'"):
        step_models.adapter_frontmatter(_registry(), "claude", "deploy")
    assert (
        step_models.main(["frontmatter", "--harness", "claude", "--role", "explore"])
        == 0
    )
    assert capsys.readouterr().out == "model: sonnet\neffort: high\n"


OPUS_PIN = "ANTHROPIC_DEFAULT_OPUS_MODEL"
SONNET_PIN = "ANTHROPIC_DEFAULT_SONNET_MODEL"
HAIKU_PIN = "ANTHROPIC_DEFAULT_HAIKU_MODEL"


def _registry_file(tmp_path: Path, avoid: list[str], opus_fallback: list[str]) -> Path:
    """A copy of the committed registry avoiding `avoid`, with the `opus`
    alias's fallback replaced by `opus_fallback`."""
    text = REGISTRY.read_text(encoding="utf-8")
    avoid_line = "[claude]\navoid = []"
    chain_line = 'fallback = ["claude-opus-5", "claude-opus-4-7", "claude-opus-4-6", "claude-opus-4-5"]'
    assert text.count(avoid_line) == 1
    assert text.count(chain_line) == 1
    path = tmp_path / "models.toml"
    path.write_text(
        text.replace(avoid_line, "[claude]\navoid = " + json.dumps(avoid)).replace(
            chain_line, "fallback = " + json.dumps(opus_fallback)
        ),
        encoding="utf-8",
    )
    return path


def _project_settings() -> dict[str, Any]:
    """Settings with keys the generator does not own, and one `env` key it
    does not own either."""
    return {
        "hooks": {
            "SessionStart": [
                {"hooks": [{"type": "command", "command": "bash setup.sh"}]}
            ]
        },
        "permissions": {"allow": ["Bash(make:*)"]},
        "env": {"KEEP_ME": "1"},
    }


def _write_settings(path: Path, settings: Any) -> None:
    path.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")


@pytest.fixture
def claude_config(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """An empty CLAUDE_CONFIG_DIR, so the settings command never reads the
    person's own user settings file."""
    config = tmp_path / "claude-config"
    config.mkdir()
    monkeypatch.setenv("CLAUDE_CONFIG_DIR", str(config))
    return config


def test_settings_pins_per_alias() -> None:
    """An alias is pinned to the first of its model and fallback entries that
    is not avoided, whenever any of them is. An alias with no avoided ID,
    and an alias with no variable such as `fable`, gets no pin."""
    registry = _avoiding(["claude-opus-5-5"], ["claude-opus-5"])
    assert step_models.settings_pins(registry) == {OPUS_PIN: "claude-opus-5"}

    # Only an older entry avoided: the alias keeps its own model.
    older = _avoiding(["claude-opus-5"], ["claude-opus-5"])
    assert step_models.settings_pins(older) == {OPUS_PIN: "claude-opus-5-5"}

    # haiku and sonnet get their own variables.
    registry["claude"]["catalog"]["haiku"]["fallback"] = ["claude-haiku-4-0"]
    registry["claude"]["catalog"]["sonnet"] = {
        "model": "claude-sonnet-5",
        "vendor": "anthropic",
        "price": [3.0, 15.0],
        "fallback": ["claude-sonnet-4-6"],
    }
    registry["claude"]["avoid"] = [
        "claude-opus-5",
        "claude-haiku-4-5",
        "claude-sonnet-5",
    ]
    assert step_models.settings_pins(registry) == {
        OPUS_PIN: "claude-opus-5-5",
        SONNET_PIN: "claude-sonnet-4-6",
        HAIKU_PIN: "claude-haiku-4-0",
    }

    # fable has no variable, so an avoided fable model gets no key.
    fable = _avoiding(["claude-opus-5-5"], ["claude-opus-5"])
    fable["claude"]["catalog"]["fable"] = {
        "model": "claude-opus-5-5",
        "vendor": "anthropic",
        "price": [15.0, 75.0],
        "fallback": ["claude-opus-5"],
    }
    assert step_models.settings_pins(fable) == {OPUS_PIN: "claude-opus-5"}

    # The committed registry avoids nothing, so it pins nothing.
    assert step_models.settings_pins(step_models.load_registry(REGISTRY)) == {}


@pytest.mark.usefixtures("claude_config")
def test_settings_pin(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """`settings` pins an avoided alias to its substitute under `env`, keeps
    every other key and value, removes its pin once the avoidance is lifted,
    and leaves the file untouched where no owned key changes. `--check`
    names what differs and writes nothing."""
    settings_path = tmp_path / "settings.json"
    _write_settings(settings_path, _project_settings())
    avoiding = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(avoiding),
    ]

    # The pin is missing: --check names it and writes nothing.
    before = settings_path.read_bytes()
    assert step_models.main([*command, "--check"]) == 1
    assert capsys.readouterr().err == (
        f"{settings_path}: {OPUS_PIN} is missing; it should be 'claude-opus-5'\n"
    )
    assert settings_path.read_bytes() == before

    # The avoided opus is pinned to its substitute; the other keys are kept.
    assert step_models.main(command) == 0
    expected = _project_settings()
    expected["env"][OPUS_PIN] = "claude-opus-5"
    assert settings_path.read_text(encoding="utf-8") == (
        json.dumps(expected, indent=2) + "\n"
    )
    assert step_models.main([*command, "--check"]) == 0

    # Nothing changes, so the file is not rewritten: its mtime and bytes hold.
    os.utime(settings_path, ns=(1_000_000_000, 1_000_000_000))
    before = settings_path.read_bytes()
    assert step_models.main(command) == 0
    assert settings_path.stat().st_mtime_ns == 1_000_000_000
    assert settings_path.read_bytes() == before

    # An avoided ID that is only an older entry pins the alias to its own model.
    older = _registry_file(tmp_path, ["claude-opus-5"], ["claude-opus-5"])
    assert (
        step_models.main(
            ["settings", "--settings", str(settings_path), "--registry", str(older)]
        )
        == 0
    )
    expected["env"][OPUS_PIN] = "claude-opus-5-5"
    assert settings_path.read_text(encoding="utf-8") == (
        json.dumps(expected, indent=2) + "\n"
    )

    # The avoidance is lifted: the pin goes, and the other env key stays.
    committed = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(REGISTRY),
    ]
    assert step_models.main([*committed, "--check"]) == 1
    assert step_models.main(committed) == 0
    assert settings_path.read_text(encoding="utf-8") == (
        json.dumps(_project_settings(), indent=2) + "\n"
    )
    assert step_models.main([*committed, "--check"]) == 0


@pytest.mark.usefixtures("claude_config")
def test_settings_removes_env_it_empties(tmp_path: Path) -> None:
    """An `env` that held only an owned variable goes when that variable is
    removed; an `env` that was empty to begin with is left as it was."""
    settings = {"hooks": {}, "env": {OPUS_PIN: "claude-opus-5"}}
    assert step_models.apply_pins(settings, {}) == {"hooks": {}}
    assert step_models.apply_pins({"env": {}}, {}) == {"env": {}}
    assert step_models.apply_pins({"hooks": {}}, {OPUS_PIN: "claude-opus-5"}) == {
        "hooks": {},
        "env": {OPUS_PIN: "claude-opus-5"},
    }
    # The input is not changed.
    assert settings == {"hooks": {}, "env": {OPUS_PIN: "claude-opus-5"}}

    settings_path = tmp_path / "settings.json"
    _write_settings(settings_path, settings)
    assert (
        step_models.main(
            [
                "settings",
                "--settings",
                str(settings_path),
                "--registry",
                str(REGISTRY),
            ]
        )
        == 0
    )
    assert settings_path.read_text(encoding="utf-8") == (
        json.dumps({"hooks": {}}, indent=2) + "\n"
    )


@pytest.mark.usefixtures("claude_config")
def test_settings_check_names_each_owned_key(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """`--check` names an owned key that differs from its pin and one that is
    set where no pin is wanted, in key order, and never a key it does not
    own, such as a permission added by hand. It writes nothing."""
    registry = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    settings_path = tmp_path / "settings.json"
    settings = _project_settings()
    settings["env"] = {OPUS_PIN: "claude-opus-4-7", HAIKU_PIN: "claude-haiku-4-5"}
    settings["permissions"]["allow"].append("Bash(hand-added:*)")
    _write_settings(settings_path, settings)
    before = settings_path.read_bytes()
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(registry),
        "--check",
    ]

    assert step_models.main(command) == 1
    assert capsys.readouterr().err == (
        f"{settings_path}: {OPUS_PIN} is 'claude-opus-4-7', but it should be "
        "'claude-opus-5'\n"
        f"{settings_path}: {HAIKU_PIN} is set to 'claude-haiku-4-5', but no "
        "avoided model needs a pin for it\n"
    )
    assert settings_path.read_bytes() == before


@pytest.mark.usefixtures("claude_config")
def test_settings_missing_file(tmp_path: Path) -> None:
    """A missing settings file reads as empty: it is written only where a pin
    is wanted, and otherwise stays absent."""
    absent = tmp_path / "settings.json"
    assert (
        step_models.main(
            ["settings", "--settings", str(absent), "--registry", str(REGISTRY)]
        )
        == 0
    )
    assert not absent.exists()

    registry = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    assert (
        step_models.main(
            ["settings", "--settings", str(absent), "--registry", str(registry)]
        )
        == 0
    )
    assert json.loads(absent.read_text(encoding="utf-8")) == {
        "env": {OPUS_PIN: "claude-opus-5"}
    }


@pytest.mark.usefixtures("claude_config")
def test_settings_rejects_unreadable_files(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A settings file that is not JSON, not an object, or whose `env` is not
    an object is an error, exit 1, and is left as it was."""
    command = ["settings", "--registry", str(REGISTRY)]
    cases = {
        "not valid JSON": "{",
        "not an object": "[]",
        "env not an object": '{"env": []}',
    }
    for name, text in cases.items():
        settings_path = tmp_path / "settings.json"
        settings_path.write_text(text, encoding="utf-8")
        assert step_models.main([*command, "--settings", str(settings_path)]) == 1, name
        assert settings_path.read_text(encoding="utf-8") == text
    assert "is not valid JSON" in capsys.readouterr().err


def test_settings_local_override_warns(
    tmp_path: Path, claude_config: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A `settings.local.json` beside the settings file that sets an owned key
    to another value than its pin, or sets one no pin is wanted for, is named
    in a warning on stderr, under `--check` and when writing alike. The exit
    status is the one the command gives without the file, and the settings
    file is left as the command wrote it."""
    project = tmp_path / ".claude"
    project.mkdir()
    settings_path = project / "settings.json"
    local_path = project / "settings.local.json"
    _write_settings(settings_path, _project_settings())
    registry = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(registry),
    ]
    assert step_models.main(command) == 0
    written = settings_path.read_bytes()
    capsys.readouterr()

    # The local file sets the avoided ID, which the project pins over.
    _write_settings(local_path, {"env": {OPUS_PIN: "claude-opus-5-5"}})
    warning = (
        f"warning: {local_path} sets env {OPUS_PIN} to 'claude-opus-5-5', "
        "which overrides the project's pin 'claude-opus-5'\n"
    )
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == warning
    assert step_models.main(command) == 0
    assert capsys.readouterr().err == warning
    assert settings_path.read_bytes() == written

    # A key the project pins nothing for: the warning says so instead.
    _write_settings(local_path, {"env": {HAIKU_PIN: "claude-haiku-4-5"}})
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == (
        f"warning: {local_path} sets env {HAIKU_PIN} to 'claude-haiku-4-5', "
        "which the project does not pin\n"
    )

    # A stale pin still fails the check with a warning beside it: the warning
    # never turns a finding into a pass.
    _write_settings(local_path, {"env": {OPUS_PIN: "claude-opus-5-5"}})
    stale = _project_settings()
    stale["env"][OPUS_PIN] = "claude-opus-4-5"
    _write_settings(settings_path, stale)
    assert step_models.main([*command, "--check"]) == 1
    err = capsys.readouterr().err
    assert warning in err
    assert OPUS_PIN in err.replace(warning, "")


def test_settings_user_file_warns(
    tmp_path: Path, claude_config: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """The user settings file in `CLAUDE_CONFIG_DIR` is read the same way: on
    the committed registry, which pins nothing, a key it sets is warned about
    and the exit status stays 0."""
    settings_path = tmp_path / "settings.json"
    _write_settings(settings_path, _project_settings())
    _write_settings(
        claude_config / "settings.json", {"env": {HAIKU_PIN: "claude-haiku-4-5"}}
    )
    before = settings_path.read_bytes()
    warning = (
        f"warning: {claude_config / 'settings.json'} sets env {HAIKU_PIN} to "
        "'claude-haiku-4-5', which the project does not pin\n"
    )
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(REGISTRY),
    ]
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == warning
    assert step_models.main(command) == 0
    assert capsys.readouterr().err == warning
    assert settings_path.read_bytes() == before


def test_settings_user_file_location(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Without `CLAUDE_CONFIG_DIR` the user settings file is `~/.claude/settings.json`,
    and an empty `CLAUDE_CONFIG_DIR` counts as unset."""
    home = tmp_path / "home"
    user_path = home / ".claude" / "settings.json"
    user_path.parent.mkdir(parents=True)
    _write_settings(user_path, {"env": {HAIKU_PIN: "claude-haiku-4-5"}})
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.setenv("CLAUDE_CONFIG_DIR", "")
    settings_path = tmp_path / "settings.json"
    assert (
        step_models.main(
            [
                "settings",
                "--settings",
                str(settings_path),
                "--registry",
                str(REGISTRY),
                "--check",
            ]
        )
        == 0
    )
    assert capsys.readouterr().err == (
        f"warning: {user_path} sets env {HAIKU_PIN} to 'claude-haiku-4-5', "
        "which the project does not pin\n"
    )


def test_settings_quiet_without_an_override(
    tmp_path: Path, claude_config: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """With neither file present, and with each owned key in a local or user
    file already holding its pin, no warning is printed."""
    project = tmp_path / ".claude"
    project.mkdir()
    settings_path = project / "settings.json"
    _write_settings(settings_path, _project_settings())
    registry = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(registry),
    ]
    assert step_models.main(command) == 0
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == ""

    _write_settings(
        project / "settings.local.json", {"env": {OPUS_PIN: "claude-opus-5"}}
    )
    _write_settings(
        claude_config / "settings.json", {"env": {OPUS_PIN: "claude-opus-5"}}
    )
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == ""


def test_settings_skips_unreadable_override_files(
    tmp_path: Path, claude_config: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A local or user settings file that is not JSON, not an object, whose
    `env` is not an object, not UTF-8, or not a file at all is skipped: no
    warning, no error, and the exit status is the one it would be without it."""
    project = tmp_path / ".claude"
    project.mkdir()
    settings_path = project / "settings.json"
    _write_settings(settings_path, _project_settings())
    registry = _registry_file(tmp_path, ["claude-opus-5-5"], ["claude-opus-5"])
    command = [
        "settings",
        "--settings",
        str(settings_path),
        "--registry",
        str(registry),
    ]
    assert step_models.main(command) == 0
    local_path = project / "settings.local.json"
    user_path = claude_config / "settings.json"
    cases = {
        "not valid JSON": b"{",
        "not an object": b"[]",
        "env not an object": b'{"env": []}',
        "not UTF-8": b"\xff\xfe",
    }
    for name, data in cases.items():
        local_path.write_bytes(data)
        user_path.write_bytes(data)
        assert step_models.main([*command, "--check"]) == 0, name
        assert capsys.readouterr().err == "", name

    # A directory where the local file would be is unreadable as a file.
    local_path.unlink()
    local_path.mkdir()
    assert step_models.main([*command, "--check"]) == 0
    assert capsys.readouterr().err == ""
