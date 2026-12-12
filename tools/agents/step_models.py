"""Which model each OpenSpec step runs on.

`.agents/models.toml` gives every role -- an OpenSpec step, or one of the
task loop's two parts -- a model and an effort per harness and profile.
`check_registry` holds a registry to that shape: every harness has a
complete catalog and every profile `PROFILES` lists, every profile gives every
role a model its catalog lists and a known effort, and every catalog
model is a well-formed ID for its harness and vendor, listed once.
A harness may also avoid models (`avoid`), and an alias may name the
models that stand in for it, best first (`fallback`): each is a list of
well-formed IDs -- a fallback entry for its own entry's vendor, an
avoided ID for any vendor its harness has a form for -- every avoided ID
must be one a catalog model or fallback of its harness carries, and no
alias may be left without an allowed model.

A catalog entry marked `opt_in` -- Fable, and GPT Astra -- is never
recommended, and the default profile may not name one. A step reaches one
only because a person asked for it.
Only the `frontier` profile may name one, and a person reaches it by
`--profile frontier`, a flag, a session override or their local file.

`delegate` says whether a harness that can start a subagent on its own
model runs the task loop's implementer, and verify and archive inside a
run, in one (`auto`) or in the conversation itself (`off`); the person's
local file may override it. A registry that leaves the key out reads as
`auto`, and a key it does set must be `auto` or `off`. The reviewer and
`drive` are subagents either way.

The `settings` command pins an avoided Claude alias in the project's
`.claude/settings.json`, under the `env` variables Claude Code reads for
it, and warns about a `.claude/settings.local.json` or user settings file
that sets one of those variables to another value.

See docs/development/agent-tooling.md.
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import sys
import tomllib
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

PROFILES = (
    "light",
    "economy",
    "guarded",
    "balanced",
    "strong",
    "best",
    "frontier",
)
# The profiles that may name an opt-in model. None is ever a default or
# recommended; a person names one.
OPT_IN_PROFILES: tuple[str, ...] = (
    # The profiles that may name an opt-in model, if the selection keeps any.
    "frontier",
)
DELEGATES = ("auto", "off")
EFFORTS = ("low", "medium", "high", "xhigh", "max")
HARNESSES = ("claude", "copilot", "codex")

_TOP_LEVEL = {"checked", "default_profile", "delegate", "roles"}

Registry = dict[str, Any]


def load_registry(path: Path) -> Registry:
    """Reads a registry file."""
    with path.open("rb") as handle:
        return tomllib.load(handle)


def load_local(path: Path) -> dict[str, Any]:
    """Reads a person's .agents/models.local.toml: a `profile`, and per
    harness a table of role to alias (or to `{ model = <alias>, effort =
    <effort> }`). A file that does not exist reads as no overrides;
    anything else that cannot be read as TOML is a ValueError naming the
    file."""
    if not path.exists() and not path.is_symlink():
        return {}
    if not path.is_file():
        raise ValueError(f"{path} is not a readable file")
    try:
        with path.open("rb") as handle:
            return tomllib.load(handle)
    except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as error:
        raise ValueError(f"{path}: {error}") from error


def _harnesses(registry: Registry) -> list[str]:
    return sorted(key for key in registry if key in HARNESSES)


def _check_top_level(registry: Registry) -> list[str]:
    findings: list[str] = []
    for key in registry:
        if key not in _TOP_LEVEL and key not in HARNESSES:
            findings.append(
                f"unknown top-level key {key!r}; one of "
                + ", ".join(sorted(_TOP_LEVEL))
                + ", or a harness table: "
                + ", ".join(HARNESSES)
            )
    if not isinstance(registry.get("checked"), datetime.date):
        findings.append("checked must be the date the catalog was last checked")
    roles = registry.get("roles", [])
    if not isinstance(roles, list) or not all(isinstance(role, str) for role in roles):
        findings.append("roles must be a list of role names")
    elif not roles:
        findings.append("the registry lists no roles")
    else:
        for role in sorted({r for r in roles if roles.count(r) > 1}):
            findings.append(f"roles must be distinct names; {role!r} is listed twice")
    if registry.get("default_profile") not in PROFILES:
        findings.append(
            f"default_profile {registry.get('default_profile')!r} is not one of "
            + ", ".join(PROFILES)
        )
    elif registry.get("default_profile") in OPT_IN_PROFILES:
        findings.append(
            f"default_profile {registry.get('default_profile')!r} is opt-in; "
            "a person names it, it is never the default"
        )
    if "delegate" in registry and registry["delegate"] not in DELEGATES:
        findings.append(
            f"delegate {registry['delegate']!r} is not one of " + ", ".join(DELEGATES)
        )
    if not _harnesses(registry):
        findings.append("the registry defines no harness")
    return findings


# The form of a model ID, per harness and vendor. It is checked offline, by
# regular expression: a vendor's own list is never asked, so a retired or
# unlisted ID that has the right form still passes.
_MODEL_ID_FORMS: dict[tuple[str, str], re.Pattern[str]] = {
    ("claude", "anthropic"): re.compile(r"claude-[a-z]+(?:-\d+)+"),
    ("codex", "openai"): re.compile(r"gpt-\d+(?:\.\d+)?(?:-[a-z][a-z0-9]*)?"),
    ("copilot", "anthropic"): re.compile(r"Claude [A-Z][a-z]+ \d+(?:\.\d+)?"),
    ("copilot", "openai"): re.compile(r"GPT-\d+(?:\.\d+)? [A-Z][a-z]+"),
}


def well_formed_model_id(harness: str, vendor: str, model_id: str) -> bool:
    """Whether `model_id` has the form its harness and vendor use. A
    combination with no known form is never well formed, so a vendor the
    harness has no form for is reported rather than accepted."""
    form = _MODEL_ID_FORMS.get((harness, vendor))
    return form is not None and form.fullmatch(model_id) is not None


def _check_catalog(harness: str, catalog: object) -> list[str]:
    if not isinstance(catalog, dict) or not catalog:
        return [f"{harness} has no catalog"]
    findings: list[str] = []
    aliases_by_model: dict[str, list[str]] = {}
    for alias, entry in catalog.items():
        prefix = f"{harness} catalog {alias!r}"
        if not isinstance(entry, dict):
            findings.append(f"{prefix} must be a table with model, vendor and price")
            continue
        model = entry.get("model")
        vendor = entry.get("vendor")
        if not isinstance(model, str):
            findings.append(f"{prefix} has no model ID")
        else:
            aliases_by_model.setdefault(model, []).append(alias)
            # A missing vendor is the vendor finding's problem below, not a
            # malformed ID as well.
            if isinstance(vendor, str) and not well_formed_model_id(
                harness, vendor, model
            ):
                findings.append(
                    f"{prefix} has model {model!r}, which is not a well-formed "
                    f"{harness} model ID for vendor {vendor!r}"
                )
        if not isinstance(vendor, str):
            findings.append(f"{prefix} has no vendor")
        price = entry.get("price")
        if not (
            isinstance(price, list)
            and len(price) == 2
            and all(isinstance(part, int | float) for part in price)
        ):
            findings.append(f"{prefix} has no price [input, output]")
        if not isinstance(entry.get("opt_in", False), bool):
            findings.append(
                f"{prefix} has opt_in {entry.get('opt_in')!r}; true or false"
            )
    for model, aliases in aliases_by_model.items():
        if len(aliases) > 1:
            names = ", ".join(repr(alias) for alias in aliases[:-1])
            findings.append(
                f"{harness} catalog names model {model!r} for more than one "
                f"alias: {names} and {aliases[-1]!r}"
            )
    return findings


def _is_string_list(value: object) -> bool:
    return isinstance(value, list) and all(isinstance(item, str) for item in value)


def avoided(registry: Registry, harness: str) -> set[str]:
    """The model IDs a harness's `avoid` list names. An absent key reads as
    none; a malformed one reads as none too, and the check reports it."""
    section = registry.get(harness)
    if not isinstance(section, dict):
        return set()
    value = section.get("avoid", [])
    return set(value) if _is_string_list(value) else set()


def fallback_chain(entry: object) -> list[str]:
    """A catalog entry's fallback IDs, best first. An absent key reads as an
    empty chain; a malformed one reads as empty too, and the check reports
    it."""
    if not isinstance(entry, dict):
        return []
    value = entry.get("fallback", [])
    return list(value) if _is_string_list(value) else []


def _check_avoid_and_fallback(registry: Registry, harness: str) -> list[str]:
    """A harness's `avoid` list and each catalog entry's `fallback` chain.
    Each is a list of model IDs; an avoided ID must be one the harness's
    catalog carries, and no alias may be left without an allowed model."""
    section = registry[harness]
    catalog = section.get("catalog")
    # A missing or empty catalog is reported once by _check_catalog; every
    # avoid entry would otherwise also read as avoiding nothing.
    catalog_ok = isinstance(catalog, dict) and bool(catalog)
    entries = (
        {alias: entry for alias, entry in catalog.items() if isinstance(entry, dict)}
        if isinstance(catalog, dict)
        else {}
    )
    # An avoided ID has no vendor of its own, so it is well formed for any
    # vendor this harness has an ID form for.
    vendors = {vendor for (owner, vendor) in _MODEL_ID_FORMS if owner == harness}
    carried: set[str] = set()
    for entry in entries.values():
        if isinstance(entry.get("model"), str):
            carried.add(entry["model"])
        chain = entry.get("fallback")
        if isinstance(chain, list):
            carried.update(item for item in chain if isinstance(item, str))
    avoided_ids = avoided(registry, harness)

    findings: list[str] = []
    avoid = section.get("avoid", [])
    if not _is_string_list(avoid):
        findings.append(f"{harness} avoid must be a list of model ID strings")
    else:
        for model_id in avoid:
            if not any(
                well_formed_model_id(harness, vendor, model_id) for vendor in vendors
            ):
                findings.append(
                    f"{harness} avoid has {model_id!r}, which is not a well-formed "
                    f"{harness} model ID"
                )
            elif catalog_ok and model_id not in carried:
                findings.append(
                    f"{harness} avoid has {model_id!r}, which avoids nothing: no "
                    f"{harness} catalog model or fallback names it"
                )
    for alias, entry in entries.items():
        prefix = f"{harness} catalog {alias!r}"
        chain = entry.get("fallback", [])
        if not _is_string_list(chain):
            findings.append(f"{prefix} fallback must be a list of model ID strings")
            continue
        # A fallback is checked against its own entry's vendor. It may name
        # another family, as fable's does, but not another vendor.
        vendor = entry.get("vendor")
        if isinstance(vendor, str):
            for model_id in chain:
                if not well_formed_model_id(harness, vendor, model_id):
                    findings.append(
                        f"{prefix} fallback has {model_id!r}, which is not a "
                        f"well-formed {harness} model ID for vendor {vendor!r}"
                    )
        model = entry.get("model")
        if (
            isinstance(model, str)
            and model in avoided_ids
            and not any(item not in avoided_ids for item in chain)
        ):
            findings.append(
                f"{prefix} has no allowed model: {model!r} is avoided and no "
                "fallback entry is left"
            )
    return findings


def opt_in_models(catalog: object) -> set[str]:
    """The aliases a catalog marks `opt_in`: never recommended, reached only
    by a person's own override or by a profile they name that may name one."""
    if not isinstance(catalog, dict):
        return set()
    return {
        alias
        for alias, entry in catalog.items()
        if isinstance(entry, dict) and entry.get("opt_in") is True
    }


def _check_profile(
    harness: str, profile: str, choices: object, roles: list[str], catalog: object
) -> list[str]:
    if not isinstance(choices, dict):
        return [f"{harness} profile {profile!r} must be a table of roles"]
    aliases = set(catalog) if isinstance(catalog, dict) else set()
    findings: list[str] = []
    for role in roles:
        if role not in choices:
            findings.append(
                f"{harness} profile {profile!r} gives no model for role {role!r}"
            )
    for role, choice in choices.items():
        prefix = f"{harness} profile {profile!r} role {role!r}"
        if role not in roles:
            findings.append(
                f"{harness} profile {profile!r} names role {role!r}, "
                "which roles does not list"
            )
            continue
        if not isinstance(choice, dict):
            findings.append(
                f"{prefix} must be {{ model = <alias>, effort = <effort> }}"
            )
            continue
        model = choice.get("model")
        # A missing catalog is reported once by _check_catalog, not per role.
        if aliases and not (isinstance(model, str) and model in aliases):
            findings.append(
                f"{prefix} names {model!r}, which the catalog does not list"
            )
        elif model in opt_in_models(catalog) and profile not in OPT_IN_PROFILES:
            allowed = (
                "only " + ", ".join(OPT_IN_PROFILES) + " may name it"
                if OPT_IN_PROFILES
                else "no profile may name it"
            )
            findings.append(f"{prefix} names {model!r}, which is opt-in; " + allowed)
        if choice.get("effort") not in EFFORTS:
            findings.append(
                f"{prefix} has effort {choice.get('effort')!r}; one of "
                + ", ".join(EFFORTS)
            )
    return findings


def check_registry(registry: Registry) -> list[str]:
    """One message per problem, empty where the registry is complete. A
    malformed registry is reported, never raised, and one finding does not
    hide the next."""
    findings = _check_top_level(registry)
    roles = registry.get("roles")
    # A broken roles list is reported once above; checking every profile
    # against it would only repeat that finding per role.
    roles_ok = (
        isinstance(roles, list)
        and bool(roles)
        and all(isinstance(role, str) for role in roles)
        and len(set(roles)) == len(roles)
    )
    role_names: list[str] = list(roles) if isinstance(roles, list) and roles_ok else []
    for harness in _harnesses(registry):
        section = registry[harness]
        if not isinstance(section, dict):
            findings.append(f"{harness} must be a table with a catalog and profiles")
            continue
        catalog = section.get("catalog")
        findings.extend(_check_catalog(harness, catalog))
        findings.extend(_check_avoid_and_fallback(registry, harness))
        profiles = section.get("profiles")
        if not isinstance(profiles, dict):
            findings.append(f"{harness} has no profiles")
            continue
        for profile in PROFILES:
            if profile not in profiles:
                findings.append(f"{harness} has no profile {profile!r}")
        for profile, choices in profiles.items():
            if profile not in PROFILES:
                findings.append(
                    f"{harness} has profile {profile!r}; one of " + ", ".join(PROFILES)
                )
                continue
            if roles_ok:
                findings.extend(
                    _check_profile(harness, profile, choices, role_names, catalog)
                )
    return findings


@dataclass(frozen=True)
class Choice:
    """A resolved role: the harness's alias for the model (or `inherit`,
    the session's own), its full model ID, the effort, and what decided
    it."""

    role: str
    model: str
    model_id: str | None
    effort: str | None
    source: str


def _local_entries(
    local: Mapping[str, Any],
    harness: str,
    roles: Sequence[str],
    where: str = "the local file",
) -> dict[str, dict[str, str]]:
    """One harness's overrides from the local file, as role to
    `{model?, effort?}`. Raises ValueError naming anything malformed, for
    every harness the file mentions and not only the one asked for: the
    file is one file, and a typo in it is a typo wherever it sits."""
    entries: dict[str, dict[str, str]] = {}
    for key, value in local.items():
        if key in ("profile", "delegate"):
            continue
        if key not in HARNESSES:
            raise ValueError(
                f"{where} has an unknown key {key!r}; a role override "
                "belongs under a harness table such as [claude]"
            )
        if not isinstance(value, Mapping):
            raise ValueError(f"{where}'s {key!r} must be a table of roles")
        for role, entry in value.items():
            if role not in roles:
                raise ValueError(
                    f"{where}'s [{key}] names role {role!r}; one of " + ", ".join(roles)
                )
            if isinstance(entry, str):
                parsed = {"model": entry}
            elif isinstance(entry, Mapping) and set(entry) <= {"model", "effort"}:
                parsed = dict(entry)
            else:
                raise ValueError(
                    f"{where}'s [{key}] {role} must be an alias or "
                    "{ model = <alias>, effort = <effort> }"
                )
            if not all(isinstance(part, str) for part in parsed.values()):
                raise ValueError(
                    f"{where}'s [{key}] {role} must name its model and "
                    "effort as strings"
                )
            if parsed.get("effort", EFFORTS[0]) not in EFFORTS:
                raise ValueError(
                    f"{where}'s [{key}] {role} has effort "
                    f"{parsed['effort']!r}; one of " + ", ".join(EFFORTS)
                )
            if key == harness:
                entries[role] = parsed
    return entries


def resolve(
    registry: Registry,
    harness: str,
    roles: Sequence[str],
    *,
    profile: str | None = None,
    local: Mapping[str, Any] | None = None,
    session: Mapping[str, str] | None = None,
    flags: Mapping[str, str] | None = None,
    selected: bool = False,
    change_profile: str | None = None,
    local_path: Path | None = None,
) -> list[Choice]:
    """Resolves each role for a harness. `flags` are this invocation's
    overrides and `session` the ones stated earlier in the conversation,
    both role to alias; `local` is the parsed .agents/models.local.toml.

    The model comes from the first of flag, session, local file and
    profile that names one. The profile is `profile` (the `--profile`
    flag), else `change_profile` (the change's own `profile:` line), else
    the local file's, else the registry's default. The effort belongs to
    the role: the local file's where that sets one, otherwise the
    profile's, whichever model won. An alias whose model the harness
    avoids resolves to the first of its fallback entries that is not
    avoided, and its source says so. With `selected`, every role keeps the
    session's own model.

    Every override is checked whether or not it wins, so a typo never
    hides behind a higher one: ValueError names an unknown harness,
    profile, role or alias, or a malformed local file -- by
    `local_path` where one is given, so the reader is sent to the file
    that needs editing."""
    local = local or {}
    session = session or {}
    flags = flags or {}
    findings = check_registry(registry)
    if findings:
        raise ValueError("the registry is incomplete: " + "; ".join(findings))
    if harness not in _harnesses(registry):
        raise ValueError(f"the registry has no harness {harness!r}")
    known_roles = list(registry["roles"])
    asked = [("--roles", role) for role in roles]
    asked += [("session", role) for role in session]
    asked += [("flag", role) for role in flags]
    for source, role in asked:
        if role not in known_roles:
            raise ValueError(
                f"the registry has no role {role!r} (from {source}); one of "
                + ", ".join(known_roles)
            )
    local_where = str(local_path) if local_path else "the local file"
    entries = _local_entries(local, harness, known_roles, local_where)
    profiles = registry[harness]["profiles"]
    catalog = registry[harness]["catalog"]
    named = [("flag", alias) for alias in flags.values()]
    named += [("session", alias) for alias in session.values()]
    named += [
        ("local", entry["model"]) for entry in entries.values() if "model" in entry
    ]
    for source, alias in named:
        if alias not in catalog:
            raise ValueError(
                f"{harness} has no model {alias!r} (from {source}); one of "
                + ", ".join(sorted(catalog))
            )
    if "profile" in local and not isinstance(local["profile"], str):
        raise ValueError(f"{local_where}'s profile must be a profile name")
    profile_sources: list[tuple[str | None, str]] = [
        (profile, "--profile"),
        (change_profile, "the change"),
        (local.get("profile"), "the local file"),
        (registry["default_profile"], "default_profile"),
    ]
    for name, source in profile_sources:
        if name and name not in profiles:
            raise ValueError(
                f"{harness} has no profile {name!r} (from {source}); one of "
                + ", ".join(PROFILES)
            )
    profile_name, profile_source = next(
        (name, source) for name, source in profile_sources if name
    )
    if selected:
        return [Choice(role, "inherit", None, None, "selected") for role in roles]

    avoid = avoided(registry, harness)
    choices: list[Choice] = []
    for role in roles:
        default = profiles[profile_name][role]
        entry = entries.get(role, {})
        alias = default["model"]
        source = f"profile {profile_name}"
        for candidate_source, candidate in (
            ("flag", flags.get(role)),
            ("session", session.get(role)),
            ("local", entry.get("model")),
        ):
            if candidate is not None:
                alias, source = candidate, candidate_source
                break
        model_id = catalog[alias]["model"]
        if model_id in avoid:
            # check_registry has already held every avoided alias to an
            # allowed fallback entry, so the first one found exists.
            model_id = next(
                item for item in fallback_chain(catalog[alias]) if item not in avoid
            )
            source = f"{source}; avoided -> {model_id}"
        effort = entry.get("effort", default["effort"])
        choices.append(Choice(role, alias, model_id, effort, source))
    return choices


def resolve_delegate(
    registry: Registry,
    local: Mapping[str, Any] | None = None,
    local_path: Path | None = None,
) -> tuple[str, str]:
    """Whether a run's implementer, verify and archive run in subagents, and what
    decided it: the local file's `delegate` where it sets one, otherwise
    the registry's, and `auto` where the registry lists none. Both are
    validated, the outranked one too."""
    local = local or {}
    local_where = str(local_path) if local_path else "the local file"
    value = registry.get("delegate", "auto")
    if value not in DELEGATES:
        raise ValueError(
            f"the registry's delegate {value!r} is not one of " + ", ".join(DELEGATES)
        )
    if "delegate" in local:
        if local["delegate"] not in DELEGATES:
            raise ValueError(
                f"{local_where}'s delegate {local['delegate']!r} is not one of "
                + ", ".join(DELEGATES)
            )
        return local["delegate"], "local"
    return value, "registry" if "delegate" in registry else "default"


def adapter_frontmatter(registry: Registry, harness: str, role: str) -> list[str]:
    """The `model:` and `effort:` lines a generated adapter carries for a
    step run as `role`: the registry's default profile only, since an
    adapter is a committed file and cannot know a person's local file or a
    change's own profile."""
    (choice,) = resolve(registry, harness, [role])
    return [f"model: {choice.model}", f"effort: {choice.effort}"]


# The Claude Code variables that pin an alias to one model, by alias. Claude
# Code resolves an unpinned alias to the newest model the installed version
# knows, so an alias is pinned whenever one of its IDs is avoided.
PIN_VARIABLES = {
    "opus": "ANTHROPIC_DEFAULT_OPUS_MODEL",
    "sonnet": "ANTHROPIC_DEFAULT_SONNET_MODEL",
    "haiku": "ANTHROPIC_DEFAULT_HAIKU_MODEL",
}


def settings_pins(registry: Registry) -> dict[str, str]:
    """The `env` values the project settings carry for the Claude harness:
    for each alias in PIN_VARIABLES whose model or a fallback entry is
    avoided, the first of its model and fallback entries that is not. An
    alias none of whose IDs is avoided gets no pin, and so does an alias
    the catalog lacks. Expects a registry that passed check_registry."""
    avoid = avoided(registry, "claude")
    section = registry.get("claude")
    catalog = section.get("catalog") if isinstance(section, dict) else None
    if not avoid or not isinstance(catalog, dict):
        return {}
    pins: dict[str, str] = {}
    for alias, variable in PIN_VARIABLES.items():
        entry = catalog.get(alias)
        if not isinstance(entry, dict) or not isinstance(entry.get("model"), str):
            continue
        ids = [entry["model"], *fallback_chain(entry)]
        if not any(model_id in avoid for model_id in ids):
            continue
        substitute = next((model_id for model_id in ids if model_id not in avoid), None)
        if substitute is not None:
            pins[variable] = substitute
    return pins


def apply_pins(settings: Mapping[str, Any], pins: Mapping[str, str]) -> dict[str, Any]:
    """`settings` with each owned variable set to its pin, or removed where
    no pin is wanted. Every other key and value is kept, in its order.
    `env` is removed only where removing an owned variable leaves it
    empty; an `env` that was empty to begin with is left as it was."""
    result = dict(settings)
    env = dict(settings.get("env", {}))
    had_owned = any(variable in env for variable in PIN_VARIABLES.values())
    for variable in PIN_VARIABLES.values():
        if variable in pins:
            env[variable] = pins[variable]
        else:
            env.pop(variable, None)
    if env:
        result["env"] = env
    elif had_owned:
        del result["env"]
    return result


def settings_findings(
    settings: Mapping[str, Any], pins: Mapping[str, str]
) -> list[str]:
    """One message per owned variable whose state differs from its pin:
    missing where a pin is wanted and absent, different where it holds
    another value, and unwanted where it is set and no pin is wanted.
    Keys the generator does not own are never reported."""
    env = settings.get("env", {})
    findings: list[str] = []
    for variable in PIN_VARIABLES.values():
        wanted = pins.get(variable)
        if wanted is None:
            if variable in env:
                findings.append(
                    f"{variable} is set to {env[variable]!r}, but no avoided "
                    "model needs a pin for it"
                )
        elif variable not in env:
            findings.append(f"{variable} is missing; it should be {wanted!r}")
        elif env[variable] != wanted:
            findings.append(
                f"{variable} is {env[variable]!r}, but it should be {wanted!r}"
            )
    return findings


def _read_settings(path: Path) -> dict[str, Any]:
    """The JSON object a settings file holds. A missing file reads as an
    empty object. Anything else that is not one, or whose `env` is not an
    object, is a ValueError naming the file."""
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as error:
        raise ValueError(f"{path} is not valid JSON: {error}") from error
    if not isinstance(data, dict):
        raise ValueError(f"{path} must hold a JSON object")
    if not isinstance(data.get("env", {}), dict):
        raise ValueError(f"{path}'s env must be a JSON object")
    return data


def _user_settings_path() -> Path:
    """The user settings file: `settings.json` in `$CLAUDE_CONFIG_DIR` where
    that is set and not empty, else in `~/.claude`."""
    configured = os.environ.get("CLAUDE_CONFIG_DIR")
    if configured:
        return Path(configured) / "settings.json"
    return Path.home() / ".claude" / "settings.json"


def _override_warnings(path: Path, pins: Mapping[str, str]) -> list[str]:
    """One warning per owned variable that the settings file at `path` sets
    under `env` to a value other than its pin, or sets where no pin is
    wanted. A file that is missing, unreadable, not a JSON object, or whose
    `env` is not an object yields none: such a file is a person's own and
    is never an error here."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    env = data.get("env", {}) if isinstance(data, dict) else None
    if not isinstance(env, dict):
        return []
    warnings: list[str] = []
    for variable in PIN_VARIABLES.values():
        if variable not in env:
            continue
        value = env[variable]
        wanted = pins.get(variable)
        if wanted is not None and value == wanted:
            continue
        if wanted is None:
            reason = "which the project does not pin"
        else:
            reason = f"which overrides the project's pin {wanted!r}"
        warnings.append(f"warning: {path} sets env {variable} to {value!r}, {reason}")
    return warnings


def _settings(path: Path, registry: Registry, *, check: bool) -> int:
    """Writes the owned `env` variables of a settings file, or under `check`
    reports each one that differs and writes nothing. The file is rewritten
    only where an owned variable changes, in the form the scaffold's `sync`
    writes. Whatever the command does, it warns about a local or user
    settings file that overrides one of the pins, and that warning never
    changes the exit status."""
    settings = _read_settings(path)
    pins = settings_pins(registry)
    problems = settings_findings(settings, pins)
    if check:
        for problem in problems:
            print(f"{path}: {problem}", file=sys.stderr)
    elif problems:
        text = json.dumps(apply_pins(settings, pins), indent=2)
        path.write_text(text + "\n", encoding="utf-8")
    for warning in [
        *_override_warnings(path.parent / "settings.local.json", pins),
        *_override_warnings(_user_settings_path(), pins),
    ]:
        print(warning, file=sys.stderr)
    return 1 if check and problems else 0


def _repository_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _pairs(option: str, values: Sequence[str]) -> dict[str, str]:
    """`<role>=<alias>` pairs from a repeated option."""
    pairs: dict[str, str] = {}
    for value in values:
        role, separator, alias = (part.strip() for part in value.partition("="))
        if not separator or not role or not alias:
            raise ValueError(f"{option} expects <role>=<alias>, got {value!r}")
        if role in pairs:
            raise ValueError(f"{option} names role {role!r} twice")
        pairs[role] = alias
    return pairs


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="step_models",
        description="Which model each OpenSpec step runs on.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    check = commands.add_parser("check", help="check a registry's shape")
    check.add_argument(
        "--registry",
        type=Path,
        default=_repository_root() / ".agents" / "models.toml",
        help="the registry to check; the repository's own by default",
    )
    delegate = commands.add_parser(
        "delegate", help="whether steps without a conversation run in subagents"
    )
    delegate.add_argument(
        "--registry", type=Path, default=_repository_root() / ".agents" / "models.toml"
    )
    delegate.add_argument(
        "--local",
        type=Path,
        default=_repository_root() / ".agents" / "models.local.toml",
        help="a person's own overrides; absent reads as none",
    )
    frontmatter = commands.add_parser(
        "frontmatter", help="the model and effort lines a generated adapter carries"
    )
    frontmatter.add_argument(
        "--registry", type=Path, default=_repository_root() / ".agents" / "models.toml"
    )
    frontmatter.add_argument("--harness", required=True)
    frontmatter.add_argument("--role", required=True)
    settings = commands.add_parser(
        "settings",
        help="pin the Claude aliases an avoided model would otherwise reach",
    )
    settings.add_argument(
        "--settings",
        type=Path,
        default=_repository_root() / ".claude" / "settings.json",
        help="the project settings file; a missing one reads as empty",
    )
    settings.add_argument(
        "--registry", type=Path, default=_repository_root() / ".agents" / "models.toml"
    )
    settings.add_argument(
        "--check",
        action="store_true",
        help="write nothing; report each owned variable that differs",
    )
    run = commands.add_parser("resolve", help="resolve roles to models")
    run.add_argument(
        "--registry", type=Path, default=_repository_root() / ".agents" / "models.toml"
    )
    run.add_argument(
        "--local",
        type=Path,
        default=_repository_root() / ".agents" / "models.local.toml",
        help="a person's own overrides; absent reads as none",
    )
    run.add_argument("--harness", required=True)
    run.add_argument("--roles", required=True, help="comma-separated roles")
    run.add_argument("--profile", help="the profile this invocation names")
    run.add_argument(
        "--change-profile", help="the change's profile: line, below --profile"
    )
    run.add_argument("--set", action="append", default=[], metavar="ROLE=ALIAS")
    run.add_argument("--session", action="append", default=[], metavar="ROLE=ALIAS")
    run.add_argument(
        "--selected", action="store_true", help="keep the session's own model"
    )
    args = parser.parse_args(argv)
    try:
        registry = load_registry(args.registry)
    except (OSError, tomllib.TOMLDecodeError) as error:
        print(f"{args.registry}: {error}", file=sys.stderr)
        return 1
    try:
        if args.command == "check":
            findings = check_registry(registry)
            for finding in findings:
                print(f"{args.registry}: {finding}", file=sys.stderr)
            if findings:
                return 1
            print(f"{args.registry}: the step-model registry is complete.")
            return 0
        if args.command == "settings":
            findings = check_registry(registry)
            for finding in findings:
                print(f"{args.registry}: {finding}", file=sys.stderr)
            if findings:
                return 1
            return _settings(args.settings, registry, check=args.check)
        if args.command == "delegate":
            value, source = resolve_delegate(
                registry, load_local(args.local), args.local
            )
            print(f"{value}\t{source}")
            return 0
        if args.command == "frontmatter":
            print("\n".join(adapter_frontmatter(registry, args.harness, args.role)))
            return 0
        roles = [role.strip() for role in args.roles.split(",") if role.strip()]
        if not roles:
            raise ValueError("--roles names no roles")
        choices = resolve(
            registry,
            args.harness,
            roles,
            profile=args.profile,
            local=load_local(args.local),
            local_path=args.local,
            session=_pairs("--session", args.session),
            flags=_pairs("--set", args.set),
            selected=args.selected,
            change_profile=args.change_profile,
        )
    except (OSError, tomllib.TOMLDecodeError, ValueError) as error:
        # Not prefixed with the registry's path: the local file and the
        # command line name themselves, and the registry's own errors
        # already carry its path.
        print(f"step_models: {error}", file=sys.stderr)
        return 1
    for choice in choices:
        print(
            "\t".join(
                [
                    choice.role,
                    choice.model,
                    choice.model_id or "-",
                    choice.effort or "-",
                    choice.source,
                ]
            )
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
