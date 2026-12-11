"""The API reference check: which declarations in Doxygen's XML count as
undocumented, and, where Doxygen is installed, that a real run finds them."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from tools.cpp import api_docs


def compound(
    kind: str, name: str, members: str = "", brief: str = "", line: int = 1
) -> str:
    return f"""
  <compounddef id="{kind}{name}" kind="{kind}" prot="public">
    <compoundname>{name}</compoundname>
    <sectiondef kind="func">{members}</sectiondef>
    <briefdescription><para>{brief}</para></briefdescription>
    <detaileddescription></detaileddescription>
    <location file="native/a/include/a/a.hpp" line="{line}"/>
  </compounddef>"""


def member(
    name: str,
    kind: str = "function",
    prot: str = "public",
    detail: str = "",
    line: int = 2,
) -> str:
    return f"""
      <memberdef kind="{kind}" id="m{name}" prot="{prot}">
        <name>{name}</name>
        <briefdescription></briefdescription>
        <detaileddescription><para>{detail}</para></detaileddescription>
        <location file="native/a/include/a/a.hpp" line="{line}"/>
      </memberdef>"""


def write(directory: Path, name: str, *compounds: str) -> None:
    body = "".join(compounds)
    (directory / name).write_text(f"<doxygen>{body}</doxygen>", encoding="utf-8")


def test_a_comment_in_either_description_documents_a_declaration(
    tmp_path: Path,
) -> None:
    write(
        tmp_path,
        "namespacea.xml",
        compound(
            "namespace", "a", member("f", detail="Detailed only."), brief="The a's."
        ),
    )
    assert api_docs.undocumented(tmp_path, tmp_path) == []


def test_reports_undocumented_namespaces_classes_and_members(tmp_path: Path) -> None:
    write(tmp_path, "namespacea.xml", compound("namespace", "a", member("f")))
    write(
        tmp_path,
        "classa_1_1C.xml",
        compound(
            "class",
            "a::C",
            member("m", line=5) + member("value", "variable", line=6),
            line=4,
        ),
    )
    found = [str(entry) for entry in api_docs.undocumented(tmp_path, tmp_path)]
    assert found == [
        "native/a/include/a/a.hpp:1: namespace a has no comment",
        "native/a/include/a/a.hpp:2: function a::f has no comment",
        "native/a/include/a/a.hpp:4: class a::C has no comment",
        "native/a/include/a/a.hpp:5: function a::C::m has no comment",
        "native/a/include/a/a.hpp:6: variable a::C::value has no comment",
    ]


def test_private_members_friends_and_anonymous_namespaces_need_no_comment(
    tmp_path: Path,
) -> None:
    members = member("hidden", prot="private") + member("helper", "friend")
    write(
        tmp_path,
        "classa_1_1C.xml",
        compound("class", "a::C", members, brief="A C."),
        compound("namespace", "a::@0", member("internal", prot="private")),
    )
    assert api_docs.undocumented(tmp_path, tmp_path) == []


def test_a_member_listed_by_its_namespace_and_its_file_is_reported_once(
    tmp_path: Path,
) -> None:
    write(
        tmp_path, "namespacea.xml", compound("namespace", "a", member("f"), brief="A.")
    )
    write(tmp_path, "a_8hpp.xml", compound("file", "a.hpp", member("f")))
    assert len(api_docs.undocumented(tmp_path, tmp_path)) == 1


def test_declarations_outside_the_repository_are_ignored(tmp_path: Path) -> None:
    (tmp_path / "namespacestd.xml").write_text(
        '<doxygen><compounddef id="namespacestd" kind="namespace">'
        "<compoundname>std</compoundname></compounddef></doxygen>",
        encoding="utf-8",
    )
    assert api_docs.undocumented(tmp_path, tmp_path) == []


def test_the_output_directory_comes_from_the_doxyfile() -> None:
    assert api_docs.output_directory("# x\nOUTPUT_DIRECTORY = build/doxygen\n") == Path(
        "build/doxygen"
    )
    with pytest.raises(ValueError):
        api_docs.output_directory("INPUT = native\n")


def undocumented_entry(name: str, line: int = 3) -> api_docs.Undocumented:
    return api_docs.Undocumented("libs/a/include/a/a.hpp", line, "function", name)


def test_the_baseline_accepts_its_entries_whatever_their_line(tmp_path: Path) -> None:
    baseline = tmp_path / "baseline.txt"
    baseline.write_text(
        api_docs.baseline_text([undocumented_entry("a::f", line=3)]), encoding="utf-8"
    )
    new, stale = api_docs.against_baseline(
        [undocumented_entry("a::f", line=40)], api_docs.read_baseline(baseline)
    )
    assert new == []
    assert stale == []


def test_a_declaration_missing_from_the_baseline_fails() -> None:
    new, _ = api_docs.against_baseline(
        [undocumented_entry("a::f"), undocumented_entry("a::g")],
        {"libs/a/include/a/a.hpp: function a::f"},
    )
    assert new == [undocumented_entry("a::g")]


def test_a_documented_baseline_entry_is_stale() -> None:
    _, stale = api_docs.against_baseline([], {"libs/a/include/a/a.hpp: function a::f"})
    assert stale == ["libs/a/include/a/a.hpp: function a::f"]


def test_an_absent_baseline_accepts_nothing(tmp_path: Path) -> None:
    assert api_docs.read_baseline(tmp_path / "absent.txt") == set()


@pytest.mark.skipif(shutil.which("doxygen") is None, reason="doxygen is not installed")
def test_a_doxygen_run_fails_on_a_header_without_comments(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    doxyfile = Path(__file__).resolve().parents[3] / "Doxyfile"
    shutil.copy(doxyfile, tmp_path / "Doxyfile")
    (tmp_path / "tools/cpp").mkdir(parents=True)
    (tmp_path / "tools/cpp/roots.txt").write_text("libs\nnative\n", encoding="utf-8")
    (tmp_path / "libs").mkdir()
    header = tmp_path / "native/a/include/a/a.hpp"
    header.parent.mkdir(parents=True)
    header.write_text(
        "#pragma once\n\n/// The a's.\nnamespace a {\n\n/// Documented.\nint f();\n"
        "int g();\n\n}  // namespace a\n",
        encoding="utf-8",
    )
    assert api_docs.main(["--doxyfile", str(tmp_path / "Doxyfile")]) == 1
    assert (
        "native/a/include/a/a.hpp:8: function a::g has no comment"
        in capsys.readouterr().err
    )

    header.write_text(
        header.read_text().replace("int g();", "/// Documented.\nint g();")
    )
    assert api_docs.main(["--doxyfile", str(tmp_path / "Doxyfile")]) == 0
    assert (tmp_path / "build/doxygen/html/namespacea.html").is_file()
