import datetime

import pytest

from tools.release import version

DAY = datetime.date(2026, 1, 5)


def test_the_first_release_of_a_day_is_counter_zero():
    assert version.next_version(DAY, []) == "2026.01.05.0"


def test_the_next_release_of_a_day_takes_the_first_free_counter():
    tags = ["v2026.01.05.0", "v2026.01.05.1", "v2026.01.04.7"]
    assert version.next_version(DAY, tags) == "2026.01.05.2"


def test_a_tag_of_another_form_is_not_a_release():
    tags = ["2026.01.05.0", "v2026.01.05.0-rc1", "v1.2.3", "v2026.01.05.00"]
    assert version.next_version(DAY, tags) == "2026.01.05.0"


@pytest.mark.parametrize(
    "candidate",
    ["2026.1.5.0", "2026.01.05", "2026.01.05.01", "v2026.01.05.0", "2026.02.30.0"],
)
def test_check_refuses_a_malformed_version(candidate):
    with pytest.raises(version.VersionError):
        version.check(candidate, [])


def test_check_refuses_a_tagged_version_and_names_the_next_free_one():
    with pytest.raises(version.VersionError, match=r"2026\.01\.05\.1"):
        version.check("2026.01.05.0", ["v2026.01.05.0"])


def test_check_accepts_a_free_version():
    version.check("2026.01.05.3", ["v2026.01.05.0"])


def test_a_wheel_carries_the_version_without_leading_zeros():
    assert version.pep440("2026.01.05.0") == "2026.1.5.0"
    assert version.pep440("2026.10.13.12") == "2026.10.13.12"


def test_the_command_line_prints_the_pep440_form(capsys):
    assert version.main(["pep440", "2026.01.05.2"]) == 0
    assert capsys.readouterr().out == "2026.1.5.2\n"


def test_the_command_line_reports_a_malformed_version(capsys):
    assert version.main(["pep440", "2026.1.5.2"]) == 1
    assert "is not YYYY.MM.DD.N" in capsys.readouterr().err
