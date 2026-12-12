# Fixture reference

Every link below resolves from this file's own directory and stays inside
the fixture's skills root: [the skill](../SKILL.md),
[another reference](other.md#section), and
[a sibling member](../../fixture-refs-sibling/SKILL.md). An external link
([example](https://example.com/)) and an in-file anchor
([below](#a-template)) are not files and are not checked, and neither is
inline code such as `[text](nowhere.md)`.

## A template

A fenced template is copied into another document, so its links resolve
from there, not from here, and are not checked:

```markdown
See the [register](../market-analysis.md#regulatory-register).
```

Not a real skill.
