"""What installed packages bring to a session.

A package declares its tools as entry points of the group
``lsfm_analyzer.tools``. The web server and the notebook widget add them to
their sessions; a script calls :func:`add_installed_tools`.
"""

from __future__ import annotations

import logging
from importlib.metadata import entry_points

from lsfm_analyzer.session import _BUILT_IN, Session

_LOG = logging.getLogger(__name__)

#: The entry points group by which an installed package declares tools.
TOOL_GROUP = "lsfm_analyzer.tools"


def add_installed_tools(session: Session) -> None:
    """Add the tools that installed packages declare to a session.

    One that cannot be loaded or added is logged and left out, as is one under
    the name of a tool the session was given.

    :param session: The session.
    """
    known = {info.name for info in session.tools()} - {kind.name for kind in _BUILT_IN}
    for entry in entry_points(group=TOOL_GROUP):
        try:
            tool = entry.load()
            if getattr(tool, "name", None) in known:
                continue  # a script's own tool stays
            session.add_tool(tool)
        except Exception:  # a package's own code, whatever it raises
            _LOG.warning("cannot add the tool %r", entry.name, exc_info=True)
