# qplot3d - QwtPlot3D with GL2PS

## Overview

`qplot3d` is a copy of **QwtPlot3D** by Michael Bieber (namespace `Qwt3D`,
files `qwt3d_*`), adapted to build with Qt5 (`QOpenGLWidget` from Qt 5.4 on).
It bundles **GL2PS** by Christophe Geuzaine (`gl2ps.c`, `gl2ps.h`) for vector
export of OpenGL scenes. The Line Analyzer uses it for its 3D surface plots.

It is not related to QCustomPlot, despite the `qplot3d` name. An earlier
version of this README described it as a GPL v3 QCustomPlot extension; the
file contents show otherwise.

## License

| Part | Files | License | Evidence |
|------|-------|---------|----------|
| QwtPlot3D | `include/qplot3d/qwt3d_*.h`, `src/qwt3d_*.cpp` | zlib/libpng (permissive) | No headers in these files. Upstream SourceForge project and the Debian and openSUSE packages of QwtPlot3D 0.2.x list zlib. |
| GL2PS | `include/qplot3d/gl2ps.h`, `src/gl2ps.c` | LGPL v2 or later, **or** the GL2PS License v2 or later, at the user's choice | File header of `gl2ps.c` (version 1.3.x, 1999-2006) |

Neither part is copyleft in a way that reaches LineExtraction's MIT code as
long as GL2PS is used under the GL2PS License or as a separately replaceable
LGPL library. The Line Analyzer that uses `qplot3d` is GPL v3 anyway, because
it also links QCustomPlot (`../qplot/`).

What is not verified: the exact QwtPlot3D release this copy came from, and
whether the Qt5 changes were made here or taken from a fork. Before reusing
`qplot3d` outside the Line Analyzer, compare it with the upstream sources.

## Used by

- `apps/line_analyzer/` - 3D profile plot extension

Core libraries in `libs/` do not depend on it.

## References

- QwtPlot3D: <https://sourceforge.net/projects/qwtplot3d/>
- GL2PS: <https://www.geuz.org/gl2ps/>
