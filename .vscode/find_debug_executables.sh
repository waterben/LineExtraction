#!/usr/bin/env bash
find . -type f -executable ! -name "*.*" ! -name "MANIFEST" -exec sh -c 'grep -q "debug_info" <<<"$(readelf -S "$0" 2>/dev/null)" && echo "$0"' {} \;
