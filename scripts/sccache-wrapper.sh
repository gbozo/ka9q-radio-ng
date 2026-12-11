#!/bin/sh
# Cargo rustc wrapper: use sccache when it is installed, otherwise run the
# real rustc unchanged.  Cargo passes the compiler as the first argument.
if command -v sccache >/dev/null 2>&1; then
    exec sccache "$@"
fi
exec "$@"
