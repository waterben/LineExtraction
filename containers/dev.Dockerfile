# The development image, built by the devcontainer (.devcontainer/devcontainer.json).
#
# It installs the toolchain with the same installer a native host, CI and a
# Claude Code cloud session use, tools/dev/install-tools.sh, reading the pins in
# containers/packages/toolchain.env. Nothing here names a version of its own;
# tools/quality/lint_contract_test.sh fails on one.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    # OpenSpec sends anonymous per-command telemetry and checks npm for a newer
    # release on some commands. Both off, not left to an opt-out.
    OPENSPEC_TELEMETRY=0 \
    OPENSPEC_NO_UPDATE_CHECK=1 \
    # uv keeps the project environment in the workspace; its interpreter
    # downloads go to a volume-backed cache rather than into the image.
    UV_LINK_MODE=copy

# python3 runs the repository tooling that needs nothing installed, and
# is the interpreter uv picks when it matches .python-version. Every package
# here is also in tools/dev/bootstrap.sh's list but the interactive extras
# (bash-completion, less, sudo); tools/quality/lint_contract_test.sh checks it.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        bash-completion ca-certificates curl git less make python3 sudo xz-utils \
    && rm -rf /var/lib/apt/lists/*

# The C++ toolchain from Ubuntu's archive -- compilers, clang-format,
# clang-tidy, gdb -- from the one list a native host and CI install too.
COPY containers/packages/ubuntu-cpp.txt /opt/toolchain/containers/packages/ubuntu-cpp.txt
RUN apt-get update \
    && grep -vE '^[[:space:]]*(#|$)' /opt/toolchain/containers/packages/ubuntu-cpp.txt \
        | xargs apt-get install --yes --no-install-recommends \
    && rm -rf /var/lib/apt/lists/*

COPY containers/packages/toolchain.env /opt/toolchain/containers/packages/toolchain.env
COPY tools/dev/install-tools.sh /opt/toolchain/tools/dev/install-tools.sh
# Every tool the toolchain file pins, so a tool a module adds there is in the
# image without this file naming it.
RUN /opt/toolchain/tools/dev/install-tools.sh --prefix /usr/local

# Ubuntu's image already has a uid-1000 user; rename it rather than adding a
# second, so files written in the bind-mounted workspace belong to the host
# user. Passwordless sudo is for installing a missing tool by hand, inside the
# container only.
ARG USERNAME=dev
RUN usermod --login "${USERNAME}" --move-home --home "/home/${USERNAME}" ubuntu \
    && groupmod --new-name "${USERNAME}" ubuntu \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
    && mkdir -p "/home/${USERNAME}/.cache" "/home/${USERNAME}/.cmd_history" \
    && chown -R "${USERNAME}:${USERNAME}" "/home/${USERNAME}"

USER ${USERNAME}
WORKDIR /workspace
CMD ["bash"]
