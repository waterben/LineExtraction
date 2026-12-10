#!/usr/bin/env bash
# Sourced, not run: on-start.sh adds it to ~/.bashrc.
# An interactive shell profile for the dev container and VS Code terminals:
# a git-aware prompt, history kept across container rebuilds, and the
# project's virtualenv on PATH. Sourced from ~/.bashrc by
# .devcontainer/on-start.sh; on a native host, source it from your own
# ~/.bashrc if you want it. It only adds; it never overrides a prompt or
# alias you already set.

[[ $- == *i* ]] || return 0
[[ "${LINEEXTRACTION_PROFILE_LOADED:-0}" == 1 ]] && return 0
export LINEEXTRACTION_PROFILE_LOADED=1

if [[ -f /usr/share/bash-completion/bash_completion ]]; then
  # shellcheck source=/dev/null
  . /usr/share/bash-completion/bash_completion
fi

# History lives on a named volume in the container, so it survives a rebuild.
if [[ -d "$HOME/.cmd_history" && -w "$HOME/.cmd_history" ]]; then
  export HISTFILE="$HOME/.cmd_history/.bash_history"
fi
export HISTSIZE=10000 HISTFILESIZE=20000 HISTCONTROL=ignoredups:erasedups
shopt -s histappend checkwinsize globstar 2>/dev/null || true
PROMPT_COMMAND="history -a${PROMPT_COMMAND:+; $PROMPT_COMMAND}"

for git_prompt in /usr/lib/git-core/git-sh-prompt \
                  /usr/share/git-core/contrib/completion/git-prompt.sh; do
  if [[ -f "$git_prompt" ]]; then
    # shellcheck source=/dev/null
    . "$git_prompt"
    break
  fi
done
if declare -F __git_ps1 >/dev/null && [[ "${PS1:-}" != *__git_ps1* ]]; then
  export GIT_PS1_SHOWDIRTYSTATE=1 GIT_PS1_SHOWUNTRACKEDFILES=1 GIT_PS1_SHOWUPSTREAM=auto
  PS1='\[\e[1;32m\]\u@\h\[\e[0m\]:\[\e[1;36m\]\w\[\e[1;33m\]$(__git_ps1 " (%s)")\[\e[0m\]\n\$ '
fi

# The project's virtualenv, created by `make setup`, first on PATH.
_repo_root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
if [[ -z "${VIRTUAL_ENV:-}" && -f "$_repo_root/.venv/bin/activate" ]]; then
  # shellcheck source=/dev/null
  VIRTUAL_ENV_DISABLE_PROMPT=1 . "$_repo_root/.venv/bin/activate"
fi
unset _repo_root git_prompt
