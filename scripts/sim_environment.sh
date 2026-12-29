#!/usr/bin/env bash
# Sourced by the Mac simulation tools. Keep explicit Webots and Docker overrides.
if [[ -z ${WEBOTS_HOME:-} ]]; then
    if [[ -z ${WEBOTS_APP:-} && ! -d "$HOME/Applications/Webots.app" && -d /Applications/Webots.app ]]; then
        WEBOTS_APP=/Applications/Webots.app
    fi
    WEBOTS_HOME="${WEBOTS_APP:-$HOME/Applications/Webots.app}/Contents"
fi
export WEBOTS_HOME
export WEBOTS_APP="${WEBOTS_HOME%/Contents}"

if [[ -z ${DOCKER_HOST:-} && -z ${DOCKER_CONTEXT:-} && -S "$HOME/.colima/default/docker.sock" ]]; then
    export DOCKER_HOST="unix://$HOME/.colima/default/docker.sock"
fi
