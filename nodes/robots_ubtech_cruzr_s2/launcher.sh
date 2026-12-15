#!/usr/bin/env bash
# Self-contained relocatable launcher for the PAOS Forge 2 `robots_ubtech_cruzr_s2` Node.
set -euo pipefail

SOURCE="${BASH_SOURCE[0]}"
while [[ -L "${SOURCE}" ]]; do
  DIR="$(cd -P -- "$(dirname -- "${SOURCE}")" && pwd)"
  SOURCE="$(readlink "${SOURCE}")"
  [[ "${SOURCE}" != /* ]] && SOURCE="${DIR}/${SOURCE}"
done
NODE_ROOT="$(cd -P -- "$(dirname -- "${SOURCE}")" && pwd)"
APP_DIR="${NODE_ROOT}/app"
RUNTIME_DIR="${NODE_ROOT}/runtime"
ENV_DIR="${RUNTIME_DIR}/env"

unset PYTHONPATH PYTHONHOME PYTHONSTARTUP PYTHONUSERBASE CONDA_PREFIX VIRTUAL_ENV || true
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export CRUZR_S2_ASSETS_DIR="${APP_DIR}/assets"

if [[ -d "${ENV_DIR}/python" ]]; then
  while IFS= read -r libdir; do
    export LD_LIBRARY_PATH="${libdir}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  done < <(find "${ENV_DIR}/python" -maxdepth 3 -type d -name lib 2>/dev/null || true)
fi

resolve_python() {
  if [[ -d "${ENV_DIR}/python" ]]; then
    local py_bin
    py_bin="$(find "${ENV_DIR}/python" -maxdepth 3 -path '*/bin/python3.12' -type f -perm -u+x 2>/dev/null | sort | head -n 1 || true)"
    if [[ -n "${py_bin}" && -x "${py_bin}" ]]; then
      echo "${py_bin}"
      return 0
    fi
  fi
  if [[ -x "${NODE_ROOT}/../../.venv/bin/python" ]]; then
    echo "${NODE_ROOT}/../../.venv/bin/python"
    return 0
  fi
  echo "python3"
}

MODE="run"
PASSTHROUGH=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check-env) MODE="check"; shift ;;
    --prepare) MODE="prepare"; shift ;;
    *) PASSTHROUGH+=("$1"); shift ;;
  esac
done

PYTHON_BIN="$(resolve_python)"
if [[ "${MODE}" == "prepare" ]]; then
  echo "[robots_ubtech_cruzr_s2] runtime ready: ${PYTHON_BIN}"
  exit 0
fi

export PYTHONPATH="${APP_DIR}"
if [[ "${MODE}" == "check" ]]; then
  exec "${PYTHON_BIN}" -s -u "${RUNTIME_DIR}/verify.py" --app-dir "${APP_DIR}" "${PASSTHROUGH[@]}"
fi

exec "${PYTHON_BIN}" -s -u -m robots_ubtech_cruzr_s2.main "${PASSTHROUGH[@]}"
