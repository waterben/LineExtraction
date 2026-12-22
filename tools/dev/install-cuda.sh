#!/usr/bin/env bash
# Installs the CUDA toolkit release containers/packages/toolchain.env pins,
# from NVIDIA's apt repository: the compiler, the runtime and the libraries
# OpenCV's CUDA modules link, and nothing else. No NVIDIA driver, so what is
# built runs on this machine's CPU only.
#
# It installs packages system-wide with sudo, for Ubuntu 24.04 on x86_64: a
# hosted CI runner's image, thrown away after the job. A workflow never runs it
# on someone's own machine.
#
# Usage: tools/dev/install-cuda.sh
#
# In a GitHub workflow it also puts CUDA_PATH and nvcc's directory into the
# environment of the steps that follow.
set -euo pipefail

root="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/../.." && pwd)"
# shellcheck source=containers/packages/toolchain.env
source "$root/containers/packages/toolchain.env"

# The spelling NVIDIA's package names use: 12-6 for 12.6.
packages="${CUDA_VERSION/./-}"
repo=https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64

curl -fsSL "$repo/3bf863cc.pub" \
  | sudo gpg --dearmor --yes -o /usr/share/keyrings/cuda-archive-keyring.gpg
echo "deb [signed-by=/usr/share/keyrings/cuda-archive-keyring.gpg] $repo/ /" \
  | sudo tee /etc/apt/sources.list.d/cuda.list
sudo apt-get update
sudo apt-get install --yes --no-install-recommends \
  "cuda-nvcc-$packages" \
  "cuda-cudart-dev-$packages" \
  "cuda-cccl-$packages" \
  "libcublas-dev-$packages" \
  "libcufft-dev-$packages" \
  "libnpp-dev-$packages"

cuda_path="/usr/local/cuda-$CUDA_VERSION"
"$cuda_path/bin/nvcc" --version
if [[ -n "${GITHUB_ENV:-}" ]]; then
  echo "CUDA_PATH=$cuda_path" >>"$GITHUB_ENV"
  echo "$cuda_path/bin" >>"$GITHUB_PATH"
fi
