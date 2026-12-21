#!/bin/bash
# Build setup script for continuous integration testing.
# See ci-build.sh for the actual test steps.

# Stop script early on any error; check variables; be verbose
set -eux

MAIN_DIR=${PWD}
BUILD_DIR=${PWD}/ci_build
CACHE_DIR=${PWD}/ci_cache
mkdir -p ${BUILD_DIR} ${CACHE_DIR}


######################################################################
# Install system dependencies
######################################################################

echo -e "\n\n=============== Install system dependencies\n\n"
# MUON: python2-dev dropped along with the Python 2 tests; see ci-build.sh.
PKGS="virtualenv libffi-dev build-essential"
PKGS="${PKGS} gcc-avr avr-libc"
PKGS="${PKGS} libnewlib-arm-none-eabi gcc-arm-none-eabi binutils-arm-none-eabi"
# MUON: the self-hosted runner has no sudo, so its host carries these
# already; only a host that lacks one needs apt (and sudo).
MISSING=""
for pkg in ${PKGS}; do
    dpkg-query -W -f='${Status}' "${pkg}" 2>/dev/null         | grep -q "install ok installed" || MISSING="${MISSING} ${pkg}"
done
if [ -n "${MISSING}" ]; then
    sudo apt-get update
    sudo apt-get install ${MISSING}
fi


######################################################################
# Install pru gcc
######################################################################

echo -e "\n\n=============== Install embedded pru gcc\n\n"
PRU_ARCHIVE="pru-elf-2024.05.amd64.tar.xz"
PRU_URL="https://github.com/dinuxbg/gnupru/releases/download/2024.05/${PRU_ARCHIVE}"

if [ ! -f ${CACHE_DIR}/${PRU_ARCHIVE} ]; then
    wget "${PRU_URL}" -O "${CACHE_DIR}/${PRU_ARCHIVE}"
fi
cd ${BUILD_DIR}
tar xJf ${CACHE_DIR}/${PRU_ARCHIVE}
# MUON: the archive's directories are read-only, and on a self-hosted
# runner the next checkout's clean can't remove them (EACCES).
chmod -R u+w ${BUILD_DIR}


######################################################################
# Install or1k toolchain
######################################################################

echo -e "\n\n=============== Install or1k toolchain\n\n"
OR1K_ARCHIVE="or1k-elf-12.0.1-20220210-20220304.tar.xz"
OR1K_REL="or1k-12.0.1-20220210-20220304"
OR1K_URL="https://github.com/openrisc/or1k-gcc/releases/download/${OR1K_REL}/${OR1K_ARCHIVE}"
if [ ! -f ${CACHE_DIR}/${OR1K_ARCHIVE} ]; then
    wget "${OR1K_URL}" -O "${CACHE_DIR}/${OR1K_ARCHIVE}"
fi
cd ${BUILD_DIR}
tar xJf ${CACHE_DIR}/${OR1K_ARCHIVE}
# MUON: the archive's directories are read-only, and on a self-hosted
# runner the next checkout's clean can't remove them (EACCES).
chmod -R u+w ${BUILD_DIR}


######################################################################
# Create python3 virtualenv environment
######################################################################

echo -e "\n\n=============== Install python3 virtualenv\n\n"
cd ${MAIN_DIR}
# MUON: apt's virtualenv runs on the system python (3.14), so name the
# 3.11 that setup-python put first on PATH explicitly.
virtualenv -p "$(command -v python3)" ${BUILD_DIR}/python-env
# MUON (2026-12-09): apt's virtualenv seeds the venv with Debian's patched
# setuptools, whose install_lib asks for the Debian-only install_layout
# option, so the legacy setup.py builds (cffi, markupsafe, python-can) fail.
# Replace it with PyPI's, the version requirements already pin for 3.12+.
# --force-reinstall: the patched copy has the same version number, so a plain
# install sees "already satisfied" and keeps it (GitHub's runners, 2026-12-21).
${BUILD_DIR}/python-env/bin/pip install --force-reinstall --no-deps \
    "setuptools==78.1.1"
${BUILD_DIR}/python-env/bin/pip install wheel
${BUILD_DIR}/python-env/bin/pip install -r ${MAIN_DIR}/scripts/klippy-requirements.txt
${BUILD_DIR}/python-env/bin/pip install -r ${MAIN_DIR}/scripts/tests-requirements.txt
