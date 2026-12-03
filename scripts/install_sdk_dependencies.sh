#!/bin/bash
cd "$(dirname "$(realpath $0)")" > /dev/null
# System packages first: activating the virtual environment needs python3-venv (or pip) on a fresh host
sudo apt update && sudo apt install -y cmake unzip zip libyaml-cpp-dev libudev-dev python3-venv
source lib/activate_python_venv.sh || exit 1
./install_python_dependencies.sh

if [[ -e ~/.bashrc ]]; then source ~/.bashrc; fi
