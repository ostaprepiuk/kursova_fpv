#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../src/uav_mission"
mkdir -p ../../logs/tests
python3 -m pytest test --cov=uav_mission --cov-config=.coveragerc --cov-report=term-missing --cov-report=xml:../../logs/tests/coverage.xml -p no:cacheprovider 2>&1 | tee ../../logs/tests/pytest.txt
