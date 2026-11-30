#!/usr/bin/env bash
# Everything SonarQube checks, minus the server. Run before pushing.
#
#   ./check.sh              style, security, tests
#   ./check.sh --coverage   also writes coverage.xml and test-report.xml
set -uo pipefail
cd "$(dirname "$0")"
fail=0
step() { printf '\n== %s ==\n' "$1"; }

step "syntax"
python3 -m py_compile vehicle_agent.py && echo "  ok" || fail=1
bash -n bullwork-livestream && echo "  launcher ok" || fail=1

step "style"
if command -v flake8 >/dev/null; then
  flake8 --max-line-length=100 vehicle_agent.py && echo "  ok" || fail=1
else echo "  flake8 not installed"; fi
if command -v shellcheck >/dev/null; then
  shellcheck bullwork-livestream && echo "  launcher ok" || fail=1
else echo "  shellcheck not installed"; fi

step "security"
if command -v bandit >/dev/null; then
  n=$(bandit -q -r vehicle_agent.py -f txt 2>/dev/null | grep -cE '^>> Issue' || true)
  [ "$n" = "0" ] && echo "  ok" || { bandit -q -r vehicle_agent.py; fail=1; }
else echo "  bandit not installed"; fi

step "no credentials committed"
if grep -qE "^PROVISION_TOKEN=.+" fleet.env; then
  echo "  PROVISION_TOKEN is filled in — it is set per vehicle, not shipped"; fail=1
else
  echo "  ok"
fi

step "self-test"
if [ "${1:-}" = "--coverage" ] && python3 -c "import coverage" 2>/dev/null; then
  rm -f .coverage
  timeout 200 python3 -m coverage run --source=. --omit="test/*" \
    test/agent_selftest.py >/tmp/at.log 2>&1 && echo "  ok" \
    || { echo "  FAILED"; tail -20 /tmp/at.log; fail=1; }
  step "coverage"
  python3 -m coverage xml -o coverage.xml 2>/dev/null
  python3 -m coverage report --skip-empty 2>/dev/null | tail -3
  step "test report"
  python3 test/junit_report.py || fail=1
else
  timeout 200 python3 test/agent_selftest.py >/tmp/at.log 2>&1 && echo "  ok" \
    || { echo "  FAILED"; tail -20 /tmp/at.log; fail=1; }
fi

printf '\n%s\n' "$([ $fail -eq 0 ] && echo 'all checks passed' || echo 'SOMETHING FAILED')"
exit $fail
