#!/bin/bash
# Exercise boot installation and managed-release rollback in an isolated home.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
export HOME="$scratch/home" CALLS="$scratch/calls"
base="$HOME/projects/mango_robot"
mkdir -p "$base" "$scratch/mock"
export PATH="$scratch/mock:$PATH"
cat >"$scratch/mock/systemctl" <<'MOCK'
#!/bin/bash
echo "systemctl $*" >> "$CALLS"
case "$*" in
  *LoadState*) echo loaded ;;
  *MainPID*) echo 0 ;;
  *' start '*) exit 1 ;;
esac
MOCK
cat >"$scratch/mock/sudo" <<'MOCK'
#!/bin/bash
echo "sudo $*" >> "$CALLS"
MOCK
printf '#!/bin/bash\nexit 1\n' >"$scratch/mock/pgrep"
chmod +x "$scratch/mock/"*
for version in old new; do
    mkdir -p "$base/$version/bin"
    touch "$base/$version/.installed-package.sha256" "$base/$version/run.sh" "$base/$version/bin/rgbd_preview"
    chmod +x "$base/$version/run.sh" "$base/$version/bin/rgbd_preview"
done
ln -s old "$base/pick_r31"
bash "$here/pick_services.sh" install
grep -q 'systemctl --user enable mango-right-camera.service mango-right-k1.service' "$CALLS"
grep -q 'loginctl enable-linger' "$CALLS"
! grep -q ' start ' "$CALLS"
grep -q 'ExecStartPre=.*camera-ready' "$HOME/.config/systemd/user/mango-right-k1.service"
if bash "$here/activate_pick.sh" "$base/new"; then echo 'Failed service start reported success' >&2; exit 1; fi
[[ "$(readlink "$base/pick_r31")" == old ]]
grep -q 'systemctl --user stop mango-right-k1.service mango-right-camera.service' "$CALLS"
echo 'PASS: install enables without starting; failed managed switch restores previous release'
