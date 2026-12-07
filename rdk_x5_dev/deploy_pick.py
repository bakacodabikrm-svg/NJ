"""Upload and install a versioned X5 picking package using Windows OpenSSH."""
import argparse
import hashlib
from pathlib import Path, PurePosixPath
import re
import shlex
import subprocess
import sys
import tarfile
import uuid


DEFAULT_PACKAGE = Path(__file__).resolve().parent / "releases/mango-pick-r31.5-id5.tar.gz"
SSH_OPTIONS = ["-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=6"]

# Arguments contain only validated hex strings and the operation name. Transfer
# and extraction use a private directory on the same filesystem as the release.
REMOTE = r"""set -eu
action=$1; sha=$2; manifest=$3; token=$4
base="$HOME/projects/mango_robot"
dest="$base/pick_r31_5_id5_${sha:0:10}"
stage="$base/.pick-upload-$token"
if [[ $action == cleanup ]]; then
    rm -rf -- "$stage"
    exit 0
fi
mkdir -p -- "$base"
exec 9<"$base"
flock -x 9
if [[ -e "$dest" || -L "$dest" ]]; then
    [[ -d "$dest" && ! -L "$dest" ]] || { echo "Invalid version directory: $dest" >&2; exit 1; }
    cd -- "$dest"
    printf '%s  SHA256SUMS\n' "$manifest" | sha256sum --check --quiet -
    sha256sum --quiet -c SHA256SUMS
    [[ -x bin/rgbd_preview && -x run.sh && -f deps/.complete ]] ||
        { echo "Existing version is incomplete: $dest" >&2; exit 1; }
    if [[ -e .installed-package.sha256 ]]; then
        [[ $(cat .installed-package.sha256) == "$sha" ]] ||
            { echo "Existing version has a different package digest: $dest" >&2; exit 1; }
    else
        PYTHONPATH="$dest/deps" python3 smoke.py
        printf '%s\n' "$sha" > ".installed-$token.tmp"
        mv -T -- ".installed-$token.tmp" .installed-package.sha256
    fi
    printf 'READY %s\n' "$dest"
elif [[ $action == check ]]; then
    (umask 077 && mkdir -- "$stage")
    printf 'UPLOAD\n'
elif [[ $action == install ]]; then
    cd -- "$stage"
    printf '%s  package.tar.gz\n' "$sha" | sha256sum --check -
    mkdir app
    tar --extract --gzip --file=package.tar.gz --directory=app --strip-components=1 --no-same-owner
    ( cd app && ./install.sh && test -x bin/rgbd_preview && test -x run.sh && test -f deps/.complete )
    printf '%s\n' "$sha" > app/.installed-package.sha256
    mv -T -- app "$dest"
    printf 'READY %s\n' "$dest"
else
    exit 2
fi
"""


def package_digests(path):
    with path.open("rb") as src:
        digest = hashlib.sha256()
        for block in iter(lambda: src.read(1024 * 1024), b""):
            digest.update(block)
    with tarfile.open(path, "r:gz") as archive:
        for member in archive:
            parts = PurePosixPath(member.name).parts
            if (not parts or parts[0] != "mango_pick" or ".." in parts
                    or not (member.isfile() or member.isdir())):
                raise ValueError(f"Unexpected archive member {member.name}")
        manifest = archive.extractfile("mango_pick/SHA256SUMS").read()
    return digest.hexdigest(), hashlib.sha256(manifest).hexdigest()


def deploy(package, host, *, activate=False):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.@-]*", host):
        raise ValueError("Expected an SSH host alias or user@host")
    package = package.resolve(strict=True)
    sha, manifest = package_digests(package)
    token = uuid.uuid4().hex

    def remote(action):
        args = shlex.join(["bash", "-s", "--", action, sha, manifest, token])
        result = subprocess.run(["ssh", *SSH_OPTIONS, host, args], input=REMOTE.encode(),
                                stdout=subprocess.PIPE, check=False)
        lines = result.stdout.decode("utf-8", errors="replace").splitlines()
        for line in lines:
            print(line, flush=True)
        result.check_returncode()
        return lines[-1] if lines else ""

    print(f"SHA256 {sha}", flush=True)
    status = remote("check")
    if status == "UPLOAD":
        try:
            target = f"{host}:projects/mango_robot/.pick-upload-{token}/package.tar.gz"
            subprocess.run(["scp", *SSH_OPTIONS, "./" + package.name, target], cwd=package.parent, check=True)
            status = remote("install")
        except BaseException:
            try:
                remote("cleanup")
            except (OSError, subprocess.CalledProcessError) as cleanup_error:
                print(f"X5 staging cleanup failed (.pick-upload-{token}): {cleanup_error}", file=sys.stderr)
            raise
        else:
            remote("cleanup")
    if not status.startswith("READY /"):
        raise ValueError("Missing verified release directory in X5 reply")
    directory = status.removeprefix("READY ")
    if activate:
        script = Path(__file__).with_name("activate_pick.sh").read_bytes().replace(b"\r\n", b"\n")
        args = shlex.join(["bash", "-s", "--", directory])
        subprocess.run(["ssh", *SSH_OPTIONS, host, args], input=script, check=True)
    return directory


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path, default=DEFAULT_PACKAGE)
    parser.add_argument("--host", default="rdk-x5", help="SSH host alias, default rdk-x5")
    parser.add_argument("--activate", action="store_true", help="activate the verified release on the X5")
    args = parser.parse_args()
    try:
        deploy(args.package, args.host, activate=args.activate)
    except (OSError, ValueError, KeyError, tarfile.TarError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
