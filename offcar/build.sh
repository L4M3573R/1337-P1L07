#!/usr/bin/env bash
# Build one of the off-car services on the Unraid box (DR4L) from this checkout.
#
#   offcar/build.sh nnlc_trainer 7      -> image nnlc-trainer:7, source in /mnt/user/appdata/nnlc/build
#   offcar/build.sh scorecard 1         -> image scorecard:1,     source in /mnt/user/appdata/scorecard/build
#
# The log schema is copied from THIS checkout at build time (openpilot/cereal and opendbc's car.capnp), so a service
# can never again read the car's logs with an older schema than the car writes (2026-12-02: the trainer's hand-made
# copy was two files behind). It only builds the image: starting or replacing a container stays a separate, deliberate
# step (the run lines are in offcar/README.md).
set -euo pipefail
name=${1:?service: nnlc_trainer or scorecard}; tag=${2:?image tag, e.g. 7}
host=${OFFCAR_HOST:-root@192.168.1.3}
here=$(cd "$(dirname "$0")" && pwd); repo=$(dirname "$here")
case $name in
  nnlc_trainer) image=nnlc-trainer; dir=/mnt/user/appdata/nnlc/build ;;
  scorecard)    image=scorecard;    dir=/mnt/user/appdata/scorecard/build ;;
  *) echo "unknown service $name" >&2; exit 2 ;;
esac
ctx=$(mktemp -d); trap 'rm -rf "$ctx"' EXIT
mkdir -p "$ctx/app/schema/include"
cp "$here/$name"/*.py "$ctx/app/"
cp "$repo"/openpilot/cereal/{log,custom,deprecated}.capnp "$repo/opendbc_repo/opendbc/car/car.capnp" "$ctx/app/schema/"
cp "$repo"/openpilot/cereal/include/c++.capnp "$ctx/app/schema/include/"
cp "$here/Dockerfile" "$ctx/Dockerfile"
git -C "$repo" rev-parse HEAD > "$ctx/app/BUILT_FROM"
ssh "$host" "mkdir -p $dir"
rsync -a --delete "$ctx/app/" "$host:$dir/app/"
rsync -a "$ctx/Dockerfile" "$host:$dir/Dockerfile"
ssh "$host" "docker build -q -t $image:$tag $dir && docker run --rm $image:$tag python -c 'import service; print(\"$image:$tag imports\")'"
