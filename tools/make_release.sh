#!/bin/bash
# Build the user-facing release bundle for the version in VERSION.
#   tools/make_release.sh            -> dist/<name>-<ver>.tar.gz, the two .rbf, SHA256SUMS
#   tools/make_release.sh --tag      -> also create the annotated git tag v<ver>
# The bundle is `git archive` of HEAD: everything marked export-ignore in
# .gitattributes (development material) is left out. Submodules are not part of
# a git archive; the bundle therefore includes a copy of the two needed trees.
set -e
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); cd "$ROOT"
VER=$(tr -d ' \n' < VERSION)
NAME=bladeRF2_sweep_ext
DIST=dist; mkdir -p $DIST
SWEEP=results/sweepxA4-$VER.rbf; HOSTED=results/hostedxA4-$VER.rbf
for f in $SWEEP $HOSTED; do [ -f $f ] || { echo "missing $f"; exit 1; }; done
[ -z "$(git status --porcelain)" ] || { echo "working tree not clean; commit first"; exit 1; }
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
git archive --format=tar --prefix=$NAME-$VER/ HEAD | tar -x -C "$TMP"
# submodules (not covered by git archive): no-OS (AD9361 driver, needed to build) and bladeRF-fsk
for sm in bladeRF/thirdparty/analogdevicesinc/no-OS bladeRF/host/utilities/bladeRF-fsk; do
    rm -rf "$TMP/$NAME-$VER/$sm"
    git -C "$sm" archive --format=tar --prefix=$sm/ HEAD | tar -x -C "$TMP/$NAME-$VER"
done
tar -C "$TMP" -czf $DIST/$NAME-$VER.tar.gz $NAME-$VER
cp $SWEEP $HOSTED $DIST/
(cd $DIST && sha256sum $NAME-$VER.tar.gz $(basename $SWEEP) $(basename $HOSTED) > SHA256SUMS)
echo "release files in $DIST/:"; ls -la $DIST | sed 's/^/  /'
echo "bundle contents: $(tar -tzf $DIST/$NAME-$VER.tar.gz | wc -l) files, top level:"
tar -tzf $DIST/$NAME-$VER.tar.gz | cut -d/ -f2 | sort -u | tr '\n' ' '; echo
if [ "$1" = "--tag" ]; then
    git tag -a "v$VER" -m "$NAME $VER" && echo "tagged v$VER (push with: git push origin v$VER)"
fi
cat <<MSG

Next steps (GitHub release):
  git push origin v$VER
  gh release create v$VER $DIST/$NAME-$VER.tar.gz $DIST/$(basename $SWEEP) $DIST/$(basename $HOSTED) $DIST/SHA256SUMS \\
     --title "$NAME $VER" --notes-file <release notes>
  (or create the release on github.com/iwavenology/BladeRF2_sweep_FPGA/releases and attach the four files)
MSG
